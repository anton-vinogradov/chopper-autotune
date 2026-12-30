"""Install or remove the single-printer integration without restarting services."""
from __future__ import annotations

import glob
import hashlib
import os
from pathlib import Path
import re
import sys
import tempfile

REPO = Path(__file__).resolve().parents[1]
MACROS = 'chopper_autotune.cfg'
LEGACY = 'chopper_force_move.cfg'
GUARD_MODULE = 'chopper_autotune_guard.py'
GUARD_CFG = Path('chopper-autotune/chopper_autotune_guard.cfg')
GUARD_CFG_BODY = b'[chopper_autotune_guard]\n'
GUARD_COMMANDS = frozenset({
    'CHOPPER_GUARD_CHECK',
    'CHOPPER_GUARD_HOME',
    'CHOPPER_GUARD_ACTIVATE_CARRIAGE',
    'CHOPPER_GUARD_MOVE',
    'CHOPPER_GUARD_CLEAR_XY_HOMING',
})
OLD_GUARDS: 'set[str]' = set()
MENU = '[menu __main more chopper]'
UPDATE = '[update_manager chopper-autotune]'
# Only the unmodified copy shipped by earlier versions can be updated in place.
OLD_SHELLS = {
    '895ce1567cf7c04db923faeb85796648f2b547ba164dc4ae9dc838504ea4c779',
    'd65456ab4743b5d155f62b41a8d14bc5fa9288db20b5ec4ac0a9d061ce7456c9',
    '863505cd6c96319d69c8631e268edf2f53808917cf92e0921af81c8f6ef3a0c7',
}


def firmware():
    home = Path.home()
    explicit = os.environ.get('KLIPPY_DIR')
    paths = [Path(explicit).expanduser()] if explicit else [home / name / 'klippy'
                                                          for name in ('klipper', 'kalico')]
    choices = {path.resolve() for path in paths if (path / 'extras').is_dir()}
    return choices.pop() if len(choices) == 1 else None


def read(path):
    if path.is_symlink() and not path.exists():
        raise SystemExit('Broken link: %s. Check its target first.' % path)
    return path.read_bytes() if path.exists() else None


def replace(path, before, after):
    if before == after:
        return
    target = path.resolve()
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as out:
        tmp = Path(out.name)
        try:
            out.write(after)
            out.flush()
            os.fsync(out.fileno())
            if read(path) != before or path.resolve() != target:
                raise SystemExit('%s changed. Check the file before retrying.' % path)
            tmp.chmod(target.stat().st_mode & 0o777 if before is not None else 0o644)
            os.replace(tmp, target)
        finally:
            tmp.unlink(missing_ok=True)
    print('Updated', path)


def heading(line):
    return re.split(r'[#;]', line, maxsplit=1)[0].strip()


def comment(line):
    note = re.search(r'[#;]', line)
    return line[note.start():] if note else ''


def section(path, text, header, body, install, newline, additions=()):
    lines = text.splitlines(keepends=True)
    starts = [i for i, line in enumerate(lines) if heading(line) == header]
    expected = [*body, *additions]
    if not starts:
        if not install:
            return text, True
        at = next((i for i, line in enumerate(lines) if line.startswith('#~#')), len(lines))
        prefix = ''.join(lines[:at])
        if prefix and not prefix.endswith('\n'):
            prefix += newline
        return prefix + newline.join([header, *expected, '']) + ''.join(lines[at:]), True
    start = starts[0]
    end = start + 1
    while end < len(lines) and not lines[end].lstrip().startswith(('[', '#~#')):
        end += 1
    options = [i for i in range(start + 1, end) if heading(lines[i])]
    # Moonraker only starts an inline comment after whitespace. Keep literal
    # '#' and ';' in a custom path or option when comparing against our defaults.
    settings = [re.split(r'\s+[#;]', lines[i], maxsplit=1)[0].strip() for i in options]
    if len(starts) != 1 or settings not in (body, expected):
        conflict = 'Custom %s section in %s.' % (header, path)
        if not install:
            raise SystemExit(conflict + ' Review and remove it manually before uninstalling.')
        print('WARNING:', conflict, 'Kept your settings. Compare them before restarting.')
        if len(starts) != 1:
            print('Found %d sections with this name.' % len(starts))
        for line in expected:
            if line not in settings:
                print('Expected:', line)
        for line in settings:
            key = re.match(r'^([\w.-]+)\s*[:=]', line)
            if line not in expected and key:
                print('Check option:', key[1])
        return text, False
    if install:
        if additions and settings == body:
            last = options[-1]
            if not lines[last].endswith('\n'):
                lines[last] += newline
            lines.insert(last + 1, newline.join([*additions, '']))
    else:
        for index in [start, *options]:
            note = re.search(r'(?<!\S)[#;]', lines[index])
            lines[index] = lines[index][note.start():] if note else ''
    return ''.join(lines), True


def is_config_backup(name):
    return (name.endswith('.chopper-backup.cfg')
            or re.fullmatch(r'printer-[0-9]{8}_[0-9]{6}\.cfg', name) is not None)


def config_roots(config):
    # Other tools link their config directories here. Visit each directory once.
    seen = set()
    for folder, dirs, files in os.walk(config, followlinks=True):
        dirs.sort()
        destination = os.path.realpath(folder)
        if destination in seen:
            dirs.clear()
            continue
        seen.add(destination)
        for name in sorted(files):
            if name.endswith('.cfg') and not is_config_backup(name):
                yield Path(folder) / name


def config_files(config, target):
    # A backup or the file we installed matters only if another config includes it.
    todo = [path for path in reversed(list(config_roots(config))) if path != target]
    seen = set()
    recursive = None
    while todo:
        path = todo.pop()
        if not path.is_file():
            continue
        visit_key = (os.path.realpath(path), os.path.realpath(path.parent))
        if visit_key in seen:
            continue
        if len(seen) >= 4096:
            raise OSError('Too many config files. Check for recursive includes or directory links.')
        seen.add(visit_key)
        lines = path.read_text(encoding='utf-8', errors='replace').splitlines()
        yield path, lines
        # Klipper resolves includes relative to the including file, even through
        # symlinks. An included file can have any extension.
        for line in lines:
            header = line.partition('#')[0].strip()
            if not header.lower().startswith('[include ') or ']' not in header:
                continue
            # Setup and Klipper may use different Python versions. Python 3.9
            # ends a header at the first ], newer versions at the last one.
            for end in sorted({header.index(']'), header.rindex(']')}):
                spec = header[9:end].strip()
                # Kalico follows ** through directory links. Expanding one
                # cycle can exhaust memory before we reach the file limit.
                if '**' in Path(spec).parts:
                    recursive = (path, spec)
                    continue
                for found in reversed(sorted(glob.iglob(str(path.parent / spec)))):
                    todo.append(Path(found))
    if recursive:
        raise OSError('Check recursive includes manually. Found %s [include %s].' % recursive)


def referenced(config, name):
    if not (config / 'printer.cfg').is_file():
        return True  # A custom main file may lie outside the tree we can inspect.
    target = config / name
    try:
        return any(path.samefile(target) for path, _ in config_files(config, target))
    except OSError as error:
        print('WARNING: Could not check includes. Keeping %s. %s' % (target, error))
        return True


def warn_conflicts(config):
    # Klipper can silently replace a macro or reject a duplicate in another case.
    target = config / MACROS
    guard_target = config / GUARD_CFG
    text = target.read_text(encoding='utf-8')
    names = set(re.findall(r'^\[gcode_macro (CHOPPER_[A-Z_]+)\]$', text, re.M)) | set(GUARD_COMMANDS)
    header = re.compile(r'^\s*\[gcode_(?:macro|shell_command)\s+(\w+)\s*\]', re.I)
    complete = True
    conflicts = []
    try:
        for path, lines in config_files(config, target):
            if path.samefile(target) or (guard_target.is_file() and path.samefile(guard_target)):
                continue
            for number, line in enumerate(lines, 1):
                match = header.match(line)
                if match and match[1].upper() in names:
                    conflicts.append('%s:%d:%s' % (path, number, line))
    except OSError as error:
        complete = False
        print('WARNING: Could not check all macro names. Check your includes before using Chopper.', error)
    if conflicts:
        print('WARNING: other config files define chopper-autotune macro or shell command names:')
        print('\n'.join(conflicts))
        print('If Klipper reads both, it keeps one definition per name, and one of the two tools will not run.')
        print('Resolve conflicts before using any macro, even a dry run. See docs/SETUP.md#macro-name-conflicts.')
    return complete and not conflicts


def _guard_command_conflicts(config):
    target = config / MACROS
    guard_target = config / GUARD_CFG
    header = re.compile(r'^\s*\[gcode_(?:macro|shell_command)\s+(\w+)\s*\]', re.I)
    conflicts = []
    try:
        for path, lines in config_files(config, target):
            if ((target.exists() and path.samefile(target))
                    or (guard_target.is_file() and path.samefile(guard_target))):
                continue
            for number, line in enumerate(lines, 1):
                match = header.match(line)
                if match and match[1].upper() in GUARD_COMMANDS:
                    conflicts.append('%s:%d:%s' % (path, number, line))
    except OSError:
        return False, []
    return True, conflicts


def _is_our_guard_cfg(raw: 'bytes | None') -> bool:
    return raw is not None and raw.replace(b'\r\n', b'\n').strip() == GUARD_CFG_BODY.strip()


def install_guard(directory, config, repo=REPO, *, enable_cfg=True):
    source = repo / GUARD_MODULE
    module = directory / 'extras' / GUARD_MODULE
    before = read(module)
    expected = source.read_bytes()
    if before == expected:
        mod_ok = True
    elif module.is_symlink() or (before is not None
                                 and hashlib.sha256(before).hexdigest() not in OLD_GUARDS):
        print('Kept your guard module. Compare the files before updating it:')
        print('diff -u "%s" "%s"' % (module, source))
        mod_ok = False
    else:
        replace(module, before, expected)
        mod_ok = True

    guard_cfg = config / GUARD_CFG
    if guard_cfg.is_symlink():
        print('WARNING: Custom %s link. Kept your settings.' % guard_cfg)
        return False
    cfg_before = read(guard_cfg)
    if cfg_before is not None and not _is_our_guard_cfg(cfg_before):
        print('WARNING: Custom %s section in %s. Kept your settings.'
              % ('[chopper_autotune_guard]', guard_cfg))
        return False
    if mod_ok and enable_cfg:
        guard_cfg.parent.mkdir(parents=True, exist_ok=True)
        replace(guard_cfg, cfg_before, GUARD_CFG_BODY)
        return True
    if _is_our_guard_cfg(cfg_before):
        if _user_references_guard_cfg(config, guard_cfg, config / MACROS):
            print('Kept %s because another config may include it. Check includes before restarting.'
                  % guard_cfg)
        else:
            guard_cfg.unlink()
            print('Removed', guard_cfg)
    return False


def _user_references_guard_cfg(config, guard_cfg, macros_path) -> bool:
    if not (config / 'printer.cfg').is_file():
        return True
    try:
        for path, lines in config_files(config, guard_cfg):
            if macros_path.exists() and path.samefile(macros_path):
                continue
            for line in lines:
                raw_hdr = line.partition('#')[0].strip()
                if not raw_hdr.lower().startswith('[include ') or ']' not in raw_hdr:
                    continue
                for end in sorted({raw_hdr.index(']'), raw_hdr.rindex(']')}):
                    spec = raw_hdr[9:end].strip()
                    if '**' in Path(spec).parts:
                        return True
                    candidate = path.parent / spec
                    if not glob.has_magic(str(candidate)):
                        if os.path.realpath(candidate) == os.path.realpath(guard_cfg):
                            return True
                    else:
                        for found in glob.iglob(str(candidate)):
                            if os.path.realpath(found) == os.path.realpath(guard_cfg):
                                return True
    except OSError as error:
        print('WARNING: Could not check includes. Keeping %s. %s' % (guard_cfg, error))
        return True
    return False


def _guard_section_still_configured(config) -> bool:
    sec_re = re.compile(r'^\s*\[chopper_autotune_guard\]\s*$', re.I)
    try:
        for _path, lines in config_files(config, None):
            for line in lines:
                cleaned = re.split(r'[#;]', line, maxsplit=1)[0].strip()
                if sec_re.match(cleaned):
                    return True
    except OSError as error:
        print('WARNING: Could not check [chopper_autotune_guard] sections. %s' % error)
        return True
    return False


def remove_guard(directory, config, repo=REPO) -> bool:
    safe = True
    macros_path = config / MACROS
    guard_cfg = config / GUARD_CFG
    if not guard_cfg.is_symlink() and guard_cfg.is_file() and _is_our_guard_cfg(read(guard_cfg)):
        if _user_references_guard_cfg(config, guard_cfg, macros_path):
            safe = False
            print('Kept %s because another config includes it. Check includes before removing it.'
                  % guard_cfg)
        else:
            guard_cfg.unlink()
            print('Removed', guard_cfg)
    still_configured = _guard_section_still_configured(config)
    if directory is None:
        return safe and not still_configured
    module = directory / 'extras' / GUARD_MODULE
    if module.is_symlink() or not module.is_file():
        return safe and not still_configured
    cur = read(module)
    source = repo / GUARD_MODULE
    is_ours = (
        (source.is_file() and cur == source.read_bytes())
        or (cur is not None and hashlib.sha256(cur).hexdigest() in OLD_GUARDS)
    )
    if not is_ours:
        return safe
    if still_configured:
        safe = False
        print('Kept %s because [chopper_autotune_guard] is still configured.' % module)
        return False
    module.unlink()
    print('Removed', module)
    return safe


def install_module(directory):
    source = REPO / 'gcode_shell_command.py'
    module = directory / 'extras' / source.name
    before = read(module)
    if before == source.read_bytes():
        return True
    if module.is_symlink() or (before is not None and hashlib.sha256(before).hexdigest() not in OLD_SHELLS):
        print('Kept your shell module. Compare the files before updating it:')
        print('diff -u "%s" "%s"' % (module, source))
        return False
    replace(module, before, source.read_bytes())
    return True


def setup(action, repo=None):
    """Return whether the installed configuration passed the checks needed for a restart."""
    repo = REPO if repo is None else repo
    safe = True
    home = Path.home()
    config = home / 'printer_data/config'
    install = action != 'uninstall'
    if (home / 'chopper-autotune').resolve() != repo:
        raise SystemExit('The macros require ~/chopper-autotune. Link it to %s first.' % repo)
    if not config.is_dir():
        raise SystemExit('Expected the printer config in %s' % config)
    links = {config / MACROS: repo / MACROS}
    panels = home / 'KlipperScreen/panels'
    if panels.is_dir():
        links[panels / 'chopper.py'] = repo / 'klipperscreen/chopper.py'
    for link, source in links.items():
        if (link.exists() or link.is_symlink()) and not (link.is_symlink() and link.resolve() == source):
            raise SystemExit('Keep a copy of %s and resolve this name conflict first.' % link)

    directory = firmware()
    if install:
        if directory is None:
            raise SystemExit('Cannot select Klipper or Kalico. Set KLIPPY_DIR to the active klippy '
                             'directory containing extras and run install.sh again.')
    elif directory is None:
        linked = repo / '.venv/chopper-klippy'
        if linked.is_symlink() and (linked / 'extras').is_dir():
            directory = linked.resolve()
    if action == 'check':
        return True
    legacy = config / LEGACY
    old = read(legacy) if legacy.is_file() and not legacy.is_symlink() else None
    generated = old and old.replace(b'\r\n', b'\n').strip() == b'[force_move]\nenable_force_move: True'
    changes = []
    for name in ('printer.cfg', 'moonraker.conf', 'KlipperScreen.conf'):
        path = config / name
        before = read(path)
        if before is None and not (install and name == 'KlipperScreen.conf' and panels.is_dir()):
            if name in ('printer.cfg', 'moonraker.conf'):
                safe = False
                if name == 'moonraker.conf':
                    print('No moonraker.conf. Check your Moonraker config before restarting.')
            continue
        text = (before or b'').decode('utf-8')
        nl = '\r\n' if '\r\n' in text else '\n'
        if name == 'printer.cfg':
            include = '[include %s]' % MACROS
            remove = set() if install else {include}
            if generated:
                remove.add('[include %s]' % LEGACY)
            lines = [comment(line) if heading(line) in remove else line
                     for line in text.splitlines(keepends=True)]
            if install and not any(heading(line) == include for line in lines):
                lines.insert(0, include + nl)
            text = ''.join(lines)
        elif name == 'moonraker.conf':
            body = ['type: git_repo', 'path: ' + str(repo),
                    'origin: https://github.com/anton-vinogradov/chopper-autotune.git',
                    'primary_branch: main', 'managed_services: klipper']
            deps = ['virtualenv: ' + str(repo / '.venv'), 'requirements: requirements.txt',
                    'system_dependencies: scripts/system-dependencies.json']
            text, known = section(path, text, UPDATE, body, install, nl, deps)
            safe = safe and known
        elif not install or panels.is_dir():
            menu = ['name: Chopper', 'icon: fine-tune', 'panel: chopper']
            text, known = section(path, text, MENU, menu, install, nl)
            safe = safe and known
        changes.append((path, before, text.encode('utf-8')))

    if install:
        (config / 'chopper-autotune/datasets').mkdir(parents=True, exist_ok=True)
        safe = install_module(directory) and safe
        guard_scan_ok, guard_conflicts = _guard_command_conflicts(config)
        safe = install_guard(
            directory, config, repo=repo,
            enable_cfg=(guard_scan_ok and not guard_conflicts),
        ) and safe
        # Envelope must load the same firmware's input shaper, including when
        # both Klipper and Kalico are installed.
        shaper = repo / '.venv/chopper-klippy'
        if shaper.parent.is_dir() and shaper.resolve() != directory:
            if shaper.is_symlink():
                shaper.unlink()
            shaper.symlink_to(directory)
            print('Linked', shaper, 'to', directory)
        for link, source in links.items():
            if not link.is_symlink():
                link.symlink_to(os.path.relpath(source, link.parent.resolve()))
                print('Linked', link, 'to', source)
    for change in changes:
        replace(*change)
    if not (config / 'printer.cfg').is_file():
        print('No printer.cfg. Check includes of %s and %s in your main config before restarting.'
              % (MACROS, LEGACY))
        if install:
            print('If your main config does not already load %s, add [include %s] at the top.' % (MACROS, MACROS))
    if generated and not referenced(config, LEGACY) and not legacy.is_symlink() and read(legacy) == old:
        legacy.unlink()
        print('Removed', legacy)
    if install:
        safe = warn_conflicts(config) and safe
    else:
        for link in links:
            if link.name == MACROS and link.is_symlink() and referenced(config, MACROS):
                safe = False
                print('Kept %s because another config can include it. Check includes before removing the repo.' % link)
            elif link.is_symlink() and link.resolve() == links[link]:
                link.unlink()
                print('Removed', link)
        safe = remove_guard(directory, config, repo=repo) and safe
        print('Kept datasets and the shared shell module.')
    return safe


if __name__ == '__main__':
    if sys.argv[1:] not in (['install'], ['uninstall'], ['check']):
        raise SystemExit('Expected check, install or uninstall.')
    try:
        setup(sys.argv[1])
        if sys.argv[1] != 'check':
            print('No services restarted. Check the configuration before restarting manually.')
    except (OSError, UnicodeError) as error:
        raise SystemExit('Setup stopped. Check the files listed above before restarting. %s' % error)
