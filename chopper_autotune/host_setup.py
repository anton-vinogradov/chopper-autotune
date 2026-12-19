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
MENU = '[menu __main more chopper]'
UPDATE = '[update_manager chopper-autotune]'
# Only the unmodified copy shipped by earlier versions can be updated in place.
OLD_SHELLS = {
    '895ce1567cf7c04db923faeb85796648f2b547ba164dc4ae9dc838504ea4c779',
    'd65456ab4743b5d155f62b41a8d14bc5fa9288db20b5ec4ac0a9d061ce7456c9',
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


def section(text, header, body, install, newline):
    lines = text.splitlines(keepends=True)
    start = next((i for i, line in enumerate(lines) if heading(line) == header), None)
    if start is None:
        if not install:
            return text
        at = next((i for i, line in enumerate(lines) if line.startswith('#~#')), len(lines))
        prefix = ''.join(lines[:at])
        if prefix and not prefix.endswith('\n'):
            prefix += newline
        return prefix + newline.join([header, *body, '']) + ''.join(lines[at:])
    if install:
        return text
    end = start + 1
    while end < len(lines) and not lines[end].lstrip().startswith(('[', '#~#')):
        end += 1
    settings = [line.strip() for line in lines[start + 1:end]
                if line.strip() and not line.lstrip().startswith(('#', ';'))]
    if settings != body:
        raise SystemExit('Custom %s section. Review and remove it manually before uninstalling.' % header)
    notes = [line for line in lines[start + 1:end] if not heading(line)]
    return ''.join(lines[:start] + [comment(lines[start])] + notes + lines[end:])


def is_config_backup(name):
    return (name.endswith('.chopper-backup.cfg')
            or re.fullmatch(r'printer-[0-9]{8}_[0-9]{6}\.cfg', name) is not None)


def config_roots(config):
    # Other tools link their config directories here. Visit each directory once.
    seen = set()
    for folder, dirs, files in os.walk(config, followlinks=True):
        destination = os.path.realpath(folder)
        if destination in seen:
            dirs.clear()
            continue
        seen.add(destination)
        for name in files:
            if name.endswith('.cfg') and not is_config_backup(name):
                yield Path(folder) / name


def config_files(config, target):
    # A backup or the file we installed matters only if another config includes it.
    todo = [path for path in config_roots(config) if path != target]
    seen = set()
    recursive = None
    while todo:
        path = todo.pop()
        if path in seen or not path.is_file():
            continue
        if len(seen) >= 4096:
            raise OSError('Too many config files. Check for recursive includes or directory links.')
        seen.add(path)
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
            for end in {header.index(']'), header.rindex(']')}:
                spec = header[9:end].strip()
                # Kalico follows ** through directory links. Expanding one
                # cycle can exhaust memory before we reach the file limit.
                if '**' in Path(spec).parts:
                    recursive = (path, spec)
                    continue
                for found in glob.iglob(str(path.parent / spec)):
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
    text = target.read_text(encoding='utf-8')
    names = set(re.findall(r'^\[gcode_macro (CHOPPER_[A-Z_]+)\]$', text, re.M))
    header = re.compile(r'^\s*\[gcode_(?:macro|shell_command)\s+(\w+)\s*\]', re.I)
    conflicts = []
    try:
        for path, lines in config_files(config, target):
            if path.samefile(target):
                continue
            for number, line in enumerate(lines, 1):
                match = header.match(line)
                if match and match[1].upper() in names:
                    conflicts.append('%s:%d:%s' % (path, number, line))
    except OSError as error:
        print('WARNING: Could not check all macro names. Check your includes before using Chopper.', error)
    if conflicts:
        print('WARNING: other config files define chopper-autotune macro or shell command names:')
        print('\n'.join(conflicts))
        print('If Klipper reads both, it keeps one definition per name, and one of the two tools will not run.')
        print('Resolve conflicts before using any macro, even a dry run. See docs/SETUP.md#macro-name-conflicts.')


def install_module(directory):
    source = REPO / 'gcode_shell_command.py'
    module = directory / 'extras' / source.name
    before = read(module)
    if before == source.read_bytes():
        return
    if module.is_symlink() or (before is not None and hashlib.sha256(before).hexdigest() not in OLD_SHELLS):
        print('Kept your shell module. Compare the files before updating it:')
        print('diff -u "%s" "%s"' % (module, source))
        return
    replace(module, before, source.read_bytes())


def setup(action):
    home = Path.home()
    config = home / 'printer_data/config'
    install = action != 'uninstall'
    if (home / 'chopper-autotune').resolve() != REPO:
        raise SystemExit('The macros require ~/chopper-autotune. Link it to %s first.' % REPO)
    if not config.is_dir():
        raise SystemExit('Expected the printer config in %s' % config)
    links = {config / MACROS: REPO / MACROS}
    panels = home / 'KlipperScreen/panels'
    if panels.is_dir():
        links[panels / 'chopper.py'] = REPO / 'klipperscreen/chopper.py'
    for link, source in links.items():
        if (link.exists() or link.is_symlink()) and not (link.is_symlink() and link.resolve() == source):
            raise SystemExit('Keep a copy of %s and resolve this name conflict first.' % link)

    if install:
        directory = firmware()
        if directory is None:
            raise SystemExit('Cannot select Klipper or Kalico. Set KLIPPY_DIR to the active klippy '
                             'directory containing extras and run install.sh again.')
    if action == 'check':
        return
    legacy = config / LEGACY
    old = read(legacy) if legacy.is_file() and not legacy.is_symlink() else None
    generated = old and old.replace(b'\r\n', b'\n').strip() == b'[force_move]\nenable_force_move: True'
    changes = []
    for name in ('printer.cfg', 'moonraker.conf', 'KlipperScreen.conf'):
        path = config / name
        before = read(path)
        if before is None and not (install and name == 'KlipperScreen.conf' and panels.is_dir()):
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
            text = section(text, UPDATE, ['type: git_repo', 'path: ' + str(REPO),
                           'origin: https://github.com/anton-vinogradov/chopper-autotune.git',
                           'primary_branch: main', 'managed_services: klipper'], install, nl)
        elif not install or panels.is_dir():
            text = section(text, MENU, ['name: Chopper', 'icon: fine-tune', 'panel: chopper'], install, nl)
        changes.append((path, before, text.encode('utf-8')))

    if install:
        (config / 'chopper-autotune/datasets').mkdir(parents=True, exist_ok=True)
        install_module(directory)
        # Envelope must load the same firmware's input shaper, including when
        # both Klipper and Kalico are installed.
        shaper = REPO / '.venv/chopper-klippy'
        if shaper.parent.is_dir() and shaper.resolve() != directory:
            if shaper.is_symlink():
                shaper.unlink()
            shaper.symlink_to(directory)
        for link, source in links.items():
            if not link.is_symlink():
                link.symlink_to(os.path.relpath(source, link.parent.resolve()))
    for change in changes:
        replace(*change)
    if not (config / 'printer.cfg').is_file():
        print('No printer.cfg. Check includes of %s and %s in your main config before restarting.'
              % (MACROS, LEGACY))
        if install:
            print('If your main config does not already load %s, add [include %s] at the top.' % (MACROS, MACROS))
    if generated and not referenced(config, LEGACY) and not legacy.is_symlink() and read(legacy) == old:
        legacy.unlink()
    if install:
        warn_conflicts(config)
    else:
        for link in links:
            if link.name == MACROS and link.is_symlink() and referenced(config, MACROS):
                print('Kept %s because another config can include it. Check includes before removing the repo.' % link)
            elif link.is_symlink() and link.resolve() == links[link]:
                link.unlink()
        print('Kept datasets and the shared shell module.')
    print('No services restarted. When idle, restart Klipper, Moonraker and KlipperScreen if installed.')


if __name__ == '__main__':
    if sys.argv[1:] not in (['install'], ['uninstall'], ['check']):
        raise SystemExit('Expected check, install or uninstall.')
    try:
        setup(sys.argv[1])
    except (OSError, UnicodeError) as error:
        raise SystemExit('Setup stopped. Check the files listed above before restarting. %s' % error)
