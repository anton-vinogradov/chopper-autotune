"""Install into a temporary home. No package manager, services or real printer."""
import os
import shutil
import subprocess
import sys
from types import SimpleNamespace

import pytest

from chopper_autotune import host_setup as setup


@pytest.fixture
def home(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.delenv('KLIPPY_DIR', raising=False)
    repo = tmp_path / 'source'
    for folder in ('chopper_autotune', 'klipperscreen', '.venv'):
        (repo / folder).mkdir(parents=True)
    for name in ('chopper_autotune/host_setup.py', 'klipperscreen/chopper.py', setup.MACROS,
                 'gcode_shell_command.py', 'chopper_autotune_guard.py'):
        shutil.copyfile(setup.REPO / name, repo / name)
    (tmp_path / 'chopper-autotune').symlink_to(repo)
    (tmp_path / 'kalico/klippy/extras').mkdir(parents=True)
    (tmp_path / 'KlipperScreen/panels').mkdir(parents=True)
    cfg = tmp_path / 'printer_data/config'
    cfg.mkdir(parents=True)
    (cfg / 'printer.cfg').write_bytes(b'[printer]\r\nkinematics: corexy\r\n')
    (cfg / 'moonraker.conf').write_bytes(b'[server]\r\n')
    return tmp_path


def run(home, action, success=True):
    done = subprocess.run([sys.executable, home / "source/chopper_autotune/host_setup.py", action], env=dict(os.environ, HOME=str(home)),
                          capture_output=True, text=True, timeout=10)
    assert (done.returncode == 0) == success, (done.stdout, done.stderr)
    return done.stdout + done.stderr


def test_repeated_install_and_removal_keep_links_comments_and_adjacent_sections(home):
    cfg = home / 'printer_data/config'
    printer = cfg / 'printer.cfg'
    original = printer.read_bytes()
    target = home / 'real.cfg'
    printer.rename(target)
    printer.symlink_to(target)
    menu = cfg / 'KlipperScreen.conf'
    moon = cfg / 'moonraker.conf'
    run(home, 'install')
    run(home, 'install')
    assert printer.read_bytes() == b'[include chopper_autotune.cfg]\r\n' + original
    assert (home / 'kalico/klippy/extras/gcode_shell_command.py').is_file()
    assert menu.read_text().count('[menu __main more chopper]') == 1
    assert moon.read_text().count('[update_manager chopper-autotune]') == 1
    for path in (menu, moon):
        path.write_bytes(path.read_bytes().rstrip() + b'\r\n# keep\r\n[other]\r\nvalue: 4\r\n')
    run(home, 'uninstall')
    assert 'WARNING' not in run(home, 'uninstall')
    assert printer.is_symlink() and printer.read_bytes() == original
    for path in (menu, moon):
        assert path.read_bytes().endswith(b'# keep\r\n[other]\r\nvalue: 4\r\n')
        assert 'chopper' not in path.read_text()
    assert not (cfg / 'chopper_autotune.cfg').is_symlink()


def test_keep_other_shell_module_generated_menu_and_referenced_macros(home):
    cfg = home / 'printer_data/config'
    menu = cfg / 'KlipperScreen.conf'
    menu.write_text('#~# generated\n#~# do not edit\n')
    shell = home / 'kalico/klippy/extras/gcode_shell_command.py'
    shell.write_text('other module')
    assert 'diff -u' in run(home, 'install')
    assert shell.read_text() == 'other module'
    assert menu.read_text().endswith('#~# generated\n#~# do not edit\n')
    (cfg / 'second.cfg').write_text('[include chopper_*.cfg]\n')
    run(home, 'uninstall')
    assert (cfg / 'chopper_autotune.cfg').is_file()
    assert menu.read_text().endswith('#~# generated\n#~# do not edit\n')


@pytest.mark.parametrize('bad', ['ambiguous', 'wrong location', 'user config', 'user panel'])
def test_unresolved_destinations_stop_before_writing(home, bad):
    cfg = home / 'printer_data/config'
    if bad == 'ambiguous':
        (home / 'klipper/klippy/extras').mkdir(parents=True)
    if bad == 'wrong location':
        (home / 'chopper-autotune').unlink()
    if bad == 'user config':
        (cfg / 'chopper_autotune.cfg').write_text('local settings')
    if bad == 'user panel':
        (home / 'KlipperScreen/panels/chopper.py').write_text('local panel')
    before = (cfg / 'printer.cfg').read_bytes()
    run(home, 'install', False)
    assert (cfg / 'printer.cfg').read_bytes() == before
    assert not (home / 'kalico/klippy/extras/gcode_shell_command.py').exists()


def test_explicit_klippy_tree_when_both_exist(home, monkeypatch):
    (home / 'klipper/klippy/extras').mkdir(parents=True)
    monkeypatch.setenv('KLIPPY_DIR', str(home / 'kalico/klippy'))
    run(home, 'install')
    assert (home / 'kalico/klippy/extras/gcode_shell_command.py').exists()
    assert not (home / 'klipper/klippy/extras/gcode_shell_command.py').exists()
    assert (home / 'source/.venv/chopper-klippy').resolve() == home / 'kalico/klippy'


def test_custom_menu_stops_removal_before_editing_printer_cfg(home):
    run(home, 'install')
    cfg = home / 'printer_data/config'
    menu = cfg / 'KlipperScreen.conf'
    custom = menu.read_text().replace('name: Chopper', 'name: My panel')
    menu.write_text(custom)
    assert 'Custom' in run(home, 'uninstall', False)
    assert menu.read_text() == custom
    assert '[include chopper_autotune.cfg]' in (cfg / 'printer.cfg').read_text()
    assert (cfg / 'chopper_autotune.cfg').is_file()


def test_linked_config_directory_resolves_the_macro_and_keeps_custom_force_move(home):
    cfg = home / 'printer_data/config'
    target = home / 'elsewhere'
    cfg.rename(target)
    cfg.symlink_to(target)
    custom = cfg / 'chopper_force_move.cfg'
    custom.write_text('[force_move]\nenable_force_move: False\n')
    run(home, 'install')
    assert (cfg / 'chopper_autotune.cfg').is_file()
    run(home, 'uninstall')
    assert custom.read_text() == '[force_move]\nenable_force_move: False\n'


@pytest.mark.parametrize('outer', ['[include extras.conf] ; more', '[include [em]*.conf]',
                                   '[include extras.conf] ; see [printer]'])
def test_keep_macro_and_force_move_files_included_through_other_extensions(home, outer):
    cfg = home / 'printer_data/config'
    sub = cfg / 'more'
    sub.mkdir()
    (cfg / 'macros').symlink_to(sub)
    (cfg / 'printer.cfg').write_text(outer + '\n')
    (cfg / 'extras.conf').write_text('[include macros/*.inc]\n')
    (sub / 'motion.inc').write_text('[include ../chopper_autotune.cfg]\n[include ../chopper_force_move.cfg]\n')
    legacy = cfg / 'chopper_force_move.cfg'
    legacy.write_text('[force_move]\nenable_force_move: True\n')
    run(home, 'install')
    assert legacy.exists()
    run(home, 'uninstall')
    assert legacy.exists() and (cfg / setup.MACROS).is_file()


@pytest.mark.parametrize('name', ['printer-20261219_120000.cfg', 'printer.chopper-backup.cfg'])
def test_uninstall_ignores_unused_backups_and_keeps_their_contents(home, name):
    cfg = home / 'printer_data/config'
    run(home, 'install')
    saved = (cfg / 'printer.cfg').read_bytes()
    (cfg / name).write_bytes(saved)
    run(home, 'uninstall')
    assert not (cfg / setup.MACROS).is_symlink()
    assert (cfg / name).read_bytes() == saved


@pytest.mark.parametrize('name, include', [
    ('printer-2.cfg', ''),
    ('printer-20261219_120000.cfg', 'printer-20261219_120000.cfg'),
    ('printer-20261219_120000.cfg', 'printer-*.cfg'),
    ('printer.chopper-backup.cfg', '*.chopper-backup.cfg'),
])
def test_protect_files_used_by_other_configs_or_included_backups(home, name, include):
    cfg = home / 'printer_data/config'
    if include:
        (cfg / 'printer.cfg').write_text('[include %s]\n' % include)
    (cfg / name).write_text('[include chopper_autotune.cfg]\n[include chopper_force_move.cfg]\n')
    (cfg / setup.LEGACY).write_text('[force_move]\nenable_force_move: True\n')
    run(home, 'install')
    run(home, 'uninstall')
    assert (cfg / setup.LEGACY).is_file()
    assert (cfg / setup.MACROS).is_file()


def test_recursive_include_requires_a_manual_check_before_removal(home):
    cfg = home / 'printer_data/config'
    (cfg / 'printer.cfg').write_text('[include vendor/**/*.cfg]\n')
    vendor = cfg / 'vendor'
    vendor.mkdir()
    (vendor / 'one').symlink_to(vendor)
    (vendor / 'two').symlink_to(vendor)
    (vendor / 'extra.cfg').write_text('[printer]\n')
    (cfg / setup.LEGACY).write_text('[force_move]\nenable_force_move: True\n')
    assert 'vendor/**/*.cfg' in run(home, 'install')
    assert 'vendor/**/*.cfg' in run(home, 'uninstall')
    assert (cfg / setup.LEGACY).is_file()
    assert (cfg / setup.MACROS).is_file()


def test_install_warns_about_conflicts_in_numbered_configs_and_included_backups(home):
    cfg = home / 'printer_data/config'
    (cfg / 'printer.cfg').write_text('[include printer-*.cfg]\n')
    (cfg / 'printer-2.cfg').write_text('[gcode_macro CHOPPER_TUNE]\n')
    (cfg / 'printer-20261219_120000.cfg').write_text('# saved\n[gcode_shell_command chopper_stop]\n')
    (cfg / 'printer.chopper-backup.cfg').write_text('[gcode_macro CHOPPER_MAP]\n')
    output = run(home, 'install')
    assert 'WARNING: other config files define' in output
    assert 'printer-2.cfg:1:[gcode_macro CHOPPER_TUNE]' in output
    assert 'printer-20261219_120000.cfg:2:[gcode_shell_command chopper_stop]' in output
    assert 'printer.chopper-backup.cfg' not in output
    assert 'chopper_autotune.cfg:' not in output


def test_install_warns_about_conflicts_inside_a_linked_directory(home):
    vendor = home / 'other-tuner'
    vendor.mkdir()
    (vendor / 'extra.cfg').write_text('[gcode_macro Chopper_Save]\n')
    (home / 'printer_data/config/vendor').symlink_to(vendor)
    (vendor / 'loop').symlink_to(vendor)
    output = run(home, 'install')
    assert 'vendor/extra.cfg:1:[gcode_macro Chopper_Save]' in output
    assert output.count('extra.cfg:') == 1


def test_preserve_annotated_headers_without_registering_them_twice(home):
    cfg = home / 'printer_data/config'
    run(home, 'install')
    for name, header in [('printer.cfg', '[include chopper_autotune.cfg]'),
                         ('moonraker.conf', setup.UPDATE), ('KlipperScreen.conf', setup.MENU)]:
        path = cfg / name
        path.write_text(path.read_text().replace(header, header + ' # user note'))
    run(home, 'install')
    for name in ('printer.cfg', 'moonraker.conf', 'KlipperScreen.conf'):
        assert (cfg / name).read_text().count('] # user note') == 1
        assert (cfg / name).read_text().count('chopper]') <= 1
    assert (cfg / 'printer.cfg').read_text().count('[include chopper_autotune.cfg]') == 1
    assert (cfg / 'moonraker.conf').read_text().count(setup.UPDATE) == 1
    run(home, 'uninstall')
    for name in ('printer.cfg', 'moonraker.conf', 'KlipperScreen.conf'):
        assert '# user note' in (cfg / name).read_text()
        assert 'chopper' not in (cfg / name).read_text()


def test_relative_include_walks_through_a_directory_link_before_dotdot(home):
    cfg = home / 'printer_data/config'
    (cfg / 'vendor/machine').mkdir(parents=True)
    (cfg / 'shared').symlink_to('vendor/machine')
    (cfg / 'printer.cfg').write_text('[include shared/../extra.inc]\n')
    (cfg / 'vendor/extra.inc').write_text('[include ../chopper_autotune.cfg]\n')
    run(home, 'install')
    run(home, 'uninstall')
    assert (cfg / setup.MACROS).is_file()


def test_unknown_main_config_keeps_both_includes_on_install_and_removal(home):
    cfg = home / 'printer_data/config'
    (cfg / 'printer.cfg').rename(cfg / 'main.conf')
    (cfg / 'main.conf').write_text('[include extras.conf]\n')
    (cfg / 'extras.conf').write_text('[include chopper_autotune.cfg]\n[include chopper_force_move.cfg]\n')
    legacy = cfg / setup.LEGACY
    legacy.write_text('[force_move]\nenable_force_move: True\n')
    for action in ('install', 'uninstall'):
        output = run(home, action)
        assert legacy.is_file() and (cfg / setup.MACROS).is_file()
        assert 'No printer.cfg' in output


@pytest.mark.parametrize('linked', [False, True])
def test_upgrade_only_replaces_an_unmodified_copy_of_the_previous_module(home, monkeypatch, linked):
    directory = home / 'kalico/klippy'
    module = directory / 'extras/gcode_shell_command.py'
    old = home / 'previous.py'
    old.write_bytes(b'previous release')
    if linked:
        module.symlink_to(old)
    else:
        shutil.copyfile(old, module)
    previous = 'd65456ab4743b5d155f62b41a8d14bc5fa9288db20b5ec4ac0a9d061ce7456c9'

    def sha256(data):
        assert data == old.read_bytes()
        return SimpleNamespace(hexdigest=lambda: previous)

    monkeypatch.setattr(setup, 'hashlib', SimpleNamespace(sha256=sha256))
    setup.install_module(directory)
    assert module.is_symlink() == linked
    assert module.read_bytes() == (old if linked else setup.REPO / module.name).read_bytes()


def old_update_config(home):
    return ('[update_manager chopper-autotune]\r\ntype: git_repo\r\n'
            f'path: {home / "source"}\r\n'
            'origin: https://github.com/anton-vinogradov/chopper-autotune.git\r\n'
            '# Leave this comment\r\nprimary_branch: main\r\nmanaged_services: klipper # kept\r\n')


def test_moonraker_upgrades_only_the_original_section_once_through_a_link(home):
    moon = home / 'printer_data/config/moonraker.conf'
    target = home / 'moon.conf'
    moon.rename(target)
    moon.symlink_to(target)
    original = old_update_config(home)
    other = '[other]\r\nkey: value\r\n'
    target.write_bytes((original + other).encode())
    run(home, 'install')
    expected = (original + f'virtualenv: {home / "source" / ".venv"}\r\n'
                'requirements: requirements.txt\r\n'
                'system_dependencies: scripts/system-dependencies.json\r\n' + other)
    assert moon.is_symlink() and target.read_bytes() == expected.encode()
    run(home, 'install')
    assert target.read_bytes() == expected.encode()


@pytest.mark.parametrize('upgraded', [False, True])
def test_uninstall_accepts_both_stock_versions_and_keeps_moonraker_comments(home, upgraded):
    moon = home / 'printer_data/config/moonraker.conf'
    moon.write_bytes(old_update_config(home).encode())
    if upgraded:
        run(home, 'install')
    run(home, 'uninstall')
    assert moon.read_bytes() == b'# Leave this comment\r\n# kept\r\n'


@pytest.mark.parametrize('change', ['managed_services: kalico', 'managed_services: klipper#2',
                                    'managed_services: klipper\r\nchannel: dev',
                                    'managed_services: klipper\r\n[update_manager chopper-autotune]'])
def test_preserve_custom_update_settings_and_identify_conflict_before_uninstall(home, change):
    cfg = home / 'printer_data/config'
    moon = cfg / 'moonraker.conf'
    custom = old_update_config(home).replace('managed_services: klipper', change).encode()
    moon.write_bytes(custom)
    notice = run(home, 'install')
    assert str(moon) in notice and 'requirements: requirements.txt' in notice
    assert moon.read_bytes() == custom
    printer = (cfg / 'printer.cfg').read_bytes()
    error = run(home, 'uninstall', success=False)
    assert str(moon) in error and setup.UPDATE in error
    assert moon.read_bytes() == custom and (cfg / 'printer.cfg').read_bytes() == printer


def test_setup_marks_foreign_shell_as_unsafe_to_restart_and_keeps_it(home, monkeypatch):
    monkeypatch.setattr(setup, 'REPO', home / 'source')
    module = home / 'kalico/klippy/extras/gcode_shell_command.py'
    module.write_text('import os\ncmd = os.path.expandvars("$HOME/bin/x")\n')
    before = module.read_bytes()
    assert setup.setup('install') is False
    assert module.read_bytes() == before


def test_setup_allows_restart_only_after_checking_the_configuration(home, monkeypatch):
    monkeypatch.setattr(setup, 'REPO', home / 'source')
    cfg = home / 'printer_data/config'
    assert setup.setup('install') is True
    (cfg / 'duplicate.cfg').write_text('[gcode_macro CHOPPER_TUNE]\n')
    assert setup.setup('install') is False


def test_custom_moonraker_warning_does_not_echo_user_values(home):
    moon = home / 'printer_data/config/moonraker.conf'
    moon.write_text(old_update_config(home) + 'private_option = secret_value\n  continuation_value\n')
    notice = run(home, 'install')
    assert 'Check option: private_option' in notice
    assert 'secret_value' not in notice and 'continuation_value' not in notice


def test_install_and_uninstall_manage_guard_module_and_narrow_guard_config(home):
    cfg = home / 'printer_data/config'
    guard_mod = home / 'kalico/klippy/extras/chopper_autotune_guard.py'
    guard_cfg = cfg / 'chopper-autotune/chopper_autotune_guard.cfg'

    run(home, 'install')
    assert guard_mod.is_file()
    assert guard_mod.read_bytes() == (setup.REPO / 'chopper_autotune_guard.py').read_bytes()
    assert guard_cfg.is_file()
    assert '[chopper_autotune_guard]' in guard_cfg.read_text()

    run(home, 'uninstall')
    assert not guard_mod.exists()
    assert not guard_cfg.exists()
    assert 'WARNING' not in run(home, 'uninstall')


def test_install_and_uninstall_preserve_foreign_guard_module_and_foreign_guard_cfg(home):
    cfg = home / 'printer_data/config'
    guard_mod = home / 'kalico/klippy/extras/chopper_autotune_guard.py'
    guard_cfg = cfg / 'chopper-autotune/chopper_autotune_guard.cfg'
    guard_mod.write_text('# foreign guard extra\n')

    out_mod = run(home, 'install')
    assert 'diff -u' in out_mod
    assert guard_mod.read_text() == '# foreign guard extra\n'
    # Without our guard module installed, guard.cfg must not be created (Klipper must still start).
    assert not guard_cfg.exists()

    run(home, 'uninstall')
    assert guard_mod.read_text() == '# foreign guard extra\n'

    # Foreign guard_cfg file is never overwritten on install or deleted on uninstall.
    guard_mod.unlink()
    guard_cfg.parent.mkdir(parents=True, exist_ok=True)
    guard_cfg.write_text('[gcode_macro USER_NOTE]\ngcode:\n    M118 keep\n')
    out_cfg = run(home, 'install')
    assert 'chopper_autotune_guard.cfg' in out_cfg
    assert guard_cfg.read_text() == '[gcode_macro USER_NOTE]\ngcode:\n    M118 keep\n'
    run(home, 'uninstall')
    assert guard_cfg.read_text() == '[gcode_macro USER_NOTE]\ngcode:\n    M118 keep\n'


def test_uninstall_removes_guard_via_linked_klippy_when_both_firmwares_exist(home, monkeypatch):
    (home / 'klipper/klippy/extras').mkdir(parents=True)
    monkeypatch.setenv('KLIPPY_DIR', str(home / 'kalico/klippy'))
    run(home, 'install')
    guard_mod = home / 'kalico/klippy/extras/chopper_autotune_guard.py'
    guard_cfg = home / 'printer_data/config/chopper-autotune/chopper_autotune_guard.cfg'
    assert guard_mod.is_file() and guard_cfg.is_file()

    # Uninstall without KLIPPY_DIR still resolves the active firmware via .venv/chopper-klippy.
    monkeypatch.delenv('KLIPPY_DIR')
    run(home, 'uninstall')
    assert not guard_mod.exists()
    assert not guard_cfg.exists()


def test_install_skips_enabling_guard_cfg_when_user_defines_chopper_guard_macro(home, monkeypatch):
    monkeypatch.setattr(setup, 'REPO', home / 'source')
    cfg = home / 'printer_data/config'
    guard_cfg = cfg / 'chopper-autotune/chopper_autotune_guard.cfg'
    (cfg / 'printer.cfg').write_text(
        '[printer]\nkinematics: corexy\n\n[gcode_macro CHOPPER_GUARD_MOVE]\ngcode:\n    M118 user\n'
    )

    assert setup.setup('install') is False
    assert not guard_cfg.exists()


def test_uninstall_keeps_guard_when_explicitly_included_or_section_declared_by_user(home, monkeypatch):
    monkeypatch.setattr(setup, 'REPO', home / 'source')
    cfg = home / 'printer_data/config'
    guard_mod = home / 'kalico/klippy/extras/chopper_autotune_guard.py'
    guard_cfg = cfg / 'chopper-autotune/chopper_autotune_guard.cfg'

    # Case 1: user explicitly included chopper-autotune/chopper_autotune_guard.cfg in printer.cfg.
    assert setup.setup('install') is True
    (cfg / 'printer.cfg').write_text(
        (cfg / 'printer.cfg').read_text()
        + '\n[include chopper-autotune/chopper_autotune_guard.cfg]\n'
    )
    assert setup.setup('uninstall') is False
    assert guard_cfg.is_file()
    assert guard_mod.is_file()

    # Clean up explicit include, re-install, then Case 2: user declared [chopper_autotune_guard]
    # directly in printer.cfg without referencing guard.cfg.
    (cfg / 'printer.cfg').write_text('[printer]\nkinematics: corexy\n[chopper_autotune_guard]\n')
    assert setup.setup('install') is True
    assert setup.setup('uninstall') is False
    assert not guard_cfg.exists()
    assert guard_mod.is_file()


def test_reinstall_keeps_guard_cfg_and_returns_unsafe_when_explicit_include_meets_recursive_glob(
        home, monkeypatch):
    monkeypatch.setattr(setup, 'REPO', home / 'source')
    cfg = home / 'printer_data/config'
    guard_cfg = cfg / 'chopper-autotune/chopper_autotune_guard.cfg'

    assert setup.setup('install') is True
    assert guard_cfg.is_file()

    (cfg / 'printer.cfg').write_text(
        (cfg / 'printer.cfg').read_text()
        + '\n[include chopper-autotune/chopper_autotune_guard.cfg]\n'
    )
    (cfg / 'disabled.cfg').write_text('[include extras/**/*.cfg]\n')

    assert setup.setup('install') is False
    assert guard_cfg.is_file()
