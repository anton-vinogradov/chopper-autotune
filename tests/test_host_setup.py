"""Install into a temporary home. No package manager, services or real printer."""
import os
import shutil
import subprocess
import sys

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
                 'gcode_shell_command.py'):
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
    run(home, 'uninstall')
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
