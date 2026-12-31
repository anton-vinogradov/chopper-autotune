"""Run KIAUH actions with the real installer in a temporary HOME. No external processes."""
import fcntl
import importlib.util
import json
import os
from pathlib import Path
import runpy
import shutil
import socket
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from test_installer import files, host, installer

PACKAGE = Path(__file__).resolve().parents[1] / 'contrib/kiauh/chopper_autotune'
METADATA = json.loads((PACKAGE / 'metadata.json').read_text())['metadata']
URL = 'https://github.com/anton-vinogradov/chopper-autotune.git'
RESTART = ['sudo', '-n', 'systemctl', 'try-restart', 'klipper', 'moonraker', 'KlipperScreen']


def test_menu_metadata():
    assert METADATA['index'] == 17 and METADATA['display_name'] == 'Chopper Autotune'
    assert METADATA['updates'] is True and METADATA['repo'] + '.git' == URL
    assert isinstance(METADATA['description'], list) and METADATA['description']


def invoke(args, env):
    """Run a child installer in this process, keeping its arguments and inherited locks."""
    with patch.dict(os.environ, env), patch.object(sys, 'argv', args):
        try:
            installer.main()
        except SystemExit as error:
            raise subprocess.CalledProcessError(error.code, args) from error


@pytest.fixture
def menu(host, monkeypatch):
    monkeypatch.setattr(sys, 'stdin', SimpleNamespace(isatty=lambda: True))
    monkeypatch.setattr(subprocess, 'Popen', lambda *a, **k: pytest.fail('unexpected process'))
    monkeypatch.setattr(socket.socket, 'connect', lambda *a: pytest.fail('unexpected network'))
    monkeypatch.setattr(os, 'system', lambda *a: pytest.fail('unexpected shell'))
    import scripts
    monkeypatch.setattr(scripts, 'installer', installer, raising=False)

    host.units['KlipperScreen'] = 567
    (host.home / 'KlipperScreen/panels').mkdir(parents=True)
    (host.results / 'datasets').mkdir(parents=True)
    (host.results / 'backups').mkdir()
    for file in ('printer.chopper-backup.cfg', 'chopper-autotune/backups/printer.cfg.bak',
                 'chopper-autotune/last-save.json', 'chopper-autotune/.stop', 'chopper-autotune/.running',
                 'chopper-autotune/datasets/samples.csv'):
        (host.config / file).write_bytes(b'owner\r\n')
    (host.config / 'KlipperScreen.conf').write_text('[main]\n# owner\n')
    klippy = host.home / 'klipper/klippy'
    shutil.copyfile(PACKAGE.parents[2] / 'gcode_shell_command.py', klippy / 'extras/gcode_shell_command.py')
    state = SimpleNamespace(
        answers=[False], calls=[], origin=URL, head='abc',
        printers=[SimpleNamespace(suffix='', klipper_dir=klippy.parent, cfg_file=host.config / 'printer.cfg')],
        servers=[SimpleNamespace(suffix='', port=7125, cfg_file=host.config / 'moonraker.conf')])

    def confirm(question, default_choice):
        assert default_choice is False
        answer = state.answers.pop(0)
        return answer() if callable(answer) else answer

    def prepare(repo, remove, check_idle):
        assert repo == host.repo
        if not repo.exists():
            assert not remove
            for name in ('chopper_autotune.cfg', 'klipperscreen/chopper.py',
                         'gcode_shell_command.py', 'chopper_autotune_guard.py'):
                target = repo / name
                target.parent.mkdir(exist_ok=True, parents=True)
                shutil.copyfile(PACKAGE.parents[2] / name, target)

    simulated_run = subprocess.run

    def child(cmd, **kwargs):
        if cmd[0] != 'bash':
            return simulated_run(cmd, **kwargs)
        assert kwargs['pass_fds']
        assert cmd[1].parent == host.repo and cmd[2:] == ['--no-restart']
        return invoke(['installer.py', cmd[1].stem, *cmd[2:]], kwargs['env'])

    def run(cmd, *, check=False, env=None, **kwargs):
        state.calls.append(cmd)
        if cmd[0] == 'sudo':
            with pytest.raises(RuntimeError, match='Another installer'):
                with installer.install_lock():
                    pytest.fail('restart outside the installer lock')
            if cmd == ['sudo', '-v'] and host.fail == 'directory':
                host.results.rename(host.home / 'previous')
                host.results.mkdir()
            return simulated_run(cmd, check=check)
        assert check
        if cmd[:2] == ['git', 'clone']:
            assert cmd[2:-1] == ['--branch', 'main', '--single-branch', '--depth', '1',
                                  '--no-tags', URL]
            state.source = Path(cmd[-1])
            state.source.mkdir()
            if host.fail == 'clone':
                raise subprocess.CalledProcessError(1, cmd)
            return
        if cmd[0] == 'git':
            assert cmd[1:3] == ['-C', str(state.source)]
            result = {'--show-toplevel': str(state.source), 'origin': state.origin,
                      'HEAD': state.head, 'refs/remotes/origin/main': 'abc',
                      '--untracked-files=all': ' M scripts/get.sh' if host.fail == 'dirty' else ''}[cmd[-1]]
            return subprocess.CompletedProcess(cmd, 0, stdout=result)
        assert env['KLIPPY_DIR'] == str(klippy.resolve())
        if cmd[0] == 'bash':
            assert cmd[2:] == ['--no-restart']
            if cmd[1] == str(state.source / 'uninstall.sh'):
                return invoke(['installer.py', 'uninstall', cmd[-1]], env)
            assert cmd[1] == str(state.source / 'scripts/get.sh')
            return invoke(['installer.py', 'update', cmd[-1]], env)
        assert cmd[:2] == [sys.executable, '-IB']
        assert Path(cmd[2]).name == 'restart.py' and cmd[3] == str(state.source)
        with patch.dict(os.environ, env), patch.object(sys, 'argv', cmd[2:]), patch.object(sys, 'path', sys.path.copy()):
            try:
                runpy.run_path(cmd[2], run_name='__main__')
            except SystemExit as error:
                print(error)
                raise subprocess.CalledProcessError(1, cmd) from error

    monkeypatch.setattr(installer.update, 'prepare', prepare)
    monkeypatch.setattr(subprocess, 'run', child)
    state.confirm = confirm
    state.run = run
    return state


@pytest.fixture
def extension(menu, host, monkeypatch):
    modules = {
        'components.klipper.klipper': dict(Klipper=type('Klipper', (), {})),
        'components.moonraker.moonraker': dict(Moonraker=type('Moonraker', (), {})),
        'core.logger': dict(Logger=SimpleNamespace(print_error=print, print_info=print, print_warn=print)),
        'extensions.base_extension': dict(BaseExtension=object),
        'utils.fs_utils': dict(get_data_dir=lambda cls, suffix: host.config.parent),
        'utils.input_utils': dict(get_confirm=menu.confirm),
        'utils.instance_utils': dict(get_instances=lambda cls: menu.printers if cls.__name__ == 'Klipper'
                                    else menu.servers),
        'utils.sys_utils': dict(run=menu.run),
    }
    for name, attrs in modules.items():
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**attrs))
    name = 'extensions.chopper_autotune.chopper_autotune_extension'
    spec = importlib.util.spec_from_file_location(name, PACKAGE / (METADATA['module'] + '.py'))
    module = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, name, module)
    spec.loader.exec_module(module)
    return module.ChopperAutotuneExtension()


def lifecycle(host, menu, select):
    def choose(key, *answers):
        menu.answers = list(answers)
        select(key)
        assert not menu.answers and not menu.source.exists()

    before = files(host.home)
    choose('1', False)
    assert (host.config / 'chopper_autotune.cfg').is_symlink()
    assert (host.home / 'KlipperScreen/panels/chopper.py').is_symlink()
    assert '[update_manager chopper-autotune]' in (host.config / 'moonraker.conf').read_text()
    installed = files(host.home)
    choose('1', False)
    choose('2', True)
    assert files(host.home) == installed
    assert host.calls.count(RESTART) == 1
    choose('3', True, False)
    after = files(host.home)
    assert {path: value for path, value in after.items() if not path.is_relative_to(host.repo.name)} == before
    assert (host.repo / 'chopper_autotune.cfg').is_file()
    assert host.calls.count(RESTART) == 1


def test_install_repeat_update_and_remove(extension, menu, host):
    actions = {'1': extension.install_extension, '2': extension.update_extension,
               '3': extension.remove_extension}
    lifecycle(host, menu, lambda key: actions[key](opt_index=None, opt_data=None))


def test_update_does_not_create_a_new_installation(extension, menu, host, capsys):
    extension.update_extension()
    assert 'Choose Install first' in capsys.readouterr().out
    assert not menu.calls and not host.repo.exists()


@pytest.mark.parametrize('bad_target', [
    'two_printers', 'two_servers', 'numbered', 'config', 'port', 'kalico', 'extras', 'env', 'root', 'python',
])
def test_refuse_before_clone(extension, menu, host, monkeypatch, bad_target, capsys):
    printer, server = menu.printers[0], menu.servers[0]
    if bad_target == 'two_printers':
        menu.printers.append(printer)
    elif bad_target == 'two_servers':
        menu.servers.append(server)
    elif bad_target == 'numbered':
        printer.suffix = '2'
    elif bad_target == 'config':
        printer.cfg_file = host.config / 'other.cfg'
    elif bad_target == 'port':
        server.port = 7126
    elif bad_target == 'kalico':
        (host.home / 'kalico/klippy/extras').mkdir(parents=True)
    elif bad_target == 'extras':
        folder = printer.klipper_dir / 'klippy/extras'
        folder.rename(folder.with_name('other'))
    elif bad_target == 'env':
        monkeypatch.setenv('KLIPPY_DIR', str(host.home / 'other'))
    elif bad_target == 'root':
        monkeypatch.setattr(os, 'geteuid', lambda: 0)
    elif bad_target == 'python':
        monkeypatch.setattr(sys, 'version_info', (3, 8))
    before = files(host.home)
    extension.install_extension()
    assert menu.calls == [] and files(host.home) == before
    assert 'KLIPPY_DIR' in capsys.readouterr().out


@pytest.mark.parametrize('failure', ['clone', 'origin', 'head', 'dirty', 'services', 'paused', 'lock', '-e'])
def test_stop_on_setup_failure(extension, host, menu, failure, capsys):
    host.fail = failure
    if failure == 'origin':
        menu.origin = 'file:///other'
    if failure == 'head':
        menu.head = 'def'
    if failure == 'services':
        host.ids['moonraker'] = 'another'
    if failure == 'paused':
        host.status['pause_resume']['is_paused'] = True
    before = files(host.config)
    lock = os.open(host.results, os.O_RDONLY)
    try:
        if failure == 'lock':
            fcntl.flock(lock, fcntl.LOCK_EX)
        extension.install_extension()
    finally:
        os.close(lock)
    assert 'stopped' in capsys.readouterr().out
    assert files(host.config) == before and not menu.source.exists()
    assert host.repo.exists() == (failure == '-e')
    assert not any(cmd[0] == 'sudo' for cmd in menu.calls)
    assert menu.answers == [False]


@pytest.mark.parametrize('change', ['printing', 'lock', 'directory', 'services', 'instance', 'try-restart'])
def test_recheck_after_confirmation(extension, menu, host, change, capsys):
    lock = os.open(host.results, os.O_RDONLY)

    def after_input():
        if change == 'printing':
            host.busy_on = '-v'
        elif change == 'services':
            host.units['KlipperScreen'] = 0
        elif change == 'instance':
            menu.printers.clear()
        elif change == 'lock':
            fcntl.flock(lock, fcntl.LOCK_EX)
        else:
            host.fail = change
        return True

    menu.answers = [after_input]
    try:
        extension.install_extension()
    finally:
        os.close(lock)
    assert (host.config / 'chopper_autotune.cfg').is_symlink()
    assert 'stopped' in capsys.readouterr().out
    assert (RESTART in host.calls) == (change == 'try-restart')


@pytest.mark.parametrize('why', ['foreign_shell', 'CI', 'CHOPPER_SMOKE_THROWAWAY', 'no_tty'])
def test_do_not_prompt(extension, menu, host, monkeypatch, why):
    if why == 'foreign_shell':
        (host.home / 'klipper/klippy/extras/gcode_shell_command.py').write_text('external')
    elif why == 'no_tty':
        monkeypatch.setattr(sys.stdin, 'isatty', lambda: False)
    else:
        monkeypatch.setenv(why, '1')
    menu.answers = []
    extension.install_extension()
    assert (host.config / 'chopper_autotune.cfg').is_symlink()
    assert not any(cmd[0] == 'sudo' for cmd in menu.calls)


def test_decline_removal_then_conflict(extension, menu, host, capsys):
    extension.install_extension()
    calls = menu.calls.copy()
    menu.answers = [False]
    extension.remove_extension()
    assert not menu.answers and menu.calls == calls
    menu.answers = [True]
    moon = host.config / 'moonraker.conf'
    moon.write_text(moon.read_text().replace('type: git_repo', 'type: custom'))
    before = files(host.home)
    capsys.readouterr()
    extension.remove_extension()
    assert f'Custom [update_manager chopper-autotune] section in {moon}' in capsys.readouterr().err
    assert files(host.home) == before
    assert not any(cmd[0] == 'sudo' for cmd in menu.calls)


@pytest.mark.skipif(not os.getenv('KIAUH_SRC_DIR'), reason='requires a separate KIAUH v6 checkout')
def test_real_extensions_menu(host, menu, tmp_path_factory, monkeypatch, capsys):
    root = tmp_path_factory.mktemp('menu')
    kiauh = root / 'kiauh'
    shutil.copytree(Path(os.environ['KIAUH_SRC_DIR']) / 'kiauh', kiauh,
                    ignore=shutil.ignore_patterns('__pycache__'))
    dest = kiauh / 'extensions/chopper_autotune'
    shutil.copytree(PACKAGE, dest)
    monkeypatch.syspath_prepend(str(root))
    monkeypatch.syspath_prepend(str(kiauh))
    from core import backends, constants
    from utils import input_utils

    systemd = root / 'systemd'
    systemd.mkdir()
    for name in ('klipper', 'moonraker'):
        (systemd / (name + '.service')).write_text(
            f'EnvironmentFile={host.home}/printer_data/systemd/{name}.env\n')
    monkeypatch.setattr(constants, 'SYSTEMD', systemd)
    monkeypatch.setattr(backends, 'command_runner', menu)
    monkeypatch.setattr(input_utils, 'get_confirm', menu.confirm)
    from extensions.extensions_menu import ExtensionsMenu, ExtensionSubmenu

    main = ExtensionsMenu(previous_menu=ExtensionsMenu)
    main.print_menu()
    assert '17) Chopper Autotune' in capsys.readouterr().out
    assert main.extensions['13'].metadata['display_name'] == 'Klipper TMC Autotune'
    submenu = ExtensionSubmenu(main.options['17'].opt_data)
    submenu.print_menu()

    def select(key):
        option = submenu.options[key]
        option.method(opt_index=option.opt_index, opt_data=option.opt_data)

    lifecycle(host, menu, select)
    external = kiauh / 'extensions/gcode_shell_cmd/assets/gcode_shell_command.py'
    shell = host.home / 'klipper/klippy/extras/gcode_shell_command.py'
    shutil.copyfile(external, shell)
    menu.answers = [True, False]
    for key in ('1', '2', '3'):
        select(key)
        assert shell.read_bytes() == external.read_bytes()
    assert capsys.readouterr().out.count('diff -u') == 2
    assert not menu.answers and host.calls.count(RESTART) == 1
    calls = menu.calls.copy()
    (systemd / 'moonraker.service').write_text(f'EnvironmentFile={host.home}/other/systemd/moonraker.env\n')
    select('1')
    assert menu.calls == calls
    assert 'Expected klipper.service and moonraker.service' in capsys.readouterr().out
    (systemd / 'klipper-2.service').touch()
    select('1')
    assert menu.calls == calls
    assert 'exactly one' in capsys.readouterr().out
    (dest / 'metadata.json').write_text(json.dumps({'metadata': dict(METADATA, index=13)}))
    collisions = main.discover_extensions()
    assert '17' not in collisions and '13' in collisions
    assert "duplicate index '13'" in capsys.readouterr().out
