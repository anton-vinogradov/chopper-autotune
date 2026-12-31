"""Exercise the installer in a temporary home. No network, package installs or live services."""
from __future__ import annotations

import fcntl
import importlib.util
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
import urllib.error
import urllib.parse
import urllib.request

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('installer', ROOT / 'scripts/installer.py')
installer = importlib.util.module_from_spec(spec)
spec.loader.exec_module(installer)


@pytest.fixture
def host(tmp_path, monkeypatch):
    for key in ('KLIPPY_DIR', 'CI', 'CHOPPER_CONFIRM_STOPPED', 'CHOPPER_SMOKE_THROWAWAY',
                'CHOPPER_RESTART_FILE', 'CHOPPER_LOCK_FDS'):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setattr(os, 'geteuid', lambda: 1000)
    config = tmp_path / 'printer_data/config'
    config.mkdir(parents=True)
    (config / 'printer.cfg').write_text('[printer]\n')
    (config / 'moonraker.conf').write_text('[server]\n')
    (tmp_path / 'klipper/klippy/extras').mkdir(parents=True)
    repo = tmp_path / 'chopper-autotune'
    monkeypatch.setattr(installer, 'ROOT', repo)
    monkeypatch.setattr(installer.host_setup, 'REPO', repo)
    state = SimpleNamespace(
        home=tmp_path, config=config, repo=repo, results=config / 'chopper-autotune',
        status={'print_stats': {'state': 'standby'}, 'pause_resume': {'is_paused': False}},
        printer={'state': 'ready', 'klipper_path': str(tmp_path / 'klipper'),
                 'config_file': str(config / 'printer.cfg'), 'process_id': 123},
        roots=[{'name': 'config', 'path': str(config)}],
        ids={'klipper': 'klipper', 'moonraker': 'moonraker'},
        units={'klipper': 123, 'moonraker': 345}, busy_on=None, fail=None, calls=[], requests=[])

    def http(request, timeout):
        path = urllib.parse.urlsplit(request.full_url).path
        state.requests.append(path)
        assert request.get_method() == 'GET' and 0 < timeout <= 3
        if state.fail in ('server', path):
            raise urllib.error.URLError(ConnectionRefusedError())
        if state.fail == 'json':
            return io.BytesIO(b'{"result":')
        answer = {'/printer/info': state.printer, '/server/files/roots': state.roots,
                  '/machine/system_info': {'system_info': {'instance_ids': state.ids}},
                  '/printer/objects/query': {'status': state.status}}[path]
        return io.BytesIO(json.dumps({'result': answer}).encode())

    monkeypatch.setattr(urllib.request, 'urlopen', http)
    monkeypatch.setattr(installer.shutil, 'which', lambda name: '/usr/bin/' + name)
    monkeypatch.setattr(installer, 'restart_consent', lambda: pytest.fail('unexpected restart prompt'))
    real_run = subprocess.run

    def fake_run(command, **kwargs):
        args = list(map(str, command))
        if args[0] in ('git', 'bash'):
            return real_run(command, **kwargs)
        if args[0] == 'systemctl':
            assert args[1] == 'show'
            output = '\n\n'.join(
                'Id=%s.service\nActiveState=%s\nMainPID=%d\nLoadState=loaded'
                % (name, 'active' if pid else 'inactive', pid) for name, pid in state.units.items())
            return subprocess.CompletedProcess(args, 0, stdout=output)
        state.calls.append(args)
        if state.busy_on and state.busy_on in args:
            state.status['print_stats']['state'] = 'printing'
        if state.fail and state.fail in args:
            if kwargs.get('check'):
                raise subprocess.CalledProcessError(1, args)
            return subprocess.CompletedProcess(args, 1)
        if 'venv' in args:
            (repo / '.venv').mkdir(exist_ok=True)
        return subprocess.CompletedProcess(args, 0)

    monkeypatch.setattr(subprocess, 'run', fake_run)
    return state


@pytest.fixture
def local(host):
    host.repo.mkdir()
    for name in ('chopper_autotune.cfg', 'gcode_shell_command.py', 'chopper_autotune_guard.py'):
        shutil.copyfile(ROOT / name, host.repo / name)
    return host


def run(*args, error=None):
    original = sys.argv
    sys.argv = ['installer.py', *args]
    try:
        if error:
            with pytest.raises(SystemExit) as failure:
                installer.main()
            assert failure.value.code == error
        else:
            installer.main()
    finally:
        sys.argv = original


def files(folder):
    return {path.relative_to(folder): (os.readlink(path) if path.is_symlink() else
                                      path.read_bytes() if path.is_file() else None)
            for path in folder.rglob('*') if '.git' not in path.parts}


@pytest.mark.parametrize('args', [('--rest',), ('--restart', '--no-restart')])
def test_bad_flags_stop_before_the_first_probe(local, args):
    run('install', *args, error=2)
    assert not local.requests and not local.calls


@pytest.mark.parametrize('problem', ['root', 'git', 'config', 'link', 'ambiguous-firmware'])
def test_local_checks_precede_sudo(local, monkeypatch, problem):
    if problem == 'root':
        monkeypatch.setattr(os, 'geteuid', lambda: 0)
    elif problem == 'git':
        monkeypatch.setattr(installer.shutil, 'which', lambda name: None)
    elif problem == 'config':
        local.config.rename(local.home / 'custom')
    elif problem == 'link':
        (local.config / 'chopper_autotune.cfg').write_text('custom')
    else:
        (local.home / 'kalico/klippy/extras').mkdir(parents=True)
    before = files(local.home)
    run('install', '--restart', error=1)
    assert files(local.home) == before and not local.calls


@pytest.mark.parametrize('action', ['install', 'uninstall', 'update'])
@pytest.mark.parametrize('state,paused', [('printing', False), ('paused', False), ('standby', True)])
def test_no_restart_flag_cannot_bypass_a_job(local, action, state, paused, capsys):
    local.status['print_stats']['state'] = state
    local.status['pause_resume']['is_paused'] = paused
    before = files(local.home)
    run(action, '--no-restart', error=1)
    assert 'active or paused' in capsys.readouterr().err
    assert files(local.home) == before and not local.calls


@pytest.mark.parametrize('problem', ['server', 'json', 'incomplete', 'process', 'firmware', 'root',
                                     'not-ready', 'two-services', 'second-instance', 'named', 'wrong-printer'])
def test_unknown_or_mismatched_target_stops_setup(local, problem):
    if problem == 'incomplete':
        del local.printer['config_file']
    elif problem == 'process':
        local.printer['process_id'] = 9999
    elif problem == 'firmware':
        local.printer['klipper_path'] = '/different'
    elif problem == 'root':
        local.roots[0]['path'] = '/different'
    elif problem == 'not-ready':
        local.printer['state'] = 'shutdown'
    elif problem == 'two-services':
        local.units['kalico'] = 456
    elif problem == 'second-instance':
        local.units.update({'klipper-1': 456, 'klipper-2': 789})
    elif problem == 'named':
        local.units['klipper-voron'] = 567
    elif problem == 'wrong-printer':
        path = local.config / 'my-printer.cfg'
        path.write_text('[printer]\n')
        local.printer['config_file'] = str(path)
    else:
        local.fail = problem
    before = files(local.home)
    run('install', '--no-restart', error=1)
    assert files(local.home) == before and not local.calls


def test_read_only_firmware_extras_stop_before_sudo(local, monkeypatch, capsys):
    extras = local.home / 'klipper/klippy/extras'
    access = os.access
    monkeypatch.setattr(os, 'access', lambda path, mode: path != extras and access(path, mode))
    before = files(local.home)
    run('install', '--restart', error=1)
    assert str(extras) in capsys.readouterr().err
    assert files(local.home) == before and not local.calls


def test_installers_exclude_each_other_on_a_clean_host(host):
    with installer.install_lock():
        with pytest.raises(RuntimeError, match='Another installer'):
            with installer.install_lock():
                pytest.fail('second installer got the config lock')
    assert not host.results.exists()


def test_measurement_lock_blocks_an_install_and_preserves_markers(local, capsys):
    local.results.mkdir()
    for name in ('.running', '.stop'):
        (local.results / name).write_bytes(b'owner')
    before = files(local.home)
    fd = os.open(local.results, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        run('install', '--no-restart', error=1)
    finally:
        os.close(fd)
    assert 'Chopper job' in capsys.readouterr().err
    assert files(local.home) == before and not local.calls


def test_install_and_removal_leave_measurement_files_and_markers_alone(local):
    local.results.mkdir()
    for name in ('.running', '.stop', 'history.json'):
        (local.results / name).write_bytes(b'owner')
    run('install', '--no-restart')
    run('uninstall', '--no-restart')
    for name in ('.running', '.stop', 'history.json'):
        assert (local.results / name).read_bytes() == b'owner'


def test_offline_repair_requires_stopped_service_and_local_confirmation(local, monkeypatch):
    local.fail = 'server'
    local.units['klipper'] = 0
    before = files(local.home)
    run('install', '--no-restart', error=1)
    monkeypatch.setenv('CHOPPER_CONFIRM_STOPPED', '1')
    run('update', '--no-restart', error=1)
    run('install', '--restart', error=1)
    local.units['klipper'] = 123
    run('install', '--no-restart', error=1)
    assert files(local.home) == before and not local.calls
    local.units['klipper'] = 0
    run('install', '--no-restart')
    assert (local.config / 'chopper_autotune.cfg').is_symlink()
    assert not any('try-restart' in args for args in local.calls)


def test_smoke_flag_alone_never_confirms_idle(local, monkeypatch):
    local.fail = 'server'
    monkeypatch.setenv('CHOPPER_SMOKE_THROWAWAY', '1')
    before = files(local.home)
    run('install', '--no-restart', error=1)
    assert files(local.home) == before and not local.calls


def test_offline_confirmation_cannot_override_a_live_firmware_with_missing_job_state(local, monkeypatch):
    local.units['klipper'] = 0
    local.fail = '/printer/objects/query'
    monkeypatch.setenv('CHOPPER_CONFIRM_STOPPED', '1')
    before = files(local.home)
    run('install', '--no-restart', error=1)
    assert local.fail in local.requests
    assert files(local.home) == before and not local.calls


@pytest.mark.parametrize('failure', ['-e', '-c', '--help'])
def test_failed_pip_import_or_cli_keeps_configs_intact(local, failure, capsys):
    local.fail = failure
    before = files(local.config)
    run('install', '--restart', error=1)
    assert failure in local.calls[-1]
    assert files(local.config) == before
    assert 'bash ~/chopper-autotune/install.sh --no-restart' in capsys.readouterr().err


@pytest.mark.parametrize('stage', ['update', '--upgrade', '-e'])
def test_new_print_during_package_install_leaves_configs_intact(local, stage):
    local.busy_on = stage
    before = files(local.config)
    run('install', '--restart', error=1)
    if stage == 'update':
        assert local.calls == [['sudo', 'apt-get', 'update']]
    elif stage == '--upgrade':
        assert not any('-e' in args for args in local.calls)
    assert files(local.config) == before and not any('try-restart' in args for args in local.calls)


def test_new_print_after_config_write_leaves_manual_restart_instructions(local, capsys):
    local.busy_on = '--host-only'
    run('install', '--restart')
    out = capsys.readouterr().out
    assert 'Updated %s/printer.cfg' % local.config in out
    assert 'Restart manually' in out and not any('try-restart' in args for args in local.calls)


@pytest.mark.parametrize('flag,variable', [('--no-restart', ''), ('--restart', 'CI'),
                                            ('--restart', 'CHOPPER_SMOKE_THROWAWAY')])
def test_noninteractive_modes_skip_the_prompt_and_restart(local, flag, variable, monkeypatch, capsys):
    if variable:
        monkeypatch.setenv(variable, '1')
    run('install', flag)
    assert 'sudo systemctl try-restart klipper moonraker' in capsys.readouterr().out
    assert not any('try-restart' in args or '-v' in args for args in local.calls)


def test_no_restart_marker_on_macro_conflict(local, monkeypatch):
    marker = local.home / 'restart'
    monkeypatch.setenv('CHOPPER_RESTART_FILE', str(marker))
    (local.config / 'other.cfg').write_text('[gcode_macro CHOPPER_TUNE]\n')
    run('install', '--no-restart')
    assert not marker.exists()


def test_kiauh_receives_only_verified_service_names(local, monkeypatch):
    marker = local.home / 'restart'
    monkeypatch.setenv('CHOPPER_RESTART_FILE', str(marker))
    run('install', '--no-restart')
    assert marker.read_text().splitlines() == ['klipper', 'moonraker']
    assert not any('try-restart' in args for args in local.calls)


def test_diagnostics_failure_does_not_cancel_the_install(local, capsys):
    local.fail = '--host-only'
    run('install', '--no-restart')
    assert 'WARNING: Host diagnostics failed' in capsys.readouterr().out
    assert (local.config / 'chopper_autotune.cfg').is_symlink()


def test_only_active_kalico_restarts_next_to_stopped_klipper(local):
    local.units = {'klipper': 0, 'kalico': 123, 'moonraker': 345, 'klipper_mcu': 456, 'moonraker-obico': 678}
    local.ids['klipper'] = 'kalico'
    run('install', '--restart')
    assert local.calls[-1] == ['sudo', '-n', 'systemctl', 'try-restart', 'kalico', 'moonraker']


def test_klipper_backup_helper_units_are_ignored_and_never_restarted(local, monkeypatch):
    local.units.update({'klipper-backup-filewatch': 901, 'klipper-backup-on-boot': 0})
    assert set(installer.services(include_stopped=True)) == {'klipper', 'moonraker'}
    marker = local.home / 'restart'
    monkeypatch.setenv('CHOPPER_RESTART_FILE', str(marker))
    run('install', '--no-restart')
    assert marker.read_text().splitlines() == ['klipper', 'moonraker']
    monkeypatch.delenv('CHOPPER_RESTART_FILE')
    run('install', '--restart')
    assert local.calls[-1] == ['sudo', '-n', 'systemctl', 'try-restart', 'klipper', 'moonraker']


@pytest.mark.parametrize('unit', [
    'klipper-backup',
    'moonraker-backup',
    'moonraker-backup-filewatch',
    'kalico-backup-filewatch',
    'klipper@backup-on-boot',
    'klipper_backup-filewatch',
])
def test_lookalike_backup_printer_or_moonraker_units_still_stop_setup(local, unit, capsys):
    local.units[unit] = 902
    before = files(local.home)
    run('install', '--no-restart', error=1)
    assert ('Found %s. Chopper supports one printer only.' % unit) in capsys.readouterr().err
    assert files(local.home) == before and not local.calls


@pytest.mark.parametrize('problem', ['macro', 'unknown-service', 'unverified-main', 'stopped'])
def test_unverified_restart_stays_manual_even_with_restart_flag(local, problem):
    if problem == 'macro':
        (local.config / 'other.cfg').write_text('[gcode_macro CHOPPER_TUNE]\n')
    elif problem == 'unknown-service':
        local.ids['moonraker'] = 'moonraker-2'
    elif problem == 'unverified-main':
        path = local.config / 'custom.cfg'
        (local.config / 'printer.cfg').rename(path)
        local.printer['config_file'] = str(path)
    else:
        local.units['klipper'] = 0
    run('install', '--restart')
    assert not any('try-restart' in args or '-v' in args for args in local.calls)


def test_starting_a_print_while_waiting_for_sudo_prevents_restart(local):
    local.busy_on = '-v'
    run('install', '--restart', error=1)
    assert local.calls[-1] == ['sudo', '-v']


def test_pausing_a_print_while_waiting_for_the_prompt_prevents_restart(local, monkeypatch):
    def consent():
        local.status['pause_resume']['is_paused'] = True
        return True

    monkeypatch.setattr(installer, 'restart_consent', consent)
    run('install', error=1)
    assert not any('try-restart' in args for args in local.calls)


def test_stopping_one_service_while_waiting_for_the_prompt_prevents_restart(local, monkeypatch):
    def consent():
        local.units['moonraker'] = 0
        return True

    monkeypatch.setattr(installer, 'restart_consent', consent)
    run('install', error=1)
    assert not any('try-restart' in args for args in local.calls)


def test_restart_failure_names_affected_units(local, capsys):
    local.fail = 'try-restart'
    run('install', '--restart', error=1)
    assert 'systemctl status klipper moonraker' in capsys.readouterr().err


@pytest.mark.parametrize('answer', [None, '', 'n', 'y'])
def test_restart_prompt_uses_tty_with_bounded_wait_and_defaults_to_no(monkeypatch, answer):
    def terminal(name, *args, **kwargs):
        assert name == '/dev/tty'
        if answer is None:
            raise OSError('no terminal')
        return io.StringIO(answer + '\n')

    def wait(read, write, exceptional, timeout):
        assert timeout == 30
        return (read if answer else [], [], [])

    monkeypatch.setattr(installer, 'open', terminal, raising=False)
    monkeypatch.setattr(installer.select, 'select', wait)
    assert installer.restart_consent() == (answer == 'y')


def git(repo, *args):
    return subprocess.check_output(['git', '-C', repo, *args], text=True).strip()


@pytest.fixture
def origin(host, monkeypatch):
    # Both sides of the fetch live under HOME. Ignore the developer's signing and URL settings.
    monkeypatch.setenv('GIT_CONFIG_NOSYSTEM', '1')
    monkeypatch.setenv('GIT_CONFIG_GLOBAL', os.devnull)
    monkeypatch.setenv('GIT_ALLOW_PROTOCOL', 'file')
    for role in ('AUTHOR', 'COMMITTER'):
        monkeypatch.setenv('GIT_%s_NAME' % role, 'test')
        monkeypatch.setenv('GIT_%s_EMAIL' % role, 'test@example.org')
    source = host.home / 'origin.git'
    source.mkdir()
    git(source, 'init', '-b', 'main')
    # Verify the locks are already held when the nested installer starts.
    child = '''import fcntl
import os
from pathlib import Path
import sys
sys.path.insert(0, %r)
from scripts import installer
for path in (installer.config_dir(), installer.config_dir() / 'chopper-autotune'):
    if path.exists():
        fd = os.open(path, os.O_RDONLY)
        try:
            fcntl.flock(fd, fcntl.LOCK_NB | fcntl.LOCK_EX)
        except BlockingIOError:
            pass
        else:
            raise AssertionError('lost the installer lock')
        finally:
            os.close(fd)
with installer.install_lock() as locks:
    with (Path.home() / 'ran').open('a') as out:
        print(sys.argv[1], sys.argv[2], len(locks), file=out)
''' % str(ROOT)
    (source / 'child.py').write_text(child)
    for name in ('install.sh', 'uninstall.sh'):
        (source / name).write_text('exec "%s" -IB "$(dirname "$0")/child.py" "%s" "$@"\n'
                                   % (sys.executable, name))
    git(source, 'add', '.')
    git(source, 'commit', '-m', 'release')
    monkeypatch.setattr(installer.update, 'ORIGIN', str(source))
    return source


def test_new_clone_and_repeat_hold_the_same_locks(host, origin):
    run('update', '--no-restart')
    host.results.mkdir()
    run('update', '--no-restart')
    assert (host.home / 'ran').read_text().splitlines() == [
        'install.sh --no-restart 1', 'install.sh --no-restart 2']
    assert git(host.repo, 'status', '--porcelain') == ''


def test_interrupted_clone_does_not_occupy_the_target(host, origin, monkeypatch):
    monkeypatch.setattr(installer.update, 'ORIGIN', str(host.home / 'missing'))
    before = files(host.home)
    run('update', '--no-restart', error=1)
    assert files(host.home) == before and not host.calls


def next_release(origin):
    (origin / 'new').write_text('new version')
    git(origin, 'add', '.')
    git(origin, 'commit', '-m', 'next release')


def test_update_preserves_symlink_and_fetches_main_regardless_of_upstream(host, origin):
    real = host.home / 'actual checkout'
    git(host.home, 'clone', str(origin), str(real))
    host.repo.symlink_to(real)
    git(real, 'config', 'branch.main.merge', 'refs/heads/other')
    next_release(origin)
    run('update', '--no-restart')
    assert host.repo.is_symlink() and host.repo.resolve() == real
    assert git(real, 'rev-parse', 'HEAD') == git(origin, 'rev-parse', 'HEAD')
    assert (host.home / 'ran').read_text() == 'install.sh --no-restart 1\n'


@pytest.mark.parametrize('problem', ['origin', 'branch', 'detached', 'ahead', 'modified', 'staged',
                                     'untracked', 'merge', 'rebase', 'broken-link', 'root',
                                     'assume-unchanged', 'skip-worktree'])
def test_unexpected_checkout_preserves_branch_and_all_user_files(host, origin, problem):
    repo = host.repo
    git(host.home, 'clone', str(origin), str(repo))
    if problem == 'origin':
        git(repo, 'remote', 'set-url', 'origin', str(host.home / 'other.git'))
    elif problem == 'branch':
        git(repo, 'switch', '-c', 'own')
    elif problem == 'detached':
        git(repo, 'switch', '--detach')
    elif problem == 'ahead':
        git(repo, 'commit', '--allow-empty', '-m', 'local')
    elif problem in ('skip-worktree', 'assume-unchanged'):
        git(repo, 'update-index', '--' + problem, 'install.sh')
        (repo / 'install.sh').write_text('echo local > "$HOME/ran"')
        assert not git(repo, 'status', '--porcelain')
    elif problem == 'modified':
        (repo / 'child.py').write_text('edits')
    elif problem == 'staged':
        (repo / 'new').write_text('staged')
        git(repo, 'add', 'new')
    elif problem == 'untracked':
        (repo / 'new').write_text('personal')
    elif problem == 'merge':
        (repo / '.git/MERGE_HEAD').write_text(git(repo, 'rev-parse', 'HEAD'))
    elif problem == 'rebase':
        (repo / '.git/rebase-merge').mkdir()
    else:
        repo = host.home / 'moved'
        host.repo.rename(repo)
        host.repo.symlink_to(repo / 'subdir')
        if problem == 'root':
            (repo / 'subdir').mkdir()
    before = files(host.home)
    head = (repo / '.git/HEAD').read_bytes(), git(repo, 'rev-parse', 'HEAD')
    run('update', '--no-restart', error=1)
    assert head == ((repo / '.git/HEAD').read_bytes(), git(repo, 'rev-parse', 'HEAD'))
    assert files(host.home) == before and not host.calls


def test_print_started_during_download_blocks_the_merge(host, origin, monkeypatch):
    git(host.home, 'clone', str(origin), str(host.repo))
    next_release(origin)
    before = files(host.home)
    head = git(host.repo, 'rev-parse', 'HEAD')
    original = installer.update.git

    def fetch(repo, *args):
        result = original(repo, *args)
        if args[0] == 'fetch':
            host.status['pause_resume']['is_paused'] = True
        return result

    monkeypatch.setattr(installer.update, 'git', fetch)
    run('update', '--no-restart', error=1)
    assert git(host.repo, 'rev-parse', 'HEAD') == head
    assert files(host.home) == before and not host.calls


def test_successful_merge_exit_without_expected_head_cannot_launch_installer(host, origin, monkeypatch):
    git(host.home, 'clone', str(origin), str(host.repo))
    next_release(origin)
    original = installer.update.git

    def skip_merge(repo, *args):
        if 'merge' in args:
            return ''
        return original(repo, *args)

    monkeypatch.setattr(installer.update, 'git', skip_merge)
    run('update', '--no-restart', error=1)
    assert not (host.home / 'ran').exists()


def test_authentication_error_is_not_an_offline_printer(local, monkeypatch):
    def denied(request, timeout):
        raise urllib.error.HTTPError(request.full_url, 401, 'Unauthorized', {}, io.BytesIO())

    monkeypatch.setattr(urllib.request, 'urlopen', denied)
    monkeypatch.setenv('CHOPPER_CONFIRM_STOPPED', '1')
    local.units['klipper'] = 0
    before = files(local.home)
    run('install', '--no-restart', error=1)
    assert files(local.home) == before and not local.calls


def test_installed_macros_pass_startup_check_and_expose_status(local):
    from klipper_config import read_like_klipper, selfcheck, settings_of

    run('install', '--no-restart')
    printer = local.config / 'printer.cfg'
    assert printer.read_text().startswith('[include chopper_autotune.cfg]\n')
    loaded = settings_of(read_like_klipper(printer, local.config / 'chopper_autotune.cfg'))
    assert selfcheck(loaded) is None
    assert 'CMD=chopper_status' in loaded['gcode_macro chopper_status']['gcode']
    assert loaded['gcode_shell_command chopper_status']['command'] == '~/chopper-autotune/status.sh'


def test_existing_scan_can_be_reopened_after_reinstall_and_removal(local, capsys):
    import runpy
    from test_check import save_speed_scan

    run('install', '--no-restart')
    scan = local.results / 'datasets/first'
    values = [100, 200, 300, 200, 100]
    save_speed_scan(scan, values, values)
    original = files(scan)
    check = runpy.run_path(str(ROOT / 'check.py'))['main']
    for action in ('install', 'uninstall'):
        run(action, '--no-restart')
        capsys.readouterr()
        assert files(scan) == original
        assert check(['--dataset', str(scan)]) == 0
        assert 'One speed cannot show' in capsys.readouterr().out


def test_installer_loads_its_own_scripts_package(tmp_path):
    # A regular package on the system path wins over a namespace package,
    # even with the project root first and Python's isolated mode enabled.
    package = tmp_path / 'scripts'
    package.mkdir()
    (package / '__init__.py').write_text('raise RuntimeError("foreign scripts package")')
    entry = ROOT / 'scripts/installer.py'
    command = ('import runpy, sys; sys.path.insert(0, sys.argv.pop(1)); '
               'runpy.run_path(sys.argv.pop(1), run_name="__main__")')
    subprocess.run([sys.executable, '-IB', '-c', command, tmp_path, entry, '--help'],
                   cwd=tmp_path, check=True)


def test_kiauh_removes_an_older_release_without_running_its_uninstaller(host, origin, monkeypatch):
    git(host.home, 'clone', str(origin), str(host.repo))
    next_release(origin)
    monkeypatch.setenv('CHOPPER_RESTART_FILE', str(host.home / 'services'))
    monkeypatch.setattr(installer, 'ROOT', origin)
    monkeypatch.setattr(installer.host_setup, 'REPO', origin)
    moon = host.config / 'moonraker.conf'
    moon.write_text('[update_manager chopper-autotune]\ntype: git_repo\n'
                    f'path: {host.repo}\norigin: https://github.com/anton-vinogradov/chopper-autotune.git\n'
                    'primary_branch: main\nmanaged_services: klipper\n[authorization]\ntrusted_clients: localhost\n')
    previous = git(host.repo, 'rev-parse', 'HEAD')
    run('uninstall', '--no-restart')
    assert moon.read_text() == '[authorization]\ntrusted_clients: localhost\n'
    assert not (host.home / 'ran').exists()
    assert git(host.repo, 'rev-parse', 'HEAD') == previous
    assert not host.calls


def test_update_cannot_advance_without_confirming_the_active_instance(host, origin):
    git(host.home, 'clone', str(origin), str(host.repo))
    before = git(host.repo, 'rev-parse', 'HEAD')
    next_release(origin)
    host.ids.clear()
    run('update', '--no-restart', error=1)
    assert git(host.repo, 'rev-parse', 'HEAD') == before
    assert not (host.home / 'ran').exists()


def bootstrap_tools(home: Path, origin: Path, *, fail_installer: bool = False,
                    as_root: bool = False, dirty_clone: bool = False):
    """Wrap git and python3 on PATH so piped scripts/get.sh runs offline against origin."""
    bindir = home / 'test-bin'
    bindir.mkdir(exist_ok=True)
    real_git = shutil.which('git')
    url = 'https://github.com/anton-vinogradov/chopper-autotune.git'
    git_wrapper = bindir / 'git'
    git_wrapper.write_text(f'''#!{sys.executable} -IB
from pathlib import Path
import subprocess
import sys

args = sys.argv[1:]
with open({str(home / 'git-calls')!r}, 'a', encoding='utf-8') as log:
    print(' '.join(args), file=log)
if 'remote' in args and 'get-url' in args:
    print({url!r})
    raise SystemExit(0)
mapped = [{str(origin)!r} if arg == {url!r} else arg for arg in args]
code = subprocess.call([{real_git!r}, *mapped])
if code == 0 and args[0] == 'clone':
    checkout = Path(mapped[-1])
    Path({str(home / 'clone-target')!r}).write_text(str(checkout))
    if {dirty_clone!r}:
        (checkout / 'untracked').write_text('tampered')
raise SystemExit(code)
''')
    git_wrapper.chmod(0o755)

    py_wrapper = bindir / 'python3'
    py_wrapper.write_text(f'''#!{sys.executable} -IB
from pathlib import Path
import sys

assert sys.argv[1] == '-IB'
with open({str(home / 'installer-calls')!r}, 'a', encoding='utf-8') as log:
    print(Path(sys.argv[2]).parent.parent.name, *sys.argv[3:], 'eof=' + str(sys.stdin.read() == ''), file=log)
raise SystemExit(1 if {fail_installer!r} else 0)
''')
    py_wrapper.chmod(0o755)

    if as_root:
        id_wrapper = bindir / 'id'
        id_wrapper.write_text('#!/bin/sh\necho 0\n')
        id_wrapper.chmod(0o755)
    return bindir


@pytest.fixture
def bootstrap_tmp(host):
    root = host.home / 'tmp'
    root.mkdir()
    (root / 'unrelated').write_text('keep')
    return root


def assert_bootstrap_cleanup(home, tmp_root):
    # Other tools can share TMPDIR, including xcrun when Git runs on macOS.
    checkout = Path((home / 'clone-target').read_text())
    assert checkout.parent.parent == tmp_root
    assert not checkout.parent.exists()
    assert (tmp_root / 'unrelated').read_text() == 'keep'


@pytest.mark.parametrize('args,exit_code', [(['--no-restart'], 0), ([], 1)],
                         ids=['success', 'installer-failed'])
def test_piped_get_script_bootstraps_and_cleans_temporary_clone(host, origin, bootstrap_tmp,
                                                               args, exit_code):
    shutil.copytree(ROOT / 'scripts', origin / 'scripts')
    git(origin, 'add', '.')
    git(origin, 'commit', '-m', 'add installer scripts')
    bindir = bootstrap_tools(host.home, origin, fail_installer=exit_code != 0)
    env = dict(os.environ, HOME=str(host.home), TMPDIR=str(bootstrap_tmp),
               PATH=f"{bindir}:{os.environ['PATH']}")
    script = (ROOT / 'scripts/get.sh').read_text(encoding='utf-8')

    command = ['bash', '-s', '--', *args] if args else ['bash']
    result = subprocess.run(command, input=script, text=True, capture_output=True, env=env)
    assert result.returncode == exit_code, result.stderr
    assert (host.home / 'installer-calls').read_text().splitlines() == [
        ' '.join(['source', 'update', *args, 'eof=True'])]
    assert_bootstrap_cleanup(host.home, bootstrap_tmp)


def test_piped_get_script_rejects_unverified_clone_and_cleans_up(host, origin, bootstrap_tmp):
    bindir = bootstrap_tools(host.home, origin, dirty_clone=True)
    env = dict(os.environ, HOME=str(host.home), TMPDIR=str(bootstrap_tmp),
               PATH=f"{bindir}:{os.environ['PATH']}")
    script = (ROOT / 'scripts/get.sh').read_text(encoding='utf-8')
    result = subprocess.run(['bash', '-s', '--', '--no-restart'], input=script,
                            text=True, capture_output=True, env=env)
    assert result.returncode == 1
    assert 'Could not verify the downloaded Chopper main branch.' in result.stderr
    assert not (host.home / 'installer-calls').exists()
    assert_bootstrap_cleanup(host.home, bootstrap_tmp)


@pytest.mark.parametrize('problem,args,code', [
    ('bad-flag', ['--rest'], 2),
    ('conflicting-flags', ['--restart', '--no-restart'], 2),
    ('root', ['--no-restart'], 1),
    ('missing-config', ['--no-restart'], 1),
])
def test_piped_get_script_stops_before_clone_on_invalid_host_or_flags(host, origin, problem, args, code):
    bindir = bootstrap_tools(host.home, origin, as_root=(problem == 'root'))
    if problem == 'missing-config':
        shutil.rmtree(host.config)
    env = dict(os.environ, HOME=str(host.home), PATH=f"{bindir}:{os.environ['PATH']}")
    script = (ROOT / 'scripts/get.sh').read_text(encoding='utf-8')
    result = subprocess.run(['bash', '-s', '--', *args], input=script,
                            text=True, capture_output=True, env=env)
    assert result.returncode == code
    assert 'get.sh stopped:' in result.stderr
    assert not (host.home / 'git-calls').exists()


def test_local_get_script_runs_adjacent_installer_without_cloning(host, origin):
    bindir = bootstrap_tools(host.home, origin)
    env = dict(os.environ, HOME=str(host.home), PATH=f"{bindir}:{os.environ['PATH']}")
    result = subprocess.run(['bash', str(ROOT / 'scripts/get.sh'), '--help'],
                            text=True, capture_output=True, env=env)
    assert result.returncode == 0
    assert not (host.home / 'git-calls').exists()
