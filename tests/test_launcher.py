"""run.sh, the launcher behind every CHOPPER_* macro. gcode_shell_command ignores
exit codes, so a failure reaches the user only as a printed line: an install that
never created the venv (#130) or a start-up crash must print ERROR, not 'started'."""
import os
import shutil
import subprocess
import sys
import time

import pytest

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
needs_setsid = pytest.mark.skipif(shutil.which('setsid') is None, reason='setsid (util-linux) not available')


def install(tmp_path, body=None):
    """A copy of the launchers with an optional fake .venv/bin/chopper-autotune."""
    root = tmp_path / 'chopper-autotune'
    root.mkdir()
    for name in ('run.sh', 'status.sh', 'tune.sh', 'analyze.sh', 'verify.sh', 'repeatability.sh'):
        shutil.copy(os.path.join(REPO, name), root / name)
    if body is not None:
        binary = root / '.venv' / 'bin' / 'chopper-autotune'
        binary.parent.mkdir(parents=True)
        binary.write_text('#!/bin/bash\n' + body)
        binary.chmod(0o755)
    return root


def launch(root, tmp_path, *args):
    env = dict(os.environ, HOME=str(tmp_path))
    started = time.monotonic()
    done = subprocess.run(['bash', str(root / args[0])] + list(args[1:]), env=env,
                          capture_output=True, text=True, timeout=30)
    return done, time.monotonic() - started


def test_missing_install_is_an_error_not_started(tmp_path):
    root = install(tmp_path)
    for script in ('tune.sh', 'status.sh', 'analyze.sh'):
        done, _ = launch(root, tmp_path, script)
        assert done.returncode == 1
        assert 'ERROR: chopper-autotune is not installed' in done.stdout
        assert 'started' not in done.stdout


def test_sync_mode_passes_output_and_status_through(tmp_path):
    # CHOPPER_SYNC stops the tool from reporting through Klipper while this very macro
    # holds the gcode queue (the M117 would wait out the macro timeout)
    root = install(tmp_path, 'echo "status table for $1, sync=$CHOPPER_SYNC"; exit 3\n')
    done, _ = launch(root, tmp_path, 'status.sh')
    assert done.returncode == 3
    assert 'status table for status, sync=1' in done.stdout


@needs_setsid
def test_broken_environment_points_to_the_installer(tmp_path):
    root = install(tmp_path, 'echo "ModuleNotFoundError: No module named \'chopper_autotune\'" >&2; exit 1\n')
    done, _ = launch(root, tmp_path, 'tune.sh')
    assert done.returncode == 1
    assert 'The Python environment is broken' in done.stdout
    assert 'install.sh' in done.stdout


@needs_setsid
def test_start_up_failure_is_reported_with_the_log_tail(tmp_path):
    root = install(tmp_path, 'echo "error: unrecognized arguments: --bogus" >&2; exit 2\n')
    done, _ = launch(root, tmp_path, 'tune.sh', '--bogus')
    assert done.returncode == 2
    assert 'ERROR: chopper-autotune tune exited with status 2' in done.stdout
    assert 'unrecognized arguments: --bogus' in done.stdout
    assert 'started' not in done.stdout


def test_dry_run_returns_the_plan_in_the_foreground(tmp_path):
    root = install(tmp_path, 'echo "dry run: 12 moves planned"; exit 0\n')
    done, _ = launch(root, tmp_path, 'tune.sh', 'DRY_RUN=1')
    assert done.returncode == 0
    assert 'dry run: 12 moves planned' in done.stdout


@needs_setsid
def test_long_run_is_detached_and_reported_as_started(tmp_path):
    marker = tmp_path / 'still-running'
    root = install(tmp_path, 'mv "$CHOPPER_STAGE" "$(dirname "$CHOPPER_STAGE")/tune.log"\nsleep 3; touch "%s"\n' % marker)
    done, elapsed = launch(root, tmp_path, 'tune.sh')
    assert done.returncode == 0
    assert 'chopper-autotune tune started (PID' in done.stdout
    assert elapsed < 2.5 and not marker.exists()
    log = tmp_path / 'printer_data' / 'config' / 'chopper-autotune' / 'tune.log'
    assert log.exists()


def test_the_cli_parses_arguments_before_numpy_loads():
    # A bad parameter should fail promptly even on a slow host.
    code = 'import sys, chopper_autotune.cli; print("numpy" in sys.modules)'
    done = subprocess.run([sys.executable, '-c', code], cwd=REPO, capture_output=True, text=True)
    assert done.stdout.strip() == 'False', done.stderr


def test_no_failure_report_through_klipper_in_a_foreground_run(monkeypatch):
    from chopper_autotune import cli, klippy
    calls = []
    monkeypatch.setattr(klippy, 'find_socket', lambda *args: calls.append(args) or '/nonexistent')
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    cli.announce_failure(None, 'status FAILED: no datasets found')
    assert calls == []
    monkeypatch.delenv('CHOPPER_SYNC')
    cli.announce_failure(None, 'tune FAILED: no accelerometer')     # a detached run does report
    assert calls == [(None,)]


@pytest.mark.parametrize('args', [
    ['SPEED=98'], ['MOTOR=AB', 'SPEED=98'], ['MOTOR=B', 'SPEED=98'],
    ['MOTOR=B', 'SPEED=98', 'DRY_RUN=1', 'REVIEW=0123456789abcdef'],
])
def test_repeatability_preview_errors_stay_in_the_terminal(monkeypatch, args):
    from chopper_autotune import cli, klippy
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    monkeypatch.setattr(klippy, 'find_socket', lambda *args: pytest.fail('tried to send G-code'))
    monkeypatch.setattr(cli, 'dispatch', lambda args: sys.exit('plan failed'))
    with pytest.raises(SystemExit):
        cli.main(['repeatability', *args])


def launched(tmp_path, script: str, args: 'list[str]') -> 'list[str]':
    """What `script` hands run.sh for the macro's `args`."""
    shutil.copy(os.path.join(REPO, script), str(tmp_path))
    (tmp_path / 'run.sh').write_text('#!/bin/bash\necho "$@" > "$(dirname "$0")/called"\n')
    os.chmod(str(tmp_path / 'run.sh'), 0o755)
    subprocess.run(['bash', str(tmp_path / script)] + args, check=True)
    return (tmp_path / 'called').read_text().split()


@pytest.mark.parametrize('args, detached', [
    (['APPLY=1'], True), (['apply=On'], True), (['SAVE=yes'], True), (['--apply'], True),
    # APPLY=0 is no apply: the table stays in the console
    (['APPLY=0'], False), (['SAVE=off'], False), (['TOP=5'], False), ([], False),
])
def test_analyze_detaches_only_an_apply_or_a_save(tmp_path, args, detached):
    # APPLY/SAVE send G-code back while RUN_SHELL_COMMAND holds Klipper's queue: detached
    called = launched(tmp_path, 'analyze.sh', args)
    assert (called[0] != '--sync') is detached and called[called.index('analyze'):] == ['analyze'] + args


@pytest.mark.parametrize('args, detached', [
    (['DRY_RUN=1'], False), (['MOTOR=A', 'dry_run=On'], False), (['--dry-run'], False),
    ([], False), (['DRY_RUN=0'], False), (['SKIP_AUDIBLE=1'], False), (['REVIEW=abc'], False),
    (['MOTOR=A'], True), (['motor=b', 'DRY_RUN=0'], True), (['--motor', 'ab'], True),
    (['--motor=e'], True), (['DRY_RUN=1', 'MOTOR=AB'], False),
])
def test_save_runs_the_default_preview_and_dry_runs_in_the_foreground(tmp_path, args, detached):
    # a dry run's lines go straight to the console; a save restarts Klipper through
    # Moonraker, which waits while RUN_SHELL_COMMAND holds Klipper's queue: detached
    called = launched(tmp_path, 'save.sh', args)
    assert (called[0] != '--sync') is detached and called[called.index('save'):] == ['save'] + args


LAUNCHERS = sorted(name for name in os.listdir(REPO) if name.endswith('.sh')
                   and name not in ('run.sh', 'stop.sh', 'install.sh', 'uninstall.sh'))


@pytest.mark.parametrize('script', LAUNCHERS)
def test_a_launcher_hands_the_tool_the_macro_parameters_as_they_are(tmp_path, script):
    # A detached run has no terminal and never asks to proceed. It needs no --yes.
    # Some wrappers request --sync themselves. Others leave the decision to run.sh.
    command = script[:-len('.sh')].replace('_', '-')
    called = launched(tmp_path, script, ['MOTOR=A', 'DRY_RUN=1'])
    assert called[:called.index(command)] == (
        ['--sync'] if script in ('status.sh', 'analyze.sh', 'save.sh', 'clean.sh') else [])
    assert called[called.index(command):] == [command, 'MOTOR=A', 'DRY_RUN=1']


@pytest.mark.parametrize('script, first, keys', [('analyze.sh', '--apply|', ('APPLY', 'SAVE')),
                                                 ('save.sh', '--dry-run|', ('DRY_RUN',))])
def test_the_launchers_take_the_yes_values_the_cli_takes(script, first, keys):
    import re

    from chopper_autotune.cli import TRUE_VALUES
    with open(os.path.join(REPO, script)) as lines:
        pattern = next(line for line in lines if line.strip().startswith(first))
    patterns = re.findall(r'\b(%s)=(\w+)' % '|'.join(keys), pattern)
    assert sorted(patterns) == sorted((key, value) for key in keys for value in TRUE_VALUES)



@pytest.mark.parametrize('argv, error, reason, display', [
    (['analyze', 'MOTOR=C', 'APPLY=1'],
     "argument --motor/--axis: expected MOTOR=A or MOTOR=B, one motor per run; got 'C'",
     "fix MOTOR=: expected MOTOR=A or MOTOR=B, one motor per run; got 'C'", 'FAIL fix MOTOR=:'),
    (['demo', 'MOTOR=A', 'SPEED=0'],
     "argument --speed: expected one speed as a whole number of mm/s above 0, e.g. 40, got '0'",
     "fix SPEED=: expected one speed as a whole number of mm/s above 0, e.g. 40, got '0'",
     'FAIL fix SPEED=:'),
    (['collect'], 'the following arguments are required: --speed',
     'set SPEED= for CHOPPER_COLLECT', 'FAIL set SPEED= '),
    (['tune', 'TBL=1-3'], "argument --tbl: invalid parse value: '1-3'",
     'fix TBL=: use a number or a range such as TBL=1:3', 'FAIL fix TBL=: u'),
    (['tune', 'FOO=1'], 'unrecognized arguments: --foo 1',
     'drop FOO=1: CHOPPER_TUNE has no such parameter', 'FAIL drop FOO=1:'),
    (['tune', 'FOO=1', 'MOTOR=A', 'BAR=x'], 'unrecognized arguments: --foo 1 --bar x',
     'drop FOO=1 BAR=x: CHOPPER_TUNE has no such parameters', 'FAIL drop FOO=1 '),
    (['collect', 'SPEED=60', 'DRY_RUN=2'], None, "fix DRY_RUN=: expected 1 or 0, got '2'",
     'FAIL fix DRY_RUN')])
def test_a_bad_parameter_reaches_the_console_and_the_display_however_slow_the_start(
        argv, error, reason, display, monkeypatch, capsys):
    # run.sh prints a start-up failure only within its first second: past it the run is
    # detached, and the CLI itself says what failed, on a printer of each release, in the
    # words of the macro: its parameters, not the CLI's options. stderr keeps argparse's
    import types

    import klipper_front
    from chopper_autotune import cli, klippy
    from chopper_autotune.collect import failure_display
    from test_klipper_front import SOURCES, printer_cfg, require
    for source in SOURCES:
        require(source)
        front = klipper_front.Front(source, printer_cfg())
        monkeypatch.setattr(klippy, 'Klippy', lambda path: types.SimpleNamespace(
            connect=lambda: front.connect()))
        monkeypatch.setattr(klippy, 'find_socket', lambda explicit=None: '<front>')
        message = '%s FAILED: %s' % (argv[0], reason)
        for sync in (True, False):
            # a foreground run's macro holds Klipper's G-code queue: its output goes there
            if sync:
                monkeypatch.setenv('CHOPPER_SYNC', '1')
            else:
                monkeypatch.delenv('CHOPPER_SYNC', raising=False)
            with pytest.raises(SystemExit) as failed:
                cli.main(argv)
            assert failed.value.code == (2 if error else reason)
            assert ('error: %s\n' % error in capsys.readouterr().err) == bool(error)
            assert ('echo: ' + message in front.console) != sync
        assert front.status({'display_status': ['message']})['display_status']['message'] \
            == failure_display(message)
        assert failure_display(message)[:16] == display
        assert not [line for line in front.console if line.startswith('!!')]


@pytest.fixture
def detached_launch(tmp_path, monkeypatch):
    if not shutil.which('setsid'):
        shim = tmp_path / 'setsid'
        shim.write_text('#!/bin/bash\nshift\nexec "$@"\n')
        shim.chmod(0o755)
        monkeypatch.setenv('PATH', str(tmp_path) + os.pathsep + os.environ['PATH'])


@pytest.mark.parametrize('command', ['verify', 'repeatability'])
@pytest.mark.parametrize('params, foreground', [
    ([], True), (['REVIEW=abc', 'DRY_RUN=1'], True),
    (['REVIEW=abc'], False), (['review=abc'], False),
    (['--review=abc'], False), (['--review', 'abc'], False),
])
def test_preview_keeps_the_console_but_motion_releases_the_gcode_queue(
        tmp_path, detached_launch, command, params, foreground):
    root = install(tmp_path, 'echo "sync=$CHOPPER_SYNC"\n')
    if command == 'repeatability':
        params = ['SPEED=98', *params]
    done, _ = launch(root, tmp_path, command + '.sh', 'MOTOR=B', *params)
    assert done.returncode == 0
    assert ('sync=1' if foreground else 'sync=') in done.stdout.splitlines()


def test_dry_runs_print_the_entire_plan_without_replacing_the_last_log(tmp_path):
    root = install(tmp_path, 'for i in {1..10}; do echo "step $i"; done\n')
    log = tmp_path / 'printer_data/config/chopper-autotune/tune.log'
    log.parent.mkdir(parents=True)
    log.write_text('previous Tune\n')
    done, _ = launch(root, tmp_path, 'tune.sh', 'DRY_RUN=1')
    assert done.stdout.splitlines() == ['step %d' % i for i in range(1, 11)]
    assert log.read_text() == 'previous Tune\n'


@pytest.fixture
def macro(tmp_path, monkeypatch, detached_launch):
    # Exercise run.sh and the installed entry point without contacting a printer.
    monkeypatch.setenv('PYTHONPATH', REPO)
    root = install(tmp_path, 'exec "%s" -m chopper_autotune "$@"\n' % sys.executable)

    def invoke(*args, script='tune.sh'):
        if not (root / script).exists():
            shutil.copy(os.path.join(REPO, script), root / script)
        return launch(root, tmp_path, script, *args)[0]
    return invoke


def test_an_invalid_launch_fails_before_acknowledgement(macro):
    done = macro('FOO=1')
    assert done.returncode == 2 and 'drop FOO=1' in done.stdout
    assert 'started' not in done.stdout


def test_rejected_second_process_cannot_cut_the_live_log(macro, tmp_path, monkeypatch):
    from chopper_autotune import cli, dataset
    home = tmp_path / 'printer_data/config/chopper-autotune'
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    with cli.printer_lock(cli.build_parser().parse_args(['tune'])):
        with (home / 'tune.log').open('w') as active:
            active.write('first\n')
            active.flush()
            done = macro('MOTOR=A')
            assert done.returncode and 'running (tune)' in done.stdout and 'started' not in done.stdout
            active.write('last\n')
        assert (home / 'tune.log').read_text() == 'first\nlast\n'
    assert not list(home.glob('.launch.*'))


def test_detached_cli_publishes_the_log_after_it_accepts_the_command(macro, tmp_path, monkeypatch):
    (tmp_path / 'sitecustomize.py').write_text("""
from chopper_autotune import cli
def command(args):
    print('accepted', args.command)
cli.dispatch = command
""")
    monkeypatch.setenv('PYTHONPATH', str(tmp_path) + os.pathsep + REPO)
    done = macro()
    assert done.returncode == 0, (done.stdout, done.stderr)
    log = tmp_path / 'printer_data/config/chopper-autotune/tune.log'
    deadline = time.monotonic() + 10
    while 'accepted tune' not in log.read_text() and time.monotonic() < deadline:
        time.sleep(.01)
    assert log.read_text().strip() == 'accepted tune'


@pytest.mark.parametrize('command, reason', [
    (['tune', 'SPEED=60'], 'add MOTOR=A or B'),
    (['tune', 'TOFF=0'], 'drop TOFF=0'),
    (['extruder', 'SPEED=0'], 'SPEED must be positive'),
    (['current', 'MARGIN=0'], 'Use MARGIN=1'),
    (['restore'], 'pick one'),
    (['repeatability', 'MOTOR=B', 'REVIEW=abc'], 'set SPEED='),
    (['repeatability', 'MOTOR=AB', 'SPEED=98', 'REVIEW=abc'], 'fix MOTOR='),
    (['repeatability', 'MOTOR=A', 'SPEED=1.5', 'REVIEW=abc'], 'fix SPEED='),
    (['repeatability', 'MOTOR=A', 'SPEED=98', 'SAVE=1', 'REVIEW=abc'], 'drop SAVE='),
])
def test_bad_request_keeps_previous_log_and_returns_reason_to_macro(
        macro, tmp_path, monkeypatch, command, reason):
    log = tmp_path / 'printer_data/config/chopper-autotune' / (command[0] + '.log')
    log.parent.mkdir(parents=True)
    log.write_text('previous run\n')
    # A rejected request must finish while RUN_SHELL_COMMAND holds the G-code queue.
    (tmp_path / 'sitecustomize.py').write_text("""
import sys
sys.modules["numpy"] = None
from chopper_autotune import cli
def no_printer(*args):
    raise AssertionError('attempted to reach the printer')
cli.announce_failure = cli.dispatch = no_printer
""")
    monkeypatch.setenv('PYTHONPATH', str(tmp_path) + os.pathsep + REPO)
    done = macro(*command[1:], script=command[0] + '.sh')
    assert done.returncode and reason in done.stdout and 'started' not in done.stdout, done.stdout
    assert log.read_text() == 'previous run\n'


@pytest.mark.parametrize('argv, reason', [
    (['tune', 'ITERATIONS=0'], 'ITERATIONS'),
    (['tune', 'TBL=0:1', 'TOFF=1'], 'widen ranges'),
    (['tune', 'TBL=4:99999999999999999999999'], 'widen ranges'),
    (['collect', 'SPEED=60', 'TOFF=16'], 'widen ranges'),
    (['extruder', 'HSTRT=7', 'HEND=15'], 'widen ranges'),
    (['collect', 'SPEED=60', 'VALIDATE=-1'], 'VALIDATE'),
    (['collect', 'SPEED=0:60'], 'SPEED'),
    (['collect', 'SPEED=60', 'TOFF=0'], 'TOFF'),
    (['extruder', 'TOFF=0'], 'TOFF'),
    (['extruder', 'TEMP=nan'], 'TEMP'),
    (['extruder', 'SPEED=0.001'], 'SPEED'),
    (['extruder', 'MAX_SPEED=60'], 'MAX_SPEED'),
    (['extruder', 'MIN_SPEED=15'], 'MIN_SPEED'),
    (['current', 'RESOLUTION=0'], 'RESOLUTION'),
    (['current', 'MIN_CURRENT=nan'], 'MIN_CURRENT'),
    (['restore', 'BACKUP=1', 'MOTOR=A'], 'leave MOTOR out'),
    (['restore', 'DEFAULTS=1', 'WHOLE_FILES=abc'], 'WHOLE_FILES'),
    (['restore', 'BACKUP=1', 'WHOLE_FILES=abc', 'REVIEW=abc'], 'WHOLE_FILES'),
    (['demo', 'SPEED=60'], 'MOTOR'),
    (['save', 'REVIEW=abc'], 'MOTOR'),
    (['find-speed', 'STEP=0'], 'STEP'),
    (['map', 'ITERATIONS=0'], 'ITERATIONS'),
    (['envelope', 'MIN_SPEED=360'], 'MIN_SPEED'),
    (['belts', 'PLUCKS=1'], 'PLUCKS'),
    (['verify'], 'MOTOR'),
    (['verify', 'MOTOR=A', 'SPEEDS=1.5'], 'SPEEDS'),
    (['repeatability', 'SPEED=98'], 'MOTOR'),
    (['repeatability', 'MOTOR=B', 'SPEED=10000'], 'SPEED'),
])
def test_bad_parameters_are_rejected_before_taking_the_printer(monkeypatch, argv, reason):
    from chopper_autotune import cli
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(cli, 'printer_lock', lambda args: pytest.fail('tried to lock the printer'))
    with pytest.raises(SystemExit, match=reason):
        cli.main(argv)
