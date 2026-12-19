"""One host, one printer owner. Exercise the same entry points as SSH and the macros."""
import os
from pathlib import Path
import subprocess
import sys

import pytest

from chopper_autotune import cli, dataset


@pytest.mark.parametrize('other', ['tune', 'demo', 'analyze --apply', 'save --motor AB', 'restore --backup'])
@pytest.mark.parametrize('first_run', [True, False])
def test_another_printer_command_cannot_enter_during_tune(other, first_run, monkeypatch):
    if not first_run:
        dataset.RESULTS_HOME.mkdir()
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(cli, 'dispatch', lambda args: pytest.fail('second command entered'))
    with cli.printer_lock(cli.build_parser().parse_args(['tune'])):
        with pytest.raises(SystemExit, match='running'):
            cli.main(other.split())


@pytest.mark.parametrize('request_args', [
    ['tune'], ['repeatability', 'MOTOR=B', 'SPEED=98', 'REVIEW=0123456789abcdef'],
])
def test_stop_reaches_module_launch_and_does_not_interrupt_recovery(tmp_path, request_args):
    # The only simulated component is the measuring routine. Hold cleanup open
    # until the second Stop has returned, then confirm normal unwinding.
    hook = tmp_path / 'sitecustomize.py'
    hook.write_text("""
import sys
from chopper_autotune import cli

def measure(args):
    import signal
    try:
        print('measuring', flush=True)
        signal.pause()
    finally:
        print('restoring', flush=True)
        input()
        print('restored', flush=True)
cli.dispatch = measure
""")
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, HOME=str(tmp_path), PYTHONPATH=os.pathsep.join(map(str, (tmp_path, root))))
    process = subprocess.Popen([sys.executable, '-m', 'chopper_autotune', *request_args], env=env,
                               stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    def stop():
        return subprocess.run(['bash', str(root / 'stop.sh')], env=env, text=True,
                              capture_output=True, timeout=10, check=True).stdout

    def phase():
        import select
        assert select.select([process.stdout], [], [], 10)[0]
        return process.stdout.readline().strip()

    try:
        assert phase() == 'measuring'
        assert 'stop' in stop()
        assert phase() == 'restoring'
        stop()
        out, _ = process.communicate('\n', timeout=10)
        assert out.strip() == 'restored'
        assert process.returncode == 143
    finally:
        if process.poll() is None:
            process.kill()
        process.wait()


def test_repeatability_preview_holds_the_printer_without_accepting_stop():
    args = cli.build_parser().parse_args(['repeatability', '--motor', 'b', '--speed', '98'])
    with cli.printer_lock(args):
        assert not (dataset.RESULTS_HOME / '.stop').exists()
        with pytest.raises(SystemExit, match='running .*repeatability'):
            with cli.printer_lock(cli.build_parser().parse_args(['tune'])):
                pytest.fail('Tune started during the repeatability preview')


def test_autosave_closes_stop_before_upload_and_keeps_exclusive_access():
    from chopper_autotune import jobs
    args = cli.build_parser().parse_args(['tune', '--save'])
    with cli.printer_lock(args):
        assert (dataset.RESULTS_HOME / '.stop').is_fifo()
        jobs.finish_measurement()
        assert not (dataset.RESULTS_HOME / '.stop').exists()
        with pytest.raises(SystemExit, match='running'):
            with cli.printer_lock(args):
                pytest.fail('second command entered during upload')


def test_a_stale_stop_pipe_cannot_cancel_the_next_run(capsys):
    from chopper_autotune import jobs
    home = dataset.RESULTS_HOME
    home.mkdir()
    os.mkfifo(home / '.stop')
    jobs.request_stop(home)
    assert 'no active measurement' in capsys.readouterr().out
    with cli.printer_lock(cli.build_parser().parse_args(['tune'])):
        assert (home / '.stop').is_fifo()
    assert not (home / '.stop').exists()
