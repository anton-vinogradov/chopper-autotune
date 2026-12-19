"""Read the child's entire response, even when it exits before the reactor runs."""
import importlib.util
import os
import select
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import pytest

# Klipper loads this file from extras. It is not part of the Python package.
spec = importlib.util.spec_from_file_location('shell', Path(__file__).resolve().parents[1]
                                              / 'gcode_shell_command.py')
shell = importlib.util.module_from_spec(spec)
spec.loader.exec_module(shell)


class Reactor:
    callback = None
    monotonic = staticmethod(time.monotonic)

    def register_fd(self, fd, callback):
        self.callback = callback
        return fd

    def unregister_fd(self, fd):
        assert self.callback is not None
        self.callback = None

    def pause(self, until):
        if self.callback:
            self.callback(until)
        time.sleep(.005)
        return self.monotonic()


def command(script, verbose=True):
    lines = []
    reactor = Reactor()
    gcode = SimpleNamespace(register_mux_command=lambda *a, **k: None, respond_info=lines.append)
    printer = SimpleNamespace(lookup_object=lambda name: gcode, get_reactor=lambda: reactor)
    config = SimpleNamespace(get_name=lambda: 'shell test', get_printer=lambda: printer,
                             get=lambda name: sys.executable, getfloat=lambda *a, **kw: 3.,
                             getboolean=lambda *a: verbose)
    cmd = shell.ShellCommand(config)
    cmd.command = [sys.executable, '-c', script]
    return cmd, lines, reactor


def test_output_split_inside_a_utf8_character_and_before_a_partial_line():
    text = 'x' * 4095 + 'я' + 'a' * 12000 + '\nготово'
    cmd, lines, reactor = command('import sys; sys.stdout.buffer.write(%r)' % text.encode())
    cmd.cmd_RUN_SHELL_COMMAND({})
    assert ''.join(lines[1:-1]) == text
    assert reactor.callback is None


def test_quiet_child_can_finish_even_when_it_fills_a_pipe(tmp_path):
    done = tmp_path / 'finished'
    cmd, lines, _ = command("import os; os.write(1, b'.'*500000); open(%r, 'w').close()" % str(done),
                            verbose=False)
    cmd.cmd_RUN_SHELL_COMMAND({})
    assert done.exists() and not lines


def test_read_failure_reports_the_problem_and_releases_the_pipe(monkeypatch, caplog):
    cmd, lines, reactor = command('print(1)')
    read = os.read

    def fail(fd, size):
        if fd == cmd.proc_fd:
            raise OSError('test read failed')
        return read(fd, size)

    monkeypatch.setattr(os, 'read', fail)
    cmd.cmd_RUN_SHELL_COMMAND({})
    assert 'test read failed' in caplog.text
    assert 'incomplete' in ''.join(lines)
    assert reactor.callback is None


@pytest.mark.parametrize('error', [False, True])
def test_closed_pipe_stops_waking_the_reactor_before_the_child_exits(monkeypatch, error):
    cmd, lines, reactor = command("import os, time; os.close(1); os.close(2); time.sleep(.2)")
    if error:
        read = os.read

        def fail(fd, size):
            if fd == cmd.proc_fd:
                raise OSError('pipe failed')
            return read(fd, size)

        monkeypatch.setattr(os, 'read', fail)
    pause = reactor.pause
    detached = []

    def on_ready(until):
        if reactor.callback:
            assert select.select([cmd.proc_fd], [], [], 2)[0]
            reactor.callback(until)
            detached.append(reactor.callback is None)
        return pause(until)

    reactor.pause = on_ready
    cmd.cmd_RUN_SHELL_COMMAND({})
    assert detached == [True]
    assert ('output incomplete' in ''.join(lines)) == error


def test_timeout_yields_to_the_reactor_and_reaps_a_child_that_ignores_terminate(monkeypatch):
    cmd, _, reactor = command('', verbose=False)
    clock = [0.]
    events = []

    def pause(until):
        clock[0] = until
        events.append('yield')
        assert len(events) < 200
        return until

    def poll():
        if 'kill' in events:
            events.append('reaped')
            return -9

    child = SimpleNamespace(stdout=None, poll=poll, terminate=lambda: events.append('terminate'),
                            kill=lambda: events.append('kill'))
    monkeypatch.setattr(shell.subprocess, 'Popen', lambda *args, **kwargs: child)
    reactor.monotonic = lambda: clock[0]
    reactor.pause = pause
    cmd.cmd_RUN_SHELL_COMMAND({})
    assert events[events.index('terminate') + 1] == 'yield'
    assert 'kill' in events
    assert events[-1] == 'reaped'
