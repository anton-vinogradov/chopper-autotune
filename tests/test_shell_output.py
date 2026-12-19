"""Read the child's entire response, even when it exits before the reactor runs."""
import importlib.util
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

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
