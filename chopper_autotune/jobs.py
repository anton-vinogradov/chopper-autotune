"""One owner through cleanup. Stop writes to that job's pipe, never to a stored PID."""
from __future__ import annotations

import errno
import fcntl
import os
from pathlib import Path
import select
import signal
import stat
from contextlib import contextmanager
import sys
from threading import Event, Thread

MOTION = ('tune', 'collect', 'find-speed', 'map', 'belts', 'demo', 'verify', 'repeatability',
          'current', 'envelope', 'extruder')
KNOWN_OWNERS = (*MOTION, 'save', 'restore', 'analyze', 'clean')
_listener = None
_stop_gate = None
_stopped = Event()
_tracking_stop = False


def mark_stopped():
    if _tracking_stop:
        _stopped.set()


def clear_stop():
    _stopped.clear()


def stop_requested() -> bool:
    return _stopped.is_set()


def raise_if_stopped():
    if _stopped.is_set():
        sys.exit(143)


def request_stop(home: Path):
    try:
        # Nonblocking open also detects a pipe left behind by a crash.
        fd = os.open(home / '.stop', os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
        try:
            if not stat.S_ISFIFO(os.fstat(fd).st_mode):
                raise SystemExit('Invalid Stop pipe. Check the chopper-autotune folder.')
            gate_fd = os.open(home / '.running', os.O_RDONLY | os.O_NOFOLLOW)
            try:
                if not stat.S_ISREG(os.fstat(gate_fd).st_mode):
                    raise SystemExit('Invalid Stop gate. Check the chopper-autotune folder.')
                fcntl.flock(gate_fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
                try:
                    os.write(fd, b'S')
                except BlockingIOError:
                    pass
                finally:
                    fcntl.flock(gate_fd, fcntl.LOCK_UN)
            finally:
                os.close(gate_fd)
        finally:
            os.close(fd)
    except OSError as error:
        if error.errno not in (errno.ENOENT, errno.ENXIO, errno.EPIPE,
                               errno.EAGAIN, errno.EWOULDBLOCK):
            raise
        print('chopper-autotune: no active measurement to stop. Check progress before moving.')
    else:
        print('chopper-autotune: stop requested. Wait for recovery before moving.')


def _listen(fd):
    # One request only. A second Stop must not interrupt driver or heater cleanup.
    select.select([fd], [], [])
    if os.read(fd, 1) == b'S':
        mark_stopped()
        os.kill(os.getpid(), signal.SIGTERM)


def finish_measurement():
    """End Stop handling before an autosave can start uploading files."""
    global _listener, _stop_gate
    if _listener is not None:
        thread, fd, path = _listener
        gate_fd = _stop_gate
        _listener = None
        _stop_gate = None
        try:
            # A full pipe already has a Stop pending.
            try:
                os.write(fd, b'Q')
            except BlockingIOError:
                pass
            thread.join()
            if gate_fd is not None:
                fcntl.flock(gate_fd, fcntl.LOCK_EX)
            while True:
                try:
                    queued = os.read(fd, 64)
                except BlockingIOError:
                    break
                if not queued:
                    break
                if b'S' in queued:
                    mark_stopped()
        finally:
            try:
                os.close(fd)
                path.unlink(missing_ok=True)
            finally:
                if gate_fd is not None:
                    os.close(gate_fd)


def _accept_stop(path):
    global _listener, _stop_gate
    _stopped.clear()
    gate_fd = os.open(path.parent / '.running', os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        if not stat.S_ISREG(os.fstat(gate_fd).st_mode):
            raise SystemExit('Cannot open the Stop gate.')
        os.mkfifo(path, 0o600)
        fd = os.open(path, os.O_RDWR | os.O_NOFOLLOW | os.O_NONBLOCK)
        try:
            if not stat.S_ISFIFO(os.fstat(fd).st_mode):
                raise SystemExit('Cannot open the Stop pipe.')
            thread = Thread(target=_listen, args=(fd,), daemon=True)
            thread.start()
        except BaseException:
            os.close(fd)
            path.unlink(missing_ok=True)
            raise
    except BaseException:
        os.close(gate_fd)
        raise
    _stop_gate = gate_fd
    _listener = thread, fd, path


def active_job(home: 'Path | None' = None) -> 'str | None':
    """Non-blocking probe of the real RESULTS_HOME directory lock.
    Returns None when unlocked (even if a crash left a stale .running file), the command
    name when a known owner holds LOCK_EX, or 'running' when locked without a valid hint."""
    if home is None:
        from .dataset import RESULTS_HOME
        home = RESULTS_HOME
    flags = os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0)
    try:
        fd = os.open(home, flags)
    except OSError:
        return None
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_SH | fcntl.LOCK_NB)
        except OSError as error:
            if error.errno not in (errno.EACCES, errno.EAGAIN):
                return None
            try:
                hint_fd = os.open(home / '.running', os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0))
                try:
                    if stat.S_ISREG(os.fstat(hint_fd).st_mode):
                        owner = os.read(hint_fd, 32).decode('utf-8', 'ignore').strip()
                        if owner in KNOWN_OWNERS:
                            return owner
                finally:
                    os.close(hint_fd)
            except OSError:
                pass
            return 'running'
        fcntl.flock(fd, fcntl.LOCK_UN)
        return None
    finally:
        os.close(fd)


@contextmanager
def printer_lock(args):
    global _tracking_stop
    from .dataset import RESULTS_HOME
    offline = (args.command == 'analyze' and not (args.apply or args.save)
               and (args.no_html or not RESULTS_HOME.is_dir()))
    if (args.command in ('status', 'compare', 'simulate', 'clean')
            or getattr(args, 'dry_run', False) or offline):
        yield
        return

    RESULTS_HOME.mkdir(parents=True, exist_ok=True)
    fd = os.open(RESULTS_HOME, os.O_RDONLY | os.O_DIRECTORY)
    active = RESULTS_HOME / '.running'
    stop = RESULTS_HOME / '.stop'
    try:
        try:
            fcntl.flock(fd, fcntl.LOCK_NB | fcntl.LOCK_EX)
        except BlockingIOError:
            try:
                owner = active.read_text().strip()
            except (OSError, UnicodeError):
                owner = ''
            name = ' (%s)' % owner if owner in KNOWN_OWNERS else ''
            raise SystemExit('Another chopper command is running%s. Wait for it to finish.' % name) from None
        active.unlink(missing_ok=True)
        stop.unlink(missing_ok=True)
        _stopped.clear()
        _tracking_stop = True
        try:
            with active.open('x') as out:
                out.write(args.command)
            if (args.command in MOTION and not getattr(args, 'save_last', False)
                    and (args.command not in ('verify', 'repeatability') or args.review is not None)):
                _accept_stop(stop)
            yield
        finally:
            finish_measurement()
            _tracking_stop = False
            _stopped.clear()
            active.unlink(missing_ok=True)
    finally:
        os.close(fd)


if __name__ == '__main__':
    request_stop(Path.home() / 'printer_data/config/chopper-autotune')
