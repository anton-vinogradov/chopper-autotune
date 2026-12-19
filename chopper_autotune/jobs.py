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
from threading import Thread

MOTION = ('tune', 'collect', 'find-speed', 'map', 'belts', 'demo', 'verify', 'repeatability',
          'current', 'envelope', 'extruder')
_listener = None


def request_stop(home: Path):
    try:
        # Nonblocking open also detects a pipe left behind by a crash.
        fd = os.open(home / '.stop', os.O_WRONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
        try:
            if not stat.S_ISFIFO(os.fstat(fd).st_mode):
                raise SystemExit('Invalid Stop pipe. Check the chopper-autotune folder.')
            os.write(fd, b'S')
        finally:
            os.close(fd)
    except OSError as error:
        if error.errno not in (errno.ENOENT, errno.ENXIO, errno.EPIPE):
            raise
        print('chopper-autotune: no active measurement to stop. Check progress before moving.')
    else:
        print('chopper-autotune: stop requested. Wait for recovery before moving.')


def _listen(fd):
    # One request only. A second Stop must not interrupt driver or heater cleanup.
    select.select([fd], [], [])
    if os.read(fd, 1) == b'S':
        os.kill(os.getpid(), signal.SIGTERM)


def finish_measurement():
    """End Stop handling before an autosave can start uploading files."""
    global _listener
    if _listener is not None:
        thread, fd, path = _listener
        _listener = None
        try:
            # A full pipe already has a Stop pending.
            try:
                os.write(fd, b'Q')
            except BlockingIOError:
                pass
            thread.join()
        finally:
            os.close(fd)
            path.unlink(missing_ok=True)


def _accept_stop(path):
    global _listener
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
    _listener = thread, fd, path


@contextmanager
def printer_lock(args):
    from .dataset import RESULTS_HOME
    offline = (args.command == 'analyze' and not (args.apply or args.save)
               and (args.no_html or not RESULTS_HOME.is_dir()))
    if args.command in ('status', 'compare', 'simulate') or getattr(args, 'dry_run', False) or offline:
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
                owner = active.read_text()
            except (OSError, UnicodeError):
                owner = ''
            name = ' (%s)' % owner if owner in (*MOTION, 'save', 'restore', 'analyze') else ''
            raise SystemExit('Another chopper command is running%s. Wait for it to finish.' % name) from None
        active.unlink(missing_ok=True)
        stop.unlink(missing_ok=True)
        try:
            with active.open('x') as out:
                out.write(args.command)
            if (args.command in MOTION and not getattr(args, 'save_last', False)
                    and (args.command not in ('verify', 'repeatability') or args.review is not None)):
                _accept_stop(stop)
            yield
        finally:
            finish_measurement()
            active.unlink(missing_ok=True)
    finally:
        os.close(fd)


if __name__ == '__main__':
    request_stop(Path.home() / 'printer_data/config/chopper-autotune')
