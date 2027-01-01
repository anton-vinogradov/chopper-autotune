"""Install, update or remove the single-printer integration from the printer host."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import re
import select
import shutil
import subprocess
import sys
import urllib.error

if sys.version_info < (3, 9):
    raise SystemExit('Chopper requires Python 3.9 or newer.')

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
try:
    from chopper_autotune import host_setup
    from chopper_autotune.moonraker import Moonraker, MoonrakerError
    from scripts import update
finally:
    sys.path.pop(0)


def config_dir():
    return Path.home() / 'printer_data/config'


def lock_directory(path, locks, message):
    if path in locks:
        if not os.path.samestat(path.stat(), os.fstat(locks[path])):
            raise RuntimeError('%s changed during setup.' % path)
        return
    # The downloader holds both locks while the new install.sh runs. Reuse
    # its open file descriptions, verifying the directory and lock each time.
    for number in os.environ.get('CHOPPER_LOCK_FDS', '').split():
        if os.path.samestat(path.stat(), os.fstat(int(number))):
            fd = os.dup(int(number))
            break
    else:
        fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    locks[path] = fd
    try:
        fcntl.flock(fd, fcntl.LOCK_NB | fcntl.LOCK_EX)
    except BlockingIOError:
        raise RuntimeError(message)


def lock_results(locks):
    lock_directory(config_dir(), locks, 'Another installer is running.')
    results = config_dir() / 'chopper-autotune'
    if results.exists() or results in locks:
        lock_directory(results, locks, 'A Chopper job is running. Wait for it to finish.')


@contextmanager
def install_lock():
    """Exclude other installers even before the first measurement directory exists."""
    locks = {}
    try:
        lock_results(locks)
        yield locks
    finally:
        for fd in reversed(locks.values()):
            os.close(fd)


def services(include_stopped=False):
    """Return loaded units, including inactive ones. An unknown state differs from stopped."""
    try:
        names = ['klipper*.service', 'kalico*.service', 'moonraker*.service', 'KlipperScreen*.service']
        if include_stopped:
            # Globs alone match only units already loaded in memory.
            names.extend(('klipper.service', 'kalico.service'))
        output = subprocess.check_output(
            ['systemctl', 'show', '-p', 'Id,LoadState,ActiveState,MainPID', *names],
            text=True, timeout=5, stderr=subprocess.DEVNULL)
    except (OSError, subprocess.SubprocessError):
        return {}
    units = {}
    for block in output.strip().split('\n\n'):
        fields = dict(line.split('=', 1) for line in block.splitlines() if '=' in line)
        name = fields.get('Id', '').removesuffix('.service')
        if fields.get('LoadState') != 'loaded':
            continue
        # klipper-backup uses full klipper-* unit names; bare klipper-backup remains a named printer.
        if name in ('klipper-backup-filewatch', 'klipper-backup-on-boot'):
            continue
        # KIAUH allows named instances as well as numbers. Its reserved
        # suffixes belong to helpers such as klipper_mcu and moonraker-obico.
        instance = re.fullmatch(r'(?:klipper|kalico|moonraker)(?:[_@-]([a-zA-Z0-9_-]+)|\d+)', name)
        helpers = ('mcu', 'obico', 'bambu', 'companion', 'hmi',
                   'telegram', 'telegram-bot', 'screen', 'timelapse')
        if instance and instance[1] not in helpers:
            raise RuntimeError('Found %s. Chopper supports one printer only.' % name)
        if name in ('klipper', 'kalico', 'moonraker', 'KlipperScreen'):
            units[name] = (fields.get('ActiveState'), int(fields.get('MainPID', -1)))
    return units


def restart_targets(moonraker, info):
    if not isinstance(info, dict) or info.get('state') != 'ready':
        raise RuntimeError('Klipper is not ready. Check its state in Moonraker.')
    firmware = host_setup.firmware()
    if not firmware:
        raise RuntimeError('Set KLIPPY_DIR to the active klippy directory containing extras.')
    klipper = Path(info['klipper_path'])
    if not klipper.is_absolute() or (klipper / 'klippy').resolve() != firmware:
        raise RuntimeError('Active firmware differs from %s. Check KLIPPY_DIR.' % firmware)
    config = config_dir()
    printer = Path(info['config_file'])
    roots = moonraker._request('GET', '/server/files/roots')
    configs = [Path(root['path']) for root in roots if root['name'] == 'config']
    if (not printer.is_absolute() or printer.parent.resolve() != config.resolve()
            or not printer.is_file() or len(configs) != 1 or not configs[0].is_absolute()
            or configs[0].resolve() != config.resolve()):
        raise RuntimeError('Klipper and Moonraker must both use %s.' % config)
    if printer.name != 'printer.cfg' and os.path.lexists(config / 'printer.cfg'):
        raise RuntimeError('Klipper loaded %s. Check the separate printer.cfg before setup.' % printer)

    units = services()
    active = {name: pid for name, (state, pid) in units.items() if state == 'active' and pid > 0}
    running = active.keys() & {'klipper', 'kalico'}
    if len(running) > 1:
        raise RuntimeError('Both Klipper and Kalico are running. Check the active instance.')
    if not running:
        return ()
    name = running.pop()
    if info['process_id'] != active[name]:
        raise RuntimeError('The %s service does not match the printer in Moonraker.' % name)
    if printer.name != 'printer.cfg' or not (config / 'moonraker.conf').is_file() or 'moonraker' not in active:
        return ()
    system = moonraker._request('GET', '/machine/system_info')['system_info']
    ids = system.get('instance_ids', {})
    if ids.get('klipper') != name or ids.get('moonraker') != 'moonraker':
        return ()
    if 'KlipperScreen' in active and (Path.home() / 'KlipperScreen/panels').is_dir():
        return name, 'moonraker', 'KlipperScreen'
    return name, 'moonraker'


class PrinterUnavailable(RuntimeError):
    """Moonraker could not provide a connection to the firmware."""


def require_idle():
    """Check the target and job state. An empty tuple allows setup but no automatic restart."""
    moonraker = Moonraker(timeout=2)
    try:
        info = moonraker._request('GET', '/printer/info')
    except MoonrakerError as error:
        cause = error.__cause__
        if isinstance(cause, urllib.error.HTTPError) and cause.code != 503:
            raise
        if isinstance(cause, urllib.error.URLError):
            raise PrinterUnavailable(str(error)) from error
        raise
    try:
        restart = restart_targets(moonraker, info)
        if moonraker.is_printing():
            raise RuntimeError('A print is active or paused. Wait for it to finish.')
    except (AttributeError, IndexError, KeyError, TypeError, ValueError) as error:
        raise RuntimeError('Incomplete printer or service status. Check Moonraker. %s' % error)
    if os.environ.get('CHOPPER_RESTART_FILE') and restart[:2] != ('klipper', 'moonraker'):
        raise RuntimeError('KIAUH needs one active klipper service and its Moonraker instance.')
    return restart


def confirm_stopped():
    """Offline repair requires an explicit request and a stopped firmware service."""
    units = services(include_stopped=True)
    firmware = [units[key] for key in ('klipper', 'kalico') if key in units]
    if firmware != [('inactive', 0)]:
        raise RuntimeError('Cannot confirm one stopped Klipper or Kalico service. Check systemctl.')
    return ()


def restart_consent():
    try:
        with open('/dev/tty', 'r', encoding='utf-8') as tty, open('/dev/tty', 'w') as prompt:
            print('Restart these services now? [y/N] (30 seconds) ', file=prompt, end='', flush=True)
            if select.select([tty], [], [], 30)[0]:
                return tty.readline().strip().lower() in ('y', 'yes')
            print('Timed out.', file=prompt)
    except OSError:
        pass
    return False


def restart_services(check_idle, restart, run):
    run(['sudo', '-v'], check=True)
    if not restart or check_idle() != restart:
        raise RuntimeError('Active services changed. Check them before restarting manually.')
    result = run(['sudo', '-n', 'systemctl', 'try-restart', *restart])
    current = services()
    failed = [name for name in restart if current.get(name, ('',))[0] != 'active']
    if result.returncode or failed:
        raise RuntimeError('Restart failed. Check systemctl status ' + ' '.join(failed or restart))
    print('Active after restart: ' + ', '.join(restart))


def finish(ready, args, check_idle):
    try:
        restart = check_idle()
    except (OSError, RuntimeError) as error:
        print('Setup finished. No services restarted. %s' % error)
        print('Review the files listed above. Restart manually when the printer is idle.')
        return
    if not ready or not restart:
        print('No services restarted. Check the configuration and active services first.')
        print('When idle, restart your firmware, Moonraker and KlipperScreen if installed.')
        return
    marker = os.environ.get('CHOPPER_RESTART_FILE')
    if marker and args.no_restart:
        with open(marker, 'x', encoding='utf-8') as out:
            out.write('\n'.join(restart) + '\n')
        return
    print('When idle, run: sudo systemctl try-restart ' + ' '.join(restart))
    if (args.no_restart or 'CI' in os.environ or os.environ.get('CHOPPER_SMOKE_THROWAWAY') == '1'
            or not (args.restart or restart_consent())):
        print('No services restarted.')
        return
    restart_services(check_idle, restart, run=subprocess.run)


def environment(check_idle):
    # 32-bit Raspberry Pi OS wheels can need OpenBLAS. Pip may still work if apt fails.
    if shutil.which('apt-get') and shutil.which('sudo'):
        for args in (['update'], ['install', '-y', 'python3-venv', 'libopenblas-dev']):
            if subprocess.run(['sudo', 'apt-get', *args]).returncode:
                print('WARNING: apt-get %s failed. Trying the Python environment anyway.' % args[0])
            check_idle()
    venv = ROOT / '.venv'
    print('Preparing the Python environment in', venv, flush=True)
    subprocess.run([sys.executable, '-m', 'venv', '--system-site-packages', venv], check=True)
    pip = venv / 'bin/pip'
    subprocess.run([pip, 'install', '-q', '--upgrade', 'pip', 'setuptools'], check=True)
    check_idle()
    subprocess.run([pip, 'install', '-e', ROOT], check=True)
    subprocess.run([venv / 'bin/python', '-I', '-c', 'import numpy, plotly, chopper_autotune.cli'],
                   cwd='/', check=True)
    subprocess.run([venv / 'bin/chopper-autotune', '--help'], cwd='/',
                   stdout=subprocess.DEVNULL, check=True)
    print('Python environment ready in', venv)


def configure(args, repo, check_idle, locks):
    if args.action == 'install':
        try:
            environment(check_idle)
            check_idle()
        except (OSError, RuntimeError, subprocess.SubprocessError):
            print('Setup stopped before writing configurations. Review the environment, then '
                  'retry when idle with bash ~/chopper-autotune/install.sh --no-restart', file=sys.stderr)
            raise
        (config_dir() / 'chopper-autotune').mkdir(exist_ok=True)
        lock_results(locks)
    else:
        check_idle()
    ready = host_setup.setup(args.action, repo=repo)
    print('Chopper integration %s.' % ('installed' if args.action == 'install' else 'removed'))
    if args.action == 'install':
        print('The running firmware may still report its previous settings.', flush=True)
        try:
            subprocess.run([ROOT / '.venv/bin/python', ROOT / 'check.py', '--host-only'], check=True)
        except (OSError, subprocess.SubprocessError) as error:
            print('WARNING: Host diagnostics failed.', error)
        print('After restarting Klipper, wait ten seconds and check for macro conflicts before running any command.')
        print('Check custom includes too. See docs/SETUP.md#macro-name-conflicts.')
    finish(ready, args, check_idle)


def check_paths(repo, action):
    writable = [config_dir()]
    if action in ('install', 'update'):
        host_setup.setup('check', repo=repo)
        writable.extend([host_setup.firmware() / 'extras', repo if repo.exists() else repo.parent])
        if (repo / '.venv').exists():
            writable.append(repo / '.venv')
    panels = Path.home() / 'KlipperScreen/panels'
    if panels.is_dir():
        writable.append(panels)
    for path in writable:
        if not path.is_dir() or not os.access(path, os.W_OK | os.X_OK):
            raise RuntimeError('Cannot write to %s. Check permissions for the printer user.' % path)


def run(args):
    if os.geteuid() == 0:
        raise RuntimeError('Run as the printer user without sudo.')
    if not shutil.which('git'):
        raise RuntimeError('Install Git first.')
    if not config_dir().is_dir():
        raise RuntimeError('Expected a single printer in ~/printer_data/config.')
    target = Path.home() / 'chopper-autotune'
    if target.is_symlink() and not target.exists():
        raise RuntimeError('Broken link at %s. Restore its target first.' % target)
    repo = target.resolve()
    # KIAUH calls the freshly downloaded uninstall.sh. A previous release
    # could restart Klipper without asking, even with --no-restart.
    remove = args.action == 'uninstall' and bool(os.environ.get('CHOPPER_RESTART_FILE'))
    download = args.action == 'update' or remove
    if not download and repo != ROOT:
        raise RuntimeError('The macros require ~/chopper-autotune. Link it to %s first.' % ROOT)
    print('Do not start a print or queue jobs during setup.', flush=True)
    with install_lock() as locks:
        check_paths(repo, args.action)
        probe = require_idle
        try:
            initial = probe()
        except PrinterUnavailable as error:
            local = args.no_restart and not download and not os.environ.get('CHOPPER_LOCK_FDS')
            if not local or os.environ.get('CHOPPER_CONFIRM_STOPPED') != '1':
                raise RuntimeError('%s. Check Moonraker. For repair with stopped firmware, '
                                   'see docs/SETUP.md.' % error)
            probe = confirm_stopped
            initial = probe()
            print('Repairing locally without Moonraker or restarts.')

        def check_idle():
            lock_results(locks)
            now = probe()
            if now != initial:
                raise RuntimeError('The active services changed during setup. Check them first.')
            return now

        if download:
            if not initial:
                raise RuntimeError('Cannot confirm one active firmware and Moonraker instance. '
                                   'Check the service names and paths in docs/SETUP.md.')
            update.prepare(repo, remove, check_idle)
            if target.resolve() != repo:
                raise RuntimeError('The link at %s changed. Check its target.' % target)
        if args.action == 'update':
            env = dict(os.environ, CHOPPER_LOCK_FDS=' '.join(map(str, locks.values())))
            flags = ['--no-restart'] if args.no_restart else ['--restart'] if args.restart else []
            subprocess.run(['bash', repo / 'install.sh', *flags], pass_fds=tuple(locks.values()),
                           env=env, check=True)
        else:
            configure(args, repo, check_idle, locks)


def main():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('action', choices=('install', 'uninstall', 'update'))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--no-restart', action='store_true')
    mode.add_argument('--restart', action='store_true')
    args = parser.parse_args()
    script = {'install': 'install.sh', 'uninstall': 'uninstall.sh', 'update': 'get.sh'}[args.action]
    try:
        run(args)
    except (OSError, RuntimeError, subprocess.SubprocessError, ValueError, SystemExit) as error:
        print('%s stopped: %s' % (script, error), file=sys.stderr)
        raise SystemExit(1)


if __name__ == '__main__':
    main()
