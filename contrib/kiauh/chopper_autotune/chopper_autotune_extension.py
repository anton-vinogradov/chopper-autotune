"""Connect KIAUH's instance discovery and command runner to the Chopper installer."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import tempfile

from components.klipper.klipper import Klipper
from components.moonraker.moonraker import Moonraker
from core.logger import Logger
from extensions.base_extension import BaseExtension
from utils.fs_utils import get_data_dir
from utils.input_utils import get_confirm
from utils.instance_utils import get_instances
from utils.sys_utils import run

PROJECT = 'https://github.com/anton-vinogradov/chopper-autotune'
SETUP = PROJECT + '/blob/main/docs/SETUP.md#choose-a-command'


def _target() -> Path:
    printers = get_instances(Klipper)
    servers = get_instances(Moonraker)
    if len(printers) != 1 or len(servers) != 1:
        raise RuntimeError('Chopper requires exactly one Klipper and one Moonraker instance.')
    printer, server = printers[0], servers[0]
    data = Path.home() / 'printer_data'
    config = data / 'config'
    # KIAUH v6 derives Moonraker's base directory from the Klipper service.
    # Check Moonraker's own service file too.
    if (printer.suffix or server.suffix or server.port not in (None, 7125)
            or get_data_dir(Moonraker, '') != data
            or printer.cfg_file != config / 'printer.cfg'
            or server.cfg_file != config / 'moonraker.conf'
            or not printer.cfg_file.is_file() or not server.cfg_file.is_file()):
        raise RuntimeError('Expected klipper.service and moonraker.service on port 7125 '
                           'with printer.cfg and moonraker.conf in ~/printer_data/config.')
    klippy = (printer.klipper_dir / 'klippy').resolve()
    kalico = Path.home() / 'kalico/klippy'
    if (not (klippy / 'extras').is_dir()
            or ((kalico / 'extras').is_dir() and kalico.resolve() != klippy)
            or Path(os.environ.get('KLIPPY_DIR', klippy)).expanduser().resolve() != klippy):
        raise RuntimeError('Cannot identify a single active klippy/extras directory. '
                           'Check Klipper and Kalico paths.')
    return klippy


def _download(source: Path) -> None:
    # An existing checkout might have local edits, even to uninstall.sh.
    url = PROJECT + '.git'
    run(['git', 'clone', '--branch', 'main', '--single-branch', '--depth', '1',
         '--no-tags', url, str(source)], check=True)

    def git(*args):
        return run(['git', '-C', str(source), *args], check=True,
                   text=True, stdout=subprocess.PIPE).stdout.strip()

    if (Path(git('rev-parse', '--show-toplevel')).resolve() != source.resolve()
            or git('remote', 'get-url', '--all', 'origin') != url
            or git('rev-parse', 'HEAD') != git('rev-parse', 'refs/remotes/origin/main')
            or git('status', '--porcelain', '--untracked-files=all')):
        raise RuntimeError('Could not verify the downloaded Chopper main branch.')


def _restart(source: Path, env: dict) -> None:
    ready = Path(env['CHOPPER_RESTART_FILE'])
    if (not ready.is_file() or 'CI' in env or env.get('CHOPPER_SMOKE_THROWAWAY') == '1'
            or not sys.stdin.isatty()):
        Logger.print_warn('No automatic restart. Review the installer output before restarting manually.')
        return
    services = ready.read_text().splitlines()
    if services not in (['klipper', 'moonraker'], ['klipper', 'moonraker', 'KlipperScreen']):
        raise RuntimeError('Cannot match the active services to KIAUH. Check them before restarting.')
    if not get_confirm(f"Restart {', '.join(services)} now?", default_choice=False):
        Logger.print_info('When the printer is idle, run sudo systemctl try-restart ' + ' '.join(services))
        return
    # Keep temporary installer imports out of the long-running menu process.
    helper = Path(__file__).with_name('restart.py')
    run([sys.executable, '-IB', str(helper), str(source), *services], env=env, check=True)


class ChopperAutotuneExtension(BaseExtension):
    def install_extension(self, **kwargs) -> None:
        self._apply('Install')

    def update_extension(self, **kwargs) -> None:
        self._apply('Update')

    def remove_extension(self, **kwargs) -> None:
        self._apply('Remove')

    def _apply(self, action: str) -> None:
        step = action
        try:
            if sys.version_info < (3, 9) or os.geteuid() == 0:
                raise RuntimeError('Run KIAUH as the printer user with Python 3.9 or newer.')
            klippy = _target()
            Logger.print_warn('Keep the printer idle and the print queue empty until setup finishes.')
            if action == 'Remove' and not get_confirm(
                    'Remove Chopper integration and keep measurements and backups?',
                    default_choice=False):
                return
            if action != 'Install' and not (Path.home() / 'chopper-autotune').is_dir():
                raise RuntimeError('No ~/chopper-autotune checkout. Choose Install first.')
            with tempfile.TemporaryDirectory(prefix='chopper-') as temp:
                source = Path(temp) / 'source'
                _download(source)
                if _target() != klippy:
                    raise RuntimeError('The firmware changed during download. Check the active instance.')
                ready = Path(temp) / 'services'
                env = dict(os.environ, KLIPPY_DIR=str(klippy), CHOPPER_RESTART_FILE=str(ready))
                if action == 'Remove':
                    command = [sys.executable, '-IB', str(source / 'scripts/installer.py'), 'remove']
                else:
                    command = ['bash', str(source / 'scripts/get.sh')]
                run([*command, '--no-restart'], env=env, check=True)
                if action == 'Remove':
                    Logger.print_info('Kept ~/chopper-autotune, the shared shell module, backups '
                                      'and ~/printer_data/config/chopper-autotune/ with all measurements.')
                step = 'Restart'
                _restart(source, env)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            Logger.print_error(f'{step} stopped. {exc}')
            Logger.print_info(f'Review the output above. For manual setup with KLIPPY_DIR see {SETUP}')
