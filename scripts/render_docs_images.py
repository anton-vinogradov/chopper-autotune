"""Render the real GTK panel and Plotly reports on a simulated printer. See docs/IMAGES.md."""
import configparser
import gettext
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
PANEL_SIZE = (800, 480)
REPORT_SIZE = (1200, 640)


def prepare(home):
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(ROOT), str(ROOT / 'tests')]
    os.environ.update(HOME=str(home), LC_ALL='C.UTF-8', LANGUAGE='en', GDK_SCALE='1',
                      GDK_DPI_SCALE='1')
    for key in ('CHOPPER_STAGE', 'CHOPPER_SYNC', 'XDG_CONFIG_HOME', 'XDG_CACHE_HOME', 'XDG_DATA_HOME'):
        os.environ.pop(key, None)
    os.chdir(home)


def vibration(move):
    chip = move['chips']['tmc2209 ' + move['stepper']]
    speed = move['speed']
    peaks = 900 * math.exp(-((speed - 50) / 8)**2) + 3900 * math.exp(-((speed - 98) / 11)**2)
    return (450 + peaks) * (0.75 + 0.1 * (chip['tbl'] - 2)**2 + 0.25 * abs(chip['toff'] - 4))


def simulate(cfg):
    import pytest
    from chopper_autotune import collect
    from chopper_autotune.cli import main
    from test_klipper_front import SOURCES
    from test_rail import tune_through
    from test_verify_front import connect_printer, preview

    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(collect, 'require_current_klipper', lambda kl: None)
        printer = connect_printer(monkeypatch, SOURCES[-1], cfg)
        printer.front.vibration = vibration
        tune_through(printer, monkeypatch, ['--tbl', '0:3', '--toff', '2:8', '--hstrt', '5',
                                            '--hend', '0', '--no-raw'])
        for motor in 'AB':
            if main(preview(['verify', 'MOTOR=' + motor])):
                raise RuntimeError('Verify failed for ' + motor)
        if main(['analyze', 'MOTOR=A']):
            raise RuntimeError('Analyze failed')


def render_panel(home, output):
    import gi
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')
    from gi.repository import Gdk, GLib, Gtk
    from ks_includes.KlippyGtk import KlippyGtk
    from ks_includes.theme_manager import ThemeManager
    from klipperscreen.chopper import Panel
    from klipper_config import CFG, read_like_klipper
    from test_klipper_front import HOTEND, awd_cfg

    gettext.install('KlipperScreen')
    cfg = awd_cfg('voron-2209', twins=False) + '\n' + HOTEND
    printer = home / 'printer.cfg'
    printer.write_text(cfg)
    config = dict(read_like_klipper(printer, CFG))
    idle = SimpleNamespace(reset_timeout=lambda *_: None)
    screen = SimpleNamespace(width=PANEL_SIZE[0], height=PANEL_SIZE[1], vertical_mode=False,
                             theme='material-dark', files=None, wayland=False, panels={}, base_panel=None,
                             screensaver=idle, lock_screen=idle,
                             _config=SimpleNamespace(get_main_config=lambda: configparser.ConfigParser()['DEFAULT']),
                             printer=SimpleNamespace(get_config_section=lambda name: config.get(name, False),
                                                     get_stat=lambda *_: None))
    screen.gtk = KlippyGtk(screen)
    theme = ThemeManager(screen)
    theme.setup_gtk_settings()
    Gtk.Settings.get_default().set_property('gtk-enable-animations', False)
    theme.load_base_styles()
    theme.change_theme(screen.theme)
    panel = Panel(screen, 'Chopper')
    window = Gtk.Window()
    window.set_default_size(*PANEL_SIZE)
    window.add(panel.content)
    window.show()

    def capture(name):
        # Wait for the new layout to reach the X11 window before reading its pixels.
        loop = GLib.MainLoop()
        GLib.timeout_add(350, loop.quit)
        loop.run()
        if tuple(window.get_size()) != PANEL_SIZE:
            raise RuntimeError(f'{name} does not fit the screen')
        pixels = Gdk.pixbuf_get_from_window(window.get_window(), 0, 0, *PANEL_SIZE)
        pixels.savev(str(output / f'panel-{name}.png'), 'png', [], [])

    capture('main')
    panel.toggle_advanced(panel.advanced_button)
    capture('advanced')
    panel.toggle_advanced(panel.advanced_button)
    simulate(cfg)
    panel.refresh_operation(force=True)
    panel.show_results()
    capture('results')
    window.destroy()


def render_reports(home, output):
    from selenium import webdriver
    from selenium.webdriver.chrome.service import Service
    from selenium.webdriver.support.ui import WebDriverWait

    options = webdriver.ChromeOptions()
    if os.getuid() == 0:
        # Only the disposable container runs as root. There is no user namespace sandbox there.
        options.add_argument('--no-sandbox')
    for flag in ('--headless', '--disable-dev-shm-usage', '--disable-background-networking',
                 '--hide-scrollbars'):
        options.add_argument(flag)
    with webdriver.Chrome(service=Service('/usr/bin/chromedriver'), options=options) as browser:
        browser.execute_cdp_cmd('Network.enable', {})
        browser.execute_cdp_cmd('Network.setBlockedURLs', {'urls': ['http://*', 'https://*']})
        for name, run, scale in [('speed', '*_speed_x', 0.8), ('registers', '*[0-9]_x', 0.925)]:
            report, = home.rglob(run + '/report.html')
            width, height = REPORT_SIZE
            browser.execute_cdp_cmd('Emulation.setDeviceMetricsOverride', {
                'width': round(width / scale), 'height': round(height / scale),
                'deviceScaleFactor': scale, 'mobile': False})
            browser.get(report.as_uri())
            WebDriverWait(browser, 15).until(lambda b: b.execute_script("""
                const chart = document.querySelector('section .plotly');
                const toolbar = chart?.querySelector('.modebar-group');
                return chart && document.fonts.status === 'loaded' &&
                       chart.querySelector('.trace, .heatmaplayer image') &&
                       toolbar && getComputedStyle(toolbar).opacity === '0'
            """))
            if not browser.save_screenshot(str(output / f'report-{name}.png')):
                raise RuntimeError('Could not capture ' + name)


def main():
    if len(sys.argv) != 3 or not __debug__:
        raise SystemExit('Run python3 scripts/render_docs_images.py KLIPPERSCREEN NEW_OUTPUT_DIR')
    sys.path.append(str(Path(sys.argv[1]).resolve()))
    dest = Path(sys.argv[2]).absolute()
    if dest.exists() or dest.is_symlink():
        raise SystemExit(f'Choose a new directory. {dest} already exists.')
    with tempfile.TemporaryDirectory(dir=dest.parent) as tmp:
        home = Path(tmp)
        output = home / 'images'
        output.mkdir()
        prepare(home)
        with patch.object(socket.socket, 'connect', side_effect=RuntimeError('No printer access')):
            render_panel(home, output)
        render_reports(home, output)
        for image in output.glob('*.png'):
            subprocess.run(['optipng', '-quiet', str(image)], check=True)
        output.rename(dest)


if __name__ == '__main__':
    main()
