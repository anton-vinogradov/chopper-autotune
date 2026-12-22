"""Render the real GTK panel and Plotly reports on a simulated printer. See docs/IMAGES.md."""
import gettext
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
PANEL_SIZE = (800, 480)
REPORT_SIZE = (1200, 720)


def prepare(home):
    sys.dont_write_bytecode = True
    sys.path[:0] = [str(ROOT), str(ROOT / 'tests')]
    os.environ.update(HOME=str(home), LC_ALL='C.UTF-8', LANGUAGE='en', GDK_SCALE='1',
                      GDK_DPI_SCALE='1')
    for key in ('CHOPPER_STAGE', 'CHOPPER_SYNC', 'XDG_CONFIG_HOME', 'XDG_CACHE_HOME', 'XDG_DATA_HOME'):
        os.environ.pop(key, None)
    os.chdir(home)


def make_vibration():
    counts = {}

    def jitter(stepper, speed, distance, count):
        key = f'{stepper}:{speed}:{distance:.2f}:{count}'.encode()
        unit = int.from_bytes(hashlib.blake2s(key, digest_size=4).digest(), 'big') / 0xFFFFFFFF
        return 1.0 + 0.014 * (2.0 * unit - 1.0)

    def vibration(move):
        stepper = move['stepper']
        slot = (stepper, move['speed'])
        counts[slot] = counts.get(slot, 0) + 1
        chip = move['chips']['tmc2209 ' + stepper]
        speed = move['speed']
        direction = 0.985 if move.get('distance', 1) > 0 else 1.015
        if stepper == 'stepper_x':
            peaks = (1050 * math.exp(-((speed - 52) / 7.5) ** 2)
                     + 3950 * math.exp(-((speed - 96) / 10.5) ** 2))
            factor = (0.56 + 0.16 * (chip['tbl'] - 1) ** 2
                      + 0.24 * abs(chip['toff'] - 4) + 0.03 * abs(chip['hstrt'] - 5))
        elif stepper == 'stepper_y':
            peaks = (1150 * math.exp(-((speed - 58) / 8.0) ** 2)
                     + 3600 * math.exp(-((speed - 104) / 11.0) ** 2))
            factor = (0.60 + 0.15 * (chip['tbl'] - 2) ** 2
                      + 0.22 * abs(chip['toff'] - 4) + 0.03 * abs(chip['hstrt'] - 5))
        else:
            peaks = 1800 * math.exp(-((speed - 5) / 1.8) ** 2)
            factor = (0.68 + 0.14 * (chip['tbl'] - 1) ** 2
                      + 0.20 * abs(chip['toff'] - 4) + 0.03 * abs(chip['hstrt'] - 4))
        return (430 + peaks) * factor * direction * jitter(
            stepper, speed, move.get('distance', 0.0), counts[slot])

    return vibration


def simulate(home, cfg, on_reviewed):
    import pytest
    from chopper_autotune import analyze, belts, collect, dataset, extruder, moonraker, tune
    from chopper_autotune.cli import build_parser, main
    from test_klipper_front import SOURCES
    from test_rail import tune_through
    from test_verify_front import connect_printer, preview

    response = make_vibration()
    with pytest.MonkeyPatch.context() as monkeypatch:
        monkeypatch.setattr(collect, 'require_current_klipper', lambda kl: None)
        printer = connect_printer(monkeypatch, SOURCES[-1], cfg)
        printer.front.vibration = response
        for module in (analyze, moonraker, tune):
            monkeypatch.setattr(module, 'Moonraker', lambda url=None: printer)
        belts.save_state(114.0, 113.0)
        tune_through(printer, monkeypatch, ['--tbl', '0:3', '--toff', '2:8', '--hstrt', '4:5',
                                            '--hend', '0', '--no-raw'])
        for motor in 'AB':
            if main(preview(['verify', 'MOTOR=' + motor])):
                raise RuntimeError('Verify failed for ' + motor)
        if main(['analyze', 'MOTOR=A']):
            raise RuntimeError('Analyze failed')

        on_reviewed()

        review = json.loads((dataset.RESULTS_HOME / 'review.json').read_text(encoding='utf-8'))
        if main(['save', 'MOTOR=AB', 'REVIEW=' + review['id']]):
            raise RuntimeError('Save failed for AB')
        printer.front.vibration = response
        for flags in (['--speed', '5', '--tbl', '1:2', '--toff', '3:5', '--hstrt', '4:5',
                       '--hend', '0', '--save', '--yes'],
                      ['--demo', '--yes']):
            kl = printer.front.connect()
            try:
                if extruder.extruder_tune(kl, build_parser().parse_args(['extruder', *flags])):
                    raise RuntimeError('Extruder run failed: ' + ' '.join(flags))
            finally:
                kl.close()
            printer.front.vibration = response
        (home / 'printer.cfg').write_text(printer.files['printer.cfg'], encoding='utf-8')


def printer_sections(printer_path, cfg_macros):
    from klipper_config import read_like_klipper
    sections = dict(read_like_klipper(printer_path, cfg_macros))
    sections.setdefault('heater_bed', {'max_temp': '120', 'sensor_type': 'PT1000'})
    return sections


def render_panel(home, output):
    import gi
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')
    from fakes.runtime import FakePrinter, FakeScreen
    from gi.repository import Gdk, GLib, Gtk
    from panels.base_panel import BasePanel
    from klipperscreen.chopper import Panel
    from klipper_config import CFG
    from test_klipper_front import HOTEND, awd_cfg

    gettext.install('KlipperScreen', names=['gettext', 'ngettext'])
    cfg = awd_cfg('voron-2209', twins=False).replace('run_current: 0.8', 'run_current: 1.1') + '\n' + HOTEND
    printer_path = home / 'printer.cfg'
    printer_path.write_text(cfg, encoding='utf-8')

    def reload_printer(fake_printer):
        fake_printer.config = printer_sections(printer_path, CFG)
        fake_printer._build()
        fake_printer.temp_devices = None
        fake_printer.set_stat('extruder', {'temperature': 27.0, 'target': 0})
        fake_printer.set_stat('heater_bed', {'temperature': 25.0, 'target': 0})

    fake_printer = FakePrinter(config=printer_sections(printer_path, CFG))
    fake_printer.get_config_section = lambda name: fake_printer.config.get(name, False)
    reload_printer(fake_printer)
    screen = FakeScreen(width=PANEL_SIZE[0], height=PANEL_SIZE[1], font_size='medium',
                        theme='material-dark', printer=fake_printer)
    screen.wayland = False
    screen.state.printer_name = 'CoreXY ·'
    screen._cur_panels = ['main_menu', 'chopper']

    screen.theme_manager.setup_gtk_settings()
    Gtk.Settings.get_default().set_property('gtk-enable-animations', False)
    screen.load_base_styles()
    screen.change_theme(screen.theme)

    with patch.object(BasePanel, 'update_time',
                      lambda self: self.control['time'].set_text('19:42 ') or False):
        host = BasePanel(screen, 'Chopper')
    host.set_ks_printer_cfg(screen.state.printer_name)
    screen.base_panel = host
    host.show_titlebar_items()
    host.process_update('notify_status_update', fake_printer.data)

    panel = Panel(screen, 'Chopper')
    host.add_content(panel)

    window = Gtk.Window()
    window.set_default_size(*PANEL_SIZE)
    window.resize(*PANEL_SIZE)
    window.add(host.main_grid)
    window.show_all()

    def capture(name):
        # Wait for the new layout to reach the X11 window before reading its pixels.
        loop = GLib.MainLoop()
        GLib.timeout_add(350, loop.quit)
        loop.run()
        if tuple(window.get_size()) != PANEL_SIZE:
            raise RuntimeError(f'{name} does not fit the screen: {window.get_size()}')
        pixels = Gdk.pixbuf_get_from_window(window.get_window(), 0, 0, *PANEL_SIZE)
        pixels.savev(str(output / f'panel-{name}.png'), 'png', [], [])

    def capture_results():
        panel.refresh_operation(force=True)
        panel.show_results()
        capture('results')

    simulate(home, cfg, on_reviewed=capture_results)

    reload_printer(fake_printer)
    panel.hide_results()
    panel.refresh_operation(force=True)
    panel.show_status(None)
    capture('main')

    panel.toggle_advanced(panel.advanced_button)
    capture('advanced')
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
        for name, run, scale in [('speed', '*_speed_x', 0.96), ('registers', '*[0-9]_x', 1.05)]:
            report, = home.rglob(run + '/report.html')
            width, height = REPORT_SIZE
            browser.execute_cdp_cmd('Emulation.setDeviceMetricsOverride', {
                'width': round(width / scale), 'height': round(height / scale),
                'deviceScaleFactor': scale, 'mobile': False})
            browser.get(report.as_uri())
            WebDriverWait(browser, 15).until(lambda b: b.execute_script("""
                return window.Plotly && document.fonts.status === 'loaded' &&
                       document.querySelector('section .plotly .trace, section .plotly .heatmaplayer image')
            """))
            browser.set_script_timeout(15)
            error = browser.execute_async_script("""
                const done = arguments[arguments.length - 1];
                document.head.insertAdjacentHTML('beforeend', `
                    <style>
                        .modebar-container, .modebar { display: none !important; }
                        section ~ section { display: none !important; }
                        body { max-width: none !important; padding: 14px 18px !important; }
                        header, section { padding: 16px 22px !important; margin-bottom: 12px !important; }
                    </style>
                `);
                const plots = Array.from(document.querySelectorAll('.js-plotly-plot'));
                Promise.all(plots.map(el => Plotly.Plots.resize(el)))
                    .then(() => done(null), err => done(String(err)));
            """)
            if error:
                raise RuntimeError('Could not resize ' + name + ': ' + error)
            browser.execute_cdp_cmd('Input.dispatchMouseEvent', {'type': 'mouseMoved', 'x': 2, 'y': 2})
            WebDriverWait(browser, 15).until(lambda b: b.execute_script("""
                const plot = document.querySelector('section .js-plotly-plot');
                const card = document.querySelector('section');
                return plot && card && plot.clientWidth > card.clientWidth - 80 &&
                       document.getAnimations().length === 0
            """))
            if not browser.save_screenshot(str(output / f'report-{name}.png')):
                raise RuntimeError('Could not capture ' + name)


def main():
    if len(sys.argv) != 3 or not __debug__:
        raise SystemExit('Run python3 scripts/render_docs_images.py KLIPPERSCREEN NEW_OUTPUT_DIR')
    ks_root = Path(sys.argv[1]).resolve()
    sys.path.extend([str(ks_root), str(ks_root / 'tests')])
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
