"""Regression tests for Stop (SIGTERM), ENOSPC during cleanup, and preflight motor state."""
from __future__ import annotations

import errno
import os
import signal
import sys

import pytest

import klipper_front
from chopper_autotune import collect, extruder, klippy
from chopper_autotune.cli import build_parser, main
from chopper_autotune.klippy import Klippy, KlippyError
from test_klipper_front import SOURCES, TUNED_HOTEND, awd_cfg, printer_cfg, require
from test_rail import chips


def _connect_cli(monkeypatch, source, cfg):
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    mk = klipper_front.FrontMoonraker(source, cfg)
    monkeypatch.setattr(klippy, 'Klippy', lambda path: mk.front)
    monkeypatch.setattr(klippy, 'find_socket', lambda explicit=None: '<front>')
    for mod_name in ('collect', 'find_speed', 'resonance_map', 'tune', 'extruder'):
        mod = __import__('chopper_autotune.' + mod_name, fromlist=['Klippy'])
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', lambda path: mk.front)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: '<front>')
    return mk


def _intercept_stdout(monkeypatch, trigger: str, action):
    real_stdout = sys.stdout
    fired = False

    class Intercept:
        def write(self, text):
            nonlocal fired
            if not fired and trigger in text:
                fired = True
                action(real_stdout, text)
                return len(text)
            return real_stdout.write(text)

        def flush(self):
            return real_stdout.flush()

        def fileno(self):
            return real_stdout.fileno()

    monkeypatch.setattr(sys, 'stdout', Intercept())


@pytest.mark.parametrize('source', SOURCES)
def test_sigterm_during_collect_restore_banner_still_restores_registers_and_homes(
        source, monkeypatch):
    cfg = printer_cfg(driver='2209').replace(
        'uart_pin: P30',
        'uart_pin: P30\ndriver_TBL: 2\ndriver_TOFF: 3\ndriver_HSTRT: 5\ndriver_HEND: 0',
    )
    mk = _connect_cli(monkeypatch, source, cfg)
    front = mk.front
    original = chips(front)

    def send_sigterm(real_stdout, text):
        real_stdout.write(text)
        os.kill(os.getpid(), signal.SIGTERM)

    _intercept_stdout(monkeypatch, 'Restoring baseline registers, homing', send_sigterm)
    with pytest.raises(SystemExit) as stopped:
        main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid',
              'TBL=1:1', 'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3',
              'ITERATIONS=1', 'VALIDATE=0', 'RAW=0'])
    assert stopped.value.code == 143
    assert chips(front) == original
    assert len(front.homings) == 2
    assert front.homings[-1]['chips'] == original


def test_enospc_during_restore_banner_still_restores_registers_and_homes(monkeypatch):
    cfg = printer_cfg(driver='2209').replace(
        'uart_pin: P30',
        'uart_pin: P30\ndriver_TBL: 2\ndriver_TOFF: 3\ndriver_HSTRT: 5\ndriver_HEND: 0',
    )
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    original = chips(front)
    disk_full = False

    real_stdout = sys.stdout

    class FullDiskStdout:
        def write(self, text):
            nonlocal disk_full
            if 'Restoring baseline registers, homing' in text:
                disk_full = True
            if disk_full:
                raise OSError(errno.ENOSPC, 'No space left on device')
            return real_stdout.write(text)

        def flush(self):
            if disk_full:
                raise OSError(errno.ENOSPC, 'No space left on device')
            return real_stdout.flush()

    monkeypatch.setattr(sys, 'stdout', FullDiskStdout())
    with pytest.raises(OSError) as err:
        main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid',
              'TBL=1:1', 'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3',
              'ITERATIONS=1', 'VALIDATE=0', 'RAW=0'])
    assert err.value.errno == errno.ENOSPC
    assert chips(front) == original
    assert len(front.homings) == 2
    assert front.homings[-1]['chips'] == original


@pytest.mark.parametrize('argv, banner', [
    (['find-speed', 'MOTOR=A', 'MIN_SPEED=90', 'MAX_SPEED=100', 'STEP=10', 'ITERATIONS=1'],
     'Restoring registers, homing'),
    (['map', 'MOTOR=A', 'MIN_SPEED=90', 'MAX_SPEED=100', 'STEP=10', 'ITERATIONS=1', 'RAW=0'],
     'Checking driver settings before homing'),
])
def test_sigterm_during_scan_and_map_restore_banners_still_homes_on_baseline(
        monkeypatch, argv, banner):
    cfg = printer_cfg(driver='2209').replace(
        'uart_pin: P30',
        'uart_pin: P30\nstealthchop_threshold: 999999',
    )
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    original = chips(front)

    def send_sigterm(real_stdout, text):
        real_stdout.write(text)
        os.kill(os.getpid(), signal.SIGTERM)

    _intercept_stdout(monkeypatch, banner, send_sigterm)
    with pytest.raises(SystemExit) as stopped:
        main(argv)
    assert stopped.value.code == 143
    assert chips(front) == original
    assert len(front.homings) == 2
    assert front.homings[-1]['chips'] == original


def test_unconfirmed_heater_shutdown_after_stop_warns_console_and_exits_with_failure(monkeypatch):
    hotend = TUNED_HOTEND.replace('min_temp: 0', 'min_temp: 0\nmin_extrude_temp: 200')
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(extra=hotend))
    front = mk.front
    front.heat = lambda t: front.sensors[0].callback(t, 100.0)

    def cancel_on_wait(seconds):
        raise SystemExit(143)

    monkeypatch.setattr(extruder, 'time',
                        type('Clock', (), {'sleep': staticmethod(cancel_on_wait),
                                           'monotonic': staticmethod(lambda: 0.0)}),
                        raising=False)
    real_gcode = Klippy.gcode

    def ignore_heater_off(client, script):
        if script == extruder.heat_script(0):
            return
        return real_gcode(client, script)

    monkeypatch.setattr(Klippy, 'gcode', ignore_heater_off)
    with pytest.raises(collect.RunStopped, match='Cannot confirm heater shutdown'):
        main(['extruder', 'YES=1', 'TEMP=210'])
    assert front.printer.objects['extruder'].target_temp == 210.0
    assert any('extruder FAILED:' in line and 'Cannot confirm heater shutdown' in line
               for line in front.console)


def test_failed_final_homing_after_stop_warns_console_and_stops_second_motor(monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    front = mk.front
    wait = Klippy.wait_for_sample
    stopped_once = False

    def stop_on_move(client, *args, **kwargs):
        nonlocal stopped_once
        if not stopped_once and len(front.moves) >= 1:
            stopped_once = True
            raise SystemExit(143)
        return wait(client, *args, **kwargs)

    real_gcode = Klippy.gcode

    def fail_closing_home(client, script):
        if stopped_once and script == 'G28 X Y':
            raise KlippyError('Endstop x still triggered')
        return real_gcode(client, script)

    monkeypatch.setattr(Klippy, 'wait_for_sample', stop_on_move)
    monkeypatch.setattr(Klippy, 'gcode', fail_closing_home)
    with pytest.raises(collect.GantryUnhomed, match='final homing failed'):
        main(['tune', 'MOTOR=AB', 'RAW=0',
              'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
    assert not any('stepper_y' in script and 'FORCE_MOVE' in script for script in front.scripts)
    assert any('tune FAILED:' in line and 'final homing failed' in line
               for line in front.console)


def test_stop_during_awd_preflight_disables_newly_enabled_motors_without_homing(monkeypatch):
    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], awd_cfg('voron-5160'))
    kl = front.connect()
    try:
        assert kl.stepper_states() == {
            'stepper_x': False, 'stepper_x1': False,
            'stepper_y': False, 'stepper_y1': False,
            'stepper_z': False,
        }
        monkeypatch.setattr(
            collect, 'time',
            type('Clock', (), {'sleep': staticmethod(lambda s: (_ for _ in ()).throw(SystemExit(143)))})(),
        )
        hw = collect.detect_hardware(kl, 'x')
        from chopper_autotune.rail import RailMove
        motion = RailMove(kl, hw, build_parser().parse_args(['collect', '--motor', 'a', '--speed', '98']))
        with pytest.raises(SystemExit) as stopped:
            motion.prepare()
        assert stopped.value.code == 143
        assert front.homings == [] and front.moves == []
        assert kl.stepper_states() == {
            'stepper_x': False, 'stepper_x1': False,
            'stepper_y': False, 'stepper_y1': False,
            'stepper_z': False,
        }
    finally:
        kl.close()


def test_stop_during_preflight_preserves_already_enabled_and_homed_motors(monkeypatch):
    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], printer_cfg(driver='2209'))
    kl = front.connect()
    try:
        kl.gcode('G28')
        assert kl.stepper_states()['stepper_x'] is True
        assert kl.stepper_states()['stepper_y'] is True
        assert set('xy') <= set(kl.homed_axes())
        monkeypatch.setattr(
            collect, 'time',
            type('Clock', (), {'sleep': staticmethod(lambda s: (_ for _ in ()).throw(SystemExit(143)))})(),
        )
        hw = collect.detect_hardware(kl, 'x')
        motion = collect.ForceMove(kl, hw)
        with pytest.raises(SystemExit) as stopped:
            motion.prepare()
        assert stopped.value.code == 143
        assert kl.stepper_states()['stepper_x'] is True
        assert kl.stepper_states()['stepper_y'] is True
        assert set('xy') <= set(kl.homed_axes())
    finally:
        kl.close()


def test_print_starting_during_preflight_poll_keeps_motors_enabled(monkeypatch):
    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], printer_cfg(driver='2209'))
    kl = front.connect()
    try:
        assert kl.stepper_states()['stepper_x'] is False
        printing = False
        monkeypatch.setattr(kl, 'is_printing', lambda: printing)

        def start_print(_seconds):
            nonlocal printing
            printing = True

        monkeypatch.setattr(
            collect, 'time',
            type('Clock', (), {'sleep': staticmethod(start_print)})(),
        )
        with pytest.raises(collect.PrinterBusy):
            collect.ThermalGuard(kl, kl.settings()).preflight()
        assert kl.stepper_states()['stepper_x'] is True
        assert kl.stepper_states()['stepper_y'] is True
    finally:
        kl.close()
