"""Regression tests for Stop (SIGTERM), ENOSPC during cleanup, and preflight motor state."""
from __future__ import annotations

import errno
import os
import signal
import sys

import pytest

import klipper_front
from chopper_autotune import analyze, collect, current, dataset, demo, extruder, jobs, klippy, tune
from chopper_autotune.cli import build_parser, main
from chopper_autotune.klippy import Klippy, KlippyError
from test_klipper_front import HOTEND, SOURCES, TUNED_HOTEND, awd_cfg, printer_cfg, require
from test_rail import chips, own_cfg


def _connect_cli(monkeypatch, source, cfg):
    require(source)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    mk = klipper_front.FrontMoonraker(source, cfg)
    for mod in (tune, analyze):
        monkeypatch.setattr(mod, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(klippy, 'Klippy', lambda path: mk.front)
    monkeypatch.setattr(klippy, 'find_socket', lambda explicit=None: '<front>')
    for mod_name in ('collect', 'find_speed', 'resonance_map', 'tune', 'extruder', 'demo',
                     'verify', 'repeatability', 'belts', 'current', 'envelope'):
        mod = __import__('chopper_autotune.' + mod_name, fromlist=['Klippy'])
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', lambda path: mk.front)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: '<front>')
    return mk


def _fifo_stop():
    listener = jobs._listener[0]
    jobs.request_stop(dataset.RESULTS_HOME)
    listener.join(timeout=5)
    assert not listener.is_alive()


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


def test_stop_during_sigterm_handler_restore_aborts_tune_before_motor_b_and_autosave(monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    real_signal = signal.signal
    outer_handler = []
    stopped_at = []

    def intercept_signal(signum, handler):
        if signum == signal.SIGTERM:
            if not outer_handler:
                outer_handler.append(handler)
            elif handler is outer_handler[0] and not stopped_at:
                stopped_at.append(len(front.moves))
                _fifo_stop()
        return real_signal(signum, handler)

    try:
        monkeypatch.setattr(signal, 'signal', intercept_signal)
        with pytest.raises(SystemExit) as stopped:
            main(['tune', 'MOTOR=AB', 'RAW=0', 'SAVE=1',
                  'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
        assert stopped.value.code == 143
        assert stopped_at and len(front.moves) == stopped_at[0]
        assert {m['stepper'] for m in front.moves} == {'stepper_x'}
        assert not mk.uploads and not mk.restarts
    finally:
        real_signal(signal.SIGTERM, previous)


def test_stop_entering_extruder_restore_after_m105_error_still_turns_heater_off(monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(extra=HOTEND))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    real_output = Klippy.gcode_output
    monkeypatch.setattr(
        Klippy, 'gcode_output',
        lambda client, script: [] if script == 'M105' else real_output(client, script),
    )
    fired = []
    real_restore = extruder.restore_extruder

    def traced_restore(*args, **kwargs):
        if not fired:
            fired.append(front.printer.objects['extruder'].target_temp)
            _fifo_stop()
        return real_restore(*args, **kwargs)

    monkeypatch.setattr(extruder, 'restore_extruder', traced_restore)
    try:
        with pytest.raises(SystemExit):
            main(['extruder', '--speed', '5', '--temp', '210', '--yes',
                  '--tbl', '2', '--toff', '4', '--hstrt', '0', '--hend', '3'])
        assert fired == [210]
        assert front.printer.objects['extruder'].target_temp == 0
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_single_motor_demo_defers_stop_entering_restore_until_registers_and_homing_finish(
        monkeypatch):
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    original = front.chips['tmc2209 stepper_x'].chopper()
    previous = signal.getsignal(signal.SIGTERM)
    fired = []
    real_restore = collect.ForceMove.restore

    def traced_restore(self, *args, **kwargs):
        if not fired:
            fired.append(front.chips['tmc2209 stepper_x'].chopper())
            _fifo_stop()
        return real_restore(self, *args, **kwargs)

    monkeypatch.setattr(collect.ForceMove, 'restore', traced_restore)
    try:
        with pytest.raises(SystemExit) as stopped:
            main(['demo', 'MOTOR=A', 'SPEED=60', '--report', '--iterations', '2'])
        assert stopped.value.code == 143
        assert fired and front.moves
        assert front.chips['tmc2209 stepper_x'].chopper() == original
        assert len(front.homings) == 2
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_restore_failure_after_run_error_reports_unrestored_hardware_first_and_run_cause(
        monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], own_cfg('voron-5160'))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    capture = collect.capture_stream
    attempts = 0

    def always_overflow(hw, script, duration, check=None):
        nonlocal attempts
        res = capture(hw, script, duration, check=check)
        if not script.startswith('G4 '):
            attempts += 1
            hw.kl.overflows += 1
        return res

    monkeypatch.setattr(collect, 'capture_stream', always_overflow)
    real_gcode = Klippy.gcode
    refused_write = False

    def fail_x1_restore(client, script):
        nonlocal refused_write
        if attempts >= 8 and 'SET_TMC_FIELD STEPPER=stepper_x1' in script and not refused_write:
            refused_write = True
            raise KlippyError('Failed to restore x1')
        return real_gcode(client, script)

    monkeypatch.setattr(Klippy, 'gcode', fail_x1_restore)
    try:
        with pytest.raises(collect.RegistersStuck) as stopped:
            main(['find-speed', 'MOTOR=A', 'MIN_SPEED=20', 'MAX_SPEED=120', 'STEP=2',
                  'ITERATIONS=1'])
        assert refused_write and len(front.homings) == 1
        msg = str(stopped.value)
        assert msg.index('DUMP_TMC') < msg.index('consecutive moves')
        assert any('DUMP_TMC' in line and 'consecutive moves' in line for line in front.console)
    finally:
        signal.signal(signal.SIGTERM, previous)


@pytest.mark.parametrize('awd,pre_enabled', [
    (False, ()),
    (True, ()),
    (True, ('stepper_x', 'stepper_y1')),
], ids=['2-motors-off', '4-motors-off', '4-motors-partial'])
def test_stop_before_preflight_enable_returns_restores_initial_motor_states(
        monkeypatch, awd, pre_enabled):
    cfg = awd_cfg('voron-5160') if awd else printer_cfg(driver='2209')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    for name in pre_enabled:
        front.run('SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % name)
    before = dict(front.status({'stepper_enable': None})['stepper_enable']['steppers'])
    real_gcode = Klippy.gcode
    fired = []

    def stop_on_enable(client, script):
        res = real_gcode(client, script)
        if 'SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1' in script and not fired:
            fired.append(dict(front.status({'stepper_enable': None})['stepper_enable']['steppers']))
            _fifo_stop()
        return res

    monkeypatch.setattr(Klippy, 'gcode', stop_on_enable)
    try:
        with pytest.raises(SystemExit) as stopped:
            main(['tune', 'MOTOR=AB', 'RAW=0'])
        assert stopped.value.code == 143
        assert fired and not front.homings
        after = dict(front.status({'stepper_enable': None})['stepper_enable']['steppers'])
        assert after == before
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_stop_during_preflight_with_unreadable_print_status_keeps_motors_and_warns_owner(
        monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    unreadable = False

    def print_state(_kl):
        if unreadable:
            raise KlippyError('objects/query timed out')
        return False

    monkeypatch.setattr(Klippy, 'is_printing', print_state)
    sleep = collect.time.sleep

    def lose_status_and_stop(seconds):
        nonlocal unreadable
        if seconds == collect.PREFLIGHT_SEC:
            unreadable = True
            _fifo_stop()
        return sleep(seconds)

    monkeypatch.setattr(collect.time, 'sleep', lose_status_and_stop)
    try:
        with pytest.raises(collect.RunStopped) as stopped:
            main(['tune', 'MOTOR=AB', 'RAW=0'])
        assert not front.homings
        states = front.status({'stepper_enable': None})['stepper_enable']['steppers']
        assert sum(bool(v) for v in states.values()) == 4
        assert 'printing' in str(stopped.value).lower()
        assert any('printing' in line.lower() for line in front.console)
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_stop_on_verify_early_overflow_return_holds_sigterm_until_registers_and_homing_restore(
        monkeypatch):
    from test_rail import tune_through
    from test_verify_front import PLAN, SECTION, preview
    cfg = printer_cfg(driver='2209').replace(
        'uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\nstealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    tune_through(mk, monkeypatch, ['--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
    front.moves.clear()
    front.homings.clear()
    original = front.chips[SECTION].chopper()
    cmd = preview(PLAN)
    real_capture = collect.capture_stream
    real_restore = collect.restore_drivers
    fired = []

    def bad_candidate_stream(hw, script, duration, check=None):
        res = real_capture(hw, script, duration, check=check)
        if 'FORCE_MOVE' in script and front.chips[SECTION].chopper()['toff'] != original['toff']:
            hw.kl.overflows += 1
        return res

    def stop_entering_restore(*args, **kwargs):
        if not fired:
            fired.append(front.chips[SECTION].chopper())
            _fifo_stop()
        return real_restore(*args, **kwargs)

    monkeypatch.setattr(collect, 'capture_stream', bad_candidate_stream)
    monkeypatch.setattr(collect, 'restore_drivers', stop_entering_restore)
    try:
        with pytest.raises(SystemExit) as stopped:
            main(cmd)
        assert stopped.value.code == 143
        assert fired and fired[0]['toff'] != original['toff']
        assert front.chips[SECTION].chopper() == original
        assert len(front.homings) == 2
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_unconfirmed_heater_shutdown_after_klipper_shutdown_surfaces_both_causes_in_console(
        monkeypatch):
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(extra=HOTEND))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    real_gcode = Klippy.gcode
    real_info = Klippy.info
    stalled = False

    def stall_sample(_client, *_args, **_kwargs):
        nonlocal stalled
        stalled = True
        raise KlippyError('accelerometer stream stalled')

    def shutdown_info(client):
        if stalled:
            return {'state': 'shutdown', 'state_message': 'TMC driver reports error\nPrinter is shutdown'}
        return real_info(client)

    def reject_after_shutdown(client, script):
        if stalled and not script.startswith('M118 '):
            raise KlippyError('Printer is shutdown')
        return real_gcode(client, script)

    monkeypatch.setattr(Klippy, 'wait_for_sample', stall_sample)
    monkeypatch.setattr(Klippy, 'info', shutdown_info)
    monkeypatch.setattr(Klippy, 'gcode', reject_after_shutdown)
    try:
        with pytest.raises(collect.HeaterStuck) as stopped:
            main(['extruder', '--speed', '5', '--temp', '210', '--yes',
                  '--tbl', '2', '--toff', '4', '--hstrt', '0', '--hend', '3'])
        assert 'Check the hotend target' in str(stopped.value)
        assert 'TMC driver reports error' in str(stopped.value)
        assert any('Check the hotend target' in line for line in front.console)
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_stop_boundary_reply_matches_autosave_outcome_right_after_quit_byte(monkeypatch):
    import subprocess
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    previous = signal.getsignal(signal.SIGTERM)
    real_write = os.write
    replies = []

    def intercept_quit(fd, payload):
        res = real_write(fd, payload)
        if payload == b'Q' and not replies:
            proc = subprocess.run(
                [sys.executable, '-c',
                 'import sys; from pathlib import Path; from chopper_autotune.jobs import request_stop; '
                 'request_stop(Path(sys.argv[1]))', str(dataset.RESULTS_HOME)],
                text=True, capture_output=True, check=True, timeout=5)
            replies.append(proc.stdout.strip())
        return res

    monkeypatch.setattr(os, 'write', intercept_quit)
    try:
        try:
            rc = main(['tune', 'MOTOR=AB', 'RAW=0', 'SAVE=1',
                       'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
        except SystemExit as exc:
            rc = exc.code
        assert replies
        if 'stop requested.' in replies[0]:
            assert rc == 143 and not mk.uploads and not mk.restarts
        else:
            assert 'no active measurement' in replies[0]
            assert rc == 0 and 'printer.cfg' in mk.uploads and mk.restarts == 1
    finally:
        signal.signal(signal.SIGTERM, previous)


@pytest.mark.parametrize('status', ['standby', 'printing', 'unknown'])
def test_stop_during_pre_homing_settings_read_restores_initial_motors_or_leaves_print_untouched(
        monkeypatch, status):
    from types import SimpleNamespace
    from chopper_autotune import rail
    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    front.run('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1')
    before = [s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on]
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    real_home = collect.home_xy
    real_settings = Klippy.settings
    at_stop = []

    def stop_on_home_settings(client):
        reply = real_settings(client)
        if not at_stop:
            state['state'] = status
            at_stop.append([s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on])
            _fifo_stop()
        return reply

    def wrapped_home(kl, script, **kwargs):
        with monkeypatch.context() as patch:
            patch.setattr(Klippy, 'settings', stop_on_home_settings)
            return real_home(kl, script, **kwargs)

    monkeypatch.setattr(collect, 'home_xy', wrapped_home)
    monkeypatch.setattr(rail, 'home_xy', wrapped_home)
    try:
        with pytest.raises(SystemExit):
            main(['tune', 'MOTOR=AB', 'RAW=0'])
        assert at_stop and not front.homings and not front.moves
        after = [s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on]
        assert after == (before if status == 'standby' else at_stop[0])
    finally:
        signal.signal(signal.SIGTERM, previous)


@pytest.mark.parametrize('cmd,at_preflight', [
    (['belts'], True),
    (['belts', 'SHOW=A'], True),
    (['current', 'MOTOR=A', '--yes'], False),
    (['envelope', 'MOTOR=A', '--yes'], False),
    (['demo', 'MOTOR=AB'], False),
    (['belts', 'SWEEP=1', '--yes'], False),
    (['map', 'MOTOR=A', '--yes', 'RAW=0'], False),
])
def test_stop_before_first_home_under_print_takeover_neither_homes_nor_disables_motors(
        monkeypatch, cmd, at_preflight):
    from types import SimpleNamespace
    from chopper_autotune import belts, current, envelope, resonance_map
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    previous = signal.getsignal(signal.SIGTERM)
    if cmd[0] == 'belts':
        front.run('SET_KINEMATIC_POSITION Z=10 SET_HOMED=Z')
    front.run('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(demo, 'known_speed', lambda _axis: 60)
    at_stop = []

    if at_preflight:
        real_sleep = collect.time.sleep

        def takeover_sleep(seconds):
            if seconds == collect.PREFLIGHT_SEC and not at_stop:
                state['state'] = 'printing'
                at_stop.append([s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on])
                _fifo_stop()
            return real_sleep(seconds)

        monkeypatch.setattr(collect.time, 'sleep', takeover_sleep)
    else:
        real_home = collect.home_xy
        real_settings = Klippy.settings

        def stop_on_settings(client):
            reply = real_settings(client)
            if not at_stop:
                state['state'] = 'printing'
                at_stop.append([s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on])
                _fifo_stop()
            return reply

        def wrapped_home(kl, script, **kwargs):
            with monkeypatch.context() as patch:
                patch.setattr(Klippy, 'settings', stop_on_settings)
                return real_home(kl, script, **kwargs)

        for mod in (collect, current, envelope, demo, resonance_map, belts):
            if hasattr(mod, 'home_xy'):
                monkeypatch.setattr(mod, 'home_xy', wrapped_home)

    try:
        with pytest.raises(SystemExit):
            main(cmd)
        assert at_stop and not front.homings and not front.moves
        after = [s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items() if on]
        assert after == at_stop[0]
    finally:
        signal.signal(signal.SIGTERM, previous)


@pytest.mark.parametrize('point', ['before_restore', 'during_home_settings', 'status_lost'])
def test_final_homing_takeover_keeps_motors_and_coordinates_and_marks_cleanup_incomplete(
        monkeypatch, point):
    from types import SimpleNamespace
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg())
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    real_home = collect.home_xy
    real_restore = collect.restore_drivers
    real_settings = Klippy.settings
    snapshot = []

    def trigger():
        if not snapshot:
            front.run('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1\n'
                      'SET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=1')
            state['state'] = 'unknown' if point == 'status_lost' else 'printing'
            steppers = sorted(
                s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
                if on
            )
            axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
            snapshot.append((steppers, axes))

    def on_restore(kl, *args, **kwargs):
        if point == 'before_restore':
            trigger()
        return real_restore(kl, *args, **kwargs)

    def on_settings(kl):
        res = real_settings(kl)
        trigger()
        return res

    def on_home(kl, script, **kwargs):
        if not front.homings or point == 'before_restore':
            return real_home(kl, script, **kwargs)
        with monkeypatch.context() as patch:
            patch.setattr(Klippy, 'settings', on_settings)
            return real_home(kl, script, **kwargs)

    monkeypatch.setattr(collect, 'restore_drivers', on_restore)
    monkeypatch.setattr(collect, 'home_xy', on_home)

    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=2:2', 'TOFF=4:4',
              'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0', 'RAW=0'])
    assert exc.value.code != 0
    assert len(snapshot) == 1 and len(front.homings) == 1
    after_steppers = sorted(
        s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
        if on
    )
    after_axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    assert (after_steppers, after_axes) == snapshot[0]
    manifests = list(dataset.RESULTS_HOME.rglob('manifest.json'))
    assert len(manifests) == 1 and not dataset.load_json(manifests[0]).get('cleanup_complete')


@pytest.mark.parametrize('point', ['after_first_move', 'after_last_move'])
def test_print_takeover_during_verify_halts_motion_and_keeps_save_blocked(monkeypatch, point):
    from types import SimpleNamespace
    from test_rail import tune_through
    from test_verify_front import PLAN, preview
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\n'
                                'stealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    tune_through(mk, monkeypatch,
                 ['--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
    front.moves.clear()
    front.homings.clear()
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    cmd = preview(PLAN)
    real_capture = collect.capture_stream
    target_move = 1 if point == 'after_first_move' else 48
    fired = []

    def capture_with_takeover(hw, script, duration, check=None):
        ans = real_capture(hw, script, duration, check=check)
        if 'FORCE_MOVE' in script and len(front.moves) == target_move and not fired:
            state['state'] = 'printing'
            fired.append(len(front.moves))
        return ans

    monkeypatch.setattr(collect, 'capture_stream', capture_with_takeover)
    with pytest.raises(SystemExit) as verify_exc:
        main(cmd)
    assert verify_exc.value.code != 0
    assert fired == [target_move] and len(front.moves) == target_move
    assert len(front.homings) == 1
    pending = dataset.load_json(dataset.RESULTS_HOME / 'review.json')
    assert 'A' in pending.get('verify_unfinished', '')

    state['state'] = 'standby'
    with pytest.raises(SystemExit) as save_exc:
        main(['save', 'MOTOR=A'])
    assert save_exc.value.code != 0
    assert not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('point', ['after_approach', 'before_release'])
def test_belt_show_stops_strokes_and_preserves_motors_when_print_takes_over(monkeypatch, point):
    from types import SimpleNamespace
    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    front.run('SET_KINEMATIC_POSITION Z=10 SET_HOMED=Z')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    real_gcode = Klippy.gcode
    snapshot = []

    def gcode_with_takeover(kl, script):
        ans = real_gcode(kl, script)
        if 'G1 X' in script and not snapshot:
            is_approach = script.startswith('G90')
            if is_approach == (point == 'after_approach'):
                state['state'] = 'printing'
                steppers = sorted(
                    s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
                    if on
                )
                axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
                snapshot.append((steppers, axes, len(front.head_moves)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_takeover)
    with pytest.raises(SystemExit) as exc:
        main(['belts', 'SHOW=A'])
    assert exc.value.code != 0
    assert len(snapshot) == 1
    expected_steppers, expected_axes, expected_moves = snapshot[0]
    after_steppers = sorted(
        s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
        if on
    )
    after_axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    assert len(front.head_moves) == expected_moves
    assert after_steppers == expected_steppers and after_axes == expected_axes


@pytest.mark.parametrize('mode', ['tune', 'demo'])
def test_extruder_takeover_during_heating_turns_off_heater_without_extruding_or_disabling_motor(
        monkeypatch, mode):
    from types import SimpleNamespace
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(extra=TUNED_HOTEND))
    front = mk.front
    front.run('SET_STEPPER_ENABLE STEPPER=extruder ENABLE=1')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    heater = front.printer.objects['extruder']
    baseline = front.chips['tmc2209 extruder'].chopper()
    real_heat = front.heat
    switched = []

    def advance_with_takeover(eventtime):
        if heater.target_temp and not switched:
            state['state'] = 'printing'
            switched.append(heater.target_temp)
        real_heat(eventtime)

    front.heat = advance_with_takeover
    argv = ['extruder', 'SPEED=5', '--yes']
    argv += ['DEMO=1'] if mode == 'demo' else ['TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=2:4']
    with pytest.raises(SystemExit) as exc:
        main(argv)
    assert exc.value.code != 0
    assert switched == [200] and not front.moves
    assert heater.target_temp == 0
    assert front.chips['tmc2209 extruder'].chopper() == baseline
    assert front.status({'stepper_enable': None})['stepper_enable']['steppers']['extruder']


def test_stop_right_before_fifo_close_matches_autosave_outcome(monkeypatch):
    import subprocess
    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    previous = signal.getsignal(signal.SIGTERM)
    real_write, real_close = os.write, os.close
    pipe_fds = []
    replies = []

    def track_quit(fd, payload):
        if payload == b'Q' and not pipe_fds:
            pipe_fds.append(fd)
        return real_write(fd, payload)

    def intercept_close(fd):
        if pipe_fds == [fd]:
            pipe_fds.append(None)
            proc = subprocess.run(
                [sys.executable, '-c',
                 'import sys; from pathlib import Path; from chopper_autotune.jobs import request_stop; '
                 'request_stop(Path(sys.argv[1]))', str(dataset.RESULTS_HOME)],
                text=True, capture_output=True, check=True, timeout=5)
            replies.append(proc.stdout.strip())
        return real_close(fd)

    monkeypatch.setattr(os, 'write', track_quit)
    monkeypatch.setattr(os, 'close', intercept_close)
    try:
        try:
            rc = main(['tune', 'MOTOR=AB', 'RAW=0', 'SAVE=1',
                       'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
        except SystemExit as exc:
            rc = exc.code
        assert len(pipe_fds) == 2 and len(replies) == 1
        if 'stop requested.' in replies[0]:
            assert rc == 143 and not mk.uploads and mk.restarts == 0
        else:
            assert 'no active measurement' in replies[0]
            assert rc == 0 and 'printer.cfg' in mk.uploads and mk.restarts == 1
    finally:
        signal.signal(signal.SIGTERM, previous)


@pytest.mark.parametrize('phase', ['before_close', 'after_close'])
def test_preopened_stop_client_is_rejected_once_measurement_finishes(tmp_path, monkeypatch, phase):
    import subprocess
    import time as host_time
    opened_flag = tmp_path / 'opened'
    proceed_flag = tmp_path / 'proceed'
    client_code = """
import os, sys, time
from pathlib import Path
from chopper_autotune import jobs

home = Path(sys.argv[1])
opened = Path(sys.argv[2])
proceed = Path(sys.argv[3])
real_open = os.open

def slow_open(path, flags, *rest):
    fd = real_open(path, flags, *rest)
    if Path(path).name == '.stop':
        opened.write_text('1')
        deadline = time.monotonic() + 5.0
        while not proceed.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
    return fd

os.open = slow_open
jobs.request_stop(home)
"""
    args = build_parser().parse_args(['tune', '--save'])
    with jobs.printer_lock(args):
        proc = subprocess.Popen(
            [sys.executable, '-c', client_code,
             str(dataset.RESULTS_HOME), str(opened_flag), str(proceed_flag)],
            text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            deadline = host_time.monotonic() + 5.0
            while not opened_flag.exists() and host_time.monotonic() < deadline:
                host_time.sleep(0.01)
            assert opened_flag.exists()

            if phase == 'before_close':
                real_close = os.close
                target_fd = jobs._listener[1]
                out_holder = []

                def close_with_preopened_client(fd):
                    if fd == target_fd and not out_holder:
                        proceed_flag.write_text('1')
                        out, err = proc.communicate(timeout=5)
                        assert proc.returncode == 0, err
                        out_holder.append(out.strip())
                    return real_close(fd)

                monkeypatch.setattr(os, 'close', close_with_preopened_client)
                jobs.finish_measurement()
                reply = out_holder[0]
            else:
                jobs.finish_measurement()
                proceed_flag.write_text('1')
                out, err = proc.communicate(timeout=5)
                assert proc.returncode == 0, err
                reply = out.strip()

            if 'stop requested.' in reply:
                assert jobs.stop_requested()
            else:
                assert 'no active measurement' in reply
                assert not jobs.stop_requested()
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()


def _install_csv_accel(front, tmp_path):
    active = {}

    def cmd_accel_measure(gcmd):
        name = gcmd.get('NAME', 'raw')
        if name not in active:
            active[name] = front.toolhead.print_time
            gcmd.respond_info('accelerometer measurements started')
            return
        start = active.pop(name)
        end = max(start + 1.5, front.toolhead.print_time)
        out = tmp_path / ('adxl345-%s.csv' % name)
        out.write_text('#time,accel_x,accel_y,accel_z\n' + ''.join(
            '%.6f,%.1f,0.0,0.0\n' % (start + i * (end - start) / 400.0, -10.0 if i % 2 else 10.0)
            for i in range(401)
        ))
        gcmd.respond_info('Writing raw accelerometer data to %s file' % out)

    front.gcode.register_command('ACCELEROMETER_MEASURE', cmd_accel_measure)


@pytest.mark.parametrize('scenario', [
    'collect_stream',
    'collect_csv',
    'collect_retry',
    'verify',
    'belts_axes',
    'demo',
    'find_speed',
])
def test_print_start_during_queue_drain_prevents_next_move_across_tools(
        tmp_path, monkeypatch, scenario):
    from types import SimpleNamespace
    from test_rail import tune_through
    from test_verify_front import PLAN, preview

    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\n'
                                'stealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    if scenario == 'collect_csv':
        _install_csv_accel(front, tmp_path)
    elif scenario == 'verify':
        tune_through(mk, monkeypatch,
                     ['--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
        front.moves.clear()
        front.homings.clear()
        front.scripts.clear()
    elif scenario == 'belts_axes':
        front.run('SET_KINEMATIC_POSITION Z=10 SET_HOMED=Z')
    elif scenario == 'demo':
        monkeypatch.setattr(demo, 'known_speed', lambda axis: 98)

    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')

    commands = {
        'collect_stream': ['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=1:1',
                           'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1',
                           'VALIDATE=0', 'RAW=0'],
        'collect_csv': ['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=1:1',
                        'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1',
                        'VALIDATE=0', 'RAW=0', 'CSV=1'],
        'collect_retry': ['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=1:1',
                          'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1',
                          'VALIDATE=0', 'RAW=0'],
        'verify': preview(PLAN) if scenario == 'verify' else [],
        'belts_axes': ['belts'],
        'demo': ['demo', 'MOTOR=A', 'ROUNDS=1', 'REPEATS=1'],
        'find_speed': ['find-speed', 'MOTOR=A', 'MIN_SPEED=90', 'MAX_SPEED=100',
                       'STEP=10', 'ITERATIONS=1', 'RAW=0'],
    }

    real_gcode = Klippy.gcode
    real_capture = collect.capture_stream
    real_csv = collect.capture_csv
    real_samples = Klippy.samples_between
    armed = []
    boundary = []
    overflowed = []

    def fail_first_move_with_overflow(kl, start, end):
        data = real_samples(kl, start, end)
        if scenario == 'collect_retry' and len(front.moves) == 1 and not overflowed:
            overflowed.append(1)
            kl.overflows += 1
        return data

    def watch_stream(hw, script, duration, check=None):
        if ('FORCE_MOVE' in script or 'G1 X-3' in script) and (
                scenario != 'collect_retry' or len(front.moves) == 1):
            armed.append(script)
        return real_capture(hw, script, duration, check)

    def watch_csv(hw, name, script, min_span_sec=0.0, *rest):
        if 'FORCE_MOVE' in script:
            armed.append(script)
        return real_csv(hw, name, script, min_span_sec, *rest)

    def watch_gcode(kl, script):
        ans = real_gcode(kl, script)
        if armed and not boundary and (script == 'M400' or script.startswith('M400\n')):
            state['state'] = 'printing'
            boundary.append((len(front.moves), len(front.head_moves)))
        return ans

    monkeypatch.setattr(Klippy, 'samples_between', fail_first_move_with_overflow)
    monkeypatch.setattr(collect, 'capture_stream', watch_stream)
    monkeypatch.setattr(collect, 'capture_csv', watch_csv)
    monkeypatch.setattr(Klippy, 'gcode', watch_gcode)

    with pytest.raises(SystemExit) as exc:
        main(commands[scenario])
    assert exc.value.code != 0
    assert len(boundary) == 1
    assert (len(front.moves), len(front.head_moves)) == boundary[0]


@pytest.mark.parametrize('busy_state', ['printing', 'paused', 'unknown'])
def test_print_start_during_belt_show_homing_prevents_approach_move_and_preserves_motors(
        monkeypatch, busy_state):
    from types import SimpleNamespace
    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    front.run('SET_KINEMATIC_POSITION Z=10 SET_HOMED=Z')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    real_gcode = Klippy.gcode
    snapshot = []

    def gcode_with_homing_takeover(kl, script):
        ans = real_gcode(kl, script)
        if 'G28 X Y' in script and not snapshot:
            state['state'] = busy_state
            steppers = sorted(
                s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
                if on
            )
            axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
            snapshot.append((steppers, axes, len(front.head_moves)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_homing_takeover)
    with pytest.raises(SystemExit) as exc:
        main(['belts', 'SHOW=A'])
    assert exc.value.code != 0
    assert len(snapshot) == 1
    expected_steppers, expected_axes, expected_moves = snapshot[0]
    after_steppers = sorted(
        s for s, on in front.status({'stepper_enable': None})['stepper_enable']['steppers'].items()
        if on
    )
    after_axes = front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    assert len(front.head_moves) == expected_moves
    assert after_steppers == expected_steppers and after_axes == expected_axes


@pytest.mark.parametrize('tool', ['collect', 'verify', 'demo', 'find_speed'])
def test_print_start_during_baseline_leaves_untouched_drivers_free_of_register_writes(
        monkeypatch, tool):
    from types import SimpleNamespace
    from test_rail import tune_through
    from test_verify_front import PLAN, preview

    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\n'
                                'stealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    if tool == 'verify':
        tune_through(mk, monkeypatch,
                     ['--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
        front.moves.clear()
        front.homings.clear()
        front.scripts.clear()
    elif tool == 'demo':
        monkeypatch.setattr(demo, 'known_speed', lambda axis: 98)

    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    commands = {
        'collect': ['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=1:1',
                    'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1',
                    'VALIDATE=0', 'RAW=0'],
        'verify': preview(PLAN) if tool == 'verify' else [],
        'demo': ['demo', 'MOTOR=A', 'ROUNDS=1', 'REPEATS=1'],
        'find_speed': ['find-speed', 'MOTOR=A', 'MIN_SPEED=90', 'MAX_SPEED=100',
                       'STEP=10', 'ITERATIONS=1', 'RAW=0'],
    }
    real_capture = collect.capture_stream
    boundary = []

    def capture_with_baseline_takeover(hw, script, duration, check=None):
        ans = real_capture(hw, script, duration, check)
        if 'G4 P' in script and not boundary:
            state['state'] = 'printing'
            boundary.append(len(front.scripts))
        return ans

    monkeypatch.setattr(collect, 'capture_stream', capture_with_baseline_takeover)
    with pytest.raises(SystemExit) as exc:
        main(commands[tool])
    assert exc.value.code != 0
    assert len(boundary) == 1 and not front.moves
    writes = [s for s in front.scripts[boundary[0]:] if s.startswith('SET_')]
    assert not writes


def test_failed_register_restore_during_print_takeover_warns_console_and_blocks_save(monkeypatch):
    from contextlib import redirect_stderr, redirect_stdout
    from types import SimpleNamespace

    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\n'
                                'stealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    chip = front.chips['tmc2209 stepper_x']
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_with_failed_restore(kl, script):
        if boundary and script.startswith('SET_TMC_FIELD STEPPER=stepper_x FIELD=tbl'):
            raise KlippyError('register timeout')
        ans = real_gcode(kl, script)
        if 'FORCE_MOVE' in script and not boundary:
            state['state'] = 'printing'
            boundary.append((len(front.console), chip.field('toff')))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_failed_restore)
    home = dataset.RESULTS_HOME
    home.mkdir(exist_ok=True, parents=True)
    stage = home / '.launch.test'
    monkeypatch.setenv('CHOPPER_STAGE', str(stage))
    with stage.open('w') as stream, redirect_stdout(stream), redirect_stderr(stream):
        with pytest.raises(SystemExit) as exc:
            main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid', 'TBL=1:1',
                  'TOFF=4:4', 'HSTRT=0:0', 'HEND=3:3', 'ITERATIONS=1',
                  'VALIDATE=0', 'RAW=0'])
    assert exc.value.code != 0
    assert len(boundary) == 1 and len(front.moves) == 1 and chip.field('toff') == 4
    console_after = front.console[boundary[0][0]:]
    assert any('DUMP_TMC' in line and 'register timeout' in line for line in console_after)
    assert 'register timeout' in (home / 'collect.log').read_text()
    manifests = list(home.rglob('manifest.json'))
    assert len(manifests) == 1 and dataset.load_json(manifests[0]).get('cleanup_complete') is False

    state['state'] = 'standby'
    with pytest.raises(SystemExit) as save_exc:
        main(['save', 'MOTOR=A'])
    assert save_exc.value.code != 0 and not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('tool', ['collect', 'find-speed', 'tune'])
def test_rail_prepare_print_takeover_restores_mesh_coordinates_and_accel_without_motion(
        monkeypatch, tool):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, awd_cfg, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    prior = limits_in_force(front)
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_with_prepare_takeover(kl, script):
        ans = real_gcode(kl, script)
        if 'G28 X Y' in script and 'M400' in script and not boundary:
            assert not mesh.loaded
            state['state'] = 'printing'
            boundary.append((len(front.scripts), len(front.head_moves), len(front.homings)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_prepare_takeover)
    options = {
        'collect': ['SPEED=60', 'TBL=1:1', 'TOFF=3:4', 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'],
        'find-speed': ['MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10', 'ITERATIONS=1'],
        'tune': ['TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'],
    }
    with pytest.raises(SystemExit) as exc:
        main([tool, 'MOTOR=A', 'RAW=0'] + options[tool])
    assert exc.value.code != 0
    assert len(boundary) == 1
    s_idx, m_count, h_count = boundary[0]
    assert len(front.head_moves) == m_count and len(front.homings) == h_count
    assert not any('ENABLE=0' in s for s in front.scripts[s_idx:])
    assert mesh.loaded == 'default' and limits_in_force(front) == prior
    assert not mk.uploads and not mk.restarts


@pytest.mark.parametrize('fault', ['stop', 'restore_error', 'busy_restore_error'])
def test_rail_prepare_handles_stop_and_restore_failure(monkeypatch, fault):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, awd_cfg, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    prior = limits_in_force(front)
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_with_prepare_fault(kl, script):
        if boundary and 'BED_MESH_PROFILE LOAD="default"' in script and 'error' in fault:
            raise KlippyError('mesh reload failed')
        ans = real_gcode(kl, script)
        if 'G28 X Y' in script and 'M400' in script and not boundary:
            boundary.append((len(front.console), len(front.head_moves)))
            if fault == 'busy_restore_error':
                state['state'] = 'printing'
            else:
                raise SystemExit(143)
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_prepare_fault)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    assert len(boundary) == 1
    c_idx, m_count = boundary[0]
    assert len(front.head_moves) == m_count
    if fault == 'stop':
        assert exc.value.code == 143
        assert mesh.loaded == 'default' and limits_in_force(front) == prior
        assert front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == ''
    else:
        assert exc.value.code != 0 and isinstance(exc.value.code, str)
        assert any('mesh reload failed' in line or 'bed_mesh' in line
                   for line in front.console[c_idx:])


@pytest.mark.parametrize('stage', ['prepare', 'mid_run'])
def test_rail_prepare_print_takeover_with_print_owned_settings_warns_console_and_blocks_save(
        monkeypatch, stage):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, awd_cfg
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_with_print_owned_accel(kl, script):
        ans = real_gcode(kl, script)
        trigger = ('G28 X Y' in script and 'M400' in script if stage == 'prepare'
                   else len(front.head_moves) >= 3 and script.startswith('G1 X') and 'M400' in script)
        if trigger and not boundary:
            state['state'] = 'printing'
            assert front.run('M204 S3200') is None
            boundary.append((len(front.scripts), len(front.head_moves),
                             len(front.homings), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_print_owned_accel)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    assert exc.value.code != 0
    assert len(boundary) == 1
    s_idx, m_count, h_count, c_idx = boundary[0]
    assert len(front.head_moves) == m_count and len(front.homings) == h_count
    after_scripts = front.scripts[s_idx:]
    non_console = [line.strip() for s in after_scripts for line in s.splitlines()
                   if line.strip() and not line.startswith(('RESPOND ', 'M118 ', 'M117 '))]
    assert not non_console
    assert front.status({'toolhead': ['max_accel']})['toolhead']['max_accel'] == 3200.0
    console_after = '\n'.join(front.console[c_idx:])
    assert 'bed_mesh' in console_after and 'G90' in console_after and 'check' in console_after.lower()
    if stage == 'mid_run':
        assert 'DUMP_TMC' in console_after
    manifests = list(dataset.RESULTS_HOME.rglob('manifest.json'))
    assert len(manifests) == 1 and dataset.load_json(manifests[0]).get('cleanup_complete') is False

    state['state'] = 'standby'
    if stage == 'mid_run':
        with pytest.raises(SystemExit) as save_exc:
            main(['save', 'MOTOR=A'])
        assert save_exc.value.code != 0
    else:
        assert main(['save', 'MOTOR=A']) == 0
        with pytest.raises(SystemExit) as analyze_exc:
            main(['analyze', 'DATASET=' + str(manifests[0].parent), 'SAVE=1', 'NO_HTML=1'])
        assert analyze_exc.value.code != 0
    assert not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_calibrate_rechecks_print_status_after_get_position(monkeypatch, tool):
    from types import SimpleNamespace
    import klipper_front
    from chopper_autotune import envelope
    from test_klipper_front import require, run_tool

    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], printer_cfg())
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    real_output = Klippy.gcode_output
    boundary = []

    def output_with_takeover(kl, script):
        ans = real_output(kl, script)
        if 'M400\nGET_POSITION' in script and not boundary:
            state['state'] = 'printing'
            boundary.append(len(front.head_moves))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', output_with_takeover)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    with pytest.raises(collect.PrinterBusy):
        run_tool(front, handler, [tool, '--motor', 'a', '--yes'])
    assert boundary == [len(front.head_moves)]


@pytest.mark.parametrize('case', ['before_first_write', 'second_motor_untouched'])
def test_current_tracks_dirty_current_per_motor_from_write_attempt(monkeypatch, case):
    from types import SimpleNamespace
    import klipper_front
    from test_klipper_front import require, run_tool

    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], printer_cfg())
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    chip_x = front.chips['tmc2209 stepper_x']
    chip_y = front.chips['tmc2209 stepper_y']
    initial_x, initial_y = chip_x.field('irun'), chip_y.field('irun')
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_with_takeover(kl, script):
        ans = real_gcode(kl, script)
        if case == 'before_first_write' and 'G90\nG1 X' in script and ' F6000\nM400' in script and not boundary:
            state['state'] = 'printing'
            assert front.run('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.55') is None
            boundary.append((len(front.scripts), chip_x.field('irun')))
        elif (case == 'second_motor_untouched' and chip_x.field('irun') < initial_x
              and script.count('G1 X') == 2 and not boundary):
            state['state'] = 'printing'
            assert front.run('SET_TMC_CURRENT STEPPER=stepper_y CURRENT=0.55') is None
            boundary.append((len(front.scripts), chip_y.field('irun')))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_with_takeover)
    motor_arg = 'a' if case == 'before_first_write' else 'ab'
    with pytest.raises(collect.PrinterBusy):
        run_tool(front, current.current_tune, ['current', '--motor', motor_arg, '--yes'])
    assert len(boundary) == 1
    s_idx, print_irun = boundary[0]
    writes = [s for s in front.scripts[s_idx:] if 'SET_TMC_CURRENT' in s]
    if case == 'before_first_write':
        assert not writes and chip_x.field('irun') == print_irun and print_irun != initial_x
    else:
        assert any('STEPPER=stepper_x' in s for s in writes)
        assert not any('STEPPER=stepper_y' in s for s in writes)
        assert chip_x.field('irun') == initial_x
        assert chip_y.field('irun') == print_irun and print_irun != initial_y


@pytest.mark.parametrize('scenario', [
    'otpw_and_printing',
    'disable_read_error',
    'standby_overheat',
    'printing_without_overheat',
])
def test_overheat_verifies_motor_state_and_preserves_priority(monkeypatch, capsys, scenario):
    from types import SimpleNamespace

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa'))
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    chip = front.chips['tmc5160 stepper_x1']
    real_gcode = Klippy.gcode
    real_states = Klippy.stepper_states
    boundary = []

    def gcode_hook(kl, script):
        if script.startswith('G4 P') and not boundary:
            if scenario != 'printing_without_overheat':
                chip.reads['DRV_STATUS'] = chip.fields.all_fields['DRV_STATUS']['otpw']
            if scenario in ('otpw_and_printing', 'printing_without_overheat'):
                state['state'] = 'printing'
            boundary.append((len(front.console), len(front.head_moves)))
        return real_gcode(kl, script)

    def states_hook(kl):
        if boundary and scenario == 'disable_read_error':
            raise KlippyError('stepper_enable status unavailable')
        return real_states(kl)

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(Klippy, 'stepper_states', states_hook)
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    out = capsys.readouterr().out
    assert len(boundary) == 1
    c_idx, m_count = boundary[0]
    assert len(front.head_moves) == m_count and not mk.uploads and not mk.restarts
    console_lines = front.console[c_idx:]
    enabled = front.status({'stepper_enable': None})['stepper_enable']['steppers']
    xy_on = [n for n, active in enabled.items() if active and n.startswith(('stepper_x', 'stepper_y'))]

    if scenario == 'printing_without_overheat':
        assert not isinstance(exc.value, collect.DriverTooHot)
        assert len(xy_on) == 4
        assert not [line for line in console_lines if 'overheat' in line.lower()]
        return

    assert isinstance(exc.value, collect.DriverTooHot)
    overheat_console = [line for line in console_lines if 'overheat' in line.lower()]
    assert overheat_console and any('stepper_x1' in line and 'otpw' in line for line in overheat_console)
    if scenario == 'standby_overheat':
        assert not xy_on
        assert any('motors off' in line.lower() for line in overheat_console)
    elif scenario == 'otpw_and_printing':
        assert len(xy_on) == 4
        assert all('motors off' not in line.lower() for line in overheat_console)
        assert 'stepper_x1' in out and 'otpw' in out and 'motors off' not in out.lower()
    else:
        assert all('motors off' not in line.lower() for line in overheat_console)
        assert 'stepper_x1' in out and 'otpw' in out and 'not confirmed' in out.lower()
        assert any('not confirmed' in line.lower() for line in overheat_console)


@pytest.mark.parametrize('point', [
    'before_send',
    'lost_reply_in_flight',
    'after_confirm',
    'job_moved_before_send',
])
def test_rail_position_lifecycle_prepare_send_confirm_and_lost_reply(monkeypatch, capsys, point):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    prior = limits_in_force(front)
    original_toff = front.chips['tmc5160 stepper_x'].field('toff')
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_hook(kl, script):
        if not boundary and len(front.head_moves) >= 2:
            if point in ('before_send', 'job_moved_before_send') and script == 'M400':
                ans = real_gcode(kl, script)
                state['state'] = 'printing'
                if point == 'job_moved_before_send':
                    assert front.run('G90\nG1 X165 Y105 F3000\nM400') is None
                boundary.append((len(front.scripts), len(front.head_moves), len(front.homings),
                                 len(front.console)))
                return ans
            if point == 'after_confirm' and script.startswith('G1 X') and 'M400' in script:
                ans = real_gcode(kl, script)
                state['state'] = 'printing'
                boundary.append((len(front.scripts), len(front.head_moves), len(front.homings),
                                 len(front.console)))
                return ans
            if point == 'lost_reply_in_flight' and script.startswith('G1 X') and 'M400' in script:
                boundary.append((len(front.scripts), len(front.head_moves), len(front.homings),
                                 len(front.console)))
                raise TimeoutError('timed out waiting for M400 reply')
        return real_gcode(kl, script)

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    capsys.readouterr()
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    out = capsys.readouterr().out
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, m_count, h_count, c_idx = boundary[0]
    assert len(front.head_moves) == m_count and len(front.homings) == h_count
    assert not mk.uploads and not mk.restarts
    final_toff = front.chips['tmc5160 stepper_x'].field('toff')
    console_after = '\n'.join(front.console[c_idx:])

    if point in ('before_send', 'after_confirm'):
        assert mesh.loaded == 'default'
        assert limits_in_force(front) == prior
        assert final_toff == original_toff
        return

    changes = [line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
               if line.strip().startswith(('M204 ', 'M220 ', 'BED_MESH_', 'SET_TMC_FIELD ',
                                           'G91', 'G28', 'SET_STEPPER_ENABLE '))]
    assert not changes
    assert 'bed_mesh' in console_after and 'DUMP_TMC' in console_after
    if point == 'lost_reply_in_flight':
        assert 'print already set toolhead position' not in console_after
        assert 'print already set toolhead position' not in out
        assert 'unconfirmed' in console_after.lower()
    manifests = list(dataset.RESULTS_HOME.rglob('manifest.json'))
    assert len(manifests) == 1 and dataset.load_json(manifests[0]).get('cleanup_complete') is False
    state['state'] = 'standby'
    with pytest.raises(SystemExit) as save_exc:
        main(['analyze', 'DATASET=' + str(manifests[0].parent), 'SAVE=1', 'NO_HTML=1'])
    assert save_exc.value.code != 0 and not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('owner', [True, False], ids=['print_owned_limits', 'status_only'])
def test_calibrate_print_takeover_preserves_print_owned_limits(monkeypatch, tool, owner):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force

    mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg())
    front = mk.front
    assert front.run(AT_RUNTIME) is None
    prior = limits_in_force(front)
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_output = Klippy.gcode_output
    boundary = []

    def output_hook(kl, script):
        ans = real_output(kl, script)
        if 'M400\nGET_POSITION' in script and not boundary:
            state['state'] = 'printing'
            if owner:
                assert front.run('G90\nM204 S3200\nM220 S72') is None
            boundary.append((len(front.scripts), len(front.head_moves),
                             len(front.console), limits_in_force(front)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', output_hook)
    with pytest.raises(SystemExit) as exc:
        main([tool, 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, m_count, c_idx, job = boundary[0]
    after = limits_in_force(front)
    assert len(front.head_moves) == m_count and not mk.uploads and not mk.restarts
    if owner:
        assert job['max_accel'] == 3200 and job['absolute_coordinates']
        assert job['speed_factor'] == pytest.approx(0.72)
        assert all(after[k] == job[k] for k in ('absolute_coordinates', 'max_accel', 'speed_factor'))
        assert any('check' in line.lower() for line in front.console[c_idx:])
    else:
        assert after == prior


@pytest.mark.parametrize('action', ['set_x_current', 'status_only'])
def test_current_lowered_rung_respects_single_motor_current_owner(monkeypatch, action):
    from types import SimpleNamespace
    import klipper_front
    from test_klipper_front import require, run_tool

    require(SOURCES[-1])
    front = klipper_front.Front(SOURCES[-1], printer_cfg())
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    chip = front.chips['tmc2209 stepper_x']
    initial = chip.field('irun')
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_hook(kl, script):
        ans = real_gcode(kl, script)
        if script.count('G1 X') == 2 and chip.field('irun') < initial and not boundary:
            trial = chip.field('irun')
            state['state'] = 'printing'
            if action == 'set_x_current':
                assert front.run('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.55') is None
                assert trial < chip.field('irun') < initial
            boundary.append((len(front.scripts), len(front.head_moves), len(front.console),
                             trial, chip.field('irun')))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    with pytest.raises(collect.RunStopped):
        run_tool(front, current.current_tune, ['current', '--motor', 'a', '--yes'])
    assert len(boundary) == 1
    s_idx, m_count, c_idx, _trial, job = boundary[0]
    assert len(front.head_moves) == m_count
    writes = [s for s in front.scripts[s_idx:] if 'SET_TMC_CURRENT' in s]
    if action == 'set_x_current':
        assert not writes and chip.field('irun') == job
        assert any('check' in line.lower() for line in front.console[c_idx:])
    else:
        assert chip.field('irun') == initial


@pytest.mark.parametrize('point', [
    'free_strokes_after_cruise_ratio',
    'closing_restore_after_m204',
    'closing_restore_mesh_profile',
    'standby_control',
])
def test_rail_stepwise_print_checks_protect_print_limits_and_mesh_profile(monkeypatch, point):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    cfg = awd_cfg('meijjaa') + MESH + '\n[bed_mesh job]\nversion: 1\n'
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    mesh = front.printer.objects['bed_mesh']
    assert front.run('BED_MESH_PROFILE LOAD=default\n' + AT_RUNTIME) is None
    prior = limits_in_force(front)
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_hook(kl, script):
        ans = real_gcode(kl, script)
        if not boundary:
            if point in ('free_strokes_after_cruise_ratio', 'standby_control') and (
                    script == 'SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=0'):
                if point != 'standby_control':
                    state['state'] = 'printing'
                    assert front.run('G90\nM204 S3200\nM220 S72') is None
                boundary.append((len(front.scripts), len(front.head_moves), limits_in_force(front)))
            elif point == 'closing_restore_after_m204' and script == 'M204 S4500.75':
                state['state'] = 'printing'
                assert front.run('G90\nM204 S3200\nM220 S72') is None
                boundary.append((len(front.scripts), len(front.head_moves), limits_in_force(front)))
            elif point == 'closing_restore_mesh_profile' and script == 'M220 S50.123456':
                state['state'] = 'printing'
                assert front.run('BED_MESH_PROFILE LOAD=job') is None
                boundary.append((len(front.scripts), len(front.head_moves), limits_in_force(front)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    cmd = ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
           'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0']
    if point == 'standby_control':
        assert main(cmd) == 0
        assert len(boundary) == 1
        assert mesh.loaded == 'default' and limits_in_force(front) == prior
        return

    with pytest.raises(SystemExit) as exc:
        main(cmd)
    assert exc.value.code != 0 and len(boundary) == 1
    _s_idx, m_count, job = boundary[0]
    after = limits_in_force(front)
    assert len(front.head_moves) == m_count and not mk.uploads and not mk.restarts
    if point == 'closing_restore_mesh_profile':
        assert mesh.loaded == 'job'
    else:
        assert job['max_accel'] == 3200 and job['absolute_coordinates']
        assert job['speed_factor'] == pytest.approx(0.72)
        assert all(after[k] == job[k] for k in ('absolute_coordinates', 'max_accel', 'speed_factor'))


@pytest.mark.parametrize('case', [
    'offset_collect',
    'offset_find_speed',
    'offset_tune',
    'mesh_keep_default',
    'mesh_keep_job',
    'standby_offset_control',
])
def test_rail_queries_recheck_print_before_approach_and_mesh_clear(monkeypatch, case):
    from types import SimpleNamespace
    from test_klipper_front import limits_in_force
    from test_rail import MESH

    with_mesh = case.startswith('mesh_')
    cfg = (awd_cfg('meijjaa') + MESH + '\n[bed_mesh job]\nversion: 1\n'
           if with_mesh else awd_cfg('meijjaa'))
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    mesh = front.printer.objects.get('bed_mesh')
    if with_mesh:
        assert front.run('BED_MESH_PROFILE LOAD=default') is None
    boundary = []
    orig_request = Klippy.request

    def request_hook(kl, method, params=None, *args, **kwargs):
        ans = orig_request(kl, method, params, *args, **kwargs)
        if not boundary and method == 'objects/query':
            if not with_mesh and front.head_moves and params == {
                    'objects': {'gcode_move': ['homing_origin']}}:
                if case != 'standby_offset_control':
                    state['state'] = 'printing'
                    assert front.run('G90\nM204 S3200\nM220 S72') is None
                boundary.append((len(front.scripts), len(front.head_moves), limits_in_force(front)))
            elif with_mesh and params == {
                    'objects': {'bed_mesh': ['profile_name', 'profiles', 'mesh_matrix']}}:
                state['state'] = 'printing'
                if case == 'mesh_keep_job':
                    assert front.run('BED_MESH_PROFILE LOAD=job') is None
                boundary.append((len(front.scripts), len(front.head_moves), mesh.loaded))
        return ans

    monkeypatch.setattr(Klippy, 'request', request_hook)
    cmds = {
        'offset_collect': ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
                           'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'],
        'offset_find_speed': ['find-speed', 'MOTOR=A', 'RAW=0', 'MIN_SPEED=50',
                              'MAX_SPEED=70', 'STEP=10', 'ITERATIONS=1'],
        'offset_tune': ['tune', 'MOTOR=A', 'RAW=0', 'TBL=2:2', 'TOFF=3:4',
                        'HSTRT=5:5', 'HEND=0:0'],
    }
    cmd = cmds.get(case, cmds['offset_collect'])
    if case == 'standby_offset_control':
        assert main(cmd) == 0
        assert len(boundary) == 1
        return

    with pytest.raises(SystemExit) as exc:
        main(cmd)
    assert exc.value.code != 0 and len(boundary) == 1
    _s_idx, m_count, job = boundary[0]
    assert len(front.head_moves) == m_count and not mk.uploads and not mk.restarts
    if with_mesh:
        assert mesh.loaded == job
        assert not any('BED_MESH_CLEAR' in s for s in front.scripts[_s_idx:])
    else:
        assert limits_in_force(front)['max_accel'] == job['max_accel'] == 3200


@pytest.mark.parametrize('case', [
    'preflight_hot_standby',
    'preflight_hot_and_printing',
    'release_print_starts_after_steppers_query',
    'release_standby_control',
])
def test_preflight_and_thermal_release_preserve_overheat_and_print_motors(monkeypatch, case):
    from types import SimpleNamespace

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa'))
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    chip = front.chips['tmc5160 stepper_x1']
    boundary = []

    if case.startswith('preflight_'):
        chip.reads['DRV_STATUS'] = chip.fields.all_fields['DRV_STATUS']['otpw']
        old_sleep = collect.time.sleep

        def poll(duration):
            old_sleep(duration)
            if duration == collect.PREFLIGHT_SEC and not boundary:
                if case == 'preflight_hot_and_printing':
                    state['state'] = 'printing'
                boundary.append(len(front.head_moves))

        monkeypatch.setattr(collect.time, 'sleep', poll)
    else:
        real_gcode = Klippy.gcode
        real_states = Klippy.stepper_states
        hot_at = []

        def gcode_hook(kl, script):
            if script.startswith('G4 P') and not hot_at:
                chip.reads['DRV_STATUS'] = chip.fields.all_fields['DRV_STATUS']['otpw']
                hot_at.append(len(front.head_moves))
                if case == 'release_standby_control':
                    boundary.append(len(front.head_moves))
            return real_gcode(kl, script)

        def states_hook(kl):
            ans = real_states(kl)
            if hot_at and not boundary and case == 'release_print_starts_after_steppers_query':
                assert ans['stepper_x1']
                state['state'] = 'printing'
                boundary.append(len(front.head_moves))
            return ans

        monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
        monkeypatch.setattr(Klippy, 'stepper_states', states_hook)

    cmd = ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=3:4',
           'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1']
    with pytest.raises(SystemExit) as exc:
        main(cmd)
    assert exc.value.code != 0 and len(boundary) == 1
    assert not mk.uploads and not mk.restarts
    assert any('stepper_x1' in line and 'otpw' in line for line in front.console)
    enabled = front.status({'stepper_enable': None})['stepper_enable']['steppers']
    on = [n for n, active in enabled.items() if active and n.startswith(('stepper_x', 'stepper_y'))]
    if case in ('preflight_hot_and_printing', 'release_print_starts_after_steppers_query'):
        assert len(on) == 4
        assert all('motors off' not in line.lower() for line in front.console)
    else:
        assert not on


@pytest.mark.parametrize('job_toff', [None, 6], ids=['status_only', 'print_owned_toff'])
def test_busy_restore_verifies_live_tmc_toff_owner_before_writing(monkeypatch, job_toff):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    front.printer.objects['bed_mesh'].loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip = front.chips['tmc5160 stepper_x']
    original_toff = chip.field('toff')
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_hook(kl, script):
        ans = real_gcode(kl, script)
        if not boundary and len(front.head_moves) >= 2 and script == 'M400':
            state['state'] = 'printing'
            trial = chip.field('toff')
            if job_toff is not None:
                assert front.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=toff VALUE=%d' % job_toff) is None
            boundary.append((len(front.head_moves), len(front.console), trial))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    m_count, c_idx, trial_toff = boundary[0]
    assert original_toff == 3 and trial_toff == 5
    assert len(front.head_moves) == m_count and not mk.uploads and not mk.restarts
    assert chip.field('toff') == (job_toff or original_toff)
    if job_toff is not None:
        assert any('stepper_x' in line for line in front.console[c_idx:])


@pytest.mark.parametrize('case', [
    'park_collect',
    'park_find_speed',
    'park_tune',
    'park_standby_control',
    'twin_toff_while_checking_twin',
    'twin_toff_status_only_control',
])
def test_park_and_twin_busy_restore_recheck_print_and_first_driver_owner(monkeypatch, case):
    from types import SimpleNamespace

    if case.startswith('park_'):
        mk = _connect_cli(monkeypatch, SOURCES[-1], printer_cfg())
        front = mk.front
        state = {'state': 'standby'}
        front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
        monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
        orig_states = Klippy.stepper_states
        boundary = []

        def states_hook(kl):
            reply = orig_states(kl)
            if front.homings and not front.head_moves and not boundary:
                assert reply['stepper_x'] and reply['stepper_y']
                if case != 'park_standby_control':
                    state['state'] = 'printing'
                boundary.append(len(front.head_moves))
            return reply

        monkeypatch.setattr(Klippy, 'stepper_states', states_hook)
        cmds = {
            'park_collect': ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
                             'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'],
            'park_find_speed': ['find-speed', 'MOTOR=A', 'RAW=0', 'MIN_SPEED=50',
                                'MAX_SPEED=70', 'STEP=10', 'ITERATIONS=1'],
            'park_tune': ['tune', 'MOTOR=A', 'RAW=0', 'TBL=2:2', 'TOFF=3:4',
                          'HSTRT=5:5', 'HEND=0:0'],
        }
        cmd = cmds.get(case, cmds['park_collect'])
        if case == 'park_standby_control':
            assert main(cmd) == 0 and len(boundary) == 1
            assert len(front.head_moves) > boundary[0]
            return
        with pytest.raises(SystemExit) as exc:
            main(cmd)
        assert exc.value.code != 0 and len(boundary) == 1
        assert len(front.head_moves) == boundary[0] and not mk.uploads and not mk.restarts
        steppers = front.status({'stepper_enable': None})['stepper_enable']['steppers']
        assert steppers['stepper_x'] and steppers['stepper_y']
        return

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa'))
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    chip = front.chips['tmc5160 stepper_x']
    initial = chip.field('toff')
    real_gcode = Klippy.gcode
    started, changed = [], []

    def gcode_hook(kl, script):
        ans = real_gcode(kl, script)
        if not started and len(front.head_moves) >= 2 and script == 'M400':
            state['state'] = 'printing'
            started.append(len(front.head_moves))
        if (started and not changed and case == 'twin_toff_while_checking_twin'
                and 'DUMP_TMC STEPPER=stepper_x1 REGISTER=CHOPCONF' in script):
            assert front.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=toff VALUE=6') is None
            changed.append(True)
        return ans

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    assert exc.value.code != 0 and len(started) == 1
    assert len(front.head_moves) == started[0] and not mk.uploads and not mk.restarts
    if case == 'twin_toff_status_only_control':
        assert chip.field('toff') == initial == 3
    else:
        assert changed and chip.field('toff') == 6


@pytest.mark.parametrize('point', ['standby_control', 'start_when_hot', 'start_between_drivers'])
def test_thermal_cleanup_restores_remaining_chopper_settings_when_print_starts_mid_restore(
        monkeypatch, point):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip = front.chips['tmc5160 stepper_x1']
    initial = (chip.field('toff'), mesh.loaded, limits_in_force(front))
    real_gcode = Klippy.gcode
    real_status = Klippy.status
    hot, started = [], []

    def gcode_hook(kl, script):
        heating = not hot and script.startswith('G1 X') and chip.field('toff') == 5
        if heating:
            chip.reads['DRV_STATUS'] = chip.fields.all_fields['DRV_STATUS']['otpw']
        res = real_gcode(kl, script)
        if heating:
            hot.append((len(front.scripts), len(front.head_moves)))
        if (hot and not started and point == 'start_between_drivers'
                and 'SET_TMC_FIELD STEPPER=stepper_x ' in script):
            assert chip.field('toff') == 5
            state['state'] = 'printing'
            started.append(len(front.scripts))
        return res

    def status_hook(kl):
        reply = real_status(kl)
        if hot and not started and point == 'start_when_hot':
            assert reply['tmc5160 stepper_x1']['drv_status']['otpw']
            state['state'] = 'printing'
            started.append(len(front.scripts))
        return reply

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(Klippy, 'status', status_hook)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    assert exc.value.code != 0 and len(hot) == 1
    assert len(front.head_moves) == hot[0][1] and not mk.uploads and not mk.restarts
    if point != 'standby_control':
        assert len(started) == 1
        assert not any('ENABLE=0' in s for s in front.scripts[started[0]:])
    assert any('stepper_x1' in line and 'otpw' in line for line in front.console)
    assert (chip.field('toff'), mesh.loaded, limits_in_force(front)) == initial


@pytest.mark.parametrize('point', ['hot_control', 'print_control', 'hot_and_print'])
def test_post_move_overheat_keeps_priority_over_simultaneous_print_start(monkeypatch, point):
    from types import SimpleNamespace

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa'))
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    chip = front.chips['tmc5160 stepper_x1']
    real_gcode = Klippy.gcode
    boundary = []

    def gcode_hook(kl, script):
        measuring = not boundary and script.startswith('G1 X') and chip.field('toff') == 5
        if measuring and 'hot' in point:
            chip.reads['DRV_STATUS'] = chip.fields.all_fields['DRV_STATUS']['otpw']
        res = real_gcode(kl, script)
        if measuring:
            boundary.append((len(front.scripts), len(front.head_moves)))
            if 'print' in point:
                state['state'] = 'printing'
        return res

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    assert len(front.head_moves) == boundary[0][1] and not mk.uploads and not mk.restarts
    if 'print' in point:
        assert not any('ENABLE=0' in s for s in front.scripts[boundary[0][0]:])
    warned = any('stepper_x1' in line and 'otpw' in line for line in front.console)
    assert warned is ('hot' in point)


@pytest.mark.parametrize('point', [
    'before_motion',
    'mid_motion_and_log_enospc',
    'post_motion_manifest_enospc',
    'free_space_control',
])
def test_enospc_on_mandatory_writes_and_log_output_restores_hardware_and_blocks_save(
        monkeypatch, point):
    import builtins
    import errno
    import json
    from pathlib import Path
    from chopper_autotune import dataset, review
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    initial = (chip_x.field('toff'), chip_x1.field('toff'), mesh.loaded, limits_in_force(front))

    # Pre-seed a stale review.json to confirm failed runs always invalidate Save.
    dataset.save_json(review.path(), {'id': 'stale0123456789ab', 'motors': 'A', 'lines': ['old']})
    assert review.path().exists()

    real_replace = os.replace
    real_print = builtins.print
    enospc_active = {'log': False}

    if point == 'before_motion':
        def hook_replace(src, dst):
            if Path(dst).name == 'manifest.json':
                raise OSError(errno.ENOSPC, 'No space left on device', str(dst))
            return real_replace(src, dst)

        monkeypatch.setattr(os, 'replace', hook_replace)
    elif point == 'mid_motion_and_log_enospc':
        real_open = Path.open
        move_appends = {'n': 0}

        class FailingAppendStream:
            def __init__(self, inner, target):
                self._inner = inner
                self._target = target

            def __enter__(self):
                self._inner.__enter__()
                return self

            def __exit__(self, *exc):
                return self._inner.__exit__(*exc)

            def seek(self, *a):
                return self._inner.seek(*a)

            def tell(self):
                return self._inner.tell()

            def read(self, *a):
                return self._inner.read(*a)

            def truncate(self, *a):
                return self._inner.truncate(*a)

            def flush(self):
                return self._inner.flush()

            def write(self, data):
                if b'"kind": "move"' in data:
                    move_appends['n'] += 1
                    if move_appends['n'] >= 2:
                        # Simulate partial tail write before ENOSPC so rollback truncate is tested!
                        self._inner.write(data[:12])
                        enospc_active['log'] = True
                        raise OSError(errno.ENOSPC, 'No space left on device', str(self._target))
                return self._inner.write(data)

        def hook_path_open(path_self, mode='r', *a, **kw):
            stream = real_open(path_self, mode, *a, **kw)
            if path_self.name == 'measurements.jsonl' and 'a' in mode:
                return FailingAppendStream(stream, path_self)
            return stream

        def hook_print(*args, **kwargs):
            if enospc_active['log']:
                raise OSError(errno.ENOSPC, 'No space left on device')
            return real_print(*args, **kwargs)

        monkeypatch.setattr(Path, 'open', hook_path_open)
        monkeypatch.setattr(builtins, 'print', hook_print)
    elif point == 'post_motion_manifest_enospc':
        def hook_replace(src, dst):
            if Path(dst).name == 'manifest.json':
                body = json.loads(Path(src).read_text())
                if body.get('winner') is not None or body.get('cleanup_complete') is True:
                    raise OSError(errno.ENOSPC, 'No space left on device', str(dst))
            return real_replace(src, dst)

        monkeypatch.setattr(os, 'replace', hook_replace)

    argv = ['tune', 'MOTOR=A', 'SPEED=60', 'NO_RAW=0', 'TBL=1:1', 'TOFF=4:5',
            'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1']

    if point == 'free_space_control':
        assert main(argv) == 0
        assert (chip_x.field('toff'), chip_x1.field('toff'),
                mesh.loaded, limits_in_force(front)) == initial
        assert review.path().exists()
        manifests = list(dataset.RESULTS_HOME.rglob('manifest.json'))
        assert len(manifests) == 1
        ds = dataset.Dataset.open(manifests[0].parent)
        assert (ds.root / 'raw.sqlite3').is_file()
        if hasattr(ds, 'raw_completeness'):
            raw_expected, stored, total = ds.raw_completeness()
            assert raw_expected is True and stored == total > 0
        return

    with pytest.raises(SystemExit) as exc:
        main(argv)
    enospc_active['log'] = False
    assert exc.value.code != 0
    assert 'Disk full' in str(exc.value) and 'NO_RAW=1' in str(exc.value)
    assert not review.path().exists()
    assert not mk.uploads and mk.restarts == 0
    if point == 'before_motion':
        assert not front.homings and not front.head_moves
    assert (chip_x.field('toff'), chip_x1.field('toff'),
            mesh.loaded, limits_in_force(front)) == initial
    for jsonl in dataset.RESULTS_HOME.rglob('measurements.jsonl'):
        for raw_line in jsonl.read_bytes().splitlines():
            if raw_line.strip():
                json.loads(raw_line.decode('utf-8'))


@pytest.mark.parametrize('point', [
    'last_move_standby',
    'last_move_print',
    'first_move_enospc',
    'closing_before_homing',
    'ok_control',
])
def test_end_of_move_and_closing_overheat_abort_before_homing_or_disk_error(monkeypatch, point):
    import errno
    from pathlib import Path
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    initial = (chip_x.field('toff'), chip_x1.field('toff'), mesh.loaded, limits_in_force(front))

    real_gcode = Klippy.gcode
    real_open = Path.open
    moves, boundary, append_errors = [], [], []

    def gcode_hook(kl, script):
        if script.startswith('G1 X') and chip_x1.field('toff') == 5:
            moves.append(script)
        target_move = 1 if point == 'first_move_enospc' else 2
        heating = (not boundary and point not in ('ok_control', 'closing_before_homing')
                   and len(moves) == target_move)
        if heating:
            chip_x1.reads['DRV_STATUS'] = chip_x1.fields.all_fields['DRV_STATUS']['otpw']
        res = real_gcode(kl, script)
        if heating:
            boundary.append((len(front.scripts), len(front.head_moves)))
            if point == 'last_move_print':
                state['state'] = 'printing'
        return res

    def open_hook(path_self, mode='r', *a, **kw):
        if (point == 'first_move_enospc' and moves
                and path_self.name == 'measurements.jsonl' and 'a' in mode):
            append_errors.append(str(path_self))
            raise OSError(errno.ENOSPC, 'No space left on device', str(path_self))
        return real_open(path_self, mode, *a, **kw)

    if point == 'closing_before_homing':
        def set_hot_on_banner(real_stdout, text):
            real_stdout.write(text)
            chip_x1.reads['DRV_STATUS'] = chip_x1.fields.all_fields['DRV_STATUS']['otpw']
            klipper_front.CLOCK[0] += 1.1
            boundary.append((len(front.scripts), len(front.head_moves)))

        _intercept_stdout(monkeypatch, 'Restoring baseline registers, homing', set_hot_on_banner)

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(Path, 'open', open_hook)
    argv = ['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=grid', 'TBL=1:1',
            'TOFF=5:5', 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1',
            'VALIDATE=0', 'RAW=0']

    if point == 'ok_control':
        assert main(argv) == 0
        assert len(moves) == 2
        assert (chip_x.field('toff'), chip_x1.field('toff'),
                mesh.loaded, limits_in_force(front)) == initial
        return

    with pytest.raises(SystemExit) as exc:
        main(argv)
    assert exc.value.code != 0 and len(boundary) == 1
    if point == 'first_move_enospc':
        assert len(append_errors) == 1
    after = front.scripts[boundary[0][0]:]
    assert not any('G28' in s for s in after)
    assert any('ENABLE=0' in s for s in after) is (point != 'last_move_print')
    assert any('stepper_x1' in line and 'otpw' in line for line in front.console)
    assert not mk.uploads and mk.restarts == 0
    assert (chip_x.field('toff'), chip_x1.field('toff'),
            mesh.loaded, limits_in_force(front)) == initial


@pytest.mark.parametrize('mode', [
    'new_tune_blocked',
    'emergency_rollback_preserves_overheat_and_warns',
    'demo_enospc_keeps_tune_review_control',
    'normal_unlink_control',
])
def test_review_unlink_failure_blocks_new_command_and_preserves_emergency_rollback(
        monkeypatch, mode):
    import errno
    from pathlib import Path
    from types import SimpleNamespace
    from chopper_autotune import review
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH, resonance_at, tune_through
    from test_tune_review import result, save

    source = SOURCES[-1]
    if mode in ('new_tune_blocked', 'normal_unlink_control'):
        require(source)
        monkeypatch.setattr(collect, 'time', klipper_front.Clock())
        resonance_at(monkeypatch)
        mk = klipper_front.FrontMoonraker(source, printer_cfg())
        assert tune_through(mk, monkeypatch, ['--no-raw']) is not None
        prior = result()
        assert prior['motors'] == 'AB' and save(prior, 'DRY_RUN=1') == 0

        scans, unlinks = [], []
        real_unlink = Path.unlink

        def hook_unlink(path_self, *a, **kw):
            if path_self == review.path():
                unlinks.append(1)
                if mode == 'new_tune_blocked':
                    raise OSError(errno.ENOSPC, 'No space left on device', str(path_self))
            return real_unlink(path_self, *a, **kw)

        monkeypatch.setattr(Path, 'unlink', hook_unlink)
        monkeypatch.setattr(tune, 'scan', lambda *a, **kw: (scans.append(1) or (2, None, None)))
        monkeypatch.setattr(tune, 'Klippy', lambda path: mk.front)

        if mode == 'new_tune_blocked':
            with pytest.raises(SystemExit) as exc:
                tune.run_tune(build_parser().parse_args(['tune']))
            assert unlinks and not scans and not mk.uploads
            assert 'Save confirmation' in str(exc.value)
            return

        assert tune.run_tune(build_parser().parse_args(['tune'])) == 2
        assert unlinks and len(scans) == 1
        with pytest.raises(SystemExit):
            save(prior)
        return

    if mode == 'demo_enospc_keeps_tune_review_control':
        mk = _connect_cli(monkeypatch, source, printer_cfg())
        dataset.save_json(review.path(), {'id': 'tunereview012345', 'motors': 'A', 'lines': ['ok']})
        real_replace = os.replace

        def fail_manifest_replace(src, dst):
            if Path(dst).name == 'manifest.json':
                raise OSError(errno.ENOSPC, 'No space left on device', str(dst))
            return real_replace(src, dst)

        monkeypatch.setattr(os, 'replace', fail_manifest_replace)
        with pytest.raises(SystemExit) as exc:
            main(['map', 'MOTOR=A', 'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10',
                  'ITERATIONS=1', 'RAW=0'])
        assert exc.value.code != 0
        assert review.path().exists()
        assert dataset.load_json(review.path())['id'] == 'tunereview012345'
        return

    mk = _connect_cli(monkeypatch, source, awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    initial = (chip_x.field('toff'), chip_x1.field('toff'), mesh.loaded, limits_in_force(front))

    real_gcode = Klippy.gcode
    real_unlink = Path.unlink
    armed_unlink_fail = {'on': False}
    boundary = []

    def gcode_hook(kl, script):
        measuring = not boundary and script.startswith('G1 X') and chip_x1.field('toff') == 5
        if measuring:
            chip_x1.reads['DRV_STATUS'] = chip_x1.fields.all_fields['DRV_STATUS']['otpw']
        res = real_gcode(kl, script)
        if measuring:
            boundary.append(len(front.scripts))
            state['state'] = 'printing'
            dataset.save_json(review.path(), {'id': 'stale0123456789ab', 'motors': 'A', 'lines': ['x']})
            armed_unlink_fail['on'] = True
        return res

    def fail_busy_unlink(path_self, *a, **kw):
        if armed_unlink_fail['on'] and path_self == review.path():
            raise OSError(errno.ENOSPC, 'No space left on device', str(path_self))
        return real_unlink(path_self, *a, **kw)

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(Path, 'unlink', fail_busy_unlink)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=grid', 'TBL=1:1',
              'TOFF=5:5', 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1',
              'VALIDATE=0', 'RAW=0'])
    assert exc.value.code != 0 and len(boundary) == 1
    assert 'stepper_x1' in str(exc.value) and 'otpw' in str(exc.value)
    assert 'could not remove previous Save confirmation' in str(exc.value)
    assert not any('ENABLE=0' in s for s in front.scripts[boundary[0]:])
    assert (chip_x.field('toff'), chip_x1.field('toff'),
            mesh.loaded, limits_in_force(front)) == initial


@pytest.mark.parametrize('point', [
    'bad_reading_and_log_enospc',
    'bad_reading_only_control',
    'log_enospc_only_control',
])
def test_closing_implausible_die_temp_with_log_enospc_still_restores_bed_mesh(monkeypatch, point):
    import builtins
    import errno
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    cfg = awd_cfg('voron-2209').replace('tmc2209', 'tmc2240').replace(
        'sense_resistor: 0.110', 'rref: 12000')
    mk = _connect_cli(monkeypatch, SOURCES[-1], cfg + MESH)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip_x1 = front.chips['tmc2240 stepper_x1']
    initial = limits_in_force(front)
    real_gcode = Klippy.gcode
    real_print = builtins.print
    boundary, log_attempts = [], []

    def gcode_hook(kl, script):
        if (not boundary and 'SET_TMC_FIELD STEPPER=stepper_x FIELD=toff VALUE=3' in script
                and chip_x1.field('toff') == 5):
            boundary.append(len(front.scripts))
            if point != 'log_enospc_only_control':
                chip_x1.reads['ADC_TEMP'] = 1
                klipper_front.CLOCK[0] += 1.1
        return real_gcode(kl, script)

    def print_hook(*args, **kwargs):
        if boundary and point != 'bad_reading_only_control':
            log_attempts.append(str(args[0]) if args else '')
            raise OSError(errno.ENOSPC, 'No space left on device', 'collect.log')
        return real_print(*args, **kwargs)

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(builtins, 'print', print_hook)
    try:
        main(['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=grid', 'TBL=1:1',
              'TOFF=5:5', 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1',
              'VALIDATE=0', 'RAW=0'])
    except (SystemExit, OSError):
        pass
    finally:
        monkeypatch.setattr(builtins, 'print', real_print)

    assert len(boundary) == 1
    if point != 'bad_reading_only_control':
        assert len(log_attempts) >= 1
    assert chip_x1.field('toff') == 3
    assert limits_in_force(front) == initial
    assert mesh.loaded == 'default'


@pytest.mark.parametrize('point', [
    'hot_and_print',
    'hot_only_control',
    'print_only_control',
])
def test_first_overheat_during_closing_restore_with_simultaneous_print_keeps_thermal_priority(
        monkeypatch, point):
    from types import SimpleNamespace
    from test_klipper_front import AT_RUNTIME, limits_in_force
    from test_rail import MESH

    mk = _connect_cli(monkeypatch, SOURCES[-1], awd_cfg('meijjaa') + MESH)
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] != 'standby')
    mesh = front.printer.objects['bed_mesh']
    mesh.loaded = 'default'
    assert front.run(AT_RUNTIME) is None
    chip_x1 = front.chips['tmc5160 stepper_x1']
    initial = limits_in_force(front)
    real_gcode = Klippy.gcode
    real_status = Klippy.status
    boundary, observed = [], []

    def gcode_hook(kl, script):
        closing = (not boundary and 'SET_TMC_FIELD STEPPER=stepper_x FIELD=toff VALUE=3' in script
                   and chip_x1.field('toff') == 5)
        if closing and 'hot' in point:
            chip_x1.reads['DRV_STATUS'] = chip_x1.fields.all_fields['DRV_STATUS']['otpw']
            klipper_front.CLOCK[0] += 1.1
        res = real_gcode(kl, script)
        if closing:
            boundary.append(len(front.scripts))
            if 'print' in point:
                state['state'] = 'printing'
        return res

    def status_hook(kl):
        reply = real_status(kl)
        if boundary:
            observed.append(bool(reply['tmc5160 stepper_x1']['drv_status'].get('otpw')))
        return reply

    monkeypatch.setattr(Klippy, 'gcode', gcode_hook)
    monkeypatch.setattr(Klippy, 'status', status_hook)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=grid', 'TBL=1:1',
              'TOFF=5:5', 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1',
              'VALIDATE=0', 'RAW=0'])

    assert exc.value.code != 0 and len(boundary) == 1
    if 'hot' in point:
        assert any(observed)
    after = front.scripts[boundary[0]:]
    assert not any('G28' in s for s in after)
    assert any('ENABLE=0' in s for s in after) is ('print' not in point)
    assert any('stepper_x1' in line and 'otpw' in line for line in front.console) is ('hot' in point)
    assert chip_x1.field('toff') == 3 and limits_in_force(front) == initial
    assert mesh.loaded == 'default'
    assert not mk.uploads and mk.restarts == 0
