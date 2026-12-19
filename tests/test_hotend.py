"""Heating and cancellation on a simulated TMC extruder."""
from types import SimpleNamespace

import pytest

import klipper_front
from chopper_autotune import collect, extruder
from test_klipper_front import SOURCES, TUNED_HOTEND, printer_cfg, require, run_tool


@pytest.fixture
def printer():
    require(SOURCES[-1])
    hotend = TUNED_HOTEND.replace('min_temp: 0', 'min_temp: 0\nmin_extrude_temp: 200')
    return klipper_front.Front(SOURCES[-1], printer_cfg(extra=hotend))


@pytest.mark.parametrize('args', [
    ['--speed', '0'], ['--speed', 'nan'], ['--speed', '-1', '--demo'],
    ['--min-speed', '0'], ['--min-speed', '5', '--max-speed', '4'],
])
def test_bad_speed_stops_before_heat(printer, args):
    with pytest.raises(SystemExit, match='SPEED'):
        run_tool(printer, extruder.extruder_tune, ['extruder', '--yes', *args])
    assert not any('SET_HEATER_TEMPERATURE' in s for s in printer.scripts)


@pytest.mark.parametrize('first', [198., 260.])
def test_waits_until_ready_even_at_min_extrude_temp(printer, monkeypatch, first):
    readings = iter([first, 200.])
    printer.heat = lambda t: printer.sensors[0].callback(t, next(readings))

    def tick(seconds):
        assert not printer.moves
        printer.heat(printer.printer.reactor.monotonic() + seconds)

    monkeypatch.setattr(extruder, 'time', SimpleNamespace(sleep=tick, monotonic=lambda: 0.), raising=False)
    assert run_tool(printer, extruder.extruder_tune, ['extruder', '--yes', '--demo']) == 0
    assert printer.moves
    assert printer.printer.objects['extruder'].target_temp == 0
    assert not any('TEMPERATURE_WAIT' in s for s in printer.scripts)


@pytest.mark.parametrize('mode', [[], ['--demo']])
def test_stop_during_warmup_requests_heater_off_first(printer, monkeypatch, mode):
    printer.heat = lambda t: printer.sensors[0].callback(t, 100.)
    sent = []

    def cancel(seconds):
        sent.append(len(printer.scripts))
        raise SystemExit(143)

    monkeypatch.setattr(extruder, 'time', SimpleNamespace(sleep=cancel, monotonic=lambda: 0.), raising=False)
    with pytest.raises(SystemExit) as stopped:
        run_tool(printer, extruder.extruder_tune, ['extruder', '--yes', *mode])
    assert stopped.value.code == 143
    assert printer.scripts[sent[0]] == extruder.heat_script(0)
    assert printer.printer.objects['extruder'].target_temp == 0 and not printer.moves


def test_changed_target_cancels_the_next_series(printer, monkeypatch):
    run = printer.run
    heater = printer.printer.objects['extruder']

    def change(script):
        error = run(script)
        if 'FORCE_MOVE STEPPER=extruder' in script:
            heater.set_temp(240)
        return error

    monkeypatch.setattr(printer, 'run', change)
    with pytest.raises(collect.RunStopped, match='target'):
        run_tool(printer, extruder.extruder_tune, ['extruder', '--yes', '--demo'])
    assert sum('FORCE_MOVE STEPPER=extruder' in s for s in printer.scripts) == 1
    assert heater.target_temp == 0


@pytest.mark.parametrize('fault', ['disconnect', 'old target'])
def test_unconfirmed_shutdown_still_restores_driver_and_disables_motor(fault):
    from chopper_autotune import tmc
    sent = []

    def request(method, params):
        if fault == 'disconnect':
            raise OSError('socket lost')
        return {'status': {'extruder': {'target': 200.}}}

    kl = SimpleNamespace(gcode=sent.append, request=request)
    with pytest.raises(collect.RunStopped, match='heater shutdown'):
        extruder.restore_extruder(kl, tmc.DRIVERS['2209'], {'toff': 5}, None, False)
    assert sent[0] == extruder.heat_script(0)
    assert any('FIELD=toff VALUE=5' in script for script in sent)
    assert sent[-1] == 'SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0'


@pytest.mark.parametrize('args', [['--speed', '49'], ['--max-speed', '50'], ['--demo', '--speed', '50']])
def test_unreachable_speed_rejected_in_the_plan(printer, args):
    with pytest.raises(SystemExit, match='SPEED'):
        run_tool(printer, extruder.extruder_tune, ['extruder', '--dry-run', *args])
    assert not printer.scripts
