"""Current and Extruder can save what the owner saw without another printer run."""

import re
import time

import pytest

import klipper_front
from chopper_autotune import analyze, collect, current, dataset, extruder, review
from chopper_autotune.cli import main
from test_klipper_front import HOTEND, SOURCES, TUNED_HOTEND, assert_clean, printer_cfg, require, run_tool


@pytest.fixture
def printer(monkeypatch):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg(extra=HOTEND))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    return mk


def measure(mk, kind, *options):
    if kind == 'current':
        run, argv = current.current_tune, ['current']
    else:
        run = extruder.extruder_tune
        argv = ['extruder', '--speed', '5', '--tbl', '2', '--toff', '4', '--hstrt', '5', '--hend', '0']
    assert run_tool(mk.front, run, [*argv, '--yes', *options]) == 0
    assert_clean(mk.front)
    return dataset.load_json(review.path())


def save(record, *options):
    return main(['save', 'MOTOR=' + record['motors'], 'REVIEW=' + record['id'], *options])


@pytest.mark.parametrize('kind, motors', [('current', 'AB'), ('extruder', 'E')])
def test_review_saves_once_without_repeating_motion_or_heat(printer, kind, motors, capsys):
    record = measure(printer, kind)
    assert record['kind'] == kind and record['motors'] == motors
    assert re.fullmatch('[0-9a-f]{16}', record['id'])
    command = 'CHOPPER_SAVE MOTOR=%s REVIEW=%s' % (motors, record['id'])
    assert command in capsys.readouterr().out
    assert any(command in line for line in printer.front.console)
    if kind == 'current':
        assert '0.8' in record['lines'][0] and '0.60' in record['lines'][0]
        assert 'free-air' in ' '.join(record['lines'])
    else:
        assert '2/3/5/0' in record['lines'][0] and '2/4/5/0' in record['lines'][0]
    old = printer.front
    before = len(old.scripts)
    assert save(record, 'DRY_RUN=1') == 0
    assert not printer.uploads and not printer.restarts
    assert save(record) == 0
    assert all(script.startswith('RESPOND ') for script in old.scripts[before:])
    assert printer.restarts == 1
    if kind == 'current':
        assert printer.files['printer.cfg'].count('run_current: 0.60') == 2
    else:
        assert printer.settings()['tmc2209 extruder']['driver_toff'] == 4
    with pytest.raises(SystemExit, match='review'):
        save(record)
    assert printer.restarts == 1


@pytest.mark.parametrize('kind', ['current', 'extruder'])
@pytest.mark.parametrize('change', ['edited file', 'loaded config', 'result', 'wrong motors',
                                    'new run', 'hearing', 'rollback'])
def test_change_since_review_keeps_every_motor(printer, kind, change, monkeypatch):
    record = measure(printer, kind)
    stepper = 'extruder' if kind == 'extruder' else 'stepper_y'
    if change == 'edited file':
        printer.files['printer.cfg'] = printer.files['printer.cfg'].replace(
            '[tmc2209 %s]' % stepper, '[tmc2208 %s]' % stepper)
    elif change == 'loaded config':
        loaded = printer.settings()
        loaded[stepper]['microsteps'] = 32
        monkeypatch.setattr(printer, 'settings', lambda: loaded)
    elif change == 'result':
        if kind == 'current':
            state = dataset.load_json(current.STATE)
            state['B']['recommended'] = .9
            dataset.save_json(current.STATE, state)
        else:
            state = extruder.load_winner_state()
            state['fields']['hend'] += 1
            dataset.save_json(extruder.STATE, state)
    elif change == 'wrong motors':
        record['motors'] = 'A'
    elif change == 'new run':
        assert measure(printer, kind)['id'] != record['id']
    elif change == 'rollback':
        dataset.save_json(dataset.RESULTS_HOME / analyze.RESTORED, {record['motors'][-1]: time.time() + 1})
    original = dict(printer.files)
    reason = {'edited file': 'driver', 'loaded config': 'microsteps',
              'hearing': 'hearing overrides'}.get(change, 'review expired')
    with pytest.raises(SystemExit, match=reason):
        save(record, *(['AUDIBLE_KHZ=35'] if change == 'hearing' else []))
    assert not printer.uploads and not printer.restarts and printer.files == original


def test_a_single_current_review_ignores_the_previous_motor(printer):
    measure(printer, 'current', '--motor', 'b')
    record = measure(printer, 'current', '--motor', 'a')
    assert record['motors'] == 'A'
    assert save(record) == 0
    assert printer.settings()['tmc2209 stepper_x']['run_current'] == .6
    assert printer.settings()['tmc2209 stepper_y']['run_current'] == .8


@pytest.mark.parametrize('kind, pin, motor', [('current', 'P31', 'B'), ('extruder', 'P65', 'E')])
def test_measurement_review_expires_after_a_slope_change(monkeypatch, kind, pin, motor):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    hotend = HOTEND.replace('tmc2209', 'tmc2240').replace('sense_resistor: 0.110', 'rref: 12000')
    cfg = printer_cfg(driver='2240', extra=hotend)
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    record = measure(mk, kind)
    option = 'uart_pin: ' + pin
    mk.files['printer.cfg'] = cfg.replace(option, option + '\ndriver_SLOPE_CONTROL: 3')
    with pytest.raises(SystemExit, match='slope_control on motor ' + motor):
        save(record)
    assert not mk.uploads and not mk.restarts


@pytest.mark.parametrize('kind', ['current', 'extruder'])
def test_failed_measurement_cancels_the_previous_save(printer, monkeypatch, kind):
    record = measure(printer, 'current')
    with monkeypatch.context() as patch:
        def busy(kl):
            raise collect.PrinterBusy('busy')

        patch.setattr(current if kind == 'current' else extruder, 'refuse_if_printing', busy)
        with pytest.raises(collect.PrinterBusy):
            measure(printer, kind)
    assert not review.path().exists()
    with pytest.raises(SystemExit, match='review expired'):
        save(record)
    assert not printer.uploads and not printer.restarts


def test_dry_runs_and_extruder_demo_do_not_publish_a_save(printer):
    assert not measure(printer, 'current', '--dry-run')
    assert not measure(printer, 'extruder', '--dry-run')
    tuned = klipper_front.FrontMoonraker(printer.source, printer_cfg(extra=TUNED_HOTEND))
    assert not measure(tuned, 'extruder', '--demo')


@pytest.mark.parametrize('kind', ['current', 'extruder'])
def test_equal_settings_offer_no_save(printer, kind, capsys):
    if kind == 'current':
        record = measure(printer, kind, '--margin', '3')
    else:
        tuned = klipper_front.FrontMoonraker(printer.source, printer_cfg(extra=TUNED_HOTEND))
        record = measure(tuned, kind)
    assert record['kind'] == kind and record['motors'] == ''
    assert 'CHOPPER_SAVE' not in capsys.readouterr().out


@pytest.mark.parametrize('immediate', [False, True])
def test_current_never_saves_below_the_measured_threshold(printer, monkeypatch, immediate):
    monkeypatch.setattr('chopper_autotune.moonraker.Moonraker', lambda url: printer)
    with pytest.raises(SystemExit, match='MARGIN'):
        measure(printer, 'current', '--margin', '0', *(['--save'] if immediate else []))
    assert not review.path().exists() and not printer.uploads and not printer.restarts


@pytest.mark.parametrize('kind', ['current', 'extruder'])
def test_busy_printer_can_retry_measurement_save_when_idle(printer, monkeypatch, kind):
    record = measure(printer, kind)
    with monkeypatch.context() as patch:
        patch.setattr(printer, 'is_printing', lambda: True)
        with pytest.raises(collect.PrinterBusy):
            save(record)
    assert not printer.uploads and not printer.restarts
    assert save(record) == 0 and printer.restarts == 1


@pytest.mark.parametrize('change', ['edit', 'cleanup'])
def test_current_is_checked_again_at_the_write(printer, monkeypatch, change):
    record = measure(printer, 'current')
    original = analyze.active_config_files

    def change_file(mk):
        if change == 'edit':
            mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('run_current: 0.8', 'run_current: 0.5')
        else:
            dataset.save_json(current.STATE, {})
        return original(mk)

    monkeypatch.setattr(analyze, 'active_config_files', change_file)
    with pytest.raises(SystemExit, match='review expired'):
        save(record)
    assert not printer.uploads and not printer.restarts


@pytest.mark.parametrize('param, value', [('min-current', '0'), ('min-current', '0.81'),
                                         ('min-current', 'nan'), ('resolution', '0'),
                                         ('resolution', 'nan'), ('margin', 'inf')])
def test_invalid_current_search_stops_before_moving(printer, param, value):
    with pytest.raises(SystemExit, match=param.upper().replace('-', '_')):
        measure(printer, 'current', '--' + param, value)
    assert not printer.front.scripts and not review.path().exists()
