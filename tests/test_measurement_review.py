"""Current and Extruder can save what the owner saw without another printer run."""

import http.client
import re
import time
import urllib.error

import pytest

import klipper_front
from chopper_autotune import analyze, collect, current, dataset, extruder, review
from chopper_autotune.cli import main
from chopper_autotune.moonraker import Moonraker, MoonrakerError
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
    record = measure(mk, kind, *(['--hend', '2'] if kind == 'extruder' else []))
    option = 'uart_pin: ' + pin
    mk.files['printer.cfg'] = cfg.replace(option, option + '\ndriver_SLOPE_CONTROL: 3')
    with pytest.raises(SystemExit, match='slope_control on motor ' + motor):
        save(record)
    assert not mk.uploads and not mk.restarts


def test_invalid_tune_keeps_current_confirmation(printer):
    record = measure(printer, 'current')
    with pytest.raises(SystemExit, match='MOTOR='):
        main(['tune', 'SPEED=60'])
    assert save(record, 'DRY_RUN=1') == 0
    assert not printer.uploads and not printer.restarts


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


def repeated_current(printer):
    """Two restores leave identical copies under both backups/ and originals/."""
    for _ in range(2):
        assert save(measure(printer, 'current')) == 0
        assert main(['restore', 'BACKUP=1']) == 0
    assert printer.files[analyze.backup_name('printer.cfg')] == printer.files['printer.cfg']
    printer.uploads.clear()
    return measure(printer, 'current')


def test_current_after_a_rollback_reuses_the_matching_backup(printer):
    record = repeated_current(printer)
    original = printer.files['printer.cfg']
    assert save(record) == 0
    assert printer.uploads == [analyze.LAST_SAVE, 'printer.cfg']
    assert main(['restore', 'BACKUP=1']) == 0
    assert printer.files['printer.cfg'] == original


def test_changed_backup_stops_the_journal_without_consuming_the_review(printer, monkeypatch):
    record = repeated_current(printer)
    name = analyze.backup_name('printer.cfg')
    original = printer.files[name]

    def edit_after_preview(mk, lines):
        mk.files[name] = '# edited\n' + original

    with monkeypatch.context() as patch:
        patch.setattr(analyze, 'tell', edit_after_preview)
        with pytest.raises(SystemExit, match='Backup copies changed'):
            save(record)
    assert not printer.uploads
    printer.files[name] = original
    assert save(record) == 0


@pytest.mark.parametrize('identical', [False, True], ids=['backup first', 'journal first'])
def test_first_connection_refusal_keeps_current_for_a_single_retry(printer, monkeypatch, identical):
    record = repeated_current(printer) if identical else measure(printer, 'current')
    before = dict(printer.files)
    attempts = []

    def offline(*args, **kwargs):
        raise MoonrakerError('offline')

    def refused(connection):
        patch.setattr(printer, 'download_config', offline)
        patch.setattr(printer, 'settings', offline)
        raise ConnectionRefusedError('connection refused')

    def upload(name, text):
        attempts.append(name)
        Moonraker().upload_config(name, text)

    with monkeypatch.context() as patch:
        patch.setattr(printer, 'upload_config', upload)
        patch.setattr(http.client.HTTPConnection, 'connect', refused)
        with pytest.raises(MoonrakerError, match='retry the same Save command'):
            save(record)
    assert attempts == [analyze.LAST_SAVE if identical else analyze.backup_name('printer.cfg')]
    assert printer.files == before
    assert save(record) == 0
    with pytest.raises(SystemExit, match='review expired'):
        save(record)


def test_a_connection_error_after_sending_body_bytes_expires_the_review(printer, monkeypatch):
    record = measure(printer, 'current')
    bodies = []

    def interrupted(connection, data):
        if data.startswith(b'POST '):
            return
        bodies.append(data)
        raise ConnectionRefusedError()

    def offline(*args, **kwargs):
        raise MoonrakerError('offline')

    def upload(name, text):
        patch.setattr(printer, 'download_config', offline)
        Moonraker().upload_config(name, text)

    with monkeypatch.context() as patch:
        patch.setattr(printer, 'upload_config', upload)
        patch.setattr(http.client.HTTPConnection, 'send', interrupted)
        with pytest.raises(MoonrakerError):
            save(record)
    assert b'printer.cfg.bak' in b''.join(bodies)
    with pytest.raises(SystemExit, match='review expired'):
        save(record)


@pytest.mark.parametrize('failure', ['after backup', 'redirect', 'lost reply', 'timeout'])
def test_uncertain_or_later_upload_cannot_reuse_current_review(printer, monkeypatch, failure):
    record = measure(printer, 'current')
    attempts = []
    upload = printer.upload_config

    def offline(*args, **kwargs):
        raise MoonrakerError('offline')

    def fail(req, timeout):
        patch.setattr(printer, 'download_config', offline)
        if failure == 'redirect':
            # A second connection can fail after the first server took the body.
            assert req.data.read()
        if failure == 'lost reply':
            raise http.client.RemoteDisconnected()
        if failure == 'timeout':
            raise urllib.error.URLError(TimeoutError())
        raise urllib.error.URLError(ConnectionRefusedError())

    def send(name, text):
        attempts.append(name)
        if failure == 'after backup' and name != analyze.LAST_SAVE:
            return upload(name, text)
        Moonraker().upload_config(name, text)

    with monkeypatch.context() as patch:
        patch.setattr(printer, 'upload_config', send)
        patch.setattr('urllib.request.urlopen', fail)
        with pytest.raises(MoonrakerError):
            save(record)
    assert attempts[-1] == (analyze.LAST_SAVE if failure == 'after backup' else
                            analyze.backup_name('printer.cfg'))
    with pytest.raises(SystemExit, match='review expired') as expired:
        save(record)
    assert 'CHOPPER_TUNE' not in str(expired.value)
    assert not printer.restarts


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


@pytest.mark.parametrize('immediate', [False, True])
def test_equal_vibration_keeps_owner_outside_the_grid(printer, monkeypatch, immediate):
    # The edge penalty and hearing can separate scores even on identical measurements.
    cfg = printer_cfg(extra=TUNED_HOTEND.replace('TOFF: 4', 'TOFF: 5'))
    mk = klipper_front.FrontMoonraker(printer.source, cfg)
    monkeypatch.setattr('chopper_autotune.moonraker.Moonraker', lambda url: mk)
    monkeypatch.setattr(mk.front, 'vibration', lambda move: 100.)
    record = measure(mk, 'extruder', *(['--save'] if immediate else []))
    assert not mk.uploads and not mk.restarts
    assert not record.get('motors')
    assert extruder.load_winner_state()['fields']['toff'] == 5


def test_extruder_needs_no_x_driver(printer):
    cfg = re.sub(r'\[tmc2209 stepper_x\][^\[]+', '', printer_cfg(extra=HOTEND))
    mk = klipper_front.FrontMoonraker(printer.source, cfg)
    assert measure(mk, 'extruder')['motors'] == 'E'


@pytest.mark.parametrize('during_heat', [False, True])
def test_extruder_leaves_temporary_registers_alone(printer, monkeypatch, during_heat):
    front = printer.front
    change = 'SET_TMC_FIELD STEPPER=extruder FIELD=toff VALUE=5'
    if during_heat:
        wait = extruder.wait_for_heat

        def change_during_heat(*args):
            wait(*args)
            front.run(change)

        monkeypatch.setattr(extruder, 'wait_for_heat', change_during_heat)
    else:
        front.run(change)
    with pytest.raises(collect.RunStopped, match='TOFF'):
        measure(printer, 'extruder')
    assert front.chips['tmc2209 extruder'].chopper()['toff'] == 5
    assert not front.moves and not front.printer.objects['extruder'].target_temp
    if not during_heat:
        assert not any('SET_HEATER_TEMPERATURE' in s for s in front.scripts)


def test_overflow_aborts_the_extruder_and_retires_the_previous_winner(printer, monkeypatch):
    assert measure(printer, 'extruder')['motors'] == 'E'
    stream = extruder.capture_stream
    calls = []

    def lost(hw, *args, **kwargs):
        data = stream(hw, *args, **kwargs)
        calls.append(True)
        hw.kl.overflows += 1
        return data

    monkeypatch.setattr(extruder, 'capture_stream', lost)
    with pytest.raises(collect.RunStopped, match='overflow'):
        measure(printer, 'extruder')
    assert len(calls) == 1 and not printer.front.printer.objects['extruder'].target_temp
    assert not review.path().exists() and extruder.load_winner_state() is None
    assert main(['save', 'MOTOR=E']) == 0
    assert not printer.uploads and not printer.restarts


@pytest.mark.parametrize('change', ['legacy', 'incomplete', 'current', 'file'])
def test_unreviewed_extruder_save_requires_the_same_complete_comparison(printer, monkeypatch, change):
    record = measure(printer, 'extruder')
    state = extruder.load_winner_state()
    if change == 'legacy':
        state = {'driver': state['driver'], 'fields': state['fields']}
        dataset.save_json(extruder.STATE, state)
        command = review.publish_measurement('extruder', printer.settings(), 'E', state, record['lines'])
        with pytest.raises(SystemExit, match='comparison'):
            main(['save', *command.split()[1:]])
    elif change == 'incomplete':
        state['comparison'][0]['magnitudes'].pop()
        dataset.save_json(extruder.STATE, state)
    elif change == 'current':
        settings = printer.settings()
        settings['tmc2209 extruder']['run_current'] = .7
        monkeypatch.setattr(printer, 'settings', lambda: settings)
    else:
        printer.files['printer.cfg'] = printer.files['printer.cfg'].replace('run_current: 0.5',
                                                                          'run_current: 0.7')
    with pytest.raises(SystemExit, match='comparison|run_current'):
        main(['save', 'MOTOR=E'])
    assert not printer.uploads and not printer.restarts


@pytest.mark.parametrize('fault', ['loaded config', 'pending edit', 'result', None])
def test_extruder_auto_save_checks_the_same_result_after_cleanup(printer, monkeypatch, fault):
    monkeypatch.setattr('chopper_autotune.moonraker.Moonraker', lambda url: printer)
    original = analyze.active_config_files

    def files(mk):
        if fault == 'pending edit':
            mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('run_current: 0.5', 'run_current: 0.7')
        elif fault == 'result':
            dataset.save_json(extruder.STATE, {})
        return original(mk)

    if fault == 'loaded config':
        settings = printer.settings()
        settings['extruder']['microsteps'] = 32
        monkeypatch.setattr(printer, 'settings', lambda: settings)
    monkeypatch.setattr(analyze, 'active_config_files', files)
    if fault:
        with pytest.raises(SystemExit, match='microsteps|run_current|review expired'):
            measure(printer, 'extruder', '--save')
        assert not printer.uploads and not printer.restarts
    else:
        assert not measure(printer, 'extruder', '--save')
        assert printer.restarts == 1 and printer.settings()['tmc2209 extruder']['driver_toff'] == 4


def test_stopping_during_the_next_heat_retires_the_previous_extruder_result(printer, monkeypatch):
    assert measure(printer, 'extruder')['motors'] == 'E'

    def stop(*args):
        raise SystemExit(143)

    monkeypatch.setattr(extruder, 'wait_for_heat', stop)
    with pytest.raises(SystemExit) as stopped:
        measure(printer, 'extruder')
    assert stopped.value.code == 143
    assert not review.path().exists() and extruder.load_winner_state() is None
    assert not printer.front.printer.objects['extruder'].target_temp
    assert main(['save', 'MOTOR=E']) == 0
    assert not printer.uploads and not printer.restarts
