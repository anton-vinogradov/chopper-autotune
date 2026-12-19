"""Exercise the repeatability command on the socket of a virtual Klipper or Kalico."""
import pytest

from chopper_autotune import collect, dataset, klippy, repeatability
from chopper_autotune.cli import main
from chopper_autotune.klippy import Klippy, KlippyError
from test_klipper_front import SOURCES, assert_clean, printer_cfg
from test_rail import chips, running_client
from test_verify_front import connect_printer

PLAN = ['repeatability', 'MOTOR=B', 'SPEED=98']


def machine(monkeypatch, cfg, source=SOURCES[-1]):
    mk = connect_printer(monkeypatch, source, cfg)
    monkeypatch.setattr(repeatability, 'Klippy', klippy.Klippy)
    monkeypatch.setattr(repeatability, 'find_socket', klippy.find_socket)
    return mk


@pytest.fixture
def printer(monkeypatch):
    return machine(monkeypatch, printer_cfg())


def preview(argv=PLAN):
    assert main(argv) == 0
    plan = dataset.load_json(dataset.RESULTS_HOME / 'repeatability-plan.json')
    return [*argv, 'REVIEW=' + plan['id']]


def report():
    return dataset.load_json(dataset.RESULTS_HOME / 'repeatability.json')


def test_preview_is_separate_from_motion_and_the_previous_result(printer, capsys):
    dataset.write_json(dataset.RESULTS_HOME / 'repeatability.json', dict(id='previous'))
    assert main([*PLAN, 'DRY_RUN=1']) == 0
    assert not (dataset.RESULTS_HOME / 'repeatability-plan.json').exists()
    command = preview()
    assert not printer.front.scripts
    assert report() == dict(id='previous')
    output = capsys.readouterr().out
    assert '16 measurement moves' in output
    assert 'To start, run CHOPPER_REPEATABILITY ' + ' '.join(command[1:]) in output


def test_review_only_authorizes_the_exact_preview_once(printer):
    old = preview()
    command = preview()
    for changed in (old, [*PLAN[:2], 'SPEED=99', command[-1]], [*command, 'DRY_RUN=1']):
        with pytest.raises(SystemExit, match='without REVIEW'):
            main(changed)
    assert not printer.front.homings
    assert main(command) == 0
    with pytest.raises(SystemExit, match='without REVIEW'):
        main(command)
    assert len(printer.front.moves) == 16


def test_synchronous_preview_cannot_send_gcode_even_with_a_review(printer, monkeypatch):
    command = preview()
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    with pytest.raises(SystemExit, match='without REVIEW'):
        main(command)
    assert not printer.front.scripts


def test_a_current_change_on_the_other_motor_invalidates_the_plan(printer):
    command = preview()
    printer.gcode('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.4')
    with pytest.raises(SystemExit, match='without REVIEW'):
        main(command)
    assert not printer.front.homings and not printer.front.moves


@pytest.mark.parametrize('cfg, reason', [
    (printer_cfg('corexz'), 'corexz'),
    (printer_cfg('limited_cartesian'), 'limited_cartesian'),
    (printer_cfg('limited_corexy'), 'limited_corexy'),
    (printer_cfg(driver='2660'), '2660'),
    (printer_cfg(extra='[autotune_tmc stepper_x]'), 'klipper_tmc_autotune'),
    (printer_cfg().replace('P31\n', 'P31\nstealthchop_threshold: 99999\n'), 'spreadCycle'),
])
def test_unsupported_setups_stop_in_preview(monkeypatch, cfg, reason):
    mk = machine(monkeypatch, cfg)
    with pytest.raises(SystemExit, match=reason):
        main(PLAN)
    assert not mk.front.scripts and not report()


@pytest.mark.parametrize('speed, reason', [('500', 'cruise'), ('501', 'speed')])
def test_invalid_motion_limits_stop_in_preview(printer, speed, reason):
    with pytest.raises(SystemExit, match=reason):
        main([*PLAN[:2], 'SPEED=' + speed])
    assert not printer.front.scripts and not report()


def test_preview_rejects_an_extra_home_between_pairs(printer, monkeypatch):
    monkeypatch.setattr(collect, 'PARK_INTERVAL_MOVES', 15)
    with pytest.raises(SystemExit, match='extra homing'):
        main(PLAN)
    assert not printer.front.scripts


@pytest.mark.parametrize('stepper, field, value', [
    ('stepper_x', 'toff', 5), ('stepper_y', 'toff', 5),
    ('stepper_x', 'mres', 5), ('stepper_y', 'intpol', 0),
    ('stepper_x', 'shaft', 1), ('stepper_y', 'en_spreadcycle', 0),
    ('stepper_x', 'dedge', 1), ('stepper_y', 'dedge', 1),
])
def test_temporary_fields_stop_the_run_before_enabling_either_motor(printer, stepper, field, value):
    command = preview()
    printer.set_tmc_fields(stepper, {field: value})
    front = printer.front
    front.scripts.clear()
    with pytest.raises(collect.RunStopped, match='live'):
        main(command)
    assert not front.homings and not front.moves
    assert not any('SET_STEPPER_ENABLE' in script or 'SET_TMC_' in script for script in front.scripts)
    assert front.chips['tmc2209 ' + stepper].field(field) == value


@pytest.mark.parametrize('stepper, pin', [('stepper_x', 'P20'), ('stepper_y', 'P21')])
def test_no_enable_pin_does_not_reset_a_temporary_toff(monkeypatch, stepper, pin):
    mk = machine(monkeypatch, printer_cfg().replace('enable_pin: !%s\n' % pin, ''))
    mk.gcode('SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % stepper)
    mk.set_tmc_fields(stepper, {'toff': 5})
    with pytest.raises(collect.RunStopped, match='live'):
        main(preview())
    assert mk.front.chips['tmc2209 ' + stepper].field('toff') == 5
    assert not mk.front.homings and not mk.front.moves


def test_a_changed_slope_setting_stops_before_homing(monkeypatch):
    mk = machine(monkeypatch, printer_cfg(driver='2240'))
    command = preview()
    mk.set_tmc_fields('stepper_y', {'slope_control': 2})
    with pytest.raises(collect.RunStopped, match='slope_control'):
        main(command)
    assert not mk.front.homings and not mk.front.moves
    assert mk.front.chips['tmc2240 stepper_y'].field('slope_control') == 2


@pytest.mark.parametrize('when', ['before', 'during temperature poll'])
def test_print_takes_priority_before_homing(printer, monkeypatch, when):
    command = preview()
    printer.gcode('M18')

    def busy(client):
        return when == 'before' or client.stepper_states()['stepper_x']

    monkeypatch.setattr(Klippy, 'is_printing', busy)
    with pytest.raises(collect.PrinterBusy):
        main(command)
    front = printer.front
    assert not front.moves and not front.homings
    assert front.status({'stepper_enable': None})['stepper_enable']['steppers']['stepper_x'] \
        == (when == 'during temperature poll')


def test_an_unwritable_report_stops_before_homing_and_keeps_the_old_result(monkeypatch, printer):
    previous = dict(id='previous', complete=True)
    dataset.write_json(dataset.RESULTS_HOME / 'repeatability.json', previous)
    command = preview()
    monkeypatch.setattr(dataset, 'save_json', lambda *args: None)
    with pytest.raises(SystemExit, match='store repeatability'):
        main(command)
    assert not printer.front.homings and not printer.front.moves
    assert report() == previous


def test_no_success_when_the_final_result_cannot_be_written(monkeypatch, printer, capsys):
    command = preview()
    store = dataset.save_json

    def full_disk(path, data):
        if not printer.front.moves:
            store(path, data)

    monkeypatch.setattr(dataset, 'save_json', full_disk)
    with pytest.raises(SystemExit, match='store repeatability'):
        main(command)
    assert len(printer.front.moves) == 16 and len(printer.front.homings) == 2
    assert report()['complete'] is False
    assert 'Report saved' not in capsys.readouterr().out


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('driver', ['2209', '2240'])
def test_all_captures_use_the_owners_settings_at_the_requested_speed(monkeypatch, source, driver):
    mk = machine(monkeypatch, printer_cfg(driver=driver).replace('P31\n', 'P31\ndriver_TOFF: 5\n'), source)
    front = mk.front
    before = chips(front)
    assert main(preview()) == 0
    assert_clean(front)
    run = report()
    assert run['complete'] and run['cleanup_complete']
    assert run['motor'] == 'B' and run['driver'] == driver
    assert run['travel'] == pytest.approx(99.764)
    assert run['measure_time'] == .92 and run['trim'] == .1
    assert run['records'][0]['kind'] == 'baseline'
    samples = run['records'][1:]
    assert len(samples) == len(front.moves) == 16
    assert len(front.homings) == 2
    assert all(a['elapsed_s'] < b['elapsed_s'] for a, b in zip(samples, samples[1:]))
    for i, (row, move) in enumerate(zip(samples, front.moves)):
        assert move['stepper'] == 'stepper_y'
        assert move['speed'] == run['speed'] == row['speed'] == 98
        assert move['accel'] == run['accel'] == 1000
        assert row['iteration'] == i // 2 and row['direction'] == (-1) ** i
        assert move['distance'] == row['direction'] * run['travel']
        assert move['chips'] == before
        assert row['toff'] == run['registers']['toff'] == 5
    assert chips(front) == before
    assert not any('SET_TMC_' in script for script in front.scripts)
    assert not mk.uploads and not mk.restarts


def test_a_disabled_motor_without_an_enable_pin_can_be_measured(monkeypatch):
    cfg = printer_cfg().replace('enable_pin: !P20\n', '').replace('enable_pin: !P21\n', '')
    mk = machine(monkeypatch, cfg)
    mk.gcode('M18')
    assert main(preview(['repeatability', 'MOTOR=A', 'SPEED=50'])) == 0
    assert report()['motor'] == 'A' and report()['measure_time'] == 1.25
    assert all(move['chips']['tmc2209 stepper_x']['toff'] == 3 for move in mk.front.moves)


def test_repeatability_leaves_tune_verify_and_save_untouched(printer):
    files = ('review.json', 'state.json', 'verify-plan.json', 'verification.json', 'verify/A.json')
    before = {name: dict(id=name) for name in files}
    for name in files:
        dataset.write_json(dataset.RESULTS_HOME / name, before[name])
    assert main(preview()) == 0
    for name in files:
        assert dataset.load_json(dataset.RESULTS_HOME / name) == before[name]
    assert not (dataset.RESULTS_HOME / 'datasets').exists()


@pytest.mark.parametrize('stalled', [1, 4], ids=['at rest', 'during the third move'])
def test_no_retry_or_summary_after_a_lost_capture(monkeypatch, printer, stalled):
    command = preview()
    client = running_client(printer.front, failing={stalled})
    monkeypatch.setattr(printer.front, 'connect', lambda: client)
    assert main(command) == 2
    assert len(printer.front.moves) == stalled - 1
    run = report()
    assert not run['complete'] and 'directions' not in run
    assert run['records'][-1]['status'] == 'failed'


def test_an_overflow_during_the_last_move_invalidates_the_series(monkeypatch, printer):
    capture = collect.capture_stream

    def lose_samples(hw, *args):
        samples = capture(hw, *args)
        if len(printer.front.moves) == 16:
            hw.kl.overflows += 1
        return samples

    monkeypatch.setattr(collect, 'capture_stream', lose_samples)
    assert main(preview()) == 2
    assert len(printer.front.moves) == 16
    assert not report()['complete'] and report()['records'][-1]['score']['overflows'] == 1


def test_stop_after_a_forward_move_leaves_the_settings_and_rehomes(printer, monkeypatch):
    original = chips(printer.front)
    wait = Klippy.wait_for_sample

    def stop(client, *args):
        if len(printer.front.moves) == 3:
            raise SystemExit(143)
        return wait(client, *args)

    monkeypatch.setattr(Klippy, 'wait_for_sample', stop)
    with pytest.raises(SystemExit, match='143'):
        main(preview())
    assert len(printer.front.moves) == 3 and len(printer.front.homings) == 2
    assert chips(printer.front) == original and not report().get('complete')


def test_driver_read_failure_before_a_move_excludes_even_a_final_home(monkeypatch, printer):
    output = Klippy.gcode_output
    failed = []

    def fail_once(client, script):
        if len(printer.front.moves) == 1 and not failed:
            failed.append(script)
            raise KlippyError('register timeout')
        return output(client, script)

    monkeypatch.setattr(Klippy, 'gcode_output', fail_once)
    with pytest.raises(collect.GantryUnhomed, match='register timeout'):
        main(preview())
    assert len(printer.front.moves) == len(printer.front.homings) == 1
    assert not report().get('complete')


def test_driver_warning_during_capture_stops_without_homing_again(printer, monkeypatch):
    status = Klippy.status

    def overheat(client):
        state = status(client)
        if printer.front.moves:
            state['tmc2209 stepper_y']['drv_status'] = {'otpw': 1}
        return state

    monkeypatch.setattr(Klippy, 'status', overheat)
    with pytest.raises(collect.DriverTooHot):
        main(preview())
    assert len(printer.front.moves) == len(printer.front.homings) == 1
    assert not report()['complete'] and len(report()['records']) == 2


@pytest.mark.parametrize('homing', [1, 2])
def test_a_homing_macro_changing_the_current_invalidates_the_result(printer, monkeypatch, homing):
    send = Klippy.gcode

    def low_current(client, script):
        send(client, script)
        if script.startswith('G28 X Y') and len(printer.front.homings) == homing:
            send(client, 'SET_TMC_CURRENT STEPPER=stepper_y CURRENT=0.4')

    monkeypatch.setattr(Klippy, 'gcode', low_current)
    with pytest.raises(collect.RunStopped, match='current'):
        main(preview())
    assert len(printer.front.homings) == homing
    assert len(printer.front.moves) == (0 if homing == 1 else 16)
    assert not report()['complete'] and not report()['cleanup_complete']


@pytest.mark.parametrize('moves', [1, 16])
def test_a_print_starting_after_motion_blocks_more_moves_and_homing(monkeypatch, printer, moves):
    front = printer.front
    monkeypatch.setattr(Klippy, 'is_printing', lambda client: len(front.moves) >= moves)
    with pytest.raises(collect.PrinterBusy, match='X/Y'):
        main(preview())
    assert len(front.moves) == moves and len(front.homings) == 1
    assert not report()['complete'] and not report()['cleanup_complete']


def test_a_cartesian_offset_can_put_the_stroke_beyond_the_rail(monkeypatch):
    mk = machine(monkeypatch, printer_cfg('cartesian'))
    command = preview()
    mk.gcode('SET_GCODE_OFFSET Y=50')
    with pytest.raises(SystemExit, match='X/Y G-code offset'):
        main(command)
    assert not mk.front.homings and not mk.front.moves
    assert mk.front.status({'gcode_move': None})['gcode_move']['homing_origin'][1] == 50


def test_a_homing_override_cannot_start_the_series_away_from_center(monkeypatch):
    mk = machine(monkeypatch, printer_cfg('cartesian'))
    send = Klippy.gcode

    def offset_after_homing(client, script):
        send(client, script.replace('G28 X Y\nG90', 'G28 X Y\nSET_GCODE_OFFSET Y=50\nG90'))

    monkeypatch.setattr(Klippy, 'gcode', offset_after_homing)
    with pytest.raises(collect.GantryUnhomed, match='center'):
        main(preview())
    assert len(mk.front.homings) == 1 and not mk.front.moves
    assert mk.front.toolhead.get_position()[1] == 175


def test_an_active_mesh_stays_loaded_and_stops_the_preview(monkeypatch):
    mk = machine(monkeypatch, printer_cfg(extra='[bed_mesh]\n[bed_mesh saved]\n'))
    mk.gcode('BED_MESH_PROFILE LOAD=saved')
    with pytest.raises(SystemExit, match='Active bed mesh'):
        main(PLAN)
    assert mk.front.printer.objects['bed_mesh'].loaded == 'saved'
    assert not mk.front.homings and not mk.front.moves


@pytest.mark.parametrize('limit', ['VELOCITY=50', 'ACCEL=300'])
def test_temporary_limits_below_the_planned_stroke_block_motion(printer, limit):
    command = preview()
    printer.gcode('SET_VELOCITY_LIMIT ' + limit)
    with pytest.raises(SystemExit, match='motion limits'):
        main(command)
    assert not printer.front.moves and not printer.front.homings


def test_a_print_starting_during_the_final_driver_check_takes_priority(monkeypatch, printer):
    front = printer.front
    read = Klippy.gcode_output
    active = False

    def start_print(client, script):
        nonlocal active
        if len(front.moves) == 16:
            active = True
        return read(client, script)

    monkeypatch.setattr(Klippy, 'gcode_output', start_print)
    monkeypatch.setattr(Klippy, 'is_printing', lambda client: active)
    with pytest.raises(collect.PrinterBusy):
        main(preview())
    assert len(front.moves) == 16 and len(front.homings) == 1
    assert not report()['complete']
