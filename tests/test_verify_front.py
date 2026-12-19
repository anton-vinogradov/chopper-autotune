"""Verify an unsaved Tune result through the Klipper socket and the macro's CLI."""
import pytest

import klipper_front
from chopper_autotune import analyze, collect, dataset, klippy, tmc, verify
from chopper_autotune.cli import main
from chopper_autotune.klippy import Klippy, KlippyError
from chopper_autotune.verification_report import replay
from test_apply_demo import analyze_through, sent_since
from test_klipper_front import SOURCES, assert_clean, printer_cfg, require
from test_rail import chips, running_client, tune_through

SECTION = 'tmc2209 stepper_x'
PLAN = ['verify', 'MOTOR=A', 'SPEEDS=25,50']


def connect_printer(monkeypatch, source, cfg):
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    mk = klipper_front.FrontMoonraker(source, cfg)
    # CLI failures reconnect to show the reason on the printer's display.
    for module in (verify, klippy):
        monkeypatch.setattr(module, 'Klippy', lambda path: mk.front)
        monkeypatch.setattr(module, 'find_socket', lambda explicit=None: '<front>')
    return mk


@pytest.fixture
def printer(monkeypatch):
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6\n'
                                'stealthchop_threshold: 999999')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    front = tune_through(mk, monkeypatch, [
        '--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
    assert_clean(front)
    front.moves.clear()
    front.homings.clear()
    front.scripts.clear()
    return mk


def preview(argv):
    assert main(argv) == 0
    plan = dataset.load_json(dataset.RESULTS_HOME / 'verify-plan.json')
    return [*argv, 'REVIEW=' + plan['id']]


def test_preview_never_issues_gcode(printer):
    preview(PLAN)
    assert printer.front.scripts == []


def tune_with_matching_b(monkeypatch, motors):
    cfg = printer_cfg().replace('uart_pin: P31', 'uart_pin: P31\ndriver_TOFF: 4\ndriver_HEND: 3')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    front = tune_through(mk, monkeypatch, [
        '--motor', motors, '--no-raw', '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0:3'])
    _, run = next(analyze.motor_runs('y'))
    assert run['winner'] == run['tune_comparison']['current']
    front.scripts.clear()
    return front


@pytest.mark.parametrize('motors', ['B', 'AB'])
def test_verify_explains_when_tune_kept_the_owners_registers(monkeypatch, motors):
    front = tune_with_matching_b(monkeypatch, motors)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    with pytest.raises(SystemExit) as refused:
        main(['verify', 'MOTOR=B'])
    assert str(refused.value) == 'Tune kept your registers for motor B. There is nothing to compare.'
    assert not front.scripts and not (dataset.RESULTS_HOME / 'verify-plan.json').exists()


def test_only_the_changed_motor_remains_available_to_verify_and_save(monkeypatch):
    tune_with_matching_b(monkeypatch, 'AB')
    review = dataset.load_json(dataset.RESULTS_HOME / 'review.json')
    assert review['motors'] == 'A'
    preview(PLAN)
    with pytest.raises(SystemExit, match='MOTOR'):
        main(['save', 'REVIEW=' + review['id']])
    assert main(['save', 'MOTOR=A', 'REVIEW=' + review['id'], 'DRY_RUN=1']) == 0


def test_each_speed_gets_four_fresh_rounds_on_the_owners_registers_and_the_candidate(printer):
    front = printer.front
    original = chips(front)
    _, tune = next(analyze.motor_runs('x'))
    own = tune['tune_comparison']['current']
    candidate = tune['winner']
    assert own['toff'] == 6 and candidate != own
    assert main(preview(PLAN)) == 0
    assert_clean(front)
    report = dataset.load_json(dataset.RESULTS_HOME / 'verification.json')
    assert report['motor'] == 'A' and report['speeds'] == [25, 50, 60]
    assert report['outcome'] == 'lower'
    measured = [row for row in report['records'] if row['kind'] == 'move']
    assert len(measured) == len(front.moves) == 48
    rounds = [([25, 50, 60], own, candidate), ([60, 50, 25], candidate, own),
              ([25, 50, 60], candidate, own), ([60, 50, 25], own, candidate)]
    expected = [(i, speed, fields, direction) for i, (speeds, first, second) in enumerate(rounds)
                for speed in speeds for fields in (first, second) for direction in (1, -1)]
    for move, row, (i, speed, fields, direction) in zip(front.moves, measured, expected):
        assert move['stepper'] == 'stepper_x'
        assert move['speed'] == row['speed'] == speed
        assert direction * move['distance'] > 0
        assert row['iteration'] == i and row['direction'] == direction
        assert move['chips'][SECTION]['en_spreadcycle'] == 1
        for key, value in fields.items():
            assert move['chips'][SECTION][key] == row[key] == value
    assert chips(front) == original
    assert len(front.homings) == 2 and front.homings[-1]['chips'] == original


def test_verification_leaves_the_reviewed_save_and_panel_result_intact(printer):
    review = dataset.load_json(dataset.RESULTS_HOME / 'review.json')
    panel = dataset.load_json(dataset.RESULTS_HOME / 'state.json')
    assert review['motors'] == 'AB' and panel['x']
    assert main(preview(PLAN)) == 0
    assert dataset.load_json(dataset.RESULTS_HOME / 'state.json') == panel
    assert main(['save', 'MOTOR=AB', 'REVIEW=' + review['id'], 'DRY_RUN=1']) == 0
    assert not printer.uploads and not printer.restarts


def save_from_tune(printer):
    line, = [line for line in printer.front.console if 'CHOPPER_SAVE MOTOR=AB REVIEW=' in line]
    return ['save', *line.partition('CHOPPER_SAVE ')[2].split()]


def verify_worse_return(printer, capsys):
    save = save_from_tune(printer)
    vibration = printer.front.vibration

    def louder_return(move):
        if move['stepper'] == 'stepper_x' and move['speed'] == 50 and move['distance'] < 0:
            return 150 if move['chips'][SECTION]['toff'] == 4 else 100
        return vibration(move)

    printer.front.vibration = louder_return
    assert main(preview(PLAN)) == 0
    output = capsys.readouterr().out
    assert 'Keep your settings' in output
    line, = [line for line in output.splitlines() if line.startswith('50 mm/s reverse ')]
    assert 'higher in all rounds' in line
    return save, line.split()[3]


@pytest.mark.parametrize('next_check', ['verify B', 'preview A', 'omit 50'])
def test_save_preview_keeps_the_warning_for_motor_a(printer, capsys, next_check):
    save, change = verify_worse_return(printer, capsys)
    if next_check == 'verify B':
        assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=25,50'])) == 0
        assert 'Lower vibration' in capsys.readouterr().out
    elif next_check == 'omit 50':
        assert main(preview(['verify', 'MOTOR=A', 'SPEEDS=25'])) == 0
        assert 'Lower vibration' in capsys.readouterr().out
    else:
        preview(['verify', 'MOTOR=A', 'SPEEDS=25'])
        capsys.readouterr()

    assert main(save + ['DRY_RUN=1']) == 0
    output = capsys.readouterr().out
    assert any('Verify A' in line and '50 mm/s reverse' in line and change in line
               for line in output.splitlines()), output
    assert not printer.uploads and not printer.restarts


def test_saving_b_does_not_remove_the_warning_for_a(printer, capsys):
    _, change = verify_worse_return(printer, capsys)
    assert main(['save', 'MOTOR=B']) == 0
    assert 'Verify A' not in capsys.readouterr().out
    assert printer.restarts == 1
    assert main(['save', 'MOTOR=A', 'DRY_RUN=1']) == 0
    output = capsys.readouterr().out
    assert 'Verify A' in output and change in output


def test_rechecking_all_speeds_can_clear_a_warning(printer, capsys):
    original = printer.front.vibration
    save, _ = verify_worse_return(printer, capsys)
    printer.front.vibration = original
    assert main(preview(PLAN)) == 0
    assert 'Lower vibration' in capsys.readouterr().out
    assert main(save + ['DRY_RUN=1']) == 0
    assert 'Verify A' not in capsys.readouterr().out
    assert not dataset.load_json(dataset.RESULTS_HOME / 'review.json').get('verify_warnings')


def test_a_new_tune_with_the_same_winner_does_not_inherit_the_warning(printer, monkeypatch, capsys):
    verify_worse_return(printer, capsys)
    _, first = next(analyze.motor_runs('x'))
    tune_through(printer, monkeypatch, [
        '--motor', 'A', '--speed', '60', '--no-raw', '--tbl', '2', '--toff', '3:6',
        '--hstrt', '5', '--hend', '0:3'])
    _, second = next(analyze.motor_runs('x'))
    assert first['winner'] == second['winner']
    capsys.readouterr()
    assert main(['save', 'MOTOR=A', 'DRY_RUN=1']) == 0
    output = capsys.readouterr().out
    assert 'would save' in output and 'Verify A' not in output


@pytest.mark.parametrize('command', ['review', 'manual', 'analyze'])
def test_a_verified_increase_stops_the_whole_write(printer, capsys, command):
    save, change = verify_worse_return(printer, capsys)
    if command == 'manual':
        save = ['save', 'MOTOR=AB']
    elif command == 'analyze':
        save = ['analyze', 'MOTOR=A', 'SAVE=1', '--no-html']
    printer.front.console.clear()
    before = dict(printer.files)
    with pytest.raises(SystemExit, match='Nothing saved') as stop:
        main(save)
    assert 'Verify A' in str(stop.value) and change in str(stop.value)
    assert any('Verify A' in line and change in line for line in printer.front.console)
    assert printer.files == before and not printer.uploads and not printer.restarts


def test_analyze_on_a_second_machine_checks_the_warning_on_the_printer(
        printer, capsys, tmp_path, monkeypatch):
    _, change = verify_worse_return(printer, capsys)
    root, _ = next(analyze.motor_runs('x'))
    for path in (dataset.RESULTS_HOME / 'verify').glob('*.json'):
        printer.files['chopper-autotune/verify/' + path.name] = path.read_text()
    monkeypatch.setattr(dataset, 'RESULTS_HOME', tmp_path / 'second-machine')
    with pytest.raises(SystemExit, match='Nothing saved') as stop:
        main(['analyze', str(root), 'SAVE=1', '--no-html'])
    assert 'Verify A' in str(stop.value) and change in str(stop.value)
    assert not printer.uploads and not printer.restarts


def confirm_after_warning(printer, save):
    printer.front.console.clear()
    with pytest.raises(SystemExit, match='Nothing saved'):
        main(save)
    command = save_from_tune(printer)
    assert command != save
    return command


def test_the_new_confirmation_saves_the_reviewed_pair_once(printer, capsys):
    save, change = verify_worse_return(printer, capsys)
    confirm = confirm_after_warning(printer, save)
    assert main(confirm + ['DRY_RUN=1']) == 0
    assert not printer.uploads and not printer.restarts
    console = printer.front.console
    console.clear()
    assert main(confirm) == 0
    assert any('Verify A' in line and change in line for line in console)
    assert printer.restarts == 1
    with pytest.raises(SystemExit, match='review expired'):
        main(confirm)
    assert printer.restarts == 1


@pytest.mark.parametrize('repeat', ['lower', 'same increase'])
def test_the_new_confirmation_expires_after_another_verify(printer, capsys, repeat):
    original = printer.front.vibration
    save, _ = verify_worse_return(printer, capsys)
    confirm = confirm_after_warning(printer, save)
    if repeat == 'lower':
        printer.front.vibration = original
    assert main(preview(PLAN)) == 0
    expected = 'Lower vibration' if repeat == 'lower' else 'Keep your settings'
    assert expected in capsys.readouterr().out
    with pytest.raises(SystemExit, match='review expired'):
        main(confirm)
    assert not printer.uploads and not printer.restarts


def test_save_preview_warns_about_a_lost_verify_capture(printer, monkeypatch, capsys):
    save = save_from_tune(printer)
    command = preview(PLAN)
    client = running_client(printer.front, failing={4})
    monkeypatch.setattr(printer.front, 'connect', lambda: client)
    assert main(command) == 2
    assert 'Insufficient data' in capsys.readouterr().out

    assert main(save + ['DRY_RUN=1']) == 0
    output = capsys.readouterr().out
    assert any('Verify A' in line and 'inconclusive' in line.lower()
               for line in output.splitlines()), output
    assert not printer.uploads and not printer.restarts
    console = printer.front.console
    console.clear()
    assert main(save) == 0
    assert any('Verify A was inconclusive' in line for line in console)
    assert printer.restarts == 1


def test_apply_cannot_erase_an_earlier_verify_warning_before_motion(printer, monkeypatch, capsys):
    save, change = verify_worse_return(printer, capsys)
    report = dataset.RESULTS_HOME / 'verification.json'
    previous = report.read_bytes()
    analyze_through(printer, monkeypatch, 'CHOPPER_ANALYZE MOTOR=A APPLY=1')
    printer.front.moves.clear()
    printer.front.homings.clear()
    command = preview(PLAN)
    with pytest.raises(collect.RunStopped, match='DUMP_TMC'):
        main(command)
    assert not printer.front.moves and not printer.front.homings
    assert not (dataset.RESULTS_HOME / 'verify-plan.json').exists()
    assert report.read_bytes() == previous

    printer.gcode('RESTART')
    capsys.readouterr()
    assert main(save + ['DRY_RUN=1']) == 0
    assert any('50 mm/s reverse' in line and change in line
               for line in capsys.readouterr().out.splitlines())
    assert not printer.uploads


@pytest.mark.parametrize('refusal', ['unhomed Z', 'hot driver'])
def test_preflight_refusal_keeps_the_last_report_and_save_warning(printer, monkeypatch, capsys, refusal):
    save, change = verify_worse_return(printer, capsys)
    report = dataset.RESULTS_HOME / 'verification.json'
    previous = report.read_bytes()
    front = printer.front
    if refusal == 'unhomed Z':
        front.fileconfig.add_section('safe_z_home')
        front.fileconfig.set('safe_z_home', 'z_hop', '5')
        front.fileconfig.set('safe_z_home', 'home_xy_position', '125,125')
        printer.gcode('M18')
        failure = collect.ZNotHomed
    else:
        status = Klippy.status

        def too_hot(client):
            state = status(client)
            if SECTION in state:
                state[SECTION]['drv_status'] = {'otpw': 1}
            return state

        monkeypatch.setattr(Klippy, 'status', too_hot)
        failure = collect.DriverTooHot
    front.moves.clear()
    front.homings.clear()
    front.head_moves.clear()
    command = preview(PLAN)
    with pytest.raises(failure):
        main(command)
    assert not front.moves and not front.homings and not front.head_moves
    assert not (dataset.RESULTS_HOME / 'verify-plan.json').exists()
    assert report.read_bytes() == previous
    capsys.readouterr()
    assert main(save + ['DRY_RUN=1']) == 0
    assert any('50 mm/s reverse' in line and change in line
               for line in capsys.readouterr().out.splitlines())


def test_a_print_started_during_the_driver_poll_prevents_homing(printer, monkeypatch):
    front = printer.front
    command = preview(PLAN)
    printer.gcode('M18')

    def started(client):
        return front.status({'stepper_enable': None})['stepper_enable']['steppers']['stepper_x']

    monkeypatch.setattr(Klippy, 'is_printing', started)
    with pytest.raises(collect.PrinterBusy):
        main(command)
    assert not front.homings and not front.moves
    # A running print owns the motors.
    assert front.status({'stepper_enable': None})['stepper_enable']['steppers']['stepper_x']
    assert not dataset.load_json(dataset.RESULTS_HOME / 'review.json').get('verify_unfinished')


@pytest.mark.parametrize('failure', ['stop during driver poll', 'stop during print check', 'warning storage'])
def test_interrupted_start_releases_the_motors_enabled_for_the_temperature_check(
        printer, monkeypatch, failure):
    front = printer.front
    command = preview(PLAN)
    printer.gcode('M18')

    def interrupt(*args):
        raise SystemExit(143)

    if failure == 'stop during driver poll':
        monkeypatch.setattr(collect.time, 'sleep', interrupt)
        reason = '143'
    elif failure == 'stop during print check':
        def check(client):
            if client.stepper_states()['stepper_x']:
                interrupt()
            return False

        monkeypatch.setattr(Klippy, 'is_printing', check)
        reason = '143'
    else:
        monkeypatch.setattr(dataset, 'save_json', lambda *args: None)
        reason = 'store the Verify warning'
    with pytest.raises(SystemExit, match=reason):
        main(command)
    assert not front.moves and not front.homings
    assert any('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1' in script for script in front.scripts)
    enabled = front.status({'stepper_enable': None})['stepper_enable']['steppers']
    assert not enabled['stepper_x'] and not enabled['stepper_y']


def test_stop_at_initial_homing_blocks_save(printer, monkeypatch):
    save = save_from_tune(printer)
    send = Klippy.gcode

    def stop_after_homing(client, script):
        send(client, script)
        if script.startswith('G28 X Y'):
            raise SystemExit(143)

    monkeypatch.setattr(Klippy, 'gcode', stop_after_homing)
    with pytest.raises(SystemExit, match='143'):
        main(preview(PLAN))
    assert printer.front.homings and not printer.front.moves
    with pytest.raises(SystemExit, match='Verify A did not finish'):
        main(save)
    assert not printer.uploads and not printer.restarts


def test_a_failed_repeat_does_not_replace_an_observed_increase(printer, monkeypatch, capsys):
    save, change = verify_worse_return(printer, capsys)
    command = preview(PLAN)
    client = running_client(printer.front, failing={4})
    monkeypatch.setattr(printer.front, 'connect', lambda: client)
    assert main(command) == 2
    assert 'Insufficient data' in capsys.readouterr().out
    assert main(save + ['DRY_RUN=1']) == 0
    output = capsys.readouterr().out
    assert 'Verify A' in output and change in output


@pytest.mark.parametrize('stepper, field, value', [
    ('stepper_x', 'toff', 7), ('stepper_x', 'toff', 0),
    ('stepper_x', 'mres', 5), ('stepper_x', 'intpol', 0),
    ('stepper_x', 'dedge', 1), ('stepper_x', 'shaft', 1),
    ('stepper_x', 'mstep_reg_select', 0),
    # Homing and parking move B even when only A is being verified.
    ('stepper_y', 'mres', 5), ('stepper_y', 'dedge', 1),
])
def test_live_register_change_after_preview_stops_before_homing(printer, stepper, field, value):
    front = printer.front
    command = preview(PLAN)
    chip = front.chips['tmc2209 ' + stepper]
    assert chip.field(field) != value
    if value == 0 and field == 'toff':
        # A separate enable pin means Klipper did not set TOFF=0 when switching off.
        printer.gcode('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=0')
    printer.set_tmc_fields(stepper, {field: value})
    before = len(front.scripts)
    with pytest.raises(collect.RunStopped, match='live'):
        main(command)
    assert not front.moves and not front.homings and chip.field(field) == value
    assert {line.split()[0] for line in sent_since(front, before)} <= {'DUMP_TMC', 'M117', 'M118'}


def test_verify_requires_spreadcycle_on_a_tmc2240(monkeypatch):
    mk = connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver='2240'))
    front = tune_through(mk, monkeypatch, [
        '--motor', 'a', '--speed', '60', '--no-raw', '--tbl', '2', '--toff', '3:4',
        '--hstrt', '5', '--hend', '1:2', '--tpfd', '4'])
    command = preview(PLAN)
    start = len(front.homings), len(front.moves)
    mk.set_tmc_fields('stepper_x', {'chm': 1})
    with pytest.raises(collect.RunStopped, match='live'):
        main(command)
    assert (len(front.homings), len(front.moves)) == start
    assert front.chips['tmc2240 stepper_x'].field('chm') == 1


def test_changed_live_current_cancels_the_plan_even_if_the_config_matches(printer):
    front = printer.front
    command = preview(PLAN)
    original = front.status({SECTION: ['run_current']})[SECTION]['run_current']
    printer.gcode('SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.4')
    current = front.status({SECTION: ['run_current']})[SECTION]['run_current']
    assert current < original and printer.settings()[SECTION]['run_current'] == .8
    with pytest.raises(SystemExit, match='live run_current'):
        main(command)
    assert not front.moves and not front.homings
    assert front.status({SECTION: ['run_current']})[SECTION]['run_current'] == current


def test_homing_that_leaves_the_motor_at_a_lower_current_cancels_the_comparison(
        printer, monkeypatch):
    front = printer.front
    command = preview(PLAN)
    original = front.status({SECTION: ['run_current']})[SECTION]['run_current']
    send = Klippy.gcode

    def home_at_low_current(client, script):
        if script.startswith('G28 X Y'):
            send(client, 'SET_TMC_CURRENT STEPPER=stepper_x CURRENT=0.4')
        return send(client, script)

    monkeypatch.setattr(Klippy, 'gcode', home_at_low_current)
    with pytest.raises(SystemExit, match='current'):
        main(command)
    assert front.homings and not front.moves
    assert front.status({SECTION: ['run_current']})[SECTION]['run_current'] < original
    assert not (dataset.RESULTS_HOME / 'verification.json').exists()


def tune_a_without_enable_pin(monkeypatch, stepper):
    pin = 'P20' if stepper == 'stepper_x' else 'P21'
    cfg = printer_cfg().replace('enable_pin: !%s\n' % pin, '')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    tune_through(mk, monkeypatch, [
        '--motor', 'a', '--speed', '60', '--no-raw', '--tbl', '2', '--toff', '3:4',
        '--hstrt', '5', '--hend', '0:3'])
    return mk


@pytest.mark.parametrize('stepper', ['stepper_x', 'stepper_y'])
def test_klipper_can_disable_a_driver_without_an_enable_pin_between_tune_and_verify(monkeypatch, stepper):
    mk = tune_a_without_enable_pin(monkeypatch, stepper)
    front = mk.front
    original = chips(front)
    mk.gcode('SET_STEPPER_ENABLE STEPPER=%s ENABLE=0' % stepper)
    assert chips(front)['tmc2209 ' + stepper]['toff'] == 0
    start = len(front.moves)
    assert main(preview(PLAN)) == 0
    assert len(front.moves) - start == 48 and chips(front) == original
    assert_clean(front)


def test_verify_a_preserves_b_temporary_toff_even_when_warning_storage_fails(monkeypatch):
    mk = tune_a_without_enable_pin(monkeypatch, 'stepper_y')
    command = preview(PLAN)
    analyze.run_apply(mk, '2209', ['stepper_y'], tmc.Chopper(2, 5, 4, 3))
    front = mk.front
    chip = front.chips['tmc2209 stepper_y']
    assert chip.field('toff') == 5
    front.scripts.clear()
    monkeypatch.setattr(dataset, 'save_json', lambda *args: None)
    with pytest.raises(collect.RunStopped, match='stepper_y.*TOFF=5'):
        main(command)
    assert not any('SET_STEPPER_ENABLE' in script or 'G28' in script for script in front.scripts)
    assert chip.field('toff') == 5


def stop_on_first_candidate_move(front, monkeypatch):
    wait = Klippy.wait_for_sample

    def stop(client, *args, **kwargs):
        if len(front.moves) == 3:
            raise SystemExit(143)
        return wait(client, *args, **kwargs)

    monkeypatch.setattr(Klippy, 'wait_for_sample', stop)


def test_stop_during_the_first_candidate_move_restores_the_original_before_homing(
        printer, monkeypatch):
    front = printer.front
    original = chips(front)
    stop_on_first_candidate_move(front, monkeypatch)
    with pytest.raises(SystemExit) as stopped:
        main(preview(PLAN))
    assert stopped.value.code == 143
    assert len(front.moves) == 3 and front.moves[-1]['chips'][SECTION]['toff'] != 6
    assert chips(front) == original
    assert len(front.homings) == 2 and front.homings[-1]['chips'] == original
    assert not (dataset.RESULTS_HOME / 'verification.json').exists()
    assert_clean(front)


def test_failed_restore_after_stop_warns_the_owner_in_the_console(printer, monkeypatch):
    front = printer.front
    stop_on_first_candidate_move(front, monkeypatch)
    send = Klippy.gcode

    def fail_restore(client, script):
        if len(front.moves) == 3 and script.startswith('SET_TMC_FIELD STEPPER=stepper_x FIELD=tbl'):
            raise KlippyError('register timeout')
        return send(client, script)

    monkeypatch.setattr(Klippy, 'gcode', fail_restore)
    with pytest.raises(SystemExit) as stopped:
        main(preview(PLAN))
    assert stopped.value.code == 143
    assert len(front.moves) == 3 and len(front.homings) == 1
    assert front.chips[SECTION].field('toff') != 6
    assert any('restore unconfirmed' in line and 'DUMP_TMC' in line for line in front.console)


@pytest.mark.parametrize('moves', [0, 3], ids=['at rest', 'candidate'])
def test_sensor_loss_stops_verify_without_a_retry_or_a_verdict(printer, monkeypatch, moves):
    front = printer.front
    original = chips(front)
    capture = collect.capture_stream

    def lose_samples(hw, *args):
        samples = capture(hw, *args)
        if len(front.moves) == moves:
            hw.kl.overflows += 1
        return samples

    monkeypatch.setattr(collect, 'capture_stream', lose_samples)
    assert main(preview(PLAN)) == 2
    assert len(front.moves) == moves and chips(front) == original
    report = dataset.load_json(dataset.RESULTS_HOME / 'verification.json')
    assert report['outcome'] == 'inconclusive' and not report['comparisons']
    assert report['records'][-1]['score']['overflows'] == 1
    assert_clean(front)


def test_a_lost_capture_stops_without_an_extra_move_or_a_verdict(printer, monkeypatch):
    front = printer.front
    original = chips(front)
    command = preview(PLAN)
    # The noise floor is capture 1. Capture 4 is the first candidate stroke.
    client = running_client(front, failing={4})
    monkeypatch.setattr(front, 'connect', lambda: client)
    assert main(command) == 2
    assert len(front.moves) == 3 and chips(front) == original
    report = dataset.load_json(dataset.RESULTS_HOME / 'verification.json')
    assert report['outcome'] == 'inconclusive' and not report['comparisons']
    assert report['records'][-1]['status'] == 'failed'
    assert_clean(front)


@pytest.mark.parametrize('failure', ['write', 'readback'])
def test_a_failed_restore_prevents_final_homing_and_publication(printer, monkeypatch, failure):
    front = printer.front
    send = Klippy.gcode
    chip = front.chips[SECTION]
    read = chip.get_register

    def fail_restore(client, script):
        if len(front.moves) == 48 and script.startswith('SET_TMC_FIELD STEPPER=stepper_x FIELD=tbl'):
            raise KlippyError('register timeout')
        return send(client, script)

    def wrong_value(register):
        if len(front.moves) == 48 and register == 'CHOPCONF':
            return read(register) & ~chip.fields.all_fields[register]['toff']
        return read(register)

    if failure == 'write':
        monkeypatch.setattr(Klippy, 'gcode', fail_restore)
    else:
        monkeypatch.setattr(chip, 'get_register', wrong_value)
    reason = 'register timeout' if failure == 'write' else 'DUMP_TMC'
    with pytest.raises(collect.RegistersStuck, match=reason):
        main(preview(PLAN))
    assert len(front.moves) == 48 and len(front.homings) == 1
    if failure == 'write':
        candidate = front.moves[-1]['chips'][SECTION]
        assert chip.field('toff') == candidate['toff'] != 6
    assert front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == ''
    assert not (dataset.RESULTS_HOME / 'verification.json').exists()


@pytest.mark.parametrize('source', SOURCES)
def test_the_weak_peak_can_reverse_the_gain_at_the_tuning_speed(source, monkeypatch):
    # Use the ratios from #180, with a smaller first peak to test automatic selection.
    def vibration(move):
        speed = move['speed']
        candidate = move['chips']['tmc2240 stepper_y']['hend'] == 1
        low = 100 * max(0, 1 - abs(speed - 52) / 6)
        high = 1600 * max(0, 1 - abs(speed - 104) / 6)
        stock = 100 + low + high
        if not candidate:
            return stock
        return stock * (3428 / 1173 if low else 4006 / 4837)

    mk = connect_printer(monkeypatch, source, printer_cfg(driver='2240'))
    mk.front.vibration = vibration
    original = chips(mk.front)
    front = tune_through(mk, monkeypatch, [
        '--motor', 'b', '--tbl', '2', '--toff', '3', '--hstrt', '5', '--hend', '1:2',
        '--tpfd', '4', '--no-raw'])
    _, tune = next(analyze.motor_runs('y'))
    assert tune['speeds'] == [104] and tune['winner']['hend'] == 1
    start = len(front.moves)
    assert main(preview(['verify', 'MOTOR=B'])) == 0
    assert_clean(front)
    assert len(front.moves) - start == 32
    report = replay(dataset.RESULTS_HOME / 'verification.json')
    assert report['speeds'] == [52, 104] and report['outcome'] == 'keep'
    # The simulated 400 Hz stream samples slightly different phases of each stroke.
    assert [row['change_pct'] for row in report['comparisons']] == pytest.approx(
        [192.2, 192.2, -17.2, -17.2], rel=.01)
    assert chips(front) == original and not mk.uploads and not mk.restarts
