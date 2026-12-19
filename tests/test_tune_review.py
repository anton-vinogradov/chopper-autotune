"""A Tune result is reviewed before it can replace the owner's settings."""

import re

import pytest

import klipper_front
from chopper_autotune import analyze, check_results, collect, dataset, review as tune_review, tune
from chopper_autotune.cli import build_parser, main
from synthetic_moves import MoveNoise
from test_klipper_front import SOURCES, assert_clean, printer_cfg, require
from test_rail import chips, resonance_at, tune_through
from test_verify_front import connect_printer, preview


@pytest.fixture
def printer(monkeypatch):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    resonance_at(monkeypatch)
    return klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg())


def result():
    return dataset.load_json(dataset.RESULTS_HOME / 'review.json')


def save(review, *extra):
    return main(['save', 'MOTOR=' + review['motors'], 'REVIEW=' + review['id'], *extra])


@pytest.mark.parametrize('measured, verdict', [
    ([900, 900, 900, 1001], 'inconclusive (3/4 lower)'),
    ([997] * 4, 'no clear change'),
    ([1100] * 4, '+10.0% (4/4)'),
])
def test_vibration_verdict_requires_a_clear_change_in_every_round(measured, verdict):
    assert tune_review.vibration(measured, [1000] * 4) == verdict


def test_excluded_owner_registers_never_reach_auto_save(stub_printer, monkeypatch, capsys):
    # Both motors start with TBL=0, outside the default search.
    saved = []
    monkeypatch.setattr(analyze, 'run_save_latest', lambda *args: saved.append(args))
    assert tune.run_tune(build_parser().parse_args(['tune', '--save'])) == 0
    assert 'TBL 0 is outside' in capsys.readouterr().out
    assert not saved
    assert not any('saving' in line for line in stub_printer.log if line.startswith('M118 Tune'))


def test_skipped_comparison_is_named_without_a_save_hint(stub_printer, capsys):
    assert tune.run_tune(build_parser().parse_args(['tune', '--motor', 'b', '--speed', '104'])) == 0
    assert 'CHOPPER_SAVE' not in capsys.readouterr().out
    assert result()['motors'] == ''
    line, = result()['lines']
    assert '104 mm/s' in line and 'not compared' in line and 'TBL 0 is outside' in line
    assert any(line in sent for sent in stub_printer.log)
    main(['analyze', str(stub_printer.roots[-1]), '--no-html'])
    analysis = capsys.readouterr().out
    assert 'Not compared with your registers' in analysis
    assert 'Recommended for printer.cfg' not in analysis


def test_save_confirms_the_same_result_once(printer, monkeypatch, capsys):
    assert_clean(tune_through(printer, monkeypatch, ['--no-raw']))
    review = result()
    assert review['motors'] == 'AB'
    assert re.fullmatch('[0-9a-f]{16}', review['id'])
    assert 'CHOPPER_SAVE MOTOR=AB REVIEW=' + review['id'] in capsys.readouterr().out
    for line in review['lines']:
        assert '60 mm/s' in line and '0.8 A' in line
        assert 'yours' in line and 'Klipper' in line and '4/4' in line
        assert any(line in message for message in printer.front.console)
    assert save(review, 'DRY_RUN=1') == 0
    assert not printer.uploads and not printer.restarts
    assert save(review) == 0
    assert printer.restarts == 1
    assert 'driver_TOFF' in printer.files['printer.cfg']
    with pytest.raises(SystemExit, match='review'):
        save(review)
    assert printer.restarts == 1


@pytest.mark.parametrize('change', ['config', 'current', 'microsteps', 'interpolate', 'winner',
                                    'new run', 'empty', 'wrong motors'])
def test_changed_review_never_writes_even_the_unchanged_motor(printer, monkeypatch, change):
    assert_clean(tune_through(printer, monkeypatch, ['--no-raw']))
    review = result()
    assert review['motors'] == 'AB'
    if change == 'winner':
        path, manifest = next(analyze.motor_runs('y'))
        dataset.Dataset.open(path).update_manifest(winner=dict(manifest['winner'], toff=7))
    elif change == 'new run':
        monkeypatch.setattr(tune, 'scan', lambda *a, **kw: (2, None, None))
        monkeypatch.setattr(tune, 'Klippy', lambda path: printer.front)
        assert tune.run_tune(build_parser().parse_args(['tune'])) == 2
    elif change == 'empty':
        review['id'] = ''
    elif change == 'wrong motors':
        review['motors'] = 'A'
    else:
        before, after = {'config': ('uart_pin: P31', 'uart_pin: P31\ndriver_HEND: 9'),
                         'current': ('run_current: 0.8', 'run_current: 0.9'),
                         'microsteps': ('microsteps: 16', 'microsteps: 32'),
                         'interpolate': ('uart_pin: P31', 'uart_pin: P31\ninterpolate: False')}[change]
        printer.files['printer.cfg'] = printer.files['printer.cfg'].replace(before, after, 1)
    original = dict(printer.files)
    with pytest.raises(SystemExit):
        save(review)
    assert not printer.uploads and not printer.restarts
    assert printer.files == original


@pytest.mark.parametrize('automatic', [False, True])
def test_one_excluded_motor_does_not_prevent_saving_the_checked_one(monkeypatch, automatic):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    resonance_at(monkeypatch)
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TBL: 0')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    front = tune_through(mk, monkeypatch, ['--no-raw'] + ['--save'] * automatic)
    assert_clean(front)
    final = next(line for line in front.console if line.startswith('echo: Tune done:'))
    assert 'not compared' in final and 'TBL 0 is outside' in final and 'Keep yours' in final
    if not automatic:
        assert result()['motors'] == 'B'
        with pytest.raises(SystemExit, match='not compared'):
            main(['save', 'MOTOR=A'])
        assert not mk.uploads and not mk.restarts
        assert save(result()) == 0
    assert mk.restarts == 1
    old_x, old_y = cfg.split('[tmc2209 stepper_y]')
    new_x, new_y = mk.files['printer.cfg'].split('[tmc2209 stepper_y]')
    assert new_x == old_x and new_y != old_y and 'driver_TOFF' in new_y


TUNE_B_2240 = ['--motor', 'b', '--speed', '60', '--tbl', '2', '--toff', '3:4', '--hstrt', '5',
               '--hend', '2:3', '--tpfd', '4', '--no-raw']


def printer_2240(monkeypatch, cfg):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    return klipper_front.FrontMoonraker(SOURCES[-1], cfg)


@pytest.mark.parametrize('change', ['loaded config', 'edited file'])
def test_save_refuses_a_different_slope_control_after_tune(monkeypatch, change):
    cfg = printer_cfg(driver='2240').replace(
        'uart_pin: P31', 'uart_pin: P31\ndriver_SLOPE_CONTROL: 2')
    mk = printer_2240(monkeypatch, cfg)
    assert_clean(tune_through(mk, monkeypatch, TUNE_B_2240))
    assert result()['motors'] == 'B'
    if change == 'loaded config':
        loaded = mk.settings()
        loaded['tmc2240 stepper_y']['driver_slope_control'] = 3
        monkeypatch.setattr(mk, 'settings', lambda: loaded)
    else:
        mk.files['printer.cfg'] = cfg.replace('driver_SLOPE_CONTROL: 2', 'driver_SLOPE_CONTROL: 3')
    original = dict(mk.files)
    with pytest.raises(SystemExit, match='slope_control on stepper_y'):
        save(result())
    assert not mk.uploads and not mk.restarts and mk.files == original


def test_automatic_save_refuses_a_pending_slope_change(monkeypatch):
    cfg = printer_cfg(driver='2240')
    mk = printer_2240(monkeypatch, cfg)
    mk.files['printer.cfg'] = cfg.replace('uart_pin: P31', 'uart_pin: P31\ndriver_SLOPE_CONTROL: 2')
    with pytest.raises(SystemExit, match='slope_control on stepper_y'):
        tune_through(mk, monkeypatch, TUNE_B_2240 + ['--save'])
    assert not mk.uploads and not mk.restarts


@pytest.mark.parametrize('add_line', [True, False])
def test_save_treats_the_implicit_and_explicit_slope_default_as_equal(monkeypatch, add_line):
    cfg = printer_cfg(driver='2240')
    explicit = cfg.replace('uart_pin: P31', 'uart_pin: P31\ndriver_SLOPE_CONTROL: 0')
    mk = printer_2240(monkeypatch, cfg if add_line else explicit)
    assert_clean(tune_through(mk, monkeypatch, TUNE_B_2240))
    mk.files['printer.cfg'] = explicit if add_line else cfg
    assert save(result()) == 0
    assert mk.restarts == 1
    assert ('driver_SLOPE_CONTROL: 0' in mk.files['printer.cfg']) is add_line


def test_the_owners_result_is_distinct_from_the_gain_over_defaults(printer, monkeypatch):
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6')
    mk = klipper_front.FrontMoonraker(printer.source, cfg)
    assert_clean(tune_through(mk, monkeypatch, ['--motor', 'a', '--speed', '104', '--no-raw']))
    line, = result()['lines']
    assert '104 mm/s only' in line
    assert 'vs yours -25.9% (4/4), vs Klipper -20.0% (4/4)' in line
    folder, _ = next(analyze.motor_runs('x'))
    comparisons = check_results.summarize(folder)['final_comparisons']
    assert [row['reference'] for row in comparisons] == ['yours', 'defaults'] * 2
    assert 'Range vs yours: forward' in line
    stored = dataset.Dataset.open(folder).manifest()['tune_comparison']['repeatability']
    for point in comparisons[::2]:
        assert point['repeatability'] == stored[point['direction']]
    assert [row['change_pct'] for row in comparisons] == pytest.approx([-25.9, -20] * 2, abs=.11)
    assert save(result()) == 0


def test_auto_save_cannot_overwrite_an_unloaded_edit(printer, monkeypatch):
    cfg = printer.files['printer.cfg'].replace('run_current: 0.8', 'run_current: 0.4', 1)
    printer.files['printer.cfg'] = cfg
    with pytest.raises(SystemExit, match='run_current'):
        tune_through(printer, monkeypatch, ['--motor', 'a', '--save', '--no-raw'])
    assert not printer.uploads and not printer.restarts
    assert printer.files == {'printer.cfg': cfg}


def test_file_changed_between_confirmation_and_write_is_left_alone(printer, monkeypatch):
    assert_clean(tune_through(printer, monkeypatch, ['--motor', 'a', '--no-raw']))
    original = analyze.active_config_files
    edited = printer.files['printer.cfg'].replace('microsteps: 16', 'microsteps: 32', 1)

    def change_file(mk):
        mk.files['printer.cfg'] = edited
        return original(mk)

    monkeypatch.setattr(analyze, 'active_config_files', change_file)
    with pytest.raises(SystemExit, match='microsteps'):
        save(result())
    assert not printer.uploads and not printer.restarts
    assert printer.files == {'printer.cfg': edited}


def test_busy_printer_can_retry_the_same_review_when_idle(printer, monkeypatch):
    assert_clean(tune_through(printer, monkeypatch, ['--motor', 'a', '--no-raw']))
    reviewed = result()
    with monkeypatch.context() as patch:
        patch.setattr(printer, 'is_printing', lambda: True)
        with pytest.raises(collect.PrinterBusy):
            save(reviewed)
    assert not printer.uploads and not printer.restarts
    assert save(reviewed) == 0 and printer.restarts == 1


COMPARE_TOFF = ['--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0', '--no-raw']
FIXED_A = ['--motor', 'a', '--speed', '60'] + COMPARE_TOFF


def worsen_one_direction(front, stepper, worse):
    original = front.vibration

    def vibration(move):
        if move['stepper'] != stepper or move['speed'] != 60:
            return original(move)
        current = move['chips']['tmc2209 ' + stepper]['toff'] == 3
        direction = 'forward' if move['distance'] > 0 else 'reverse'
        if direction == worse:
            return 1000 if current else 2000
        return 5000 if current else 3000

    front.vibration = vibration


def test_save_review_shows_a_worse_direction_even_after_four_wins(printer, monkeypatch):
    worsen_one_direction(printer.front, 'stepper_x', 'reverse')
    assert_clean(tune_through(printer, monkeypatch, FIXED_A))
    line, = result()['lines']
    assert '-16.7% (4/4)' in line
    assert 'vs yours by direction' in line
    assert 'forward -40.0%' in line and 'reverse +100.0%' in line


@pytest.mark.parametrize('args, motors, motor, stepper, worse, counts', [
    (FIXED_A, 'A', 'A', 'stepper_x', 'reverse', 'forward 4/4, reverse 0/4'),
    (COMPARE_TOFF, 'AB', 'B', 'stepper_y', 'forward', 'forward 0/4, reverse 4/4'),
], ids=['fixed speed', 'both motors with scans'])
def test_a_worse_direction_defers_the_whole_auto_save_for_review(
        monkeypatch, capsys, args, motors, motor, stepper, worse, counts):
    printer = connect_printer(monkeypatch, SOURCES[-1], printer_cfg())
    front = printer.front
    before = chips(front)
    files = dict(printer.files)
    worsen_one_direction(front, stepper, worse)
    assert_clean(tune_through(printer, monkeypatch, args + ['--save']))
    assert not printer.uploads and not printer.restarts
    assert printer.files == files and chips(front) == before
    review = result()
    assert review['motors'] == motors
    warning, *results = review['lines']
    assert warning.startswith('No motors saved. Motor %s — rounds with lower vibration vs yours (%s)' %
                              (motor, counts))
    assert warning in capsys.readouterr().out.splitlines()
    line = next(line for line in results if line.startswith(motor + ' '))
    assert '-16.7% (4/4)' in line and worse + ' +100.0%' in line
    command = 'CHOPPER_SAVE MOTOR=%s REVIEW=%s' % (motors, review['id'])
    assert any(warning in message and command in message for message in front.console)
    assert save(review, 'DRY_RUN=1') == 0
    preview(['verify', 'MOTOR=' + motor, 'SPEEDS=50'])


def test_the_command_after_a_deferred_auto_save_works_once(printer, monkeypatch):
    worsen_one_direction(printer.front, 'stepper_x', 'reverse')
    assert_clean(tune_through(printer, monkeypatch, FIXED_A + ['--save']))
    warning, = [line for line in printer.front.console if 'No motors saved' in line]
    command = ['save', *warning.split('CHOPPER_SAVE ')[1].split()]
    assert main(command + ['DRY_RUN=1']) == 0
    assert not printer.uploads and not printer.restarts
    assert main(command) == 0
    assert printer.restarts == 1
    assert chips(printer.front)['tmc2209 stepper_x']['toff'] == 4
    with pytest.raises(SystemExit, match='review expired'):
        main(command)
    assert printer.restarts == 1


def disturb_stream(monkeypatch, front, sensor):
    # A stroke can arrive in several sample batches. Disturb it once after
    # capture, leaving timestamps, gravity and readings at rest unchanged.
    capture = collect.capture_stream

    def read(hw, *args):
        start = len(front.moves)
        end, samples = capture(hw, *args)
        if len(front.moves) != start:
            assert len(front.moves) == start + 1
            factor = sensor.read(1)
            if factor is None:
                raise ValueError('missing accelerometer samples')
            samples[:, 1:3] *= factor
        return end, samples

    monkeypatch.setattr(collect, 'capture_stream', read)


@pytest.mark.parametrize('disturbed', [False, True])
def test_weak_peaks_on_b_leave_both_motors_for_manual_verification(monkeypatch, capsys, disturbed):
    printer = connect_printer(monkeypatch, SOURCES[-1], printer_cfg())
    front = printer.front
    before = chips(front)
    original = front.vibration

    def vibration(move):
        if move['stepper'] != 'stepper_y':
            return original(move)
        # Model the trade-off in #180. Only Verify tests the candidate at 50 mm/s.
        speed = move['speed']
        level = max(500, 1000 - 100 * abs(speed - 26), 1100 - 100 * abs(speed - 50),
                    4500 - 400 * abs(speed - 98))
        if move['chips']['tmc2209 stepper_y']['toff'] == 4:
            return level * (1.3 if speed == 50 else 0.8)
        return level

    front.vibration = vibration
    if disturbed:
        sensor = MoveNoise(180, scatter=.01, shared=.01, warming=.03, lost={3})
        disturb_stream(monkeypatch, front, sensor)
    assert_clean(tune_through(printer, monkeypatch, COMPARE_TOFF + ['--save']))
    assert not printer.uploads and not printer.restarts and chips(front) == before
    review = result()
    assert review['motors'] == 'AB'
    warning, a, b = review['lines']
    assert 'No motors saved' in warning and 'Motor B' in warning and 'Motor A' not in warning
    assert '26, 50 mm/s' in warning and warning in capsys.readouterr().out
    assert '60 mm/s' in a and '98 mm/s' in b
    assert '(4/4)' in b and 'forward -' in b and 'reverse -' in b
    assert any('CHOPPER_VERIFY MOTOR=B' in line for line in front.console)
    assert {move['speed'] for move in front.moves if move['stepper'] == 'stepper_y'
            and move['chips']['tmc2209 stepper_y']['toff'] == 4} == {98}

    command = preview(['verify', 'MOTOR=B'])
    plan = dataset.load_json(dataset.RESULTS_HOME / 'verify-plan.json')['plan']
    assert plan['speeds'] == [26, 50, 98]
    assert all('weak peak' in point['reason'] for point in plan['points'][:2])
    assert main(command) == 0
    if disturbed:
        assert sensor.moves == len(front.moves)
        # The scan retried the same stroke after losing the third capture.
        assert front.moves[2]['speed'] == front.moves[3]['speed']
        assert front.moves[2]['distance'] == front.moves[3]['distance']
    with pytest.raises(SystemExit, match='Verify B.*50 mm/s'):
        save(review)
    assert not printer.uploads and not printer.restarts


def test_tune_does_not_offer_verify_with_a_tmc2660_on_the_other_axis(monkeypatch):
    cfg = printer_cfg().replace('tmc2209 stepper_y]\nuart_pin', 'tmc2660 stepper_y]\ncs_pin')
    printer = connect_printer(monkeypatch, SOURCES[-1], cfg)

    def vibration(move):
        speed = move['speed']
        level = max(3000, 4100 - 100 * abs(speed - 60), 3350 - 50 * abs(speed - 92))
        return level if move['chips']['tmc2209 stepper_x']['toff'] == 3 else level * 0.8

    printer.front.vibration = vibration
    front = tune_through(printer, monkeypatch, COMPARE_TOFF + ['--motor', 'a', '--save'])
    assert_clean(front)
    assert '92 mm/s' in result()['lines'][0]
    assert not any('CHOPPER_VERIFY' in line for line in front.console)
    with pytest.raises(SystemExit, match='TMC2660'):
        main(['verify', 'MOTOR=A'])
    assert not (dataset.RESULTS_HOME / 'verify-plan.json').exists()
    assert not printer.uploads and not printer.restarts


def test_a_scan_with_one_peak_per_motor_can_auto_save_both(monkeypatch):
    printer = connect_printer(monkeypatch, SOURCES[-1], printer_cfg())
    assert_clean(tune_through(printer, monkeypatch, COMPARE_TOFF + ['--save']))
    assert printer.restarts == 1
    saved = chips(printer.front)
    assert saved['tmc2209 stepper_x']['toff'] == saved['tmc2209 stepper_y']['toff'] == 4


@pytest.mark.parametrize('outcome', ['no write', 'lost reply', 'cannot check', 'journal failed',
                                     'newer result', 'config changed'])
def test_only_a_verified_failed_first_upload_allows_review_retry(printer, monkeypatch, outcome):
    from chopper_autotune.moonraker import MoonrakerError
    assert_clean(tune_through(printer, monkeypatch, FIXED_A))
    reviewed = result()
    original = printer.upload_config

    def fail_read(*args, **kwargs):
        raise MoonrakerError('offline')

    def upload(name, content):
        if outcome == 'journal failed' and name != analyze.LAST_SAVE:
            return original(name, content)
        if outcome == 'lost reply':
            original(name, content)
        if outcome == 'cannot check':
            patch.setattr(printer, 'download_config', fail_read)
        if outcome == 'config changed':
            printer.files['printer.cfg'] += '# edited\n'
        if outcome == 'newer result':
            path, _ = next(analyze.motor_runs('x'))
            dataset.Dataset.open(path).update_manifest(kept=True)
        raise MoonrakerError('upload failed')

    with monkeypatch.context() as patch:
        patch.setattr(printer, 'upload_config', upload)
        with pytest.raises(MoonrakerError, match='upload failed'):
            save(reviewed)
    assert not printer.restarts
    if outcome == 'no write':
        assert result() == reviewed
        assert save(reviewed) == 0 and printer.restarts == 1
    else:
        assert not result()
        with pytest.raises(SystemExit, match='review'):
            save(reviewed)
        assert not printer.restarts
