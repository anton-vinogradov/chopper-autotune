"""An explicit preview authorizes one exact, temporary comparison."""
from types import SimpleNamespace

import pytest

from chopper_autotune import analyze, cli, collect, dataset, review, tmc, verify


@pytest.fixture
def pending(monkeypatch):
    settings = {'stepper_x': dict(position_max=250, microsteps=16, rotation_distance=40),
                'stepper_y': dict(position_max=250),
                'printer': dict(kinematics='corexy', max_accel=10000, max_velocity=300),
                'resonance_tester': dict(accel_chip='adxl345'),
                'tmc2240 stepper_x': dict(run_current=1.5, interpolate=True, driver_slope_control=2)}
    kl = SimpleNamespace(settings=lambda: settings, info=lambda: {'process_id': 123},
                         object_list=lambda: [], path='test', close=lambda: None,
                         is_printing=lambda: False)
    kl.connect = lambda: kl
    kl.gcode_output = lambda script: ['CHOPCONF: 00000000']
    kl.request = lambda *a: {'status': {'tmc2240 stepper_x': {'run_current': 1.49}}}
    monkeypatch.setattr(verify, 'Klippy', lambda socket: kl)
    monkeypatch.setattr(verify, 'find_socket', lambda explicit: 'test')
    monkeypatch.setattr(cli, 'announce_failure', lambda *args: None)
    original = tmc.DRIVERS['2240'].default.fields()
    run = dict(driver='2240', stepper='stepper_x', axis='x', search='descent',
               klippy_socket=kl.path, accel_chip='adxl345', kinematics='corexy',
               accel=1000, measure_time=0.8, cleanup_complete=True, speeds=[98],
               winner=dict(original, toff=6), tune_comparison={'current': original},
               motor_settings={'stepper_x': dict(run_current=1.5, microsteps=16, interpolate=True)},
               verification=verify.tune_context(kl, settings, 'x', None, 98))
    ds = dataset.Dataset.create(dataset.RESULTS_HOME / 'datasets' / 'tune', run)
    review.publish(['A at 98'], [run])
    return kl, ds


def preview(*args):
    assert cli.main(['verify', 'MOTOR=A', *args]) == 0
    return dataset.load_json(dataset.RESULTS_HOME / 'verify-plan.json')


def command(record):
    return ['verify', 'MOTOR=A', 'SPEEDS=25,50', 'REVIEW=' + record['id']]


def test_legacy_tune_uses_the_slope_recorded_for_verify(pending):
    kl, ds = pending
    run = ds.manifest()
    assert 'slope_control' not in run['motor_settings']['stepper_x']
    review.check_config(run, kl.settings())
    kl.settings()['tmc2240 stepper_x']['driver_slope_control'] = 3
    with pytest.raises(SystemExit, match='slope_control on stepper_x'):
        review.check_config(run, kl.settings())


def test_legacy_tune_cannot_resume_with_a_different_slope(pending):
    _, ds = pending
    with pytest.raises(SystemExit, match='slope_control was 2, now 3'):
        collect.check_motor_settings(ds.manifest(), {'stepper_x': {'slope_control': 3}})


def test_legacy_review_cannot_confirm_an_unknown_slope(pending):
    kl, ds = pending
    run = ds.manifest()
    del run['verification']
    with pytest.raises(SystemExit, match='slope_control'):
        review.check_config(run, kl.settings())


def test_preview_shows_fixed_speed_and_cost_with_a_pasteable_confirmation(pending, capsys):
    assert not preview('SPEEDS=25,50', 'DRY_RUN=1')
    assert 'REVIEW=' not in capsys.readouterr().out
    record = preview('SPEEDS=25,50')
    output = capsys.readouterr().out
    assert 'CHOPPER_VERIFY ' + ' '.join(command(record)[1:]) in output
    assert 'no scan' in output and '48 measurement moves' in output
    assert '25 mm/s  user speed' in output and '98 mm/s  tuning speed' in output
    assert record['plan']['setup']['slope_control'] == 2
    assert record['plan']['live_run_current'] == 1.49


@pytest.mark.parametrize('args', [[], ['MOTOR=AB'], ['MOTOR=B'], ['MOTOR=A'],
                                  ['MOTOR=A', 'SPEEDS=98,98'], ['MOTOR=A', 'SPEED=25'],
                                  ['MOTOR=A', 'SPEEDS=25:50'], ['MOTOR=A', 'SPEEDS=25.5'],
                                  ['MOTOR=A', 'SPEEDS=0'], ['MOTOR=A', 'SPEEDS=25,'],
                                  ['MOTOR=A', 'SPEEDS=300'], ['MOTOR=A', 'SPEEDS=301'],
                                  ['MOTOR=A', 'SPEEDS=25', 'SAVE=1'],
                                  ['MOTOR=A', 'SPEEDS=25', 'APPLY=1']])
def test_bad_plan_cannot_start(pending, args):
    with pytest.raises(SystemExit):
        cli.main(['verify', *args])
    assert not (dataset.RESULTS_HOME / 'verify-plan.json').exists()


def test_older_review_without_registers_does_not_prompt_another_tune(pending):
    review.publish(['A unchanged'], [])
    with pytest.raises(SystemExit, match='No pending result') as refused:
        preview()
    assert 'Run CHOPPER_TUNE' not in str(refused.value)


def test_verify_does_not_claim_a_match_after_the_loaded_registers_change(pending):
    kl, ds = pending
    original = ds.manifest()['tune_comparison']['current']
    review.publish(['A unchanged'], [], unchanged={'stepper_x': original})
    kl.settings()['tmc2240 stepper_x']['driver_tpfd'] = original['tpfd'] + 1
    with pytest.raises(SystemExit, match='No pending result'):
        preview()


@pytest.mark.parametrize('change', ['speed', 'new preview', 'new tune', 'restore', 'tamper',
                                    'config', 'sensor', 'limits', 'SC', 'sync', 'dry', 'busy'])
def test_confirmation_rechecks_the_plan_and_printer_before_any_gcode(pending, change, monkeypatch):
    kl, ds = pending
    argv = command(preview('SPEEDS=25,50'))
    settings = kl.settings()
    if change == 'speed':
        argv[2] = 'SPEEDS=50,51'
    elif change == 'new preview':
        preview('SPEEDS=25,50')
    elif change == 'new tune':
        review.invalidate()
    elif change == 'restore':
        monkeypatch.setattr(analyze, 'last_restore', lambda motor: dataset.written(ds.root) + 10)
    elif change == 'tamper':
        ds.update_manifest(winner=dict(ds.manifest()['winner'], tpfd=1))
    elif change == 'config':
        settings['stepper_x']['microsteps'] = 32
    elif change == 'sensor':
        settings['resonance_tester']['accel_chip'] = 'lis2dw'
    elif change == 'limits':
        settings['stepper_x']['position_max'] = 220
    elif change == 'SC':
        settings['tmc2240 stepper_x']['driver_slope_control'] = 3
    elif change == 'sync':
        monkeypatch.setenv('CHOPPER_SYNC', '1')
    elif change == 'dry':
        argv.append('DRY_RUN=1')
    elif change == 'busy':
        kl.is_printing = lambda: True
    with pytest.raises(SystemExit):
        cli.main(argv)


def test_one_confirmation_cannot_start_two_comparisons(pending, monkeypatch):
    argv = command(preview('SPEEDS=25,50'))
    monkeypatch.setattr(collect, 'Screen', lambda *args: None)

    def interrupted(*args):
        raise SystemExit(143)

    monkeypatch.setattr(verify, '_measure', interrupted)
    with pytest.raises(SystemExit) as stopped:
        cli.main(argv)
    assert stopped.value.code == 143
    with pytest.raises(SystemExit, match='Repeat CHOPPER_VERIFY'):
        cli.main(argv)


def test_verification_stays_separate_from_other_active_printer_jobs(pending):
    tune = cli.build_parser().parse_args(['tune'])
    check = cli.build_parser().parse_args(['verify', '--motor', 'a'])
    with cli.verification_guard(tune), pytest.raises(SystemExit, match='running'):
        preview('SPEEDS=25,50')
    with cli.verification_guard(check):
        for cmd in (['tune'], ['verify'], ['analyze', '--apply'], ['save'], ['restore']):
            with pytest.raises(SystemExit, match='running'):
                cli.main(cmd)


def test_the_tuning_speed_is_not_enough_when_the_scan_is_incomplete(pending):
    kl, ds = pending
    sweep = SimpleNamespace(completed_scan=ds.root.parent / 'missing')
    ds.update_manifest(verification=verify.tune_context(kl, kl.settings(), 'x', sweep, 98))
    review.publish(['A at 98'], [ds.manifest()])
    with pytest.raises(SystemExit, match='incomplete Tune scan'):
        preview('SPEEDS=25,50')


def test_verify_refuses_to_rehome_mid_comparison_on_test_registers(pending):
    speeds = ','.join(map(str, range(20, 45)))
    with pytest.raises(SystemExit, match='mid-run homing'):
        preview('SPEEDS=' + speeds)
    assert not (dataset.RESULTS_HOME / 'verify-plan.json').exists()
