"""Recompute the public diagnostic even when the owner sends a renamed or partial run."""
import json

import pytest

from chopper_autotune import check_host, dataset, repeatability_report
from chopper_autotune.repeatability_report import public_run
from test_check import check
from test_repeatability_report import recording


@pytest.mark.parametrize('explicit', [True, False])
def test_check_exports_only_the_latest_series_and_its_measurement_context(
        check, tmp_path, capsys, monkeypatch, explicit):
    monkeypatch.setattr(check_host, 'snapshot', lambda **kw: pytest.fail('queried Moonraker'))
    path = dataset.RESULTS_HOME / ('copy.json' if explicit else 'repeatability.json')
    run = recording()
    run.update(sensor='adxl345 private', created='private', id='private', socket='/private',
               version='0.3.0-private', edges={'private': 1}, lines=['private'], complete=False,
               directions={'forward': 'private'}, history=[dict(recording(), motor='A')])
    run['motor_settings']['private'] = 1
    run['setup']['gear_ratio'] = 'private'
    row = run['records'][1]
    row.update(ts='private', raw='private', error='private', steady=['private'])
    row['score'].update(private=1, samples=2500, sample_rate_hz=3200.5)
    dataset.save_json(path, run)
    before = path.read_bytes()
    options = ['--dataset', str(path)] if explicit else ['--offline']
    assert check([*options, '--report']) == 0
    assert path.read_bytes() == before
    output = capsys.readouterr().out
    assert '16 of 16 valid moves at 98 mm/s' in output
    assert 'forward, 8 moves' in output and 'reverse, 8 moves' in output
    file, = tmp_path.glob('chopper-check-*.json')
    assert not file.stat().st_mode & 0o077
    assert 'private' not in file.read_text()
    report = json.loads(file.read_text())
    assert 'host' not in report
    latest, = report['runs']
    assert latest['complete'] and latest['sensor'] == 'adxl345' and latest['version'] == '0.3.0'
    assert latest['motor_settings'] == dict(microsteps=16, run_current=.8, interpolate=True)
    assert latest['live_run_current'] == .79 and latest['noise_floor_p95'] == 20
    assert latest['records'][1]['score']['samples'] == 2500
    assert latest['records'][1]['score']['sample_rate_hz'] == 3200.5
    assert [row['elapsed_s'] for row in latest['records'][1:]] == list(range(2, 33, 2))
    assert latest == public_run(latest)


@pytest.mark.parametrize('fault', ['bad ID', 'order', 'invalid speed', 'overflow text', 'clicks', 'time',
                                   'dataset', 'boolean', 'bad score', 'infinite'])
def test_bad_input_never_reaches_a_shared_report(fault):
    run = recording()
    row = run['records'][2]
    if fault == 'bad ID':
        row['id'] = 'private'
    elif fault == 'order':
        row['elapsed_s'] = 2
    elif fault == 'invalid speed':
        run['speed'] = 'private'
    elif fault == 'overflow text':
        row['score']['overflows'] = 'private'
    elif fault == 'clicks':
        del row['score']['clicks']
    elif fault == 'time':
        row['elapsed_s'] = -1
    elif fault == 'dataset':
        run['records'] = 'private'
    elif fault == 'boolean':
        run['registers']['tbl'] = True
    elif fault == 'bad score':
        row['score'] = []
    else:
        row['score']['median_magnitude'] = float('inf')
    with pytest.raises(ValueError, match='^Invalid repeatability series$'):
        public_run(run)


@pytest.mark.parametrize('loss', ['failed', 'overflow', 'missing', 'cleanup'])
def test_incomplete_runs_show_the_loss_without_giving_a_range(loss):
    run = recording()
    run.update(complete=True, directions={'forward': dict(range_pct=0)})
    row = run['records'][-1]
    if loss == 'failed':
        row.update(status='failed', error='private')
        del row['source']
        del row['score']
    elif loss == 'overflow':
        row['score']['overflows'] = 3
    elif loss == 'missing':
        run['records'].pop()
    else:
        run['cleanup_complete'] = False
    result = public_run(run)
    assert not result['complete'] and 'directions' not in result
    assert result['records'] == [{k: v for k, v in x.items() if k != 'error'} for x in run['records']]


def test_opt_in_history_is_bounded_and_never_nests_or_pools_series(check, tmp_path, capsys):
    path = dataset.RESULTS_HOME / 'repeatability.json'
    for i in range(10):
        run = recording()
        run['records'][1]['score']['median_magnitude'] += i
        run.update(id='local', motor='AB'[i % 2], history=repeatability_report.previous_runs(path))
        dataset.save_json(path, run)
    assert check(['--repeatability-history', '--report']) == 0
    report = json.loads(next(tmp_path.glob('chopper-check-*.json')).read_text())
    assert 'host' not in report
    runs = report['runs']
    assert [r['motor'] for r in runs] == list('ABABABAB')
    assert [r['directions']['forward']['maximum'] for r in runs] == list(range(2002, 2010))
    assert all('history' not in r and 'id' not in r for r in runs)
    assert capsys.readouterr().out.count('16 of 16 valid moves') == 8


def test_a_symlink_in_place_of_the_latest_series_is_never_followed(check, tmp_path):
    path = dataset.RESULTS_HOME / 'repeatability.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    local = tmp_path / 'private.json'
    dataset.write_json(local, recording())
    path.symlink_to(local)
    assert check(['--offline', '--report']) == 1
    report = json.loads(next(tmp_path.glob('chopper-check-*.json')).read_text())
    assert report['runs'] == [dict(error='unreadable_dataset')]


def test_export_two_virtual_runs_then_replay_the_public_file(check, tmp_path, monkeypatch, capsys):
    from chopper_autotune.cli import main
    from test_klipper_front import printer_cfg
    from test_repeatability_front import machine, preview
    from synthetic_moves import main as replay

    mk = machine(monkeypatch, printer_cfg(driver='2240'))
    assert main(preview(['repeatability', 'MOTOR=A', 'SPEED=50'])) == 0
    assert main(preview(['repeatability', 'MOTOR=B', 'SPEED=98'])) == 0
    before = list(mk.front.scripts)
    assert check(['--repeatability-history', '--report']) == 0
    path, = tmp_path.glob('chopper-check-*.json')
    a, b = json.loads(path.read_text())['runs']
    assert a['setup'] == b['setup'] == {'slope_control': 0}
    assert [a['speed'], b['speed']] == [50, 98]
    capsys.readouterr()
    assert replay([str(path)]) == 0
    output = capsys.readouterr().out
    assert 'Run 1, A at 50 mm/s' in output and 'Run 2, B at 98 mm/s' in output
    assert mk.front.scripts == before


@pytest.mark.parametrize('bad', [
    {'kinematics': 'delta'}, {'trim': 1}, {'travel': 20}, {'accel': 100}, {'measure_time': .1}])
def test_export_rejects_an_impossible_motion_plan(bad):
    with pytest.raises(ValueError):
        public_run(dict(recording(), **bad))


@pytest.mark.parametrize('bad', [dict(samples=0), dict(samples=31), dict(p95_magnitude=100)])
def test_bad_stream_quality_cannot_become_a_successful_replay(bad):
    run = recording()
    run['records'][1]['score'].update(bad)
    with pytest.raises(ValueError):
        public_run(run)


def test_one_bad_record_cannot_hide_its_neighbors_in_the_local_history(check, tmp_path):
    run = dict(recording(), history=[dict(recording(), motor='A'), {}])
    dataset.write_json(dataset.RESULTS_HOME / 'repeatability.json', run)
    assert check(['--repeatability-history', '--report']) == 1
    data = json.loads(next(tmp_path.glob('chopper-check-*.json')).read_text())
    first, error, last = data['runs']
    assert first['motor'] == 'A' and last['motor'] == 'B'
    assert error == {'error': 'unreadable_dataset'}


def test_the_failed_last_move_is_not_a_valid_measurement(check, capsys):
    run = recording()
    run['records'][-1]['status'] = 'failed'
    dataset.write_json(dataset.RESULTS_HOME / 'repeatability.json', run)
    assert check(['--offline']) == 0
    assert '15 of 16 valid moves' in capsys.readouterr().out
