import json
import os

import pytest

from chopper_autotune import check_results, tmc
from chopper_autotune.dataset import measurement_id
from chopper_autotune.verification_report import public_run, summarize

ORIGINAL = tmc.DRIVERS['2240'].default
CANDIDATE = tmc.Chopper(3, 4, 0, 0, 9)


def measurements(*speeds, readings=None):
    readings = readings or {}
    rows = [dict(kind='baseline', id='baseline', status='ok',
                 score=dict(median_magnitude=250, p95_magnitude=1200))]
    for speed in speeds:
        for direction in (1, -1):
            control, test = readings.get((speed, direction), ([2000] * 4, [1600] * 4))
            for combo, values in ((ORIGINAL, control), (CANDIDATE, test)):
                for i, value in enumerate(values):
                    rows.append(dict(kind='move', id=measurement_id(combo, speed, i, direction),
                                     speed=speed, iteration=i, direction=direction, status='ok',
                                     score=dict(median_magnitude=value, clicks=0), **combo.fields()))
    return rows


# Rounded move medians from motor A in #180. The DEMOs at each speed ran separately.
HIGH = {(98, 1): ([4768.9, 4793.2, 4831.3, 4836.0], [4101.0, 4094.7, 4175.1, 4188.9]),
        (98, -1): ([3228.4, 3286.7, 3285.4, 3284.5], [2736.0, 2760.4, 2759.8, 2757.7])}


def test_the_weak_peak_at_25_reverses_the_result_at_98():
    rows = measurements(25, 98, readings={
        (25, 1): ([1344.8, 1349.0, 1350.7, 1341.3], [2193.5, 2191.2, 2218.6, 2191.3]),
        (25, -1): ([1303.8, 1302.9, 1335.6, 1327.7], [2088.4, 2100.4, 2092.9, 2090.1]), **HIGH})
    result = summarize(rows, [98, 25], ORIGINAL, CANDIDATE)
    assert [point['change_pct'] for point in result['comparisons']] == [-13.9, -15.8, 63.3, 58.9]
    assert '25 mm/s forward' in result['verdict']
    assert result['outcome'] == 'keep'


def test_reverse_alone_at_50_is_a_warning_even_though_the_mean_fell_by_nine_percent():
    rows = measurements(50, 98, readings={
        (50, 1): ([2300.1, 2296.7, 2311.9, 2308.9], [1778.1, 1800.0, 1819.5, 1819.7]),
        (50, -1): ([2762.1, 2801.5, 2791.2, 2798.9], [2838.4, 2846.0, 2811.2, 2811.3]), **HIGH})
    result = summarize(rows, [50, 98], ORIGINAL, CANDIDATE)
    report = ' '.join(result['lines'])
    assert '50 mm/s forward -21.7%' in report
    assert '50 mm/s reverse +1.4% (+2.8%, +1.6%, +0.7%, +0.4%) higher in all rounds' in report
    assert '50 mm/s reverse' in result['verdict']
    assert result['outcome'] == 'keep'


def test_compare_means_and_keep_each_pair_in_round_order():
    rows = measurements(25, 50, readings={(25, 1): ([4000, 2000, 2000, 2000], [1600] * 4)})
    result = summarize(rows[::-1], [25, 50], ORIGINAL, CANDIDATE)
    forward = result['comparisons'][0]
    assert forward['round_pct'] == [-60, -20, -20, -20]
    assert forward['change_pct'] == -36


def test_consistent_reductions_only_prompt_a_print_or_sound_comparison():
    result = summarize(measurements(25, 50), [25, 50], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'lower'
    assert 'Compare prints or sound' in result['verdict']
    assert 'SAVE' not in json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('outlier', [2000, 2000.1, 2500])
def test_one_tie_or_increase_blocks_a_positive_verdict_despite_a_lower_mean(outlier):
    rows = measurements(25, 50)
    rows[-1]['score']['median_magnitude'] = outlier
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    point = result['comparisons'][-1]
    assert point['change_pct'] < 0 and point['round_pct'][-1] >= 0
    assert point['trend'] == result['outcome'] == 'inconclusive'


def test_no_claim_when_the_mean_change_rounds_to_zero():
    rows = measurements(25, 50, readings={(50, -1): ([2000] * 4, [1999.9] * 4)})
    assert summarize(rows, [25, 50], ORIGINAL, CANDIDATE)['outcome'] == 'inconclusive'


def test_one_speed_cannot_establish_a_benefit_at_other_speeds():
    result = summarize(measurements(50), [50], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'inconclusive'
    assert 'Only one speed' in ' '.join(result['lines'])


def test_one_control_at_the_resting_noise_level_makes_that_direction_uncertain():
    rows = measurements(25, 50, readings={(50, 1): ([2000, 1200, 2000, 2000], [1000] * 4)})
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'inconclusive'
    assert result['comparisons'][2]['trend'] == 'near_noise_floor'
    assert result['comparisons'][3]['trend'] == 'lower'
    assert '95th percentile at rest (1200.0)' in ' '.join(result['lines'])


@pytest.mark.parametrize('selected, reference', [(0, 1), (2, 0)])
def test_clicks_are_reported_separately_and_block_a_positive_verdict(selected, reference):
    rows = measurements(25, 50)
    rows[1]['score']['clicks'] = reference
    rows[5]['score']['clicks'] = selected
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'inconclusive'
    assert 'Clicks %d vs %d' % (selected, reference) in ' '.join(result['lines'])


@pytest.mark.parametrize('problem', ['missing', 'duplicate', 'extra', 'failed', 'speed', 'tpfd',
                                     'iteration', 'direction', 'id'])
def test_reject_incomplete_or_mismatched_rounds(problem):
    rows = measurements(25, 50)
    if problem == 'missing':
        rows.pop()
    elif problem == 'duplicate':
        rows.append(rows[1])
    elif problem == 'extra':
        rows.append(measurements(98)[1])
    elif problem == 'failed':
        rows[1]['status'] = 'failed'
    else:
        rows[1][problem] = False if problem == 'iteration' else 0
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'inconclusive' and result['comparisons'] == []


def test_report_the_overflow_that_stopped_the_run_before_later_rounds():
    rows = [r for r in measurements(25, 50) if r.get('iteration', 0) == 0]
    rows[-1]['score']['overflows'] = 1
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert 'overflows at 50 mm/s reverse, round 1 (candidate)' in ' '.join(result['lines'])


@pytest.mark.parametrize('index, field, invalid', [
    (0, 'p95_magnitude', 249), (0, 'overflows', 1), (1, 'overflows', 1),
    (1, 'median_magnitude', 0), (1, 'median_magnitude', float('nan')),
    (1, 'median_magnitude', 1e-320), (-1, 'clicks', None)])
def test_unreliable_measurements_cannot_produce_a_comparison(index, field, invalid):
    rows = measurements(25, 50)
    rows[index]['score'][field] = invalid
    result = summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['issues'] == ['incomplete'] and result['comparisons'] == []
    json.dumps(result, allow_nan=False)


def saved_run(root, **fields):
    run = dict(mode='verify', motor='A', driver='2240', speeds=[25, 50], rounds=4, moves=32,
               original=ORIGINAL.fields(), candidate=CANDIDATE.fields(), records=measurements(25, 50))
    path = root / 'verification.json'
    path.write_text(json.dumps({**run, **fields}))
    return path


def replay(path):
    return public_run(check_results.read_run(path))


def test_replay_finds_a_reverse_penalty_even_if_the_saved_verdict_claims_a_gain(tmp_path):
    rows = measurements(25, 50, readings={(50, -1): ([2000] * 4, [2200] * 4)})
    report = replay(saved_run(tmp_path, records=rows, outcome='lower', comparisons=[]))
    assert report['outcome'] == 'keep' and report['comparisons'][-1]['change_pct'] == 10


def test_replay_keeps_only_recognized_motor_fields(tmp_path):
    rows = measurements(25, 50)
    rows[1]['raw'] = '/private/path'
    path = saved_run(tmp_path, records=rows, verdict='private', lines=['private'],
                     socket='/private/socket', original=dict(ORIGINAL.fields(), extra='private'),
                     setup={'slope_control': 2, 'extra': 'private'}, live_run_current=1.4913,
                     motor_settings=dict(run_current=1.5, microsteps=32, interpolate=False,
                                         extra='private'))
    report = replay(path)
    assert report['motor_settings'] == dict(run_current=1.5, microsteps=32, interpolate=False)
    assert report['live_run_current'] == 1.491 and report['setup'] == {'slope_control': 2}
    assert report['original'] == ORIGINAL.fields() and report['candidate'] == CANDIDATE.fields()
    assert 'private' not in json.dumps(report, allow_nan=False)


def test_replay_keeps_unknown_motor_values_private(tmp_path):
    path = saved_run(tmp_path, motor_settings=dict(run_current=True, microsteps=9, interpolate='yes'),
                     setup={'slope_control': True}, live_run_current=float('nan'))
    report = replay(path)
    assert set(report['motor_settings'].values()) == {'unknown'}
    assert report['live_run_current'] == 'unknown' and 'setup' not in report


def test_replay_rejects_a_saved_gain_after_a_move_is_lost(tmp_path):
    report = replay(saved_run(tmp_path, records=measurements(25, 50)[:-1], outcome='lower'))
    assert report['issues'] == ['incomplete'] and not report['comparisons']


@pytest.mark.parametrize('bad_plan', [
    dict(mode='demo'), dict(driver='private'), dict(motor='AB'), dict(speeds=[True, 50]),
    dict(speeds=[25, 25]), dict(speeds=[25, 10001]), dict(rounds=3), dict(moves=31),
    dict(candidate=ORIGINAL.fields()), dict(candidate=dict(CANDIDATE.fields(), tpfd=16)),
    dict(original=tmc.Chopper(2, 3, 5, 2).fields()), dict(driver='2209'), dict(records='private')])
def test_replay_rejects_malformed_plans_without_disclosing_their_contents(tmp_path, bad_plan):
    with pytest.raises(ValueError, match=r'^Invalid or unreadable verification\.json$'):
        replay(saved_run(tmp_path, **bad_plan))


@pytest.mark.parametrize('defect', ['corrupt', 'symlink', 'fifo', 'oversize'])
def test_replay_reads_only_bounded_regular_files(tmp_path, monkeypatch, defect):
    path = tmp_path / 'private.json'
    if defect == 'corrupt':
        path.write_text('{')
    elif defect == 'symlink':
        path.symlink_to(saved_run(tmp_path))
    elif defect == 'fifo':
        os.mkfifo(path)
    else:
        path = saved_run(tmp_path)
        monkeypatch.setattr(check_results, 'MEASUREMENT_BYTES', path.stat().st_size - 1)
    with pytest.raises(ValueError, match='^Invalid or unreadable JSON file$'):
        check_results.read_run(path)
