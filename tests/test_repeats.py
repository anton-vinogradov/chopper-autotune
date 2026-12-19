"""Reported ranges describe the existing comparison without changing its verdict."""
import json

import pytest

from chopper_autotune import check_results, dataset, repeats, review, verify_save
from chopper_autotune.verification_report import summarize
from test_check_results import final_moves, write_run
from test_verification_report import CANDIDATE, ORIGINAL, measurements


def test_motor_b_ranges_from_the_four_final_rounds_at_98():
    # Motor B, #180. The first search moves used the same registers but came much earlier.
    point = repeats.compare([5049.71, 5122.51, 5137.75, 5078.76],
                            [5823.70, 5816.59, 6046.78, 5954.15], 1190)
    assert repeats.describe(point) == '1.73% vs 3.91%'
    assert point['selected']['count'] == point['reference']['count'] == 4


def test_compare_the_change_in_raw_units_before_rounding():
    # A range of 10 around 90 is a larger percentage than a change of 11 from 101.
    point = repeats.compare([85, 95], [101, 101], 10)
    assert not point['within_range']
    assert repeats.compare([85, 95], [100, 100], 10)['within_range']


def test_one_pair_does_not_establish_a_zero_range():
    assert 'insufficient' in repeats.describe(repeats.compare([100], [200], 10))


def test_unrepresentable_percentage_cannot_break_json_output():
    point = repeats.compare([1e-320, 1e-320, 1], [1, 1, 1], None)
    assert point['selected']['range_pct'] is None
    json.dumps(point, allow_nan=False)


@pytest.mark.parametrize('bad_floor', ['absent', 'overflow', 'duplicate', 'invalid'])
def test_unreliable_rest_readings_do_not_hide_the_measured_range(tmp_path, bad_floor):
    manifest, rows = final_moves()
    rest = measurements(60)[0]
    if bad_floor == 'overflow':
        rest['score']['overflows'] = 1
    if bad_floor == 'invalid':
        rest['score']['p95_magnitude'] = 20
    count = {'absent': 0, 'duplicate': 2}.get(bad_floor, 1)
    write_run(tmp_path, manifest, [rest] * count + rows)
    first = check_results.summarize(tmp_path)['final_comparisons'][0]
    assert first['repeatability']['selected']['range_pct'] == 100
    assert first['repeatability']['reference']['near_floor'] is None


def test_check_uses_only_the_named_finals_and_their_own_direction(tmp_path):
    manifest, rows = final_moves()
    rest = dict(kind='baseline', id='baseline', status='ok', score=dict(median_magnitude=5, p95_magnitude=80))
    manifest['tune_comparison'] = dict(repeatability='untrusted text')
    write_run(tmp_path, manifest, [rest] + rows)
    result = check_results.summarize(tmp_path)
    forward, reverse, other, _ = [p['repeatability'] for p in result['final_comparisons']]
    assert forward['selected']['minimum'] == 60 and forward['selected']['near_floor']
    assert forward['reference']['minimum'] == 100 and not forward['reference']['near_floor']
    assert reverse['selected']['maximum'] == 700
    assert other['selected']['maximum'] == 180
    assert 'untrusted text' not in json.dumps(result)


def test_an_observed_range_can_exceed_a_consistent_gain_without_changing_verify_or_save(tmp_path, monkeypatch):
    monkeypatch.setattr(dataset, 'RESULTS_HOME', tmp_path)
    rows = measurements(50, 98, readings={(50, -1): ([2000, 2100, 2200, 2300], [1990, 2090, 2190, 2290])})
    result = summarize(rows, [50, 98], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'lower' and not result['issues']
    assert [point['repeatability']['within_range'] for point in result['comparisons']] == [False, True, False, False]
    plan = dict(run='run', motor='B', speeds=[50, 98], tune=review.publish([], []))
    previous = verify_save.begin(plan, 'one')
    verify_save.finish(plan, result, previous)
    panel = dataset.load_json(review.path())
    assert panel['verify_warnings'] == {} and panel['verify_lower']['B'] == [50, 98]
    lines = panel['verify_repeatability']['B']
    assert len(lines) == 4 and 'mean change within range' in lines[1]
    verify_save.begin(plan, 'two')
    assert 'verify_repeatability' not in dataset.load_json(review.path())


def test_warn_at_the_candidate_noise_floor_without_reclassifying_the_original():
    rows = measurements(50, 98, readings={(50, -1): ([2000] * 4, [1200] * 4)})
    result = summarize(rows, [50, 98], ORIGINAL, CANDIDATE)
    assert result['outcome'] == 'lower'
    line, = [line for line in result['lines'] if line.startswith('50 mm/s reverse')]
    assert 'near noise floor' in line
