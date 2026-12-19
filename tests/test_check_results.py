import json
import os

import pytest

from chopper_autotune import check_results, tmc
from chopper_autotune.check_results import read_manifest, summarize


STOCK = tmc.DRIVERS['2240'].default
TUNED = tmc.Chopper(1, 3, 4, 2, 8)


def write_run(root, manifest, rows):
    settings = {'driver': '2240', 'axis': 'y', 'klippy_socket': '/private/path', **manifest}
    (root / 'manifest.json').write_text(json.dumps(settings))
    (root / 'measurements.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))


def scan():
    speeds = list(range(48, 57))
    manifest = dict(mode='find-speed', speeds=speeds, iterations=2)
    rows = []
    for speed in speeds:
        for i, offset in enumerate((0, 0, 0, 1000)):
            rows.append(dict(kind='speed', status='ok', direction=1 if i % 2 == 0 else -1,
                             speed=speed, iteration=i // 2, raw='/private/path',
                             score={'median_magnitude': 100 - 10 * abs(speed - 52) + offset}))
    return manifest, rows


def test_scan_replays_medians_of_all_directions_and_iterations(tmp_path):
    manifest, rows = scan()
    write_run(tmp_path, manifest, rows)
    os.mkfifo(tmp_path / 'raw.sqlite3')
    result = summarize(tmp_path)
    assert result['replay'] == 'complete' and result['motor'] == 'B'
    assert result['curve'][4] == [52, 100]
    assert result['peaks'] == [52] and result['recommended_speed'] == 52
    assert 'private' not in json.dumps(result)


def test_map_shows_peaks_without_recommending_a_speed(tmp_path):
    manifest, rows = scan()
    write_run(tmp_path, dict(manifest, mode='resonance-map'), rows)
    result = summarize(tmp_path)
    assert result['peaks'] == [52] and 'recommended_speed' not in result


def test_a_map_with_a_missing_return_has_no_peak_in_the_json_report(tmp_path):
    manifest, rows = scan()
    write_run(tmp_path, dict(manifest, mode='resonance-map'), rows[:-1])
    result = summarize(tmp_path)
    assert result['replay'] == 'incomplete' and result['quality']['missing'] == 1
    assert result['curve'][4] == [52, 100] and result['peaks'] == []
    assert result['checkpoints'] == []


def test_a_map_cannot_claim_a_peak_when_two_move_ids_are_swapped(tmp_path):
    manifest, rows = scan()
    rows[0]['id'], rows[1]['id'] = 'v048_i0_rev', 'v048_i0_fwd'
    write_run(tmp_path, dict(manifest, mode='resonance-map'), rows)
    report = summarize(tmp_path)
    assert report['quality']['invalid'] == 2 and report['peaks'] == []


def test_a_failure_after_a_good_move_is_not_a_successful_retry(tmp_path):
    manifest, rows = scan()
    rows[0]['id'] = 'v048_i0_fwd'
    rows.append(dict(rows[0], status='failed'))
    write_run(tmp_path, dict(manifest, mode='resonance-map'), rows)
    result = summarize(tmp_path)
    assert result['replay'] == 'incomplete' and result['peaks'] == []


def test_recorded_settings_exclude_names_and_unrecognized_values(tmp_path):
    manifest, rows = scan()
    manifest.update(version='0.3.0', accel=2000, capture='stream', trim=float('nan'),
                    registers=dict(TUNED.fields(), serial='secret'), scan_registers=STOCK.fields(),
                    accel_chip='adxl345 secret', search='secret')
    write_run(tmp_path, manifest, rows)
    result = summarize(tmp_path)
    assert result['recorded'] == dict(version='0.3.0', accel=2000, iterations=2, capture='stream',
                                      registers=TUNED.fields(), scan_registers=STOCK.fields())
    assert result['quality']['raw_references'] == len(rows)
    assert 'secret' not in json.dumps(result, allow_nan=False)


@pytest.mark.parametrize('defect', ['failed', 'duplicates', 'missing', 'invalid', 'unknown_plan',
                                    'outside_plan', 'overflow_flags'])
def test_an_incomplete_scan_cannot_confirm_the_speed(tmp_path, defect):
    manifest, rows = scan()
    if defect == 'unknown_plan':
        del manifest['iterations']
    if defect == 'outside_plan':
        manifest['speeds'].pop()
    if defect == 'failed':
        rows[0].update(status='failed', error='/private/path')
    if defect == 'duplicates':
        rows.append(rows[0])
    if defect == 'overflow_flags':
        rows[0]['score']['overflows'] = 1
    if defect == 'missing':
        rows.pop()
    write_run(tmp_path, manifest, rows)
    if defect == 'invalid':
        with (tmp_path / 'measurements.jsonl').open('ab') as log:
            log.write(b'{"truncated":')
    result = summarize(tmp_path)
    assert result['recommended_speed'] is None and result['replay'] == 'incomplete'
    assert result['peaks'] == []
    assert result['checkpoints'] == []
    assert defect in result['issues'] and 'private' not in json.dumps(result)


@pytest.mark.parametrize('value', [True, '/private/path', None, 0, -1, float('inf'), float('nan')])
def test_invalid_magnitudes_cannot_be_reported(tmp_path, value):
    manifest, rows = scan()
    rows[0]['score']['median_magnitude'] = value
    write_run(tmp_path, manifest, rows)
    report = summarize(tmp_path)
    assert report['quality']['invalid'] == report['quality']['missing'] == 1
    assert 'private' not in json.dumps(report, allow_nan=False)


def test_saved_motor_settings_include_only_the_recorded_fields_for_that_axis(tmp_path):
    manifest, rows = scan()
    motor = dict(microsteps=32, interpolate=True, run_current=1.7)
    manifest['motor_settings'] = {'stepper_y': dict(motor, motor_name='secret'),
                                  'stepper_y1': dict(motor, run_current=0.85, slope_control=2),
                                  'stepper_x': motor, 'stepper_y_secret': motor,
                                  'stepper_y2': dict(interpolate='secret', microsteps='secret',
                                                     run_current='secret', slope_control='secret')}
    write_run(tmp_path, manifest, rows)
    reported = summarize(tmp_path)['recorded']['motor_settings']
    assert reported['stepper_y'] == dict(motor, slope_control='unknown')
    assert reported['stepper_y1'] == dict(motor, run_current=0.85, slope_control=2)
    assert reported['stepper_y2']['slope_control'] == 'unknown'
    assert 'stepper_x' not in reported and 'secret' not in json.dumps(reported)


def register_moves():
    return [dict(kind='move', status='ok', speed=104, iteration=0, direction=d, **combo.fields(),
                 score=dict(median_magnitude=m))
            for combo, magnitudes in [(STOCK, [900, 900]), (TUNED, [1300, 300])]
            for d, m in zip((1, -1), magnitudes)]


def test_tuning_reports_the_recorded_winner_and_keeps_directions_separate(tmp_path):
    winner = dict(TUNED.fields(), untrusted='/private/path')
    write_run(tmp_path, dict(search='descent', winner=winner, improvement=1.12), register_moves())
    report = summarize(tmp_path)
    assert report['winner'] == TUNED.fields() and 'improvement' not in report
    assert report['directions']['winner'] == {'forward': {'count': 1, 'mean': 1300},
                                               'reverse': {'count': 1, 'mean': 300}}
    assert 'private' not in json.dumps(report)


def test_a_flagged_move_is_missing_from_the_direction_mean(tmp_path):
    rows = register_moves()
    rows[2]['score']['overflows'] = 2
    write_run(tmp_path, dict(search='descent', winner=TUNED.fields()), rows)
    report = summarize(tmp_path)
    assert report['directions']['winner']['forward'] == {'count': 0, 'mean': None}
    assert report['issues'] == ['overflow_flags', 'winner_incomplete_directions']
    assert report['quality']['overflow_flags'] == 1


def test_equal_direction_counts_can_still_hide_missing_tuning_moves(tmp_path):
    moves = register_moves()
    moves[-1]['iteration'] = 1
    write_run(tmp_path, dict(search='grid', winner=TUNED.fields()), moves)
    assert 'winner_incomplete_directions' in summarize(tmp_path)['issues']


@pytest.mark.parametrize('winner', [None, dict(TUNED.fields(), tbl=True),
                                    dict(TUNED.fields(), hend='/private/path')])
def test_a_missing_or_malformed_winner_is_not_inferred_from_rank(tmp_path, winner):
    write_run(tmp_path, dict(search='grid', winner=winner), register_moves())
    report = summarize(tmp_path)
    assert report['winner'] is None and 'unknown_winner' in report['issues']


def test_unconfirmed_cleanup_blocks_a_recorded_winner_even_without_validation(tmp_path):
    write_run(tmp_path, dict(search='grid', validate=0, cleanup_complete=False,
                             winner=TUNED.fields()), register_moves())
    report = summarize(tmp_path)
    assert 'cleanup_incomplete' in report['issues'] and report['winner'] is None


def test_unfinished_validation_is_identified_without_reranking(tmp_path):
    write_run(tmp_path, dict(search='descent', validate=3), register_moves())
    report = summarize(tmp_path)
    assert 'validation_incomplete' in report['issues'] and report['winner'] is None


def test_demo_flags_the_unmatched_move_instead_of_reporting_a_gain(tmp_path):
    write_run(tmp_path, dict(mode='demo', default=STOCK.label(), tuned=TUNED.label(), speed=104),
              register_moves()[:-1])
    report = summarize(tmp_path)
    assert report['directions']['default']['reverse']['count'] == 1
    assert report['directions']['tuned']['reverse'] == {'count': 0, 'mean': None}
    assert 'tuned_incomplete_directions' in report['issues']


def test_demo_detects_an_entire_missing_round_even_when_the_counts_match(tmp_path):
    write_run(tmp_path, dict(mode='demo', default=STOCK.label(), tuned=TUNED.label(), speed=104,
                             rounds=2, repeats=1, report=True), register_moves())
    result = summarize(tmp_path)
    assert result['quality']['missing'] == 4 and 'missing' in result['issues']
    assert result['compared'] == dict(default=STOCK.fields(), tuned=TUNED.fields())


@pytest.mark.parametrize('report', [True, False])
def test_demo_counts_only_moves_from_the_planned_rounds(tmp_path, report):
    rows = register_moves()
    if not report:
        for i, row in enumerate(rows):
            row['iteration'] = i
    rows[-1]['iteration'] = 15
    write_run(tmp_path, dict(mode='demo', default=STOCK.label(), tuned=TUNED.label(), speed=104,
                             rounds=1, repeats=1, report=report), rows)
    result = summarize(tmp_path)
    assert result['quality']['missing'] == 1 and 'outside_plan' in result['issues']


@pytest.mark.parametrize('file', ['manifest.json', 'measurements.jsonl', 'directory'])
def test_does_not_follow_symlinks(tmp_path, file):
    root = tmp_path / 'private'
    root.mkdir()
    write_run(root, *scan())
    if file == 'directory':
        (tmp_path / 'link').symlink_to(root)
        root = tmp_path / 'link'
    else:
        (root / file).rename(tmp_path / file)
        (root / file).symlink_to(tmp_path / file)
    with pytest.raises(ValueError) as error:
        summarize(root)
    assert 'private' not in str(error.value)


def test_manifest_and_log_reads_have_size_limits(tmp_path, monkeypatch):
    write_run(tmp_path, *scan())
    monkeypatch.setattr(check_results, 'MEASUREMENT_BYTES', 1)
    with pytest.raises(ValueError, match='measurements.jsonl'):
        summarize(tmp_path)
    monkeypatch.setattr(check_results, 'MANIFEST_BYTES', 1)
    with pytest.raises(ValueError, match='manifest.json'):
        read_manifest(tmp_path)


def final_moves():
    # Earlier search results point the other way. The last two rounds also
    # differ in magnitude, so averaging their percentages gives a wrong answer.
    manifest = dict(search='grid', winner=TUNED.fields(), cleanup_complete=True,
                    speeds=[60, 61], audible_khz=30,
                    final_rounds=dict(first=3, count=2, references={'yours': STOCK.fields()}))
    rows = []
    for speed in (60, 61):
        for direction in (1, -1):
            for combo in (STOCK, TUNED):
                values = [10, 100, 300] if combo == STOCK else [500, 60, 180]
                if combo == TUNED and (speed, direction) == (60, -1):
                    values = [10, 100, 700]
                for i, value in zip([0, 3, 4], values):
                    rows.append(dict(kind='move', status='ok', speed=speed, iteration=i,
                                     direction=direction, **combo.fields(),
                                     score=dict(median_magnitude=value, clicks=int(i == 3))))
    return manifest, rows


def test_final_comparison_separates_speeds_directions_and_rounds(tmp_path):
    manifest, rows = final_moves()
    write_run(tmp_path, manifest, rows[::-1])
    run = summarize(tmp_path)
    assert not run['issues']
    comparisons = run['final_comparisons']
    assert [(row['speed'], row['direction'], row['change_pct']) for row in comparisons] == [
        (60, 'forward', -40), (60, 'reverse', 100), (61, 'forward', -40), (61, 'reverse', -40)]
    assert comparisons[1]['round_pct'] == [0, 133.3]
    assert comparisons[1]['pairs'] == 2
    assert comparisons[1]['reference'] == 'yours'
    assert comparisons[1]['clicks'] == {'selected': 1, 'reference': 1}


def test_a_valid_replacement_counts_once_and_preserves_the_overflow_warning(tmp_path):
    manifest, rows = final_moves()
    first = dict(rows[0], score={'median_magnitude': 5, 'overflows': 1})
    write_run(tmp_path, manifest, [first] + rows)
    run = summarize(tmp_path)
    assert not run['issues'] and run['quality']['overflow_flags'] == 1
    assert run['quality']['all_overflows_retried'] and run['quality']['ok'] == len(rows)
    assert run['final_comparisons'][0]['change_pct'] == -40


def test_a_missing_final_return_cannot_be_replaced_by_an_earlier_pair(tmp_path):
    from chopper_autotune import tune

    manifest, rows = final_moves()
    rows[-1]['score']['overflows'] = 1
    write_run(tmp_path, manifest, rows)
    with pytest.raises(SystemExit, match='Final comparison incomplete'):
        tune.winner_of(str(tmp_path))


def test_whine_risk_uses_the_threshold_recorded_by_the_run(tmp_path):
    manifest, rows = final_moves()
    manifest['audible_khz'] = 42
    write_run(tmp_path, manifest, rows)
    assert summarize(tmp_path)['whine_risk'] == {'winner': False, 'yours': True}


@pytest.mark.parametrize('bad', ['one move', 'whole round', 'duplicate', 'overflow', 'marker',
                                 'unknown label', 'invalid reference', 'stale marker',
                                 'wrong direction', 'old run'])
def test_unreliable_final_comparison_has_no_percentages(tmp_path, bad):
    manifest, rows = final_moves()
    if bad == 'one move':
        rows.pop()
    elif bad == 'whole round':
        rows = [r for r in rows if r['iteration'] != 4]
    elif bad == 'duplicate':
        rows.append(rows[-1])
    elif bad == 'overflow':
        rows[-1]['score']['overflows'] = 1
    elif bad == 'marker':
        manifest['final_rounds']['first'] = 'private'
    elif bad == 'unknown label':
        manifest['final_rounds']['references'] = {'private': STOCK.fields()}
    elif bad == 'invalid reference':
        manifest['final_rounds']['references'] = {'yours': 'private'}
    elif bad == 'stale marker':
        manifest['final_rounds']['count'] = 1
    elif bad == 'wrong direction':
        rows[-1]['id'] = TUNED.label() + '_v61_i4_fwd'
    else:
        del manifest['final_rounds']
    write_run(tmp_path, manifest, rows)
    run = summarize(tmp_path)
    assert not run['final_comparisons']
    assert 'private' not in json.dumps(run)
    if bad != 'old run':
        assert run['issues']


@pytest.mark.parametrize('report', [True, False])
def test_demo_pairs_by_round_even_when_the_tuned_motor_goes_first(tmp_path, report):
    repeats = 1 if report else 2
    rows = []
    for i, order in enumerate([(STOCK, TUNED), (TUNED, STOCK)]):
        for combo in order:
            for _ in range(repeats):
                for direction in (1, -1):
                    value = 100 if combo == STOCK else (80, 120)[i] + 10 * direction
                    rows.append(dict(kind='move', status='ok', speed=104, **combo.fields(),
                                     direction=direction, iteration=i if report else len(rows),
                                     score=dict(median_magnitude=value)))
    write_run(tmp_path, dict(mode='demo', default=STOCK.label(), tuned=TUNED.label(),
                             speed=104, rounds=2, repeats=repeats, report=report), rows[::-1])
    forward, reverse = summarize(tmp_path)['final_comparisons']
    assert forward['round_pct'] == [-10, 30] and reverse['round_pct'] == [-30, 10]
    assert forward['pairs'] == 2 * repeats and forward['clicks']['selected'] is None


def test_retried_scan_recovers_a_peak_only_after_the_failed_stroke_is_measured(tmp_path):
    manifest, rows = scan()
    rows[0]['id'] = 'v048_i0_fwd'
    failed = dict(rows[0], status='failed')
    write_run(tmp_path, manifest, [failed, *rows[1:]])
    assert summarize(tmp_path)['recommended_speed'] is None
    write_run(tmp_path, manifest, [failed, *rows])
    report = summarize(tmp_path)
    assert report['quality']['failed'] == 1
    assert report['issues'] == [] and report['recommended_speed'] == 52
