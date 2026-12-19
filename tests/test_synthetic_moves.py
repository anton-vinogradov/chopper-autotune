import json

import pytest

from chopper_autotune import repeatability_report
from synthetic_moves import MoveNoise, apparent_gain, main, recorded_pairs
from test_repeatability_report import recording


def test_a_missed_capture_costs_one_move_even_on_retry():
    sensor = MoveNoise(180, warming=.1, lost={2})
    assert sensor.read(1000) == 1000
    assert sensor.read(1000) is None
    assert sensor.read(1000) == pytest.approx(1002)


def test_losing_one_reading_preserves_the_remaining_disturbances():
    full = MoveNoise(7, scatter=.03, shared=.02)
    loss = MoveNoise(7, scatter=.03, shared=.02, lost={1})
    readings = [full.read(100) for _ in range(6)]
    assert len(set(readings)) == 6 and all(95 <= value <= 105 for value in readings)
    assert [loss.read(100) for _ in range(6)] == [None] + readings[1:]


def test_an_offset_can_affect_both_directions_together():
    sensor = MoveNoise(7, shared=.03)
    a, b, c, d = [sensor.read(100) for _ in range(4)]
    assert a == b and c == d and a != c


@pytest.mark.parametrize('changes', [dict(shared=.6, scatter=.4), dict(warming=-1), dict(scatter=float('nan'))])
def test_bad_noise_cannot_turn_a_positive_signal_into_an_invalid_reading(changes):
    with pytest.raises(ValueError):
        MoveNoise(7, **changes)


def _series(pairs):
    run = recording()
    for row, value in zip(run['records'][1:], (x for pair in pairs for x in pair)):
        row['score']['median_magnitude'] = value
    return run


def test_recorded_pairs_keep_the_order_and_normalize_each_direction_separately():
    pairs = [(90, 900), (110, 1100), (80, 1200), (130, 700)] + [(100, 1000)] * 4
    run = _series(pairs)
    run['directions'] = {}
    assert recorded_pairs(run, normalize=True) == [
        (.9, .9), (1.1, 1.1), (.8, 1.2), (1.3, .7), (1, 1), (1, 1), (1, 1), (1, 1)]


@pytest.mark.parametrize('first,second,expected', [
    ((90, 90), (100, 100), (True, True)),
    ((100, 100), (90, 90), (True, True)),
    ((90, 101), (100, 100), (True, False)),  # a worse return
    ((999, 999), (1000, 1000), (True, False)),  # the ratio rounds to 1.00
    ((100, 100), (100, 100), (False, False)),
])
def test_a_mirrored_replay_checks_either_label_for_a_false_gain(first, second, expected):
    run = _series([first, second, second, first] * 2)
    assert apparent_gain(recorded_pairs(run)) == expected


def test_mirrored_rounds_do_not_reward_going_first_during_steady_drift():
    run = _series([(x, x) for x in range(100, 108)])
    assert apparent_gain(recorded_pairs(run)) == (False, False)


def test_three_lower_means_and_a_tie_do_not_count_as_a_gain():
    a, b = (90, 90), (100, 100)
    run = _series([a, b, b, a, a, b, b, b])
    assert apparent_gain(recorded_pairs(run)) == (False, False)


@pytest.mark.parametrize('count', [7, 9])
def test_replay_never_recycles_a_pair_or_discards_an_extra_pair(count):
    with pytest.raises(ValueError, match='one pair'):
        apparent_gain([(1, 1)] * count)


@pytest.mark.parametrize('score,reason', [
    (dict(clicks=1), 'click'),
    (dict(median_magnitude=20), 'noise floor'),
    (dict(overflows=1), 'incomplete'),
])
def test_a_saved_success_flag_cannot_hide_a_bad_capture(score, reason):
    run = recording()
    run['complete'] = True
    run['records'][-1]['score'].update(score)
    with pytest.raises(ValueError, match=reason):
        recorded_pairs(run)


def test_normalization_rejects_an_infinite_multiplier():
    run = _series([(100, 1e-310)] * 7 + [(100, 100)])
    run['records'][0]['score'].update(median_magnitude=1e-312, p95_magnitude=2e-312)
    with pytest.raises(ValueError, match='normalize'):
        recorded_pairs(run, normalize=True)


def test_replay_preserves_the_louder_return_unless_normalization_is_requested(tmp_path, capsys):
    # The 15-unit rise outweighs the 10-unit drop only in the original units.
    a, b, c = (90, 1004), (100, 1000), (90, 1015)
    run = _series([a, b, b, c] * 2)
    report = tmp_path / 'check.json'
    report.write_text(json.dumps(dict(schema=1, runs=[run])))
    assert main([str(report)]) == 0
    assert 'Lower pair mean in all rounds? No.' in capsys.readouterr().out
    assert main([str(report), '--normalize']) == 0
    assert 'Normalized by direction. Lower pair mean in all rounds? Yes.' in capsys.readouterr().out


def test_two_runs_at_the_same_speed_get_separate_results_in_report_order(tmp_path, capsys):
    a, b = (90, 101), (100, 100)
    runs = [repeatability_report.public_run(run) for run in (_series([a, b, b, a] * 2), recording())]
    report = tmp_path / 'check.json'
    report.write_text(json.dumps(dict(schema=1, runs=runs)))
    assert main([str(report)]) == 0
    assert capsys.readouterr().out.splitlines() == [
        'Run 1, B at 98 mm/s. Recorded magnitudes. Lower pair mean in all rounds? Yes. '
        'Passes direction and ratio checks? No.',
        'Run 2, B at 98 mm/s. Recorded magnitudes. Lower pair mean in all rounds? No. '
        'Passes direction and ratio checks? No.']


def test_a_bad_series_does_not_consume_or_hide_another(tmp_path, capsys):
    bad = recording()
    bad['records'].pop()
    report = tmp_path / 'check.json'
    report.write_text(json.dumps(dict(schema=1, runs=[bad, dict(mode='verify'), recording()])))
    assert main([str(report)]) == 1
    out, err = capsys.readouterr()
    assert 'Run 1 skipped' in err
    assert len(out.splitlines()) == 1 and out.startswith('Run 3, B at 98 mm/s.')


@pytest.mark.parametrize('content,reason', [
    ('{', 'cannot read'),
    ('{"schema":2,"runs":[]}', 'schema 1'),
    ('{"schema":1,"runs":[{}]}', 'no Repeatability'),
])
def test_replay_needs_a_check_report_with_repeatability_data(tmp_path, capsys, content, reason):
    path = tmp_path / 'check.json'
    path.write_text(content)
    with pytest.raises(SystemExit) as exc:
        main([str(path)])
    assert exc.value.code == 2 and reason in capsys.readouterr().err
