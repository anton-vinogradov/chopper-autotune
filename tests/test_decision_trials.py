"""Cross-check the offline counters against known effects and a virtual config write."""
import pytest

from chopper_autotune import collect
from decision_trials import CASES, trial
from synthetic_moves import MoveNoise
from test_klipper_front import SOURCES, printer_cfg
from test_rail import tune_through
from test_tune_review import COMPARE_TOFF
from test_verify_front import connect_printer


def test_a_clear_improvement_survives_fresh_comparisons():
    result = trial(CASES['better'], MoveNoise(180, scatter=.03))
    assert result['changed'] == result['lower'] == result['auto'] == 1
    assert not result['false_auto'] and not result['new_confirmation']


def test_a_tradeoff_can_pass_autosave_only_without_a_second_peak():
    result = trial(CASES['tradeoff'], MoveNoise(180, scatter=.03))
    assert result['auto_harm_elsewhere'] == result['auto'] == 1
    assert result['auto_extra'] == 0
    assert result['keep'] == result['new_confirmation'] == 1
    assert not result['missed_harm'] and not result['false_warning']


def test_a_worse_return_at_the_tuning_speed_blocks_automatic_saving():
    result = trial(CASES['split'], MoveNoise(180))
    assert result['changed'] == result['keep'] == 1
    assert result['auto'] == 0


@pytest.mark.parametrize('lost', [{1, 2}, {5, 6}, {13, 14}], ids=['search', 'recheck', 'final'])
def test_two_missing_captures_leave_no_tune_result(lost):
    assert trial(CASES['better'], MoveNoise(7, lost=lost)) == {'incomplete': 1}


def test_verify_counts_a_lost_capture_as_inconclusive():
    # 4 search moves, 8 repeat moves, 16 final moves, then Verify.
    sensor = MoveNoise(180, lost={29})
    result = trial(CASES['tradeoff'], sensor)
    assert sensor.moves == 29
    assert result['lost_verify'] == result['unclear'] == result['missed_harm'] == 1
    assert not result['lower'] and not result['new_confirmation']


@pytest.mark.parametrize('seed', [0, 48, 84, 776, 955])
def test_automatic_save_count_matches_the_virtual_printer(monkeypatch, seed):
    # The registers have the same true effect. Supply identical move medians
    # to the fast experiment and to Tune on a virtual printer.
    sensor = MoveNoise(seed, shared=.03)
    expected = trial(CASES['equal'], sensor)
    printer = connect_printer(monkeypatch, SOURCES[-1], printer_cfg())
    front = printer.front  # A successful save starts a new virtual Klipper.
    replay = MoveNoise(seed, shared=.03)
    score = collect.vibration_score

    def measured(data, trim):
        result = score(data, trim)
        if len(front.moves) > replay.moves:
            result['median_magnitude'] = replay.read(2000)
        return result

    monkeypatch.setattr(collect, 'vibration_score', measured)
    tune_through(printer, monkeypatch, COMPARE_TOFF + ['--motor', 'a', '--speed', '98', '--save'])
    assert replay.moves == len(front.moves)
    assert sensor.moves == replay.moves + 48 * expected['changed']
    assert expected['false_auto'] == printer.restarts == printer.uploads.count('printer.cfg')
