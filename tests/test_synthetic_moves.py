import pytest

from synthetic_moves import MoveNoise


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
