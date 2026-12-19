"""Controls for the move budget and scoring of the search comparison."""
import numpy as np
import pytest

from chopper_autotune import tmc
from search_trials import Grid, METHODS, conditions, experiment, trial
from synthetic_moves import MoveNoise


@pytest.fixture
def grid():
    return Grid(tmc.DRIVERS['2209'])


def response(grid, other=600):
    values = np.full((len(grid.points), 6), other)
    values[grid.index[grid.driver.default]] = 1000
    return values


@pytest.mark.parametrize('method, cap, probes', [
    ('descent', 160, 42), ('shortlist', 160, 18), ('multispeed', 160, 10), ('profiles', 160, 10),
    ('shortlist', 256, 54), ('multispeed', 256, 26), ('profiles', 256, 26),
])
def test_search_rechecks_final_and_verify_share_one_cap(grid, method, cap, probes):
    result = trial(grid, response(grid), method, cap, MoveNoise(0))
    assert result['useful'] == 1
    assert (result['moves'], result['probes']) == (cap, probes)


def test_fixed_list_covers_all_tpfd_values_without_duplicates():
    grid = Grid(tmc.DRIVERS['2240'])
    assert len(set(grid.profiles)) == len(grid.profiles) == 2205
    assert {c.tpfd for c in grid.profiles} == {2, 3, 4, 5, 6}


@pytest.mark.parametrize('lost, verdict, moves', [
    ({1}, 'lower', 155), ({1, 2}, 'lost_tune', 2),
    ({107}, 'lost_verify', 107), ({1, 3, 5, 7, 9, 11, 13}, 'exhausted', 160),
])
def test_every_attempt_costs_a_move_even_when_it_fails(grid, lost, verdict, moves):
    # Nine profiles and three rechecks cost 90 moves. Verify follows the 16-move final.
    result = trial(grid, response(grid), 'profiles', 160, MoveNoise(0, lost=lost), reserve=6)
    assert (result['verdict'], result['moves']) == (verdict, moves)
    assert result['useful'] == int(verdict == 'lower')


def test_single_speed_winner_loses_on_the_return_at_50(grid):
    values = response(grid)
    values[:, 3] = 1200
    values[grid.index[grid.driver.default], 3] = 1000
    result = trial(grid, values, 'descent', 160, MoveNoise(0))
    assert result['verdict'] == 'keep'
    assert result['worst_change'] == 20
    assert result['gain'] == result['possible'] == 0


@pytest.mark.parametrize('method', METHODS)
def test_only_the_observations_can_influence_the_search(grid, method):
    class BiasedSensor(MoveNoise):
        def read(self, level):
            # Show identical readings for an improvement and a regression.
            return super().read(600 if level == 1200 else level)

    good = trial(grid, response(grid), method, 160, MoveNoise(0))
    bad = trial(grid, response(grid, other=1200), method, 160, BiasedSensor(0))
    assert good['point'] == bad['point']
    assert good['verdict'] == bad['verdict'] == 'lower'
    assert good['useful'] == bad['false_lower'] == 1
    assert (good['gain'], bad['gain']) == (40, -20)


def test_loss_control_uses_the_same_disturbances_and_reservation():
    models = {name: (sensor, reserve) for name, sensor, reserve in conditions(0, 256)}
    reference, reserve = models['reserved']
    losses, held = models['loss']
    assert reserve == held == 6
    assert losses.lost
    for attempt in range(1, 257):
        expected = reference.read(1000)
        observed = losses.read(1000)
        assert observed == (None if attempt in losses.lost else expected)


def test_full_grid_detects_an_improvement_outside_the_budget(grid):
    values = response(grid, other=1200)
    # The only good point is the eleventh profile. The smaller budget reaches ten.
    values[grid.index[grid.profiles[10]]] = 600
    small = trial(grid, values, 'profiles', 160, MoveNoise(0))
    large = trial(grid, values, 'profiles', 256, MoveNoise(0))
    assert small['possible'] == large['possible'] == 1
    assert (small['verdict'], small['moves']) == ('unchanged', 96)
    assert large['useful'] == 1


def test_methods_face_the_same_cases_and_caps():
    groups = {}
    for row in experiment(1, profile_seed=180):
        case = (row['driver'], row['shape'], row['cap'], row['noise'])
        groups.setdefault(case, []).append(row['method'])
        assert 0 < row['moves'] <= row['cap']
    assert len(groups) == 2 * 4 * 2 * 6
    for methods in groups.values():
        assert sorted(methods) == sorted(METHODS)
