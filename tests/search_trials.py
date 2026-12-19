"""Compare search strategies on the same hidden responses and move budgets."""
import argparse
import csv
import sys
from copy import deepcopy
from functools import lru_cache
from random import Random
from statistics import mean

import numpy as np

from chopper_autotune import collect, search, tmc, verification_report
from decision_trials import SPEEDS, scenarios, verify
from synthetic_moves import MoveNoise

METHODS = ('descent', 'shortlist', 'multispeed', 'profiles')
HEARING = tmc.Hearing()
PRIMARY = (98,)
ALL = tuple(reversed(SPEEDS))
TOP = 3
# Cap on attempted moves and the corresponding shortlist size (including the original).
SHORTLIST = {160: 6, 256: 12}
FINAL = 4 * collect.BACK_TO_BACK_ROUNDS
VERIFY = 4 * len(SPEEDS) * verification_report.ROUNDS


class Space(tmc.Space):
    # The same nine seeds are projected onto the same grid in every run.
    @lru_cache(maxsize=32)
    def nearest(self, c, driver):
        return super().nearest(c, driver)


class Grid:
    def __init__(self, driver, profile_seed=180):
        self.driver = driver
        r = tmc.Range
        self.space = Space(r(1, 3), r(2, 4), r(1, 7), r(0, 6),
                           r(2, 6) if driver.has_tpfd else None)
        self.points = [c for c, _ in collect.build_plan(driver, self.space, [98])]
        self.index = {c: i for i, c in enumerate(self.points)}
        fields = ('tbl', 'toff', 'hstrt', 'hend') + (('tpfd',) if driver.has_tpfd else ())
        self.fields = np.array([[getattr(c, key) for key in fields] for c in self.points])
        others = [c for c in self.points if c != driver.default]
        Random(profile_seed).shuffle(others)
        self.profiles = [driver.default, *others]

    def surfaces(self, seed):
        """Columns follow SPEEDS, forward then reverse. Values stay above the floor."""
        rng = np.random.default_rng(seed)
        centers = self.fields[rng.integers(len(self.points), size=(2, 6))]
        scale = np.array([1, 1, 2, 2, 5, 4])
        for shape, modes in [('common', [0] * 6), ('speed', [0, 0, 2, 2, 4, 4]),
                             ('mixed', list(range(6)))]:
            delta = self.fields[:, None, :] - centers[0, modes]
            level = 100 + 2 * (delta ** 2).sum(axis=2)
            yield shape, scale * (level + 10 * (delta[:, :, 3] + delta[:, :, 2]) ** 2)
        # Different interactions and a second minimum challenge the first model.
        a, b = self.fields[:, None, :] - centers[:, None, :, :]
        first = 100 + 2 * (a ** 2).sum(axis=2) + 10 * (a[:, :, 0] + a[:, :, 2]) ** 2
        second = 108 + 2 * (b ** 2).sum(axis=2) + 10 * (b[:, :, 1] - b[:, :, 2]) ** 2
        yield 'two_wells', scale * np.minimum(first, second)


class EndOfSearch(Exception):
    """The next new combination would spend moves reserved for later stages."""


class LostCapture(Exception):
    """The same Tune move failed twice."""


class OutOfMoves(Exception):
    """Retries left too few attempts to finish."""


def pair(read, combo, speed):
    values = []
    for direction in (1, -1):
        value = read(combo, speed, direction)
        if value is None:
            value = read(combo, speed, direction)
        if value is None:
            raise LostCapture
        values.append(value)
    return values


def select(grid, method, cap, reserve, read):
    """Only read() can see the response. It returns one disturbed observation."""
    original = grid.driver.default
    search_speeds = ALL if method in ('multispeed', 'profiles') else PRIMARY
    rank_speeds = PRIMARY if method == 'descent' else ALL
    pool_size = SHORTLIST[cap] if method == 'shortlist' else 0
    repeats = 2 * collect.VALIDATE_EXTRA_ITERATIONS * TOP * len(rank_speeds)
    extra_speeds = pool_size * 2 * len(ALL[1:])
    remaining = cap - reserve - FINAL - VERIFY - repeats - extra_speeds
    probes = remaining // (2 * len(search_speeds))
    data = {}

    def sample(combo, speeds):
        readings = data.setdefault(combo, {})
        for speed in speeds:
            for direction, value in zip((1, -1), pair(read, combo, speed)):
                readings.setdefault((speed, direction), []).append(value)

    def score(combo, speeds):
        by_move = data[combo]
        primary = by_move[98, 1] + by_move[98, -1]
        single = search.penalized_score(combo, primary, grid.driver, HEARING)
        if speeds == PRIMARY:
            return single
        worst = max(mean(values) / mean(data[original][key]) for key, values in by_move.items())
        return worst, single

    def evaluate(combo):
        if combo not in data:
            if len(data) == probes:
                raise EndOfSearch
            sample(combo, search_speeds)
        return score(combo, search_speeds)

    if method == 'profiles':
        for combo in grid.profiles[:probes]:
            evaluate(combo)
    else:
        try:
            search.multi_start_descent(grid.driver, grid.space, original, evaluate)
        except EndOfSearch:
            pass

    pool = list(data)
    if pool_size:
        pool.remove(original)
        pool.sort(key=lambda combo: score(combo, PRIMARY))
        pool = [original, *pool[:pool_size - 1]]
        for combo in pool:
            sample(combo, ALL[1:])

    def rank(combo):
        return score(combo, rank_speeds)

    # Freeze the shortlist so every strategy pays for exactly three rechecks.
    leaders = sorted(pool, key=rank)[:TOP]
    for combo in leaders:
        for _ in range(collect.VALIDATE_EXTRA_ITERATIONS):
            sample(combo, rank_speeds)
    return min(leaders, key=rank)


def wins_final(driver, candidate, read):
    original = driver.default
    rounds = {candidate: [], original: []}
    for i in range(collect.BACK_TO_BACK_ROUNDS):
        for combo in collect.round_order([candidate, original], i):
            score = search.heard_score(combo, pair(read, combo, 98), driver, HEARING)
            rounds[combo].append(dict(score=score))
    return collect.quieter_every_round(rounds, candidate, original)


def trial(grid, surface, method, cap, sensor, reserve=0):
    """Give the search only noisy readings. Score the decision against the full grid afterwards."""
    original = grid.driver.default
    visited = set()

    def read(combo, speed, direction):
        if sensor.moves >= cap:
            raise OutOfMoves
        visited.add(combo)
        column = 2 * SPEEDS.index(speed) + (direction == -1)
        return sensor.read(float(surface[grid.index[combo], column]))

    selected = original
    try:
        candidate = select(grid, method, cap, reserve, read)
        if candidate == original or not wins_final(grid.driver, candidate, read):
            verdict = 'unchanged'
        else:
            result = verify(read, original, candidate)
            selected = candidate
            verdict = 'lost_verify' if 'incomplete' in result['issues'] else result['outcome']
    except LostCapture:
        verdict = 'lost_tune'
    except OutOfMoves:
        verdict = 'exhausted'

    worst = (surface / surface[grid.index[original]]).max(axis=1)
    ratio = worst[grid.index[selected]]
    change = round(float(100 * (ratio - 1)), 4)
    return dict(probes=len(visited), moves=sensor.moves, verdict=verdict,
                point=grid.index[selected], possible=int(worst.min() < 1),
                useful=int(verdict == 'lower' and ratio < 1),
                false_lower=int(verdict == 'lower' and ratio >= 1),
                worst_change=change, gain=-change if verdict == 'lower' else 0)


def conditions(seed, cap):
    yield 'clean', MoveNoise(seed), 0
    for noise, sensor in scenarios(seed, cap):
        if noise == 'warming':
            # Separate the cost of reserving six retries from the effect of lost captures.
            yield 'reserved', deepcopy(sensor), 6
        yield noise, sensor, 6 if noise == 'loss' else 0


def experiment(seeds, profile_seed, methods=METHODS):
    for name in ('2209', '2240'):
        grid = Grid(tmc.DRIVERS[name], profile_seed)
        for seed in range(seeds):
            for shape, surface in grid.surfaces(seed):
                for cap in SHORTLIST:
                    for method in methods:
                        for noise, sensor, reserve in conditions(seed, cap):
                            stats = trial(grid, surface, method, cap, sensor, reserve)
                            yield dict(driver=name, seed=seed, shape=shape, cap=cap, method=method,
                                       profile_seed=profile_seed if method == 'profiles' else '',
                                       noise=noise, **stats)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seeds', type=int, default=48, help='response maps per driver and shape')
    parser.add_argument('--profile-seed', type=int, default=180, help='shuffle the fixed list once per driver')
    args = parser.parse_args()
    if args.seeds <= 0:
        parser.error('use at least one seed')
    writer = None
    for result in experiment(args.seeds, args.profile_seed):
        if writer is None:
            writer = csv.DictWriter(sys.stdout, fieldnames=list(result), lineterminator='\n')
            writer.writeheader()
        writer.writerow(result)


if __name__ == '__main__':
    main()
