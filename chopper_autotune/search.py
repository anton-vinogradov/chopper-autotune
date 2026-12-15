"""Search strategies over the chopper register space and their offline replay."""
from __future__ import annotations

import statistics
from collections import defaultdict
from dataclasses import dataclass, field, replace
from itertools import product

from . import tmc
from .dataset import Dataset
from .tmc import Range

DESCENT_ROUNDS = 2


def coordinate_descent(driver: tmc.Driver, space: tmc.Space, start: tmc.Chopper, evaluate,
                       rounds: int = DESCENT_ROUNDS) -> tmc.Chopper:
    """Greedy descent in the AN-001 tuning order: TBL+TOFF jointly, then HSTRT, HEND, then TPFD.

    evaluate(combo) -> penalized score, lower is better; expected to cache, so
    re-visiting a combo is free. TBL and TOFF interact strongly (both set the
    chopper frequency), hence the joint sweep; the hysteresis pair is separable
    enough for per-field passes, repeated while the optimum keeps moving. Every
    candidate after `start` is one of the space.
    """
    best = start
    best_score = evaluate(best)

    def consider(candidate: tmc.Chopper):
        nonlocal best, best_score
        if tmc.validate(candidate, driver) is not None or space.outside(candidate):
            return
        score = evaluate(candidate)
        if score < best_score:
            best, best_score = candidate, score

    for _ in range(rounds):
        previous = best
        for t, o in product(space.tbl.values(), space.toff.values()):
            consider(replace(best, tbl=t, toff=o))
        for value in space.hstrt.values():
            consider(replace(best, hstrt=value))
        for value in space.hend.values():
            consider(replace(best, hend=value))
        if best == previous:
            break

    if driver.has_tpfd and space.tpfd is not None:
        for value in space.tpfd.values():
            consider(replace(best, tpfd=value))
    return best


def _levels(r: Range) -> 'list[int]':
    return sorted({r.lo, (r.lo + r.hi) // 2, r.hi})


def _spanning_starts(space: tmc.Space, driver: tmc.Driver) -> 'list[tmc.Chopper]':
    """Seeds spread across the (toff, hend) plane. Phase A of the descent sweeps
    (tbl, toff) at a *fixed* hend, so which toff looks best depends on the starting
    hend — a single low-hend start hides the low-toff/high-hend valley. Starting
    from a few hend (and toff) levels lets some run see it. A level the space or the
    driver does not take is seeded at the nearest combo they do."""
    tbl0, hstrt0 = space.tbl.lo, (space.hstrt.lo + space.hstrt.hi) // 2
    seeds = (space.nearest(tmc.Chopper(tbl0, o, hstrt0, e), driver)
             for o in _levels(space.toff) for e in _levels(space.hend))
    return list(dict.fromkeys(c for c in seeds if c is not None))


def multi_start_descent(driver: tmc.Driver, space: tmc.Space, baseline: tmc.Chopper, evaluate,
                        rounds: int = DESCENT_ROUNDS) -> tmc.Chopper:
    """Coordinate descent from several seeds; the best result wins. evaluate caches,
    so seeds that converge to the same region cost nothing extra."""
    # the seeds take the start's tpfd spelling: a None next to an explicit value would be
    # the same physical registers under two cache keys
    seeds = [replace(c, tpfd=baseline.tpfd) for c in _spanning_starts(space, driver)]
    starts = [baseline] + [c for c in seeds if c != baseline]
    best, best_score = None, float('inf')
    for start in starts:
        candidate = coordinate_descent(driver, space, start, evaluate, rounds)
        score = evaluate(candidate)
        if best is None or score < best_score:
            best, best_score = candidate, score
    return best


def descent_budget(driver: tmc.Driver, space: tmc.Space, rounds: int = DESCENT_ROUNDS,
                   hearing: tmc.Hearing = tmc.Hearing()) -> int:
    """Estimate distinct candidates for a fresh search. Starts at the same HEND
    usually converge after sweeping TBL/TOFF. Ties can keep them on separate paths.
    The baseline or SEED_FROM can take its own path, including its own TPFD sweep."""
    allowed = [c for c in space.combos(driver) if not hearing.skips(c, driver)]
    if not allowed:
        return 0
    pairs = len({(c.tbl, c.toff) for c in allowed})
    # Each sweep revisits the current best, already in the cache.
    per_round = (pairs - 1) + (len(space.hstrt.values()) - 1) + (len(space.hend.values()) - 1)
    paths = 1 + len(_levels(space.hend))
    candidates = min(len(allowed), paths * (1 + rounds * per_round))
    if driver.has_tpfd and space.tpfd is not None:
        candidates += min(candidates, paths) * (len(space.tpfd.values()) - 1)
    return candidates


@dataclass
class Measurements:
    """Magnitudes and click count from the same moves of one combination."""
    magnitudes: 'list[float]' = field(default_factory=list)
    clicks: int = 0

    def score(self, combo: tmc.Chopper, driver: tmc.Driver, hearing: tmc.Hearing) -> float:
        if not self.magnitudes:
            return float('inf')
        return penalized_score(combo, self.magnitudes, driver, hearing,
                               self.clicks / len(self.magnitudes))


def dataset_history(ds: Dataset, driver: 'tmc.Driver | None' = None) -> 'dict[tmc.Chopper, Measurements]':
    """With a driver, include only combinations its config can hold."""
    history = defaultdict(Measurements)
    for record in ds.ranking_moves():
        combo = tmc.Chopper(record['tbl'], record['toff'], record['hstrt'], record['hend'],
                            record.get('tpfd'))
        if driver is not None and tmc.validate(combo, driver) is not None:
            continue
        measured = history[combo]
        measured.magnitudes.append(record['score']['median_magnitude'])
        measured.clicks += record['score'].get('clicks', 0)
    return history


# One audible click per move costs as much as doubling the vibration: sporadic
# transients beat any few-percent median win (measured, see docs/SCIENCE.md).
CLICK_WEIGHT = 1.0


def heard_score(combo: tmc.Chopper, magnitudes: 'list[float]', driver: tmc.Driver,
                hearing: tmc.Hearing, clicks_per_move: float = 0.0) -> float:
    """The vibration with the penalties for what the ear catches: an audible chopper and
    clicks; infinite for a combo the hearing skips."""
    if hearing.skips(combo, driver):
        return float('inf')
    # mean across moves (see analyze.aggregate): direction asymmetry is signal
    magnitude = statistics.mean(magnitudes)
    if hearing.audible(combo, driver):
        magnitude *= 1 + hearing.weight
    return magnitude * (1 + CLICK_WEIGHT * clicks_per_move)


def penalized_score(combo: tmc.Chopper, magnitudes: 'list[float]', driver: tmc.Driver,
                    hearing: tmc.Hearing, clicks_per_move: float = 0.0) -> float:
    """The score of the search and the ranking: heard_score with the tie-breaker toward
    safe configs, tmc.edge_penalty."""
    return heard_score(combo, magnitudes, driver, hearing, clicks_per_move) \
        * (1 + tmc.edge_penalty(combo, driver, hearing))


def seed_start(ds: Dataset, driver: tmc.Driver, hearing: tmc.Hearing) -> tmc.Chopper:
    """Best combo of a previously collected dataset, adapted to the target driver.

    Used to start the descent for one motor from the winner of another: the seed
    only positions the search, every candidate is still measured on this motor.
    """
    history = dataset_history(ds, driver)
    if not history:
        raise SystemExit('no successful measurements in the seed dataset %s' % ds.root)
    best = min(history, key=lambda combo: history[combo].score(combo, driver, hearing))
    if not driver.has_tpfd and best.tpfd is not None:
        best = replace(best, tpfd=None)
    return best


def run_simulate(args) -> int:
    """Replay the descent against a recorded grid dataset: no printer involved."""
    ds = Dataset.open(args.dataset)
    manifest = ds.manifest()
    driver = tmc.DRIVERS[manifest['driver']]
    hearing = tmc.Hearing.of(args, manifest)
    lookup = {combo: measured.score(combo, driver, hearing)
              for combo, measured in dataset_history(ds, driver).items()
              if not hearing.skips(combo, driver)}
    if not lookup:
        raise SystemExit('no register measurements in %s — simulate needs a grid dataset'
                         % args.dataset)

    combos = list(lookup)
    tpfd_values = [c.tpfd for c in combos if c.tpfd is not None]
    space = tmc.Space(*(Range(min(getattr(c, field) for c in combos),
                              max(getattr(c, field) for c in combos))
                        for field in ('tbl', 'toff', 'hstrt', 'hend')),
                      Range(min(tpfd_values), max(tpfd_values)) if tpfd_values else None)

    registers = manifest.get('baseline_registers') or manifest.get('registers') \
        or {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}
    start = tmc.Chopper(registers['tbl'], registers['toff'], registers['hstrt'],
                        registers['hend'], registers.get('tpfd'))

    lookups = []
    missing = set()

    def evaluate(combo: tmc.Chopper) -> float:
        if hearing.skips(combo, driver):
            return float('inf')
        if combo not in lookup:
            # a dataset collected under narrower ranges (or the old raw<=16 rule)
            # cannot answer for this combo — steer the replay away from it
            missing.add(combo)
            return float('inf')
        lookups.append(combo)
        return lookup[combo]

    best = multi_start_descent(driver, space, start, evaluate)
    if best not in lookup:
        raise SystemExit('replay could not reach any measured combo from start %s' % start.label())
    global_best = min(lookup, key=lookup.get)
    gap = (lookup[best] / lookup[global_best] - 1) * 100

    print('Dataset: %d combos; descent evaluated %d unique (%d lookups), %.1f%% of the grid'
          % (len(lookup), len(set(lookups)), len(lookups), 100 * len(set(lookups)) / len(lookup)))
    if missing:
        print('Warning: %d candidates were outside the dataset and treated as worst-case'
              % len(missing))
    print('Descent best: %s -> %.1f' % (best.label(), lookup[best]))
    print('Global best:  %s -> %.1f' % (global_best.label(), lookup[global_best]))
    print('Gap to global optimum: %.1f%%' % gap)
    return 0
