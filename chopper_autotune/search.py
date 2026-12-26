"""Search strategies over the chopper register space and their offline replay."""
from __future__ import annotations

import statistics
from collections import defaultdict
from dataclasses import dataclass, field, replace
from itertools import product

from . import tmc
from .dataset import NON_TUNING_MODES, Dataset, move_combo
from .tmc import Range

DESCENT_ROUNDS = 2


def coordinate_descent(driver: tmc.Driver, space: tmc.Space, start: tmc.Chopper, evaluate,
                       rounds: int = DESCENT_ROUNDS) -> tmc.Chopper:
    """Sweep TBL and TOFF together, then HSTRT and HEND separately. Try TPFD last.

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
        for t, o in product(space.field_values('tbl'), space.field_values('toff')):
            consider(replace(best, tbl=t, toff=o))
        for value in space.field_values('hstrt'):
            consider(replace(best, hstrt=value))
        for value in space.field_values('hend'):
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
    per_round = (pairs - 1) + (len(space.field_values('hstrt')) - 1) + (len(space.field_values('hend')) - 1)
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

    def add(self, score: dict):
        self.magnitudes.append(score['median_magnitude'])
        self.clicks += score.get('clicks', 0)

    def score(self, combo: tmc.Chopper, driver: tmc.Driver, hearing: tmc.Hearing) -> float:
        if not self.magnitudes:
            return float('inf')
        return penalized_score(combo, self.magnitudes, driver, hearing,
                               self.clicks / len(self.magnitudes))


def dataset_history(ds: Dataset, driver: 'tmc.Driver | None' = None,
                    *, max_iterations: 'int | None' = None) -> 'dict[tmc.Chopper, Measurements]':
    """With a driver, include only combinations its config can hold."""
    from .dataset import active_iteration_slots, retired_iteration_set
    history = defaultdict(Measurements)
    manifest = ds.manifest() if hasattr(ds, 'manifest') else {}
    retired = retired_iteration_set(manifest)
    allowed = (set(active_iteration_slots(max_iterations, retired))
               if max_iterations is not None else None)
    for record in ds.ranking_moves():
        iteration = record.get('iteration')
        if type(iteration) is int:
            if iteration in retired:
                continue
            if allowed is not None and iteration not in allowed:
                continue
        elif max_iterations is not None and (iteration or 0) >= max_iterations:
            continue
        combo = move_combo(record)
        if driver is not None and tmc.validate(combo, driver) is not None:
            continue
        history[combo].add(record['score'])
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
    history = dataset_history(ds, replace(driver, has_tpfd=True))
    if not history:
        raise SystemExit('no successful measurements in the seed dataset %s' % ds.root)
    best = min(history, key=lambda combo: (history[combo].score(combo, driver, hearing),
                                           combo.sort_key()))
    if not driver.has_tpfd and best.tpfd is not None:
        best = replace(best, tpfd=None)
    return best


def _grid_history(ds: Dataset, driver: tmc.Driver, speeds: set[int],
                  iterations: int) -> dict[tmc.Chopper, Measurements]:
    """Compare combinations over the same initial moves. Rechecks and final rounds
    are available for only a few combinations and cannot replace a missing move."""
    from .dataset import active_iteration_slots, retired_iteration_set
    manifest = ds.manifest() if hasattr(ds, 'manifest') else {}
    retired = retired_iteration_set(manifest)
    allowed_slots = set(active_iteration_slots(iterations, retired))
    history = defaultdict(Measurements)
    for move in ds.ranking_moves():
        if move.get('speed') not in speeds or move.get('iteration') not in allowed_slots:
            continue
        combo = move_combo(move)
        if not tmc.validate(combo, driver):
            history[combo].add(move['score'])
    required = len(speeds) * len(allowed_slots) * 2
    return {c: data for c, data in history.items() if len(data.magnitudes) == required}


def _observed_space(combos: 'list[tmc.Chopper]') -> tmc.Space:
    """Bounds to run a descent on older data, never a measure of grid coverage."""
    tpfd_values = [c.tpfd for c in combos if c.tpfd is not None]
    return tmc.Space(*(Range(min(getattr(c, field) for c in combos),
                             max(getattr(c, field) for c in combos))
                       for field in ('tbl', 'toff', 'hstrt', 'hend')),
                     Range(min(tpfd_values), max(tpfd_values)) if tpfd_values else None)


def _recorded_space(manifest: dict, driver: tmc.Driver) -> tmc.Space | None:
    """Treat incomplete bounds as unknown. An explicit null TPFD means no sweep."""
    ranges = manifest.get('ranges')
    if not isinstance(ranges, dict) or type(manifest.get('max_hysteresis', tmc.HYST_CAP)) is not int:
        return None
    for name in tmc.RANGED:
        span = ranges.get(name)
        if name == 'tpfd' and span is None and (not driver.has_tpfd or name in ranges):
            continue
        # All five registers use at most four bits. Check before expanding the product.
        if (not isinstance(span, list) or len(span) != 2 or any(type(v) is not int for v in span)
                or not 0 <= span[0] <= span[1] <= 15):
            return None
    return tmc.Space.recorded(manifest)


def _replay_grid(ds: Dataset, manifest: dict, driver: tmc.Driver, hearing: tmc.Hearing
                 ) -> tuple[tmc.Space, dict[tmc.Chopper, float], int | None]:
    """Return the descent bounds, measured scores and grid size when known."""
    from .collect import build_plan
    speeds = manifest.get('speeds')
    iterations = manifest.get('iterations')
    planned = (isinstance(speeds, list) and len(speeds) > 0
               and all(type(s) is int and s > 0 for s in speeds) and len(set(speeds)) == len(speeds)
               and type(iterations) is int and iterations > 0)
    if planned:
        history = _grid_history(ds, driver, set(speeds), iterations)
    else:
        history = dataset_history(ds, driver)

    space = _recorded_space(manifest, driver)
    size = None
    if space is not None:
        # A resumed search can leave old measurements outside the latest ranges.
        # One speed suffices to enumerate the allowed register combinations.
        allowed = {c for c, _ in build_plan(driver, space, [1], hearing)}
        if planned:
            size = len(allowed)
    else:
        allowed = {c for c in history if not hearing.skips(c, driver)}
    lookup = {c: data.score(c, driver, hearing) for c, data in history.items()
              if c in allowed}
    if not lookup:
        raise SystemExit('no complete register measurements in %s for this search' % ds.root)
    return space or _observed_space(list(lookup)), lookup, size


def _coverage(count: int, total: int) -> str:
    """Keep 100% for complete grids, even when only one combination is missing."""
    percent = 100 * count / total
    if count < total and percent > 99.9:
        return '>99.9%'
    if count and percent < 0.1:
        return '<0.1%'
    return '%.1f%%' % percent


def run_simulate(args) -> int:
    """Replay the descent against a recorded grid dataset: no printer involved."""
    ds = Dataset.open(args.dataset)
    manifest = ds.manifest()
    if manifest.get('mode') in NON_TUNING_MODES:
        raise SystemExit('simulate needs a register search dataset')
    driver = tmc.DRIVERS[manifest['driver']]
    hearing = tmc.Hearing.of(args, manifest)
    space, lookup, size = _replay_grid(ds, manifest, driver, hearing)
    registers = manifest.get('baseline_registers') or manifest.get('registers') or {}
    start = tmc.baseline_chopper(registers, default=driver.default)
    if space.tpfd is None:
        start = replace(start, tpfd=None)
    elif start.tpfd is None:
        start = replace(start, tpfd=driver.default.tpfd)
    start = space.nearest(start, driver)

    visited = set()
    missing = set()

    def evaluate(combo: tmc.Chopper) -> float:
        if hearing.skips(combo, driver):
            return float('inf')
        if combo not in lookup:
            missing.add(combo)
            return float('inf')
        visited.add(combo)
        return lookup[combo]

    best = multi_start_descent(driver, space, start, evaluate)
    if size is not None:
        print('Grid coverage: %d/%d combinations (%s)'
              % (len(lookup), size, _coverage(len(lookup), size)))
        print('Descent evaluated %d/%d combinations (%s of the grid)'
              % (len(visited), size, _coverage(len(visited), size)))
    else:
        print('Grid coverage: unknown (missing ranges, speeds or iteration count)')
        print('Descent evaluated %d of %d recorded combinations' % (len(visited), len(lookup)))
    if missing:
        print('Warning: descent skipped %d combinations with missing moves' % len(missing))
    if best in lookup:
        print('Descent best: %s -> %.1f' % (best.label(), lookup[best]))
    else:
        print('Descent could not reach a measured combination')
    recorded = min(lookup, key=lambda c: (lookup[c], c.sort_key()))
    if len(lookup) == size and not missing:
        print('Global best:  %s -> %.1f' % (recorded.label(), lookup[recorded]))
        print('Gap to global optimum: %.1f%%' % ((lookup[best] / lookup[recorded] - 1) * 100))
    else:
        print('Best recorded: %s -> %.1f' % (recorded.label(), lookup[recorded]))
    return 0
