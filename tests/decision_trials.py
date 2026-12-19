"""Offline sensitivity checks for Tune, Verify and the two paths to Save."""
import argparse
import csv
import io
import sys
from collections import Counter
from contextlib import redirect_stdout
from functools import lru_cache
from pathlib import Path
from random import Random
from tempfile import TemporaryDirectory
from unittest.mock import patch

from chopper_autotune import analyze, collect, dataset, review, tmc, tune, verification_report, verify_save
from chopper_autotune.cli import build_parser
from synthetic_moves import MoveNoise
from test_validate import FakeKl, make_hw

SPEEDS = [26, 50, 98]
# Candidate / original vibration, forward and reverse, in speed order.
CASES = {
    'equal': [(1, 1)] * 3,
    'better': [(.85, .85)] * 3,
    'slight': [(.98, .98)] * 3,
    'split': [(.85, .85), (.85, .85), (.85, 1.02)],
    'reverse': [(.85, .85), (.85, 1.02), (.85, .85)],
    'tradeoff': [(1, 1), (1.266, 1.324), (.836, .848)],
}
ORIGINAL = tmc.DRIVERS['2209'].default


def measurement(combo, speed, direction, iteration, value):
    row = dict(kind='move', id=dataset.measurement_id(combo, speed, iteration, direction),
               speed=speed, direction=direction, iteration=iteration, **combo.fields())
    if value is None:
        return dict(row, status='failed')
    return dict(row, status='ok', score=dict(median_magnitude=value, clicks=0))


def verify(read, original, candidate):
    """Use fresh moves in the same order as Verify. A missed capture ends the comparison."""
    rows = [dict(kind='baseline', id='baseline', status='ok',
                 score=dict(median_magnitude=5, p95_magnitude=10))]
    for i, first in enumerate(verification_report.CANDIDATE_FIRST):
        order = (candidate, original) if first else (original, candidate)
        for speed in collect.round_order(SPEEDS, i):
            for combo in order:
                for direction in (1, -1):
                    value = read(combo, speed, direction)
                    rows.append(measurement(combo, speed, direction, i, value))
                    if value is None:
                        return verification_report.summarize(rows, SPEEDS, original, candidate)
    return verification_report.summarize(rows, SPEEDS, original, candidate)


@lru_cache(maxsize=1)
def _settings():
    args = build_parser().parse_args(['collect', '--search', 'descent', '--speed', '98',
                                      '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0'])
    args.for_tune = True
    args.trim = .1
    return args


def _pick(read):
    hw = make_hw(FakeKl())
    hw.baseline = ORIGINAL.fields()
    args = _settings()
    screen = collect.Screen(hw.kl, False, False)
    ds = dataset.Dataset.create(dataset.RESULTS_HOME / 'run', dict(
        driver=hw.driver.name, axis='x', stepper=hw.stepper, speeds=[98], iterations=args.iterations,
        verification=dict(edges={'tmc2209 stepper_x': 0}, checkpoints=[])))

    def capture(hw, ds, args, combo, speed, iteration, direction, travel, accel, motion):
        value = read(combo, speed, direction)
        if value is None:
            value = read(combo, speed, direction)
        row = measurement(combo, speed, direction, iteration, value)
        ds.append(row)
        return row

    with patch.object(collect, 'run_measurement', capture):
        # Distances and accelerations do not enter the synthetic sensor.
        trial = ([98], 0, 0, set(), None)
        space = tmc.Space.of(args, hw.driver)
        _, failures = collect.run_descent(hw, ds, args, space, *trial, screen)
        if failures:
            return None
        _, failures, best, rounds = collect.validate_top(hw, ds, args, *trial)
        if failures or best is None:
            return None
        collect.report_winner(hw, ds, args, screen, args.validate, best, rounds)
    ds.update_manifest(cleanup_complete=True)
    run = ds.manifest()
    analyze.require_winner_data(ds, run)
    return run


def _compare(run, candidate, read):
    """Check the original Save command in a fresh review, without invoking any upload."""
    token = review.publish([], [run])
    plan = dict(tune=token, motor='A', speeds=SPEEDS, run=verify_save.run_id(run))
    previous = verify_save.begin(plan, 'trial')
    result = verify(read, ORIGINAL, candidate)
    verify_save.finish(plan, result, previous)
    items = [(run, candidate)]
    checked = review.confirm(token, 'A', items)
    try:
        verify_save.warnings_for(items, checked)
    except SystemExit as error:
        if 'To save the Tune result anyway' not in str(error):
            raise
        return result, True
    return result, False


def trial(ratios, sensor):
    """Compare one alternate TOFF with the default on motor A at 98 mm/s."""
    def read(combo, speed, direction):
        side = 0 if direction == 1 else 1
        fraction = 1 if combo == ORIGINAL else ratios[SPEEDS.index(speed)][side]
        return sensor.read(2000 * fraction)

    with TemporaryDirectory() as folder, patch.object(dataset, 'RESULTS_HOME', Path(folder)):
        with redirect_stdout(io.StringIO()):
            run = _pick(read)
        if not run:
            return Counter(incomplete=1)
        candidate = tmc.Chopper(**run['winner'])
        if candidate == ORIGINAL:
            return Counter(unchanged=1)

        # The same final measurements with an explicit SPEED or with extra peaks.
        direct, _ = tune.autosave_review([run], {'x': {'checkpoints': []}})
        peaks, _ = tune.autosave_review([run], {'x': {'checkpoints': [dict(speed=50)]}})
        result, reprompt = _compare(run, candidate, read)

    primary = ratios[-1]
    worst = max(max(pair) for pair in ratios)
    verdict = result['outcome']
    return Counter(changed=1, false_pick=int(sum(primary) >= 2),
                   auto=int(not direct), false_auto=int(not direct and max(primary) >= 1),
                   auto_harm_elsewhere=int(not direct and max(max(p) for p in ratios[:-1]) > 1),
                   auto_extra=int(not peaks), keep=int(verdict == 'keep'),
                   false_warning=int(verdict == 'keep' and worst <= 1),
                   unclear=int(verdict == 'inconclusive'), lost_verify=int('incomplete' in result['issues']),
                   missed_harm=int(verdict != 'keep' and worst > 1),
                   lower=int(verdict == 'lower'), false_lower=int(verdict == 'lower' and worst >= 1),
                   new_confirmation=int(reprompt))


def scenarios(seed, attempts=104):
    yield 'independent', MoveNoise(seed, scatter=.03)
    yield 'shared', MoveNoise(seed, shared=.03)
    yield 'warming', MoveNoise(seed, scatter=.01, shared=.02, warming=.03)
    rng = Random(seed + 1000000)
    # By default, 28 Tune strokes (each can retry) and 48 Verify strokes.
    lost = [i for i in range(1, attempts + 1) if rng.random() < .02]
    yield 'loss', MoveNoise(seed, scatter=.01, shared=.02, warming=.03, lost=lost)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', type=int, default=1000, help='seeds per case and noise model')
    n = parser.parse_args().trials
    if n < 1:
        parser.error('use at least one trial')
    writer = csv.writer(sys.stdout, lineterminator='\n')
    columns = ['incomplete', 'unchanged', 'changed', 'false_pick', 'auto', 'false_auto',
               'auto_harm_elsewhere', 'auto_extra', 'keep', 'false_warning', 'unclear',
               'lost_verify', 'missed_harm', 'lower', 'false_lower', 'new_confirmation']
    writer.writerow(['case', 'noise', 'trials', *columns])
    for case, ratios in CASES.items():
        totals = {}
        for seed in range(n):
            for name, sensor in scenarios(seed):
                counts = totals.setdefault(name, Counter())
                counts.update(trial(ratios, sensor))
        for name, counts in totals.items():
            writer.writerow([case, name, n, *(counts[k] for k in columns)])


if __name__ == '__main__':
    main()
