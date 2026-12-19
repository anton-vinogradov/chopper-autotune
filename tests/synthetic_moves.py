"""Reproducible accelerometer disturbances for offline experiments."""
import argparse
import sys
from dataclasses import replace
from math import isfinite
from pathlib import Path
from random import Random
from statistics import mean

from chopper_autotune import check_results, collect, repeatability_report, review, tmc


class MoveNoise:
    """One clock for the whole run, including failed attempts and retries.

    All changes are fractions of the clean vibration. Warming is a linear
    change per 100 attempted moves, a proxy for drift rather than a thermal
    model. Two consecutive attempts share one offset and have independent
    scatter. A lost capture still advances the clock and the random stream.
    """

    def __init__(self, seed, *, scatter=0, shared=0, warming=0, lost=()):
        if not all(isfinite(x) and x >= 0 for x in (scatter, shared, warming)) or scatter + shared >= 1:
            raise ValueError('Use nonnegative changes and total scatter below one')
        self.random = Random(seed)
        self.scatter = scatter
        self.shared = shared
        self.warming = warming
        self.lost = set(lost)
        self.moves = 0

    def read(self, level):
        """Return the magnitude, or None for a missed capture (numbered from 1)."""
        if self.moves % 2 == 0:
            self.offset = self.random.uniform(-self.shared, self.shared)
        drift = self.warming * self.moves / 100
        jitter = self.random.uniform(-self.scatter, self.scatter)
        self.moves += 1
        if self.moves in self.lost:
            return None
        return level * (1 + drift + self.offset + jitter)


def recorded_pairs(run, *, normalize=False):
    """Preserve the order and, by default, the relative strength of each direction."""
    data = repeatability_report.public_run(run)
    if not data['complete']:
        raise ValueError('incomplete or invalid series')
    directions = [data['directions'][side] for side in ('forward', 'reverse')]
    if any(side['near_floor'] for side in directions):
        raise ValueError('reading at or below the noise floor')
    if any(side['clicks'] for side in directions):
        raise ValueError('clicks during motion')
    values = [row['score']['median_magnitude'] for row in data['records'][1:]]
    if normalize:
        values = [value / directions[i % 2]['median'] for i, value in enumerate(values)]
        if not all(isfinite(x) and x > 0 for x in values):
            raise ValueError('cannot normalize readings')
    return list(zip(values[::2], values[1::2]))


def apparent_gain(pairs):
    """Would either label win on mean vibration and pass the directional checks?"""
    if len(pairs) != 2 * collect.BACK_TO_BACK_ROUNDS:
        raise ValueError('need one pair per label per final round')
    # comparison() needs distinct register keys. Both labels have the same true signal.
    labels = (tmc.KLIPPER_DEFAULT, replace(tmc.KLIPPER_DEFAULT, toff=4))
    rounds = {label: [] for label in labels}
    readings = iter(pairs)
    for i in range(collect.BACK_TO_BACK_ROUNDS):
        for label in collect.round_order(labels, i):
            pair = next(readings)
            rounds[label].append(dict(magnitudes=pair, magnitude=mean(pair)))
    for side, other in (labels, labels[::-1]):
        if collect.quieter_every_round(rounds, side, other, by='magnitude'):
            compared = review.comparison(rounds, side, other, other)
            return True, not review.autosave_reason(compared)
    return False, False


def main(argv=None):
    parser = argparse.ArgumentParser(description='Replay Repeatability data with two equal signals.')
    parser.add_argument('report', type=Path, help='JSON from check.py --report')
    parser.add_argument('--normalize', action='store_true',
                        help='give each direction unit median vibration for a separate experiment')
    args = parser.parse_args(argv)
    try:
        report = check_results.read_run(args.report)
    except ValueError:
        parser.error('cannot read the JSON report')
    if (type(report.get('schema')) is not int or report['schema'] != 1
            or not isinstance(report.get('runs'), list)):
        parser.error('expected a schema 1 report from check.py')
    found = skipped = False
    for i, run in enumerate(report['runs'], 1):
        if not isinstance(run, dict) or run.get('mode') != 'repeatability':
            continue
        found = True
        try:
            lower, passed = apparent_gain(recorded_pairs(run, normalize=args.normalize))
        except ValueError as exc:
            print('Run %d skipped (%s).' % (i, exc), file=sys.stderr)
            skipped = True
            continue
        scale = 'Normalized by direction' if args.normalize else 'Recorded magnitudes'
        print('Run %d, %s at %d mm/s. %s. Lower pair mean in all rounds? %s. '
              'Passes direction and ratio checks? %s.' % (
                  i, run['motor'], run['speed'], scale, 'Yes' if lower else 'No', 'Yes' if passed else 'No'))
    if not found:
        parser.error('no Repeatability runs in the report')
    return int(skipped)


if __name__ == '__main__':
    sys.exit(main())
