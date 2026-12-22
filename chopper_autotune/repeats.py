"""Descriptive statistics for repeated moves at one speed, direction and register set."""
from __future__ import annotations

import math
from statistics import mean, median

from .dataset import valid_magnitude, valid_move


def noise_floor(row):
    if row.get('kind') == 'baseline' and row.get('id') == 'baseline' and valid_move(row):
        score = row['score']
        floor = score.get('p95_magnitude')
        if valid_magnitude(floor) and floor >= score['median_magnitude']:
            return floor
    return None


def series(values, floor):
    """Report the observed range without assuming independent errors or a noise distribution."""
    low, high = min(values), max(values)
    middle = median(values)
    width = 100 * (high - low) / middle if middle > 0 else math.inf if high > low else 0.0
    return dict(count=len(values), median=middle, minimum=low, maximum=high,
                range_pct=round(width, 2) if len(values) > 1 and math.isfinite(width) else None,
                near_floor=None if floor is None else low <= floor)


def compare(selected, reference, floor):
    a, b = series(selected, floor), series(reference, floor)
    # Differences in raw units have a common scale. Each percentage has its own denominator.
    width = max(a['maximum'] - a['minimum'], b['maximum'] - b['minimum'])
    gap = abs(mean(selected) - mean(reference))
    has_repeats = len(selected) > 1 and len(reference) > 1
    return dict(selected=a, reference=b, within_range=has_repeats and gap <= width)


def describe(stats):
    a, b = stats['selected'], stats['reference']
    if a['range_pct'] is None or b['range_pct'] is None:
        return 'insufficient repeat data'
    text = '%.2f%% vs %.2f%%' % (a['range_pct'], b['range_pct'])
    if a['near_floor'] or b['near_floor']:
        text += ' (near noise floor)'
    elif a['near_floor'] is None:
        text += ' (noise floor unknown)'
    if stats['within_range']:
        text += ' (mean change within range)'
    return text
