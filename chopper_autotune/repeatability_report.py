"""Summarize a fixed sequence of moves at one speed with unchanged settings."""
from __future__ import annotations

from . import dataset, repeats, tmc

PAIRS = 8


def summarize(run):
    records = run['records']
    floor = repeats.noise_floor(records[0]) if records else None
    if floor is None:
        return dict(complete=False, lines=['No valid reading at rest. Check the sensor and log.'])
    moves = records[1:]
    combo = tmc.Chopper(**run['registers'])
    speed = run['speed']
    for i, row in enumerate(moves):
        direction = 1 if i % 2 == 0 else -1
        identifier = dataset.measurement_id(combo, speed, i // 2, direction)
        expected = dict(combo.fields(), speed=speed, direction=direction, iteration=i // 2)
        if (row.get('kind') != 'move' or row.get('id') != identifier
                or ('tpfd' in row) != ('tpfd' in expected)
                or any(type(row.get(k)) is not int or row[k] != v for k, v in expected.items())):
            return dict(complete=False, lines=['Unexpected move order or settings. Check the log.'])
        if not dataset.valid_move(row):
            return dict(complete=False, lines=['Invalid or lost capture on move %d. Check the log.' % (i + 1)])
    if len(moves) != PAIRS * 2 or run.get('cleanup_complete') is not True:
        return dict(complete=False, lines=['Incomplete series or driver check. Check the log before moving.'])

    lines = ['%s at %d mm/s. Rest p95 %.1f. Range as a percentage of the median.'
             % (run['motor'], speed, floor)]
    directions = {}
    for i, side in enumerate(('forward', 'reverse')):
        scores = [row['score'] for row in moves[i::2]]
        stats = repeats.series([score['median_magnitude'] for score in scores], floor)
        stats['clicks'] = sum(score.get('clicks', 0) for score in scores)
        directions[side] = stats
        width = '%.2f%%' % stats['range_pct'] if stats['range_pct'] is not None else 'unknown'
        line = '%s, %d moves. Median %.1f, min %.1f, max %.1f, range %s, clicks %d.' % (
            side, stats['count'], stats['median'], stats['minimum'], stats['maximum'], width, stats['clicks'])
        if stats['near_floor']:
            line += ' Near noise floor. The percentage may be misleading.'
        lines.append(line)
    return dict(complete=True, lines=lines, noise_floor_p95=floor, directions=directions)
