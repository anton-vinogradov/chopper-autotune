"""Compare one candidate with the owner's registers on fresh, paired moves."""
from __future__ import annotations

from itertools import product

from . import check_host, check_results, repeats, tmc
from .dataset import measurement_id, valid_magnitude

CANDIDATE_FIRST = (False, True, True, False)
ROUNDS = len(CANDIDATE_FIRST)


def _score(row, where):
    if row.get('status') != 'ok':
        raise ValueError('Measurement failed at ' + where)
    score = row.get('score')
    if not isinstance(score, dict) or not valid_magnitude(score.get('median_magnitude')):
        raise ValueError('Invalid vibration reading at ' + where)
    overflows = score.get('overflows', 0)
    if type(overflows) is not int or overflows != 0:
        raise ValueError('Check sensor overflows at ' + where)
    return score


def _measurements(records, speeds, original, candidate):
    if (original == candidate or not speeds or any(type(s) is not int or s <= 0 for s in speeds)
            or len(set(speeds)) != len(speeds)):
        raise ValueError('Check the register sets and speeds in the verification plan')
    by_id = {}
    for row in records:
        if not isinstance(row, dict) or not isinstance(row.get('id'), str):
            raise ValueError('Missing measurement ID')
        if row['id'] in by_id:
            raise ValueError('Duplicate measurement ID')
        by_id[row['id']] = row

    baseline = by_id.pop('baseline', None)
    if baseline is None:
        raise ValueError('Missing measurement at rest')
    noise = _score(baseline, 'rest')
    floor = noise.get('p95_magnitude')
    if (baseline.get('kind') != 'baseline' or not valid_magnitude(floor)
            or floor < noise['median_magnitude']):
        raise ValueError('Invalid noise floor at rest')

    groups = {}
    missing = None
    sets = (('original', original), ('candidate', candidate))
    for speed, i, (name, combo), direction in product(speeds, range(ROUNDS), sets, (1, -1)):
        where = '%d mm/s %s, round %d (%s)' % (
            speed, 'forward' if direction == 1 else 'reverse', i + 1, name)
        row = by_id.pop(measurement_id(combo, speed, i, direction), None)
        if row is None:
            # A failed move can stop the run. Show that cause before any missing moves.
            missing = missing or where
            continue
        score = _score(row, where)
        expected = dict(combo.fields(), speed=speed, direction=direction, iteration=i)
        if (row.get('kind') != 'move' or ('tpfd' in row) != ('tpfd' in expected)
                or any(type(row.get(k)) is not int or row[k] != v for k, v in expected.items())):
            raise ValueError('Move does not match the plan at ' + where)
        clicks = score.get('clicks')
        if type(clicks) is not int or not 0 <= clicks <= 1e9:
            raise ValueError('Invalid click count at ' + where)
        groups[name, speed, direction, i] = [(score['median_magnitude'], clicks)]
    if missing:
        raise ValueError('Missing measurement at ' + missing)
    if by_id:
        raise ValueError('Unexpected measurements outside the verification plan')
    return floor, groups


def _trend(point, groups, floor):
    # A small change can round to zero for display. Check each pair before rounding.
    def readings(name):
        direction = 1 if point['direction'] == 'forward' else -1
        return [groups[name, point['speed'], direction, i][0][0] for i in range(ROUNDS)]

    original = readings('original')
    candidate = readings('candidate')
    if (point['change_pct'] > 0 and min(candidate) > floor
            and all(a > b for a, b in zip(candidate, original))):
        return 'higher'
    if min(original) <= floor:
        return 'near_noise_floor'
    if point['change_pct'] < 0 and all(a < b for a, b in zip(candidate, original)):
        return 'lower'
    return 'inconclusive'


def _line(point):
    rounds = ', '.join('%+.1f%%' % x for x in point['round_pct'])
    trend = {'higher': 'higher in all rounds', 'lower': 'lower in all rounds',
             'inconclusive': 'inconclusive', 'near_noise_floor': 'original near noise floor'}
    line = '%d mm/s %s %+.1f%% (%s) %s' % (point['speed'], point['direction'],
                                          point['change_pct'], rounds, trend[point['trend']])
    clicks = point['clicks']
    if clicks['selected'] or clicks['reference']:
        line += '. Clicks %d vs %d' % (clicks['selected'], clicks['reference'])
    return line + '. Range vs original ' + repeats.describe(point['repeatability'])


def panel_lines(result):
    return ['%(speed)d mm/s %(direction)s %(change_pct)+.1f%%. Range vs original ' % point
            + repeats.describe(point['repeatability'])
            for point in result.get('comparisons', []) if 'repeatability' in point]


def summarize(records: list, speeds: list[int], original: tmc.Chopper, candidate: tmc.Chopper) -> dict:
    """Compare mean vibration and show each paired change. Never nominate a winner."""
    try:
        floor, groups = _measurements(records, speeds, original, candidate)
        points = check_results.comparisons(
            groups, 'candidate', ['original'], speeds, range(ROUNDS), 1, floor)
    except ValueError as error:
        return dict(outcome='inconclusive', verdict='Insufficient data. Check the log before retrying.',
                    issues=['incomplete'], lines=[str(error) or 'Invalid vibration ratio'],
                    comparisons=[], noise_floor_p95=None)

    lines = ['Candidate vs original. Change in mean vibration (each round in parentheses). '
             'Positive means more vibration.']
    issues = set()
    if len(speeds) < 2:
        issues.add('single_speed')
        lines.append('Only one speed tested. Other speeds remain unchecked.')
    for point in points:
        trend = point['trend'] = _trend(point, groups, floor)
        if trend != 'lower':
            issues.add(trend)
        if any(point['clicks'].values()):
            issues.add('clicks')
        lines.append(_line(point))
    if 'near_noise_floor' in issues:
        lines.append('An original reading was at or below the 95th percentile at rest (%.1f).' % floor)
    if 'higher' in issues:
        worst = max((p for p in points if p['trend'] == 'higher'), key=lambda p: p['change_pct'])
        outcome = 'keep'
        verdict = ('Keep your settings. Vibration was higher in all rounds at '
                   '%d mm/s %s (mean %+.1f%%).' % (
                       worst['speed'], worst['direction'], worst['change_pct']))
    elif issues:
        outcome = 'inconclusive'
        verdict = 'Inconclusive. Keep your settings for now.'
    else:
        outcome = 'lower'
        verdict = 'Lower vibration at the tested speeds. Compare prints or sound.'
    return dict(outcome=outcome, verdict=verdict, issues=sorted(issues), lines=lines,
                comparisons=points, noise_floor_p95=floor)


def public_run(run):
    """Recompute a shareable report from the moves. Ignore saved conclusions and free text."""
    try:
        driver = tmc.DRIVERS[run['driver']]
        original = check_results._registers(run['original'], driver)
        candidate = check_results._registers(run['candidate'], driver)
        speeds, records = run['speeds'], run['records']
        is_gen = run.get('kinematics') == 'generic_cartesian'
        if is_gen:
            axis = run.get('axis')
            if axis not in ('x', 'y') or not isinstance(run.get('motor'), str):
                raise ValueError
            public_motor = 'A' if axis == 'x' else 'B'
        else:
            if run['motor'] not in ('A', 'B'):
                raise ValueError
            public_motor = run['motor']
        if (run['mode'] != 'verify' or driver.name == '2660'
                or original == candidate or driver.has_tpfd != (original.tpfd is not None)
                or driver.has_tpfd != (candidate.tpfd is not None)
                or not isinstance(speeds, list) or not 2 <= len(speeds) <= check_results.MAX_SPEEDS
                or not all(map(check_results._speed, speeds)) or sorted(set(speeds)) != speeds
                or type(run['rounds']) is not int or run['rounds'] != ROUNDS
                or type(run['moves']) is not int or run['moves'] != len(speeds) * 4 * ROUNDS
                or not isinstance(records, list) or len(records) > check_results.MAX_RECORDS):
            raise ValueError
    except (ValueError, KeyError, TypeError, RecursionError):
        raise ValueError('Invalid or unreadable verification.json') from None

    report = summarize(records, speeds, original, candidate)
    report.update(mode='verify', motor=public_motor, driver=driver.name, speeds=speeds,
                  original=original.fields(), candidate=candidate.fields())
    if is_gen:
        report['kinematics'] = 'generic_cartesian'
        if run.get('group_kind') in check_results.ALLOWED_GENERIC_KINDS:
            report['group_kind'] = run['group_kind']
    settings = run.get('motor_settings')
    if isinstance(settings, dict):
        report['motor_settings'] = check_host.motor_values(
            settings.get('microsteps'), settings.get('interpolate'), settings.get('run_current'))
    if 'live_run_current' in run:
        report['live_run_current'] = check_host._current(run['live_run_current'])
    setup = run.get('setup')
    if driver.name == '2240' and isinstance(setup, dict):
        slope = setup.get('slope_control')
        if tmc.valid_slope_control(slope):
            report['setup'] = {'slope_control': slope}
    return report
