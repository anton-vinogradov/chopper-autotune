"""Summarize a fixed sequence of moves at one speed with unchanged settings."""
from __future__ import annotations

from . import check_host, check_results, dataset, repeats, tmc
from .klippy import ACCEL_SECTIONS
from .parameters import MIN_MEASURE_TIME, MIN_STEADY_SAMPLES, travel_for

PAIRS = 8
KINEMATICS = ('cartesian', 'corexy', 'hbot')
TRIM = 0.1
# Two sessions at two speeds on both motors fit in one bounded file.
HISTORY_LIMIT = 8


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


def _number(value):
    return type(value) in (float, int) and 0 <= value <= 1e9


def _public_record(row, driver):
    """Keep enough data to validate the sequence again without exporting logs or clock times."""
    if not isinstance(row, dict) or row.get('status') not in ('ok', 'failed'):
        raise ValueError
    record = dict(status=row['status'], kind=row['kind'])
    if row['kind'] == 'baseline':
        record['id'] = 'baseline'
    elif row['kind'] == 'move':
        combo = check_results._registers(row, driver)
        speed, iteration, direction = row['speed'], row['iteration'], row['direction']
        if (not check_results._speed(speed) or type(iteration) is not int or not 0 <= iteration < PAIRS
                or type(direction) is not int or direction not in (1, -1) or not _number(row['elapsed_s'])):
            raise ValueError
        record.update(combo.fields(), speed=speed, iteration=iteration, direction=direction,
                      id=dataset.measurement_id(combo, speed, iteration, direction), elapsed_s=row['elapsed_s'])
    else:
        raise ValueError
    if row['id'] != record['id']:
        raise ValueError
    score = row.get('score', {})
    if not isinstance(score, dict):
        raise ValueError
    clean = {}
    for key in ('median_magnitude', 'p95_magnitude', 'sample_rate_hz'):
        if score.get(key) is not None:
            if not _number(score[key]):
                raise ValueError
            clean[key] = score[key]
    for key in ('samples', 'clicks', 'overflows'):
        if key in score:
            if type(score[key]) is not int or not _number(score[key]):
                raise ValueError
            clean[key] = score[key]
    if row['status'] == 'ok':
        if (row['source'] != 'stream' or clean['samples'] < MIN_STEADY_SAMPLES
                or clean['p95_magnitude'] < clean['median_magnitude']
                or row['kind'] == 'move' and 'clicks' not in clean):
            raise ValueError
        record['source'] = 'stream'
    if clean:
        record['score'] = clean
    return record


def public_run(run):
    """Rebuild the diagnostic from a local run or an exported series, ignoring saved conclusions."""
    try:
        driver = tmc.DRIVERS[run['driver']]
        combo = check_results._registers(run['registers'], driver)
        if (run['mode'] != 'repeatability' or run['motor'] not in ('A', 'B')
                or not driver.spreadcycle_switch or driver.has_tpfd != (combo.tpfd is not None)
                or run['kinematics'] not in KINEMATICS or run['capture'] != 'stream'
                or not check_results._speed(run['speed'])
                or type(run['iterations']) is not int or run['iterations'] != PAIRS
                or type(run['moves']) is not int or run['moves'] != 2 * PAIRS
                or not isinstance(run['records'], list) or len(run['records']) > 1 + 2 * PAIRS
                or type(run['cleanup_complete']) is not bool):
            raise ValueError
        data = {key: run[key] for key in ('mode', 'motor', 'driver', 'kinematics', 'speed', 'capture',
                                         'moves', 'iterations', 'cleanup_complete')}
        for key in ('accel', 'travel', 'measure_time', 'trim'):
            if not _number(run[key]) or run[key] <= 0:
                raise ValueError
            data[key] = run[key]
        if (type(run['accel']) is not int or run['trim'] != TRIM or run['measure_time'] < MIN_MEASURE_TIME
                or run['travel'] != round(travel_for(run['speed'], run['accel'], run['measure_time']), 3)):
            raise ValueError
        data.update(registers=combo.fields(), version=check_host._version(run.get('version')))
        sensor = run.get('sensor')
        model = sensor.split()[0] if isinstance(sensor, str) and sensor.strip() else None
        data['sensor'] = model if model in (*ACCEL_SECTIONS, 'beacon') else check_host.UNKNOWN
        settings = run['motor_settings']
        if not isinstance(settings, dict):
            raise ValueError
        data['motor_settings'] = check_host.motor_values(
            settings.get('microsteps'), settings.get('interpolate'), settings.get('run_current'))
        data['live_run_current'] = check_host._current(run.get('live_run_current'))
        if driver.name == '2240':
            setup = run['setup']
            if not isinstance(setup, dict) or not tmc.valid_slope_control(setup.get('slope_control')):
                raise ValueError
            data['setup'] = dict(slope_control=setup['slope_control'])
        records = [_public_record(row, driver) for row in run['records']]
        times = [row['elapsed_s'] for row in records if row['kind'] == 'move']
        if any(a >= b for a, b in zip(times, times[1:])):
            raise ValueError
        data['records'] = records
        data.update(summarize(data))
        return data
    except (ValueError, KeyError, TypeError, RecursionError):
        raise ValueError('Invalid repeatability series') from None


def previous_runs(path):
    if not path.exists():
        return []
    try:
        last = check_results.read_run(path)
    except ValueError:
        print('Cannot read previous repeatability data. Starting a new history.')
        return []
    earlier = last.get('history', [])
    runs = earlier[-(HISTORY_LIMIT - 2):] if isinstance(earlier, list) else []
    history = []
    for run in [*runs, last]:
        try:
            history.append(public_run(run))
        except ValueError:
            print('Skipping an invalid repeatability record in the local history.')
    return history
