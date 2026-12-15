"""Replay a speed scan or summarize recorded moves without connecting to a printer."""
from __future__ import annotations

import json
import os
import re
import stat
import statistics
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path

from . import tmc
from .check_host import motor_values
from .dataset import scan_id, valid_magnitude, validation_incomplete
from .peaks import find_peaks, recommend, smooth


MANIFEST_BYTES = 128 * 1024
MEASUREMENT_BYTES = 32 * 1024 * 1024
MAX_RECORDS = 100_000
MAX_SPEEDS = 2048     # peak detection can scan the whole curve for each local maximum


@contextmanager
def _source(root: Path, name: str, limit: int):
    """Open only regular dataset files. O_NONBLOCK also handles a FIFO in their place."""
    try:
        directory = os.open(root, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
        try:
            fd = os.open(name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=directory)
        finally:
            os.close(directory)
        with os.fdopen(fd, 'rb') as source:
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
                raise ValueError('unsupported file or size in ' + name)
            yield source
    except OSError:
        raise ValueError('cannot read ' + name) from None


def read_manifest(root: Path) -> dict:
    """Read metadata for local selection only. Only summarize() filters private fields."""
    with _source(root, 'manifest.json', MANIFEST_BYTES) as source:
        try:
            manifest = json.loads(source.read(MANIFEST_BYTES))
        except (ValueError, RecursionError):
            manifest = None
    if not isinstance(manifest, dict):
        raise ValueError('invalid manifest.json')
    return manifest


def _registers(row: dict, driver: tmc.Driver) -> tmc.Chopper:
    fields = [row.get(key) for key in ('tbl', 'toff', 'hstrt', 'hend')]
    if 'tpfd' in row:
        if not driver.has_tpfd:
            raise ValueError
        fields.append(row['tpfd'])
    if any(type(x) is not int for x in fields):
        raise ValueError
    combo = tmc.Chopper(*fields)
    if tmc.validate(combo, driver):
        raise ValueError
    return combo


def _speed(value) -> bool:
    return type(value) is int and 0 < value <= 10_000


def _moves(root, driver, scan, quality):
    seen = set()
    ids = set()
    failed_ids = set()
    with _source(root, 'measurements.jsonl', MEASUREMENT_BYTES) as source:
        for index, line in enumerate(iter(lambda: source.readline(32 * 1024), b'')):
            if index >= MAX_RECORDS or len(line) >= 32 * 1024 or source.tell() > MEASUREMENT_BYTES:
                raise ValueError('measurements.jsonl exceeds report limits')
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError
                if row.get('kind') == 'baseline':
                    continue
                if row.get('kind') != ('speed' if scan else 'move'):
                    raise ValueError
                identifier = row.get('id')
                if row.get('status') == 'failed':
                    quality['failed'] += 1
                    if scan:
                        failed_ids.add(identifier if isinstance(identifier, str) else None)
                    continue
                speed, iteration, direction = row['speed'], row['iteration'], row['direction']
                if (row['status'] != 'ok' or not _speed(speed)
                        or type(iteration) is not int or not 0 <= iteration < MAX_RECORDS
                        or type(direction) is not int or direction not in (1, -1)):
                    raise ValueError
                combo = None if scan else _registers(row, driver)
                score = row['score']
                magnitude = score['median_magnitude']
                if not valid_magnitude(magnitude):
                    raise ValueError
                overflow = score.get('overflows', 0)
                if type(overflow) is not int or overflow < 0:
                    raise ValueError
                key = combo, speed, iteration, direction
                if identifier is not None and not isinstance(identifier, str):
                    raise ValueError
                if scan and identifier is not None and identifier != scan_id(speed, iteration, direction):
                    raise ValueError
                if key in seen or identifier in ids:
                    quality['duplicates'] += 1
                    continue
                seen.add(key)
                if identifier is not None:
                    ids.add(identifier)
                    failed_ids.discard(identifier)
                quality['ok'] += 1
                quality['raw_references'] += int(bool(row.get('raw')))
                quality['overflow_flags'] += int(overflow > 0)
            except (KeyError, TypeError, ValueError, RecursionError):
                quality['invalid'] += 1
                continue
            yield combo, speed, iteration, direction, magnitude
    if scan and quality['failed'] and not failed_ids:
        quality['all_failures_retried'] = True


def _quality_issues(report):
    report['issues'].extend(k for k in ('failed', 'duplicates', 'invalid', 'missing',
                                        'overflow_flags') if report['quality'][k])


def _scan(report, manifest, moves):
    quality, issues = report['quality'], report['issues']
    speeds, iterations = manifest.get('speeds'), manifest.get('iterations')
    planned = (isinstance(speeds, list) and 0 < len(speeds) <= MAX_SPEEDS
               and all(map(_speed, speeds)) and sorted(set(speeds)) == speeds
               and type(iterations) is int and 0 < iterations <= MAX_RECORDS)
    plan = set(speeds) if planned else set()
    observed = 0
    values = defaultdict(list)
    for _, speed, iteration, _, magnitude in moves:
        if speed in plan and iteration < iterations:
            observed += 1
        values[speed].append(magnitude)
        if len(values) > MAX_SPEEDS:
            raise ValueError('too many speeds for a report')
    if not planned:
        issues.append('unknown_plan')
    else:
        quality['missing'] = len(plan) * iterations * 2 - observed
        if observed != quality['ok']:
            # An extension or resume may have added speeds absent from the original plan.
            issues.append('outside_plan')
    _quality_issues(report)
    if report['mode'] == 'resonance-map' and quality.get('all_failures_retried'):
        # A resumed map filled every planned move exactly once. Keep the failed
        # attempts in the counts so the owner can still see the earlier problem.
        issues.remove('failed')
    curve = [[s, statistics.median(values[s])] for s in sorted(values)]
    peaks = [] if issues else find_peaks(smooth([m for _, m in curve]))
    report.update(curve=curve, peaks=[curve[i][0] for i in peaks],
                  replay='incomplete' if issues else 'complete')
    if report['mode'] == 'find-speed':
        report['recommended_speed'] = None if issues else recommend(curve, peaks)


def _demo_move(name, iteration, direction, rounds, repeats, report_mode):
    if report_mode:
        # A report uses the same iteration for both sets and both directions.
        return iteration < rounds
    # Live DEMO numbers individual strokes and swaps the two sets every other round.
    index, position = divmod(iteration, 4 * repeats)
    first = 'tuned' if index % 2 else 'default'
    return (index < rounds and (name == first) == (position < 2 * repeats)
            and direction == (1 if position % 2 == 0 else -1))


def _register_moves(report, manifest, moves, driver):
    # Older runs do not mark the final rounds. Pooling every move cannot establish a gain.
    groups = defaultdict(list)
    speeds = set()
    demo = report['mode'] == 'demo'
    unpaired = set()
    if demo:
        report['compared'] = {}
        rounds, repeats, report_mode = (manifest.get(k) for k in ('rounds', 'repeats', 'report'))
        planned = (all(type(x) is int and 0 < x <= MAX_RECORDS for x in (rounds, repeats))
                   and type(report_mode) is bool and (not report_mode or repeats == 1))
        if planned:
            report['quality']['missing'] = 4 * rounds * repeats
        else:
            report['issues'].append('unknown_plan')
    else:
        winner = manifest.get('winner')
        report['winner'] = None
        if manifest.get('cleanup_complete') is False:
            report['issues'].append('cleanup_incomplete')
        elif isinstance(winner, dict):
            try:
                report['winner'] = _registers(winner, driver).fields()
            except ValueError:
                pass
        if not report['winner'] and 'cleanup_incomplete' not in report['issues']:
            report['issues'].append('validation_incomplete' if validation_incomplete(manifest)
                                    else 'unknown_winner')
    for combo, speed, iteration, direction, magnitude in moves:
        speeds.add(speed)
        if len(speeds) > MAX_SPEEDS:
            raise ValueError('too many speeds for a report')
        if demo:
            name = next((name for name in ('default', 'tuned')
                         if combo.label() == manifest.get(name)), None)
            if name is None or not _speed(manifest.get('speed')) or speed != manifest['speed']:
                if 'unmatched_demo' not in report['issues']:
                    report['issues'].append('unmatched_demo')
                continue
            if planned:
                if not _demo_move(name, iteration, direction, rounds, repeats, report_mode):
                    if 'outside_plan' not in report['issues']:
                        report['issues'].append('outside_plan')
                    continue
                report['quality']['missing'] -= 1
            report['compared'][name] = combo.fields()
        elif combo.fields() == report['winner']:
            name = 'winner'
            unpaired.symmetric_difference_update({(speed, iteration)})
        else:
            continue
        groups[name, direction].append(magnitude)
    _quality_issues(report)
    report['speeds'] = sorted(speeds)
    report['directions'] = {}
    for name in (('default', 'tuned') if demo else ('winner',)):
        sides = report['directions'][name] = {}
        for side, direction in (('forward', 1), ('reverse', -1)):
            data = groups[name, direction]
            sides[side] = {'count': len(data), 'mean': statistics.mean(data) if data else None}
        if unpaired or not groups[name, 1] or len(groups[name, 1]) != len(groups[name, -1]):
            report['issues'].append(name + '_incomplete_directions')


def _recorded(manifest, driver):
    """Keep the original plan separate from the machine that reads it."""
    data = {}
    settings = manifest.get('motor_settings')
    if isinstance(settings, dict):
        pattern = r'stepper_%s(?:[1-9][0-9]?)?' % manifest['axis']
        data['motor_settings'] = {
            stepper: motor_values(values.get('microsteps'), values.get('interpolate'),
                                  values.get('run_current'))
            for stepper, values in settings.items()
            if re.fullmatch(pattern, stepper) and isinstance(values, dict)
        }
    version = manifest.get('version')
    if isinstance(version, str) and re.fullmatch(r'[0-9]{1,4}(?:\.[0-9]{1,3}){2}', version):
        data['version'] = version
    for key, allowed in [('capture', ('csv', 'stream')), ('search', ('grid', 'descent'))]:
        if manifest.get(key) in allowed:
            data[key] = manifest[key]
    for key in ('accel', 'measure_time', 'trim', 'iterations', 'rounds', 'repeats', 'validate'):
        value = manifest.get(key)
        if type(value) in (float, int) and 0 <= value <= 1e9:
            data[key] = value
    for key in ('registers', 'baseline_registers', 'scan_registers'):
        if isinstance(manifest.get(key), dict):
            try:
                data[key] = _registers(manifest[key], driver).fields()
            except ValueError:
                pass
    return data


def summarize(root: Path) -> dict:
    """Return only recognized settings and statistics from a single local dataset."""
    manifest = read_manifest(root)
    mode, axis, driver = manifest.get('mode'), manifest.get('axis'), manifest.get('driver')
    if mode is None and manifest.get('search') in ('grid', 'descent'):
        mode = 'tuning'
    elif mode not in ('find-speed', 'resonance-map', 'demo'):
        raise ValueError('unsupported dataset mode')
    if axis not in ('x', 'y') or not isinstance(driver, str) or driver not in tmc.DRIVERS:
        raise ValueError('unknown motor or driver')
    quality = dict(ok=0, failed=0, invalid=0, duplicates=0, overflow_flags=0,
                   raw_references=0, missing=None)
    report = dict(mode=mode, motor='A' if axis == 'x' else 'B', driver=driver,
                  recorded=_recorded(manifest, tmc.DRIVERS[driver]), quality=quality, issues=[])
    scan = mode in ('find-speed', 'resonance-map')
    moves = _moves(root, tmc.DRIVERS[driver], scan, quality)
    if scan:
        _scan(report, manifest, moves)
    else:
        _register_moves(report, manifest, moves, tmc.DRIVERS[driver])
    return report
