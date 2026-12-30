"""Replay a speed scan or summarize recorded moves without connecting to a printer."""
from __future__ import annotations

import json
import math
import os
import re
import stat
import statistics
from collections import defaultdict
from contextlib import contextmanager
from pathlib import Path

from . import repeats, tmc
from .check_host import UNKNOWN, motor_values
from .dataset import (measurement_id, recorded_motor_settings, scan_id, valid_magnitude,
                      validation_incomplete)
from .peaks import checkpoints, find_peaks, recommend, smooth
from .review import REFERENCES, change_percent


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


def read_run(path: Path) -> dict:
    """Read one bounded regular JSON file. Validate and filter its contents before sharing."""
    try:
        with _source(path.parent, path.name, MEASUREMENT_BYTES) as source:
            data = source.read(MEASUREMENT_BYTES + 1)
        if len(data) <= MEASUREMENT_BYTES:
            run = json.loads(data)
            if isinstance(run, dict):
                return run
    except (ValueError, RecursionError):
        pass
    raise ValueError('Invalid or unreadable JSON file')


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
    if not isinstance(row, dict):
        raise ValueError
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


def _moves(root, driver, scan, report):
    quality = report['quality']
    seen = set()
    ids = set()
    failed_ids = set()
    losses = set()
    flagged = set()
    with _source(root, 'measurements.jsonl', MEASUREMENT_BYTES) as source:
        for index, line in enumerate(iter(lambda: source.readline(32 * 1024), b'')):
            if index >= MAX_RECORDS or len(line) >= 32 * 1024 or source.tell() > MEASUREMENT_BYTES:
                raise ValueError('measurements.jsonl exceeds report limits')
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError
                if row.get('kind') == 'baseline':
                    if report['mode'] == 'tuning':
                        report['noise_floor_p95'] = (repeats.noise_floor(row)
                                                     if 'noise_floor_p95' not in report else None)
                    continue
                if row.get('kind') != ('speed' if scan else 'move'):
                    raise ValueError
                identifier = row.get('id')
                if 'retry_reason' in row and not isinstance(row['retry_reason'], str):
                    raise ValueError
                if row.get('status') == 'failed':
                    retried = row.get('retried_overflows', 0)
                    attempts = row.get('attempts', 1)
                    if type(retried) is not int or retried < 0 or type(attempts) is not int or attempts < 1:
                        raise ValueError
                    if retried:
                        ref = identifier if isinstance(identifier, str) else ('failed', index)
                        if ref not in flagged:
                            flagged.add(ref)
                            quality['overflow_flags'] += 1
                        losses.add(identifier if isinstance(identifier, str) else index)
                    quality['failed'] += 1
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
                retried = row.get('retried_overflows', 0)
                attempts = row.get('attempts', 1)
                if (type(retried) is not int or retried < 0
                        or type(attempts) is not int or attempts < 1):
                    raise ValueError
                clicks = score.get('clicks')
                if clicks is not None and (type(clicks) is not int or not 0 <= clicks <= 1e9):
                    raise ValueError
                key = combo, speed, iteration, direction
                if identifier is not None:
                    expected = (scan_id(speed, iteration, direction) if scan else
                                measurement_id(combo, speed, iteration, direction))
                    if identifier != expected:
                        raise ValueError
                if key in seen or identifier in ids:
                    quality['duplicates'] += 1
                    continue
                ref = identifier if isinstance(identifier, str) else key
                if (retried or overflow) and ref not in flagged:
                    flagged.add(ref)
                    quality['overflow_flags'] += 1
                if overflow:
                    losses.add(key)
                    continue
                losses.discard(key)
                if identifier is not None:
                    losses.discard(identifier)
                    ids.add(identifier)
                    failed_ids.discard(identifier)
                seen.add(key)
                quality['ok'] += 1
                quality['raw_references'] += int(bool(row.get('raw')))
            except (KeyError, TypeError, ValueError, RecursionError):
                quality['invalid'] += 1
                continue
            yield combo, speed, iteration, direction, magnitude, clicks
    if quality['failed'] and not failed_ids:
        quality['all_failures_retried'] = True
    if quality['overflow_flags'] and not losses:
        quality['all_overflows_retried'] = True


def _quality_issues(report):
    quality = report['quality']
    if quality['failed'] and not quality.get('all_failures_retried'):
        report['issues'].append('failed')
    report['issues'].extend(k for k in ('duplicates', 'invalid', 'missing') if quality[k])
    if quality['overflow_flags'] and not quality.get('all_overflows_retried'):
        report['issues'].append('overflow_flags')


def _scan(report, manifest, moves):
    quality, issues = report['quality'], report['issues']
    speeds, iterations = manifest.get('speeds'), manifest.get('iterations')
    planned = (isinstance(speeds, list) and 0 < len(speeds) <= MAX_SPEEDS
               and all(map(_speed, speeds)) and sorted(set(speeds)) == speeds
               and type(iterations) is int and 0 < iterations <= MAX_RECORDS)
    plan = set(speeds) if planned else set()
    observed = 0
    values = defaultdict(list)
    sides = defaultdict(list)
    for _, speed, iteration, direction, magnitude, _ in moves:
        if speed in plan and iteration < iterations:
            observed += 1
        values[speed].append(magnitude)
        sides[speed, direction].append(magnitude)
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
    curve = [[s, statistics.median(values[s])] for s in sorted(values)]
    tuning = report['mode'] == 'find-speed'
    if not tuning and manifest.get('cleanup_complete') is False:
        issues.append('cleanup_incomplete')
    magnitudes = [m for _, m in curve]
    peaks = [] if issues else find_peaks(smooth(magnitudes) if tuning else magnitudes)
    report.update(curve=curve, peaks=[curve[i][0] for i in peaks], checkpoints=[],
                  replay='incomplete' if issues else 'complete')
    if tuning:
        report['recommended_speed'] = None if issues else recommend(curve, peaks)
    if not issues:
        forward = [statistics.median(sides[s, 1]) for s in speeds]
        reverse = [statistics.median(sides[s, -1]) for s in speeds]
        report['checkpoints'] = checkpoints(curve, forward, reverse, report.get('recommended_speed'),
                                            use_smoothed=tuning)


def _demo_move(name, iteration, direction, rounds, repeats, report_mode):
    if report_mode:
        # A report uses the same iteration for both sets and both directions.
        return iteration < rounds
    # Live DEMO numbers individual strokes and swaps the two sets every other round.
    index, position = divmod(iteration, 4 * repeats)
    first = 'tuned' if index % 2 else 'default'
    return (index < rounds and (name == first) == (position < 2 * repeats)
            and direction == (1 if position % 2 == 0 else -1))


def final_plan(manifest, driver, winner):
    marker = manifest['final_rounds']
    first, count = marker['first'], marker['count']
    speeds = manifest['speeds']
    references = marker['references']
    if (type(first) is not int or type(count) is not int or first < 1 or count <= 0
            or first + count > MAX_RECORDS or manifest.get('cleanup_complete') is not True
            or not isinstance(speeds, list) or not 0 < len(speeds) <= MAX_SPEEDS
            or not all(map(_speed, speeds)) or sorted(set(speeds)) != speeds
            or not isinstance(references, dict) or not references
            or not references.keys() <= REFERENCES):
        raise ValueError
    sets = {tmc.Chopper(**winner): 'winner'}
    for label, registers in references.items():
        combo = _registers(registers, driver)
        if combo in sets:
            raise ValueError
        sets[combo] = label
    return sets, range(first, first + count)


def comparisons(groups, selected, references, speeds, rounds, per_round, floor=None):
    def samples(name, speed, direction):
        values, clicks = [], []
        for index in rounds:
            rows = groups.get((name, speed, direction, index), ())
            if len(rows) != per_round:
                raise ValueError
            values.append(statistics.mean(m for m, _ in rows))
            clicks.extend(c for _, c in rows)
        return values, None if None in clicks else sum(clicks)

    comparisons = []
    for speed in speeds:
        for side, direction in (('forward', 1), ('reverse', -1)):
            measured, clicks = samples(selected, speed, direction)
            for name in references:
                baseline, other_clicks = samples(name, speed, direction)
                changes = [change_percent(a, b) for a, b in zip(measured, baseline)]
                change = change_percent(statistics.mean(measured), statistics.mean(baseline))
                if not all(map(math.isfinite, [change, *changes])):
                    raise ValueError
                point = dict(speed=speed, direction=side, reference=name,
                             pairs=len(rounds) * per_round, change_pct=change, round_pct=changes,
                             clicks=dict(selected=clicks, reference=other_clicks))
                if selected in ('winner', 'candidate'):
                    point['repeatability'] = repeats.compare(measured, baseline, floor)
                comparisons.append(point)
    return comparisons


def _register_moves(report, manifest, moves, driver):
    groups = defaultdict(list)
    final = defaultdict(list)
    sets = {}
    report['final_comparisons'] = []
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
        if report['winner'] and manifest.get('final_rounds') is not None:
            try:
                sets, rounds = final_plan(manifest, driver, report['winner'])
            except (KeyError, TypeError, ValueError):
                report['issues'].append('invalid_final_plan')
    for combo, speed, iteration, direction, magnitude, clicks in moves:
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
                index = iteration if report_mode else iteration // (4 * repeats)
                final[name, speed, direction, index].append((magnitude, clicks))
            report['compared'][name] = combo.fields()
        else:
            if combo in sets:
                if iteration in rounds:
                    final[sets[combo], speed, direction, iteration].append((magnitude, clicks))
                elif iteration >= rounds.stop and 'invalid_final_plan' not in report['issues']:
                    report['issues'].append('invalid_final_plan')
            if combo.fields() != report['winner']:
                continue
            name = 'winner'
            unpaired.symmetric_difference_update({(speed, iteration)})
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
    if report['issues']:
        return
    try:
        if demo:
            report['final_comparisons'] = comparisons(
                final, 'tuned', ['default'], [manifest['speed']], range(rounds), repeats)
        elif sets:
            if report['speeds'] != manifest['speeds']:
                raise ValueError
            report['final_comparisons'] = comparisons(
                final, 'winner', [s for s in sets.values() if s != 'winner'],
                report['speeds'], rounds, 1, report.get('noise_floor_p95'))
    except ValueError:
        report['issues'].append('incomplete_final_rounds')
        return
    if sets:
        report['final_sets'] = {name: combo.fields() for combo, name in sets.items()}
        limit = manifest.get('audible_khz')
        if type(limit) in (float, int) and 0 <= limit <= 1e9:
            hearing = tmc.Hearing(limit_hz=limit * 1000)
            report['whine_risk'] = {name: hearing.audible(combo, driver)
                                    for combo, name in sets.items()}


ALLOWED_GENERIC_KINDS = ('single', 'coupled_rail', 'idex_primary', 'idex_dual')


def _is_generic_manifest(manifest: dict) -> bool:
    return bool(
        manifest.get('kinematics') == 'generic_cartesian'
        or manifest.get('motion') == 'generic_carriage'
    )


def _recorded(manifest, driver):
    """Keep the original plan separate from the machine that reads it."""
    data = {}
    settings = recorded_motor_settings(manifest)
    is_gen = _is_generic_manifest(manifest)
    if settings:
        data['motor_settings'] = {}
        if is_gen:
            idx = 0
            for stepper, values in settings.items():
                if (not isinstance(stepper, str)
                        or not re.fullmatch(r'stepper [^\s\[\]#;]{1,64}', stepper)
                        or not isinstance(values, dict)):
                    continue
                idx += 1
                if idx > 16:
                    break
                motor = motor_values(values.get('microsteps'), values.get('interpolate'),
                                     values.get('run_current'))
                if driver.name == '2240':
                    slope = values.get('slope_control')
                    motor['slope_control'] = slope if tmc.valid_slope_control(slope) else UNKNOWN
                pub_name = 'generic_%s_stepper_%d' % (manifest['axis'], idx)
                data['motor_settings'][pub_name] = motor
        else:
            pattern = r'stepper_%s(?:[1-9][0-9]?)?' % manifest['axis']
            for stepper, values in settings.items():
                if not re.fullmatch(pattern, stepper) or not isinstance(values, dict):
                    continue
                motor = motor_values(values.get('microsteps'), values.get('interpolate'),
                                     values.get('run_current'))
                if driver.name == '2240':
                    slope = values.get('slope_control')
                    motor['slope_control'] = slope if tmc.valid_slope_control(slope) else UNKNOWN
                data['motor_settings'][stepper] = motor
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
    if _is_generic_manifest(manifest):
        report['kinematics'] = 'generic_cartesian'
        if manifest.get('group_kind') in ALLOWED_GENERIC_KINDS:
            report['group_kind'] = manifest['group_kind']
    scan = mode in ('find-speed', 'resonance-map')
    moves = _moves(root, tmc.DRIVERS[driver], scan, report)
    if scan:
        _scan(report, manifest, moves)
    else:
        _register_moves(report, manifest, moves, tmc.DRIVERS[driver])
    return report
