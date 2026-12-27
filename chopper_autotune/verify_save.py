"""Remember adverse Verify results for the exact Tune runs that produced the candidates."""
from __future__ import annotations

import json
import math

from . import dataset, review, verification_report
from .cli import command_line

# Keep 1 fixed Tune speed plus SPEEDS= within collect.PARK_INTERVAL_MOVES (400 moves).
MAX_VERIFY_EXTRA_SPEEDS = 400 // (4 * verification_report.ROUNDS) - 1


def run_id(run: dict) -> str:
    return review.review_id([], [run])


def _path(key: str):
    # Save can select this run even after another motor replaced verification.json
    # or a different measurement invalidated the panel's review.
    return dataset.RESULTS_HOME / 'verify' / (key + '.json')


def _warning(motor: str, issues: list) -> str:
    increases = [point for point in issues if 'change_pct' in point]
    if increases:
        worst = max(increases, key=lambda point: point['change_pct'])
        where = '%d mm/s %s (%+.1f%%)' % (worst['speed'], worst['direction'], worst['change_pct'])
        if len(increases) > 1:
            where = '%d speeds, most at %s' % (len(increases), where)
        return 'Verify %s. Vibration rose at %s. Keep your settings.' % (motor, where)
    return 'Verify %s was inconclusive. Keep your settings for now.' % motor


def _valid_issue(point) -> bool:
    if (not isinstance(point, dict) or type(point.get('speed')) is not int
            or not 0 < point['speed'] <= 10000):
        return False
    if point.keys() == {'speed'}:
        return True
    change = point.get('change_pct')
    return (point.get('direction') in ('forward', 'reverse')
            and type(change) is float and 0 < change < math.inf)


def _read(key: str, mk=None) -> dict:
    path = _path(key)
    # Analyze can run on a second machine with a copy of the dataset.
    name = 'chopper-autotune/verify/' + path.name
    text = mk.download_config(name, missing_ok=True) if mk else None
    local = path.exists()
    if not local and text is None:
        return {}
    result = dataset.load_json(path) if local else None
    if text is not None:
        try:
            remote = json.loads(text)
        except ValueError:
            remote = {}
        if local and remote != result:
            raise SystemExit('Local and printer Verify results differ. Check Results. Nothing saved.')
        result = remote
    issues = result.get('issues') if isinstance(result, dict) else None
    unfinished = result.get('unfinished') if isinstance(result, dict) else None
    if (not isinstance(issues, list) or not issues or not all(map(_valid_issue, issues))
            or not isinstance(unfinished, list) or not all(type(v) is int for v in unfinished)
            or not set(unfinished).issubset(point['speed'] for point in issues)):
        raise SystemExit('Cannot read the Verify result. Check %s or repeat Tune. Nothing saved.' % path)
    return result


def _unresolved(previous: list, result: dict, speeds: list) -> list:
    # Only a successful comparison can clear a warning, and only at speeds it tested.
    if result['outcome'] == 'lower':
        return [point for point in previous if point['speed'] not in speeds]
    by_speed = {point['speed']: point for point in previous}
    comparisons = result.get('comparisons') or []
    if not comparisons or 'incomplete' in result.get('issues', ()):
        for speed in speeds:
            by_speed.setdefault(speed, dict(speed=speed))
        return list(by_speed.values())
    single = len(speeds) < 2
    for speed in speeds:
        points = [p for p in comparisons if p['speed'] == speed]
        higher = [p for p in points if p['trend'] == 'higher']
        if higher:
            worst = max(higher, key=lambda p: p['change_pct'])
            by_speed[speed] = dict(speed=speed, direction=worst['direction'],
                                   change_pct=worst['change_pct'])
        elif not single and points and all(
                p['trend'] == 'lower' and not any(p.get('clicks', {}).values()) for p in points):
            by_speed.pop(speed, None)
        elif points:
            by_speed.setdefault(speed, dict(speed=speed))
    return list(by_speed.values())


def begin(plan: dict, revision: str) -> dict:
    """Reserve the warning before motion so an interrupted write cannot allow a save."""
    previous = _read(plan['run'])
    speeds = plan['speeds']
    issues = _unresolved(previous.get('issues', []), dict(outcome='inconclusive'), speeds)
    unfinished = set(previous.get('unfinished', [])) | set(speeds)
    _store(plan, issues, unfinished, revision)
    return previous


def _valid_speed(speed) -> bool:
    return type(speed) is int and 0 < speed <= 9999


def _plan_speeds(plan: dict, issues: list | tuple = ()) -> set[int]:
    known: set[int] = set()
    for raw_speed in plan.get('speeds') or ():
        if _valid_speed(raw_speed):
            known.add(raw_speed)
    for point in plan.get('points') or ():
        if isinstance(point, dict) and _valid_speed(point.get('speed')):
            known.add(point['speed'])
    for point in issues:
        if isinstance(point, dict) and _valid_speed(point.get('speed')):
            known.add(point['speed'])
    primary = plan.get('primary')
    if _valid_speed(primary):
        known.add(primary)
    return known


def _tested_speeds_map(pending: dict) -> dict[str, list[int]]:
    raw = pending.get('verify_tested_speeds')
    if not isinstance(raw, dict):
        return {}
    cleaned: dict[str, list[int]] = {}
    for motor in ('A', 'B'):
        values = raw.get(motor)
        if isinstance(values, list):
            speeds = sorted({sp for sp in values if _valid_speed(sp)})
            if speeds:
                cleaned[motor] = speeds
    return cleaned


def next_steps_for(plan: dict, issues: list, unfinished: set,
                   tested_speeds=()) -> list[str]:
    """Manual follow-up steps when Verify confirms higher vibration on a tested speed."""
    if unfinished:
        return []
    increases = [point for point in issues if 'change_pct' in point]
    if not increases:
        return []
    motor = plan.get('motor')
    if motor not in ('A', 'B'):
        return []
    axis = 'x' if motor == 'A' else 'y'
    primary = plan.get('primary')
    known = _plan_speeds(plan, issues) | {sp for sp in (tested_speeds or ()) if _valid_speed(sp)}

    lines = [
        'Next steps for motor %s (nothing runs automatically):' % motor,
        '1. Safe default: keep your current settings '
        '(tap Keep settings on KlipperScreen; printer.cfg is unchanged).',
    ]
    other_increases = [point for point in increases if point['speed'] != primary]
    if not other_increases:
        lines.append(
            '2. If conditions changed since Tune, run a fresh scan without auto-save '
            '(moves immediately and replaces the current Tune review): '
            + command_line('tune', axis=axis)
        )
        return lines

    worst = max(other_increases, key=lambda point: (point['change_pct'], -point['speed']))
    target_speed = worst['speed']
    lines.append(
        '2. Optional retune at %d mm/s without auto-save '
        '(skips the scan, moves immediately and replaces the current Tune review): %s'
        % (target_speed, command_line('tune', axis=axis, speed=target_speed))
    )
    remaining = sorted(speed for speed in known if speed != target_speed)
    if not remaining:
        return lines
    if len(remaining) <= MAX_VERIFY_EXTRA_SPEEDS:
        lines.append(
            '3. If that run picks different registers, preview the other speeds before saving: '
            + command_line('verify', axis=axis, speeds=','.join(map(str, remaining)))
        )
        return lines

    ordered: list[int] = []
    if _valid_speed(primary) and primary in remaining:
        ordered.append(primary)
    for point in sorted(other_increases, key=lambda p: (-p['change_pct'], p['speed'])):
        sp = point['speed']
        if sp in remaining and sp not in ordered:
            ordered.append(sp)
    ordered.extend(sp for sp in remaining if sp not in ordered)
    batches = [
        sorted(ordered[i:i + MAX_VERIFY_EXTRA_SPEEDS])
        for i in range(0, len(ordered), MAX_VERIFY_EXTRA_SPEEDS)
    ]
    lines.append(
        '3. If that run picks different registers, check all %d other speeds in %d separate '
        'Verify runs (up to %d extra speeds per 400-move limit). Preview and finish each '
        'run with its REVIEW code before opening the next preview, because a new preview '
        'replaces the previous plan. Each run judges only its own speeds; if any run '
        'raises vibration, keep your current settings:'
        % (len(remaining), len(batches), MAX_VERIFY_EXTRA_SPEEDS)
    )
    for idx, batch in enumerate(batches, 1):
        lines.append(
            '   3.%d. Preview check %d/%d: %s'
            % (idx, idx, len(batches),
               command_line('verify', axis=axis, speeds=','.join(map(str, batch))))
        )
    return lines


def finish(plan: dict, result: dict, previous: dict) -> list[str]:
    # A missing capture is a reportable outcome, but it does not resolve an earlier
    # interrupted check. Use only the state from before this attempt.
    issues = _unresolved(previous.get('issues', []), result, plan['speeds'])
    unfinished = set(previous.get('unfinished', []))
    complete = 'incomplete' not in result['issues']
    if complete:
        unfinished.difference_update(plan['speeds'])
    motor = plan['motor']
    pending = dataset.load_json(review.path())
    prior_tested: set[int] = set()
    if isinstance(pending, dict) and pending.get('id') == plan['tune']:
        prior_tested = set(_tested_speeds_map(pending).get(motor, ()))
    tested = prior_tested | (_plan_speeds(plan, issues) if complete else set())
    advice = next_steps_for(plan, issues, unfinished, tested_speeds=tested)
    _store(plan, issues, unfinished, lower=result['outcome'] == 'lower',
           spread=verification_report.panel_lines(result), advice=advice,
           tested=sorted(tested) if tested else None)
    if advice and 'higher' not in result.get('issues', ()):
        return ['Earlier warning still active: ' + _warning(motor, issues), *advice]
    return advice


def _store(plan: dict, issues: list, unfinished: set, revision: str | None = None,
           *, lower=False, spread=None, advice: list[str] | None = None,
           tested: list[int] | None = None):
    motor, key = plan['motor'], plan['run']
    pending = dataset.load_json(review.path())
    if not isinstance(pending, dict) or pending.get('id') != plan['tune']:
        raise SystemExit(review.STALE)
    warnings = pending.get('verify_warnings', {})
    if (not isinstance(warnings, dict)
            or pending.get('verify_unfinished', '') not in ('', 'A', 'B', 'AB')):
        raise SystemExit(review.STALE)
    if issues:
        state = dict(issues=issues, unfinished=sorted(unfinished))
        dataset.save_json(_path(key), state)
        if dataset.load_json(_path(key)) != state:
            raise SystemExit('Could not store the Verify warning. Check disk space and permissions. '
                             'Keep your settings.')
    else:
        _path(key).unlink(missing_ok=True)
    updated = dict(warnings)
    if issues:
        updated[motor] = _warning(motor, issues)
    else:
        updated.pop(motor, None)
    incomplete = set(pending.get('verify_unfinished', ''))
    if unfinished:
        incomplete.add(motor)
    else:
        incomplete.discard(motor)
    panel = dict(pending, verify_warnings=updated, verify_unfinished=''.join(sorted(incomplete)))
    # Keep only the last completed success per motor. A new check or a warning
    # at an omitted speed must not leave the previous success on the panel.
    passed = pending.get('verify_lower')
    passed = dict(passed) if isinstance(passed, dict) else {}
    if lower and not issues and not unfinished:
        passed[motor] = plan['speeds']
    else:
        passed.pop(motor, None)
    panel['verify_lower'] = passed
    # Display only the latest measurements. An older warning may still be in force.
    lines = pending.get('verify_repeatability')
    lines = dict(lines) if isinstance(lines, dict) else {}
    if spread:
        lines[motor] = spread
    else:
        lines.pop(motor, None)
    if lines:
        panel['verify_repeatability'] = lines
    else:
        panel.pop('verify_repeatability', None)
    tested_map = _tested_speeds_map(pending)
    if tested is not None:
        if tested:
            tested_map[motor] = tested
        else:
            tested_map.pop(motor, None)
    if tested_map:
        panel['verify_tested_speeds'] = tested_map
    else:
        panel.pop('verify_tested_speeds', None)
    guidance = pending.get('verify_advice')
    guidance = dict(guidance) if isinstance(guidance, dict) else {}
    if advice:
        guidance[motor] = advice
    else:
        guidance.pop(motor, None)
    if guidance:
        panel['verify_advice'] = guidance
    else:
        panel.pop('verify_advice', None)
    if revision:
        panel['verify_revision'] = revision
    if pending != panel:
        review.store(panel)


def _confirmation(items: list, warnings: dict) -> str:
    """Only offer an override for the exact motors and registers still under review."""
    from .collect import run_motors, save_command
    pending = dataset.load_json(review.path())
    if (not isinstance(pending, dict) or not pending.get('id')
            or pending.get('verify_warnings') != warnings):
        return ''
    try:
        checked = review.confirm(pending.get('id'), run_motors([run for run, _ in items]), items)
    except SystemExit:
        return ''
    return save_command(checked.runs, review.warning_id(pending))


def warnings_for(items: list, checked: review.ReviewedSave | None = None,
                 *, preview: bool = False, mk=None) -> list[str]:
    """A rejected write must leave the entire batch and the one-use Tune review intact."""
    from .collect import motor_label
    warnings = {}
    increased = False
    for run, combo in items:
        if not run.get('verification') or combo.fields() != run.get('winner'):
            continue
        state = _read(run_id(run), mk)
        if state:
            motor = motor_label(run['axis'])
            if state['unfinished']:
                speeds = ','.join(map(str, state['unfinished']))
                raise SystemExit('Verify %s did not finish. Check verify.log and driver settings '
                                 'before repeating Verify at %s mm/s. Nothing saved.' % (motor, speeds))
            issues = state['issues']
            warnings[motor] = _warning(motor, issues)
            increased |= any('change_pct' in point for point in issues)

    if checked and checked.record and (checked.record.get('verify_unfinished')
                                      or checked.record.get('verify_warnings', {}) != warnings):
        raise SystemExit('Verify results changed. Reopen Results or repeat Verify. Nothing saved.')
    lines = list(warnings.values())
    if not increased or (checked and checked.warnings_confirmed):
        return lines
    if preview:
        return lines + ['Save requires a new confirmation because vibration increased.']
    command = _confirmation(items, warnings)
    action = ('To save the Tune result anyway and restart Klipper, run ' + command if command else
              'Check the motors in Results or repeat Tune before saving.')
    raise SystemExit('Nothing saved. ' + ' '.join(lines) + ' ' + action)
