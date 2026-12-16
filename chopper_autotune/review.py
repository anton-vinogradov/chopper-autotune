"""One Tune result for the console, the touchscreen and the subsequent save."""
from __future__ import annotations

import configparser
import hashlib
import json
from dataclasses import dataclass
from pathlib import Path
from statistics import mean

from . import dataset, tmc

FIXED_TPFD = 'defaults (TPFD unchanged)'
REFERENCES = {'yours', 'defaults', FIXED_TPFD, 'candidate'}


def change_percent(selected: float, reference: float) -> float:
    return round(100 * (selected / reference - 1), 1)


def direction_changes(selected, reference, speed_index):
    """back_to_back records a forward and a reverse move at each speed, in order."""
    offset = 2 * speed_index
    return [change_percent(mean(row['magnitudes'][i] for row in selected),
                           mean(row['magnitudes'][i] for row in reference))
            for i in (offset, offset + 1)]


def report_directions(rounds, speeds, chosen, current, stock, candidate, custom_tpfd):
    """Keep the iteration range so offline reports never pair search moves with final moves."""
    references = {}
    defaults = FIXED_TPFD if custom_tpfd else 'defaults'
    seen = {chosen}
    for name, combo in (('yours', current), (defaults, stock), ('candidate', candidate)):
        if combo in rounds and combo not in seen:
            seen.add(combo)
            references[name] = combo.fields()
            for index, speed in enumerate(speeds):
                changes = direction_changes(rounds[chosen], rounds[combo], index)
                print('Final mean at %d mm/s vs %s: forward %+.1f%%, reverse %+.1f%%'
                      % (speed, name, *changes))
    return dict(first=rounds[chosen][0]['iteration'], count=len(rounds[chosen]),
                references=references)


def comparison(rounds, chosen, current, stock) -> dict:
    """Keep the paired vibration measurements separate from the scores used to pick a motor's
    registers. Excluded registers have no measurements, even if they appeared in the search."""
    def magnitudes(combo):
        return [row['magnitude'] for row in rounds.get(combo, ())]

    # When the search picked the loaded registers and there is no other
    # candidate, validation needs no paired moves. Nothing would change.
    result = {'current': current.fields() if current == chosen or current in rounds else None,
              'yours': magnitudes(current), 'defaults': magnitudes(stock),
              'selected': magnitudes(chosen)}
    if current in rounds and chosen != current:
        result['directions'] = direction_changes(rounds[chosen], rounds[current], 0)
    return result


def compared(manifest: dict) -> bool:
    return bool((manifest.get('tune_comparison') or {}).get('current'))


def vibration(selected: list, reference: list) -> str:
    if not reference:
        return 'not compared'
    n = len(reference)
    lower = sum(a < b for a, b in zip(selected, reference))
    higher = sum(a > b for a, b in zip(selected, reference))
    if lower != n and higher != n:
        return 'inconclusive (%d/%d lower)' % (lower, n)
    ratio = mean(reference) / mean(selected)
    if round(ratio, 2) == 1:
        return 'no clear change'
    return '%+.1f%% (%d/%d)' % ((1 / ratio - 1) * 100, n, n)


def result_line(manifest: dict, motor: str, managed: bool) -> str:
    result = manifest['tune_comparison']
    selected = result['selected']
    winner = manifest['winner']
    registers = '/'.join(str(v) for v in tmc.Chopper(**winner).fields().values())
    amps = [entry.get('run_current') for entry in manifest['motor_settings'].values()]
    current = ', %s A' % '/'.join('%g' % a for a in amps) if amps and None not in amps else ''
    line = '%s %s at %s mm/s only%s. Vibration ' % (motor, registers, manifest['speeds'][0], current)
    ours = result['current']
    stock = tmc.DRIVERS[manifest['driver']].default.fields()
    yours = 'unchanged' if winner == ours else vibration(selected, result['yours'])
    if result.get('skipped'):
        yours += ' (%s)' % result['skipped']
    defaults = 'same registers' if winner == stock else vibration(selected, result['defaults'])
    if ours == stock:
        line += 'vs yours (Klipper defaults) ' + yours
    else:
        line += 'vs yours %s, vs Klipper %s' % (yours, defaults)
    if 'directions' in result:
        line += '. Mean vs yours by direction: forward %+.1f%%, reverse %+.1f%%' % tuple(
            result['directions'])
    if managed:
        line += '. Managed by klipper_tmc_autotune'
    elif not ours:
        line += '. Keep yours'
    elif winner != ours and not yours.startswith('-'):
        line += '. Selected on score including penalties'
    return line


def path() -> Path:
    return dataset.RESULTS_HOME / 'review.json'


def invalidate():
    # A new attempt can fail before it creates a dataset. The previous Save
    # button must not survive it, even when it is still the newest dataset.
    path().unlink(missing_ok=True)


def review_id(lines: list, runs: list) -> str:
    """Bind the displayed summary to the exact manifests eligible for this write."""
    encoded = json.dumps([lines, runs], sort_keys=True).encode()
    return hashlib.sha256(encoded).hexdigest()[:16]


def publish(lines: list, runs: list) -> str:
    from .collect import run_motors
    token = review_id(lines, runs)
    record = {'id': token, 'motors': run_motors(runs), 'lines': lines}
    dataset.save_json(path(), record)
    if dataset.load_json(path()) != record:
        raise SystemExit('could not store the Tune review. Check disk space and permissions. '
                         'No settings saved.')
    return token


def check_config(manifest: dict, settings: dict):
    """Check both the loaded settings and the files Klipper will read at restart.
    The latter contain strings and omit default options."""
    from .analyze import configured, save_refusal
    from .collect import driver_config, driver_of
    driver = manifest['driver']
    steppers = dataset.measured_steppers(manifest)
    reason = save_refusal(settings, driver, *steppers, fields=manifest['winner'])
    if reason:
        raise SystemExit(reason)
    for stepper in steppers:
        if driver_of(settings, stepper) != driver or not configured(
                settings, driver, stepper, manifest['tune_comparison']['current']):
            raise SystemExit('Tune review expired. Check the driver settings for ' + stepper)
        actual = driver_config(settings, stepper)
        for key, old in manifest['motor_settings'][stepper].items():
            value = actual[key]
            if key == 'interpolate':
                value = True if value is None else configparser.ConfigParser.BOOLEAN_STATES.get(
                    str(value).lower())
            elif value is not None:
                value = float(value)
            if value != old:
                raise SystemExit('Tune review expired. Check %s on %s' % (key, stepper))


STALE = 'Tune review expired. Check Results or repeat CHOPPER_TUNE. Nothing saved.'


@dataclass
class ReviewedSave:
    """A Tune can save immediately or after a separate confirmation. Both must still
    match the settings that produced the comparison."""
    runs: list
    record: dict | None = None

    def check(self, settings: dict):
        for run in self.runs:
            check_config(run, settings)

    def consume(self):
        if self.record is None:
            invalidate()
            return
        # A second tap or a new Tune while the confirmation was open cancels the write.
        if dataset.load_json(path()) != self.record:
            raise SystemExit(STALE)
        try:
            path().unlink()
        except FileNotFoundError:
            raise SystemExit(STALE) from None


def confirm(token: str | None, motors: str, items: list) -> ReviewedSave:
    """Never re-rank, switch runs or save a subset after the owner confirmed a result."""
    from .collect import run_motors
    runs = [manifest for manifest, _ in items]
    if any(not compared(run) or combo.fields() != run['winner'] for run, combo in items):
        raise SystemExit(STALE)
    if token is None:
        return ReviewedSave(runs)
    record = dataset.load_json(path())
    if (not isinstance(record, dict) or not token or token != record.get('id')
            or motors != record.get('motors') or motors != run_motors(runs)
            or token != review_id(record.get('lines'), runs)):
        raise SystemExit(STALE)
    return ReviewedSave(runs, record)
