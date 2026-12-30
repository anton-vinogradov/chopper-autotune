"""One result for the console, the touchscreen and the subsequent save."""
from __future__ import annotations

import configparser
import hashlib
import json
import time
from dataclasses import dataclass
from pathlib import Path
from statistics import mean

from . import dataset, repeats, tmc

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
        # A lower mean can hide a worse round. Compare the paired readings before rounding.
        result['lower_by_direction'] = [
            sum(a['magnitudes'][i] < b['magnitudes'][i] for a, b in zip(rounds[chosen], rounds[current]))
            for i in (0, 1)]
    return result


def tune_ranges(rounds, chosen, final, records):
    """Tune has one speed. Prefer the owner's registers when several comparisons are available."""
    label, fields = next(iter(final['references'].items()))
    other = tmc.Chopper(**fields)
    baselines = [row for row in records if row.get('kind') == 'baseline']
    floor = repeats.noise_floor(baselines[0]) if len(baselines) == 1 else None
    stats = dict(reference=label)
    for index, direction in enumerate(('forward', 'reverse')):
        selected = [row['magnitudes'][index] for row in rounds[chosen]]
        reference = [row['magnitudes'][index] for row in rounds[other]]
        stats[direction] = repeats.compare(selected, reference, floor)
    return stats


def compared(manifest: dict) -> bool:
    return bool((manifest.get('tune_comparison') or {}).get('current'))


def vibration_ratio(selected: list, reference: list) -> float:
    """Treat a ratio that displays as 1.00x as no clear change."""
    ratio = mean(reference) / mean(selected)
    return 1.0 if round(ratio, 2) == 1 else ratio


def autosave_reason(result: dict) -> str:
    """Why a changed motor needs the owner's decision before writing the batch."""
    from .collect import BACK_TO_BACK_ROUNDS
    n = BACK_TO_BACK_ROUNDS
    counts = result.get('lower_by_direction')
    if (not isinstance(counts, list) or len(counts) != 2
            or not all(type(count) is int and 0 <= count <= n for count in counts)
            or len(result['selected']) != n or len(result['yours']) != n):
        return 'missing final comparisons'
    forward, reverse = counts
    if forward < n or reverse < n:
        return 'rounds with lower vibration vs yours (forward %d/%d, reverse %d/%d)' % (
            forward, n, reverse, n)
    if vibration_ratio(result['selected'], result['yours']) <= 1:
        return 'no clear change in vibration vs yours'
    return ''


def vibration(selected: list, reference: list) -> str:
    if not reference:
        return 'not compared'
    n = len(reference)
    lower = sum(a < b for a, b in zip(selected, reference))
    higher = sum(a > b for a, b in zip(selected, reference))
    if lower != n and higher != n:
        return 'inconclusive (%d/%d lower)' % (lower, n)
    ratio = vibration_ratio(selected, reference)
    if ratio == 1:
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
    ranges = result.get('repeatability')
    if ranges:
        line += '. Range vs %s: forward %s, reverse %s' % (
            ranges['reference'], repeats.describe(ranges['forward']), repeats.describe(ranges['reverse']))
    else:
        line += '. No paired final rounds to assess repeatability'
    if managed:
        line += '. Managed by klipper_tmc_autotune'
    elif not ours:
        line += '. Keep yours'
    elif winner != ours and not yours.startswith('-'):
        line += '. Selected on score including penalties'
    return line


def path() -> Path:
    return dataset.RESULTS_HOME / 'review.json'


def save_preview_path() -> Path:
    return dataset.RESULTS_HOME / 'save-preview.json'


def _target_matches_only_url(target: Path, only_url: str | None) -> bool:
    if only_url is None:
        return True
    from . import groups
    rec = dataset.load_json(target)
    if not isinstance(rec, dict) or not isinstance(rec.get('group_keys'), list):
        return True
    return (
        groups.normalize_moonraker_url(rec.get('moonraker_url'))
        == groups.normalize_moonraker_url(only_url)
    )


def invalidate_save_preview(*, only_url: str | None = None):
    target = save_preview_path()
    if not _target_matches_only_url(target, only_url):
        return
    try:
        target.unlink(missing_ok=True)
    except OSError as exc:
        raise SystemExit(
            'Cannot clear the previous Save confirmation (%s: %s). '
            'Free disk space or remove %s before starting a new command.'
            % (target, exc.strerror or exc, target)
        ) from exc


def invalidate(*, only_url: str | None = None):
    # A new attempt can fail before it creates a dataset. The previous Save
    # button must not survive it, even when it is still the newest dataset.
    for target in (path(), save_preview_path()):
        if not _target_matches_only_url(target, only_url):
            continue
        try:
            target.unlink(missing_ok=True)
        except OSError as exc:
            raise SystemExit(
                'Cannot clear the previous Save confirmation (%s: %s). '
                'Free disk space or remove %s before starting a new command.'
                % (target, exc.strerror or exc, target)
            ) from exc


def try_invalidate() -> str:
    """Best-effort invalidation during emergency rollback; returns a warning when unlink fails."""
    errors = []
    for target in (path(), save_preview_path()):
        try:
            target.unlink(missing_ok=True)
        except OSError as exc:
            errors.append('%s (%s)' % (target, exc.strerror or exc))
    if errors:
        return ('could not remove previous Save confirmation %s; '
                'do not run an older CHOPPER_SAVE REVIEW=... command'
                % ', '.join(errors))
    return ''


def _code(parts: list) -> str:
    encoded = json.dumps(parts, sort_keys=True).encode()
    return hashlib.sha256(encoded).hexdigest()[:16]


def review_id(lines: list, runs: list) -> str:
    """Bind the displayed summary to the exact measurements eligible for this write."""
    return _code([lines, runs])


def publish(lines: list, runs: list, unchanged: dict | None = None, *,
            generic: bool = False,
            moonraker_url: str | None = None) -> str:
    from . import groups
    from .collect import run_motors
    from .peaks import add_speeds
    token = review_id(lines, runs)
    is_generic = bool(
        generic
        or (runs and runs[0].get('carriage'))
        or any(':' in str(k) for k in (unchanged or {}))
    )
    record = {'id': token, 'motors': run_motors(runs), 'lines': lines, 'verify_warnings': {}}
    if is_generic:
        record['carriages'] = [run['carriage'] for run in runs]
        record['group_keys'] = [run['group_key'] for run in runs]
        eff_url = moonraker_url
        if eff_url is None and runs:
            eff_url = runs[0].get('moonraker_url')
        norm_url = groups.normalize_moonraker_url(eff_url)
        if norm_url != groups.DEFAULT_MOONRAKER_URL:
            record['moonraker_url'] = norm_url
    counts = {}
    record['tune_settings'] = {}
    keys = [run['group_key'] for run in runs] if is_generic else list(record['motors'])
    for key, run in zip(keys, runs):
        entry = dict(driver=run['driver'],
                     settings=dataset.recorded_motor_settings(run),
                     registers=run['tune_comparison']['current'])
        if is_generic:
            entry['carriage'] = run['carriage']
            if 'kin_coeffs' in run:
                entry['kin_coeffs'] = run['kin_coeffs']
        record['tune_settings'][key] = entry
        source = run.get('verification')
        if source and not source.get('incomplete') and len(run['speeds']) == 1:
            counts[key] = len(add_speeds(source['checkpoints'], run['speeds'][0]))
    if counts:
        record['verify_speed_counts'] = counts
    if unchanged:
        # Verify can explain these results without adding them to the Save command.
        record['unchanged'] = unchanged
    store(record)
    return token


def warning_id(record: dict) -> str:
    """KlipperScreen computes the same code from the warnings in its open dialog."""
    return _code([record.get('id'), record.get('verify_warnings', {}), record.get('verify_revision')])


def store(record: dict):
    dataset.save_json(path(), record)
    if dataset.load_json(path()) != record:
        raise SystemExit('could not store the review. Check disk space and permissions. '
                         'No settings saved.')


def motor_value(key: str, value):
    if key == 'slope_control':
        if isinstance(value, str):
            try:
                value = int(value)
            except ValueError:
                return None
        return value if tmc.valid_slope_control(value) else None
    if key == 'interpolate':
        return True if value is None else configparser.ConfigParser.BOOLEAN_STATES.get(
            str(value).lower())
    return float(value) if value is not None else None


def check_config(manifest: dict, settings: dict, *,
                 raw_config=(),
                 live_guard: 'dict | None' = None,
                 require_live_guard: bool = False):
    """Check both the loaded settings and the files Klipper will read at restart.
    The latter contain strings and omit default options."""
    from .analyze import (
        _is_generic_manifest,
        configured,
        fixed_tpfd_refusal,
        manifest_tmc_sections,
        save_refusal,
    )
    from .collect import driver_config, driver_of
    driver = manifest['driver']
    steppers = dataset.measured_steppers(manifest)
    tmc_secs = manifest_tmc_sections(manifest)
    is_gen = _is_generic_manifest(manifest)
    reason = (
        save_refusal(
            settings,
            driver,
            *steppers,
            fields=manifest['winner'],
            manifest=manifest if is_gen else None,
            raw_config=raw_config,
            live_guard=live_guard,
            require_live_guard=require_live_guard,
        )
        or fixed_tpfd_refusal(manifest, manifest.get('winner'), settings)
    )
    if reason:
        raise SystemExit(reason)
    recorded = dataset.recorded_motor_settings(manifest)
    for stepper, tmc_sec in zip(steppers, tmc_secs):
        if driver_of(settings, stepper) != driver or not configured(
                settings, driver, stepper, manifest['tune_comparison']['current'],
                tmc_section=tmc_sec):
            raise SystemExit('Tune review expired. Check the driver settings for ' + stepper)
        measured = recorded.get(stepper)
        if not isinstance(measured, dict):
            raise SystemExit(STALE)
        if driver == '2240' and not tmc.valid_slope_control(measured.get('slope_control')):
            raise SystemExit('Missing slope_control for %s. Repeat CHOPPER_TUNE. Nothing saved.'
                             % stepper)
        actual = driver_config(settings, stepper, tmc_section=tmc_sec)
        for key, old in measured.items():
            if motor_value(key, actual[key]) != old:
                raise SystemExit('Tune review expired. Check %s on %s' % (key, stepper))


STALE = 'Tune review expired. Check Results or repeat CHOPPER_TUNE. Nothing saved.'


@dataclass
class ReviewedSave:
    """A Tune can save immediately or after a separate confirmation. Both must still
    match the settings that produced the comparison."""
    runs: list
    record: dict | None = None
    warnings_confirmed: bool = False
    stateless: bool = False
    preview_file: Path | None = None

    def check(self, settings: dict, *, raw_config=(),
              live_guard: 'dict | None' = None,
              require_live_guard: bool = False):
        for run in self.runs:
            check_config(
                run,
                settings,
                raw_config=raw_config,
                live_guard=live_guard,
                require_live_guard=require_live_guard,
            )

    def check_result(self):
        from .analyze import _is_generic_manifest, carriage_runs, motor_runs
        for run in self.runs:
            if _is_generic_manifest(run):
                latest = next(
                    carriage_runs(run['carriage'], moonraker_url=run.get('moonraker_url')),
                    None,
                )
            else:
                latest = next(motor_runs(run['axis']), None)
            if latest is None or latest[1] != run:
                raise SystemExit(STALE)

    def consume(self):
        from . import groups
        run_url = (
            self.runs[0].get('moonraker_url')
            if self.runs and isinstance(self.runs[0], dict) and self.runs[0].get('carriage')
            else None
        )
        only_u = run_url if (self.runs and self.runs[0].get('carriage')) else None
        if self.record is None or self.stateless:
            if self.stateless:
                self.check_result()
            invalidate(only_url=only_u)
            return
        self.check_result()
        consume_record(self.record, STALE, self.preview_file)
        if self.preview_file is not None:
            saved_gks = {r.get('group_key') for r in self.runs if r.get('group_key')}
            pending = dataset.load_json(path())
            if isinstance(pending, dict):
                pend_url = groups.normalize_moonraker_url(pending.get('moonraker_url'))
                want_url = groups.normalize_moonraker_url(run_url)
                pend_gks = set(pending.get('group_keys') or ())
                if ((not isinstance(pending.get('group_keys'), list) or pend_url == want_url)
                        and (not pend_gks or not pend_gks.isdisjoint(saved_gks))):
                    path().unlink(missing_ok=True)
        else:
            invalidate_save_preview(only_url=only_u)


def consume_record(record: dict, stale: str, file: Path | None = None):
    # A second tap or a new result while confirmation was open cancels the write.
    if file is None:
        file = path()
    if dataset.load_json(file) != record:
        raise SystemExit(stale)
    try:
        file.unlink()
    except FileNotFoundError:
        raise SystemExit(stale) from None
    except OSError as exc:
        raise SystemExit(
            'Cannot clear the confirmation (%s: %s). '
            'Free disk space or remove %s before continuing.'
            % (file, exc.strerror or exc, file)
        ) from exc


def confirm(token: str | None, motors: str, items: list, *,
            file: Path | None = None,
            expected_lines: 'list[str] | None' = None) -> ReviewedSave:
    """Never re-rank, switch runs or save a subset after the owner confirmed a result."""
    from .collect import run_motors
    runs = [manifest for manifest, _ in items]
    combos = [combo.fields() for _, combo in items]
    if any(not compared(run) or combo.fields() != run['winner'] for run, combo in items):
        raise SystemExit(STALE)
    if token is None:
        return ReviewedSave(runs)
    target_file = path() if file is None else file
    record = dataset.load_json(target_file)
    if not isinstance(record, dict) or not token:
        raise SystemExit(STALE)
    confirmed = token == warning_id(record)
    if (not confirmed and token != record.get('id')
            or motors != record.get('motors') or motors != run_motors(runs)
            or ('winners' in record and record.get('winners') != combos)
            or (expected_lines is not None and record.get('lines') != expected_lines)
            or record.get('id') != review_id(record.get('lines'), runs)):
        raise SystemExit(STALE)
    return ReviewedSave(
        runs,
        record,
        warnings_confirmed=confirmed,
        preview_file=None if file is None else target_file,
    )


EXPIRED = 'Measurement review expired. Repeat the measurement. Nothing saved.'


def measurement_settings(settings: dict, motor: str) -> dict:
    """Compare Klipper's typed settings and the values in the config files on equal terms."""
    from .analyze import MOTOR_AXES
    from .collect import driver_config
    stepper = 'extruder' if motor == 'E' else 'stepper_' + MOTOR_AXES[motor]
    drive = driver_config(settings, stepper)
    driver = drive['driver']
    section = settings['tmc%s %s' % (driver.name, stepper)]
    motion = settings.get(stepper, {})
    values = {key: motor_value(key, drive[key]) for key in ('run_current', 'microsteps', 'interpolate')}
    if driver.name == '2240':
        values['slope_control'] = motor_value('slope_control', drive['slope_control'])
    return dict(values, driver=driver.name, autotune=drive['autotune'],
                kinematics=settings.get('printer', {}).get('kinematics'),
                rotation_distance=motor_value('rotation_distance', motion.get('rotation_distance')),
                stealthchop_threshold=float(section.get('stealthchop_threshold') or 0),
                registers=tmc.baseline_chopper(drive['baseline'], default=driver.default).fields())


def measurement_result(record: dict) -> dict:
    from . import current, extruder
    if record['kind'] == 'extruder':
        return dataset.load_json(extruder.STATE)
    # current.json also keeps motors from older runs. Only this run's motors count.
    state = dataset.load_json(current.STATE)
    return {motor: state.get(motor) for motor in record['settings']} if isinstance(state, dict) else {}


def measurement_id(record: dict, result: dict) -> str:
    fields = dict(record)
    fields.pop('id', None)
    lines = fields.pop('lines')
    return review_id(lines, [fields, result])


def publish_measurement(kind: str, settings: dict, motors: str,
                        result: dict, lines: list) -> str:
    """Bind the command to this attempt even if two successive runs agree exactly."""
    from .cli import command_line
    # A coupled motor can set the common current even if its own setting stays unchanged.
    measured = 'E' if kind == 'extruder' else result.keys()
    record = dict(kind=kind, measured_at=time.time_ns(), motors=motors, lines=lines,
                  settings={motor: measurement_settings(settings, motor) for motor in measured})
    if not result or measurement_result(record) != result:
        raise SystemExit('could not verify the measurement on disk. Check disk space and permissions. '
                         'No settings saved.')
    record['id'] = measurement_id(record, result)
    store(record)
    return command_line('save', motor=motors, review=record['id']) if motors else ''


@dataclass
class ExtruderSave:
    """SAVE=1, SAVE_LAST and MOTOR=E can write without a panel review."""
    result: dict

    def check(self, settings: dict):
        from .extruder import comparison_refusal
        reason = comparison_refusal(self.result, settings)
        if reason:
            raise SystemExit(reason)

    def consume(self):
        from .extruder import load_winner_state
        if load_winner_state() != self.result:
            raise SystemExit(EXPIRED)
        invalidate()


@dataclass
class MeasurementSave:
    record: dict
    result: dict

    def check(self, settings: dict):
        from .analyze import MOTOR_AXES, save_refusal
        from .collect import refuse_multi_motor
        measured = self.record['settings']
        if self.record['kind'] == 'current':
            refuse_multi_motor(settings, ''.join(MOTOR_AXES[m] for m in measured))
        else:
            reason = save_refusal(settings, self.result['driver'], 'extruder',
                                  fields=self.result['fields'], autotune=self.result.get('autotune'))
            if reason:
                raise SystemExit(reason)
        for motor, before in measured.items():
            try:
                after = measurement_settings(settings, motor)
            except (TypeError, ValueError):
                raise SystemExit('Check the settings for motor %s. Nothing saved.' % motor) from None
            for key, value in after.items():
                if value != before.get(key):
                    raise SystemExit('Measurement review expired. Check %s on motor %s. Nothing saved.'
                                     % (key, motor))
        if self.record['kind'] == 'extruder':
            ExtruderSave(self.result).check(settings)

    def check_result(self):
        if measurement_result(self.record) != self.result:
            raise SystemExit(EXPIRED)

    def consume(self):
        self.check_result()
        consume_record(self.record, EXPIRED)


def save_measurement(mk, args, loaded: dict) -> int:
    """Use only the displayed result, never a fallback to a motor's latest Tune."""
    from . import analyze
    from .cli import command_line
    record = dataset.load_json(path())
    if (not isinstance(record, dict) or record.get('kind') not in ('current', 'extruder')
            or not args.review or record.get('id') != args.review
            or not args.motor or args.motor != record.get('motors')
            or not isinstance(record.get('settings'), dict) or not record.get('lines')):
        raise SystemExit(EXPIRED)
    result = measurement_result(record)
    if (not result or args.review != measurement_id(record, result)
            or any(analyze.last_restore(m) > record['measured_at'] / 1e9 for m in record['settings'])):
        raise SystemExit(EXPIRED)
    if any(getattr(args, key, None) is not None for key in tmc.Hearing().manifest_fields()):
        raise SystemExit('Use the reviewed CHOPPER_SAVE command without hearing overrides. Nothing saved.')

    checked = MeasurementSave(record, result)
    checked.check(loaded)
    checked.check(analyze.restart_settings(mk))
    lines = list(record['lines'])
    if record['kind'] == 'extruder':
        reason = analyze.inaudible_refusal(result, tmc.Hearing.of(recorded=result))
        if reason:
            raise SystemExit(reason)
        combo = tmc.Chopper(**result['fields'])
        lines.append(analyze.save_line('motor E', combo, 'the reviewed CHOPPER_EXTRUDER run',
                                       args.dry_run, command_line('extruder')))
        writes = [('tmc%s extruder' % result['driver'], analyze.register_options(result['fields']))]
    else:
        currents, retune = [], ''
        for motor in args.motor:
            drive = record['settings'][motor]
            amps = result[motor]['recommended']
            if not 0 < result[motor]['threshold'] <= amps < drive['run_current']:
                raise SystemExit(EXPIRED)
            axis = analyze.MOTOR_AXES[motor]
            currents.append((drive['driver'], 'stepper_' + axis, amps))
            if not drive['autotune']:
                retune += axis
        if retune:
            lines.append('After saving the new current, tune again with ' + command_line('tune', axis=retune))
    if args.dry_run:
        if record['kind'] == 'current':
            writes = analyze.current_writes(currents)
        analyze.preview_edits(mk, writes, checked)
        analyze.tell(mk, lines + ['DRY_RUN=1: nothing written, Klipper keeps running'])
    elif record['kind'] == 'current':
        analyze.run_save_currents(mk, currents, lines, checked)
    else:
        analyze._persist(mk, writes, 'the extruder registers', lines, checked)
    return 0
