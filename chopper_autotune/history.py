"""Preview and undo the current series of saves, one option at a time."""
from __future__ import annotations

import hashlib
import json
import os
import re
import time
from datetime import datetime

from . import analyze as config
from . import dataset, review
from .cli import command_line
from .collect import PrinterBusy, refuse_if_printing

PREVIEW = 'CHOPPER_RESTORE ALL=1'
PREVIEW_CURRENT = 'CHOPPER_RESTORE CURRENT=1'
GUARD_CFG_NAME = 'chopper-autotune/chopper_autotune_guard.cfg'
_CLASSIC_LAYOUT_ENTRY_RE = re.compile(r'^(?:tmc\w+ )?(?:stepper_[xy]\d*|extruder)$')
_LAYOUT_SECTION_RE = re.compile(
    r'^\[('
    r'(?:tmc\w+ )?(?:stepper_[xy]\d*|extruder)'
    r'|(?:carriage|dual_carriage|extra_carriage)\s+[^\]#;\s]+'
    r'|stepper\s+[^\]#;\s]+'
    r'|tmc\w+\s+stepper\s+[^\]#;\s]+'
    r')\]\s*(?:[#;].*)?$',
    re.MULTILINE,
)


def _is_stock_guard_cfg(text: str) -> bool:
    active = [
        re.split(r'[#;]', line, maxsplit=1)[0].strip()
        for line in text.replace('\r\n', '\n').split('\n')
    ]
    return [line for line in active if line] == ['[chopper_autotune_guard]']


def _comparable_layouts(step_layout: dict, current_layout: dict, files: dict,
                        step_sections=()) -> 'tuple[dict, dict]':
    guard_text = files.get(GUARD_CFG_NAME)
    norm_step = step_layout
    if (guard_text is None or _is_stock_guard_cfg(guard_text)) and step_layout.get(GUARD_CFG_NAME) == []:
        norm_step = {k: v for k, v in step_layout.items() if k != GUARD_CFG_NAME}
    norm_cur = current_layout
    # A Phase-1 extruder save recorded before generic_cartesian layout tracking (or a
    # pre-Stage-4 classic save) only captured classic layout entries.
    if (((step_sections and all(str(s).lower().endswith(' extruder') for s in step_sections))
         or not config.files_are_generic_cartesian(files))
            and all(_CLASSIC_LAYOUT_ENTRY_RE.fullmatch(e)
                    for vals in norm_step.values() for e in vals)
            and any(not _CLASSIC_LAYOUT_ENTRY_RE.fullmatch(e)
                    for vals in norm_cur.values() for e in vals)):
        norm_cur = {
            name: [e for e in vals if _CLASSIC_LAYOUT_ENTRY_RE.fullmatch(e)]
            for name, vals in norm_cur.items()
        }
    return norm_step, norm_cur


def _clear_stale_plans(*, only_url: str | None = None):
    from . import groups
    for name in ('verify-plan.json', 'repeatability-plan.json', 'backup-preview.json'):
        target = dataset.RESULTS_HOME / name
        if only_url is not None and name in ('verify-plan.json', 'backup-preview.json'):
            saved = dataset.load_json(target)
            if isinstance(saved, dict):
                inner = saved.get('plan') if name == 'verify-plan.json' else saved
                if isinstance(inner, dict) and (
                    inner.get('kinematics') == 'generic_cartesian' or 'moonraker_url' in inner
                ):
                    rec_url = groups.normalize_moonraker_url(inner.get('moonraker_url'))
                    if rec_url != groups.normalize_moonraker_url(only_url):
                        continue
        try:
            target.unlink(missing_ok=True)
        except OSError as exc:
            raise SystemExit(
                'Cannot clear stale confirmation %s (%s). Free disk space or remove %s first.'
                % (target, exc.strerror or exc, target)
            ) from exc


def preview_path():
    return dataset.RESULTS_HOME / 'restore-preview.json'


def notify(mk, lines, message):
    config.tell(mk, lines)
    if not os.environ.get('CHOPPER_SYNC') and 'M117' in (mk.accepted_commands() or {'M117'}):
        mk.gcode('M117 ' + message)


def already_restored(mk, record):
    if record.get('status') != 'closed':
        return False
    notify(mk, ['The series has already been restored. Check the loaded settings if the '
                'restart was interrupted. Run RESTART while idle if needed.'], 'Already restored')
    return True


def layout(files):
    """Include the rail's other motors, carriages, and files, even if a save touched only one."""
    return {
        name: sorted(m.group(1) for m in _LAYOUT_SECTION_RE.finditer(text))
        for name, text in files.items()
        if not (name == GUARD_CFG_NAME and _is_stock_guard_cfg(text))
    }


def checksum(record):
    # Relocating legacy .bak files changes the separate digest of the copies.
    data = {k: v for k, v in record.items() if k not in ('checksum', 'copies')}
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def validate(record):
    if set(record) == {'copies', 'time', 'sections'}:
        return  # A single save from before the journal.
    if (record['checksum'] != checksum(record)
            or record['status'] not in ('open', 'restoring', 'closed')
            or not isinstance(record['history'], list)
            or ('bindings' in record and not isinstance(record['bindings'], dict))
            or any(
                not isinstance(item, dict)
                or ('bindings' in item and not isinstance(item['bindings'], dict))
                for item in record['history']
            )):
        raise ValueError


def write_record(mk, record, status):
    record['status'] = status
    record['checksum'] = checksum(record)
    mk.upload_config(config.LAST_SAVE, json.dumps(record, indent=1))


def ensure_finished(record):
    if record and record.get('status') == 'restoring':
        raise SystemExit('Undo all was interrupted. Run %s to check the remaining changes '
                         'before saving or restarting Klipper.' % PREVIEW)


def affected_rails(files, sections):
    # Legacy saves copied files with TMC sections. The main stepper can live
    # elsewhere. Also check for a new twin with no TMC section of its own.
    axes = {name.split()[-1].rstrip('0123456789') for name in sections}
    drivers, motors = [], set()
    for name, names in files.items():
        for section in names:
            motor = section.split()[-1]
            if motor.rstrip('0123456789') in axes:
                motors.add(motor)
                if section.startswith('tmc'):
                    drivers.append([name, section])
    return dict(drivers=sorted(drivers), motors=sorted(motors))


def step(record, copies):
    if 'layout' in record:
        out = {key: record[key] for key in ('time', 'sections', 'layout')}
        if 'bindings' in record:
            out['bindings'] = record['bindings']
        return out
    # Legacy records lack a layout. Check the affected rails against the verified copies.
    old = {config.backed_up(name): text for name, text in copies.items()}
    return dict(time=record['time'], sections=record['sections'],
                rails=affected_rails(layout(old), record['sections']))


def prepare_save(mk, files, sections, edited):
    copies = config.backup_copies(mk)
    previous = config.matching_record(mk, copies)
    ensure_finished(previous)
    earlier = []
    if previous and previous.get('status') != 'closed':
        earlier = previous.get('history', []) + [step(previous, copies)]
    # Keep the first full copy when the next save would replace it. BACKUP still
    # needs the latest copy for the interrupted-save check.
    uploads = {}
    if previous:
        listing = mk.list_config_files()
        for name in edited:
            archive = 'chopper-autotune/originals/' + name + '.bak'
            if config.backup_name(name) in copies and archive not in listing:
                uploads[archive] = copies[config.backup_name(name)]
    backups = {config.backup_name(name): files[name] for name in edited}
    journal = dict(time=time.time(), sections=sections, layout=layout(files), history=earlier,
                   copies=config.copies_digest({**copies, **backups}))
    bindings = config.generic_bindings_for_files(files)
    if bindings:
        journal['bindings'] = bindings
    for name, text in backups.items():
        if copies.get(name) != text:
            uploads[name] = text
    return journal, uploads, copies


def conflict(section, option):
    raise SystemExit('[%s] %s changed outside the recorded saves. Compare the config with '
                     'the backups before restoring. No files changed.' % (section, option))


def changes(record, copies, files, *, loaded=None, live_raw_cfg=(),
            moonraker_url: 'str | None' = None):
    """For each option keep the first original and the last write. BACKUP or an
    interrupted upload can also leave the value just before that last write."""
    steps = record.get('history', []) + [step(record, copies)]
    current = layout(files)
    first, last, saved_at = {}, {}, {}
    conflicts = set()
    for item in steps:
        norm_step, norm_cur = (
            _comparable_layouts(item['layout'], current, files, item.get('sections') or ())
            if 'layout' in item else ({}, current)
        )
        if ('layout' in item and norm_step != norm_cur
                or 'rails' in item and item['rails'] != affected_rails(current, item['sections'])):
            raise SystemExit('Config files or motor sections changed since the save. Check %s '
                             'before restoring. No files changed.'
                             % ', '.join(sorted({s for row in steps for s in row['sections']})))
        for section, options in item['sections'].items():
            saved_at[section] = item['time']
            original = first.setdefault(section, {})
            latest = last.setdefault(section, {})
            for option, entry in options.items():
                before = entry['before']
                original.setdefault(option, before)
                values = config.option_values(before)
                if (option in latest and values not in latest[option]
                        and values != config.option_values(original[option])):
                    conflicts.add((section, option))
                latest[option] = (values, [entry['saved']])
    config.verify_generic_restore_bindings(
        files, steps, loaded=loaded, live_raw_cfg=live_raw_cfg
    )

    lines = ['Undo saves since %s' % datetime.fromtimestamp(steps[0]['time']).strftime('%Y-%m-%d %H:%M')]
    edits, rolled, expected = {}, [], {}
    for section, options in first.items():
        name = config.section_file(files, section)
        if name is None:
            conflict(section, 'section')
        now = config.option_lines(files[name], section, options)
        back = {}
        for option, before in options.items():
            values = config.option_values(now[option])
            if values == config.option_values(before):
                continue
            if (section, option) in conflicts or values not in last[section][option]:
                conflict(section, option)
            back[option] = before
        if back:
            expected.setdefault(section, {}).update({
                option: (vals[-1] if vals else None)
                for option, before in back.items()
                for vals in (config.option_values(before),)
            })
            edits[name] = config.replaced_options(edits.get(name, files[name]), section, back)
            lines.append(config.rollback_text(name, section, back))
        # A previous BACKUP may already have returned this motor. Keep newer measurements.
        if back or config.last_restore(
                config.section_motor(section), moonraker_url=moonraker_url
        ) < saved_at[section]:
            rolled.append(section)
    if edits:
        for name in edits:
            config.require_valid_target_names(name)
        config.require_valid_target_names(config.LAST_SAVE)
        merged = dict(files, **edits)
        config.verify_edited_settings(files, merged, expected)
    return edits, lines, rolled


def restore_all(mk, token, *, selected_url: 'str | None' = None):
    from . import groups
    norm_url = groups.normalize_moonraker_url(selected_url)
    url_kw = {'url': norm_url} if norm_url != groups.DEFAULT_MOONRAKER_URL else {}
    preview_cmd = command_line('restore', all=True, **url_kw) if url_kw else PREVIEW
    if token is None:
        preview_path().unlink(missing_ok=True)
    moves, _, _ = config.old_copies(mk)
    record, copies, record_moves = config.resolve_record_and_copies(mk, moves)
    if record_moves:
        raise SystemExit('Old copies are still beside the config files. Check them before using Undo all.')
    if not record:
        raise SystemExit('No recorded saves in %s. Undo all needs the saved lines.' % config.LAST_SAVE)
    if already_restored(mk, record):
        return 0
    files = config.active_config_files(mk)
    live_raw_cfg, live_loaded = config.live_config_and_settings(mk)
    edits, lines, sections = changes(
        record, copies, files, loaded=live_loaded, live_raw_cfg=live_raw_cfg,
        moonraker_url=norm_url,
    )
    restarting = bool(edits) or record.get('status') == 'restoring'
    if not edits:
        lines.append('All recorded lines are already back to their original values.')
    lines.append('Klipper will restart once.' if restarting else 'Close this series without restarting.')
    extra_bind = [norm_url] if url_kw else []
    code = review.review_id(lines, [record, config.copies_digest(files), *extra_bind])
    plan = dict(lines=lines, id=code)
    if url_kw:
        plan['moonraker_url'] = norm_url
    if token is None:
        dataset.save_json(preview_path(), plan)
        if dataset.load_json(preview_path()) != plan:
            raise SystemExit('Cannot store the preview. Check space and permissions in %s.'
                             % dataset.RESULTS_HOME)
        confirm_cmd = (
            command_line('restore', all=True, review=code, **url_kw)
            if url_kw else '%s REVIEW=%s' % (PREVIEW, code)
        )
        notify(mk, lines + ['To confirm, run ' + confirm_cmd, 'Undo all ready'],
               'Undo all ready')
        return 0
    stale = 'This preview is out of date. Run %s again.' % preview_cmd
    if token != code:
        raise SystemExit(stale)
    refuse_if_printing(mk, 'not touching the config')
    review.consume_record(plan, stale, preview_path())
    from . import summary
    try:
        if sections:
            is_gen_restore = config.files_are_generic_cartesian(files)
            only_u = norm_url if is_gen_restore else None
            review.invalidate(only_url=only_u)
            _clear_stale_plans(only_url=only_u)
        if 'history' not in record:
            record.update(history=[], layout=layout(files))
            bindings = config.generic_bindings_for_files(files)
            if bindings:
                record['bindings'] = bindings
        if edits:
            config.verify_all_active_files_match(mk, files)
            write_record(mk, record, 'restoring')
            config.upload_edits(mk, files, edits, check_active_tree=True)
        if sections:
            if config.files_are_generic_cartesian(files):
                config._record_restore(sections, files=files, moonraker_url=norm_url)
            else:
                config._record_restore(sections, files=files)
        config.verify_all_active_files_match(mk, dict(files, **edits))
        write_record(mk, record, 'closed')
        print('Closed the series. Restored files: %s' % (', '.join(edits) or 'none'))
        if restarting:
            print('Restarting Klipper.')
            mk.gcode('RESTART')
        else:
            notify(mk, ['Closed the series. Klipper keeps running.'], 'Series closed')
    except BaseException:
        summary.invalidate_safely()
        raise
    if restarting:
        summary.refresh_safely(summary.post_write_settings(dict(files, **edits)),
                               settings_source='post_write')
    else:
        summary.refresh_safely(None, settings_source='no_restart', only_if_home_exists=True)
    return 0


def _retune_axes_for(files: dict, motors: str) -> str:
    settings = config.file_settings(list(files), files.__getitem__)
    axes = ''
    for motor in ('A', 'B'):
        if motor not in motors:
            continue
        axis = config.MOTOR_AXES[motor]
        if ('autotune_tmc stepper_' + axis) not in settings:
            axes += axis
    return axes


def current_changes(record, copies, files, *, loaded=None, live_raw_cfg=()):
    """Locate the latest run_current save in the open series and restore only run_current."""
    steps = record.get('history', []) + [step(record, copies)]
    current = layout(files)
    all_sections = sorted({s for row in steps for s in row['sections']})
    target = None
    for item in steps:
        norm_step, norm_cur = (
            _comparable_layouts(item['layout'], current, files, item.get('sections') or ())
            if 'layout' in item else ({}, current)
        )
        if ('layout' in item and norm_step != norm_cur
                or 'rails' in item and item['rails'] != affected_rails(current, item['sections'])):
            raise SystemExit('Config files or motor sections changed since the save. Check %s '
                             'before restoring. No files changed.' % ', '.join(all_sections))
        sections = item.get('sections')
        if not isinstance(sections, dict) or not sections:
            raise SystemExit('%s is invalid. Check the record and the copies '
                             'before editing the config or restarting Klipper.' % config.LAST_SAVE)
        if any(isinstance(opts, dict) and 'run_current' in opts for opts in sections.values()):
            target = item
    config.verify_generic_restore_bindings(
        files, steps, loaded=loaded, live_raw_cfg=live_raw_cfg
    )
    if target is None:
        raise SystemExit('No saved run_current change in %s. Restore current needs a saved '
                         'CHOPPER_CURRENT run.' % config.LAST_SAVE)
    try:
        saved_at = float(target['time'])
        when = datetime.fromtimestamp(saved_at).strftime('%Y-%m-%d %H:%M')
    except (KeyError, TypeError, ValueError, OverflowError, OSError):
        raise SystemExit('%s is invalid. Check the record and the copies '
                         'before editing the config or restarting Klipper.'
                         % config.LAST_SAVE) from None

    current_entries = []
    for section, options in target['sections'].items():
        if not config.TMC_SECTION_RE.fullmatch('[%s]' % section) or not isinstance(options, dict):
            raise SystemExit('%s is invalid. Check the record and the copies '
                             'before editing the config or restarting Klipper.' % config.LAST_SAVE)
        if 'run_current' not in options:
            continue
        entry = options['run_current']
        before = entry.get('before') if isinstance(entry, dict) else None
        saved = entry.get('saved') if isinstance(entry, dict) else None
        before_vals = config.option_values(before) if isinstance(before, list) else []
        if (not isinstance(before, list) or not all(isinstance(s, str) for s in before)
                or not before_vals or config._parse_positive_amps(before_vals[-1]) is None
                or not isinstance(saved, str) or config._parse_positive_amps(saved) is None):
            raise SystemExit('%s is invalid. Check the record and the copies '
                             'before editing the config or restarting Klipper.' % config.LAST_SAVE)
        current_entries.append((section, entry, before, before_vals, saved))

    motors = ''.join(m for m in 'ABE'
                     if m in {config.section_motor(sec) for sec, *_ in current_entries})
    lines = ['Restore run_current from save on %s (motor%s %s):'
             % (when, 's' if len(motors) > 1 else '', ', '.join(motors))]
    edits, step_sections, expected = {}, [], {}
    for section, entry, before, before_vals, saved in current_entries:
        name = config.section_file(files, section)
        if name is None:
            conflict(section, 'section')
        now = config.option_lines(files[name], section, {'run_current': entry})
        values = config.option_values(now['run_current'])
        motor = config.section_motor(section)
        step_sections.append(section)
        if values == before_vals:
            lines.append('%s [%s] motor %s: run_current already %s A (unchanged)'
                         % (name, section, motor, before_vals[-1]))
            continue
        if values != [saved]:
            conflict(section, 'run_current')
        back = {'run_current': before}
        expected.setdefault(section, {})['run_current'] = before_vals[-1]
        edits[name] = config.replaced_options(edits.get(name, files[name]), section, back)
        lines.append('%s [%s] motor %s: run_current %s A -> %s A'
                     % (name, section, motor, values[-1], before_vals[-1]))

    if edits:
        for name in edits:
            config.require_valid_target_names(name)
        config.require_valid_target_names(config.LAST_SAVE)
        merged = dict(files, **edits)
        config.verify_edited_settings(files, merged, expected)
        lines.append('Later driver_* chopper registers stay as saved.')
        lines.append('Confirming will edit %s and run RESTART.' % ', '.join(edits))
        lines.append('Restoring the previous run_current only puts back the old config value; '
                     'it does not prove suitability for printing.')
        retune_axes = _retune_axes_for(files, motors)
        if retune_axes:
            lines.append('After Klipper restarts, repeat Tune on the restored current '
                         '(without SAVE=1, moves immediately): '
                         + command_line('tune', axis=retune_axes))
        else:
            lines.append('After Klipper restarts, check a test print on the restored current.')
    return edits, lines, step_sections


def _upload_current_edits(mk, originals: dict, edits: dict) -> list[str]:
    """Re-verify each file and check idle status immediately before every upload."""
    written: list[str] = []
    targets = list(edits)
    for name, edited in edits.items():
        try:
            expected_now = dict(originals, **{n: edits[n] for n in written})
            config.verify_all_active_files_match(mk, expected_now)
            if mk.download_config(name, missing_ok=True) != originals[name]:
                raise SystemExit('%s changed during the operation. Check the files and the journal '
                                 'before retrying or restarting Klipper.' % name)
            if written:
                remaining = [n for n in targets if n not in written]
                busy_action = (
                    'not uploading remaining files (%s) and not restarting Klipper. '
                    'Updated config files: %s. Wait until idle, then run %s to finish '
                    'the remaining files and RESTART'
                    % (', '.join(remaining), ', '.join(written), PREVIEW_CURRENT)
                )
            else:
                busy_action = (
                    'not touching the config and not restarting Klipper. '
                    'Wait until idle, then run %s again' % PREVIEW_CURRENT
                )
            refuse_if_printing(mk, busy_action)
            mk.upload_config(name, edited)
        except PrinterBusy:
            raise
        except (config.MoonrakerError, SystemExit) as error:
            raise type(error)('%s Confirmed config uploads: %s. Check %s before restarting Klipper.'
                              % (error, ', '.join(written) or 'none', name)) from error
        written.append(name)
    config.verify_all_active_files_match(mk, dict(originals, **edits))
    return written


def restore_current(mk, token, *, selected_url: 'str | None' = None):
    from . import groups
    norm_url = groups.normalize_moonraker_url(selected_url)
    url_kw = {'url': norm_url} if norm_url != groups.DEFAULT_MOONRAKER_URL else {}
    preview_cmd = command_line('restore', current=True, **url_kw) if url_kw else PREVIEW_CURRENT
    if token is None:
        try:
            preview_path().unlink(missing_ok=True)
        except OSError:
            pass
    moves, _, _ = config.old_copies(mk)
    record, copies, record_moves = config.resolve_record_and_copies(mk, moves)
    if record_moves:
        raise SystemExit('Old copies are still beside the config files. Check them before '
                         'using Restore current.')
    if not record:
        raise SystemExit('No recorded saves in %s. Restore current needs a saved '
                         'CHOPPER_CURRENT run.' % config.LAST_SAVE)
    ensure_finished(record)
    if already_restored(mk, record):
        return 0
    files = config.active_config_files(mk)
    live_raw_cfg, live_loaded = config.live_config_and_settings(mk)
    edits, lines, step_sections = current_changes(
        record, copies, files, loaded=live_loaded, live_raw_cfg=live_raw_cfg
    )
    stale = 'This preview is out of date. Run %s again.' % preview_cmd
    if not edits:
        if token is not None:
            raise SystemExit(stale)
        notify(mk, lines + ['run_current from this save is already back to its previous value '
                            'in the config files. Check the loaded settings if the restart was '
                            'interrupted. Run RESTART while idle if needed.'],
               'Current already back')
        return 0

    extra_bind = [norm_url] if url_kw else []
    code = review.review_id(['current', *lines], [record, config.copies_digest(files), *extra_bind])
    plan = dict(mode='current', lines=lines, id=code)
    if url_kw:
        plan['moonraker_url'] = norm_url
    if token is None:
        try:
            dataset.save_json(preview_path(), plan)
            stored = dataset.load_json(preview_path()) == plan
        except OSError as exc:
            raise SystemExit(
                'Cannot store the preview in %s (%s). No config files changed. '
                'Free disk space and run %s again.'
                % (dataset.RESULTS_HOME, exc.strerror or exc, preview_cmd)
            ) from None
        if not stored:
            raise SystemExit('Cannot store the preview. Check space and permissions in %s.'
                             % dataset.RESULTS_HOME)
        confirm_cmd = (
            command_line('restore', current=True, review=code, **url_kw)
            if url_kw else '%s REVIEW=%s' % (PREVIEW_CURRENT, code)
        )
        notify(mk, lines + ['To confirm, run ' + confirm_cmd,
                            'Restore current ready'],
               'Restore current ready')
        return 0
    if token != code:
        raise SystemExit(stale)
    refuse_if_printing(mk, 'not touching the config')
    try:
        review.consume_record(plan, stale, preview_path())
    except OSError as exc:
        raise SystemExit(
            'Cannot update local rollback state in %s (%s). No config files changed and '
            'Klipper keeps running. Free disk space and run %s again.'
            % (dataset.RESULTS_HOME, exc.strerror or exc, PREVIEW_CURRENT)
        ) from None
    from . import summary
    try:
        try:
            review.invalidate()
            _clear_stale_plans()
            config._record_restore(step_sections)
        except OSError as exc:
            raise SystemExit(
                'Cannot update local rollback state in %s (%s). No config files changed and '
                'Klipper keeps running. Free disk space and run %s again.'
                % (dataset.RESULTS_HOME, exc.strerror or exc, preview_cmd)
            ) from None
        config.tell(mk, ['Restoring run_current from the latest current save:'] + lines)
        written = _upload_current_edits(mk, files, edits)
        recorded_error = None
        try:
            config._record_restore(step_sections)
        except OSError as exc:
            recorded_error = exc

        refuse_if_printing(
            mk,
            'not restarting Klipper during a print. Updated config files: %s. '
            'Wait until the print finishes and the printer is idle, then run RESTART '
            '(or run %s while idle to verify)' % (', '.join(written), PREVIEW_CURRENT),
        )
        if recorded_error is not None:
            raise SystemExit(
                'Updated config files (%s), and Klipper was not restarted because local rollback '
                'state could not be written in %s (%s). Free disk space, check the loaded settings '
                'and run RESTART while idle (or run %s while idle to verify).'
                % (', '.join(written), dataset.RESULTS_HOME,
                   recorded_error.strerror or recorded_error, PREVIEW_CURRENT)
            )
        try:
            print('Restored run_current in: %s. Restarting Klipper.' % ', '.join(written))
        except OSError:
            pass
        mk.gcode('RESTART')
    except BaseException:
        summary.invalidate_safely()
        raise
    summary.refresh_safely(summary.post_write_settings(dict(files, **edits)),
                           settings_source='post_write')
    return 0
