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
from .collect import refuse_if_printing

PREVIEW = 'CHOPPER_RESTORE ALL=1'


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
    """Include the rail's other motors and their files, even if a save touched only one."""
    return {name: sorted(re.findall(r'^\[((?:tmc\w+ )?(?:stepper_[xy]\d*|extruder))\]',
                                    text, re.MULTILINE))
            for name, text in files.items()}


def checksum(record):
    # Relocating legacy .bak files changes the separate digest of the copies.
    data = {k: v for k, v in record.items() if k not in ('checksum', 'copies')}
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def validate(record):
    if set(record) == {'copies', 'time', 'sections'}:
        return  # A single save from before the journal.
    if (record['checksum'] != checksum(record)
            or record['status'] not in ('open', 'restoring', 'closed')
            or not isinstance(record['history'], list)):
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
        return {key: record[key] for key in ('time', 'sections', 'layout')}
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
    for name, text in backups.items():
        if copies.get(name) != text:
            uploads[name] = text
    return journal, uploads, copies


def conflict(section, option):
    raise SystemExit('[%s] %s changed outside the recorded saves. Compare the config with '
                     'the backups before restoring. No files changed.' % (section, option))


def changes(record, copies, files):
    """For each option keep the first original and the last write. BACKUP or an
    interrupted upload can also leave the value just before that last write."""
    steps = record.get('history', []) + [step(record, copies)]
    current = layout(files)
    first, last, saved_at = {}, {}, {}
    conflicts = set()
    for item in steps:
        if ('layout' in item and item['layout'] != current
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
        if back or config.last_restore(config.section_motor(section)) < saved_at[section]:
            rolled.append(section)
    if edits:
        for name in edits:
            config.require_valid_target_names(name)
        config.require_valid_target_names(config.LAST_SAVE)
        merged = dict(files, **edits)
        config.verify_edited_settings(files, merged, expected)
    return edits, lines, rolled


def restore_all(mk, token):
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
    edits, lines, sections = changes(record, copies, files)
    restarting = bool(edits) or record.get('status') == 'restoring'
    if not edits:
        lines.append('All recorded lines are already back to their original values.')
    lines.append('Klipper will restart once.' if restarting else 'Close this series without restarting.')
    code = review.review_id(lines, [record, config.copies_digest(files)])
    plan = dict(lines=lines, id=code)
    if token is None:
        dataset.save_json(preview_path(), plan)
        if dataset.load_json(preview_path()) != plan:
            raise SystemExit('Cannot store the preview. Check space and permissions in %s.'
                             % dataset.RESULTS_HOME)
        notify(mk, lines + ['To confirm, run %s REVIEW=%s' % (PREVIEW, code), 'Undo all ready'],
               'Undo all ready')
        return 0
    stale = 'This preview is out of date. Run %s again.' % PREVIEW
    if token != code:
        raise SystemExit(stale)
    refuse_if_printing(mk, 'not touching the config')
    review.consume_record(plan, stale, preview_path())
    if sections:
        review.invalidate()
    if 'history' not in record:
        record.update(history=[], layout=layout(files))
    if edits:
        write_record(mk, record, 'restoring')
        config.upload_edits(mk, files, edits)
    if sections:
        config._record_restore(sections)
    write_record(mk, record, 'closed')
    print('Closed the series. Restored files: %s' % (', '.join(edits) or 'none'))
    if restarting:
        print('Restarting Klipper.')
        mk.gcode('RESTART')
    else:
        notify(mk, ['Closed the series. Klipper keeps running.'], 'Series closed')
    return 0
