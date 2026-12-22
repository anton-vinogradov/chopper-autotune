"""Analysis phase: aggregate a dataset, rank configs, report, optionally apply the winner.

Works offline on a collected dataset; the printer is only needed for --apply.
"""
from __future__ import annotations

import configparser
import copy
import fnmatch
import functools
import hashlib
import json
import os
import posixpath
import re
import statistics
import time
import zlib
from collections import defaultdict
from datetime import datetime
from pathlib import Path

from . import parameters, review, tmc, verify_save
from .dataset import (NON_TUNING_MODES, Dataset, RESULTS_HOME, load_json, measured_steppers,
                      move_combo, save_json, valid_magnitude, valid_move, validation_incomplete,
                      write_json, written)
from .moonraker import Moonraker, MoonrakerError, UploadNotSent

DEMO_ADVICE = ('DEMO measurements are for inspection only. Use CHOPPER_TUNE '
               'to select registers before applying or saving them.')


def dataset_bases() -> 'tuple[Path, ...]':
    """Where the runs keep their datasets: under printer_data, or ./datasets on a machine
    without it (collect.default_dataset_root)."""
    return RESULTS_HOME / 'datasets', Path('datasets')


def dataset_dirs(bases=None) -> 'list[Path]':
    """Oldest to newest by actual data write time, not by name: a custom-named dataset
    would otherwise lexicographically shadow newer timestamped ones forever."""
    candidates = []
    for base_index, base in enumerate(bases or dataset_bases()):
        if not base.is_dir():
            continue
        for path in base.iterdir():
            if (path / 'manifest.json').is_file() or (path / 'measurements.jsonl').is_file():
                candidates.append((path.is_symlink(), base_index, path.name, path))
    seen = set()
    found = []
    for _, _, _, path in sorted(candidates):
        resolved = path.resolve()
        if resolved not in seen:
            seen.add(resolved)
            found.append(path)
    return sorted(found, key=lambda path: (written(path), path.name))


def validation_advice(path: Path, manifest: dict) -> str:
    from .collect import motor_label
    if manifest.get('cleanup_complete') is False:
        return ('run %s incomplete. Check the log and restore the driver settings before '
                'homing or repeating the run' % path.name)
    return ('validation incomplete for run %s. Check the measurements and repeat CHOPPER_TUNE MOTOR=%s'
            % (path.name, motor_label(manifest['axis'])))


def require_winner_data(ds: Dataset, manifest: dict, *, recompute: bool = False):
    """A stored winner bypasses ranking. Check that the measurements still support it."""
    from .check_results import final_plan

    speeds = manifest.get('speeds')
    final = manifest.get('final_rounds') is not None
    if not final and (not speeds or 'iterations' not in manifest):
        return  # Older archives can lack a measurement plan.
    winner = manifest['winner']
    # Each forward stroke in ranking_moves already has a usable return stroke.
    pairs = {(move_combo(move), move['speed'], move['iteration'])
             for move in ds.ranking_moves(recompute=recompute) if move.get('direction') == 1}
    if final:
        try:
            sets, rounds = final_plan(manifest, tmc.DRIVERS[manifest['driver']], winner)
        except (KeyError, TypeError, ValueError):
            raise SystemExit('Invalid final plan. Check the dataset and repeat the run.') from None
        if any((combo, speed, i) not in pairs for combo in sets for speed in speeds for i in rounds):
            raise SystemExit('Final comparison incomplete. Check the measurements and repeat the run.')
    else:
        chosen = tmc.Chopper(**winner)
        measured = {speed for combo, speed, _ in pairs if combo == chosen}
        if not measured.issuperset(speeds):
            raise SystemExit('The recorded winner has no complete pair at one or more speeds. '
                             'Check the measurements and repeat the run.')


def motor_runs(axis: str, runs: 'list[Path] | None' = None):
    """The (path, manifest) of each tuning run of the motor on `axis` among runs (default:
    all of them), newest first. A run stopped before its first measurement is skipped,
    named in the log."""
    from .collect import motor_label
    for path in reversed(dataset_dirs() if runs is None else runs):
        manifest = Dataset(path).search_manifest()
        if not manifest or manifest['axis'] != axis:
            continue
        # A failed attempt must not silently select an older winner. A baseline alone
        # still means the search never started.
        include_failures = validation_incomplete(manifest)
        if not manifest.get('winner') and not any(
                r.get('kind') == 'move' and (r.get('status') == 'ok' or include_failures)
                for r in Dataset(path).records()):
            print('motor %s: skipping run %s: it has no measurements'
                  % (motor_label(axis), path.name))
            continue
        yield path, manifest


def latest_dataset(bases=None, axis: 'str | None' = None) -> str:
    """The run ANALYZE takes without DATASET=: the newest one, or with MOTOR= the newest
    run of that motor, as CHOPPER_SAVE takes it."""
    if axis:
        from .collect import motor_label
        for path, _ in motor_runs(axis, dataset_dirs(bases)):
            return str(path)
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('tune motor %s first: none of its tuning runs has measurements'
                         % motor_label(axis))
    for path in reversed(dataset_dirs(bases)):
        # scans and demos are not tuning results: analyzing (worse, SAVE-ing) a
        # two-combo demo dataset as "the latest run" would persist nonsense
        if Dataset(path).manifest().get('mode') not in NON_TUNING_MODES:
            return str(path)
    raise SystemExit('no chopper datasets found, pass the dataset directory explicitly')


def _recomputed_score(ds: Dataset, record: dict, manifest: dict, trim_fraction: float | None) -> dict:
    import numpy as np

    from .collect import MIN_STEADY_SAMPLES
    from .metrics import parse_accel_csv, transients, trim, vibration_score, window
    if 'raw' not in record:
        raise SystemExit('--recompute needs raw csv, dataset was collected with --no-raw')
    try:
        with ds.open_raw(record) as f:
            data = parse_accel_csv(f)
        if not np.isfinite(data).all():
            raise ValueError('invalid accelerometer reading')
        fraction = manifest.get('trim', 0.25) if trim_fraction is None else trim_fraction
        if not 0 <= fraction < 0.5:
            raise ValueError('TRIM must be at least 0 and below 0.5')
        if 'steady' in record:
            low, high = record['steady']
            if trim_fraction is not None and trim_fraction != manifest.get('trim'):
                # The recorded bounds are symmetric around the middle of the cruise.
                # Ramps in the raw capture must never enter a new steady window.
                duration = manifest.get('measure_time')
                original = manifest.get('trim')
                if original is not None and 0 <= original < 0.5:
                    if duration is None:
                        duration = (high - low) / (1 - 2 * original)
                    elif abs(duration * (1 - 2 * original) - (high - low)) > 0.000002:
                        raise ValueError('inconsistent original cruise. Omit TRIM')
                if (not duration or not np.isfinite(duration) or duration <= 0 or low >= high
                        or high - low > duration + 0.000002):
                    raise ValueError('cannot recover the original cruise. Omit TRIM')
                middle = (low + high) / 2
                half = duration * (0.5 - fraction)
                low, high = round(middle - half, 6), round(middle + half, 6)
            steady = window(data, low, high)
            if 0 < len(steady) < MIN_STEADY_SAMPLES:
                raise ValueError('only %d samples in the steady window. Reduce TRIM' % len(steady))
        elif record.get('source', manifest.get('capture')) == 'stream':
            raise ValueError('missing steady window for a streamed move')
        else:
            steady = trim(data, fraction)
        if not len(steady):
            raise ValueError('empty steady window')
        score = vibration_score(steady, 0.0)
        if not valid_magnitude(score['median_magnitude']):
            raise ValueError('invalid magnitude')
        score.update(transients(data))
        return score
    except (TypeError, ValueError, EOFError, OSError, zlib.error) as error:
        raise SystemExit('Cannot recompute %s (%s). Check the raw capture and trim setting.'
                         % (record.get('id', record['raw']), error)) from None


def aggregate(ds: Dataset, recompute: bool, trim_fraction: float | None) -> 'list[dict]':
    groups = defaultdict(list)
    clicks = defaultdict(int)
    manifest = ds.manifest() if recompute else {}
    for record in ds.ranking_moves(recompute=recompute):
        score = (_recomputed_score(ds, record, manifest, trim_fraction) if recompute
                 else record['score'])
        key = (record['tbl'], record['toff'], record['hstrt'], record['hend'], record.get('tpfd'))
        groups[key].append(score['median_magnitude'])
        clicks[key] += score.get('clicks', 0)
    # mean across moves, not median: the fwd/rev (and iteration) difference is real
    # signal — a config that is quiet one way and loud the other should not win on
    # its lucky direction. Per-move sample noise is already tamed by the inner median.
    return [{
        'chopper': tmc.Chopper(*key),
        'magnitude': statistics.mean(values),
        'spread': max(values) - min(values),
        'n': len(values),
        'clicks': clicks[key],
    } for key, values in groups.items()]


def rank(aggregates: 'list[dict]', driver: tmc.Driver, hearing: tmc.Hearing,
         space: 'tmc.Space | None' = None) -> 'list[dict]':
    """Best first. Combos this driver's config cannot hold (a TMC2660 hysteresis sum
    measured before the limit existed), the audible ones the hearing skips and the ones
    outside the run's ranges (a resumed dataset measured under others) are left out:
    nothing may recommend them."""
    from .search import penalized_score
    aggregates = [a for a in aggregates if tmc.validate(a['chopper'], driver) is None
                  and not hearing.skips(a['chopper'], driver)
                  and not (space and space.outside(a['chopper']))]
    for a in aggregates:
        a['chopper_freq_hz'] = tmc.chopper_freq_hz(a['chopper'], driver)
        a['audible'] = hearing.audible(a['chopper'], driver)
        a['score'] = penalized_score(a['chopper'], [a['magnitude']], driver, hearing,
                                     a.get('clicks', 0) / a['n'])
    aggregates.sort(key=lambda a: (a['score'], a['chopper'].sort_key()))
    return aggregates


def print_table(ranked: 'list[dict]', top: int, recommended: 'dict | None' = None):
    """The top rows, and the recommended one at its own rank when it is below them."""
    # rank flush left: Klipper's console strips the leading spaces of every line
    print('%-4s %4s %5s %6s %5s %5s %10s %8s %3s %6s %8s %s'
          % ('rank', 'tbl', 'toff', 'hstrt', 'hend', 'tpfd', 'magnitude', 'spread', 'n',
             'clicks', 'f_chop', ''))
    rows = list(enumerate(ranked[:top], 1))
    if recommended is not None and recommended not in ranked[:top]:
        rows.append((ranked.index(recommended) + 1, recommended))
    for position, a in rows:
        c = a['chopper']
        print('%-4d %4d %5d %6d %5d %5s %10.1f %8.1f %3d %6d %5.1fkHz %s'
              % (position, c.tbl, c.toff, c.hstrt, c.hend,
                 c.tpfd if c.tpfd is not None else '-',
                 a['magnitude'], a['spread'], a['n'], a.get('clicks', 0),
                 a['chopper_freq_hz'] / 1000, 'audible!' if a['audible'] else ''))


def print_selection(ranked: 'list[dict]', selected: dict):
    print('\nSelected rank %d (n=%d). Rank 1 has n=%d. '
          'The n column counts moves, including repeats.'
          % (ranked.index(selected) + 1, selected['n'], ranked[0]['n']))


def tbl_toff_matrix(ranked: 'list[dict]', driver: tmc.Driver, hearing: tmc.Hearing):
    """Median magnitude per (tbl, toff) cell, with the analytic chopper frequency."""
    tbls = sorted({a['chopper'].tbl for a in ranked})
    toffs = sorted({a['chopper'].toff for a in ranked})
    groups = defaultdict(list)
    for a in ranked:
        groups[(a['chopper'].tbl, a['chopper'].toff)].append(a['magnitude'])
    z, text = [], []
    for tbl in tbls:
        z_row, text_row = [], []
        for toff in toffs:
            values = groups.get((tbl, toff))
            z_row.append(statistics.median(values) if values else None)
            audible = hearing.audible(tmc.Chopper(tbl, toff, 0, 0), driver)
            text_row.append('%.0f%s' % (z_row[-1], '!' if audible else '') if values else '')
        z.append(z_row)
        text.append(text_row)
    return tbls, toffs, z, text


def hyst_matrix(ranked: 'list[dict]', tbl: int, toff: int):
    """Magnitude per (hstrt, hend) cell for a fixed tbl/toff."""
    cells = defaultdict(list)
    for a in ranked:
        if a['chopper'].tbl == tbl and a['chopper'].toff == toff:
            cells[(a['chopper'].hstrt, a['chopper'].hend)].append(a['magnitude'])
    hstrts = sorted({k[0] for k in cells})
    hends = sorted({k[1] for k in cells})
    z = [[statistics.median(cells[(hs, he)]) if (hs, he) in cells else None for he in hends]
         for hs in hstrts]
    return hstrts, hends, z


def _registers(combo):
    return '/'.join(map(str, combo.fields().values()))


def _report_summary(manifest, selected, ranked):
    from .collect import motor_label

    combo = selected['chopper']
    speeds = manifest.get('speeds') or []
    comparison = manifest.get('tune_comparison') or {}
    original = comparison.get('current')
    order = 'TBL / TOFF / HSTRT / HEND' + (' / TPFD' if combo.tpfd is not None else '')
    info = []
    if manifest.get('axis'):
        info.append('Motor ' + motor_label(manifest['axis']))
    if speeds:
        info.append(', '.join(map(str, speeds)) + ' mm/s')
    if original:
        info.append('Original ' + _registers(tmc.Chopper(**original)))
    lines = [' · '.join(info + [order])]
    prefix = 'Selected'
    if manifest.get('autotune'):
        prefix = 'Measured'
        lines.append('Do not save this result. klipper_tmc_autotune controls the driver.')
    elif 'current' in comparison and not original:
        prefix = 'Measured'
        lines.append('No comparison with your registers. Keep your settings.')
    elif combo.fields() != manifest.get('winner'):
        prefix = 'First by score'
        lines.append('Analyze excluded the recorded winner. Check this replacement separately.'
                     if manifest.get('winner') else 'This run has no recorded final selection.')
    elif manifest.get('kept') or original == combo.fields():
        prefix = 'Kept'
        lines.append('The run kept your original registers.')
    else:
        if comparison.get('directions'):
            change = review.vibration(comparison['selected'], comparison['yours'])
            lines.append('Final vibration vs original %s. Mean change forward %+.1f%%, reverse %+.1f%%.'
                         % (change, *comparison['directions']))
            if review.autosave_reason(comparison):
                lines.append('Keep your settings. Check the individual rounds before changing them.')
        else:
            lines.append('No separate comparison by direction in the Tune summary.')
        context = manifest.get('verification') or {}
        other = [str(p['speed']) for p in context.get('checkpoints', []) if p['speed'] not in speeds]
        if context.get('incomplete'):
            lines.append('The scan is incomplete. Check the log and repeat Tune.')
        elif other:
            lines.append('Tune did not compare registers at %s mm/s. Check Verify results for '
                         'these speeds before saving.' % ', '.join(other))
        elif context:
            lines.append('Check any later Verify results before saving.')

    if selected not in ranked:
        lines.append('The recorded choice falls outside this ranking. Check the search ranges.')
    elif selected != ranked[0]:
        lines.append('Rank %d has %d moves. Rank 1 has %d. The ranking includes search moves '
                     'and repeats. The run recorded its final choice separately.'
                     % (ranked.index(selected) + 1, selected['n'], ranked[0]['n']))
    return prefix + ' ' + _registers(combo), lines


def write_report(ranked: 'list[dict]', driver: tmc.Driver, hearing: tmc.Hearing, title: str,
                 path: str, top: int = 30, *, selected=None, summary=('Measurements only', ())):
    import plotly.graph_objects as go
    from .html_report import write_page
    heat = dict(colorscale=['#7bcec3', '#fff4d8', '#e07860'], colorbar=dict(thickness=10))
    figures = []

    tbls, toffs, z, text = tbl_toff_matrix(ranked, driver, hearing)
    # More than eight columns leave too little room for numbers on a phone.
    dense = len(toffs) > 8
    if dense:
        text = [['!' if label.endswith('!') else '' for label in row] for row in text]
    fig = go.Figure(go.Heatmap(x=toffs, y=tbls, z=z, text=text, texttemplate='%{text}',
                               textfont_size=10, showscale=dense, **heat))
    fig.update_layout(xaxis=dict(title='TOFF', type='category', dtick=1),
                      yaxis=dict(title='TBL', type='category', dtick=1), height=290)
    figures.append(('chopper frequency landscape',
                    'Median vibration by TBL and TOFF. Lower is better. '
                    'An exclamation mark flags a possible whine.', fig))

    best = (selected or ranked[0])['chopper']
    hstrts, hends, z = hyst_matrix(ranked, best.tbl, best.toff)
    if len(hstrts) > 1 or len(hends) > 1:
        fig = go.Figure(go.Heatmap(x=hends, y=hstrts, z=z, **heat))
        fig.update_layout(xaxis=dict(title='HEND', type='category'),
                          yaxis=dict(title='HSTRT', type='category'), height=340)
        figures.append(('hysteresis landscape at TBL %d and TOFF %d' % (best.tbl, best.toff),
                        'Median vibration at each measured combination. Blank cells have no data.', fig))

    leaders = ranked[:top][::-1]
    extra = selected and selected not in leaders and selected in ranked
    if extra:
        leaders.insert(0, selected)
    fig = go.Figure(go.Bar(
        x=[a['magnitude'] for a in leaders],
        y=[('● ' if a == selected else '') + _registers(a['chopper']) for a in leaders],
        orientation='h',
        marker_color=['#d62728' if a['audible'] else '#1D9E75' for a in leaders],
        hovertext=['magnitude %.1f, spread %.1f, n=%d, f_chop %.1f kHz%s'
                   % (a['magnitude'], a['spread'], a['n'], a['chopper_freq_hz'] / 1000,
                      ', possible whine' if a['audible'] else '') for a in leaders],
    ))
    fig.update_layout(xaxis_title='Mean vibration', yaxis_type='category',
                      height=max(320, 80 + 20 * len(leaders)))
    figures.append(('top %d configurations' % min(top, len(ranked)) + (' and the selection' if extra else ''),
                    ('● marks the result above. ' if selected in leaders else '') +
                    'Bars show vibration in score order. Scores include penalties for clicks '
                    'and possible whine. Red marks whine risk.', fig))

    fig = go.Figure(go.Scatter(
        x=[a['chopper_freq_hz'] / 1000 for a in ranked],
        y=[a['magnitude'] for a in ranked],
        mode='markers',
        marker={'color': ['#d62728' if a['audible'] else '#1D9E75' for a in ranked],
                'size': 5, 'opacity': 0.5},
        hovertext=[a['chopper'].label() for a in ranked],
    ))
    fig.add_vline(x=hearing.limit_hz / 1000, line_dash='dash', line_color='#d62728')
    fig.update_layout(xaxis_title='Estimated frequency, kHz', yaxis_title='Mean vibration',
                      height=420)
    figures.append(('vibration vs chopper frequency',
                    'The dashed line marks the whine threshold. Frequency is an upper estimate. '
                    'An accelerometer cannot tell how loud the printer sounds.', fig))
    write_page(path, title, *summary, figures)


def _section_span(lines: 'list[str]', section: str) -> 'tuple[int, int]':
    header = re.compile(r'^\[%s\]\s*(?:[#;].*)?$' % re.escape(section))
    starts = [i for i, line in enumerate(lines) if header.match(line.strip('\r\n'))]
    if not starts:
        raise SystemExit('section [%s] not found' % section)
    if len(starts) > 1:
        raise SystemExit('section [%s] found %d times' % (section, len(starts)))
    start = starts[0]
    end = next((i for i in range(start + 1, len(lines)) if lines[i].lstrip().startswith('[')),
               len(lines))
    return start, end


_ANY_OPTION_RE = re.compile(r'^([ \t]*)([^:=\s][^:=]*?)\s*[:=]')


def _section_entries(lines: 'list[str]', start: int, end: int):
    """Yield (option_name | None, block_lines) keeping indented multiline values together."""
    current_name = None
    current_indent = 0
    block, trailing = [], []
    for raw in lines[start + 1:end]:
        stripped = raw.strip()
        if not stripped or stripped[0] in '#;':
            if block:
                trailing.append(raw)
            else:
                yield None, [raw]
            continue
        indent = len(raw) - len(raw.lstrip(' \t'))
        if block and indent > current_indent:
            block.extend(trailing)
            trailing.clear()
            block.append(raw)
            continue
        if block:
            yield current_name, block
            for line in trailing:
                yield None, [line]
            trailing.clear()
        match = _ANY_OPTION_RE.match(raw)
        if match:
            current_name = match.group(2).strip()
            current_indent = len(match.group(1))
            block = [raw]
        else:
            current_name, block = None, []
            yield None, [raw]
    if block:
        yield current_name, block
        for line in trailing:
            yield None, [line]


def option_lines(text: str, section: str, options) -> 'dict[str, list[str]]':
    """The active lines of each option in one config section, as written."""
    lines = text.splitlines(keepends=True)
    start, end = _section_span(lines, section)
    entries = list(_section_entries(lines, start, end))
    return {
        option: [line if line.endswith('\n') else line + '\n'
                 for name, blk in entries if name and name.lower() == option.lower()
                 for line in blk]
        for option in options
    }


def option_values(lines: 'list[str]') -> 'list[str]':
    """What Klipper reads from option lines: each value without its comment."""
    values = []
    header_indent = 0
    for line in lines:
        stripped = line.strip()
        if not stripped or stripped[0] in '#;':
            continue
        indent = len(line) - len(line.lstrip(' \t'))
        if values and indent > header_indent:
            part = re.split(r'#|\s;', stripped)[0].strip()
            if part:
                values[-1] = ('%s\n%s' % (values[-1], part)).strip()
            continue
        match = _ANY_OPTION_RE.match(line)
        if match:
            header_indent = len(match.group(1))
            rhs = re.split(r'[:=]', line, maxsplit=1)[1]
            values.append(re.split(r'#|\s;', rhs)[0].strip())
    return values


def replaced_options(text: str, section: str, lines: 'dict[str, list[str]]') -> str:
    """Put the given lines in place of the options' active lines in one config section,
    keeping everything else intact: commented lines are left as history, the given ones
    go right under the section header."""
    text_lines = text.splitlines(keepends=True)
    start, end = _section_span(text_lines, section)
    drop = {option.lower() for option in lines}
    newline = '\r\n' if text_lines[start].endswith('\r\n') or (
        not text_lines[start].endswith('\n') and '\r\n' in text) else '\n'
    if not text_lines[start].endswith('\n'):
        text_lines[start] += newline
    entries = list(_section_entries(text_lines, start, end))
    indents = [_ANY_OPTION_RE.match(blk[0]).group(1)
               for name, blk in entries if name and name.lower() not in drop]
    if not indents:
        indents = [_ANY_OPTION_RE.match(blk[0]).group(1)
                   for name, blk in entries if name]
    option_indent = indents[0] if indents else ''
    body = [raw for name, blk in entries
            if not (name and name.lower() in drop) for raw in blk]
    old = option_lines(text, section, lines)
    comment = re.compile(r'^[ \t]*;.*|[ \t]*#.*|[ \t]+;.*')
    inserted = []
    for option, values in lines.items():
        pending = [line.rstrip('\r\n') for line in values]
        if pending and option_indent:
            lead = len(pending[0]) - len(pending[0].lstrip(' \t'))
            if len(option_indent) > lead:
                pad = option_indent[lead:]
                pending = [pad + line for line in pending]
        # Keep a later annotation even if rollback removes the option or
        # reinstates a line that already had a different inline comment.
        for line in old[option]:
            match = comment.search(line.rstrip('\r\n'))
            if not match:
                continue
            existing = (comment.search(item) for item in pending)
            if any(note and note[0].strip() == match[0].strip() for note in existing):
                continue
            if pending and not comment.search(pending[-1]):
                note = match[0]
                if not note[:1].isspace():
                    note = '  ' + note
                pending[-1] += note
            else:
                note = match[0]
                if option_indent and not note[:1].isspace():
                    note = option_indent + note
                inserted.append(note + newline)
        inserted.extend(line + newline for line in pending)
    return ''.join(text_lines[:start + 1] + inserted + body + text_lines[end:])


def register_options(fields: dict) -> 'dict[str, str]':
    return {'driver_' + name.upper(): '%d' % value for name, value in fields.items()}


def updated_options(text: str, section: str, entries: 'dict[str, str]') -> str:
    """Rewrite options of one config section (driver_*, run_current): their active lines
    are dropped, the new values go right under the header."""
    return replaced_options(text, section, {name: ['%s: %s\n' % (name, value)]
                                            for name, value in entries.items()})


# a save copies each file it changes here. Klipper reads every file an [include] takes,
# and the options of a section met again win: a copy that [include config/*.cfg] takes
# puts its old values over the saved ones. No pattern ending in .cfg takes these names,
# in any folder, Kalico's recursive ** included
BACKUPS = 'chopper-autotune/backups/'
# where older versions kept the copy of x.cfg: beside it, as x.chopper-backup.cfg
OLD_BACKUP_SUFFIX = '.chopper-backup.cfg'


def backup_name(name: str) -> str:
    return BACKUPS + name + '.bak'


def backed_up(copy: str) -> str:
    """The file a copy in BACKUPS is of."""
    return copy[len(BACKUPS):-len('.bak')]


def is_backup(name: str) -> bool:
    return name.startswith(BACKUPS) and name.endswith('.bak')


def glob_takes(pattern: str, path: str) -> bool:
    """Whether glob, as Klipper and Kalico call it on an [include] pattern, takes the file
    at path; both are relative to the config folder. A wildcard stays inside one folder
    and skips names that start with a dot unless it starts with one too. A ** of its own
    takes any number of folders, as in Kalico; Klipper reads it as *, which takes less."""
    def takes(parts, names):
        if not parts:
            return not names
        if parts[0] == '**':
            return takes(parts[1:], names) or (bool(names) and not names[0].startswith('.')
                                               and takes(parts, names[1:]))
        return bool(names) and fnmatch.fnmatchcase(names[0], parts[0]) \
            and (parts[0].startswith('.') or not names[0].startswith('.')) \
            and takes(parts[1:], names[1:])
    return takes(pattern.split('/'), path.split('/'))


def config_chunks(listing: 'list[str]', read, name: str = 'printer.cfg',
                  stack: tuple = ()) -> 'list[tuple[str, str]]':
    """The config as Klipper reads it (configfile.py): (file, text) in its order. Each
    [include] line ends a piece of its file, the files its pattern takes follow in
    sorted order, then the rest of the file. read: the text of a file of the listing."""
    if name not in listing or name in stack:
        return []
    chunks, text = [], []
    for line in read(name).replace('\r\n', '\n').split('\n'):
        header = configparser.RawConfigParser.SECTCRE.match(line.split('#', 1)[0])
        if header and header.group('header').startswith('include '):
            chunks.append((name, '\n'.join(text)))
            text = []
            spec = header.group('header')[8:].strip()
            joined = posixpath.join(posixpath.dirname(name), spec.replace('\\', '/'))
            if '..' in joined.split('/'):
                raise SystemExit('Cannot resolve [include %s] in %s safely through Moonraker '
                                 '(".." can cross a symlink). Use a direct include path before '
                                 'saving or restoring.' % (spec, name))
            pattern = posixpath.normpath(joined)
            for taken in sorted(path for path in listing if glob_takes(pattern, path)):
                chunks += config_chunks(listing, read, taken, stack + (name,))
        else:
            text.append(line)
    return chunks + [(name, '\n'.join(text))]


def klipper_reads(chunks: 'list[tuple[str, str]]') -> 'dict[str, tuple[str, dict]]':
    """Each section as Klipper reads it from the pieces of config_chunks: the file it first
    meets the section in, and the options as (value, the file Klipper takes it from). A
    section met again adds its options, and they win over the earlier ones."""
    reads = {}
    for name, text in chunks:
        parser = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))
        try:
            parser.read_string('\n'.join(line.split('#', 1)[0] for line in text.split('\n')), name)
        except configparser.Error as error:
            raise SystemExit('Cannot parse %s (%s). Check the section headers and includes.'
                             % (name, type(error).__name__)) from None
        for section in parser.sections():
            reads.setdefault(section, (name, {}))[1].update(
                (option, (value, name)) for option, value in parser.items(section))
    return reads


def active_config_files(mk, omit=()) -> 'dict[str, str]':
    """Only the configs Klipper actually loads: printer.cfg and the files its [include]s
    take, in the order Klipper reads them. Dated backups (printer-YYYYMMDD.cfg) and
    SAVE_CONFIG leftovers sit in the same folder and carry the same sections, but no
    include takes them."""
    read = functools.lru_cache(maxsize=None)(mk.download_config)
    listing = [name for name in mk.list_config_files() if name not in omit]
    return {name: read(name) for name, _ in config_chunks(listing, read)}


def old_copies(mk, dry_run: bool = False) -> 'tuple[dict[str, tuple[str, str]], list[str], dict]':
    """The copies older versions left beside their files, each with its place in BACKUPS
    and its text; the console line about them; and how Klipper reads its sections once
    they are gone: {section: None when it goes, else {option: the value then, None for
    none}}, for the sections that change. dry_run: the line says the copies would move."""
    listing = mk.list_config_files()
    old = [name for name in listing if name.endswith(OLD_BACKUP_SUFFIX)]
    if not old:
        return {}, [], {}
    read = functools.lru_cache(maxsize=None)(mk.download_config)
    chunks = config_chunks(listing, read)
    now = klipper_reads(chunks)
    without = klipper_reads(config_chunks([name for name in listing if name not in old], read))
    stale, sources = {}, set()
    for section, (first, options) in now.items():
        if section not in without:
            stale[section] = None
            sources |= {first} | {name for _, name in options.values()}
            continue
        after = without[section][1]
        changed = [option for option, (value, _) in options.items()
                   if after.get(option, (None,))[0] != value]
        if changed:
            stale[section] = {option: after[option][0] if option in after else None
                              for option in changed}
            sources |= {options[option][1] for option in changed}
    users = [name for name in dict(chunks) if name in sources]
    taken = [name for name in dict(chunks) if name in old]
    line = ('This command %s the backup copies that older versions of the tool left next to your '
            'files into %s: %s. Their new names end in .bak, so Klipper does not read them through '
            'an [include] of .cfg files'
            % ('would move' if dry_run else 'moves', BACKUPS[:-1], ', '.join(old)))
    if users:
        line = ('Klipper reads %s through an [include]. In %s, Klipper uses old values from %s '
                'instead of the values in your config. %s%s'
                % (', '.join(users), ', '.join('[%s]' % section for section in stale),
                   'it' if len(users) == 1 else 'them', line,
                   '' if dry_run else '. Klipper stops using the old values when it restarts'))
    elif taken:
        line = ('Klipper reads %s through an [include], but this changes none of the values Klipper '
                'uses. %s' % (', '.join(taken), line))
    return {name: (backup_name(name[:-len(OLD_BACKUP_SUFFIX)] + '.cfg'), read(name))
            for name in old}, [line], stale


def settings_without(settings: dict, stale: dict) -> dict:
    """Klipper's settings as Klipper reads the config once the old copies are gone; stale:
    the sections that change (old_copies)."""
    settings = dict(settings)
    for section, options in stale.items():
        if options is None:
            settings.pop(section.lower(), None)
        else:
            settings[section.lower()] = {option: value for option, value in dict(
                settings.get(section.lower(), {}), **options).items() if value is not None}
    return settings


def file_settings(listing: 'list[str]', read) -> dict:
    """The sections as Klipper reads these files (config_chunks): {section: {option: value}},
    lower-cased as in its settings."""
    return {section.lower(): {option: value for option, (value, _) in options.items()}
            for section, (_, options) in klipper_reads(config_chunks(listing, read)).items()}


def restart_settings(mk) -> dict:
    """file_settings of Klipper's next start, the old copies gone (move_old_copies). Klipper
    runs what it read at its last start: old copies it read then, copies moved since, or a
    file edited since set the two apart."""
    return file_settings([name for name in mk.list_config_files()
                          if not name.endswith(OLD_BACKUP_SUFFIX)],
                         functools.lru_cache(maxsize=None)(mk.download_config))


def has_section(text: str, section: str) -> bool:
    return re.search(r'^\[%s\]' % re.escape(section), text, re.MULTILINE) is not None


def section_file(files: 'dict[str, str]', section: str) -> 'str | None':
    """The file that holds the section, None when none does."""
    matches = [name for name, text in files.items() if has_section(text, section)]
    if len(matches) > 1:
        raise SystemExit('section [%s] found in several files: %s' % (section, ', '.join(matches)))
    return matches[0] if matches else None


# the lines the last save wrote and the ones they replaced (restore_last_save). Through
# Moonraker, as the copies, not into this host's RESULTS_HOME: `analyze --save` run on
# another machine writes the printer's files, and the restore on the printer reads it
LAST_SAVE = 'chopper-autotune/last-save.json'


def backup_copies(mk) -> 'dict[str, str]':
    """The copies in BACKUPS, each with its text."""
    return {name: mk.download_config(name) for name in mk.list_config_files() if is_backup(name)}


def copies_digest(copies: 'dict[str, str]') -> str:
    """One digest of copies (name: text). The record of a save holds it for the copies in
    BACKUPS: a save that writes copies and no record changes it, and a record with another
    digest is not of the last save."""
    digest = hashlib.sha256()
    for name in sorted(copies):
        digest.update(('%s\0%s\0' % (name, copies[name])).encode())
    return digest.hexdigest()


def matching_record(mk, copies: dict) -> dict | None:
    """Only a missing file permits a preview of whole-file recovery."""
    from . import history
    try:
        text = mk.download_config(LAST_SAVE, missing_ok=True)
        if text is None:
            return None
        record = json.loads(text)
        if not copies or record['copies'] != copies_digest(copies):
            raise SystemExit('%s does not match the backup copies. A save may have been '
                             'interrupted. Compare the config with the copies before editing '
                             'or restarting Klipper.' % LAST_SAVE)
        history.validate(record)
        datetime.fromtimestamp(record['time'])
        sections = record['sections']
        if not isinstance(sections, dict) or not sections:
            raise ValueError
        for section, options in sections.items():
            if not TMC_SECTION_RE.fullmatch('[%s]' % section):
                raise ValueError
            if not isinstance(options, dict) or not options:
                raise ValueError
            for option, entry in options.items():
                if option != 'run_current' and not TUNED_FIELD_RE.fullmatch(option + ':'):
                    raise ValueError
                if not isinstance(entry['saved'], str):
                    raise ValueError
            # The digest covers the copies alone. Check the lines we would insert too.
            before = {option: entry['before'] for option, entry in options.items()}
            if not any(option_lines(text, section, options) == before
                       for text in copies.values() if has_section(text, section)):
                raise ValueError
        return record
    except (ValueError, KeyError, TypeError, OverflowError, OSError):
        raise SystemExit('%s is invalid. Check the record and the copies '
                         'before editing the config or restarting Klipper.' % LAST_SAVE) from None


def checked_copies(mk, moves: dict) -> tuple[dict | None, dict]:
    # Older records used the original names. Verify them before moving any copy.
    copies = backup_copies(mk)
    old = {name: text for name, (_, text) in moves.items()}
    record = matching_record(mk, {**copies, **old})
    for name, (new, text) in moves.items():
        if new in copies and copies[new] != text:
            raise SystemExit('Conflicting copies. Compare %s and %s before restoring.' % (name, new))
        copies[new] = text
    return record, copies


def migrate_copies(mk, moves: dict, lines: list, record: dict | None):
    """Keep a matching record usable under the new backup names."""
    if not moves:
        return
    from .collect import refuse_if_printing
    refuse_if_printing(mk, 'not touching the config')
    tell(mk, lines)
    for name, (new, text) in moves.items():
        # Upload first so a failed delete leaves both copies.
        mk.upload_config(new, text)
        mk.delete_config(name)
    if record:
        record['copies'] = copies_digest(backup_copies(mk))
        mk.upload_config(LAST_SAVE, json.dumps(record, indent=1))


def move_old_copies(mk, dry_run: bool = False) -> dict:
    """Move the copies older versions left beside their files into BACKUPS, after the
    console line about them (old_copies); dry_run: the line alone. Returns the sections
    Klipper reads otherwise once the copies are gone (old_copies)."""
    moves, line, stale = old_copies(mk, dry_run)
    if dry_run or not moves:
        tell(mk, line)
        return stale
    record, _ = checked_copies(mk, moves)
    migrate_copies(mk, moves, line, record)
    return stale


def upload_edit(mk, name, before, edited):
    """The owner might have edited the file while Moonraker was writing the backups."""
    if mk.download_config(name, missing_ok=True) != before:
        raise SystemExit('%s changed during the operation. Check the files and the journal '
                         'before retrying or restarting Klipper.' % name)
    mk.upload_config(name, edited)


def upload_edits(mk, originals: dict, edits: dict):
    """Stop on the first mismatch. A preceding file may already be on the printer."""
    written = []
    for name, text in edits.items():
        try:
            upload_edit(mk, name, originals[name], text)
        except (MoonrakerError, SystemExit) as error:
            raise type(error)('%s Confirmed config uploads: %s. Check %s before restarting Klipper.'
                              % (error, ', '.join(written) or 'none', name)) from error
        written.append(name)


def save_backups_and_journal(mk, originals, backups, journal, copies, checked):
    """The first upload can be the journal if all the backups already match."""
    from . import history
    retry = getattr(checked, 'record', None)
    if retry and backups:
        previous = mk.download_config(LAST_SAVE, missing_ok=True)
    if checked and backups:
        checked.consume()
    wrote = False
    try:
        for name, text in backups.items():
            mk.upload_config(name, text)
            wrote = True
        if copies_digest(backup_copies(mk)) != journal['copies']:
            raise SystemExit('Backup copies changed during Save. Check the config and %s '
                             'before retrying or restarting Klipper.' % LAST_SAVE)
        if checked and not backups:
            checked.consume()
        history.write_record(mk, journal, 'open')
    except MoonrakerError as error:
        advice = 'Check the config, backups and %s before retrying.' % LAST_SAVE
        if retry and not wrote:
            first = next(iter(backups), None)
            try:
                # A timeout may hide a successful upload. Check the files before
                # returning the confirmation unless the first connection failed.
                safe = isinstance(error, UploadNotSent)
                if (not safe and first and mk.download_config(first, missing_ok=True) == copies.get(first)
                        and mk.download_config(LAST_SAVE, missing_ok=True) == previous
                        and backup_copies(mk) == copies and active_config_files(mk) == originals):
                    checked.check(mk.settings())
                    safe = True
                if safe and not review.path().exists():
                    checked.check_result()
                    review.store(checked.record)
                    advice = 'You can retry the same Save command when Moonraker is available.'
            except (MoonrakerError, SystemExit, OSError):
                pass
        raise MoonrakerError('%s. %s' % (error, advice)) from error


def _norm_cfg_value(raw: str) -> str:
    return '\n'.join(part.strip() for part in str(raw).splitlines() if part.strip())


def verify_edited_settings(before_files: 'dict[str, str]', after_files: 'dict[str, str]',
                           expected: 'dict[str, dict[str, str | None]]'):
    """Re-parse the full edited config before any upload so no neighboring option is lost."""
    before = file_settings(list(before_files), before_files.__getitem__)
    after = file_settings(list(after_files), after_files.__getitem__)
    if set(before) != set(after):
        raise SystemExit('Refusing config edit: parsed section list changed unexpectedly.')
    lowered = {sec.lower(): {opt.lower(): val for opt, val in opts.items()}
               for sec, opts in expected.items()}
    for sec, before_opts in before.items():
        after_opts = after[sec]
        changes = lowered.get(sec, {})
        for opt, val in before_opts.items():
            if opt not in changes and (opt not in after_opts
                                       or _norm_cfg_value(after_opts[opt]) != _norm_cfg_value(val)):
                raise SystemExit('Refusing config edit: [%s] %s would change unexpectedly.' % (sec, opt))
        for opt in after_opts:
            if opt not in changes and opt not in before_opts:
                raise SystemExit('Refusing config edit: [%s] %s appeared unexpectedly.' % (sec, opt))
        for opt, target in changes.items():
            if target is None:
                if opt in after_opts:
                    raise SystemExit('Refusing config edit: [%s] %s remained after removal.' % (sec, opt))
            elif opt not in after_opts or _norm_cfg_value(after_opts[opt]) != _norm_cfg_value(target):
                raise SystemExit('Refusing config edit: [%s] %s did not parse to the expected value.'
                                 % (sec, opt))


def plan_edits(mk, writes, checked):
    """Use the same files, parser and section checks for preview and Save."""
    moves, migration, _ = old_copies(mk)
    files = active_config_files(mk, moves) if moves else active_config_files(mk)
    if not files:
        raise SystemExit('could not read printer.cfg via Moonraker')
    settings = file_settings(list(files), files.__getitem__)
    if checked:
        checked.check(settings)
    originals = dict(files)
    edited, record, expected = [], {}, {}
    for section, options in writes:
        name = section_file(files, section)
        if name is None:
            raise SystemExit('section [%s] not found in any config file' % section)
        before = option_lines(originals[name], section, options)
        record.setdefault(section, {}).update(
            {option: {'before': before[option], 'saved': value} for option, value in options.items()})
        expected.setdefault(section, {}).update(options)
        files[name] = updated_options(files[name], section, options)
        if name not in edited:
            edited.append(name)

    verify_edited_settings(originals, files, expected)
    return originals, {name: files[name] for name in edited}, record, moves, migration


def preview_edits(mk, writes, checked):
    from . import history
    _, _, _, moves, _ = plan_edits(mk, writes, checked)
    record, _ = checked_copies(mk, moves)
    history.ensure_finished(record)


def _persist(mk, writes: 'list[tuple[str, dict[str, str]]]', what: str, lines: 'list[str]' = (),
             checked: review.ReviewedSave | review.MeasurementSave | review.ExtruderSave | None = None,
             *, restored: 'list[str] | tuple[str, ...]' = ()):
    """Write options (driver_*, run_current) into config sections through the Moonraker
    files API. Plan edits in memory before moving old copies. Back up every file and
    write LAST_SAVE before uploading the edits and restarting Klipper. A failure mid-upload
    can leave files from different items out of sync, but the originals and the record are
    already written by that point. lines: what the console gets once every edit applies,
    before the first upload of the save."""
    from . import history, jobs
    from .collect import refuse_if_printing
    jobs.finish_measurement()
    refuse_if_printing(mk, 'not touching the config')
    if checked is None:
        review.invalidate()
    originals, edits, record, moves, migration = plan_edits(mk, writes, checked)
    if moves:
        previous, _ = checked_copies(mk, moves)
        history.ensure_finished(previous)
        if checked:
            checked.consume()
            checked = None  # Migration itself can change the printer's files.
        migrate_copies(mk, moves, migration, previous)
    journal, backups, copies = history.prepare_save(mk, originals, record, edits)
    refuse_if_printing(mk, 'not touching the config')
    history.preview_path().unlink(missing_ok=True)
    tell(mk, lines)
    save_backups_and_journal(mk, originals, backups, journal, copies, checked)
    upload_edits(mk, originals, edits)
    if restored:
        _record_restore(list(restored))
    mk.gcode('RESTART')
    print('\nSaved %s to %s. Copies of these files from before the save are in %s. '
          'Klipper is restarting' % (what, ', '.join(edits), BACKUPS[:-1]))


def rail_mismatch(settings: dict, steppers: 'list[str]', driver_name: str) -> 'str | None':
    """Why a dataset's registers may not go to the config's drivers, None when they may:
    they go to the whole rail of the axis (stepper_x and its twins, #129), and only when
    the dataset measured that rail, on drivers of the model it measured. A dataset of one
    motor on an axis that has a twin now, or of a rail changed since, would leave a driver
    on registers no run measured with. One motor's dataset keeps the checks it had before
    rails (decision 19): a section of another model then stops the save, naming it. The
    extruder has no twins: its rail is itself."""
    from .collect import driver_of, motor_label, rail_twins
    axis = steppers[0].rsplit('_', 1)[-1]
    rail = steppers[:1] + rail_twins(settings, axis)

    def drivers(names):
        return '%s alone' % names[0] if len(names) == 1 else ', '.join(names)
    # the action first: the display shows its first characters (failure_display)
    if steppers != rail:
        return ('tune motor %s again: its dataset measured %s, the config drives the axis with %s '
                'now, and the registers go to every driver of an axis or to none (see issue #129)'
                % (motor_label(axis), drivers(steppers), drivers(rail)))
    models = {stepper: driver_of(settings, stepper) for stepper in steppers}
    if len(steppers) > 1 and set(models.values()) != {driver_name}:
        return ('tune motor %s again: its dataset measured TMC%s drivers, the config gives %s now'
                % (motor_label(axis), driver_name, ', '.join(
                    '%s %s' % (stepper, 'TMC%s' % model if model else 'no TMC section')
                    for stepper, model in models.items() if model != driver_name)))
    return None


def save_refusal(settings: dict, driver_name: str, *steppers: str, fields: 'dict | None' = None,
                 autotune: 'str | None' = None) -> 'str | None':
    """Why registers may not be written into [tmc<driver_name> <stepper>] of each of the
    steppers, None when they may: the motor's drivers, a rail's all of them (rail_mismatch).
    fields: the registers, when they are known; autotune: the klipper_tmc_autotune goal the
    result was measured under. A combo Klipper refuses at load keeps it from starting, and
    the undo macros live inside Klipper."""
    from .collect import (autotune_goal, autotune_refusal, measured_under_autotune,
                          tmc_sections)
    if fields is not None:
        why = tmc.validate(tmc.Chopper(**fields), tmc.DRIVERS.get(driver_name))
        if why:
            return 'refusing to save %s to %s: %s' % (tmc.Chopper(**fields).label(),
                                                      tmc_sections(driver_name, *steppers), why)
    why = rail_mismatch(settings, list(steppers), driver_name)
    if why:
        return why
    managed = [stepper for stepper in steppers if autotune_goal(settings, stepper) is not None]
    if managed:
        return autotune_refusal(driver_name, *managed, settings=settings)
    if autotune:
        return measured_under_autotune(driver_name, *steppers)
    return None


def shares_enable(settings: dict, stepper: str) -> bool:
    """No enable_pin of its own (none, or one another stepper uses): Klipper switches such
    a driver off with toff=0 and puts its config toff back at every enable (tmc.py)."""
    def pin(name):
        value = (settings.get(name) or {}).get('enable_pin')
        return value.strip().lstrip('!^~').strip() if isinstance(value, str) else None
    own = pin(stepper)
    return not own or any(pin(name) == own for name in settings if name != stepper)


def run_apply(mk, driver_name: str, steppers: 'list[str]', chopper: tmc.Chopper):
    """Set a combo live (SET_TMC_FIELD), not persisted, into every driver of the motor's rail.
    The motors go on first, in a request of their own (see collect.wake_stepper): toff
    written to a motor Klipper counts as off energizes it, and Klipper's own enable would
    then put its config toff back."""
    from .collect import refuse_if_printing
    refuse_if_printing(mk, 'not touching the drivers')
    settings = mk.settings()
    why = rail_mismatch(settings, steppers, driver_name)
    if why:
        raise SystemExit(why)
    mk.gcode('\n'.join('SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % stepper for stepper in steppers))
    apply_rail(mk, settings, steppers, chopper)
    for stepper in steppers:
        if not shares_enable(settings, stepper):
            continue
        warning = ('WARNING: %s has no enable pin of its own: at the next motors off and on '
                   'Klipper puts toff back to the config value and keeps the other applied '
                   'registers; SAVE=1 keeps the whole set' % stepper)
        print(warning)
        # APPLY runs detached: the log alone is unseen. Not without [respond]: Klipper
        # answers an M118 it lacks with an 'Unknown command' line, KlipperScreen with an error
        if 'M118' in (mk.accepted_commands() or {'M118'}):
            try:
                mk.gcode('M118 ' + warning)
            except Exception:
                pass


def applied_line(mk, manifest: dict, dataset: str, chopper: tmc.Chopper, args) -> str:
    """The console line of APPLY: the registers, the run, the drivers (a rail's every one);
    what CHOPPER_DEMO makes of them, which refuses a driver on registers other than the config
    Klipper loaded gives it (demo.refuse_set_live); how to keep them: this ANALYZE on this run
    with SAVE=1 for APPLY=1, its hearing and trim choosing the same set."""
    from .cli import command_line
    from .collect import autotune_manages, driver_config, motor_label
    settings = mk.settings()
    steppers = measured_steppers(manifest)
    line = ('Motor %s: %s from run %s is set on %s'
            % (motor_label(manifest['axis']), chopper.label(), Path(dataset).name,
               ' and '.join(steppers)))
    # klipper_tmc_autotune writes its own registers at every start, whatever printer.cfg says
    if manifest.get('autotune') or autotune_manages(settings, manifest):
        return line + ' until Klipper restarts'
    if stays(mk, settings, manifest['driver'], steppers, chopper.fields()):
        return line + ('. These are the registers Klipper loaded from its config at its last '
                       'start. The run found nothing to change')
    line += ' until Klipper restarts'
    # the drivers whose loaded config gives other registers: the demo refuses for them
    live = [stepper for stepper in steppers
            if not configured(settings, manifest['driver'], stepper, chopper.fields())]
    runs = '%s %s them' % (' and '.join(live), 'runs' if len(live) == 1 else 'run')
    saved = [tmc.baseline_chopper(dict(own['baseline'], **chopper.fields()),
                                  default=own['driver'].default) == own['driver'].default
             for own in (driver_config(settings, stepper) for stepper in steppers)]
    if not live:
        hear = ('Klipper runs them from the config it loaded. At its next start, Klipper loads '
                'other registers from its config files')
    elif all(saved):
        hear = ('These are the Klipper defaults. CHOPPER_DEMO refuses to start while %s. After '
                'you save them, it has nothing to play against the defaults' % runs)
    else:
        hear = ('CHOPPER_DEMO refuses to start while %s. At its end, the demo would put back the '
                'registers Klipper loaded from its config. After you save them, CHOPPER_DEMO '
                'plays them' % runs)
    return '%s. %s. To save them: %s' % (line, hear, command_line(
        'analyze', args, dataset_opt=dataset, axis=None, apply=False, save=True))


def apply_rail(mk, settings: dict, steppers: 'list[str]', chopper: tmc.Chopper):
    """Klipper stops a script at the first error. Even one driver can take only
    some fields. Recover the loaded values unless autotune owns the registers."""
    from .collect import autotune_goal, driver_config, motor_label
    try:
        mk.gcode('\n'.join(tmc.set_fields_script(stepper, chopper.fields())
                            for stepper in steppers))
        return
    except MoonrakerError as failure:
        why = ' '.join(str(failure).split())
    motor = motor_label(steppers[0].rsplit('_', 1)[-1])
    if any(autotune_goal(settings, stepper) is not None for stepper in steppers):
        stuck = list(steppers)
    else:
        stuck = []
        for stepper in steppers:
            own = driver_config(settings, stepper)
            try:
                mk.set_tmc_fields(stepper, dict(own['driver'].default.fields(), **own['baseline']))
            except MoonrakerError:
                stuck.append(stepper)
    # the action first: the display shows its first characters (failure_display)
    if stuck:
        raise SystemExit('restart Klipper (RESTART): setting %s on motor %s failed (%s), and %s '
                         'could not be put back. Check the registers before moving'
                         % (chopper.label(), motor, why, ', '.join(stuck)))
    raise SystemExit('check the drivers of motor %s (DUMP_TMC): setting %s failed (%s), so each of '
                     '%s is back on the registers of its config' % (motor, chopper.label(), why,
                                                                    ', '.join(steppers)))


def register_writes(items, extruder_state):
    writes = [('tmc%s %s' % (manifest['driver'], stepper), register_options(combo.fields()))
              for manifest, combo in items for stepper in measured_steppers(manifest)]
    if extruder_state:
        writes.append(('tmc%s extruder' % extruder_state['driver'],
                       register_options(extruder_state['fields'])))
    return writes


def run_save(mk, items: 'list[tuple[dict, tmc.Chopper]]', extruder_state: 'dict | None' = None,
             lines: 'list[str]' = (), checked: review.ReviewedSave | None = None):
    """Persist chopper winners into the Klipper config, each into every section of the
    rail its dataset measured, one restart for the batch; the extruder's stored winner
    (see extruder.save_winner_state) rides along. lines: what the console gets before the
    write (see _persist)."""
    settings = mk.settings()
    if checked:
        checked.check(settings)
    for manifest, combo in items:
        why = save_refusal(settings, manifest['driver'], *measured_steppers(manifest),
                           fields=combo.fields(), autotune=manifest.get('autotune'))
        if why:
            raise SystemExit(why)
    if extruder_state:
        why = save_refusal(settings, extruder_state['driver'], 'extruder',
                           fields=extruder_state['fields'], autotune=extruder_state.get('autotune'))
        if why:
            raise SystemExit(why)
    writes = register_writes(items, extruder_state)
    warnings = verify_save.warnings_for(items, checked, mk=mk)
    if extruder_state:
        if checked:
            raise SystemExit(review.STALE)
        checked = review.ExtruderSave(extruder_state)
        checked.check(settings)
    _persist(mk, writes, 'the new registers', warnings + list(lines), checked)


def current_writes(items):
    from .current import amps_text
    return [('tmc%s %s' % (driver, stepper), {'run_current': amps_text(amps)})
            for driver, stepper, amps in items]


def run_save_currents(mk, items: 'list[tuple[str, str, float]]', lines: 'list[str]' = (),
                      checked: review.MeasurementSave | None = None):
    """Persist (driver, stepper, amps) run currents, one restart for the batch. lines:
    what the console gets before the write (see _persist)."""
    _persist(mk, current_writes(items), 'the new run currents', lines, checked)


TUNED_FIELD_RE = re.compile(r'^\s*driver_(tbl|toff|hstrt|hend|tpfd)\s*[:=]',
                            re.IGNORECASE | re.MULTILINE)
# the TMC sections of the tool's motors, X/Y twins included
TMC_SECTION_RE = re.compile(r'^\[(tmc\w+ (?:stepper_[xy]\d*|extruder))\]', re.MULTILINE)


def tuned_tmc_sections(files: 'dict[str, str]') -> 'list[str]':
    """TMC sections of the tool's motors (X/Y twins included) that carry active
    driver_* tuning lines — the ones a defaults-restore must rewrite (a section without
    them already runs the Klipper defaults, adding explicit lines there would only be
    churn). Each gets its own driver's stock, so a pair ends up matched."""
    found = []
    for text in files.values():
        lines = text.splitlines(keepends=True)
        for match in TMC_SECTION_RE.finditer(text):
            section = match.group(1)
            start, end = _section_span(lines, section)
            if TUNED_FIELD_RE.search(''.join(lines[start + 1:end])):
                found.append(section)
    return found


# a rollback of motor A or B restarts the plan: the panel's step marks and Results read
# these files, and their numbers were measured on these motors against the registers being
# rolled away (the skip threshold, the envelope ceilings and the map are chopper
# properties). The runs stay: the datasets and the extruder winner (extruder.json); a save
# skips them by RESTORED.
STALE_ON_RESTORE = ('belts.json', 'current.json', 'envelope.json', 'map.json')
RESTORED = 'restored.json'


def _record_restore(sections: 'list[str]'):
    """Note the rollback of the motors of these TMC sections (last_restore); one of motor A
    or B restarts the plan."""
    motors = {section_motor(section) for section in sections}
    if motors & set('AB'):
        for name in STALE_ON_RESTORE:
            try:
                os.remove(RESULTS_HOME / name)
            except OSError:
                pass
    times = restore_times()
    times.update(dict.fromkeys(motors, time.time()))
    write_json(RESULTS_HOME / RESTORED, times)
    # Gantry tests can depend on both X and Y. Extruder results are independent.
    path = RESULTS_HOME / 'state.json'
    state = load_json(path)
    if motors & set('AB'):
        state.pop('x', None)
        state.pop('y', None)
    if 'E' in motors:
        state.pop('extruder', None)
    if state:
        save_json(path, state)
    else:
        path.unlink(missing_ok=True)


def restore_times() -> dict:
    """Older versions kept a single time for all motors. An unreadable record
    must never re-enable a winner that the owner rolled back."""
    path = RESULTS_HOME / RESTORED
    if not path.exists():
        return dict.fromkeys('ABE', 0.0)
    restored = load_json(path)
    times = {key: restored.get(key, restored.get('time', 0.0)) for key in 'ABE'}
    if (not restored.keys() & {'A', 'B', 'E', 'time'}
            or any(type(t) not in (int, float) or not 0 <= t < float('inf') for t in times.values())):
        raise SystemExit('Cannot verify the last rollback. Check %s before saving.' % path)
    return times


def last_restore(motor: str) -> float:
    return restore_times()[motor]


def rollback_text(name: str, section: str, back: 'dict[str, list[str]]') -> str:
    """The lines a section gets back, as the console shows them: an option that had no
    line before the save loses its line again and runs at Klipper's default."""
    parts = [', '.join('%s: %s' % (option, value) for option, before in back.items()
                       for value in option_values(before))]
    stock = [option for option, before in back.items() if not before]
    if stock:
        parts.append("Klipper's default%s for %s" % ('s' if len(stock) > 1 else '', ', '.join(stock)))
    return '%s [%s] gets back %s' % (name, section, ' and '.join(part for part in parts if part))


def restore_last_save(mk, record: dict, moves: dict, migration: list, token: str | None) -> int:
    """Ask before undoing any value the owner changed after the last save."""
    from . import history
    from .collect import refuse_if_printing
    files = active_config_files(mk, moves)
    originals = dict(files)
    conflicts = []
    when = datetime.fromtimestamp(record['time']).strftime('%Y-%m-%d %H:%M')
    lines, edited, gone = [], [], []
    expected = {}
    for section, options in record['sections'].items():
        name = section_file(files, section)
        if name is None:
            gone.append(section)
            lines.append('[%s] is not in the config any more: nothing to put back there' % section)
            continue
        now = {option: option_values(found)
               for option, found in option_lines(files[name], section, options).items()}
        back = {option: entry['before'] for option, entry in options.items()
                if now[option] != option_values(entry['before'])}
        if not back:
            continue
        expected.setdefault(section, {}).update({
            option: ('\n'.join(vals) if vals else None)
            for option, before in back.items()
            for vals in (option_values(before),)
        })
        files[name] = replaced_options(files[name], section, back)
        if name not in edited:
            edited.append(name)
        lines.append(rollback_text(name, section, back))
        for option, before in back.items():
            saved = options[option]['saved']
            if now[option] != [saved]:
                conflicts.append(
                    '[%s] %s changed after the save: the save wrote %s, the config has %s. '
                    'Confirm to restore %s' % (section, option, saved,
                                               ', '.join(now[option]) or 'no such line',
                                               ', '.join(option_values(before)) or "Klipper's default"))
    if edited:
        verify_edited_settings(originals, files, expected)
    code = None
    if conflicts:
        code = review.review_id(lines + conflicts, [record, copies_digest(originals)])
        if token is None:
            tell(mk, ['No files changed. Backup would overwrite manual edits.'] + lines + conflicts)
            raise SystemExit('To discard the listed edits and restart Klipper, run '
                             'CHOPPER_RESTORE BACKUP=1 REVIEW=%s' % code)
    if token is not None and token != code:
        raise SystemExit('This preview is out of date. Run CHOPPER_RESTORE BACKUP=1 again.')
    history.preview_path().unlink(missing_ok=True)
    review.invalidate()
    migrate_copies(mk, moves, migration, record)
    # a section a hand already put back counts too: a run of its motor from before the
    # rollback would write the save's registers again
    rolled = [section for section in record['sections'] if section not in gone]
    if not edited:
        # the first rollback of a save restarts the plan even when a hand already put its
        # lines back; a repeated one keeps what was measured after the first
        if any(last_restore(section_motor(section)) < record['time'] for section in rolled):
            _record_restore(rolled)
        nothing = ('Nothing to put back from the last save, made %s. Klipper keeps running' if gone
                   else 'Nothing to put back from the last save, made %s: the lines it wrote '
                        'already have the values they had before it. Klipper keeps running')
        tell(mk, lines + [nothing % when])
        return 0
    refuse_if_printing(mk, 'not touching the config')
    tell(mk, ['Rolling back the last save, made %s:' % when] + lines
         + ['The rest of the config stays as it is, including what SAVE_CONFIG wrote. '
            'Klipper restarts now'])
    upload_edits(mk, originals, {name: files[name] for name in edited})
    _record_restore(rolled)
    mk.gcode('RESTART')
    return 0


def rails_apart(mk, copies: 'dict[str, str]') -> 'list[str]':
    """A console line for each motor with a twin (#129) whose drivers get different registers
    once the copies (backup_copies) are back over their files."""
    from .collect import driver_config, driver_of, motor_label, rail_steppers
    settings = mk.settings()
    rails = [steppers for steppers in (rail_steppers(settings, axis) for axis in 'xy')
             if len(steppers) > 1]
    if not rails:
        return []
    back = {backed_up(copy): text for copy, text in copies.items()}
    read = functools.lru_cache(maxsize=None)(mk.download_config)
    listing = {name for name in mk.list_config_files() if not name.endswith(OLD_BACKUP_SUFFIX)}
    after = file_settings(sorted(listing | set(back)),
                          lambda name: back[name] if name in back else read(name))
    lines = []
    for steppers in rails:
        sets = {}
        for stepper in steppers:
            if driver_of(after, stepper):
                own = driver_config(after, stepper)
                sets[stepper] = tmc.baseline_chopper(own['baseline'],
                                                     default=own['driver'].default).label()
        if len(set(sets.values())) > 1:
            lines.append('After the files go back, the drivers of motor %s get different '
                         'registers: %s. CHOPPER_DEMO refuses such a motor. To give its drivers '
                         'one set, copy the driver_* lines of one section into the others and '
                         'restart Klipper'
                         % (motor_label(steppers[0].rsplit('_', 1)[-1]),
                            ', '.join('%s %s' % pair for pair in sets.items())))
    return lines


def confirm_replacement(mk, copies: dict, moves: dict, confirmation: str | None, warnings: list):
    # A calibration or another save after the preview must invalidate the confirmation.
    targets = [backed_up(copy) for copy in copies]
    snapshot = dict(copies)
    snapshot.update({name: text for name, (_, text) in moves.items()})
    for name in targets:
        current = mk.download_config(name, missing_ok=True)
        if current is not None:
            snapshot[name] = current
    code = copies_digest(snapshot)[:16]
    if confirmation is None:
        preview = ['No files changed. Whole-file recovery would replace ' + ', '.join(targets),
                   'This would discard later edits, including SAVE_CONFIG calibrations. '
                   'Keep a copy of the current files and compare them with the backups first.']
        if moves:
            preview.append('Recovery would also move these copies into %s: %s'
                           % (BACKUPS[:-1], ', '.join(moves)))
        tell(mk, preview + warnings)
        raise SystemExit('%s is missing. To replace all listed files, discard later edits and '
                         'restart Klipper, run CHOPPER_RESTORE BACKUP=1 WHOLE_FILES=%s'
                         % (LAST_SAVE, code))
    if confirmation != code:
        raise SystemExit('The code does not match the current files. Run CHOPPER_RESTORE '
                         'BACKUP=1 again for a new preview.')
    return {name: snapshot.get(name) for name in targets}


def restore_backup(mk, confirmation: str | None, token: str | None) -> int:
    from . import history
    from .collect import refuse_if_printing
    moves, lines, _ = old_copies(mk)
    record, copies = checked_copies(mk, moves)
    if record:
        if confirmation is not None:
            raise SystemExit('WHOLE_FILES requires a missing record. Check the last save '
                             'and use CHOPPER_RESTORE BACKUP=1 to undo it.')
        history.ensure_finished(record)
        if history.already_restored(mk, record):
            return 0
        return restore_last_save(mk, record, moves, lines, token)

    if token is not None:
        raise SystemExit('REVIEW requires a recorded save. Run CHOPPER_RESTORE BACKUP=1 again.')
    if not copies:
        raise SystemExit('no copies in %s: this tool has not saved anything yet, or someone '
                         'deleted the copies' % BACKUPS[:-1])
    warnings = rails_apart(mk, copies)
    originals = confirm_replacement(mk, copies, moves, confirmation, warnings)
    refuse_if_printing(mk, 'not touching the config')
    history.preview_path().unlink(missing_ok=True)
    review.invalidate()
    migrate_copies(mk, moves, lines, None)
    tell(mk, ['Replacing whole files: '
              + ', '.join('%s from %s' % (backed_up(copy), copy) for copy in copies),
              'This also undoes anything written to these files after the tool copied them, such '
              'as the input shaper, bed mesh and Z offset from SAVE_CONFIG. Klipper restarts now']
         + warnings)
    upload_edits(mk, originals, {backed_up(copy): text for copy, text in copies.items()})
    _record_restore([match.group(1) for text in copies.values()
                     for match in TMC_SECTION_RE.finditer(text)])
    mk.gcode('RESTART')
    return 0


def run_restore_config(args) -> int:
    """The panel's undo: DEFAULTS=1 writes the stock chopper registers into every
    tuned TMC section (run_current stays);
    BACKUP=1 undoes the last save and ALL=1 previews the entire series."""
    from . import history
    mk = Moonraker(args.url)
    undo_all = getattr(args, 'all', False)
    token = getattr(args, 'review', None)
    parameters.check_restore(args)
    from .collect import refuse_if_printing
    refuse_if_printing(mk, 'not touching the config')
    restore_times()  # Check the previous record before changing any config file.
    if args.backup:
        return restore_backup(mk, args.whole_files, token)
    if undo_all:
        return history.restore_all(mk, token)
    review.invalidate()
    move_old_copies(mk)
    motors = args.motor or 'ABE'
    files = active_config_files(mk)
    sections = [section for section in tuned_tmc_sections(files) if section_motor(section) in motors]
    if not sections:
        raise SystemExit('no tuned TMC sections found for %s: %s Klipper\'s default registers'
                         % (parameters.motors_text(motors), 'it already runs' if len(motors) == 1
                            else 'they already run'))
    # stock registers are a property of the driver: a 2240 restored to the 2209 values
    # would sit in a third state that is neither stock nor tuned
    defaults = {section: tmc.driver_default(section.split()[0]) for section in sections}
    print('Writing Klipper default registers into: %s (run_current untouched)'
          % ', '.join('%s (%s)' % (s, d.label()) for s, d in defaults.items()))
    _persist(mk, [(section, register_options(default.fields()))
                  for section, default in defaults.items()], 'the Klipper default registers',
             restored=sections)
    return 0


def section_motor(section: str) -> str:
    """The motor of a section TMC_SECTION_RE finds: A for stepper_x and its twins on the
    axis, B for stepper_y and its twins, E for the extruder."""
    from .collect import motor_label
    stepper = section.split()[1]
    return 'E' if stepper == 'extruder' else motor_label(stepper[len('stepper_')])


MOTOR_AXES = {'A': 'x', 'B': 'y'}


def configured(settings: dict, driver_name: str, stepper: str, fields: dict) -> bool:
    """Whether the config already gives [tmc<driver_name> <stepper>] these registers; a
    register without its driver_* line runs at the driver's stock value."""
    section = settings.get('tmc%s %s' % (driver_name, stepper), {})
    stock = tmc.DRIVERS[driver_name].default.fields()
    return all(int(section.get('driver_' + field, stock[field])) == value
               for field, value in fields.items())


def stays(mk, settings: dict, driver_name: str, steppers: 'list[str]', fields: dict) -> bool:
    """Whether each of the steppers keeps these registers with nothing saved: the config
    Klipper loaded at its last start gives them (settings), and so do the files it reads at
    the next one (restart_settings, read through mk once the first holds). Only then does
    a save write nothing and restart nothing."""
    def held(view):
        return all(configured(view, driver_name, stepper, fields) for stepper in steppers)
    return held(settings) and held(restart_settings(mk))


def axis_choice(args, axis: str, settings: dict, since: float, runs: 'list[Path] | None',
                mk, loaded: dict) -> 'tuple[str, tuple | None, bool]':
    """What CHOPPER_SAVE does with a motor of the gantry: its console line, the (manifest,
    registers) to write or None, and whether the line is a refusal. The motor's run is
    its newest tuning dataset among runs (all of them when None); one stopped before its
    first measurement does not count. settings: the config as Klipper reads it once the
    old copies are gone; loaded: Klipper's settings, what it runs; mk: the files (stays)."""
    from .cli import command_line
    from .collect import BACK_TO_BACK_ROUNDS, motor_label, tmc_sections, unconfirmed_advice
    from .tune import winner_of
    motor = 'motor ' + motor_label(axis)
    for path, manifest in motor_runs(axis, runs):
        winner = manifest.get('winner')
        if validation_incomplete(manifest):
            return '%s: %s' % (motor, validation_advice(path, manifest)), None, True
        if manifest.get('tune_comparison') is not None and not review.compared(manifest):
            return ('%s: not saving run %s. Your registers were not compared. '
                    'Keep your settings or repeat CHOPPER_TUNE.' % (motor, path.name)), None, True
        driver_name, steppers = manifest.get('driver', 'XXXX'), measured_steppers(manifest)
        why = save_refusal(settings, driver_name, *steppers, autotune=manifest.get('autotune'))
        if why:
            return '%s: %s' % (motor, why), None, True
        if not winner:
            return ('%s: not saving run %s. %s' % (motor, path.name, unconfirmed_advice(path)),
                    None, False)
        # a rail's registers go to every section of it: the line names them
        sections = tmc_sections(driver_name, *steppers) if len(steppers) > 1 else ''
        if manifest.get('kept') and stays(mk, loaded, driver_name, steppers, winner):
            return ('%s: your registers %s stay%s. In run %s, neither the winner nor Klipper '
                    'defaults was quieter than them in all %d rounds'
                    % (motor, tmc.Chopper(**winner).label(), ' in ' + sections if sections else '',
                       path.name, BACK_TO_BACK_ROUNDS)), None, False
        try:
            manifest, combo = winner_of(str(path), args)
        except SystemExit as reason:
            return '%s: %s' % (motor, reason), None, True
        if stays(mk, loaded, driver_name, steppers, combo.fields()):
            return ('%s: the config already has %s, the result of run %s%s, so there is nothing '
                    'to write' % (motor, combo.label(), path.name,
                                  ', in ' + sections if sections else '')), None, False
        if written(path) < since:
            return ('%s: not saving run %s: it is older than the last CHOPPER_RESTORE that rolled '
                    'this motor back. Saving it would undo that rollback. To save it anyway: '
                    'CHOPPER_ANALYZE DATASET=%s SAVE=1'
                    % (motor, path.name, path)), None, False
        return save_line(motor, combo, 'run ' + path.name, args.dry_run,
                         command_line('tune', axis=axis), sections), (manifest, combo), False
    return '%s: no tuning run to save' % motor, None, False


def extruder_choice(args, settings: dict, since: float) -> 'tuple[str, dict | None, bool]':
    """As axis_choice for the extruder, whose run is the winner CHOPPER_EXTRUDER stored."""
    from .cli import command_line
    from .extruder import STATE, comparison_refusal, load_winner_state
    state = load_winner_state()
    if not state:
        return 'motor E: no CHOPPER_EXTRUDER run to save', None, False
    if (not isinstance(state, dict) or not isinstance(state.get('driver'), str)
            or state['driver'] not in tmc.DRIVERS
            or not isinstance(state.get('fields'), dict)
            or set(state['fields']) != {'tbl', 'toff', 'hstrt', 'hend'}
            or any(type(v) is not int for v in state['fields'].values())):
        return 'motor E: invalid extruder comparison. Repeat CHOPPER_EXTRUDER.', None, True
    taken = os.path.getmtime(STATE)
    why = save_refusal(settings, state['driver'], 'extruder', fields=state['fields'],
                       autotune=state.get('autotune')) \
        or inaudible_refusal(state, tmc.Hearing.of(args, state))
    if why:
        return 'motor E: ' + why, None, True
    combo, run = tmc.Chopper(**state['fields']), datetime.fromtimestamp(taken).strftime('%Y-%m-%d %H:%M')
    if configured(settings, state['driver'], 'extruder', state['fields']):
        return ('motor E: the config already has %s, the result of the CHOPPER_EXTRUDER run of %s, '
                'so there is nothing to write' % (combo.label(), run)), None, False
    if taken < since:
        return ('motor E: not saving the last CHOPPER_EXTRUDER run: it is older than the last '
                'CHOPPER_RESTORE that rolled this motor back. Saving it would undo that rollback'), \
            None, False
    why = comparison_refusal(state, settings)
    if why:
        return 'motor E: ' + why, None, True
    return save_line('motor E', combo, 'the CHOPPER_EXTRUDER run of ' + run, args.dry_run,
                     command_line('extruder')), state, False


def save_line(motor: str, combo: tmc.Chopper, run: str, dry_run: bool, search: str,
              sections: str = '') -> str:
    """The console line of a save that writes `combo`, the result of `run`, for `motor`
    ('motor A'); sections: a rail's, each of which gets it. Registers on an edge the default
    search leaves out (tmc.default_edges) get a warning with `search`, the command that
    searches again without the edges."""
    line = '%s: %s %s%s from %s' % (motor, 'would save' if dry_run else 'saving', combo.label(),
                                    ' into ' + sections if sections else '', run)
    edges = tmc.default_edges(combo)
    if not edges:
        return line
    these = 'these edges' if len(edges) > 1 else 'this edge'
    both = 'both edges' if len(edges) > 1 else 'both TBL 0 and effective hysteresis 16'
    return line + ('. These registers have %s, %s the search leaves out by default. On two '
                   'printers, registers with %s were noisy at 5 and 10 mm/s. We do not know which '
                   'of the two makes the noise. To search without %s: %s'
                   % (' and '.join(edges), 'edges' if len(edges) > 1 else 'an edge', both, these,
                      search))


def tell(mk, lines: 'list[str]'):
    """Print the lines and, from a detached run, send them to the Klipper console, where its
    log is not seen. Not from a foreground one (run.sh --sync): its macro holds Klipper's
    G-code queue, and what it prints reaches the console anyway."""
    from .collect import Screen, console_text
    for line in lines:
        print(line)
    if not lines or os.environ.get('CHOPPER_SYNC') \
            or 'RESPOND' not in (mk.accepted_commands() or {'RESPOND'}):
        return
    try:
        mk.gcode('\n'.join('RESPOND PREFIX="%s" MSG="%s"' % (Screen.CONSOLE_PREFIX, console_text(line))
                           for line in lines))
    except Exception:
        pass


def run_save_latest(args, motors: 'str | None' = None, runs: 'list[Path] | None' = None,
                    *, expected: 'list[dict] | None' = None) -> int:
    """Preview all three motors or write the selected ones with one restart.
    runs: the datasets to take the motors' runs from instead of all; CHOPPER_TUNE SAVE=1
    passes its own, newer than any CHOPPER_RESTORE whatever the clock says.
    expected: the exact manifests that passed Tune's automatic save checks."""
    token = getattr(args, 'review', None)
    motors = motors or args.motor
    lines = []
    parameters.check_save(motors, token)
    if not motors:
        motors = 'ABE'
        args = copy.copy(args)
        args.dry_run = True
        lines.append('No MOTOR: preview only. To save the latest registers, use CHOPPER_SAVE '
                     'MOTOR=AB for the gantry or MOTOR=ABE to include the extruder.')
    mk = Moonraker(args.url)
    loaded = mk.settings()
    # Klipper read the old copies at its last start: each motor is weighed against the
    # config as Klipper reads it once they are gone
    if token is not None:
        pending = load_json(review.path())
        if not pending:
            raise SystemExit('Save review expired. Check Results and the config before repeating '
                             'the measurement. Nothing saved.')
        if pending.get('kind') in ('current', 'extruder'):
            return review.save_measurement(mk, args, loaded)
    # A rejected confirmation must leave even old backup files in place.
    # A successful write moves them in _persist.
    from_tune = token is not None or runs is not None
    stale = old_copies(mk, True)[2]
    settings = settings_without(loaded, stale)
    refusals, items, extruder_state = [], [], None
    for motor in motors:
        since = 0.0 if runs else last_restore(motor)
        if motor == 'E':
            line, extruder_state, refused = extruder_choice(args, settings, since)
        else:
            line, item, refused = axis_choice(args, MOTOR_AXES[motor], settings, since, runs,
                                              mk, loaded)
            if item:
                items.append(item)
        lines.append(line)
        if refused:
            refusals.append(line)
    checked = review.confirm(token, motors, items) if from_tune else None
    # Tune read these datasets before deciding to save. A changed winner or a missing
    # motor must cancel the whole write, just as it would with a manual REVIEW code.
    if runs is not None and checked.runs != expected:
        raise SystemExit(review.STALE)
    if checked and items:
        checked.check(loaded)
        checked.check(restart_settings(mk))
    if not from_tune and (args.dry_run or (not items and not extruder_state)):
        move_old_copies(mk, args.dry_run)
    if not items and not extruder_state and refusals:
        # the refusal is the failure: the display shows what to change, and the console
        # gets it once, as the failure (M118 from a detached run, stderr from a dry run)
        tell(mk, [line for line in lines if line != refusals[0]])
        raise SystemExit(refusals[0])
    if not items and not extruder_state:
        tell(mk, lines + ['Nothing to save, Klipper keeps running'])
    elif args.dry_run:
        check = review.ExtruderSave(extruder_state) if extruder_state else checked
        preview_edits(mk, register_writes(items, extruder_state), check)
        warnings = verify_save.warnings_for(items, checked, preview=True, mk=mk)
        tell(mk, warnings + lines + ['DRY_RUN=1: nothing written, Klipper keeps running'])
    elif checked:
        run_save(mk, items, extruder_state, lines, checked)
    else:
        run_save(mk, items, extruder_state, lines)
    return 0


def hearing_text(hearing: tmc.Hearing) -> str:
    return '%g kHz, weight %g%s' % (hearing.limit_hz / 1000, hearing.weight,
                                    ', skip' if hearing.skip else '')


def inaudible_refusal(state: dict, hearing: tmc.Hearing) -> 'str | None':
    """Why a stored extruder winner the hearing skips is not saved, or None."""
    combo = tmc.Chopper(**state['fields'])
    if hearing.skips(combo, tmc.DRIVERS[state['driver']]):
        # the action first: the display shows its first characters (failure_display)
        return ('re-run CHOPPER_EXTRUDER with AUDIBLE_KHZ=%g: SKIP_AUDIBLE skips its stored '
                'winner %s, which runs below %g kHz'
                % (hearing.limit_hz / 1000, combo.label(), hearing.limit_hz / 1000))
    return None


def spearman(xs: 'list[float]', ys: 'list[float]') -> float:
    def ranks(values):
        order = sorted(range(len(values)), key=values.__getitem__)
        result = [0.0] * len(values)
        i = 0
        while i < len(order):
            j = i
            while j + 1 < len(order) and values[order[j + 1]] == values[order[i]]:
                j += 1
            for k in range(i, j + 1):
                result[order[k]] = (i + j) / 2
            i = j + 1
        return result

    # Pearson over the ranks: exact also in the presence of ties
    rx, ry = ranks(xs), ranks(ys)
    n = len(xs)
    mx, my = sum(rx) / n, sum(ry) / n
    cov = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    vx = sum((a - mx) ** 2 for a in rx)
    vy = sum((b - my) ** 2 for b in ry)
    return cov / (vx * vy) ** 0.5 if vx and vy else 0.0


def run_compare(args) -> int:
    """Agreement between two datasets: winners, rank correlation, top overlap."""
    sides = []
    for path in (args.dataset_a, args.dataset_b):
        ds = Dataset.open(path)
        manifest = ds.manifest()
        driver = tmc.DRIVERS[manifest['driver']]
        aggregates = aggregate(ds, False, 0.25)
        if not aggregates:
            raise SystemExit('no successful measurements in %s' % path)
        hearing = tmc.Hearing.of(args, manifest)
        space = tmc.Space.recorded(manifest)
        ranked = rank(aggregates, driver, hearing, space)
        if not ranked:
            raise SystemExit('no measured combination in %s fits the tmc%s limits%s%s'
                             % (path, driver.name,
                                ' and the ranges of the dataset\'s last run' if space else '',
                                ' and SKIP_AUDIBLE' if hearing.skip else ''))
        winner = ranked[0]
        sides.append({'path': path, 'winner': winner, 'hearing': hearing,
                      'magnitudes': {a['chopper']: a['magnitude'] for a in ranked}})

    for tag, side in zip('AB', sides):
        print('%s: %s (%d combos)  winner %s -> %.1f'
              % (tag, side['path'], len(side['magnitudes']),
                 side['winner']['chopper'].label(), side['winner']['magnitude']))
    if sides[0]['hearing'] != sides[1]['hearing']:
        # each dataset ranks as its run heard: the winners may differ by that alone
        print('The winners are ranked under different hearing (A %s, B %s): pass --audible-khz, '
              '--audible-weight and --skip-audible to rank both alike'
              % tuple(hearing_text(side['hearing']) for side in sides))

    a, b = sides[0]['magnitudes'], sides[1]['magnitudes']
    common = sorted(set(a) & set(b), key=lambda c: (a[c], c.sort_key()))
    print('Common combos: %d' % len(common))
    if len(common) < 3:
        print('Too few common combos for correlation')
        return 0

    top = min(args.top, len(common))
    top_a = set(sorted(common, key=lambda c: (a[c], c.sort_key()))[:top])
    top_b = set(sorted(common, key=lambda c: (b[c], c.sort_key()))[:top])
    print('Spearman rank correlation: %.3f'
          % spearman([a[c] for c in common], [b[c] for c in common]))
    print('Top-%d overlap: %d/%d' % (top, len(top_a & top_b), top))
    print('Median magnitude scale B/A: %.2f'
          % statistics.median(b[c] / a[c] for c in common))
    return 0


def newest_dataset(bases=None) -> Path:
    """Most recently written dataset of any kind, for progress reporting."""
    candidates = [path for path in dataset_dirs(bases)
                  if (path / 'measurements.jsonl').is_file()]
    if not candidates:
        raise SystemExit('no datasets found')
    return candidates[-1]


def run_status(args) -> int:
    from datetime import timezone
    path = Path(args.dataset) if args.dataset else newest_dataset()
    ds = Dataset.open(path)
    manifest = ds.manifest()
    records = ds.records()
    moves = [r for r in records if r.get('kind') in ('move', 'speed')]
    ok = sum(valid_move(r) for r in moves)

    print('%s: %s %s, capture %s' % (path, manifest.get('search', manifest.get('mode', 'grid')),
                                     manifest.get('stepper', ''), manifest.get('capture', '?')))
    print('Measurements: %d ok, %d failed' % (ok, len(moves) - ok))
    if len(moves) < 2:
        return 0

    # pace over the recent window only, so pauses and resumed runs do not skew it
    recent = moves[-50:]
    last = datetime.fromisoformat(moves[-1]['ts'])
    elapsed = (last - datetime.fromisoformat(recent[0]['ts'])).total_seconds()
    rate = (len(recent) - 1) / elapsed if elapsed > 0 else 0
    print('Pace: %.1f s/move (last %d moves)' % (1 / rate if rate else 0, len(recent)))

    age = (datetime.now(timezone.utc) - last).total_seconds()
    if age > 120:
        print('Last measurement %dm ago — the run looks finished or stalled' % (age // 60))

    total = manifest.get('total_moves')
    if not total or not rate or manifest.get('cleanup_complete') or manifest.get('winner'):
        return 0
    from .collect import eta_text
    estimated = manifest.get('search') == 'descent' or manifest.get('validate')
    if len(moves) > total or (estimated and len(moves) == total):
        print('Reached the estimate of %d moves' % total)
        return 0
    eta = eta_text((total - len(moves)) / rate)
    if estimated:
        print('Progress: %d moves of an estimated %d, ETA %s' % (len(moves), total, eta))
    else:
        print('Progress: %d/%d (%d%%), ETA %s'
              % (len(moves), total, 100 * len(moves) // total, eta))
    return 0


def run_analyze(args) -> int:
    axis = getattr(args, 'axis', None)
    dataset = args.dataset or latest_dataset(axis=axis)
    ds = Dataset.open(dataset)
    manifest = ds.manifest()
    if axis and manifest.get('axis') != axis:
        from .collect import motor_label
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('drop DATASET= or MOTOR=: %s is a run of motor %s, not of motor %s'
                         % (dataset, motor_label(manifest.get('axis') or '?'), motor_label(axis)))
    if not isinstance(manifest.get('driver'), str) or manifest['driver'] not in tmc.DRIVERS:
        raise SystemExit('Cannot identify the driver in %s. Check the dataset.' % ds.manifest_path)
    driver = tmc.DRIVERS[manifest['driver']]
    demo = manifest.get('mode') == 'demo'
    if demo and (args.apply or args.save):
        raise SystemExit(DEMO_ADVICE)
    aggregates = aggregate(ds, args.recompute, args.trim)
    incomplete = validation_incomplete(manifest)
    if incomplete and not aggregates and any(row.get('kind') == 'move' for row in ds.records()):
        raise SystemExit(validation_advice(ds.root, manifest))
    if not aggregates and not args.dataset and not axis:
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('add MOTOR=A or MOTOR=B: the newest run, %s, has no successful '
                         'measurements. With MOTOR=, CHOPPER_ANALYZE takes the newest run of that '
                         'motor that has them' % Path(dataset).name)
    if not aggregates:
        raise SystemExit('no successful measurements in %s' % dataset)
    if incomplete and (args.apply or args.save):
        raise SystemExit(validation_advice(ds.root, manifest))
    hearing = tmc.Hearing.of(args, manifest)
    space = tmc.Space.recorded(manifest)
    ranked = rank(aggregates, driver, hearing, space)
    unloadable = sum(1 for a in aggregates if tmc.validate(a['chopper'], driver) is not None)
    if unloadable:
        print('%d measured combos are left out: Klipper would not load them on tmc%s'
              % (unloadable, driver.name))
    outside = sum(1 for a in aggregates if space and space.outside(a['chopper'])
                  and tmc.validate(a['chopper'], driver) is None)
    if outside:
        print('%d measured combos are left out: they are outside the ranges of the last run '
              'on this dataset, %s' % (outside, space.text()))
    if len(aggregates) - unloadable - outside > len(ranked):
        print('%d measured combos are left out: their chopper runs below %g kHz (SKIP_AUDIBLE)'
              % (len(aggregates) - unloadable - outside - len(ranked), hearing.limit_hz / 1000))
    if not ranked:
        raise SystemExit('no measured combination in %s fits the tmc%s limits%s%s'
                         % (dataset, driver.name,
                            ' and the ranges of the dataset\'s last run' if outside else '',
                            ' and SKIP_AUDIBLE' if hearing.skip else ''))

    steppers = measured_steppers(manifest)
    print('%s: %d configurations, driver tmc%s on %s\n'
          % (dataset, len(ranked), driver.name, ', '.join(steppers)))
    saved = manifest.get('winner')
    recorded = tmc.Chopper(saved['tbl'], saved['toff'], saved['hstrt'], saved['hend'],
                           saved.get('tpfd')) if saved else None
    entry = next((a for a in ranked if a['chopper'] == recorded), None)
    print_table(ranked, args.top, entry)

    title = 'tmc%s %s' % (driver.name, ', '.join(steppers))
    advice = None
    if demo:
        title += ' (DEMO measurements only, no recommendation)'
        advice = DEMO_ADVICE
    elif incomplete:
        title += ' (validation incomplete)'
        advice = validation_advice(ds.root, manifest)
    best = ranked[0]
    if recorded and not advice:
        require_winner_data(ds, manifest, recompute=args.recompute)
        validated = recorded
        if tmc.validate(validated, driver) is not None:
            print('\nThe winner recorded by the run, %s, is past the tmc%s limits: '
                  'recommending the best loadable combo instead' % (validated.label(), driver.name))
        elif hearing.skips(validated, driver):
            print('\nThe winner recorded by the run, %s, runs below %g kHz (SKIP_AUDIBLE): '
                  'recommending the best inaudible combo instead'
                  % (validated.label(), hearing.limit_hz / 1000))
        elif validated != best['chopper']:
            if entry is not None:
                print_selection(ranked, entry)
            print('\nKeeping the registers the run kept: %s (no combo was quieter than them '
                  'in each back-to-back round)' % validated.label() if manifest.get('kept')
                  else '\nUsing the winner recorded by the run: %s' % validated.label())
            best = entry or {'chopper': validated}
    if not args.no_html:
        path = args.html or str(Path(dataset) / 'report.html')
        summary = ('Measurements only', [advice]) if advice else _report_summary(manifest, best, ranked)
        write_report(ranked, driver, hearing, title, path, summary=summary,
                     selected=None if advice else best)
        print('\nReport: %s' % path)
    if advice:
        print('\n' + advice)
        return 0
    from .collect import AUTOTUNE_MEASURED, rail_snippet
    if manifest.get('autotune'):
        print('\nBest measured (not for saving: %s):\n' % AUTOTUNE_MEASURED)
    elif manifest.get('tune_comparison') is not None and not review.compared(manifest):
        note = '' if args.save else ' Keep your settings.'
        print('\nBest measured. Not compared with your registers.%s\n' % note)
    elif manifest.get('search') == 'grid' and manifest.get('validate') == 0 and not manifest.get('winner'):
        print('\nUnconfirmed ranking. No final comparison on this grid.\n')
    elif args.save and manifest.get('verification'):
        print('\nTune candidate. Checking Verify before saving.\n')
    else:
        print('\nRecommended for printer.cfg:\n')
    print(rail_snippet(driver, steppers, best['chopper']))
    if args.apply and not args.save:
        mk = Moonraker(args.url)
        run_apply(mk, driver.name, steppers, best['chopper'])
        # APPLY runs detached: the console sees nothing else of it
        tell(mk, [applied_line(mk, manifest, dataset, best['chopper'], args)])
    if args.save:
        from .cli import command_line
        from .collect import motor_label, tmc_sections
        axis = manifest['stepper'].rsplit('_', 1)[-1]
        run_save(Moonraker(args.url), [(manifest, best['chopper'])], lines=[save_line(
            'motor ' + motor_label(axis), best['chopper'], 'run ' + Path(dataset).name, False,
            command_line('tune', axis=axis),
            tmc_sections(driver.name, *steppers) if len(steppers) > 1 else '')])
    return 0
