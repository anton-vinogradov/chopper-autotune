"""Analysis phase: aggregate a dataset, rank configs, report, optionally apply the winner.

Works offline on a collected dataset; the printer is only needed for --apply.
"""
from __future__ import annotations

import configparser
import copy
import fnmatch
import functools
import glob
import hashlib
import json
import math
import os
import posixpath
import re
import statistics
import time
import zlib
from collections import Counter, defaultdict
from datetime import datetime
from pathlib import Path

from . import groups, jobs, parameters, review, tmc, verify_save
from .dataset import (NON_TUNING_MODES, Dataset, RESULTS_HOME, dataset_name_key,
                      disk_free_status, load_json, measured_steppers, move_combo, save_json,
                      valid_magnitude, valid_move, validation_incomplete, write_json, written)
from .klippy import ACCEL_SECTIONS, accel_command_chip
from .moonraker import Moonraker, MoonrakerError, UploadNotSent, check_upload_name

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
                candidates.append((path.is_symlink(), base_index, dataset_name_key(path.name), path))
    seen = set()
    found = []
    for _, _, _, path in sorted(candidates):
        resolved = path.resolve()
        if resolved not in seen:
            seen.add(resolved)
            found.append(path)
    return sorted(found, key=lambda path: (written(path), dataset_name_key(path.name)))


def validation_advice(path: Path, manifest: dict) -> str:
    from .collect import motor_label
    if manifest.get('cleanup_complete') is False:
        return ('run %s incomplete. Check the log and restore the driver settings before '
                'homing or repeating the run' % path.name)
    if _is_generic_manifest(manifest) and manifest.get('carriage'):
        return ('validation incomplete for run %s. Check the measurements and repeat '
                'CHOPPER_TUNE CARRIAGE=%s' % (path.name, manifest['carriage']))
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


def _is_generic_manifest(manifest: dict) -> bool:
    return bool(
        manifest.get('kinematics') == 'generic_cartesian'
        or manifest.get('motion') == 'generic_carriage'
        or manifest.get('carriage')
    )


def manifest_tmc_sections(manifest: dict) -> 'list[str]':
    steppers = measured_steppers(manifest)
    driver = str(manifest.get('driver') or '')
    expected = ['tmc%s %s' % (driver, s) for s in steppers]
    if not _is_generic_manifest(manifest):
        return expected
    raw = manifest.get('tmc_sections')
    if (isinstance(raw, list) and len(raw) == len(steppers)
            and all(isinstance(s, str) and s.strip() for s in raw)):
        cleaned = [s.strip() for s in raw]
        if all(
            ' '.join(sec.lower().split())
            == ' '.join(('tmc%s %s' % (driver, st)).lower().split())
            for sec, st in zip(cleaned, steppers)
        ):
            return cleaned
    return expected


def motor_runs(axis: str, runs: 'list[Path] | None' = None):
    """The (path, manifest) of each classic tuning run of the motor on `axis` among runs
    (default: all of them), newest first. A run stopped before its first measurement is
    skipped, named in the log."""
    from .collect import motor_label
    for path in reversed(dataset_dirs() if runs is None else runs):
        manifest = Dataset(path).search_manifest()
        if not manifest or _is_generic_manifest(manifest) or manifest['axis'] != axis:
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


_UNSET_URL = object()


def carriage_runs(carriage: str, runs: 'list[Path] | None' = None, *,
                  moonraker_url: object = _UNSET_URL):
    """The (path, manifest) of each generic_cartesian tuning run of `carriage`, newest first."""
    want_url = (
        groups.normalize_moonraker_url(moonraker_url)
        if moonraker_url is not _UNSET_URL else None
    )
    for path in reversed(dataset_dirs() if runs is None else runs):
        manifest = Dataset(path).search_manifest()
        if not manifest or not _is_generic_manifest(manifest) or manifest.get('carriage') != carriage:
            continue
        if (want_url is not None
                and groups.normalize_moonraker_url(manifest.get('moonraker_url')) != want_url):
            continue
        include_failures = validation_incomplete(manifest)
        if not manifest.get('winner') and not any(
                r.get('kind') == 'move' and (r.get('status') == 'ok' or include_failures)
                for r in Dataset(path).records()):
            print('carriage %s: skipping run %s: it has no measurements'
                  % (carriage, path.name))
            continue
        yield path, manifest


def latest_dataset(bases=None, axis: 'str | None' = None,
                   carriage: 'str | None' = None, *,
                   moonraker_url: object = _UNSET_URL) -> str:
    """The run ANALYZE takes without DATASET=: the newest one, or with MOTOR=/CARRIAGE= the
    newest run of that motor or generic_cartesian carriage."""
    if carriage:
        dirs = dataset_dirs(bases)
        if moonraker_url is not _UNSET_URL:
            for path, _ in carriage_runs(carriage, dirs, moonraker_url=moonraker_url):
                return str(path)
        for path, _ in carriage_runs(carriage, dirs):
            return str(path)
        manifests = [
            m for p in dirs
            for m in (Dataset(p).search_manifest(),)
            if isinstance(m, dict)
        ]
        if manifests and not any(_is_generic_manifest(m) for m in manifests):
            raise groups.ClassicGenericFlagsRefused(
                'drop CARRIAGE=: saved runs use classic kinematics '
                '(CARRIAGE= is for generic_cartesian only)'
            )
        raise SystemExit('tune carriage %s first: none of its tuning runs has measurements'
                         % carriage)
    if axis:
        from .collect import motor_label
        for path, _ in motor_runs(axis, dataset_dirs(bases)):
            return str(path)
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('tune motor %s first: none of its tuning runs has measurements'
                         % motor_label(axis))
    dirs = dataset_dirs(bases)
    if moonraker_url is not _UNSET_URL:
        want_url = groups.normalize_moonraker_url(moonraker_url)
        for path in reversed(dirs):
            man = Dataset(path).manifest()
            if man.get('mode') in NON_TUNING_MODES:
                continue
            if _is_generic_manifest(man):
                if groups.normalize_moonraker_url(man.get('moonraker_url')) == want_url:
                    return str(path)
            elif want_url == groups.DEFAULT_MOONRAKER_URL:
                return str(path)
    for path in reversed(dirs):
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
        raw_expected, stored, total = (ds.raw_completeness(manifest)
                                       if hasattr(ds, 'raw_completeness') else (False, 0, 0))
        if raw_expected:
            raise SystemExit(
                'Cannot recompute %s: raw capture was not stored '
                '(%d of %d raw captures stored in %s). '
                'Run CHOPPER_ANALYZE without RECOMPUTE=1 to use the recorded scores.'
                % (record.get('id', 'move'), stored, total, ds.root)
            )
        raise SystemExit(
            'RECOMPUTE=1 needs raw captures; dataset was collected with NO_RAW=1 (--no-raw). '
            'Run CHOPPER_ANALYZE without RECOMPUTE=1 to use the recorded scores.'
        )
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
            if len(steady) and _is_generic_manifest(manifest):
                from .collect import validate_generic_stream_window
                validate_generic_stream_window(data, steady, low, high)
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


def aggregate(ds: Dataset, recompute: bool, trim_fraction: float | None,
              *, max_iterations: 'int | None' = None) -> 'list[dict]':
    from .dataset import active_iteration_slots, retired_iteration_set
    groups = defaultdict(list)
    clicks = defaultdict(int)
    manifest = ds.manifest() if hasattr(ds, 'manifest') else {}
    retired = retired_iteration_set(manifest)
    allowed = (set(active_iteration_slots(max_iterations, retired))
               if max_iterations is not None else None)
    for record in ds.ranking_moves(recompute=recompute):
        iteration = record.get('iteration')
        if type(iteration) is int:
            if iteration in retired:
                continue
            if allowed is not None and iteration not in allowed:
                continue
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
    if _is_generic_manifest(manifest) and manifest.get('carriage'):
        label = 'Carriage ' + str(manifest['carriage'])
        if manifest.get('group_key'):
            label += ' (%s)' % manifest['group_key']
        info.append(label)
    elif manifest.get('axis'):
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
    comment = re.compile(r'^[ \t]*;.*|[ \t]*#.*|[ \t]+;.*')
    old = option_lines(text, section, lines)
    spilled_budget = Counter()
    for option, values in lines.items():
        target_notes = Counter(
            m[0].strip() for item in values
            for m in (comment.search(item.rstrip('\r\n')),) if m
        )
        # updated_options always writes one fresh line per option, so its first
        # inline comment stayed inline; only extra comments from duplicate lines
        # could have spilled onto standalone lines at the top of the section.
        max_spilled = max(0, sum(target_notes.values()) - (1 if values else 0))
        if not max_spilled:
            continue
        current_notes = Counter(
            m[0].strip() for item in old[option]
            for m in (comment.search(item.rstrip('\r\n')),) if m
        )
        missing_notes = target_notes - current_notes
        remaining = max_spilled
        for note, count in missing_notes.items():
            if remaining <= 0:
                break
            take = min(count, remaining)
            if take > 0:
                spilled_budget[note] += take
                remaining -= take
    first_untouched = next(
        (idx for idx, (name, _) in enumerate(entries) if name and name.lower() not in drop),
        len(entries),
    )
    spilled_indices = set()
    for idx in range(first_untouched):
        if not spilled_budget:
            break
        name, blk = entries[idx]
        if name is None and len(blk) == 1:
            note = blk[0].strip()
            if note and note[0] in '#;' and spilled_budget[note] > 0:
                spilled_indices.add(idx)
                spilled_budget[note] -= 1
                if spilled_budget[note] == 0:
                    del spilled_budget[note]
    body = [raw for idx, (name, blk) in enumerate(entries)
            if idx not in spilled_indices and not (name and name.lower() in drop)
            for raw in blk]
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


class AmbiguousConfig(SystemExit):
    """An [include] path cannot be resolved uniquely through Moonraker's file API."""


class ConfigParseError(SystemExit):
    """A config file cannot be parsed by configparser."""


def require_valid_target_names(*names: str):
    for name in names:
        try:
            check_upload_name(name)
        except MoonrakerError as error:
            raise SystemExit(str(error)) from None


def glob_takes(pattern: str, path: str, recursive: bool = True) -> bool:
    """Whether glob, as Klipper (recursive=False) or Kalico (recursive=True) calls it on an
    [include] pattern, takes the file at path; both are relative to the config folder."""
    def takes(parts, names):
        if not parts:
            return not names
        if parts[0] == '**' and recursive:
            return takes(parts[1:], names) or (bool(names) and not names[0].startswith('.')
                                               and takes(parts, names[1:]))
        part = '*' if parts[0] == '**' else parts[0]
        return bool(names) and fnmatch.fnmatchcase(names[0], part) \
            and (part.startswith('.') or not names[0].startswith('.')) \
            and takes(parts[1:], names[1:])
    return takes(pattern.split('/'), path.split('/'))


def config_chunks(listing: 'list[str]', read, name: str = 'printer.cfg',
                  stack: tuple = (), *, recursive: bool = True) -> 'list[tuple[str, str]]':
    """The config as Klipper/Kalico reads it (configfile.py): (file, text) in its order. Each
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
            if spec.startswith('/') or os.path.isabs(spec):
                raise AmbiguousConfig(
                    'Cannot resolve absolute [include %s] in %s safely through Moonraker. '
                    'Use a config-relative [include] path before saving or restoring.'
                    % (spec, name))
            joined = posixpath.join(posixpath.dirname(name), spec)
            if '..' in joined.split('/'):
                raise AmbiguousConfig(
                    'Cannot resolve [include %s] in %s safely through Moonraker '
                    '(".." can cross a symlink). Use a direct include path before '
                    'saving or restoring.' % (spec, name))
            if joined.split('/')[-1] not in ('', '.'):
                pattern = posixpath.normpath(joined)
                for taken in sorted(path for path in listing
                                    if glob_takes(pattern, path, recursive=recursive)):
                    chunks += config_chunks(listing, read, taken, stack + (name,), recursive=recursive)
        else:
            text.append(line)
    return chunks + [(name, '\n'.join(text))]


def resolve_config_chunks(listing: 'list[str]', read, mk=None) -> 'list[tuple[str, str]]':
    del mk
    klipper_chunks = config_chunks(listing, read, recursive=False)
    kalico_chunks = config_chunks(listing, read, recursive=True)
    if [n for n, _ in klipper_chunks] == [n for n, _ in kalico_chunks]:
        return klipper_chunks
    extra_files = {n for n, _ in kalico_chunks} - {n for n, _ in klipper_chunks}
    if not any(configparser.RawConfigParser.SECTCRE.search(
            '\n'.join(line.split('#', 1)[0] for line in read(n).splitlines()))
            for n in extra_files):
        return klipper_chunks
    raise AmbiguousConfig(
        'Cannot determine which files "**" includes in this firmware (Klipper and Kalico '
        'resolve "**" differently). Use explicit [include] paths before saving or restoring.')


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
            raise ConfigParseError('Cannot parse %s (%s). Check the section headers and includes.'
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
    return {name: read(name) for name, _ in resolve_config_chunks(listing, read, mk)}


def old_copies(mk, dry_run: bool = False,
               *, only: 'set[str] | None' = None) -> 'tuple[dict[str, tuple[str, str]], list[str], dict]':
    """The copies older versions left beside their files, each with its place in BACKUPS
    and its text; the console line about them; and how Klipper reads its sections once
    they are gone: {section: None when it goes, else {option: the value then, None for
    none}}, for the sections that change. dry_run: the line says the copies would move."""
    listing = mk.list_config_files()
    old = [name for name in listing
           if name.endswith(OLD_BACKUP_SUFFIX) and (only is None or name in only)]
    if not old:
        return {}, [], {}
    read = functools.lru_cache(maxsize=None)(mk.download_config)
    chunks = resolve_config_chunks(listing, read, mk)
    now = klipper_reads(chunks)
    without = klipper_reads(resolve_config_chunks([name for name in listing if name not in old], read, mk))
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


def raw_config_of_files(files: 'dict[str, str]') -> 'dict[str, dict[str, str]]':
    """Exact-case section mapping from active config files, matching Klipper's configfile.config."""
    if not files:
        return {}
    return {
        section: {option: value for option, (value, _) in options.items()}
        for section, (_, options) in klipper_reads(
            config_chunks(list(files), files.__getitem__)
        ).items()
    }


def files_are_generic_cartesian(files: 'dict[str, str]') -> bool:
    if not files:
        return False
    raw_cfg = raw_config_of_files(files)
    return groups.is_generic_cartesian({sec.lower(): opts for sec, opts in raw_cfg.items()})


def live_config_and_settings(mk) -> 'tuple[dict, dict]':
    if hasattr(mk, 'config_and_settings'):
        try:
            raw_cfg, loaded = mk.config_and_settings()
            return (
                raw_cfg if isinstance(raw_cfg, dict) else {},
                loaded if isinstance(loaded, dict) else {},
            )
        except Exception:
            pass
    try:
        loaded = mk.settings() if hasattr(mk, 'settings') else {}
    except Exception:
        loaded = {}
    return {}, (loaded if isinstance(loaded, dict) else {})


def generic_bindings_for_files(files: 'dict[str, str]') -> dict:
    if not files:
        return {}
    raw_cfg = raw_config_of_files(files)
    settings = {sec.lower(): opts for sec, opts in raw_cfg.items()}
    return groups.config_bindings_snapshot(settings, raw_cfg)


def _strip_raw_hardware_from_bindings(snap: dict) -> dict:
    if not isinstance(snap, dict) or not snap:
        return {}
    out = dict(snap)
    for key in ('xy_groups', 'z_groups'):
        src_map = snap.get(key)
        if isinstance(src_map, dict):
            out[key] = {
                gk: {k: v for k, v in entry.items() if k != 'raw_hardware'}
                for gk, entry in src_map.items()
                if isinstance(entry, dict)
            }
    return out


def _generic_live_vs_disk_mismatch(
        manifest: dict,
        live_settings: dict,
        live_raw_cfg,
        disk_settings: dict,
        disk_raw_cfg) -> 'str | None':
    if not isinstance(live_settings, dict) or not isinstance(disk_settings, dict):
        return None
    if not groups.is_generic_cartesian(live_settings) or not groups.is_generic_cartesian(disk_settings):
        return None
    live_snap = groups.config_bindings_snapshot(live_settings, live_raw_cfg)
    disk_snap = groups.config_bindings_snapshot(disk_settings, disk_raw_cfg)
    if not live_raw_cfg or not disk_raw_cfg:
        live_snap = _strip_raw_hardware_from_bindings(live_snap)
        disk_snap = _strip_raw_hardware_from_bindings(disk_snap)
    if live_snap != disk_snap:
        carriage = str(manifest.get('carriage') or '<name>')
        group_key = str(manifest.get('group_key') or carriage)
        return (
            'on-disk carriage, stepper, or driver pin bindings differ from loaded Klipper '
            'settings for %s; restart Klipper and repeat CHOPPER_TUNE CARRIAGE=%s'
            % (group_key, carriage)
        )
    return None


def verify_generic_restore_bindings(
        files: 'dict[str, str]',
        steps: list,
        *,
        loaded=None,
        live_raw_cfg=()) -> None:
    """Block BACKUP=1, ALL=1, and CURRENT=1 when carriage, stepper, or physical pin/bus
    bindings changed since the save (for example, swapping X and Z steppers or cs_pin)."""
    all_secs = sorted({
        str(s)
        for row in steps
        if isinstance(row, dict)
        for s in (row.get('sections') or {})
    })
    secs_label = ', '.join(all_secs) or 'recorded sections'
    cur_raw = raw_config_of_files(files)
    cur_settings = {sec.lower(): opts for sec, opts in cur_raw.items()}
    cur_is_gen = groups.is_generic_cartesian(cur_settings)
    cur_bindings = groups.config_bindings_snapshot(cur_settings, cur_raw) if cur_is_gen else {}

    for item in steps:
        if not isinstance(item, dict):
            continue
        rec_bindings = item.get('bindings')
        if isinstance(rec_bindings, dict) and rec_bindings:
            if not cur_is_gen or cur_bindings != rec_bindings:
                raise SystemExit(
                    'Config carriage, stepper, or driver pin bindings changed since the save. '
                    'Check %s before restoring. No files changed.'
                    % secs_label
                )

    if cur_is_gen:
        cur_layout = groups.inspect_kinematics(cur_settings, cur_raw)
        if cur_layout.config_errors:
            raise SystemExit(
                'fix generic_cartesian configuration issues before restoring (%s). '
                'No files changed.'
                % '; '.join(cur_layout.config_errors)
            )
        allowed_tmc_low = set()
        for grp in cur_layout.xy_groups:
            if grp.kind in ('single', 'coupled_rail', 'idex_primary', 'idex_dual') and not grp.config_issues:
                for drv in grp.drivers:
                    if drv.supported_driver and drv.tmc_section:
                        allowed_tmc_low.add(' '.join(drv.tmc_section.lower().split()))
        if (cur_layout.extruder is not None
                and cur_layout.extruder.supported_driver
                and cur_layout.extruder.tmc_section
                and not cur_layout.extruder.issues):
            allowed_tmc_low.add(' '.join(cur_layout.extruder.tmc_section.lower().split()))
        for sec in all_secs:
            if section_file(files, sec) is None:
                continue
            if ' '.join(sec.lower().split()) not in allowed_tmc_low:
                raise SystemExit(
                    'Refusing restore: [%s] is not bound to a supported X/Y carriage or '
                    'extruder on generic_cartesian. Check the config before restoring. '
                    'No files changed.' % sec
                )

    if isinstance(loaded, dict) and loaded and (cur_is_gen or groups.is_generic_cartesian(loaded)):
        if groups.is_generic_cartesian(loaded) != cur_is_gen:
            raise SystemExit(
                'Loaded Klipper kinematics differs from on-disk config files. '
                'Check %s before restoring. No files changed.'
                % secs_label
            )
        live_bindings = groups.config_bindings_snapshot(loaded, live_raw_cfg)
        cmp_cur = cur_bindings
        if not live_raw_cfg:
            live_bindings = _strip_raw_hardware_from_bindings(live_bindings)
            cmp_cur = _strip_raw_hardware_from_bindings(cmp_cur)
        if live_bindings != cmp_cur:
            raise SystemExit(
                'On-disk carriage, stepper, or driver pin bindings differ from the running '
                'Klipper configuration. Check %s before restoring. No files changed.'
                % secs_label
            )


def file_settings(listing: 'list[str]', read) -> dict:
    """The sections as Klipper reads these files (config_chunks): {section: {option: value}},
    lower-cased as in its settings."""
    return {section.lower(): {option: value for option, (value, _) in options.items()}
            for section, (_, options) in klipper_reads(config_chunks(listing, read)).items()}


def restart_config_and_settings(mk) -> 'tuple[dict[str, dict[str, str]], dict]':
    """Exact-case raw config and lower-cased settings of Klipper's next start once legacy
    copies are moved aside."""
    read = functools.lru_cache(maxsize=None)(mk.download_config)
    listing = [name for name in mk.list_config_files() if not name.endswith(OLD_BACKUP_SUFFIX)]
    reads = klipper_reads(resolve_config_chunks(listing, read, mk))
    raw_cfg = {
        section: {option: value for option, (value, _) in options.items()}
        for section, (_, options) in reads.items()
    }
    settings = {section.lower(): opts for section, opts in raw_cfg.items()}
    return raw_cfg, settings


def require_generic_disk_config(
        mk,
        *,
        action: str) -> 'tuple[dict[str, dict[str, str]], dict]':
    """Fail-closed read of on-disk printer.cfg and its [include] tree via Moonraker for
    generic_cartesian operations (Verify, Analyze APPLY=1, Save, Restore)."""
    if not hasattr(mk, 'list_config_files') or not hasattr(mk, 'download_config'):
        raise SystemExit(
            'Cannot verify on-disk printer.cfg via Moonraker before %s '
            '(Moonraker file listing unavailable). Check the Moonraker service and URL '
            '(--url / URL=), then retry.' % action
        )
    try:
        listing = list(mk.list_config_files())
    except (MoonrakerError, OSError, TypeError, ValueError) as exc:
        raise SystemExit(
            'Cannot verify on-disk printer.cfg via Moonraker before %s (%s). '
            'Check the Moonraker service, config root, and URL (--url / URL=), then retry.'
            % (action, ' '.join(str(exc).split()))
        ) from None
    if not listing or 'printer.cfg' not in listing:
        raise SystemExit(
            'Cannot verify on-disk printer.cfg via Moonraker before %s '
            '(printer.cfg is missing from Moonraker config root). '
            'Check Moonraker config_path and printer.cfg, then retry.' % action
        )
    try:
        disk_raw_cfg, disk_settings = restart_config_and_settings(mk)
    except (MoonrakerError, OSError) as exc:
        raise SystemExit(
            'Cannot read included config files via Moonraker before %s (%s). '
            'Check Moonraker and your [include] files, then retry.'
            % (action, ' '.join(str(exc).split()))
        ) from None
    if not disk_settings:
        raise SystemExit(
            'Cannot verify on-disk printer.cfg via Moonraker before %s '
            '(printer.cfg parsed to zero sections). Check printer.cfg, then retry.'
            % action
        )
    return disk_raw_cfg, disk_settings


def restart_settings(mk) -> dict:
    """file_settings of Klipper's next start, the old copies gone (move_old_copies). Klipper
    runs what it read at its last start: old copies it read then, copies moved since, or a
    file edited since set the two apart."""
    return restart_config_and_settings(mk)[1]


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
            if not RECORDED_TMC_SECTION_RE.fullmatch('[%s]' % section):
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


def _recorded_sections(record: dict) -> 'set[str]':
    secs = {s.lower() for s in (record.get('sections') or {})}
    for step in (record.get('history') or ()):
        if isinstance(step, dict):
            secs |= {s.lower() for s in (step.get('sections') or {})}
    return secs


def _raw_section_names(text: str) -> 'set[str]':
    found = set()
    for line in text.replace('\r\n', '\n').split('\n'):
        header = configparser.RawConfigParser.SECTCRE.match(line.split('#', 1)[0])
        if header and not header.group('header').startswith('include '):
            found.add(header.group('header').strip().lower())
    return found


def _old_copy_sections(mk, old_name: str) -> 'set[str]':
    read_raw = functools.lru_cache(maxsize=None)(mk.download_config)
    listing = mk.list_config_files()
    found = set()
    if old_name in listing:
        found |= _raw_section_names(read_raw(old_name))
    paired_cfg = old_name[:-len(OLD_BACKUP_SUFFIX)] + '.cfg'
    if paired_cfg in listing:
        found |= _raw_section_names(read_raw(paired_cfg))
    try:
        before_chunks = resolve_config_chunks(listing, read_raw, mk)
        if any(n == old_name for n, _ in before_chunks):
            without_one = {n for n, _ in resolve_config_chunks(
                [n for n in listing if n != old_name], read_raw, mk)}
            only_via_old = [(n, t) for n, t in before_chunks
                            if n == old_name or n not in without_one]
            found |= {sec.lower() for sec in klipper_reads(only_via_old)}
            _, _, stale_one = old_copies(mk, only={old_name})
            found |= {sec.lower() for sec in stale_one}
    except SystemExit:
        pass
    return found


def resolve_record_and_copies(mk, moves: dict) -> 'tuple[dict | None, dict, dict]':
    """Validate LAST_SAVE against BACKUPS or legacy beside-the-files copies, keeping
    independent left-behind legacy copies separate from the journal."""
    copies = backup_copies(mk)
    old = {name: text for name, (_, text) in moves.items()}
    raw = mk.download_config(LAST_SAVE, missing_ok=True)
    if raw is None:
        merged = dict(copies)
        for name, (new, text) in moves.items():
            if new in merged and merged[new] != text:
                raise SystemExit('Conflicting copies. Compare %s and %s before restoring.'
                                 % (name, new))
            merged[new] = text
        return None, merged, dict(moves)
    try:
        parsed = json.loads(raw)
    except ValueError:
        parsed = None
    want = parsed.get('copies') if isinstance(parsed, dict) else None
    if copies and isinstance(want, str) and want == copies_digest(copies):
        record = matching_record(mk, copies)
        if moves:
            rec_secs = _recorded_sections(record)
            has_layout = isinstance(record.get('layout'), dict)
            try:
                active_now = set(active_config_files(mk))
            except SystemExit:
                active_now = set()
            for old_name, (new, _text) in moves.items():
                if (new in copies
                        or (_old_copy_sections(mk, old_name) & rec_secs)
                        or (has_layout and old_name in active_now
                            and old_name not in record['layout'])):
                    matching_record(mk, {**copies, **old})
        return record, copies, {}
    record = matching_record(mk, {**copies, **old})
    merged = dict(copies)
    for name, (new, text) in moves.items():
        if new in merged and merged[new] != text:
            raise SystemExit('Conflicting copies. Compare %s and %s before restoring.'
                             % (name, new))
        merged[new] = text
    return record, merged, dict(moves)


def checked_copies(mk, moves: dict) -> tuple[dict | None, dict]:
    # Older records used the original names. Verify them before moving any copy.
    record, copies, _ = resolve_record_and_copies(mk, moves)
    return record, copies


def _parse_positive_amps(raw) -> 'float | None':
    try:
        amps = float(str(raw).strip())
    except (TypeError, ValueError):
        return None
    return amps if math.isfinite(amps) and amps > 0 else None


def _parse_nonneg_float(raw) -> 'float | None':
    try:
        val = float(str(raw).strip())
    except (TypeError, ValueError):
        return None
    return val if math.isfinite(val) and val >= 0 else None


def _parse_klipper_bool(raw) -> 'bool | None':
    if raw is None:
        return None
    return configparser.ConfigParser.BOOLEAN_STATES.get(str(raw).strip().lower())


def _parse_int_opt(raw) -> 'int | None':
    try:
        text = str(raw).strip()
        if not text:
            return None
        return int(text)
    except (TypeError, ValueError):
        return None


def _format_migration_origin(source_file: str, moves: dict, without_moves_files: set,
                             moved_names: str) -> str:
    if source_file in moves or source_file in without_moves_files:
        return source_file
    return '%s (included via %s)' % (source_file, moved_names)


def _migration_target_label(section: str) -> str:
    if TMC_SECTION_RE.fullmatch('[%s]' % section):
        return 'motor %s ([%s])' % (section_motor(section), section)
    return '[%s]' % section


def _detect_firmware_flavor(mk, loaded_cfg: dict) -> 'str | None':
    if isinstance(loaded_cfg, dict) and loaded_cfg:
        if 'danger_options' in loaded_cfg:
            return 'kalico'
        for sec, opts in loaded_cfg.items():
            if not (isinstance(sec, str) and sec.lower().startswith('tmc') and ' ' in sec
                    and isinstance(opts, dict) and 'run_current' in opts):
                continue
            if 'home_current' in opts or 'current_change_dwell_time' in opts:
                return 'kalico'
            model = sec.split()[0].lower()[3:]
            if model in ('2130', '2208', '2209', '2240', '5160'):
                return 'klipper'
    if type(mk).__module__.endswith('.moonraker') and hasattr(mk, '_request'):
        try:
            info = mk._request('GET', '/printer/info')
        except Exception:
            info = None
        if isinstance(info, dict):
            text = '%s %s' % (info.get('app', ''), info.get('software_version', ''))
            if 'kalico' in text.lower():
                return 'kalico'
            if 'klipper' in str(info.get('app', '')).lower():
                return 'klipper'
    return None


def require_migration_safe(mk, moves: dict, overrides: 'dict[str, str] | None' = None,
                           *, intended: 'dict[str, dict] | None' = None,
                           whole_files: bool = False,
                           allowed_tuning_motors: 'set[str] | None' = None,
                           defaults_only: bool = False):
    """Ensure legacy backup migration will not violate upload path rules, break a direct
    [include], drop a section or required option (including via transitive includes), or
    expose an invalid or unintentionally changed effective option."""
    overrides = overrides or {}
    if not moves and not (whole_files and overrides):
        return set()
    allowed_motors = set(allowed_tuning_motors or ())
    for old_name, (new_name, _) in moves.items():
        require_valid_target_names(old_name, new_name)
    read_before = functools.lru_cache(maxsize=None)(mk.download_config)
    read_after = lambda name: overrides[name] if name in overrides else read_before(name)
    before_listing = mk.list_config_files()
    before_set = set(before_listing)
    before_chunks = resolve_config_chunks(before_listing, read_before, mk)
    before_dangling = set()
    if whole_files:
        for b_name in dict.fromkeys(n for n, _ in before_chunks):
            for b_line in read_before(b_name).replace('\r\n', '\n').split('\n'):
                b_hdr = configparser.RawConfigParser.SECTCRE.match(b_line.split('#', 1)[0])
                if not (b_hdr and b_hdr.group('header').startswith('include ')):
                    continue
                b_spec = b_hdr.group('header')[8:].strip()
                if b_spec.startswith('/') or os.path.isabs(b_spec):
                    continue
                b_joined = posixpath.join(posixpath.dirname(b_name), b_spec)
                if glob.has_magic(b_joined) or b_joined.split('/')[-1] in ('', '.'):
                    continue
                b_target = posixpath.normpath(b_joined)
                if b_target not in before_set:
                    before_dangling.add(b_target)
    loaded_for_inc = mk.settings() if (whole_files and hasattr(mk, 'settings')) else {}
    has_live_settings = isinstance(loaded_for_inc, dict) and bool(loaded_for_inc)
    after_listing = sorted((before_set - set(moves)) | set(overrides))
    after_chunks = resolve_config_chunks(after_listing, read_after, mk)
    active_files = list(dict.fromkeys(name for name, _ in after_chunks))
    after_set = set(after_listing)
    for source_name in active_files:
        for line in read_after(source_name).replace('\r\n', '\n').split('\n'):
            header = configparser.RawConfigParser.SECTCRE.match(line.split('#', 1)[0])
            if not (header and header.group('header').startswith('include ')):
                continue
            spec = header.group('header')[8:].strip()
            if spec.startswith('/') or os.path.isabs(spec):
                raise AmbiguousConfig(
                    'Cannot resolve absolute [include %s] in %s safely through Moonraker. '
                    'Use a config-relative [include] path before saving or restoring.'
                    % (spec, source_name))
            joined = posixpath.join(posixpath.dirname(source_name), spec)
            if glob.has_magic(joined) or joined.split('/')[-1] in ('', '.'):
                continue
            target = posixpath.normpath(joined)
            if target not in after_set:
                if target in moves:
                    raise SystemExit(
                        'Cannot move %s into %s because %s has a direct [include %s] '
                        'that would fail on restart. Remove or update that [include] '
                        'line first.' % (target, BACKUPS[:-1], source_name, spec))
                if whole_files and (has_live_settings or target not in before_dangling):
                    raise SystemExit(
                        'Cannot replace %s from backup because %s has a direct [include %s] '
                        'targeting missing file %s, which would fail on restart. Restore %s '
                        'or update the backup copy first.'
                        % (source_name, source_name, spec, target, target))
    before_active_snapshot = {name for name, _ in before_chunks}
    without_moves_files = (
        {
            name for name, _ in resolve_config_chunks(
                [n for n in before_listing if n not in moves], read_before, mk)
        }
        if moves else set(before_active_snapshot)
    )
    dropped_paths = (before_active_snapshot - without_moves_files) | set(moves)
    active_moves = [name for name in dict.fromkeys(n for n, _ in before_chunks) if name in moves]
    if active_moves or (whole_files and overrides):
        before_reads = klipper_reads(before_chunks)
        after_reads = klipper_reads(after_chunks)
        intended_pairs = {
            (sec.lower(), opt.lower())
            for sec, opts in (intended or {}).items()
            for opt in opts
        }
        optional_tuning = {'driver_tbl', 'driver_toff', 'driver_hstrt', 'driver_hend', 'driver_tpfd'}
        pos_float_tmc = {'run_current', 'hold_current', 'sense_resistor', 'rref'}
        nonneg_float_tmc = {'stealthchop_threshold', 'coolstep_threshold', 'high_velocity_threshold'}
        int_tmc = {'microsteps', 'current_range', *optional_tuning}
        moved_names = ', '.join(active_moves)
        for section, (first_file, options) in before_reads.items():
            if section not in after_reads:
                if (whole_files and first_file in without_moves_files and first_file in overrides
                        and all(src in without_moves_files and src in overrides
                                for _, src in options.values())):
                    continue
                if not active_moves:
                    raise SystemExit(
                        'Cannot replace %s from backup because section [%s] would be '
                        'missing on restart. Update the backup copy or restore manually.'
                        % (first_file, section))
                source_file = (
                    first_file if first_file not in without_moves_files
                    else next((src for _, src in options.values() if src not in without_moves_files),
                              active_moves[0]))
                where = ('there' if source_file == moved_names
                         else 'in %s' % _format_migration_origin(
                             source_file, moves, without_moves_files, moved_names))
                raise SystemExit(
                    'Cannot move %s into %s because section [%s] is only defined %s and '
                    'would be missing on restart. Move [%s] into your active config file first.'
                    % (moved_names, BACKUPS[:-1], section, where, section))

            after_opts = after_reads[section][1]
            target = _migration_target_label(section)
            is_tmc = section.lower().startswith('tmc') and ' ' in section
            tmc_model = section.split()[0].lower()[3:] if is_tmc else ''
            tmc_driver = tmc.DRIVERS.get(tmc_model) if is_tmc else None
            sec_motor = (section_motor(section)
                         if TMC_SECTION_RE.fullmatch('[%s]' % section) else None)

            if is_tmc:
                for opt in [*pos_float_tmc, *nonneg_float_tmc, 'interpolate', *int_tmc]:
                    if opt not in after_opts:
                        continue
                    a_val, a_src = after_opts[opt]
                    valid = (
                        _parse_positive_amps(a_val) is not None if opt in pos_float_tmc
                        else _parse_nonneg_float(a_val) is not None if opt in nonneg_float_tmc
                        else _parse_klipper_bool(a_val) is not None if opt == 'interpolate'
                        else _parse_int_opt(a_val) is not None
                    )
                    if not valid:
                        before_note = ''
                        if opt in options:
                            b_val, b_src = options[opt]
                            b_origin = (b_src if not active_moves
                                        else _format_migration_origin(
                                            b_src, moves, without_moves_files, moved_names))
                            before_note = ' (was %s in %s)' % (b_val.strip(), b_origin)
                        if whole_files and (not active_moves or a_src in overrides):
                            raise SystemExit(
                                'Cannot replace %s from backup for %s: backup sets invalid %s '
                                '%r%s, which Klipper cannot parse on restart. Fix %s in the '
                                'backup copy or restore manually.'
                                % (a_src, target, opt, a_val.strip(), before_note, opt))
                        raise SystemExit(
                            'Cannot move %s into %s for %s: %s sets invalid %s %r%s, '
                            'which Klipper cannot parse on restart. Fix %s in %s first.'
                            % (moved_names, BACKUPS[:-1], target, a_src, opt,
                               a_val.strip(), before_note, opt, a_src))

            all_opts = list(dict.fromkeys([*options.keys(), *after_opts.keys()]))
            for option in all_opts:
                if (section.lower(), option.lower()) in intended_pairs:
                    continue

                if is_tmc and option in optional_tuning and tmc_driver is not None:
                    field = option.split('_', 1)[1]
                    default_reg = getattr(tmc_driver.default, field, None)
                    b_reg = (_parse_int_opt(options[option][0])
                             if option in options else default_reg)
                    a_reg = (_parse_int_opt(after_opts[option][0])
                             if option in after_opts else default_reg)
                    if b_reg == a_reg:
                        continue
                    if whole_files and (option not in options or options[option][1] in overrides):
                        continue
                    if (sec_motor in allowed_motors
                            and (not defaults_only or a_reg == default_reg)):
                        continue
                    b_desc = ('%s (in %s)' % (
                        options[option][0].strip(),
                        _format_migration_origin(options[option][1], moves,
                                                 without_moves_files, moved_names))
                              if option in options else '%s (Klipper default)' % default_reg)
                    a_desc = ('%s (in %s)' % (after_opts[option][0].strip(),
                                              after_opts[option][1])
                              if option in after_opts else '%s (Klipper default)' % default_reg)
                    fix_file = (after_opts[option][1] if option in after_opts
                                else after_reads[section][0])
                    raise SystemExit(
                        'Cannot move %s into %s for %s: %s would change from %s to %s '
                        'on restart. Set the intended %s in %s first.'
                        % (moved_names, BACKUPS[:-1], target, option, b_desc, a_desc,
                           option, fix_file))

                if is_tmc and option == 'interpolate':
                    b_bool = (_parse_klipper_bool(options['interpolate'][0])
                              if 'interpolate' in options else True)
                    a_bool = (_parse_klipper_bool(after_opts['interpolate'][0])
                              if 'interpolate' in after_opts else True)
                    if b_bool is not None and a_bool is not None:
                        if b_bool == a_bool:
                            continue
                        if whole_files and (
                                'interpolate' not in options
                                or options['interpolate'][1] in overrides):
                            continue
                        b_desc = ('%s (in %s)' % (
                            options['interpolate'][0].strip(),
                            _format_migration_origin(options['interpolate'][1], moves,
                                                     without_moves_files, moved_names))
                                  if 'interpolate' in options else 'True (Klipper default)')
                        a_desc = ('%s (in %s)' % (after_opts['interpolate'][0].strip(),
                                                  after_opts['interpolate'][1])
                                  if 'interpolate' in after_opts else 'True (Klipper default)')
                        fix_file = (after_opts['interpolate'][1]
                                    if 'interpolate' in after_opts else after_reads[section][0])
                        raise SystemExit(
                            'Cannot move %s into %s for %s: interpolate would change from '
                            '%s to %s on restart. Set the intended interpolate in %s first.'
                            % (moved_names, BACKUPS[:-1], target, b_desc, a_desc, fix_file))

                if is_tmc and option == 'hold_current':
                    b_run = (_parse_positive_amps(options['run_current'][0])
                             if 'run_current' in options else None)
                    a_run = (_parse_positive_amps(after_opts['run_current'][0])
                             if 'run_current' in after_opts else None)
                    b_hold = (_parse_positive_amps(options['hold_current'][0])
                              if 'hold_current' in options else b_run)
                    a_hold = (_parse_positive_amps(after_opts['hold_current'][0])
                              if 'hold_current' in after_opts else a_run)
                    if (b_hold is not None and a_hold is not None
                            and math.isclose(b_hold, a_hold, rel_tol=0.0, abs_tol=1e-9)):
                        continue
                    if whole_files and (
                            'hold_current' not in options
                            or options['hold_current'][1] in overrides):
                        continue
                    b_desc = ('%s (in %s)' % (
                        options['hold_current'][0].strip(),
                        _format_migration_origin(options['hold_current'][1], moves,
                                                 without_moves_files, moved_names))
                              if 'hold_current' in options else '%s (run_current)' % b_run)
                    a_desc = ('%s (in %s)' % (after_opts['hold_current'][0].strip(),
                                              after_opts['hold_current'][1])
                              if 'hold_current' in after_opts else '%s (run_current)' % a_run)
                    fix_file = (after_opts['hold_current'][1]
                                if 'hold_current' in after_opts else after_reads[section][0])
                    raise SystemExit(
                        'Cannot move %s into %s for %s: hold_current would change from '
                        '%s to %s on restart. Set the intended hold_current in %s first.'
                        % (moved_names, BACKUPS[:-1], target, b_desc, a_desc, fix_file))

                if option in options and option not in after_opts:
                    before_val, source_file = options[option]
                    if is_tmc and option in nonneg_float_tmc:
                        b_nonneg = _parse_nonneg_float(before_val)
                        if b_nonneg is not None and math.isclose(b_nonneg, 0.0, abs_tol=1e-9):
                            continue
                    if (whole_files and source_file in without_moves_files
                            and source_file in overrides):
                        sec_low = section.lower()
                        opt_low = option.lower()
                        if sec_low.startswith('stepper_') and opt_low == 'position_min':
                            b_pmin = _parse_nonneg_float(before_val)
                            if b_pmin is not None and math.isclose(b_pmin, 0.0, abs_tol=1e-9):
                                continue
                        if is_tmc and (
                            (tmc_model in ('2130', '2208', '2209', '5160')
                             and opt_low == 'sense_resistor')
                            or (tmc_model == '2240' and opt_low == 'rref')
                        ):
                            # Validated against the running Klipper/Kalico flavor below.
                            continue
                        raise SystemExit(
                            'Cannot replace %s from backup for %s: [%s] %s (%s in %s) is '
                            'missing from the backup copy and would be missing on restart. '
                            'Update the backup copy or restore manually.'
                            % (source_file, target, section, option,
                               before_val.strip(), source_file))
                    if source_file in without_moves_files and source_file in overrides:
                        raise SystemExit(
                            'Cannot replace %s from backup for %s: [%s] %s (%s in %s) is '
                            'missing from the backup copy and would be missing on restart. '
                            'Update the backup copy or restore manually.'
                            % (source_file, target, section, option,
                               before_val.strip(), source_file))
                    origin = _format_migration_origin(
                        source_file, moves, without_moves_files, moved_names)
                    raise SystemExit(
                        'Cannot move %s into %s for %s: [%s] %s (%s) is only defined in %s and '
                        'would be missing on restart. Set %s in your active config file first.'
                        % (moved_names, BACKUPS[:-1], target, section, option,
                           before_val.strip(), origin, option))

                if option in options and option in after_opts:
                    before_val, before_src = options[option]
                    after_val, after_src = after_opts[option]
                    if whole_files and (before_src in overrides or after_src in overrides):
                        continue
                    if is_tmc and option in pos_float_tmc:
                        b_num = _parse_positive_amps(before_val)
                        a_num = _parse_positive_amps(after_val)
                        same_val = (b_num is not None and a_num is not None
                                    and math.isclose(b_num, a_num, rel_tol=0.0, abs_tol=1e-9))
                    elif is_tmc and option in nonneg_float_tmc:
                        b_num = _parse_nonneg_float(before_val)
                        a_num = _parse_nonneg_float(after_val)
                        same_val = (b_num is not None and a_num is not None
                                    and math.isclose(b_num, a_num, rel_tol=0.0, abs_tol=1e-9))
                    elif is_tmc and option in int_tmc:
                        b_int = _parse_int_opt(before_val)
                        a_int = _parse_int_opt(after_val)
                        same_val = (b_int is not None and a_int is not None and b_int == a_int)
                    else:
                        same_val = before_val.strip() == after_val.strip()
                    if not same_val:
                        origin = _format_migration_origin(
                            before_src, moves, without_moves_files, moved_names)
                        raise SystemExit(
                            'Cannot move %s into %s for %s: %s would change from %s '
                            '(in %s) to %s (in %s) on restart. Set the intended %s '
                            'in %s first.'
                            % (moved_names, BACKUPS[:-1], target, option, before_val.strip(),
                               origin, after_val.strip(), after_src, option, after_src))
                elif not whole_files and option not in options and option in after_opts:
                    after_val, after_src = after_opts[option]
                    if is_tmc and option in nonneg_float_tmc:
                        a_nonneg = _parse_nonneg_float(after_val)
                        if a_nonneg is not None and math.isclose(a_nonneg, 0.0, abs_tol=1e-9):
                            continue
                    raise SystemExit(
                        'Cannot move %s into %s for %s: %s would be added as %s (in %s) '
                        'on restart. Check %s first.'
                        % (moved_names, BACKUPS[:-1], target, option,
                           after_val.strip(), after_src, after_src))

        if whole_files:
            loaded_cfg = mk.settings() if hasattr(mk, 'settings') else {}
            if not isinstance(loaded_cfg, dict):
                loaded_cfg = {}
            flavor = _detect_firmware_flavor(mk, loaded_cfg)
            has_printer_root = (
                'printer' in after_reads or 'printer' in before_reads or 'printer' in loaded_cfg
            )
            has_full_tmc = has_printer_root or any(
                'run_current' in opts
                for sec_name, (_, opts) in [*before_reads.items(), *after_reads.items()]
                if sec_name.lower().startswith('tmc') and ' ' in sec_name
            ) or any(
                isinstance(opts, dict) and 'run_current' in opts
                for sec_name, opts in loaded_cfg.items()
                if isinstance(sec_name, str) and sec_name.lower().startswith('tmc')
            )
            for a_sec, (a_first, a_opts) in after_reads.items():
                if not (a_sec.lower().startswith('tmc') and ' ' in a_sec):
                    continue
                a_model = a_sec.split()[0].lower()[3:]
                if a_model not in tmc.DRIVERS:
                    continue
                a_target = _migration_target_label(a_sec)
                b_opts = (before_reads.get(a_sec) or (None, {}))[1]
                for opt in [*pos_float_tmc, *nonneg_float_tmc, 'interpolate', *int_tmc]:
                    if opt not in a_opts:
                        continue
                    a_val, a_src = a_opts[opt]
                    if opt in pos_float_tmc:
                        num = _parse_positive_amps(a_val)
                        valid = (num is not None
                                 and (opt != 'rref' or a_model != '2240'
                                      or 12000.0 <= num <= 60000.0))
                    elif opt in nonneg_float_tmc:
                        valid = _parse_nonneg_float(a_val) is not None
                    elif opt == 'interpolate':
                        valid = _parse_klipper_bool(a_val) is not None
                    else:
                        valid = _parse_int_opt(a_val) is not None
                    if not valid:
                        before_note = ''
                        if opt in b_opts:
                            b_val, b_src = b_opts[opt]
                            b_origin = (b_src if not active_moves
                                        else _format_migration_origin(
                                            b_src, moves, without_moves_files, moved_names))
                            before_note = ' (was %s in %s)' % (b_val.strip(), b_origin)
                        raise SystemExit(
                            'Cannot replace %s from backup for %s: backup sets invalid %s '
                            '%r%s, which Klipper cannot parse on restart. Fix %s in the '
                            'backup copy or restore manually.'
                            % (a_src, a_target, opt, a_val.strip(), before_note, opt))
                has_spi_chain = 'chain_length' in a_opts or 'chain_position' in a_opts
                if 'chain_length' in a_opts and 'chain_position' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] chain_position is missing '
                        'from the backup copy while chain_length is set and would fail on '
                        'restart. Update the backup copy or restore manually.'
                        % (a_first, a_target, a_sec))
                if 'chain_position' in a_opts and 'chain_length' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] chain_length is missing '
                        'from the backup copy while chain_position is set and would fail on '
                        'restart. Update the backup copy or restore manually.'
                        % (a_first, a_target, a_sec))
                if a_model == '2240' and 'uart_pin' in a_opts and has_spi_chain:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] mixes uart_pin with SPI '
                        'chain options and would fail on restart. Update the backup copy or '
                        'restore manually.' % (a_first, a_target, a_sec))
                if not has_full_tmc and not has_spi_chain:
                    continue
                if a_model in ('2130', '2660', '5160') and 'cs_pin' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] cs_pin is missing from '
                        'the backup copy and would fail on restart. Update the backup copy '
                        'or restore manually.' % (a_first, a_target, a_sec))
                if a_model == '2240' and 'uart_pin' not in a_opts and 'cs_pin' not in a_opts:
                    missing_pin = 'cs_pin' if has_spi_chain else 'cs_pin or uart_pin'
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] %s is missing from '
                        'the backup copy and would fail on restart. Update the backup copy '
                        'or restore manually.' % (a_first, a_target, a_sec, missing_pin))
                if not has_full_tmc:
                    continue
                if a_model in ('2208', '2209') and 'uart_pin' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] uart_pin is missing from '
                        'the backup copy and would fail on restart. Update the backup copy '
                        'or restore manually.' % (a_first, a_target, a_sec))
                if 'run_current' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] run_current is missing '
                        'from the backup copy and would fail on restart. Update the backup '
                        'copy or restore manually.' % (a_first, a_target, a_sec))
                if a_model == '2660' and 'sense_resistor' not in a_opts:
                    raise SystemExit(
                        'Cannot replace %s from backup for %s: [%s] sense_resistor is missing '
                        'from the backup copy and would fail on restart. Update the backup '
                        'copy or restore manually.' % (a_first, a_target, a_sec))
                divergent_opt = ('rref' if a_model == '2240'
                                 else 'sense_resistor' if a_model in ('2130', '2208', '2209', '5160')
                                 else None)
                if divergent_opt and divergent_opt not in a_opts:
                    if flavor == 'kalico':
                        raise SystemExit(
                            'Cannot replace %s from backup for %s: [%s] %s is missing from '
                            'the backup copy and Kalico requires it on restart. Update the '
                            'backup copy or restore manually.'
                            % (a_first, a_target, a_sec, divergent_opt))
                    if flavor is None and has_printer_root:
                        raise SystemExit(
                            'Cannot replace %s from backup for %s: [%s] omits %s, which '
                            'Klipper defaults and Kalico requires on restart, and the '
                            'running firmware flavor could not be confirmed. Add %s to the '
                            'backup copy or restore manually.'
                            % (a_first, a_target, a_sec, divergent_opt, divergent_opt))
    return dropped_paths


def migrate_copies(mk, moves: dict, lines: list, record: dict | None,
                   overrides: 'dict[str, str] | None' = None,
                   *, intended: 'dict[str, dict] | None' = None,
                   whole_files: bool = False,
                   allowed_tuning_motors: 'set[str] | None' = None,
                   defaults_only: bool = False):
    """Keep a matching record usable under the new backup names."""
    if not moves:
        return
    from .collect import refuse_if_printing
    dropped_paths = require_migration_safe(
        mk, moves, overrides, intended=intended, whole_files=whole_files,
        allowed_tuning_motors=allowed_tuning_motors, defaults_only=defaults_only)
    if record:
        require_valid_target_names(LAST_SAVE)
    refuse_if_printing(mk, 'not touching the config')
    tell(mk, lines)
    for name, (new, text) in moves.items():
        # Upload first so a failed delete leaves both copies.
        mk.upload_config(new, text)
        mk.delete_config(name)
    if record:
        for entry in [record, *(record.get('history') or ())]:
            if isinstance(entry, dict) and isinstance(entry.get('layout'), dict):
                for old_name in dropped_paths:
                    entry['layout'].pop(old_name, None)
        record['copies'] = copies_digest(backup_copies(mk))
        if 'checksum' in record:
            from . import history
            record['checksum'] = history.checksum(record)
        mk.upload_config(LAST_SAVE, json.dumps(record, indent=1))


def move_old_copies(mk, dry_run: bool = False,
                    *, allowed_tuning_motors: 'set[str] | None' = None,
                    defaults_only: bool = False,
                    only: 'set[str] | None' = None) -> dict:
    """Move the copies older versions left beside their files into BACKUPS, after the
    console line about them (old_copies); dry_run: the line alone. Returns the sections
    Klipper reads otherwise once the copies are gone (old_copies)."""
    moves, line, stale = old_copies(mk, dry_run, only=only)
    if dry_run or not moves:
        tell(mk, line)
        return stale
    record, _ = checked_copies(mk, moves)
    migrate_copies(mk, moves, line, record, allowed_tuning_motors=allowed_tuning_motors,
                   defaults_only=defaults_only)
    return stale


def verify_all_active_files_match(mk, expected_files: 'dict[str, str]') -> None:
    """Re-verify the entire active [include] tree so concurrent edits to any included file
    (even one without TMC sections, such as printer.cfg when drivers live in drivers.cfg)
    stop the operation before writing remaining files or restarting Klipper."""
    if not expected_files:
        return
    if 'printer.cfg' not in expected_files or not hasattr(mk, 'list_config_files'):
        for fname, exp_text in expected_files.items():
            if mk.download_config(fname, missing_ok=True) != exp_text:
                raise SystemExit(
                    '%s changed during the operation. Check the files and the journal '
                    'before retrying or restarting Klipper.' % fname
                )
        return
    try:
        listing = list(mk.list_config_files())
    except (MoonrakerError, OSError, TypeError, ValueError) as exc:
        raise SystemExit(
            'Cannot re-verify active config files via Moonraker (%s). '
            'Check the files and the journal before retrying or restarting Klipper.'
            % ' '.join(str(exc).split())
        ) from None
    if 'printer.cfg' not in listing:
        raise SystemExit(
            'printer.cfg changed or disappeared during the operation. Check the files '
            'and the journal before retrying or restarting Klipper.'
        )
    omit = {
        name for name in listing
        if name.endswith(OLD_BACKUP_SUFFIX) and name not in expected_files
    }
    current = active_config_files(mk, omit) if omit else active_config_files(mk)
    if list(current) != list(expected_files):
        changed = sorted(set(current) ^ set(expected_files))
        target = ', '.join(changed) if changed else 'included config files'
        raise SystemExit(
            '%s changed during the operation. Check the files and the journal '
            'before retrying or restarting Klipper.' % target
        )
    for fname, exp_text in expected_files.items():
        if current.get(fname) != exp_text:
            raise SystemExit(
                '%s changed during the operation. Check the files and the journal '
                'before retrying or restarting Klipper.' % fname
            )


def upload_edit(mk, name, before, edited):
    """The owner might have edited the file while Moonraker was writing the backups."""
    if mk.download_config(name, missing_ok=True) != before:
        raise SystemExit('%s changed during the operation. Check the files and the journal '
                         'before retrying or restarting Klipper.' % name)
    mk.upload_config(name, edited)


def upload_edits(mk, originals: dict, edits: dict, *, check_active_tree: bool = False):
    """Stop on the first mismatch. When check_active_tree is True, re-verify all active
    [include] files before and after each upload. A preceding file may already be on the
    printer."""
    written = []
    written_map: 'dict[str, str]' = {}
    for name, text in edits.items():
        try:
            if check_active_tree:
                verify_all_active_files_match(mk, dict(originals, **written_map))
            upload_edit(mk, name, originals[name], text)
        except (MoonrakerError, SystemExit) as error:
            raise type(error)('%s Confirmed config uploads: %s. Check %s before restarting Klipper.'
                              % (error, ', '.join(written) or 'none', name)) from error
        written.append(name)
        written_map[name] = text
    if check_active_tree:
        verify_all_active_files_match(mk, dict(originals, **edits))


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
            verify_all_active_files_match(mk, originals)
            mk.upload_config(name, text)
            wrote = True
        if copies_digest(backup_copies(mk)) != journal['copies']:
            raise SystemExit('Backup copies changed during Save. Check the config and %s '
                             'before retrying or restarting Klipper.' % LAST_SAVE)
        verify_all_active_files_match(mk, originals)
        if checked and not backups:
            checked.consume()
        history.write_record(mk, journal, 'open')
        verify_all_active_files_match(mk, originals)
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


def _select_migration_copies(mk, writes) -> 'tuple[dict, list[str]]':
    all_moves, all_migration, _ = old_copies(mk)
    if not all_moves:
        return {}, []
    record, _, record_moves = resolve_record_and_copies(mk, all_moves)
    if record is not None and record_moves:
        return all_moves, all_migration
    open_layout = (record.get('layout')
                   if record is not None and record.get('status') != 'closed'
                   and isinstance(record.get('layout'), dict) else {})
    read_raw = functools.lru_cache(maxsize=None)(mk.download_config)
    listing = mk.list_config_files()
    before_chunks = resolve_config_chunks(listing, read_raw, mk)
    without_all = active_config_files(mk, all_moves)
    written_sections = {section.lower() for section, _ in writes}
    target_files = {
        section_file(without_all, section)
        for section, _ in writes
        if without_all
    } - {None}
    selected = set()
    for old_name, entry in all_moves.items():
        paired_cfg = old_name[:-len(OLD_BACKUP_SUFFIX)] + '.cfg'
        without_one = set(n for n, _ in resolve_config_chunks(
            [n for n in listing if n != old_name], read_raw, mk))
        only_via_old = [(n, t) for n, t in before_chunks if n == old_name or n not in without_one]
        defined_by_old = {sec.lower() for sec in klipper_reads(only_via_old)}
        _, _, stale_one = old_copies(mk, only={old_name})
        touched = defined_by_old | {sec.lower() for sec in stale_one}
        if paired_cfg in target_files or (touched & written_sections):
            selected.add(old_name)
            continue
        if old_name in open_layout:
            continue
        try:
            require_migration_safe(mk, {old_name: entry})
        except SystemExit:
            continue
        selected.add(old_name)
    if selected == set(all_moves):
        return all_moves, all_migration
    if not selected:
        return {}, []
    moves, migration, _ = old_copies(mk, only=selected)
    return moves, migration


def _select_empty_save_migration_copies(mk, motors: str) -> 'set[str]':
    all_moves, _, _ = old_copies(mk)
    if not all_moves:
        return set()
    allowed = set(motors)
    record, _, record_moves = resolve_record_and_copies(mk, all_moves)
    if record is not None and record_moves:
        if allowed == {'A', 'B', 'E'}:
            require_migration_safe(mk, all_moves, allowed_tuning_motors=allowed)
            return set(all_moves)
        try:
            require_migration_safe(mk, all_moves, allowed_tuning_motors=allowed)
        except SystemExit:
            return set()
        return set(all_moves)
    open_layout = (record.get('layout')
                   if record is not None and record.get('status') != 'closed'
                   and isinstance(record.get('layout'), dict) else {})
    selected = set()
    for old_name, entry in all_moves.items():
        touched_motors = {
            section_motor(s) for s in _old_copy_sections(mk, old_name)
            if TMC_SECTION_RE.fullmatch('[%s]' % s)
        }
        if old_name in open_layout and not (touched_motors & allowed):
            continue
        try:
            require_migration_safe(mk, {old_name: entry}, allowed_tuning_motors=allowed)
        except SystemExit:
            if touched_motors & allowed:
                if not (touched_motors - allowed):
                    raise
                require_migration_safe(mk, {old_name: entry},
                                       allowed_tuning_motors={'A', 'B', 'E'})
            continue
        selected.add(old_name)
    if selected:
        sub_moves, _, _ = old_copies(mk, only=selected)
        try:
            require_migration_safe(mk, sub_moves, allowed_tuning_motors=allowed)
        except SystemExit:
            if allowed == {'A', 'B', 'E'}:
                raise
            return set()
    return selected


def plan_edits(mk, writes, checked, *,
               initial_files: 'dict[str, str] | None' = None,
               initial_moves: 'tuple[dict, list[str]] | None' = None):
    """Use the same files, parser and section checks for preview and Save."""
    if initial_files is not None:
        verify_all_active_files_match(mk, initial_files)
        moves, migration = (
            initial_moves if initial_moves is not None else _select_migration_copies(mk, writes)
        )
        files = dict(initial_files)
    else:
        moves, migration = _select_migration_copies(mk, writes)
        files = active_config_files(mk, moves) if moves else active_config_files(mk)
    if not files:
        raise SystemExit('could not read printer.cfg via Moonraker')
    raw_cfg = raw_config_of_files(files)
    settings = {sec.lower(): opts for sec, opts in raw_cfg.items()}
    if checked:
        if isinstance(checked, review.ReviewedSave):
            checked.check(settings, raw_config=raw_cfg)
        else:
            checked.check(settings)
    originals = dict(files)
    edited, record, expected = [], {}, {}
    for section, options in writes:
        edit_targets = ({k: v for k, v in files.items() if not k.endswith(OLD_BACKUP_SUFFIX)}
                        if moves != old_copies(mk)[0] else files)
        name = section_file(edit_targets, section)
        if name is None:
            raise SystemExit('section [%s] not found in any config file' % section)
        before = option_lines(originals[name], section, options)
        record.setdefault(section, {}).update(
            {option: {'before': before[option], 'saved': value} for option, value in options.items()})
        expected.setdefault(section, {}).update(options)
        files[name] = updated_options(files[name], section, options)
        if name not in edited:
            edited.append(name)

    for name in edited:
        require_valid_target_names(name, backup_name(name),
                                   'chopper-autotune/originals/' + name + '.bak')
    require_migration_safe(mk, moves, files, intended=expected)
    require_valid_target_names(LAST_SAVE)
    verify_edited_settings(originals, files, expected)
    return originals, {name: files[name] for name in edited}, record, moves, migration


def preview_edits(mk, writes, checked) -> dict:
    from . import history
    _, _, _, moves, _ = plan_edits(mk, writes, checked)
    record, _ = checked_copies(mk, moves)
    history.ensure_finished(record)
    return moves


def _persist(mk, writes: 'list[tuple[str, dict[str, str]]]', what: str, lines: 'list[str]' = (),
             checked: review.ReviewedSave | review.MeasurementSave | review.ExtruderSave | None = None,
             *, restored: 'list[str] | tuple[str, ...]' = (),
             log_line: 'str | None' = None,
             initial_files: 'dict[str, str] | None' = None,
             initial_moves: 'tuple[dict, list[str]] | None' = None,
             selected_url: 'str | None' = None):
    """Write options (driver_*, run_current) into config sections through the Moonraker
    files API. Plan edits in memory before moving old copies. Back up every file and
    write LAST_SAVE before uploading the edits and restarting Klipper. A failure mid-upload
    can leave files from different items out of sync, but the originals and the record are
    already written by that point. lines: what the console gets once every edit applies,
    before the first upload of the save."""
    from . import history, jobs
    from .collect import refuse_if_printing
    jobs.finish_measurement()
    jobs.raise_if_stopped()
    refuse_if_printing(mk, 'not touching the config')
    eff_url = selected_url if selected_url is not None else getattr(mk, 'url', None)
    originals, edits, record, moves, migration = plan_edits(
        mk, writes, checked, initial_files=initial_files, initial_moves=initial_moves
    )
    is_gen_target = files_are_generic_cartesian(originals)
    only_u = eff_url if is_gen_target else None
    previous = None
    if moves:
        previous, _ = checked_copies(mk, moves)
        history.ensure_finished(previous)
    from . import summary
    try:
        if checked is None:
            review.invalidate(only_url=only_u)
        if moves:
            if checked:
                checked.consume()
                checked = None  # Migration itself can change the printer's files.
            intended = {}
            for section, options in writes:
                intended.setdefault(section, {}).update(options)
            migrate_copies(mk, moves, migration, previous, edits, intended=intended)
        journal, backups, copies = history.prepare_save(mk, originals, record, edits)
        refuse_if_printing(mk, 'not touching the config')
        history._clear_stale_plans(only_url=only_u)
        history.preview_path().unlink(missing_ok=True)
        if log_line:
            print(log_line)
        tell(mk, lines)
        save_backups_and_journal(mk, originals, backups, journal, copies, checked)
        upload_edits(mk, originals, edits, check_active_tree=True)
        verify_all_active_files_match(mk, dict(originals, **edits))
        if restored:
            if is_gen_target:
                _record_restore(list(restored), files=originals, moonraker_url=eff_url)
            else:
                _record_restore(list(restored), files=originals)
        mk.gcode('RESTART')
    except BaseException:
        summary.invalidate_safely()
        raise
    print('\nSaved %s to %s. Copies of these files from before the save are in %s. '
          'Klipper is restarting' % (what, ', '.join(edits), BACKUPS[:-1]))
    summary.refresh_safely(summary.post_write_settings(dict(originals, **edits)),
                           settings_source='post_write')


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
                 autotune: 'str | None' = None,
                 manifest: 'dict | None' = None,
                 raw_config=(),
                 live_guard: 'dict | None' = None,
                 require_live_guard: bool = False) -> 'str | None':
    """Why registers may not be written into [tmc<driver_name> <stepper>] of each of the
    steppers, None when they may: the motor's drivers, a rail's all of them (rail_mismatch).
    fields: the registers, when they are known; autotune: the klipper_tmc_autotune goal the
    result was measured under. A combo Klipper refuses at load keeps it from starting, and
    the undo macros live inside Klipper."""
    from .collect import (autotune_goal, autotune_refusal, measured_under_autotune,
                          tmc_sections)
    is_gen = manifest is not None and _is_generic_manifest(manifest)
    if fields is not None:
        why = tmc.validate(tmc.Chopper(**fields), tmc.DRIVERS.get(driver_name))
        if why:
            secs_text = (
                ' and '.join('[%s]' % s for s in manifest_tmc_sections(manifest))
                if is_gen else tmc_sections(driver_name, *steppers)
            )
            return 'refusing to save %s to %s: %s' % (
                tmc.Chopper(**fields).label(), secs_text, why
            )
    if is_gen:
        why, _layout, _grp = groups.generic_manifest_topology_mismatch(
            manifest,
            settings,
            raw_config,
            live_guard=live_guard,
            require_live_guard=require_live_guard,
        )
    else:
        why = rail_mismatch(settings, list(steppers), driver_name)
    if why:
        return why
    managed = [stepper for stepper in steppers if autotune_goal(settings, stepper) is not None]
    if managed:
        return autotune_refusal(driver_name, *managed, settings=settings)
    if autotune:
        return measured_under_autotune(driver_name, *steppers)
    return None


def fixed_tpfd_refusal(manifest: dict, fields: 'dict | None' = None,
                       *views: dict, ds: 'Dataset | None' = None) -> 'str | None':
    """Refuse saving a TPFD-capable driver dataset when run mode, move records, or
    selected registers disagree on fixed vs swept TPFD, or when post-homing fixed
    TPFD was not confirmed or differs from the config."""
    from . import collect
    driver_name = manifest.get('driver')
    driver = tmc.DRIVERS.get(driver_name) if isinstance(driver_name, str) else None
    if driver is None or not driver.has_tpfd:
        return None
    chosen = fields if fields is not None else manifest.get('winner')
    saved_winner = manifest.get('winner')
    ranges = manifest.get('ranges')
    if not isinstance(chosen, dict) and not isinstance(ranges, dict) and ds is None:
        return None
    steppers = measured_steppers(manifest)
    raw_axis = manifest.get('axis')
    axis = (raw_axis if isinstance(raw_axis, str) and raw_axis
            else steppers[0].rsplit('_', 1)[-1].rstrip('0123456789') or steppers[0])
    target_label = (
        ('carriage ' + str(manifest['carriage']))
        if _is_generic_manifest(manifest) and manifest.get('carriage')
        else ('motor ' + collect.motor_label(axis))
    )
    if isinstance(ranges, dict):
        tpfd_range = ranges.get('tpfd')
        if tpfd_range is None:
            for cand in (saved_winner, chosen):
                if isinstance(cand, dict) and cand.get('tpfd') is not None:
                    return ('tune %s again: dataset mixes fixed-TPFD range with swept '
                            'TPFD=%s result on %s; inspect measurements with CHOPPER_ANALYZE'
                            % (target_label, cand.get('tpfd'), ', '.join(steppers)))
        else:
            if (not isinstance(tpfd_range, list) or len(tpfd_range) != 2
                    or any(type(v) is not int for v in tpfd_range)
                    or not (0 <= tpfd_range[0] <= tpfd_range[1] <= 15)):
                return ('tune %s again: dataset has invalid TPFD range %r on %s; '
                        'inspect measurements with CHOPPER_ANALYZE'
                        % (target_label, tpfd_range, ', '.join(steppers)))
            for cand in (saved_winner, chosen):
                if not isinstance(cand, dict):
                    continue
                c_tpfd = cand.get('tpfd')
                if type(c_tpfd) is not int or not (tpfd_range[0] <= c_tpfd <= tpfd_range[1]):
                    shown = 'fixed TPFD' if c_tpfd is None else 'TPFD=%r' % (c_tpfd,)
                    return ('tune %s again: dataset swept TPFD=%d:%d, but result uses '
                            '%s on %s; inspect measurements with CHOPPER_ANALYZE'
                            % (target_label, tpfd_range[0], tpfd_range[1],
                               shown, ', '.join(steppers)))
        if ds is not None:
            try:
                space = tmc.Space.recorded(manifest)
            except (KeyError, TypeError, ValueError):
                return ('tune %s again: dataset has invalid search ranges on %s; '
                        'inspect measurements with CHOPPER_ANALYZE'
                        % (target_label, ', '.join(steppers)))
            if space is not None:
                try:
                    collect.check_dataset_tpfd_records(ds, space, driver)
                except SystemExit:
                    return ('tune %s again: dataset records mix fixed and swept TPFD '
                            'modes on %s; inspect measurements with CHOPPER_ANALYZE'
                            % (target_label, ', '.join(steppers)))
        if tpfd_range is not None:
            return None
    else:
        move_modes: 'set[bool]' = set()
        if ds is not None:
            for row in ds.moves():
                r_tpfd = row.get('tpfd')
                if r_tpfd is not None and (type(r_tpfd) is not int or not (0 <= r_tpfd <= 15)):
                    return ('tune %s again: dataset has invalid TPFD=%r in move records '
                            'on %s; inspect measurements with CHOPPER_ANALYZE'
                            % (target_label, r_tpfd, ', '.join(steppers)))
                move_modes.add(r_tpfd is not None)
            if len(move_modes) > 1:
                return ('tune %s again: dataset records mix fixed and swept TPFD '
                        'modes on %s; inspect measurements with CHOPPER_ANALYZE'
                        % (target_label, ', '.join(steppers)))
        cand_modes: 'set[bool]' = set()
        for cand in (saved_winner, chosen):
            if isinstance(cand, dict):
                c_tpfd = cand.get('tpfd')
                if c_tpfd is not None and (type(c_tpfd) is not int or not (0 <= c_tpfd <= 15)):
                    return ('tune %s again: dataset has invalid TPFD=%r result on %s; '
                            'inspect measurements with CHOPPER_ANALYZE'
                            % (target_label, c_tpfd, ', '.join(steppers)))
                cand_modes.add(c_tpfd is not None)
        combined_modes = cand_modes | move_modes
        if not combined_modes:
            return None
        if len(combined_modes) > 1:
            return ('tune %s again: dataset records mix fixed and swept TPFD '
                    'modes on %s; inspect measurements with CHOPPER_ANALYZE'
                    % (target_label, ', '.join(steppers)))
        if True in combined_modes:
            return None
    confirmed = manifest.get('confirmed_rail_tpfd')
    if (not isinstance(confirmed, dict)
            or set(confirmed) != set(steppers)
            or any(type(v) is not int or not (0 <= v <= 15) for v in confirmed.values())):
        return ('tune %s again: run does not confirm post-homing fixed TPFD for %s; '
                'inspect measurements with CHOPPER_ANALYZE'
                % (target_label, ', '.join(steppers)))
    expected = {s: confirmed[s] for s in steppers}
    for view in views:
        if not isinstance(view, dict):
            continue
        for stepper, tmc_sec in zip(steppers, manifest_tmc_sections(manifest)):
            section = view.get(tmc_sec) if tmc_sec in view else view.get(tmc_sec.lower())
            if not isinstance(section, dict):
                continue
            raw = section.get('driver_tpfd')
            try:
                actual = driver.default.tpfd if raw is None else int(str(raw).strip())
            except (TypeError, ValueError):
                actual = None
            if actual != expected[stepper]:
                shown = 'invalid (%r)' % raw if actual is None else 'TPFD=%d' % actual
                return ('tune %s again or set driver_TPFD: %d on %s: run measured '
                        'fixed TPFD=%d, config has %s'
                        % (target_label, expected[stepper], stepper,
                           expected[stepper], shown))
    return None


def shares_enable(settings: dict, stepper: str) -> bool:
    """No enable_pin of its own (none, or one another stepper uses): Klipper switches such
    a driver off with toff=0 and puts its config toff back at every enable (tmc.py)."""
    def pin(name):
        sec = settings.get(name) if name in settings else settings.get(name.lower())
        value = (sec or {}).get('enable_pin')
        return value.strip().lstrip('!^~').strip() if isinstance(value, str) else None
    own = pin(stepper)
    low = stepper.lower()
    return not own or any(
        pin(name) == own for name in settings if isinstance(name, str) and name.lower() != low
    )


def run_apply(mk, driver_name: str, steppers: 'list[str]', chopper: tmc.Chopper, *,
              manifest: 'dict | None' = None,
              selected_url: 'str | None' = None):
    """Set a combo live (SET_TMC_FIELD), not persisted, into every driver of the motor's rail.
    The motors go on first, in a request of their own (see collect.wake_stepper): toff
    written to a motor Klipper counts as off energizes it, and Klipper's own enable would
    then put its config toff back."""
    from .collect import _quote_stepper_arg, _tmc_cmd_stepper, refuse_if_printing
    if manifest and _is_generic_manifest(manifest):
        eff_url = selected_url if selected_url is not None else getattr(mk, 'url', None)
        groups.reject_moonraker_url_secrets(eff_url)
        if eff_url is not None or manifest.get('moonraker_url') is not None:
            url_why = groups.generic_moonraker_url_mismatch(
                manifest, eff_url, action='CHOPPER_ANALYZE APPLY=1'
            )
            if url_why:
                raise groups.GenericCartesianMotionBlocked(url_why)
        groups.verify_generic_manifest_socket_matches_moonraker(manifest, mk, eff_url)
    refuse_if_printing(mk, 'not touching the drivers')
    tmc_sections: 'list[str] | None' = None
    guard_expected_hex: 'str | None' = None
    if manifest and _is_generic_manifest(manifest):
        raw_cfg, settings = live_config_and_settings(mk)
        if not groups.is_generic_cartesian(settings):
            kin = str((settings.get('printer') or {}).get('kinematics') or 'classic')
            raise SystemExit(
                'cannot apply generic_cartesian dataset onto %s kinematics' % kin
            )
        live_guard = mk.guard_status() if hasattr(mk, 'guard_status') else None
        why, layout, grp = groups.generic_manifest_topology_mismatch(
            manifest,
            settings,
            raw_cfg,
            live_guard=live_guard,
            require_live_guard=True,
        )
        if not why:
            disk_raw_cfg, disk_settings = require_generic_disk_config(
                mk, action='CHOPPER_ANALYZE APPLY=1'
            )
            why, _d_layout, _d_grp = groups.generic_manifest_topology_mismatch(
                manifest,
                disk_settings,
                disk_raw_cfg,
            )
            if not why:
                why = _generic_live_vs_disk_mismatch(
                    manifest, settings, raw_cfg, disk_settings, disk_raw_cfg
                )
        if why:
            raise SystemExit(why)
        tmc_steppers = [d.tmc_command_stepper or '' for d in grp.drivers]
        tmc_sections = [d.tmc_section or '' for d in grp.drivers]
        guard_expected_hex = groups.encode_expected_xy_steppers(
            groups.expected_xy_steppers_spec(layout)
        )
    else:
        settings = mk.settings()
        if manifest and groups.is_generic_cartesian(settings):
            raise SystemExit(
                'cannot apply classic dataset onto a generic_cartesian printer'
            )
        why = rail_mismatch(settings, steppers, driver_name)
        if why:
            raise SystemExit(why)
        tmc_steppers = [_tmc_cmd_stepper(s) for s in steppers]
    mk.gcode('\n'.join(
        'SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % _quote_stepper_arg(stepper)
        for stepper in steppers
    ))
    apply_rail(
        mk,
        settings,
        steppers,
        chopper,
        tmc_steppers=tmc_steppers,
        tmc_sections=tmc_sections,
        guard_expected_hex=guard_expected_hex,
        label=(
            'carriage ' + str(manifest['carriage'])
            if manifest and manifest.get('carriage') else None
        ),
    )
    for stepper in steppers:
        if not shares_enable(settings, stepper):
            continue
        save_hint = (
            'CHOPPER_SAVE CARRIAGE=%s REVIEW=<code> keeps the whole set'
            % manifest['carriage']
            if manifest and manifest.get('carriage')
            else 'SAVE=1 keeps the whole set'
        )
        warning = ('WARNING: %s has no enable pin of its own: at the next motors off and on '
                   'Klipper puts toff back to the config value and keeps the other applied '
                   'registers; %s' % (stepper, save_hint))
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
    is_gen = _is_generic_manifest(manifest)
    subject = (
        'Carriage %s' % manifest['carriage']
        if is_gen and manifest.get('carriage')
        else 'Motor %s' % motor_label(manifest['axis'])
    )
    line = ('%s: %s from run %s is set on %s'
            % (subject, chopper.label(), Path(dataset).name,
               ' and '.join(steppers)))
    # klipper_tmc_autotune writes its own registers at every start, whatever printer.cfg says
    if manifest.get('autotune') or autotune_manages(settings, manifest):
        return line + ' until Klipper restarts'
    tmc_secs = manifest_tmc_sections(manifest)
    if stays(mk, settings, manifest['driver'], steppers, chopper.fields(), tmc_sections=tmc_secs):
        return line + ('. These are the registers Klipper loaded from its config at its last '
                       'start. The run found nothing to change')
    line += ' until Klipper restarts'
    # the drivers whose loaded config gives other registers: the demo refuses for them
    live = [stepper for stepper, sec in zip(steppers, tmc_secs)
            if not configured(settings, manifest['driver'], stepper, chopper.fields(),
                              tmc_section=sec)]
    runs = '%s %s them' % (' and '.join(live), 'runs' if len(live) == 1 else 'run')
    saved = [tmc.baseline_chopper(dict(own['baseline'], **chopper.fields()),
                                  default=own['driver'].default) == own['driver'].default
             for own in (driver_config(settings, stepper, tmc_section=sec)
                         for stepper, sec in zip(steppers, tmc_secs))]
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
    if is_gen:
        from .collect import save_command
        return '%s. %s. Save manually with %s' % (
            line, hear, save_command([manifest], '<code>')
        )
    return '%s. %s. To save them: %s' % (line, hear, command_line(
        'analyze', args, dataset_opt=dataset, axis=None, apply=False, save=True))


def _verify_guard_tmc_expect(mk, expected_hex: str, expect_map: 'dict[str, dict[str, int]]',
                             *, script_prefix: str = '') -> None:
    tok = 'apply_%d_%d' % (time.time_ns(), os.getpid())
    tmc_hex = groups.encode_tmc_expect_payload(expect_map)
    check_line = 'CHOPPER_GUARD_CHECK TOKEN=%s EXPECTED=%s TMC_EXPECT=%s' % (
        tok, expected_hex, tmc_hex
    )
    script = ('%s\n%s' % (script_prefix, check_line)) if script_prefix else check_line
    mk.gcode(script)
    if hasattr(mk, 'guard_status'):
        status = mk.guard_status()
        if (not isinstance(status, dict)
                or status.get('last_token') != tok
                or status.get('last_op') != 'check'):
            raise MoonrakerError('CHOPPER_GUARD_CHECK receipt missing after TMC register write')


def apply_rail(mk, settings: dict, steppers: 'list[str]', chopper: tmc.Chopper, *,
               tmc_steppers: 'list[str] | None' = None,
               tmc_sections: 'list[str] | None' = None,
               guard_expected_hex: 'str | None' = None,
               label: 'str | None' = None):
    """Klipper stops a script at the first error. Even one driver can take only
    some fields. Recover the loaded values unless autotune owns the registers."""
    from .collect import _tmc_cmd_stepper, autotune_goal, driver_config, motor_label
    mux_names = tmc_steppers or [_tmc_cmd_stepper(s) for s in steppers]
    write_script = '\n'.join(tmc.set_fields_script(mux, chopper.fields()) for mux in mux_names)
    try:
        if guard_expected_hex and tmc_sections:
            expect_map = {
                sec: {str(k).lower(): int(v) for k, v in chopper.fields().items()}
                for sec in tmc_sections
            }
            _verify_guard_tmc_expect(mk, guard_expected_hex, expect_map, script_prefix=write_script)
        else:
            mk.gcode(write_script)
        return
    except MoonrakerError as failure:
        why = ' '.join(str(failure).split())
    target_name = label or ('motor ' + motor_label(steppers[0].rsplit('_', 1)[-1]))
    if any(autotune_goal(settings, stepper) is not None for stepper in steppers):
        stuck = list(steppers)
    else:
        stuck = []
        for idx, (stepper, mux) in enumerate(zip(steppers, mux_names)):
            tmc_sec = tmc_sections[idx] if tmc_sections and idx < len(tmc_sections) else ''
            own = driver_config(settings, stepper, tmc_section=tmc_sec, tmc_stepper=mux)
            base_fields = dict(own['driver'].default.fields(), **own['baseline'])
            try:
                mk.set_tmc_fields(mux, base_fields)
                if guard_expected_hex and tmc_sec:
                    _verify_guard_tmc_expect(
                        mk,
                        guard_expected_hex,
                        {tmc_sec: {str(k).lower(): int(v) for k, v in base_fields.items()}},
                    )
            except MoonrakerError:
                stuck.append(stepper)
    # the action first: the display shows its first characters (failure_display)
    if stuck:
        raise SystemExit('restart Klipper (RESTART): setting %s on %s failed (%s), and %s '
                         'could not be put back. Check the registers before moving'
                         % (chopper.label(), target_name, why, ', '.join(stuck)))
    raise SystemExit('check the drivers of %s (DUMP_TMC): setting %s failed (%s), so each of '
                     '%s is back on the registers of its config' % (target_name, chopper.label(), why,
                                                                    ', '.join(steppers)))


def register_writes(items, extruder_state):
    writes = [(tmc_sec, register_options(combo.fields()))
              for manifest, combo in items for tmc_sec in manifest_tmc_sections(manifest)]
    if extruder_state:
        writes.append(('tmc%s extruder' % extruder_state['driver'],
                       register_options(extruder_state['fields'])))
    return writes


def run_save(mk, items: 'list[tuple[dict, tmc.Chopper]]', extruder_state: 'dict | None' = None,
             lines: 'list[str]' = (), checked: review.ReviewedSave | None = None,
             *, datasets: 'dict[int, Dataset] | None' = None,
             selected_url: 'str | None' = None):
    """Persist chopper winners into the Klipper config, each into every section of the
    rail its dataset measured, one restart for the batch; the extruder's stored winner
    (see extruder.save_winner_state) rides along. lines: what the console gets before the
    write (see _persist)."""
    has_gen = any(_is_generic_manifest(m) for m, _ in items)
    if has_gen:
        eff_url = selected_url if selected_url is not None else getattr(mk, 'url', None)
        groups.reject_moonraker_url_secrets(eff_url)
        for gen_man, _ in items:
            if not _is_generic_manifest(gen_man):
                continue
            if eff_url is not None or gen_man.get('moonraker_url') is not None:
                url_why = groups.generic_moonraker_url_mismatch(
                    gen_man, eff_url, action='CHOPPER_SAVE'
                )
                if url_why:
                    raise groups.GenericCartesianMotionBlocked(url_why)
            groups.verify_generic_manifest_socket_matches_moonraker(gen_man, mk, eff_url)
    if has_gen and hasattr(mk, 'config_and_settings'):
        live_raw_cfg, settings = mk.config_and_settings()
    else:
        live_raw_cfg, settings = {}, mk.settings()
    if has_gen and not groups.is_generic_cartesian(settings):
        kin = str((settings.get('printer') or {}).get('kinematics') or 'classic')
        raise SystemExit('cannot save generic_cartesian dataset onto %s kinematics' % kin)
    if any(not _is_generic_manifest(m) for m, _ in items) and groups.is_generic_cartesian(settings):
        raise SystemExit('cannot save classic A/B dataset onto a generic_cartesian printer')
    live_guard = (mk.guard_status() if (has_gen and hasattr(mk, 'guard_status')) else None)
    writes = register_writes(items, extruder_state)
    disk_raw_cfg, disk = ({}, None)
    init_files: 'dict[str, str] | None' = None
    init_moves: 'tuple[dict, list[str]] | None' = None
    if has_gen:
        require_generic_disk_config(mk, action='CHOPPER_SAVE')
        sel_moves, sel_migration = _select_migration_copies(mk, writes)
        init_files = active_config_files(mk, sel_moves) if sel_moves else active_config_files(mk)
        if not init_files or 'printer.cfg' not in init_files:
            raise SystemExit('could not read printer.cfg via Moonraker')
        init_moves = (sel_moves, sel_migration)
        disk_raw_cfg = raw_config_of_files(init_files)
        disk = {sec.lower(): opts for sec, opts in disk_raw_cfg.items()}
    if checked:
        if has_gen:
            checked.check(
                settings,
                raw_config=live_raw_cfg,
                live_guard=live_guard,
                require_live_guard=True,
            )
            checked.check(disk, raw_config=disk_raw_cfg)
        else:
            checked.check(settings)
    for manifest, combo in items:
        is_gen_m = _is_generic_manifest(manifest)
        why = save_refusal(
            settings,
            manifest['driver'],
            *measured_steppers(manifest),
            fields=combo.fields(),
            autotune=manifest.get('autotune'),
            manifest=manifest if is_gen_m else None,
            raw_config=live_raw_cfg if is_gen_m else (),
            live_guard=live_guard if is_gen_m else None,
            require_live_guard=is_gen_m,
        )
        if not why and is_gen_m:
            why = save_refusal(
                disk,
                manifest['driver'],
                *measured_steppers(manifest),
                fields=combo.fields(),
                autotune=manifest.get('autotune'),
                manifest=manifest,
                raw_config=disk_raw_cfg,
            ) or _generic_live_vs_disk_mismatch(
                manifest, settings, live_raw_cfg, disk, disk_raw_cfg
            )
        if not why and tmc.DRIVERS[manifest['driver']].has_tpfd:
            ds = (datasets or {}).get(id(manifest))
            why = fixed_tpfd_refusal(manifest, combo.fields(), settings, ds=ds)
            if not why and (is_gen_m or (combo.tpfd is None and 'confirmed_rail_tpfd' in manifest)):
                if disk is None:
                    disk = restart_settings(mk)
                why = fixed_tpfd_refusal(manifest, combo.fields(), disk, ds=ds)
        if why:
            raise SystemExit(why)
    if extruder_state:
        why = save_refusal(settings, extruder_state['driver'], 'extruder',
                           fields=extruder_state['fields'], autotune=extruder_state.get('autotune'))
        if why:
            raise SystemExit(why)
    warnings = verify_save.warnings_for(items, checked, mk=mk)
    if extruder_state:
        if checked:
            raise SystemExit(review.STALE)
        checked = review.ExtruderSave(extruder_state)
        checked.check(settings)
    _persist(
        mk, writes, 'the new registers', warnings + list(lines), checked,
        initial_files=init_files, initial_moves=init_moves,
        selected_url=selected_url,
    )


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
# the TMC sections of the tool's classic motors, X/Y twins included
TMC_SECTION_RE = re.compile(r'^\[(tmc\w+ (?:stepper_[xy]\d*|extruder))\]', re.MULTILINE)
# TMC sections valid in last-save.json, including generic_cartesian [tmcXXXX stepper <name>]
RECORDED_TMC_SECTION_RE = re.compile(
    r'^\[(tmc\w+ (?:stepper_[xy]\d*|extruder|stepper [^\]#;\s]+))\]',
    re.IGNORECASE | re.MULTILINE,
)


def _resolve_generic_carriage_names(
        raw_carriage: str,
        layout: groups.KinematicsLayout,
        *,
        command: str) -> 'list[groups.DriveGroup]':
    from .cli import macro_name
    parts = [part.strip() for part in raw_carriage.split(',')]
    if not parts or any(not part for part in parts):
        raise SystemExit('invalid CARRIAGE=%r for %s' % (raw_carriage, macro_name(command)))
    if layout.config_errors:
        raise SystemExit(
            'fix generic_cartesian configuration issues before running %s: %s'
            % (macro_name(command), '; '.join(layout.config_errors))
        )
    valid_groups = {
        g.root_carriage: g
        for g in layout.xy_groups
        if g.root_carriage and g.kind in ('single', 'coupled_rail', 'idex_primary', 'idex_dual')
    }
    selected: 'list[groups.DriveGroup]' = []
    seen: 'set[str]' = set()
    for name in parts:
        if name in seen:
            raise SystemExit('duplicate CARRIAGE=%s in %r' % (name, raw_carriage))
        seen.add(name)
        if name in valid_groups:
            selected.append(valid_groups[name])
            continue
        z_match = next((g for g in layout.z_groups if name in g.carriages), None)
        if z_match is not None:
            raise groups.GenericCartesianMotionBlocked(
                'CARRIAGE=%s is on the Z axis on generic_cartesian; '
                'Z axis tuning is not supported (#138)'
                % name
            )
        extra_match = next(
            (
                g for g in layout.xy_groups
                if g.root_carriage and name in g.carriages and name != g.root_carriage
            ),
            None,
        )
        if extra_match is not None:
            raise SystemExit(
                'CARRIAGE=%s is an extra_carriage attached to %s; use CARRIAGE=%s'
                % (name, extra_match.root_carriage, extra_match.root_carriage)
            )
        case_match = next(
            (c for c in valid_groups if c.lower() == name.lower()),
            None,
        )
        if case_match is not None:
            raise SystemExit(
                'CARRIAGE=%s does not match exact carriage case in config (use CARRIAGE=%s)'
                % (name, case_match)
            )
        avail = ', '.join(valid_groups) or 'none'
        raise SystemExit(
            'unknown X/Y carriage CARRIAGE=%s on generic_cartesian (available: %s)'
            % (name, avail)
        )
    return selected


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


def generic_eligible_tmc_sections(
        files: 'dict[str, str]',
        *,
        carriage: 'str | None' = None,
        include_xy: bool = True,
        include_extruder: bool = True) -> 'tuple[list[str], str]':
    """Return (eligible_tmc_sections, human_target_label) for DEFAULTS=1 on generic_cartesian,
    excluding Z-axis and multi-axis steppers."""
    raw_cfg = raw_config_of_files(files)
    settings = {sec.lower(): opts for sec, opts in raw_cfg.items()}
    layout = groups.inspect_kinematics(settings, raw_cfg)
    eligible: 'list[str]' = []
    labels: 'list[str]' = []
    if carriage is not None:
        selected_groups = _resolve_generic_carriage_names(carriage, layout, command='restore')
        for grp in selected_groups:
            for drv in grp.drivers:
                if drv.supported_driver and drv.tmc_section and drv.tmc_section not in eligible:
                    eligible.append(drv.tmc_section)
        names = [g.root_carriage for g in selected_groups if g.root_carriage]
        labels.append(
            'carriage %s' % names[0]
            if len(names) == 1
            else 'carriages %s' % ', '.join(names)
        )
    elif include_xy:
        if layout.config_errors:
            raise SystemExit(
                'fix generic_cartesian configuration issues before restoring defaults: '
                + '; '.join(layout.config_errors)
            )
        for grp in layout.xy_groups:
            if grp.kind not in ('single', 'coupled_rail', 'idex_primary', 'idex_dual'):
                continue
            for drv in grp.drivers:
                if drv.supported_driver and drv.tmc_section and drv.tmc_section not in eligible:
                    eligible.append(drv.tmc_section)
        labels.append('carriages')
    if include_extruder and layout.extruder is not None:
        ext = layout.extruder
        if ext.supported_driver and ext.tmc_section and ext.tmc_section not in eligible:
            eligible.append(ext.tmc_section)
        if carriage is not None or not labels:
            labels.append('motor E')
        else:
            labels[-1] = 'carriages and motor E'
    elif include_extruder and not carriage and not labels:
        labels.append('motor E')
    return eligible, (' and '.join(labels) if labels else 'selected drivers')


def tuned_sections_among(files: 'dict[str, str]', eligible: 'list[str]') -> 'list[str]':
    found: 'list[str]' = []
    for section in eligible:
        name = section_file(files, section)
        if name is None:
            continue
        lines = files[name].splitlines(keepends=True)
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
BACKUP_PREVIEW = 'backup-preview.json'


def backup_preview_path() -> Path:
    return RESULTS_HOME / BACKUP_PREVIEW


def _record_restore(sections: 'list[str]', *, files: 'dict[str, str] | None' = None,
                    moonraker_url: 'str | None' = None):
    """Note the rollback of the motors or generic_cartesian carriages of these TMC sections
    (last_restore / last_restore_for_manifest); rolling back X/Y restarts the gantry plan."""
    keys = {section_motor(section) for section in sections}
    classic_keys = {k for k in keys if not k.startswith('tmc:')}
    gen_tmc_keys = {k for k in keys if k.startswith('tmc:')}
    has_generic_xy = bool(gen_tmc_keys)
    xy_rolled = bool(classic_keys & set('AB')) or has_generic_xy
    if xy_rolled:
        for name in STALE_ON_RESTORE:
            try:
                os.remove(RESULTS_HOME / name)
            except OSError:
                pass
    now = time.time()
    times = restore_times()
    if classic_keys:
        times.update(dict.fromkeys(classic_keys, now))
    norm_url = groups.normalize_moonraker_url(moonraker_url)
    tag = groups.moonraker_target_tag(norm_url)
    is_default_url = norm_url == groups.DEFAULT_MOONRAKER_URL
    for g_tmc in gen_tmc_keys:
        times['target:%s|%s' % (tag, g_tmc)] = now
    rolled_group_keys: 'set[str]' = set()
    if has_generic_xy and files:
        try:
            raw_cfg = raw_config_of_files(files)
            settings = {sec.lower(): opts for sec, opts in raw_cfg.items()}
            if groups.is_generic_cartesian(settings):
                layout = groups.inspect_kinematics(settings, raw_cfg)
                rolled_low = {' '.join(s.lower().split()) for s in sections}
                for grp in layout.xy_groups:
                    if any(
                        drv.tmc_section and ' '.join(drv.tmc_section.lower().split()) in rolled_low
                        for drv in grp.drivers
                    ):
                        times['target:%s|%s' % (tag, grp.group_key)] = now
                        rolled_group_keys.add(grp.group_key)
        except SystemExit:
            pass
    write_json(RESULTS_HOME / RESTORED, times)
    # Gantry tests can depend on both X and Y. Extruder results are independent.
    path = RESULTS_HOME / 'state.json'
    state = load_json(path)
    if classic_keys & set('AB'):
        state.pop('x', None)
        state.pop('y', None)
    if has_generic_xy and is_default_url:
        if rolled_group_keys:
            for gk in rolled_group_keys:
                state.pop(gk, None)
        else:
            for gk in [
                k for k in state
                if isinstance(k, str) and k.startswith(('carriage:', 'dual_carriage:', 'extra_carriage:'))
            ]:
                state.pop(gk, None)
    if 'E' in classic_keys:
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
    if not isinstance(restored, dict):
        raise SystemExit('Cannot verify the last rollback. Check %s before saving.' % path)
    default_t = restored.get('time', 0.0)
    times = {key: restored.get(key, default_t) for key in 'ABE'}
    generic_prefixes = ('carriage:', 'dual_carriage:', 'extra_carriage:', 'tmc:', 'target:')
    for key, val in restored.items():
        if isinstance(key, str) and key.startswith(generic_prefixes):
            times[key] = val
    has_known_key = bool(restored.keys() & {'A', 'B', 'E', 'time'}) or any(
        isinstance(k, str) and k.startswith(generic_prefixes) for k in restored
    )
    if (not has_known_key
            or any(type(t) not in (int, float) or isinstance(t, bool) or not 0 <= t < float('inf')
                   for t in times.values())):
        raise SystemExit('Cannot verify the last rollback. Check %s before saving.' % path)
    return times


def last_restore(motor: str, *, moonraker_url: 'str | None' = None) -> float:
    times = restore_times()
    if motor in ('A', 'B', 'E'):
        return times[motor]
    norm_url = groups.normalize_moonraker_url(moonraker_url)
    tag = groups.moonraker_target_tag(norm_url)
    stamps = [times.get('target:%s|%s' % (tag, motor), 0.0)]
    if norm_url == groups.DEFAULT_MOONRAKER_URL:
        stamps.append(times.get(motor, 0.0))
    return max(stamps)


def last_restore_for_manifest(manifest: dict) -> float:
    times = restore_times()
    if not _is_generic_manifest(manifest):
        from .collect import motor_label
        return times[motor_label(manifest['axis'])]
    norm_url = groups.normalize_moonraker_url(manifest.get('moonraker_url'))
    tag = groups.moonraker_target_tag(norm_url)
    is_default_url = norm_url == groups.DEFAULT_MOONRAKER_URL
    stamps = [0.0]
    gk = manifest.get('group_key')
    if isinstance(gk, str):
        stamps.append(times.get('target:%s|%s' % (tag, gk), 0.0))
        if is_default_url and gk in times:
            stamps.append(times[gk])
    for sec in manifest_tmc_sections(manifest):
        norm_sec = ' '.join(sec.lower().split())
        stamps.append(times.get('target:%s|tmc:%s' % (tag, norm_sec), 0.0))
        if is_default_url:
            stamps.append(times.get('tmc:' + norm_sec, 0.0))
    return max(stamps)


def rollback_text(name: str, section: str, back: 'dict[str, list[str]]') -> str:
    """The lines a section gets back, as the console shows them: an option that had no
    line before the save loses its line again and runs at Klipper's default."""
    parts = [', '.join('%s: %s' % (option, value) for option, before in back.items()
                       for value in option_values(before))]
    stock = [option for option, before in back.items() if not before]
    if stock:
        parts.append("Klipper's default%s for %s" % ('s' if len(stock) > 1 else '', ', '.join(stock)))
    return '%s [%s] gets back %s' % (name, section, ' and '.join(part for part in parts if part))


def restore_last_save(mk, record: dict, moves: dict, migration: list, token: str | None,
                      *, selected_url: 'str | None' = None) -> int:
    """Ask before undoing any value the owner changed after the last save."""
    from . import history
    from .cli import command_line
    from .collect import refuse_if_printing
    eff_url = selected_url if selected_url is not None else getattr(mk, 'url', None)
    norm_url = groups.normalize_moonraker_url(eff_url)
    url_kw = {'url': norm_url} if norm_url != groups.DEFAULT_MOONRAKER_URL else {}
    backup_cmd = command_line('restore', backup=True, **url_kw) if url_kw else 'CHOPPER_RESTORE BACKUP=1'
    if token is None:
        backup_preview_path().unlink(missing_ok=True)
    files = active_config_files(mk, moves)
    originals = dict(files)
    is_gen_target = files_are_generic_cartesian(originals)
    only_u = norm_url if is_gen_target else None
    live_raw_cfg, live_loaded = live_config_and_settings(mk)
    verify_generic_restore_bindings(
        originals, [record], loaded=live_loaded, live_raw_cfg=live_raw_cfg
    )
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
            option: (vals[-1] if vals else None)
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
    require_migration_safe(mk, moves, files, intended=expected)
    if edited:
        for name in edited:
            require_valid_target_names(name)
        require_valid_target_names(LAST_SAVE)
        verify_edited_settings(originals, files, expected)
    code = None
    if conflicts:
        extra_bind = [norm_url] if url_kw else []
        code = review.review_id(lines + conflicts, [record, copies_digest(originals), *extra_bind])
        if token is None:
            bp = dict(id=code)
            if url_kw:
                bp['moonraker_url'] = norm_url
            elif is_gen_target:
                bp['kinematics'] = 'generic_cartesian'
            try:
                save_json(backup_preview_path(), bp)
            except OSError:
                pass
            confirm_cmd = (
                command_line('restore', backup=True, review=code, **url_kw)
                if url_kw else 'CHOPPER_RESTORE BACKUP=1 REVIEW=%s' % code
            )
            tell(mk, ['No files changed. Backup would overwrite manual edits.'] + lines + conflicts)
            raise SystemExit('To discard the listed edits and restart Klipper, run ' + confirm_cmd)
    if token is not None and token != code:
        raise SystemExit('This preview is out of date. Run %s again.' % backup_cmd)
    from . import summary
    try:
        backup_preview_path().unlink(missing_ok=True)
        history.preview_path().unlink(missing_ok=True)
        review.invalidate(only_url=only_u)
        migrate_copies(mk, moves, migration, record, files, intended=expected)
        # a section a hand already put back counts too: a run of its motor from before the
        # rollback would write the save's registers again
        rolled = [section for section in record['sections'] if section not in gone]
        if not edited:
            # the first rollback of a save restarts the plan even when a hand already put its
            # lines back; a repeated one keeps what was measured after the first
            if any(last_restore(section_motor(section), moonraker_url=norm_url) < record['time']
                   for section in rolled):
                if is_gen_target:
                    _record_restore(rolled, files=originals, moonraker_url=norm_url)
                else:
                    _record_restore(rolled, files=originals)
            nothing = ('Nothing to put back from the last save, made %s. Klipper keeps running' if gone
                       else 'Nothing to put back from the last save, made %s: the lines it wrote '
                            'already have the values they had before it. Klipper keeps running')
            tell(mk, lines + [nothing % when])
            summary.refresh_safely(None, settings_source='no_restart', only_if_home_exists=True)
            return 0
        refuse_if_printing(mk, 'not touching the config')
        tell(mk, ['Rolling back the last save, made %s:' % when] + lines
             + ['The rest of the config stays as it is, including what SAVE_CONFIG wrote. '
                'Klipper restarts now'])
        upload_edits(mk, originals, {name: files[name] for name in edited}, check_active_tree=True)
        verify_all_active_files_match(mk, files)
        if is_gen_target:
            _record_restore(rolled, files=originals, moonraker_url=norm_url)
        else:
            _record_restore(rolled, files=originals)
        mk.gcode('RESTART')
    except BaseException:
        summary.invalidate_safely()
        raise
    summary.refresh_safely(summary.post_write_settings(files), settings_source='post_write')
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


def _is_generic_printer(mk, moves: 'dict | None' = None) -> bool:
    try:
        loaded = mk.settings()
    except Exception:
        loaded = {}
    if isinstance(loaded, dict) and groups.is_generic_cartesian(loaded):
        return True
    try:
        files = active_config_files(mk, moves) if moves else active_config_files(mk)
        if files:
            disk = file_settings(list(files), files.__getitem__)
            return groups.is_generic_cartesian(disk)
    except SystemExit:
        pass
    return False


def restore_backup(mk, confirmation: str | None, token: str | None,
                   *, selected_url: 'str | None' = None) -> int:
    from . import history
    from .collect import refuse_if_printing
    eff_url = selected_url if selected_url is not None else getattr(mk, 'url', None)
    moves, lines, _ = old_copies(mk)
    is_gen = _is_generic_printer(mk, moves)
    if is_gen:
        groups.reject_generic_moonraker_url_secrets(eff_url)
    if is_gen and confirmation is not None:
        raise SystemExit(
            'WHOLE_FILES is disabled on generic_cartesian to protect multi-file kinematics, '
            'Z-axis drivers, and SAVE_CONFIG calibrations. Use CHOPPER_RESTORE BACKUP=1 '
            '(with %s), CHOPPER_RESTORE ALL=1, or CHOPPER_RESTORE DEFAULTS=1.'
            % LAST_SAVE
        )
    record, copies, record_moves = resolve_record_and_copies(mk, moves)
    if record:
        if confirmation is not None:
            raise SystemExit('WHOLE_FILES requires a missing record. Check the last save '
                             'and use CHOPPER_RESTORE BACKUP=1 to undo it.')
        history.ensure_finished(record)
        if history.already_restored(mk, record):
            return 0
        rec_lines = old_copies(mk, only=set(record_moves))[1] if record_moves else []
        return restore_last_save(
            mk, record, record_moves, rec_lines, token, selected_url=eff_url
        )

    if token is not None:
        norm_u = groups.normalize_moonraker_url(eff_url)
        b_cmd = (
            command_line('restore', backup=True, url=norm_u)
            if norm_u != groups.DEFAULT_MOONRAKER_URL else 'CHOPPER_RESTORE BACKUP=1'
        )
        raise SystemExit('REVIEW requires a recorded save. Run %s again.' % b_cmd)
    if not copies:
        raise SystemExit('no copies in %s: this tool has not saved anything yet, or someone '
                         'deleted the copies' % BACKUPS[:-1])
    if is_gen:
        raise SystemExit(
            '%s is missing, and whole-file replacement (WHOLE_FILES) is disabled on '
            'generic_cartesian to protect multi-file kinematics, Z-axis drivers, and '
            'SAVE_CONFIG calibrations. Compare active files with %s manually or use '
            'CHOPPER_RESTORE DEFAULTS=1.'
            % (LAST_SAVE, BACKUPS[:-1])
        )
    for copy in copies:
        require_valid_target_names(copy, backed_up(copy))
    restored_files = {backed_up(copy): text for copy, text in copies.items()}
    require_migration_safe(mk, moves, restored_files, whole_files=True)
    warnings = rails_apart(mk, copies)
    originals = confirm_replacement(mk, copies, moves, confirmation, warnings)
    refuse_if_printing(mk, 'not touching the config')
    from . import summary
    try:
        history.preview_path().unlink(missing_ok=True)
        review.invalidate()
        migrate_copies(mk, moves, lines, None, restored_files, whole_files=True)
        tell(mk, ['Replacing whole files: '
                  + ', '.join('%s from %s' % (backed_up(copy), copy) for copy in copies),
                  'This also undoes anything written to these files after the tool copied them, such '
                  'as the input shaper, bed mesh and Z offset from SAVE_CONFIG. Klipper restarts now']
             + warnings)
        upload_edits(mk, originals, {backed_up(copy): text for copy, text in copies.items()})
        _record_restore([match.group(1) for text in copies.values()
                         for match in TMC_SECTION_RE.finditer(text)])
        mk.gcode('RESTART')
    except BaseException:
        summary.invalidate_safely()
        raise
    summary.refresh_safely(None, settings_source='offline')
    return 0


def run_restore_config(args) -> int:
    """The panel's undo: DEFAULTS=1 writes the stock chopper registers into every
    tuned TMC section (run_current stays);
    BACKUP=1 undoes the last save, CURRENT=1 undoes the latest run_current save
    and ALL=1 previews the entire series."""
    from . import history
    undo_all = getattr(args, 'all', False)
    undo_current = getattr(args, 'current', False)
    token = getattr(args, 'review', None)
    parameters.check_restore(args)
    groups.reject_moonraker_url_secrets(getattr(args, 'url', None))
    if (undo_all or undo_current or args.backup) and token is not None:
        preview_file = backup_preview_path() if args.backup else history.preview_path()
        saved_plan = load_json(preview_file)
        if isinstance(saved_plan, dict):
            plan_url = groups.normalize_moonraker_url(saved_plan.get('moonraker_url'))
            sel_url = groups.normalize_moonraker_url(getattr(args, 'url', None))
            if plan_url != sel_url:
                raise groups.GenericCartesianMotionBlocked(
                    'restore preview was prepared on Moonraker %s, not %s; '
                    'pass matching URL= or run CHOPPER_RESTORE again without REVIEW='
                    % (groups.redact_moonraker_url(plan_url), groups.redact_moonraker_url(sel_url))
                )
    mk = Moonraker(args.url)
    from .collect import refuse_if_printing
    refuse_if_printing(mk, 'not touching the config')
    restore_times()  # Check the previous record before changing any config file.
    if args.backup:
        return restore_backup(
            mk, args.whole_files, token, selected_url=getattr(args, 'url', None)
        )
    if undo_current:
        return history.restore_current(mk, token, selected_url=getattr(args, 'url', None))
    if undo_all:
        return history.restore_all(mk, token, selected_url=getattr(args, 'url', None))
    moves, migration, _ = old_copies(mk)
    files = active_config_files(mk, moves) if moves else active_config_files(mk)
    live_raw_cfg, loaded_now = live_config_and_settings(mk)
    disk_raw_cfg = raw_config_of_files(files) if files else {}
    disk_now = {sec.lower(): opts for sec, opts in disk_raw_cfg.items()}
    live_is_gen = bool(isinstance(loaded_now, dict) and loaded_now and groups.is_generic_cartesian(loaded_now))
    disk_is_gen = bool(disk_now and groups.is_generic_cartesian(disk_now))
    is_gen = live_is_gen or disk_is_gen
    if not is_gen:
        if not loaded_now and not disk_now and getattr(args, 'carriage', None):
            raise SystemExit(
                'Cannot verify running Klipper settings or on-disk printer.cfg via Moonraker '
                'before CHOPPER_RESTORE DEFAULTS=1. Check Klipper and Moonraker, then retry.'
            )
        groups.refuse_classic_generic_flags(
            loaded_now if isinstance(loaded_now, dict) and loaded_now else disk_now,
            args,
        )
    else:
        groups.reject_generic_moonraker_url_secrets(getattr(args, 'url', None))
        if not files or 'printer.cfg' not in files:
            raise SystemExit(
                'Cannot verify on-disk printer.cfg via Moonraker before CHOPPER_RESTORE DEFAULTS=1. '
                'Check Moonraker and printer.cfg, then retry.'
            )
        if not isinstance(loaded_now, dict) or not loaded_now:
            raise SystemExit(
                'Cannot verify running Klipper settings via Moonraker before '
                'CHOPPER_RESTORE DEFAULTS=1. Check Klipper and Moonraker, then retry.'
            )
        if live_is_gen != disk_is_gen:
            raise SystemExit(
                'Loaded Klipper kinematics differs from on-disk config files. '
                'Restart Klipper or fix printer.cfg before running CHOPPER_RESTORE DEFAULTS=1. '
                'No files changed.'
            )
        live_bindings = groups.config_bindings_snapshot(loaded_now, live_raw_cfg)
        disk_bindings = groups.config_bindings_snapshot(disk_now, disk_raw_cfg)
        if not live_raw_cfg:
            live_bindings = _strip_raw_hardware_from_bindings(live_bindings)
            disk_bindings = _strip_raw_hardware_from_bindings(disk_bindings)
        if live_bindings != disk_bindings:
            raise SystemExit(
                'On-disk carriage, stepper, or driver pin bindings differ from the running '
                'Klipper configuration. Restart Klipper or fix the config before running '
                'CHOPPER_RESTORE DEFAULTS=1. No files changed.'
            )
        if args.motor and any(m in ('A', 'B') for m in args.motor):
            raise groups.GenericCartesianMotionBlocked(
                'drop MOTOR=%s on generic_cartesian: X/Y carriages use CARRIAGE=<name> '
                '(use MOTOR=E only for the extruder)'
                % args.motor
            )
        has_carriage = bool(getattr(args, 'carriage', None))
        inc_xy = (not args.motor) and (not has_carriage)
        inc_ext = (args.motor == 'E') or ((not args.motor) and (not has_carriage))
        eligible, target_text = generic_eligible_tmc_sections(
            files,
            carriage=getattr(args, 'carriage', None),
            include_xy=inc_xy,
            include_extruder=inc_ext,
        )
        sections = tuned_sections_among(files, eligible)
        if not sections:
            loaded_non_default = False
            if isinstance(loaded_now, dict):
                for sec in eligible:
                    drv = tmc.DRIVERS.get(sec.split()[0].lower()[3:])
                    if drv is None:
                        continue
                    stepper = ' '.join(sec.split()[1:])
                    if not configured(loaded_now, drv.name, stepper, drv.default.fields(),
                                      tmc_section=sec):
                        loaded_non_default = True
                        break
            if loaded_non_default:
                raise SystemExit(
                    'no tuned TMC sections found for %s in config files, but Klipper still runs '
                    'earlier registers: restart Klipper (RESTART) for Klipper\'s default '
                    'registers to take effect' % target_text
                )
            singular = (
                (args.motor == 'E' and not getattr(args, 'carriage', None))
                or (
                    bool(getattr(args, 'carriage', None))
                    and not inc_ext
                    and ',' not in str(args.carriage)
                )
            )
            raise SystemExit(
                'no tuned TMC sections found for %s: %s Klipper\'s default registers'
                % (target_text, 'it already runs' if singular else 'they already run')
            )
        defaults = {section: tmc.driver_default(section.split()[0].lower()) for section in sections}
        log_line = (
            'Writing Klipper default registers into: %s (run_current untouched)'
            % ', '.join('%s (%s)' % (s, d.label()) for s, d in defaults.items())
        )
        _persist(
            mk,
            [(section, register_options(default.fields())) for section, default in defaults.items()],
            'the Klipper default registers',
            restored=sections,
            log_line=log_line,
            initial_files=dict(files),
            initial_moves=(moves, migration),
            selected_url=getattr(args, 'url', None),
        )
        return 0
    motors = args.motor or 'ABE'
    sections = [section for section in tuned_tmc_sections(files) if section_motor(section) in motors]
    if not sections:
        allowed = set(motors)
        registers_changed_on_disk = False
        moved_any = False
        if moves:
            record, _, record_moves = resolve_record_and_copies(mk, moves)
            if record is not None and record_moves:
                require_migration_safe(mk, moves, allowed_tuning_motors=allowed,
                                       defaults_only=True)
                candidate_names = set(moves)
            else:
                open_layout = (record.get('layout')
                               if record is not None and record.get('status') != 'closed'
                               and isinstance(record.get('layout'), dict) else {})
                candidate_names = set()
                for old_name, entry in moves.items():
                    touched_motors = {
                        section_motor(s) for s in _old_copy_sections(mk, old_name)
                        if TMC_SECTION_RE.fullmatch('[%s]' % s)
                    }
                    if old_name in open_layout and not (touched_motors & allowed):
                        continue
                    try:
                        require_migration_safe(mk, {old_name: entry},
                                               allowed_tuning_motors=allowed,
                                               defaults_only=True)
                    except SystemExit:
                        if touched_motors & allowed:
                            raise
                        continue
                    candidate_names.add(old_name)
            if candidate_names:
                sub_moves, _, _ = old_copies(mk, only=candidate_names)
                try:
                    require_migration_safe(mk, sub_moves, allowed_tuning_motors=allowed,
                                           defaults_only=True)
                except SystemExit:
                    touched_all = {
                        section_motor(s)
                        for n in candidate_names
                        for s in _old_copy_sections(mk, n)
                        if TMC_SECTION_RE.fullmatch('[%s]' % s)
                    }
                    if touched_all & allowed:
                        raise
                else:
                    read_fn = functools.lru_cache(maxsize=None)(mk.download_config)
                    listing_now = mk.list_config_files()
                    reads_before = klipper_reads(resolve_config_chunks(listing_now, read_fn, mk))
                    reads_after = klipper_reads(resolve_config_chunks(
                        [n for n in listing_now if n not in candidate_names], read_fn, mk))
                    for sec, (_, opts_b) in reads_before.items():
                        if not (sec.lower().startswith('tmc') and ' ' in sec):
                            continue
                        drv = tmc.DRIVERS.get(sec.split()[0].lower()[3:])
                        if drv is None:
                            continue
                        opts_a = (reads_after.get(sec) or (None, {}))[1]
                        for field, default_val in drv.default.fields().items():
                            key = 'driver_' + field
                            vb = _parse_int_opt(opts_b[key][0]) if key in opts_b else default_val
                            va = _parse_int_opt(opts_a[key][0]) if key in opts_a else default_val
                            if vb != va:
                                registers_changed_on_disk = True
                                break
                    from . import summary
                    try:
                        review.invalidate()
                        move_old_copies(mk, allowed_tuning_motors=allowed,
                                        defaults_only=True, only=candidate_names)
                    except BaseException:
                        summary.invalidate_safely()
                        raise
                    moved_any = True
                    summary.refresh_safely(None, settings_source='no_restart',
                                           only_if_home_exists=True)
        loaded_non_default = False
        try:
            loaded_now = mk.settings()
        except Exception:
            loaded_now = {}
        if isinstance(loaded_now, dict):
            for sec, opts in loaded_now.items():
                if not (isinstance(sec, str) and TMC_SECTION_RE.fullmatch('[%s]' % sec)
                        and section_motor(sec) in allowed and isinstance(opts, dict)):
                    continue
                drv = tmc.DRIVERS.get(sec.split()[0].lower()[3:])
                if drv is None:
                    continue
                stepper = sec.split()[1]
                if not configured(loaded_now, drv.name, stepper, drv.default.fields()):
                    loaded_non_default = True
                    break
        if moved_any and (registers_changed_on_disk or loaded_non_default):
            raise SystemExit(
                'no tuned TMC sections found for %s in active config files: moved old backup '
                'copies into %s; restart Klipper (RESTART) for Klipper\'s default registers '
                'to take effect' % (parameters.motors_text(motors), BACKUPS[:-1]))
        if loaded_non_default:
            raise SystemExit(
                'no tuned TMC sections found for %s in config files, but Klipper still runs '
                'earlier registers: restart Klipper (RESTART) for Klipper\'s default registers '
                'to take effect' % parameters.motors_text(motors))
        raise SystemExit('no tuned TMC sections found for %s: %s Klipper\'s default registers'
                         % (parameters.motors_text(motors), 'it already runs' if len(motors) == 1
                            else 'they already run'))
    # stock registers are a property of the driver: a 2240 restored to the 2209 values
    # would sit in a third state that is neither stock nor tuned
    defaults = {section: tmc.driver_default(section.split()[0].lower()) for section in sections}
    log_line = ('Writing Klipper default registers into: %s (run_current untouched)'
                % ', '.join('%s (%s)' % (s, d.label()) for s, d in defaults.items()))
    _persist(mk, [(section, register_options(default.fields()))
                  for section, default in defaults.items()], 'the Klipper default registers',
             restored=sections, log_line=log_line)
    return 0


def section_motor(section: str) -> str:
    """The motor key of a recorded TMC section: A for stepper_x and its twins, B for
    stepper_y and its twins, E for extruder, or 'tmc:<normalized_section>' for a
    generic_cartesian [tmcXXXX stepper <name>] section."""
    from .collect import motor_label
    parts = section.split()
    stepper = parts[1]
    if stepper.lower() == 'extruder':
        return 'E'
    if len(parts) >= 3 and stepper.lower() == 'stepper':
        return 'tmc:' + ' '.join(section.lower().split())
    return motor_label(stepper[len('stepper_')])


MOTOR_AXES = {'A': 'x', 'B': 'y'}


def configured(settings: dict, driver_name: str, stepper: str, fields: dict,
               *, tmc_section: str = '') -> bool:
    """Whether the config already gives [tmc<driver_name> <stepper>] these registers; a
    register without its driver_* line runs at the driver's stock value."""
    key = tmc_section or ('tmc%s %s' % (driver_name, stepper))
    section = settings.get(key) if key in settings else settings.get(key.lower(), {})
    if not isinstance(section, dict):
        section = {}
    stock = tmc.DRIVERS[driver_name].default.fields()
    return all(int(section.get('driver_' + field, stock[field])) == value
               for field, value in fields.items())


def stays(mk, settings: dict, driver_name: str, steppers: 'list[str]', fields: dict,
          *, tmc_sections: 'list[str] | None' = None) -> bool:
    """Whether each of the steppers keeps these registers with nothing saved: the config
    Klipper loaded at its last start gives them (settings), and so do the files it reads at
    the next one (restart_settings, read through mk once the first holds). Only then does
    a save write nothing and restart nothing."""
    secs = (
        list(tmc_sections)
        if tmc_sections and len(tmc_sections) == len(steppers)
        else ['tmc%s %s' % (driver_name, s) for s in steppers]
    )

    def held(view):
        return all(
            configured(view, driver_name, stepper, fields, tmc_section=sec)
            for stepper, sec in zip(steppers, secs)
        )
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
        disk = None
        ds = None
        if not why and driver_name in tmc.DRIVERS and tmc.DRIVERS[driver_name].has_tpfd:
            ds = Dataset.open(path)
            why = fixed_tpfd_refusal(manifest, winner, loaded, settings, ds=ds)
            if not why and 'confirmed_rail_tpfd' in manifest:
                disk = restart_settings(mk)
                why = fixed_tpfd_refusal(manifest, winner, disk, ds=ds)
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
        if driver_name in tmc.DRIVERS and tmc.DRIVERS[driver_name].has_tpfd:
            why = fixed_tpfd_refusal(manifest, combo.fields(), loaded, settings,
                                     *([disk] if disk is not None else []), ds=ds)
            if why:
                return '%s: %s' % (motor, why), None, True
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


def carriage_choice(
        args,
        carriage_name: str,
        settings: dict,
        live_raw_cfg,
        live_guard: 'dict | None',
        disk_settings: dict,
        disk_raw_cfg,
        mk,
        loaded: dict,
        *,
        require_live_guard: bool = True,
        preview: bool = False) -> 'tuple[str, tuple | None, bool]':
    """What CHOPPER_SAVE does with one generic_cartesian X/Y carriage: its console line,
    the (manifest, registers) to write or None, and whether the line is a refusal."""
    from .cli import command_line
    from .collect import BACK_TO_BACK_ROUNDS
    from .tune import winner_of
    target = 'carriage ' + carriage_name
    sel_url = getattr(args, 'url', None)
    matching_runs = list(carriage_runs(carriage_name, moonraker_url=sel_url))
    candidate_runs = matching_runs if matching_runs else list(carriage_runs(carriage_name))
    for path, manifest in candidate_runs:
        url_why = groups.generic_moonraker_url_mismatch(
            manifest, sel_url, action='CHOPPER_SAVE'
        )
        if url_why:
            return '%s: %s' % (target, url_why), None, True
        winner = manifest.get('winner')
        if validation_incomplete(manifest):
            return '%s: %s' % (target, validation_advice(path, manifest)), None, True
        if manifest.get('tune_comparison') is not None and not review.compared(manifest):
            return (
                '%s: not saving run %s. Your registers were not compared. '
                'Keep your settings or repeat CHOPPER_TUNE CARRIAGE=%s.'
                % (target, path.name, carriage_name)
            ), None, True
        driver_name, steppers = manifest.get('driver', 'XXXX'), measured_steppers(manifest)
        tmc_secs = manifest_tmc_sections(manifest)
        why = save_refusal(
            settings,
            driver_name,
            *steppers,
            autotune=manifest.get('autotune'),
            manifest=manifest,
            raw_config=live_raw_cfg,
            live_guard=live_guard,
            require_live_guard=require_live_guard,
        )
        if not why:
            why = save_refusal(
                disk_settings,
                driver_name,
                *steppers,
                autotune=manifest.get('autotune'),
                manifest=manifest,
                raw_config=disk_raw_cfg,
            ) or _generic_live_vs_disk_mismatch(
                manifest, settings, live_raw_cfg, disk_settings, disk_raw_cfg
            )
        ds = None
        if not why and driver_name in tmc.DRIVERS and tmc.DRIVERS[driver_name].has_tpfd:
            ds = Dataset.open(path)
            why = fixed_tpfd_refusal(
                manifest, winner, loaded, settings, disk_settings, ds=ds
            )
        if why:
            return '%s: %s' % (target, why), None, True
        if not winner or not review.compared(manifest):
            return (
                '%s: not saving run %s. Run CHOPPER_TUNE CARRIAGE=%s to compare and '
                'confirm registers before saving.'
                % (target, path.name, carriage_name)
            ), None, True
        sections_label = ' and '.join('[%s]' % s for s in tmc_secs)
        if manifest.get('kept') and stays(
                mk, loaded, driver_name, steppers, winner, tmc_sections=tmc_secs):
            return (
                '%s: your registers %s stay in %s. In run %s, neither the winner nor '
                'Klipper defaults was quieter than them in all %d rounds'
                % (target, tmc.Chopper(**winner).label(), sections_label,
                   path.name, BACK_TO_BACK_ROUNDS)
            ), None, False
        try:
            manifest, combo = winner_of(str(path), args)
        except SystemExit as reason:
            return '%s: %s' % (target, reason), None, True
        if combo.fields() != winner:
            return (
                '%s: recorded winner %s does not match ranking without overrides; '
                'repeat CHOPPER_TUNE CARRIAGE=%s before saving'
                % (target, tmc.Chopper(**winner).label(), carriage_name)
            ), None, True
        if driver_name in tmc.DRIVERS and tmc.DRIVERS[driver_name].has_tpfd:
            why = fixed_tpfd_refusal(
                manifest, combo.fields(), loaded, settings, disk_settings, ds=ds
            )
            if why:
                return '%s: %s' % (target, why), None, True
        if stays(mk, loaded, driver_name, steppers, combo.fields(), tmc_sections=tmc_secs):
            return (
                '%s: the config already has %s, the result of run %s, in %s, so there is '
                'nothing to write'
                % (target, combo.label(), path.name, sections_label)
            ), None, False
        since = last_restore_for_manifest(manifest)
        if written(path) < since:
            return (
                '%s: not saving run %s: it is older than the last CHOPPER_RESTORE that '
                'rolled this carriage back. Saving it would undo that rollback. Repeat '
                'CHOPPER_TUNE CARRIAGE=%s to measure fresh registers.'
                % (target, path.name, carriage_name)
            ), None, False
        tune_kw = {'carriage': carriage_name}
        if manifest.get('need_chip') and manifest.get('sensor'):
            tune_kw['chip'] = str(manifest['sensor'])
        if manifest.get('explicit_socket'):
            tune_kw['socket'] = str(manifest['explicit_socket'])
        norm_url = groups.normalize_moonraker_url(manifest.get('moonraker_url'))
        if norm_url != groups.DEFAULT_MOONRAKER_URL:
            tune_kw['url'] = norm_url
        return (
            save_line(target, combo, 'run ' + path.name, bool(args.dry_run or preview),
                      command_line('tune', **tune_kw), sections_label),
            (manifest, combo),
            False,
        )
    return '%s: no tuning run to save' % target, None, False


def _prepare_generic_save_preview(
        canon_carriage: str,
        lines: 'list[str]',
        items: list,
        *,
        mk=None,
        persist: bool = True) -> review.ReviewedSave:
    """Build (and optionally store in save-preview.json) a one-use review record for
    CHOPPER_SAVE CARRIAGE=<c> when review.json does not already match that exact set."""
    runs = [manifest for manifest, _ in items]
    combos = [combo.fields() for _, combo in items]
    if any(not review.compared(run) or combo.fields() != run.get('winner')
           for run, combo in items):
        raise SystemExit(review.STALE)
    pending = load_json(review.path())
    if (isinstance(pending, dict)
            and pending.get('motors') == canon_carriage
            and pending.get('id') == review.review_id(pending.get('lines'), runs)):
        return review.confirm(pending['id'], canon_carriage, items)

    warnings_map = {}
    for run, combo in items:
        if not run.get('verification') or combo.fields() != run.get('winner'):
            continue
        state = verify_save._read(verify_save.run_id(run), mk)
        if state:
            t_key = verify_save._target_key(run)
            disp = verify_save._target_display(run)
            if state['unfinished']:
                speeds = ','.join(map(str, state['unfinished']))
                raise SystemExit(
                    'Verify %s did not finish. Check verify.log and driver settings '
                    'before repeating Verify at %s mm/s. Nothing saved.' % (disp, speeds)
                )
            warnings_map[t_key] = verify_save._warning(disp, state['issues'])

    preview_lines = list(lines)
    token = review.review_id(preview_lines, runs)
    record = {
        'id': token,
        'motors': canon_carriage,
        'carriages': [run['carriage'] for run in runs],
        'group_keys': [run['group_key'] for run in runs],
        'winners': combos,
        'lines': preview_lines,
        'verify_warnings': warnings_map,
    }
    if runs:
        norm_rec_url = groups.normalize_moonraker_url(runs[0].get('moonraker_url'))
        if norm_rec_url != groups.DEFAULT_MOONRAKER_URL:
            record['moonraker_url'] = norm_rec_url
    if not persist:
        return review.ReviewedSave(runs, record, stateless=True)
    target = review.save_preview_path()
    save_json(target, record)
    if load_json(target) != record:
        raise SystemExit(
            'could not store the Save preview in %s. Check disk space and permissions. '
            'No settings saved.' % RESULTS_HOME
        )
    return review.ReviewedSave(runs, record, preview_file=target)


def _run_generic_save_latest(args, mk: Moonraker, loaded: dict,
                             carriage: 'str | None', token: 'str | None') -> int:
    from .collect import save_command
    if any(getattr(args, key, None) is not None for key in tmc.Hearing().manifest_fields()):
        raise SystemExit(
            'drop AUDIBLE_KHZ=/AUDIBLE_WEIGHT=/SKIP_AUDIBLE= from CHOPPER_SAVE on '
            'generic_cartesian: CHOPPER_SAVE confirms only the recorded Tune winner '
            '(use CHOPPER_ANALYZE to inspect alternative rankings or repeat CHOPPER_TUNE). '
            'Nothing saved.'
        )
    live_raw_cfg = mk.config_and_settings()[0] if hasattr(mk, 'config_and_settings') else {}
    live_guard = mk.guard_status() if hasattr(mk, 'guard_status') else None
    stale = old_copies(mk, True)[2]
    settings = settings_without(loaded, stale)
    disk_raw_cfg, disk_settings = require_generic_disk_config(mk, action='CHOPPER_SAVE')
    lines: 'list[str]' = []

    if not carriage:
        args = copy.copy(args)
        args.dry_run = True
        lines.append(
            'No CARRIAGE or MOTOR: preview only. To save X/Y registers on '
            'generic_cartesian, confirm manually with CHOPPER_SAVE CARRIAGE=<name> '
            'REVIEW=<code> (or CHOPPER_SAVE MOTOR=E for the extruder).'
        )
        layout = groups.inspect_kinematics(settings, live_raw_cfg)
        preview_names = [
            g.root_carriage
            for g in layout.xy_groups
            if g.root_carriage and g.kind in ('single', 'coupled_rail', 'idex_primary', 'idex_dual')
        ]
        for path in reversed(dataset_dirs()):
            man = Dataset(path).search_manifest()
            if (isinstance(man, dict) and _is_generic_manifest(man)
                    and isinstance(man.get('carriage'), str)
                    and man['carriage'] not in preview_names):
                preview_names.append(man['carriage'])
        checked_socks: 'set[object]' = set()
        for cname in preview_names:
            _p, cand_man = next(
                carriage_runs(cname, moonraker_url=getattr(args, 'url', None)),
                (None, None),
            )
            if isinstance(cand_man, dict) and _is_generic_manifest(cand_man):
                sock_key = cand_man.get('klippy_socket') or cand_man.get('explicit_socket')
                if sock_key not in checked_socks:
                    groups.verify_generic_manifest_socket_matches_moonraker(
                        cand_man, mk, getattr(args, 'url', None)
                    )
                    checked_socks.add(sock_key)
        refusals, items = [], []
        for cname in preview_names:
            line, item, refused = carriage_choice(
                args, cname, settings, live_raw_cfg, live_guard,
                disk_settings, disk_raw_cfg, mk, loaded,
                preview=True,
            )
            lines.append(line)
            if item:
                items.append(item)
            if refused:
                refusals.append(line)
        ext_line, extruder_state, ext_refused = extruder_choice(
            args, settings, last_restore('E')
        )
        lines.append(ext_line)
        if ext_refused:
            refusals.append(ext_line)
        if not items and not extruder_state and refusals:
            tell(mk, [line for line in lines if line != refusals[0]])
            raise SystemExit(refusals[0])
        if not items and not extruder_state:
            tell(mk, lines + ['Nothing to save, Klipper keeps running'])
            return 0
        check = review.ExtruderSave(extruder_state) if (extruder_state and not items) else None
        preview_edits(mk, register_writes(items, extruder_state), check)
        warnings = verify_save.warnings_for(items, None, preview=True, mk=mk)
        tell(mk, warnings + lines + ['DRY_RUN=1: nothing written, Klipper keeps running'])
        return 0

    layout = groups.inspect_kinematics(settings, live_raw_cfg)
    requested_groups = _resolve_generic_carriage_names(carriage, layout, command='save')
    requested_names = [g.root_carriage for g in requested_groups if g.root_carriage]
    canon_carriage = ','.join(requested_names)

    checked_socks = set()
    for cname in requested_names:
        _p, cand_man = next(
            carriage_runs(cname, moonraker_url=getattr(args, 'url', None)),
            (None, None),
        )
        if isinstance(cand_man, dict) and _is_generic_manifest(cand_man):
            sock_key = cand_man.get('klippy_socket') or cand_man.get('explicit_socket')
            if sock_key not in checked_socks:
                groups.verify_generic_manifest_socket_matches_moonraker(
                    cand_man, mk, getattr(args, 'url', None)
                )
                checked_socks.add(sock_key)

    if token is not None:
        has_review_file = review.path().exists() or review.save_preview_path().exists()
        if not has_review_file:
            raise SystemExit(
                'Save review expired. Check Results and the config before repeating '
                'the measurement. Nothing saved.'
            )

    is_preview_mode = bool(args.dry_run or token is None)
    refusals, items, preview_lines = [], [], []
    for cname in requested_names:
        line, item, refused = carriage_choice(
            args, cname, settings, live_raw_cfg, live_guard,
            disk_settings, disk_raw_cfg, mk, loaded,
            preview=is_preview_mode,
        )
        lines.append(line)
        if is_preview_mode:
            preview_lines.append(line)
        else:
            p_line, _, _ = carriage_choice(
                args, cname, settings, live_raw_cfg, live_guard,
                disk_settings, disk_raw_cfg, mk, loaded,
                preview=True,
            )
            preview_lines.append(p_line)
        if item:
            items.append(item)
        if refused:
            refusals.append(line)

    if token is not None and refusals:
        matched_token = False
        for candidate_file in (review.path(), review.save_preview_path()):
            rec = load_json(candidate_file)
            if (isinstance(rec, dict) and rec.get('motors') == canon_carriage
                    and (token == rec.get('id') or token == review.warning_id(rec))):
                matched_token = True
                break
        if not matched_token:
            raise SystemExit(review.STALE)
        tell(mk, [line for line in lines if line != refusals[0]])
        raise SystemExit(refusals[0])

    if refusals:
        tell(mk, [line for line in lines if line != refusals[0]])
        raise SystemExit(refusals[0])

    if not items:
        if token is not None:
            raise SystemExit(review.STALE)
        tell(mk, lines + ['Nothing to save, Klipper keeps running'])
        return 0

    if token is not None and len(items) != len(requested_names):
        raise SystemExit(review.STALE)

    if token is None and not args.dry_run and len(items) != len(requested_names):
        ready_carriages = ','.join(str(m['carriage']) for m, _ in items)
        ready_set = {str(m.get('carriage')) for m, _ in items}
        skipped = [cname for cname in requested_names if cname not in ready_set]
        norm_url = groups.normalize_moonraker_url(getattr(args, 'url', None))
        tell(mk, lines)
        raise SystemExit(
            'Nothing saved: no unsaved tuning result for %s. Preview and confirm only the '
            'ready carriage%s with %s'
            % (
                ', '.join(skipped),
                's' if len(items) > 1 else '',
                save_command([m for m, _ in items], url=norm_url),
            )
        )

    if args.dry_run:
        if token is not None:
            pending_main = load_json(review.path())
            runs_only = [m for m, _ in items]
            if (isinstance(pending_main, dict)
                    and pending_main.get('motors') == canon_carriage
                    and pending_main.get('id') == review.review_id(
                        pending_main.get('lines'), runs_only)):
                checked_dry = review.confirm(token, canon_carriage, items)
            else:
                checked_dry = review.confirm(
                    token, canon_carriage, items,
                    file=review.save_preview_path(),
                    expected_lines=preview_lines,
                )
        else:
            checked_dry = _prepare_generic_save_preview(
                canon_carriage, preview_lines, items, mk=mk, persist=False
            )
        checked_dry.check(
            loaded,
            raw_config=live_raw_cfg,
            live_guard=live_guard,
            require_live_guard=True,
        )
        checked_dry.check(disk_settings, raw_config=disk_raw_cfg)
        preview_moves = preview_edits(mk, register_writes(items, None), checked_dry)
        if preview_moves:
            tell(mk, old_copies(mk, True, only=set(preview_moves))[1])
        warnings = verify_save.warnings_for(items, checked_dry, preview=True, mk=mk)
        tell(mk, warnings + lines + ['DRY_RUN=1: nothing written, Klipper keeps running'])
        return 0

    if token is None:
        checked_preview = _prepare_generic_save_preview(
            canon_carriage, preview_lines, items, mk=mk, persist=True
        )
        checked_preview.check(
            loaded,
            raw_config=live_raw_cfg,
            live_guard=live_guard,
            require_live_guard=True,
        )
        checked_preview.check(disk_settings, raw_config=disk_raw_cfg)
        preview_edits(mk, register_writes(items, None), checked_preview)
        warnings = verify_save.warnings_for(items, checked_preview, preview=False, mk=mk)
        confirm_cmd = save_command([m for m, _ in items], checked_preview.record['id'])
        tell(mk, warnings + lines)
        raise SystemExit(
            'Nothing saved: generic_cartesian requires explicit REVIEW= confirmation. '
            'To save these registers and restart Klipper, run ' + confirm_cmd
        )

    pending_main = load_json(review.path())
    runs_only = [m for m, _ in items]
    if (isinstance(pending_main, dict)
            and pending_main.get('motors') == canon_carriage
            and pending_main.get('id') == review.review_id(pending_main.get('lines'), runs_only)):
        checked = review.confirm(token, canon_carriage, items)
    else:
        checked = review.confirm(
            token, canon_carriage, items,
            file=review.save_preview_path(),
            expected_lines=preview_lines,
        )
    checked.check(
        loaded,
        raw_config=live_raw_cfg,
        live_guard=live_guard,
        require_live_guard=True,
    )
    checked.check(disk_settings, raw_config=disk_raw_cfg)
    run_save(mk, items, None, lines, checked, selected_url=getattr(args, 'url', None))
    return 0


def _preflight_generic_carriage_url_check(
        carriage: str,
        selected_url: 'str | None',
        *,
        token: 'str | None' = None) -> None:
    """Reject a mismatched Moonraker URL on CARRIAGE= save before contacting another printer."""
    groups.reject_generic_moonraker_url_secrets(selected_url)
    sel_norm = groups.normalize_moonraker_url(selected_url)
    if token is not None:
        for candidate_file in (review.path(), review.save_preview_path()):
            rec = load_json(candidate_file)
            if (isinstance(rec, dict)
                    and isinstance(rec.get('group_keys'), list)
                    and (token == rec.get('id') or token == review.warning_id(rec))):
                rec_norm = groups.normalize_moonraker_url(rec.get('moonraker_url'))
                if rec_norm != sel_norm:
                    fake_man = {
                        'kinematics': 'generic_cartesian',
                        'carriage': carriage.split(',')[0].strip() or '<name>',
                        'moonraker_url': rec_norm,
                    }
                    why = groups.generic_moonraker_url_mismatch(
                        fake_man, selected_url, action='CHOPPER_SAVE'
                    )
                    if why:
                        raise groups.GenericCartesianMotionBlocked(why)
    for raw_name in carriage.split(','):
        cname = raw_name.strip()
        if not cname:
            continue
        if next(carriage_runs(cname, moonraker_url=selected_url), None) is not None:
            continue
        _path, man = next(carriage_runs(cname), (None, None))
        if isinstance(man, dict) and _is_generic_manifest(man):
            why = groups.generic_moonraker_url_mismatch(
                man, selected_url, action='CHOPPER_SAVE'
            )
            if why:
                raise groups.GenericCartesianMotionBlocked(why)


def run_save_latest(args, motors: 'str | None' = None, runs: 'list[Path] | None' = None,
                    *, expected: 'list[dict] | None' = None) -> int:
    """Preview all three motors or write the selected ones with one restart.
    runs: the datasets to take the motors' runs from instead of all; CHOPPER_TUNE SAVE=1
    passes its own, newer than any CHOPPER_RESTORE whatever the clock says.
    expected: the exact manifests that passed Tune's automatic save checks."""
    token = getattr(args, 'review', None)
    carriage = getattr(args, 'carriage', None)
    motors = motors or args.motor
    if carriage and motors:
        raise SystemExit('use either CARRIAGE= (generic_cartesian) or MOTOR= (classic A/B), not both')
    lines = []
    parameters.check_save(motors or carriage, token)
    groups.reject_moonraker_url_secrets(getattr(args, 'url', None))
    if carriage:
        _preflight_generic_carriage_url_check(
            carriage, getattr(args, 'url', None), token=token
        )
    mk = Moonraker(args.url)
    loaded = mk.settings()
    groups.refuse_classic_generic_flags(loaded, args)
    if groups.is_generic_cartesian(loaded):
        if motors:
            if any(m in ('A', 'B') for m in motors):
                raise groups.GenericCartesianMotionBlocked(
                    'drop MOTOR=%s on generic_cartesian: X/Y carriages use CARRIAGE=<name> '
                    '(use MOTOR=E only for the extruder)'
                    % motors
                )
        else:
            return _run_generic_save_latest(args, mk, loaded, carriage, token)
    if not motors:
        motors = 'ABE'
        args = copy.copy(args)
        args.dry_run = True
        lines.append('No MOTOR: preview only. To save the latest registers, use CHOPPER_SAVE '
                     'MOTOR=AB for the gantry or MOTOR=ABE to include the extruder.')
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
    if from_tune and refusals:
        if token is not None:
            record = load_json(review.path())
            if (not isinstance(record, dict) or not token
                    or (token != record.get('id') and token != review.warning_id(record))
                    or motors != record.get('motors')):
                raise SystemExit(review.STALE)
        tell(mk, [line for line in lines if line != refusals[0]])
        raise SystemExit(refusals[0])
    checked = review.confirm(token, motors, items) if from_tune else None
    # Tune read these datasets before deciding to save. A changed winner or a missing
    # motor must cancel the whole write, just as it would with a manual REVIEW code.
    if runs is not None and checked.runs != expected:
        raise SystemExit(review.STALE)
    if checked and items:
        checked.check(loaded)
        checked.check(restart_settings(mk))
    if not items and not extruder_state and refusals:
        # the refusal is the failure: the display shows what to change, and the console
        # gets it once, as the failure (M118 from a detached run, stderr from a dry run)
        tell(mk, [line for line in lines if line != refusals[0]])
        raise SystemExit(refusals[0])
    if not items and not extruder_state:
        from . import summary
        if not from_tune:
            empty_selected = _select_empty_save_migration_copies(mk, motors)
            if empty_selected:
                try:
                    move_old_copies(mk, args.dry_run, allowed_tuning_motors=set(motors),
                                    only=empty_selected)
                except BaseException:
                    if not args.dry_run:
                        summary.invalidate_safely()
                    raise
        tell(mk, lines + ['Nothing to save, Klipper keeps running'])
        if not args.dry_run:
            summary.refresh_safely(settings, settings_source='live', only_if_home_exists=True)
    elif args.dry_run:
        check = review.ExtruderSave(extruder_state) if extruder_state else checked
        preview_moves = preview_edits(mk, register_writes(items, extruder_state), check)
        if not from_tune and preview_moves:
            tell(mk, old_copies(mk, True, only=set(preview_moves))[1])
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


def newest_dataset(bases=None, *, optional: bool = False) -> 'Path | None':
    """Most recently written dataset of any kind, for progress reporting."""
    candidates = [path for path in dataset_dirs(bases)
                  if (path / 'measurements.jsonl').is_file()]
    if not candidates:
        if optional:
            return None
        raise SystemExit('no datasets found')
    return candidates[-1]


def _format_free_space(free_bytes: int, free_inodes: 'int | None') -> str:
    if free_bytes >= 1024 ** 3:
        size = '%.2f GiB (%d MiB)' % (free_bytes / (1024 ** 3), free_bytes // (1024 ** 2))
    else:
        size = '%.1f MiB' % (free_bytes / (1024 ** 2))
    if free_inodes is not None:
        return '%s, %d free inodes' % (size, free_inodes)
    return size


def _settings_rail_steppers(settings: dict, axis: str) -> 'list[str]':
    return groups.classic_rail_steppers(settings, axis, include_driver_only=True)


def _settings_driver_of(settings: dict, stepper: str) -> 'str | None':
    return groups.supported_driver_of(settings, stepper)


def _status_accel_line(settings: dict, config_sections=()) -> str:
    raw_res = settings.get('resonance_tester')
    resonance = raw_res if isinstance(raw_res, dict) else {}

    def opt(key: str) -> str:
        val = resonance.get(key)
        return val.strip() if isinstance(val, str) else ''

    chips = [c.strip() for c in opt('accel_chips').split(',') if c.strip()]
    chip_x, chip_y, chip = opt('accel_chip_x'), opt('accel_chip_y'), opt('accel_chip')
    sensors = [name for name in settings
               if isinstance(name, str) and name.split()[:1] and name.split()[0] in ACCEL_SECTIONS]
    case_note = ''
    if len(chips) == 1:
        selected = [chips[0]]
    elif len(chips) > 1:
        if not chip_x:
            return ('Accelerometer: ambiguous ([resonance_tester] accel_chips lists several; '
                    'add accel_chip_x and accel_chip_y)')
        selected = [chip_x] + ([chip_y] if chip_y and chip_y != chip_x else [])
    else:
        x_sec = chip_x or chip
        y_sec = chip_y or chip_x or chip
        if x_sec:
            selected = [x_sec] + ([y_sec] if y_sec and y_sec != x_sec else [])
        elif len(sensors) > 1:
            return ('Accelerometer: ambiguous (several sensor sections; '
                    'set [resonance_tester] accel_chip)')
        elif len(sensors) == 1:
            matches = [s for s in config_sections
                       if isinstance(s, str) and s.lower() == sensors[0]]
            if len(matches) == 1:
                selected = [matches[0]]
            else:
                selected = [sensors[0]]
                if len(sensors[0].split()) > 1:
                    case_note = '; match CHIP= case to printer.cfg'
        else:
            return ('Accelerometer: not configured '
                    '(add a sensor section and [resonance_tester] accel_chip)')

    commands = []
    for sec in selected:
        cmd = 'ACCELEROMETER_QUERY CHIP=' + accel_command_chip(settings, sec)
        if cmd not in commands:
            commands.append(cmd)
    return ('Accelerometer: %s in config (config only — run %s to verify live readings%s)'
            % (' / '.join(selected), ' and '.join(commands), case_note))


def _print_host_readiness(url: str) -> 'str | None':
    mk = None
    try:
        mk = Moonraker(url, timeout=1.5)
        if hasattr(mk, 'config_and_settings'):
            raw_config, settings = mk.config_and_settings()
        else:
            raw_config, settings = {}, mk.settings()
    except (MoonrakerError, OSError, KeyError, TypeError, ValueError):
        raw_config, settings = {}, None
    if not isinstance(settings, dict):
        print('Moonraker: unavailable at %s (continuing offline)' % url)
        return
    config_sections = list(raw_config) if isinstance(raw_config, dict) else ()
    printer = settings.get('printer') if isinstance(settings.get('printer'), dict) else {}
    kinematics = str(printer.get('kinematics') or 'unknown')
    print('Kinematics: %s' % kinematics)
    if kinematics.endswith('corexz'):
        print('  Warning: %s is not supported for X/Y tuning (X motors move Z too).' % kinematics)
    print(_status_accel_line(settings, config_sections))

    driver_parts = []
    generic_layout = None
    if kinematics == 'generic_cartesian':
        print('  X/Y tuning on generic_cartesian uses CARRIAGE=<name> (plus CHIP=<sensor> on '
              'multi-carriage axes); preview groups without moving: CHOPPER_TUNE DRY_RUN=1.')
        sections = config_sections or settings
        named = [s for s in sections if isinstance(s, str) and s.lower() in settings
                 and re.fullmatch(r'tmc[0-9]{4} stepper \S+', s)]
        driver_parts.extend('[%s]' % s for s in sorted(named, key=str.lower))
        live_status = {}
        if mk is not None and hasattr(mk, 'dual_carriage_status') and any(
                isinstance(s, str) and (s == 'dual_carriage' or s.startswith('dual_carriage '))
                for s in settings):
            try:
                dc_status = mk.dual_carriage_status()
            except (MoonrakerError, OSError, KeyError, TypeError, ValueError):
                dc_status = None
            if isinstance(dc_status, dict):
                live_status = {'dual_carriage': dc_status}
        generic_layout = groups.inspect_kinematics(
            settings,
            raw_config if isinstance(raw_config, dict) else (),
            live_status=live_status,
        )
    autotune_notes = []
    axis_groups = (
        ('A', _settings_rail_steppers(settings, 'x')),
        ('B', _settings_rail_steppers(settings, 'y')),
        ('E', ['extruder']),
    )
    for label, steppers in axis_groups:
        present = [s for s in steppers
                   if s in settings or _settings_driver_of(settings, s) is not None
                   or tmc.autotune_goal(settings, s) is not None]
        if not present:
            continue
        models = [_settings_driver_of(settings, s) for s in present]
        managed = [s for s in present if tmc.autotune_goal(settings, s) is not None]
        unique_models = {m for m in models if m is not None}
        drv_text = ('tmc' + next(iter(unique_models)) if len(unique_models) == 1 and None not in models
                    else '/'.join(('tmc' + m) if m else 'no-tmc' for m in models))
        tag = ' [autotune_tmc]' if managed else ''
        driver_parts.append('%s %s (%s)%s' % (label, drv_text, ', '.join(present), tag))
        if managed:
            managed_models = {_settings_driver_of(settings, s) for s in managed}
            if len(managed_models) == 1 and None not in managed_models:
                drv_model = next(iter(managed_models))
                autotune_notes.append('Motor %s (%s): %s' % (
                    label, ', '.join(managed), tmc.autotune_advice(settings, drv_model, *managed)))
                block = tmc.autotune_carry_over_block(settings, drv_model, *managed)
                if block:
                    autotune_notes.append(block)
            else:
                for s in managed:
                    drv_model = _settings_driver_of(settings, s) or 'XXXX'
                    autotune_notes.append('Motor %s (%s): %s' % (
                        label, s, tmc.autotune_advice(settings, drv_model, s)))
                    block = tmc.autotune_carry_over_block(settings, drv_model, s)
                    if block:
                        autotune_notes.append(block)
    if driver_parts:
        print('Drivers: ' + '; '.join(driver_parts))
    if generic_layout is not None:
        for line in groups.format_generic_cartesian_status_lines(
                generic_layout, settings, raw_config if isinstance(raw_config, dict) else ()):
            print(line)
    for note in autotune_notes:
        print(note)
    return kinematics


def _print_dataset_status(path: Path) -> int:
    from datetime import timezone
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


def run_status(args) -> int:
    groups.reject_moonraker_url_secrets(getattr(args, 'url', None))
    if getattr(args, 'dataset', None):
        return _print_dataset_status(Path(args.dataset))

    active = jobs.active_job()
    print('Active command: %s' % (active or 'none'))
    space = disk_free_status(RESULTS_HOME)
    if space is not None:
        print('Free disk space (%s): %s' % (RESULTS_HOME, _format_free_space(*space)))
    kinematics = _print_host_readiness(getattr(args, 'url', None) or 'http://127.0.0.1:7125')

    latest = newest_dataset(optional=True)
    if latest is None:
        print('Saved runs: none yet. Preview without moving: CHOPPER_TUNE DRY_RUN=1')
        return 0
    return _print_dataset_status(latest)


def run_analyze(args) -> int:
    from .collect import motor_label
    groups.reject_moonraker_url_secrets(getattr(args, 'url', None))
    axis = getattr(args, 'axis', None)
    carriage = getattr(args, 'carriage', None)
    chip = getattr(args, 'chip', None)
    if axis and carriage:
        raise SystemExit('use either CARRIAGE= (generic_cartesian) or MOTOR= (classic A/B), not both')
    live_loaded = None
    if (carriage or chip) and args.save and not args.dataset:
        # Check whether the printer is classic (refusing CARRIAGE=/CHIP=) or generic (refusing SAVE=1).
        has_any_generic = any(
            isinstance(m, dict) and _is_generic_manifest(m)
            for p in dataset_dirs()
            for m in (Dataset(p).search_manifest(),)
        )
        if has_any_generic and carriage:
            raise groups.GenericCartesianMotionBlocked(
                'drop SAVE=1 on generic_cartesian: one-step CHOPPER_ANALYZE SAVE=1 is '
                'disabled; save manually with CHOPPER_SAVE CARRIAGE=%s REVIEW=<code>'
                % carriage
            )
    try:
        dataset = args.dataset or latest_dataset(
            axis=axis,
            carriage=carriage,
            moonraker_url=getattr(args, 'url', None) if not axis else _UNSET_URL,
        )
    except SystemExit:
        if (carriage or chip) and (args.apply or args.save):
            live_loaded = Moonraker(args.url).settings()
            groups.refuse_classic_generic_flags(live_loaded, args)
            if groups.is_generic_cartesian(live_loaded) and args.save:
                raise groups.GenericCartesianMotionBlocked(
                    'drop SAVE=1 on generic_cartesian: one-step CHOPPER_ANALYZE SAVE=1 is '
                    'disabled; save manually with CHOPPER_SAVE CARRIAGE=<name> REVIEW=<code>'
                ) from None
        raise
    ds = Dataset.open(dataset)
    manifest = ds.manifest()
    is_gen_ds = _is_generic_manifest(manifest)
    sel_norm_url = groups.normalize_moonraker_url(getattr(args, 'url', None))
    if is_gen_ds and not args.save and (
        args.apply
        or not args.dataset
        or sel_norm_url != groups.DEFAULT_MOONRAKER_URL
    ):
        url_why = groups.generic_moonraker_url_mismatch(
            manifest,
            getattr(args, 'url', None),
            action='CHOPPER_ANALYZE APPLY=1' if args.apply else 'CHOPPER_ANALYZE',
        )
        if url_why:
            raise groups.GenericCartesianMotionBlocked(url_why)
    if (carriage or chip) and (args.apply or args.save) and live_loaded is None:
        if is_gen_ds and args.save:
            raise groups.GenericCartesianMotionBlocked(
                'drop SAVE=1 on generic_cartesian: one-step CHOPPER_ANALYZE SAVE=1 is '
                'disabled; save manually with CHOPPER_SAVE CARRIAGE=%s REVIEW=<code>'
                % (manifest.get('carriage') or '<name>')
            )
        live_loaded = Moonraker(args.url).settings()
        groups.refuse_classic_generic_flags(live_loaded, args)
    if carriage:
        if not is_gen_ds:
            raise groups.ClassicGenericFlagsRefused(
                'drop CARRIAGE=: %s is a %s run of motor %s (CARRIAGE= is for generic_cartesian only)'
                % (
                    dataset,
                    manifest.get('kinematics') or 'classic',
                    motor_label(manifest.get('axis') or '?'),
                )
            )
        if manifest.get('carriage') != carriage:
            raise SystemExit(
                'drop DATASET= or CARRIAGE=: %s is a run of carriage %s, not of carriage %s'
                % (dataset, manifest.get('carriage') or '?', carriage)
            )
    if axis:
        if is_gen_ds:
            raise SystemExit(
                'drop MOTOR= (use CARRIAGE=%s): %s is a generic_cartesian run of carriage %s'
                % (manifest.get('carriage') or '?', dataset, manifest.get('carriage') or '?')
            )
        if manifest.get('axis') != axis:
            # the action first: the display shows its first characters (failure_display)
            raise SystemExit('drop DATASET= or MOTOR=: %s is a run of motor %s, not of motor %s'
                             % (dataset, motor_label(manifest.get('axis') or '?'), motor_label(axis)))
    if is_gen_ds and args.save:
        raise groups.GenericCartesianMotionBlocked(
            'drop SAVE=1 on generic_cartesian: one-step CHOPPER_ANALYZE SAVE=1 is disabled; '
            'save manually with CHOPPER_SAVE CARRIAGE=%s REVIEW=<code>'
            % (manifest.get('carriage') or '<name>')
        )
    if live_loaded is not None:
        if is_gen_ds and not groups.is_generic_cartesian(live_loaded):
            kin = str((live_loaded.get('printer') or {}).get('kinematics') or 'classic')
            raise SystemExit(
                'cannot apply generic_cartesian dataset %s onto %s kinematics'
                % (dataset, kin)
            )
        if not is_gen_ds and groups.is_generic_cartesian(live_loaded):
            raise SystemExit(
                'cannot apply or save classic dataset %s onto a generic_cartesian printer'
                % dataset
            )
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
    if not aggregates and not args.dataset and not axis and not carriage:
        if is_gen_ds:
            raise SystemExit(
                'add CARRIAGE=<name>: the newest run, %s, has no successful measurements. '
                'With CARRIAGE=, CHOPPER_ANALYZE takes the newest run of that carriage '
                'that has them' % Path(dataset).name
            )
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('add MOTOR=A or MOTOR=B: the newest run, %s, has no successful '
                         'measurements. With MOTOR=, CHOPPER_ANALYZE takes the newest run of that '
                         'motor that has them' % Path(dataset).name)
    if not aggregates:
        raise SystemExit('no successful measurements in %s' % dataset)
    if not args.recompute:
        raw_expected, raw_stored, raw_total = ds.raw_completeness(manifest)
        if raw_expected and raw_stored < raw_total:
            print('Warning: raw captures are incomplete (%d of %d stored); '
                  'using recorded scores (RECOMPUTE=1 unavailable).'
                  % (raw_stored, raw_total))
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
        try:
            write_report(ranked, driver, hearing, title, path, summary=summary,
                         selected=None if advice else best)
        except OSError as error:
            raise SystemExit('Cannot write %s (%s). Free disk space or run CHOPPER_ANALYZE NO_HTML=1.'
                             % (path, error.strerror or error)) from None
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
    print(rail_snippet(driver, steppers, best['chopper'],
                       sections=manifest_tmc_sections(manifest) if is_gen_ds else None))
    if args.apply and not args.save:
        mk = Moonraker(args.url)
        run_apply(
            mk, driver.name, steppers, best['chopper'],
            manifest=manifest, selected_url=getattr(args, 'url', None),
        )
        # APPLY runs detached: the console sees nothing else of it
        tell(mk, [applied_line(mk, manifest, dataset, best['chopper'], args)])
        from . import summary
        summary.refresh_safely(None, settings_source='offline', only_if_home_exists=True)
    elif args.save:
        from .cli import command_line
        from .collect import motor_label, tmc_sections
        axis = manifest['stepper'].rsplit('_', 1)[-1]
        run_save(Moonraker(args.url), [(manifest, best['chopper'])], lines=[save_line(
            'motor ' + motor_label(axis), best['chopper'], 'run ' + Path(dataset).name, False,
            command_line('tune', axis=axis),
            tmc_sections(driver.name, *steppers) if len(steppers) > 1 else '')],
            datasets={id(manifest): ds})
    elif not args.no_html:
        from . import summary
        summary.refresh_safely(None, settings_source='offline', only_if_home_exists=True)
    return 0
