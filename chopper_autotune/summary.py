"""Self-contained offline HTML/CSS/SVG snapshot of tuning state in RESULTS_HOME."""
from __future__ import annotations

import configparser
from datetime import datetime, timezone
import errno
from html import escape
import math
import os
from pathlib import Path
import re
import stat
import sys
from uuid import uuid4

from . import (
    analyze,
    collect,
    dataset,
    extruder,
    find_speed,
    groups,
    peaks,
    resonance_map,
    review,
    tmc,
    verify_save,
)
from .klippy import Klippy

SUMMARY_NAME = 'summary.html'
MAX_RECENT_DATASETS = 8
MAX_SVG_POINTS = 60
MAX_VERIFY_SVG_ROWS = 50

STATUS_SAVED = 'saved'
STATUS_PENDING = 'pending'
STATUS_MEASURED = 'measured'
STATUS_STALE = 'stale'

STATUS_LABELS = {
    STATUS_SAVED: 'Saved to config',
    STATUS_PENDING: 'Pending review',
    STATUS_MEASURED: 'Measured',
    STATUS_STALE: 'Stale',
}

_TOKEN_RE = re.compile(r'\b(REVIEW|WHOLE_FILES)=[^\s,;)]+', re.IGNORECASE)
_URL_RE = re.compile(r'\bhttps?://\S+', re.IGNORECASE)
_IPV4_RE = re.compile(r'\b(?:\d{1,3}\.){3}\d{1,3}\b')
_LOCAL_HOST_RE = re.compile(r'\b[\w-]+(?:\.[\w-]+)*\.(?:local|lan|internal|home|home\.arpa)\b',
                            re.IGNORECASE)
_TMP_PATH_RE = re.compile(r'(?:/private)?/tmp/[^\s,;)\'"]+')
_UNIX_SOCK_RE = re.compile(r'(?:/[\w.-]+)+/(?:klippy_uds|comms/klippy\.sock)\b')
_HOST_PATH_RE = re.compile(r'(?:/home|/Users|/root|/var|/private/var)/[^\s,;)\'"]+')

SUMMARY_STYLE = """
:root {
  --bg: #f2f5f8;
  --card: #ffffff;
  --ink: #183448;
  --muted: #4a6578;
  --line: #d8e2ea;
  --teal: #087d77;
  --teal-bg: #e6f5f3;
  --amber: #9a5b00;
  --amber-bg: #fef4e2;
  --blue: #1d5a8a;
  --blue-bg: #e8f1f9;
  --red: #b83b24;
  --red-bg: #fbeae6;
}
* { box-sizing: border-box; }
body {
  margin: 0 auto;
  max-width: 1040px;
  background: var(--bg);
  color: var(--ink);
  font: 15px/1.5 system-ui, -apple-system, Segoe UI, Roboto, sans-serif;
  padding: clamp(10px, 3vw, 28px);
}
header, section {
  background: var(--card);
  border: 1px solid var(--line);
  border-radius: 14px;
  padding: clamp(14px, 2.6vw, 24px);
  margin-bottom: 14px;
  overflow-wrap: anywhere;
}
header { border-top: 5px solid var(--teal); }
.eyebrow {
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.05em;
  text-transform: uppercase;
  color: var(--teal);
}
h1 { margin: 6px 0 8px; font-size: clamp(22px, 3.6vw, 30px); line-height: 1.2; }
h2 { margin: 0; font-size: 18px; line-height: 1.25; }
h3 { margin: 14px 0 6px; font-size: 14px; color: var(--muted); text-transform: uppercase; letter-spacing: 0.03em; }
p { margin: 8px 0 0; }
.muted { color: var(--muted); font-size: 14px; }
.meta-bar {
  display: flex;
  flex-wrap: wrap;
  gap: 8px 18px;
  margin-top: 10px;
  padding: 9px 12px;
  background: #f7fafc;
  border: 1px solid var(--line);
  border-radius: 9px;
  font-size: 13px;
}
.legend {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(210px, 1fr));
  gap: 8px;
  margin-top: 12px;
  font-size: 13px;
  color: var(--muted);
}
.legend div {
  padding: 7px 10px;
  border: 1px solid var(--line);
  border-radius: 9px;
  background: #fafcfd;
}
.sec-head {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding-bottom: 8px;
  border-bottom: 1px solid var(--line);
}
.badge {
  display: inline-block;
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 12px;
  font-weight: 700;
  letter-spacing: 0.02em;
  white-space: nowrap;
}
.badge-saved { background: var(--teal-bg); color: #065f5b; border: 1px solid #9ad7d2; }
.badge-pending { background: var(--amber-bg); color: var(--amber); border: 1px solid #f0c987; }
.badge-measured { background: var(--blue-bg); color: var(--blue); border: 1px solid #b3d1eb; }
.badge-stale { background: var(--red-bg); color: var(--red); border: 1px solid #efb8ad; }
.kv-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(195px, 1fr));
  gap: 8px;
  margin-top: 10px;
}
.kv {
  padding: 8px 10px;
  background: #f8fafc;
  border: 1px solid var(--line);
  border-radius: 9px;
}
.kv span { display: block; font-size: 12px; color: var(--muted); }
.kv strong { font-size: 14px; }
table {
  width: 100%;
  border-collapse: collapse;
  margin-top: 10px;
  font-size: 13.5px;
}
th, td {
  text-align: left;
  padding: 7px 8px;
  border-bottom: 1px solid var(--line);
  vertical-align: top;
}
th { font-size: 12px; text-transform: uppercase; letter-spacing: 0.03em; color: var(--muted); }
tr:last-child td { border-bottom: none; }
code {
  font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
  font-size: 12.5px;
  background: #eef3f7;
  padding: 1px 5px;
  border-radius: 5px;
}
.chart-wrap {
  margin-top: 12px;
  padding: 10px;
  border: 1px solid var(--line);
  border-radius: 10px;
  background: #fbfdfe;
}
.chart-wrap svg { width: 100%; height: auto; display: block; }
.note-box {
  margin-top: 10px;
  padding: 9px 12px;
  border-radius: 9px;
  font-size: 13.5px;
  border: 1px solid var(--line);
  background: #f8fafc;
}
.note-warn {
  background: var(--red-bg);
  border-color: #efb8ad;
  color: #7c2414;
}
ul.lines { margin: 8px 0 0; padding-left: 18px; font-size: 14px; }
ul.lines li { margin-top: 4px; }
"""


class _UnsafeSummaryPath(OSError):
    """Raised when RESULTS_HOME or summary.html traverses a symlink or non-regular target."""


def summary_path() -> Path:
    return Path(dataset.RESULTS_HOME) / SUMMARY_NAME


def kl_settings(kl) -> 'dict | None':
    """Return already-fetched Klipper settings without sending extra socket queries."""
    if kl is None:
        return None
    cached = getattr(kl, '_last_settings', None)
    if isinstance(cached, dict):
        return cached
    if isinstance(kl, Klippy):
        return None
    try:
        data = kl.settings()
    except Exception:
        return None
    return data if isinstance(data, dict) else None


def post_write_settings(files: 'dict[str, str]') -> 'dict | None':
    """Parse active config files in memory right after a save or restore."""
    if not isinstance(files, dict) or not files:
        return None
    try:
        return analyze.file_settings(list(files), files.__getitem__)
    except (SystemExit, configparser.Error, OSError, ValueError, KeyError, TypeError):
        return None


def _scrub_text(value, home: Path) -> str:
    text = str(value)
    for prefix in dict.fromkeys((str(home), str(home.expanduser()))):
        if prefix and '/' in prefix and prefix != '/':
            text = text.replace(prefix + '/', 'chopper-autotune/')
            text = text.replace(prefix, 'chopper-autotune')
    try:
        resolved = str(home.resolve())
        if resolved and '/' in resolved and resolved != '/':
            text = text.replace(resolved + '/', 'chopper-autotune/')
            text = text.replace(resolved, 'chopper-autotune')
    except OSError:
        pass
    text = _TOKEN_RE.sub(lambda m: m.group(1).upper() + '=[omitted]', text)
    text = _URL_RE.sub('[local-endpoint]', text)
    text = _UNIX_SOCK_RE.sub('[klippy-socket]', text)
    text = _TMP_PATH_RE.sub('[temp-path]', text)
    text = _HOST_PATH_RE.sub('[host-path]', text)
    text = _IPV4_RE.sub('[ip-omitted]', text)
    text = _LOCAL_HOST_RE.sub('[host-omitted]', text)
    return text


def _esc(value, home: Path) -> str:
    return escape(_scrub_text(value, home), quote=True)


def _badge(status: str) -> str:
    label = STATUS_LABELS[status]
    return '<span class="badge badge-%s" data-status="%s">%s</span>' % (
        status, status, escape(label))


def _dataset_bases(home: Path) -> 'tuple[Path, ...]':
    primary = home / 'datasets'
    if home != Path(analyze.RESULTS_HOME):
        return (primary,)
    bases = [primary]
    for candidate in analyze.dataset_bases():
        path = Path(candidate)
        if path != Path('datasets') and path not in bases:
            bases.append(path)
    return tuple(bases)


def _safe_restore_times(home: Path) -> 'tuple[dict[str, float], bool]':
    path = home / analyze.RESTORED
    if not path.exists():
        return {'A': 0.0, 'B': 0.0, 'E': 0.0}, False
    raw = dataset.load_json(path)
    if not isinstance(raw, dict):
        return {'A': float('inf'), 'B': float('inf'), 'E': float('inf')}, True
    default_t = raw.get('time', 0.0)
    times = {key: raw.get(key, default_t) for key in ('A', 'B', 'E')}
    generic_prefixes = ('carriage:', 'dual_carriage:', 'extra_carriage:', 'tmc:')
    for key, val in raw.items():
        if isinstance(key, str) and key.startswith(generic_prefixes):
            times[key] = val
    has_known = bool(raw.keys() & {'A', 'B', 'E', 'time'}) or any(
        isinstance(k, str) and k.startswith(generic_prefixes) for k in raw
    )
    if (not has_known
            or any(type(v) not in (int, float) or isinstance(v, bool) or not 0 <= v < float('inf')
                   for v in times.values())):
        return {'A': float('inf'), 'B': float('inf'), 'E': float('inf')}, True
    return {k: float(v) for k, v in times.items()}, False


def _restore_since_for_manifest(manifest: dict, restored: 'dict[str, float]') -> float:
    if not analyze._is_generic_manifest(manifest):
        motor = 'A' if manifest.get('axis') == 'x' else 'B'
        return restored.get(motor, 0.0)
    stamps = [0.0]
    gk = manifest.get('group_key')
    if isinstance(gk, str) and gk in restored:
        stamps.append(restored[gk])
    for sec in analyze.manifest_tmc_sections(manifest):
        stamps.append(restored.get('tmc:' + ' '.join(sec.lower().split()), 0.0))
    return max(stamps)


def _safe_mtime(path: Path) -> float:
    try:
        return path.stat().st_mtime
    except OSError:
        return 0.0


def _dataset_mtime(path: Path) -> float:
    records = path / 'measurements.jsonl'
    manifest = path / 'manifest.json'
    target = records if records.is_file() else manifest
    return _safe_mtime(target)


def _list_datasets(home: Path) -> 'list[Path]':
    candidates = []
    for base_index, base in enumerate(_dataset_bases(home)):
        if not base.is_dir():
            continue
        try:
            entries = list(base.iterdir())
        except OSError:
            continue
        for path in entries:
            try:
                if (path / 'manifest.json').is_file() or (path / 'measurements.jsonl').is_file():
                    candidates.append((path.is_symlink(), base_index,
                                       dataset.dataset_name_key(path.name), path))
            except OSError:
                continue
    seen = set()
    found = []
    for _, _, _, path in sorted(candidates):
        try:
            resolved = path.resolve()
        except OSError:
            continue
        if resolved not in seen:
            seen.add(resolved)
            found.append(path)
    return sorted(found, key=lambda p: (_dataset_mtime(p), dataset.dataset_name_key(p.name)))


def _is_standard_or_generic_run_folder(path: Path) -> bool:
    if dataset.standard_run_parts(path.name) is not None:
        return True
    gparts = dataset.generic_run_parts(path.name)
    if gparts is None:
        return False
    man, ok = _read_manifest_safe(path)
    if not ok or not isinstance(man, dict) or not analyze._is_generic_manifest(man):
        return False
    carriage = man.get('carriage')
    if not isinstance(carriage, str) or not carriage:
        return False
    expected_slug = re.sub(r'[^A-Za-z0-9_.-]+', '_', carriage).strip('_') or 'carriage'
    return gparts[2] == expected_slug


def _build_public_dataset_names(all_dirs: 'list[Path]') -> 'dict[Path, tuple[str, bool]]':
    """Keep standard timestamped run folder names and anonymize custom folder names."""
    mapping: 'dict[Path, tuple[str, bool]]' = {}
    custom_idx = 0
    for path in all_dirs:
        if _is_standard_or_generic_run_folder(path):
            mapping[path] = (path.name, True)
        else:
            custom_idx += 1
            alias = 'custom-run-%d' % custom_idx
            mapping[path] = (alias, False)
    return mapping


def _public_run_label(path: Path, name_map: 'dict[Path, tuple[str, bool]]') -> 'tuple[str, bool]':
    entry = name_map.get(path)
    if entry is not None:
        return entry
    if dataset.standard_run_parts(path.name) is not None:
        return path.name, True
    return 'custom-run', False


def _read_manifest_safe(path: Path) -> 'tuple[dict | None, bool]':
    manifest_file = path / 'manifest.json'
    if not manifest_file.is_file():
        return None, False
    try:
        data = dataset.load_json(manifest_file)
    except OSError:
        return None, False
    if not data:
        return None, False
    return data, True


def _combo_text(fields: 'dict | None', driver_name: 'str | None' = None) -> str:
    if not isinstance(fields, dict):
        return '—'
    keys = ['tbl', 'toff', 'hstrt', 'hend']
    driver = tmc.DRIVERS.get(str(driver_name or ''))
    if 'tpfd' in fields and fields.get('tpfd') is not None:
        keys.append('tpfd')
    elif driver is not None and driver.has_tpfd and 'tpfd' in fields and fields['tpfd'] is not None:
        keys.append('tpfd')
    vals = []
    for key in keys:
        val = fields.get(key)
        if type(val) is not int:
            return '—'
        vals.append(str(val))
    return '/'.join(vals)


def _configured_registers_text(settings: dict, driver_name: str, stepper: str,
                               *, tmc_section: str = '') -> 'tuple[str, bool]':
    driver = tmc.DRIVERS.get(driver_name)
    if driver is None:
        return '—', False
    sec_key = tmc_section or ('tmc%s %s' % (driver_name, stepper))
    section = settings.get(sec_key) if sec_key in settings else settings.get(sec_key.lower())
    if not isinstance(section, dict):
        return '—', False
    defaults = driver.default.fields()
    vals = []
    explicit_count = 0
    for field, default_val in defaults.items():
        key = 'driver_' + field
        if key in section and section[key] is not None:
            explicit_count += 1
            try:
                vals.append(str(int(str(section[key]).strip(), 0)))
            except ValueError:
                return 'invalid', False
        else:
            vals.append(str(default_val))
    partial = 0 < explicit_count < len(defaults)
    return '/'.join(vals), partial


def _noise_change_text(axis: str, configured_regs: str, state: dict, managed: bool) -> str:
    if managed or not configured_regs or configured_regs in ('—', 'invalid'):
        return '—'
    entry = state.get(axis) if isinstance(state, dict) else None
    if not isinstance(entry, dict):
        return '—'
    quieter = entry.get('quieter')
    if type(quieter) not in (int, float) or not (1e-12 <= quieter <= 1e12):
        return '—'
    saved = str(entry.get('regs') or '')
    if axis in ('x', 'y'):
        speed = entry.get('speed')
        if (entry.get('own') is not True or entry.get('custom')
                or type(speed) is not int or not (0 < speed <= 9999)
                or saved != configured_regs):
            return '—'
        pct = round((1.0 / quieter - 1.0) * 100)
        return ('%+d%%' % pct if pct else '0%') + (' @ %d mm/s' % speed)
    if saved != configured_regs and saved.split('/') != configured_regs.split('/')[:4]:
        return '—'
    pct = round((1.0 / quieter - 1.0) * 100)
    return '%+d%%' % pct if pct else '0%'


def _report_ref(path: Path, name_map: 'dict[Path, tuple[str, bool]]') -> str:
    public_name, is_standard = _public_run_label(path, name_map)
    folder = 'datasets/%s' % public_name if is_standard else 'datasets/<%s>' % public_name
    note = '' if is_standard else 'custom folder name omitted'
    if (path / 'report.html').is_file():
        return '%s/report.html' % folder + (' (%s)' % note if note else '')
    build_hint = 'run CHOPPER_ANALYZE to build report.html'
    full_note = '%s; %s' % (note, build_hint) if note else build_hint
    return '%s/ (%s)' % (folder, full_note)


def _raw_state_text(path: Path, manifest: 'dict | None') -> str:
    try:
        if (path / dataset.RAW_DB).is_file():
            return 'raw.sqlite3'
        raw_dir = path / 'raw'
        if raw_dir.is_dir() and any(raw_dir.iterdir()):
            return 'raw/*.csv.gz'
    except OSError:
        pass
    if isinstance(manifest, dict) and (manifest.get('raw') is True or manifest.get('raw_incomplete')):
        return 'scores only (raw cleaned or skipped)'
    return 'scores only (NO_RAW=1)'


def _downsample_curve(curve: 'list[tuple[int, float]]',
                      keep_speeds: 'set[int]') -> 'list[tuple[int, float]]':
    if len(curve) <= MAX_SVG_POINTS:
        return list(curve)
    must_keep = {idx for idx, (spd, _) in enumerate(curve) if spd in keep_speeds}
    must_keep.add(0)
    must_keep.add(len(curve) - 1)
    budget = max(2, MAX_SVG_POINTS - len(must_keep))
    stride = max(1, (len(curve) - 1) // max(1, budget - 1))
    indices = sorted(must_keep | set(range(0, len(curve), stride)))
    return [curve[i] for i in indices]


def _svg_speed_curve(curve: 'list[tuple[int, float]]', *,
                     peak_speeds: 'list[int]' = (),
                     dip_speeds: 'list[int]' = (),
                     primary_speed: 'int | None' = None,
                     caption: str = '') -> str:
    if len(curve) < 2:
        return ''
    keep = set(peak_speeds) | set(dip_speeds)
    if primary_speed is not None:
        keep.add(primary_speed)
    pts = _downsample_curve(curve, keep)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = 0.0, max(max(ys) * 1.1, 1.0)
    span_x = max(max_x - min_x, 1)
    span_y = max(max_y - min_y, 1.0)

    w, h = 580, 188
    pad_l, pad_r, pad_t, pad_b = 48, 20, 16, 38
    pw = w - pad_l - pad_r
    ph = h - pad_t - pad_b

    def sx(val: float) -> float:
        return pad_l + (val - min_x) / span_x * pw

    def sy(val: float) -> float:
        return pad_t + ph - (val - min_y) / span_y * ph

    poly = ' '.join('%.1f,%.1f' % (sx(x), sy(y)) for x, y in pts)
    parts = [
        '<div class="chart-wrap">',
        '<svg viewBox="0 0 %d %d" role="img" aria-label="%s">' % (w, h, escape(caption or 'Speed curve')),
        '<title>%s</title>' % escape(caption or 'Vibration vs speed'),
    ]
    for frac in (0.0, 0.5, 1.0):
        gy = pad_t + ph * (1.0 - frac)
        gval = min_y + span_y * frac
        parts.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#e2eaf0" stroke-width="1"/>'
                     % (pad_l, gy, w - pad_r, gy))
        parts.append('<text x="%d" y="%.1f" text-anchor="end" font-size="10" fill="#5b7487">%.0f</text>'
                     % (pad_l - 6, gy + 3.5, gval))
    tick_count = min(6, len(pts))
    tick_y = pad_t + ph + 14
    for i in range(tick_count):
        tx_val = min_x + span_x * (i / max(1, tick_count - 1))
        tx = sx(tx_val)
        anchor = 'start' if i == 0 else 'end' if i == tick_count - 1 else 'middle'
        parts.append('<text x="%.1f" y="%d" text-anchor="%s" font-size="10" fill="#5b7487">%.0f</text>'
                     % (tx, tick_y, anchor, tx_val))
    parts.append('<text x="%.1f" y="%d" text-anchor="middle" font-size="10" fill="#5b7487">Speed (mm/s)</text>'
                 % (pad_l + pw / 2.0, h - 6))
    parts.append('<polyline fill="none" stroke="#087d77" stroke-width="2.2" points="%s"/>' % poly)

    by_speed = dict(curve)
    for spd in dip_speeds:
        if spd in by_speed and min_x <= spd <= max_x:
            cx, cy = sx(spd), sy(by_speed[spd])
            parts.append('<circle cx="%.1f" cy="%.1f" r="4" fill="#087d77" stroke="#ffffff" stroke-width="1.5"/>'
                         % (cx, cy))
    for spd in peak_speeds:
        if spd in by_speed and min_x <= spd <= max_x:
            cx, cy = sx(spd), sy(by_speed[spd])
            parts.append('<circle cx="%.1f" cy="%.1f" r="4.5" fill="#b83b24" stroke="#ffffff" stroke-width="1.5"/>'
                         % (cx, cy))
    if primary_speed is not None and primary_speed in by_speed and min_x <= primary_speed <= max_x:
        cx, cy = sx(primary_speed), sy(by_speed[primary_speed])
        parts.append('<circle cx="%.1f" cy="%.1f" r="6.5" fill="none" stroke="#183448" stroke-width="2"/>'
                     % (cx, cy))
    parts.append('</svg>')
    if caption:
        parts.append('<div class="muted" style="font-size:12px;margin-top:4px;">%s</div>' % escape(caption))
    parts.append('</div>')
    return ''.join(parts)


def _svg_horizontal_bars(rows: 'list[tuple[str, float, str, str]]', *,
                         caption: str = '') -> str:
    """Render compact horizontal SVG bars: (label, numeric_value, value_text, color)."""
    valid = [(lbl, float(val), txt, col) for lbl, val, txt, col in rows
             if type(val) in (int, float) and math.isfinite(val) and val >= 0]
    if not valid:
        return ''
    top = max(max(v for _, v, _, _ in valid), 1e-6)
    row_h = 26
    pad_t, pad_b = 8, 8
    h = pad_t + pad_b + row_h * len(valid)
    w = 580
    bar_x = 164
    bar_max = 310
    parts = [
        '<div class="chart-wrap">',
        '<svg viewBox="0 0 %d %d" role="img" aria-label="%s">' % (w, h, escape(caption or 'Comparison chart')),
        '<title>%s</title>' % escape(caption or 'Comparison'),
    ]
    for idx, (lbl, val, txt, col) in enumerate(valid):
        y = pad_t + idx * row_h
        bw = max(2.0, (val / top) * bar_max) if val > 0 else 2.0
        parts.append('<text x="%d" y="%d" text-anchor="end" font-size="11.5" fill="#183448">%s</text>'
                     % (bar_x - 10, y + 16, escape(lbl)))
        parts.append('<rect x="%d" y="%d" width="%.1f" height="14" rx="4" fill="%s"/>'
                     % (bar_x, y + 5, bw, col))
        parts.append('<text x="%.1f" y="%d" font-size="11.5" fill="#4a6578">%s</text>'
                     % (bar_x + bw + 8, y + 16, escape(txt)))
    parts.append('</svg>')
    if caption:
        parts.append('<div class="muted" style="font-size:12px;margin-top:4px;">%s</div>' % escape(caption))
    parts.append('</div>')
    return ''.join(parts)


def _svg_verify_deltas(comparisons: 'list[dict]') -> str:
    all_rows = []
    for row in comparisons:
        if not isinstance(row, dict):
            continue
        spd = row.get('speed')
        direction = row.get('direction')
        pct = row.get('change_pct')
        trend = row.get('trend')
        if (type(spd) is not int or direction not in ('forward', 'reverse')
                or type(pct) not in (int, float) or not math.isfinite(pct)):
            continue
        all_rows.append((spd, direction, float(pct), str(trend or '')))
    if not all_rows:
        return ''
    total_count = len(all_rows)
    if total_count > MAX_VERIFY_SVG_ROWS:
        # Never hide a speed where vibration increased.
        higher_rows = [r for r in all_rows if r[3] == 'higher' or r[2] > 0]
        other_rows = [r for r in all_rows if not (r[3] == 'higher' or r[2] > 0)]
        higher_rows.sort(key=lambda r: (-r[2], r[0]))
        kept_set = set(higher_rows[:MAX_VERIFY_SVG_ROWS])
        rem = MAX_VERIFY_SVG_ROWS - len(kept_set)
        if rem > 0:
            kept_set.update(other_rows[:rem])
        rows = [r for r in all_rows if r in kept_set][:MAX_VERIFY_SVG_ROWS]
        trunc_note = (' Showing %d of %d comparisons (worst vibration increases included).'
                      % (len(rows), total_count))
    else:
        rows = all_rows
        trunc_note = ''

    cap = max(max(abs(pct) for _, _, pct, _ in rows), 10.0)
    row_h = 22
    w = 580
    h = 16 + row_h * len(rows)
    mid_x = 330
    half_w = 155
    parts = [
        '<div class="chart-wrap">',
        '<svg viewBox="0 0 %d %d" role="img" aria-label="Verify vibration change by speed and direction">' % (w, h),
        '<title>Verify vibration change by speed and direction</title>',
        '<line x1="%d" y1="6" x2="%d" y2="%d" stroke="#9fb2c1" stroke-width="1.2"/>'
        % (mid_x, mid_x, h - 6),
    ]
    for idx, (spd, direction, pct, trend) in enumerate(rows):
        y = 8 + idx * row_h
        span = min(abs(pct) / cap, 1.0) * half_w
        bw = max(2.0, span)
        if pct <= 0:
            bx = mid_x - bw
            col = '#087d77' if trend == 'lower' else '#6b879b'
        else:
            bx = mid_x
            col = '#b83b24' if trend == 'higher' else '#6b879b'
        lbl = '%d mm/s %s' % (spd, 'fwd' if direction == 'forward' else 'rev')
        txt = '%+.1f%%' % pct + (' (%s)' % trend if trend and trend not in ('lower', 'higher') else '')
        parts.append('<text x="%d" y="%d" text-anchor="end" font-size="11" fill="#183448">%s</text>'
                     % (mid_x - half_w - 12, y + 14, escape(lbl)))
        parts.append('<rect x="%.1f" y="%d" width="%.1f" height="12" rx="3" fill="%s"/>'
                     % (bx, y + 4, bw, col))
        parts.append('<text x="%d" y="%d" font-size="11" fill="#4a6578">%s</text>'
                     % (mid_x + half_w + 10, y + 14, escape(txt)))
    parts.append('</svg>')
    parts.append('<div class="muted" style="font-size:12px;margin-top:4px;">'
                 'Verify delta vs your prior registers (left of 0%% is lower vibration, right is higher).%s'
                 '</div></div>' % escape(trunc_note))
    return ''.join(parts)


def _safe_configured(settings: dict, driver_name: str, stepper: str, fields: dict,
                     *, tmc_section: str = '') -> bool:
    try:
        return analyze.configured(settings, driver_name, stepper, fields, tmc_section=tmc_section)
    except (ValueError, TypeError, KeyError):
        return False


def _check_motor_conditions(manifest: dict, settings: dict) -> 'tuple[bool, bool]':
    """Return (recorded_match, conditions_complete) against live/config settings."""
    driver_name = manifest.get('driver')
    if not isinstance(driver_name, str) or driver_name not in tmc.DRIVERS:
        return False, False
    try:
        steppers = dataset.measured_steppers(manifest)
    except (KeyError, TypeError):
        return False, False
    is_gen = analyze._is_generic_manifest(manifest)
    try:
        if is_gen:
            if groups.generic_manifest_topology_mismatch(manifest, settings)[0] is not None:
                return False, False
        elif analyze.rail_mismatch(settings, steppers, driver_name) is not None:
            return False, False
    except (SystemExit, ValueError, TypeError, KeyError):
        return False, False

    recorded = dataset.recorded_motor_settings(manifest)
    required_keys = ('run_current', 'microsteps', 'interpolate') + (
        ('slope_control',) if driver_name == '2240' else ()
    )
    complete = isinstance(recorded, dict) and bool(steppers)
    tmc_secs = analyze.manifest_tmc_sections(manifest)
    for stepper, tmc_sec in zip(steppers, tmc_secs):
        if collect.driver_of(settings, stepper) != driver_name:
            return False, False
        try:
            actual = collect.driver_config(settings, stepper, tmc_section=tmc_sec)
        except (SystemExit, ValueError, TypeError, KeyError):
            return False, False
        for req_key in required_keys:
            try:
                if review.motor_value(req_key, actual.get(req_key)) is None:
                    complete = False
            except (ValueError, TypeError):
                return False, False
        measured = recorded.get(stepper) if isinstance(recorded, dict) else None
        if not isinstance(measured, dict):
            complete = False
            continue
        for req_key in required_keys:
            if req_key not in measured or measured.get(req_key) is None:
                complete = False
        for key, old in measured.items():
            if key not in actual:
                continue
            try:
                old_val = review.motor_value(key, old)
                new_val = review.motor_value(key, actual[key])
            except (ValueError, TypeError):
                return False, False
            if old_val is not None and new_val != old_val:
                return False, complete
    return True, complete


def _valid_active_tune_review(
        rev_record: dict,
        tune_entries: 'dict[str, tuple[Path, dict]]',
        generic_tune_entries: 'dict[str, tuple[Path, dict]] | None' = None) -> bool:
    """Confirm review.json cryptographically matches the exact current Tune manifests on disk."""
    if not isinstance(rev_record, dict) or 'kind' in rev_record:
        return False
    token = rev_record.get('id')
    motors = rev_record.get('motors')
    lines = rev_record.get('lines')
    if (not isinstance(token, str) or not token
            or not isinstance(motors, str) or not motors
            or not isinstance(lines, list)):
        return False
    group_keys = rev_record.get('group_keys')
    if isinstance(group_keys, list) and group_keys:
        if not generic_tune_entries:
            return False
        runs = []
        for gk in group_keys:
            pair = generic_tune_entries.get(gk) if isinstance(gk, str) else None
            if pair is None or not review.compared(pair[1]):
                return False
            runs.append(pair[1])
        if collect.run_motors(runs) != motors:
            return False
        return token == review.review_id(lines, runs)
    if any(ch not in ('A', 'B') for ch in motors):
        return False
    runs = []
    for ch in motors:
        pair = tune_entries.get(analyze.MOTOR_AXES[ch])
        if pair is None or not review.compared(pair[1]):
            return False
        runs.append(pair[1])
    if collect.run_motors(runs) != motors:
        return False
    return token == review.review_id(lines, runs)


def _target_key_and_label(manifest: dict) -> 'tuple[str, str, bool]':
    if analyze._is_generic_manifest(manifest):
        carriage = str(manifest.get('carriage') or '?')
        gk = str(manifest.get('group_key') or ('carriage:' + carriage))
        return gk, 'carriage ' + carriage, True
    motor = 'A' if manifest.get('axis') == 'x' else 'B'
    return motor, motor, False


def _in_active_review_for(target_key: str, is_gen: bool, active_tune_review: bool,
                          rev_record: dict) -> bool:
    if not active_tune_review or not isinstance(rev_record, dict):
        return False
    if is_gen:
        return target_key in (rev_record.get('group_keys') or ())
    return target_key in str(rev_record.get('motors') or '')


def _inspect_verify_for_run(home: Path, manifest: dict, combo: 'tmc.Chopper | None',
                            motor: str, active_tune_review: bool,
                            rev_record: dict, verif_record: dict) -> 'tuple[str, str, list[dict]]':
    """Return (verify_kind, verify_note, matched_comparisons) bound to this exact Tune manifest.
    verify_kind is one of: '', 'corrupt', 'unfinished', 'higher', 'inconclusive', 'lower'."""
    if combo is None or not isinstance(manifest.get('winner'), dict) or combo.fields() != manifest.get('winner'):
        return '', '', []
    try:
        run_key = verify_save.run_id(manifest)
    except Exception:
        return '', '', []

    target_key, disp_target, is_gen = _target_key_and_label(manifest)
    subject_note = disp_target if is_gen else ('motor ' + motor)
    matched_comparisons: 'list[dict]' = []
    verif_matches = (
        isinstance(verif_record, dict)
        and (
            verif_record.get('group_key') == target_key
            if is_gen else verif_record.get('motor') == motor
        )
        and verif_record.get('run') == run_key
        and verif_record.get('candidate') in (None, combo.fields())
    )
    if verif_matches and isinstance(verif_record.get('comparisons'), list):
        matched_comparisons = verif_record['comparisons']

    stored_file = home / 'verify' / (run_key + '.json')
    if manifest.get('verification') or stored_file.exists():
        try:
            stored = verify_save._read(run_key)
        except SystemExit:
            return (
                'corrupt',
                'Cannot read stored Verify result for this Tune run — check verify/ or repeat '
                'CHOPPER_TUNE (Save is blocked).',
                matched_comparisons,
            )
        if stored:
            unfinished = stored.get('unfinished') or []
            issues = stored.get('issues') or []
            if unfinished:
                speeds_txt = ', '.join(str(s) for s in unfinished)
                return (
                    'unfinished',
                    'Verify %s did not finish at %s mm/s — check verify.log and driver settings '
                    'before repeating CHOPPER_VERIFY (Save is blocked).' % (disp_target, speeds_txt),
                    matched_comparisons,
                )
            warn_line = verify_save._warning(disp_target, issues)
            if any('change_pct' in point for point in issues if isinstance(point, dict)):
                return 'higher', warn_line, matched_comparisons
            return 'inconclusive', warn_line, matched_comparisons

    if _in_active_review_for(target_key, is_gen, active_tune_review, rev_record):
        raw_unf = rev_record.get('verify_unfinished')
        is_unf = (
            (target_key in raw_unf if isinstance(raw_unf, list) else False)
            if is_gen else (motor in str(raw_unf or ''))
        )
        if is_unf:
            return (
                'unfinished',
                'CHOPPER_VERIFY did not finish on %s — check verify.log before saving.' % subject_note,
                matched_comparisons,
            )
        warnings_map = rev_record.get('verify_warnings')
        if isinstance(warnings_map, dict) and isinstance(warnings_map.get(target_key), str):
            w_line = warnings_map[target_key]
            kind = 'inconclusive' if 'inconclusive' in w_line.lower() else 'higher'
            return kind, w_line, matched_comparisons
        lower_map = rev_record.get('verify_lower')
        if isinstance(lower_map, dict) and isinstance(lower_map.get(target_key), list):
            speeds = [s for s in lower_map[target_key] if type(s) is int and s > 0]
            if len(speeds) >= 2:
                return (
                    'lower',
                    'Lower vibration at %s mm/s in both directions.' % ', '.join(map(str, speeds)),
                    matched_comparisons,
                )

    if verif_matches:
        verif_issues = verif_record.get('issues') or ()
        if 'incomplete' in verif_issues:
            return (
                'unfinished',
                'CHOPPER_VERIFY did not finish on %s — check verify.log before saving.' % subject_note,
                matched_comparisons,
            )
        if verif_record.get('outcome') == 'lower' and isinstance(verif_record.get('speeds'), list):
            speeds = [s for s in verif_record['speeds'] if type(s) is int and s > 0]
            if len(speeds) >= 2:
                return (
                    'lower',
                    'Lower vibration at %s mm/s in both directions.' % ', '.join(map(str, speeds)),
                    matched_comparisons,
                )
        higher_pts = [
            {'speed': c['speed'], 'direction': c['direction'], 'change_pct': float(c['change_pct'])}
            for c in matched_comparisons
            if isinstance(c, dict)
            and type(c.get('speed')) is int
            and c.get('direction') in ('forward', 'reverse')
            and type(c.get('change_pct')) in (int, float)
            and c['change_pct'] > 0
            and (c.get('trend') == 'higher' or verif_record.get('outcome') == 'keep')
        ]
        if higher_pts:
            return 'higher', verify_save._warning(disp_target, higher_pts), matched_comparisons
        if verif_record.get('outcome') == 'inconclusive':
            return 'inconclusive', verify_save._warning(disp_target, []), matched_comparisons

    return '', '', matched_comparisons


def _validation_problem_text(public_name: str, is_standard: bool, manifest: dict) -> str:
    shown = public_name if is_standard else '<%s>' % public_name
    if manifest.get('cleanup_complete') is False:
        return ('Run %s is incomplete. Check the log and restore the driver settings before '
                'homing or repeating the run.' % shown)
    if analyze._is_generic_manifest(manifest) and manifest.get('carriage'):
        return ('Validation incomplete for run %s. Check the measurements and preview a fresh run '
                'with CHOPPER_TUNE CARRIAGE=%s DRY_RUN=1.' % (shown, manifest['carriage']))
    motor = 'A' if manifest.get('axis') == 'x' else 'B'
    return ('Validation incomplete for run %s. Check the measurements and preview a fresh run '
            'with CHOPPER_TUNE MOTOR=%s DRY_RUN=1.' % (shown, motor))


def _resolve_tune_choice(run_path: Path, manifest: dict,
                         name_map: 'dict[Path, tuple[str, bool]]') -> 'tuple[tmc.Chopper | None, str]':
    driver_name = manifest.get('driver')
    driver = tmc.DRIVERS.get(driver_name) if isinstance(driver_name, str) else None
    if driver is None:
        return None, 'Unknown TMC driver in dataset manifest.'
    if dataset.validation_incomplete(manifest):
        pub, is_std = _public_run_label(run_path, name_map)
        return None, _validation_problem_text(pub, is_std, manifest)
    saved = manifest.get('winner')
    ds = dataset.Dataset(run_path)
    hearing = tmc.Hearing.of(None, manifest)
    if isinstance(saved, dict):
        try:
            cand = tmc.Chopper(saved['tbl'], saved['toff'], saved['hstrt'], saved['hend'],
                               saved.get('tpfd'))
        except (KeyError, TypeError):
            return None, 'Invalid winner registers in manifest.json.'
        if tmc.validate(cand, driver) is None and not hearing.skips(cand, driver):
            try:
                analyze.require_winner_data(ds, manifest)
                return cand, ''
            except SystemExit as exc:
                pub, is_std = _public_run_label(run_path, name_map)
                shown = 'datasets/%s' % pub if is_std else 'datasets/<%s>' % pub
                msg = str(exc)
                for raw_path in dict.fromkeys((str(run_path), str(run_path.expanduser()))):
                    if raw_path and '/' in raw_path:
                        msg = msg.replace(raw_path, shown)
                try:
                    res_path = str(run_path.resolve())
                    if res_path and '/' in res_path:
                        msg = msg.replace(res_path, shown)
                except OSError:
                    pass
                return None, msg
    try:
        space = tmc.Space.recorded(manifest)
        aggregates = analyze.aggregate(ds, False, manifest.get('trim') or 0.1)
        ranked = analyze.rank(aggregates, driver, hearing, space)
    except (SystemExit, OSError, ValueError, KeyError, TypeError):
        return None, 'No complete ranked measurements in dataset.'
    if not ranked:
        return None, 'No measured register set fits the driver and hearing limits.'
    return ranked[0]['chopper'], ''


def _classify_tune_run(home: Path, run_path: Path, manifest: dict,
                       settings: 'dict | None', settings_source: str,
                       since: float, restore_corrupt: bool,
                       active_tune_review: bool, rev_record: dict,
                       verif_record: dict,
                       name_map: 'dict[Path, tuple[str, bool]]') -> 'tuple[str, str, tmc.Chopper | None, str, str, list[dict]]':
    axis = manifest.get('axis')
    motor = 'A' if axis == 'x' else 'B'
    target_key, disp_target, is_gen = _target_key_and_label(manifest)
    subject_note = disp_target if is_gen else ('motor ' + motor)
    combo, problem = _resolve_tune_choice(run_path, manifest, name_map)
    if combo is None:
        return STATUS_STALE, problem or 'Run is incomplete; repeat CHOPPER_TUNE.', None, '', '', []
    mtime = _dataset_mtime(run_path)
    if restore_corrupt:
        return STATUS_STALE, 'Cannot verify restored.json rollback timestamp.', combo, '', '', []
    if mtime < since:
        return STATUS_STALE, 'Superseded by a later CHOPPER_RESTORE rollback.', combo, '', '', []

    verify_kind, verify_note, verif_comps = _inspect_verify_for_run(
        home, manifest, combo, motor, active_tune_review, rev_record, verif_record)
    if verify_kind == 'corrupt':
        return STATUS_STALE, verify_note, combo, verify_kind, verify_note, verif_comps

    driver_name = manifest['driver']
    driver = tmc.DRIVERS[driver_name]
    steppers = dataset.measured_steppers(manifest)
    tmc_secs = analyze.manifest_tmc_sections(manifest)
    ds = dataset.Dataset(run_path)
    comparison = manifest.get('tune_comparison')
    uncompared = (
        (comparison is not None and not review.compared(manifest))
        or (manifest.get('search') == 'grid' and manifest.get('validate') == 0
            and not manifest.get('winner'))
    )
    in_active_review = _in_active_review_for(target_key, is_gen, active_tune_review, rev_record)

    if settings is None:
        offline_tail = (
            ' (No Klipper restart sent — confirm loaded settings on the printer.)'
            if settings_source == 'no_restart'
            else ' (Offline snapshot — printer.cfg was not queried.)'
        )
        if manifest.get('autotune') or uncompared:
            return (STATUS_MEASURED,
                    'Measurement not eligible for saving.' + offline_tail,
                    combo, verify_kind, verify_note, verif_comps)
        if verify_kind == 'unfinished':
            return (STATUS_PENDING, verify_note + offline_tail,
                    combo, verify_kind, verify_note, verif_comps)
        if verify_kind == 'higher':
            block_note = (
                ' CHOPPER_SAVE without an override confirmation is blocked.'
                if in_active_review else
                ' CHOPPER_SAVE is blocked (keep your settings or repeat CHOPPER_TUNE).'
            )
            return (STATUS_PENDING,
                    verify_note + block_note + offline_tail,
                    combo, verify_kind, verify_note, verif_comps)
        if verify_kind == 'inconclusive':
            return (STATUS_PENDING,
                    verify_note + ' (CHOPPER_SAVE warns before saving.)' + offline_tail,
                    combo, verify_kind, verify_note, verif_comps)
        if in_active_review:
            return (STATUS_PENDING, 'Waiting for review.' + offline_tail,
                    combo, verify_kind, verify_note, verif_comps)
        return (STATUS_MEASURED,
                'Recorded run.' + offline_tail,
                combo, verify_kind, verify_note, verif_comps)

    managed_now = any(collect.autotune_goal(settings, s) is not None for s in steppers)
    cond_match, cond_complete = _check_motor_conditions(manifest, settings)
    if not cond_match:
        return (STATUS_STALE,
                'Driver settings (run_current, microsteps, interpolate, slope_control or rail) '
                'changed in printer.cfg since this run.',
                combo, verify_kind, verify_note, verif_comps)
    if managed_now:
        if manifest.get('autotune'):
            return (STATUS_MEASURED,
                    'Inspection run under klipper_tmc_autotune (driver_* lines are overridden at startup).',
                    combo, verify_kind, verify_note, verif_comps)
        return (STATUS_STALE,
                'klipper_tmc_autotune was enabled after this run.',
                combo, verify_kind, verify_note, verif_comps)
    if manifest.get('autotune'):
        return (STATUS_STALE,
                'Measured while klipper_tmc_autotune controlled the driver; repeat CHOPPER_TUNE.',
                combo, verify_kind, verify_note, verif_comps)
    try:
        tpfd_problem = (driver.has_tpfd
                        and analyze.fixed_tpfd_refusal(manifest, combo.fields(), settings, ds=ds))
        refusal = analyze.save_refusal(
            settings,
            driver_name,
            *steppers,
            fields=combo.fields(),
            autotune=manifest.get('autotune'),
            manifest=manifest if is_gen else None,
        )
    except (SystemExit, ValueError, TypeError, KeyError):
        return STATUS_STALE, 'Current config cannot be validated for this run.', combo, verify_kind, verify_note, verif_comps
    if tpfd_problem:
        return (STATUS_STALE,
                'Fixed TPFD in config differs from the run conditions.',
                combo, verify_kind, verify_note, verif_comps)
    if refusal:
        return STATUS_STALE, 'Current config rejects saving this run.', combo, verify_kind, verify_note, verif_comps
    if uncompared:
        return (STATUS_MEASURED,
                'Measured without a confirmed final comparison against your registers.',
                combo, verify_kind, verify_note, verif_comps)

    rev_lines = rev_record.get('lines') if isinstance(rev_record, dict) else None
    if isinstance(rev_lines, list) and any(
            isinstance(line, str) and 'Check config edits pending restart' in line
            and (str(manifest.get('carriage') or '') if is_gen else motor) in line.rsplit('for ', 1)[-1]
            for line in rev_lines):
        return (STATUS_STALE,
                'Config files on disk differ from loaded Klipper settings; restart Klipper first.',
                combo, verify_kind, verify_note, verif_comps)

    all_configured = all(_safe_configured(settings, driver_name, s, combo.fields(), tmc_section=sec)
                         for s, sec in zip(steppers, tmc_secs))
    if not cond_complete:
        if all_configured:
            return (STATUS_MEASURED,
                    'Configured driver_* registers match this older dataset, which did not record '
                    'full motor_settings (run_current, microsteps, interpolate) to confirm conditions.',
                    combo, verify_kind, verify_note, verif_comps)
        return (STATUS_MEASURED,
                'Older dataset lacks recorded motor_settings (run_current, microsteps, interpolate); '
                'check the original log before saving.',
                combo, verify_kind, verify_note, verif_comps)

    if all_configured:
        if manifest.get('kept') or (isinstance(comparison, dict)
                                    and combo.fields() == comparison.get('current')):
            return (STATUS_SAVED, 'Active in config (run kept your existing registers).',
                    combo, verify_kind, verify_note, verif_comps)
        return (STATUS_SAVED, 'Active in config and matching recorded measurement conditions.',
                combo, verify_kind, verify_note, verif_comps)

    if isinstance(comparison, dict) and isinstance(comparison.get('current'), dict):
        orig_matches = all(_safe_configured(settings, driver_name, s, comparison['current'],
                                            tmc_section=sec)
                           for s, sec in zip(steppers, tmc_secs))
        if not orig_matches:
            return (STATUS_STALE,
                    'Configured driver_* registers changed after this Tune without matching its winner.',
                    combo, verify_kind, verify_note, verif_comps)

    if verify_kind == 'unfinished':
        return STATUS_PENDING, verify_note, combo, verify_kind, verify_note, verif_comps
    if verify_kind == 'higher':
        if in_active_review:
            return (STATUS_PENDING,
                    '%s Saving %s is blocked without an explicit override confirmation '
                    'in Results or the Klipper console.'
                    % (verify_note, subject_note),
                    combo, verify_kind, verify_note, verif_comps)
        return (STATUS_PENDING,
                '%s Saving %s is blocked (keep your settings or repeat CHOPPER_TUNE).'
                % (verify_note, subject_note),
                combo, verify_kind, verify_note, verif_comps)
    if verify_kind == 'inconclusive':
        return (STATUS_PENDING,
                '%s (Saving %s warns before writing; preview in Results or with '
                'CHOPPER_SAVE DRY_RUN=1.)' % (verify_note, subject_note),
                combo, verify_kind, verify_note, verif_comps)
    if in_active_review:
        return (STATUS_PENDING,
                'Candidate ready for review — confirm in Results or use the full REVIEW '
                'command from tune.log or the Klipper console.',
                combo, verify_kind, verify_note, verif_comps)
    return (STATUS_PENDING,
            'Unsaved candidate (active review was cleared; preview with CHOPPER_SAVE DRY_RUN=1 '
            'or check tune.log / collect.log before saving).',
            combo, verify_kind, verify_note, verif_comps)


def _render_config_section(settings: 'dict | None', settings_source: str,
                           state_data: dict, home: Path) -> str:
    if isinstance(settings, dict) and settings:
        status = STATUS_SAVED
        source_note = (
            'Read from updated config files right after write and RESTART command.'
            if settings_source == 'post_write'
            else 'Read from loaded Klipper configuration at snapshot time.'
        )
    elif settings_source == 'no_restart':
        status = STATUS_MEASURED
        source_note = ('No Klipper restart was sent during this command — live running Klipper '
                       'settings were not re-queried. Confirm active settings on the printer.')
    else:
        status = STATUS_MEASURED
        source_note = ('Offline snapshot — live printer.cfg was not queried during this command. '
                       'Confirm active settings on the printer.')

    parts = [
        '<section data-block="config">',
        '<div class="sec-head"><h2>Printer &amp; Driver Configuration</h2>%s</div>' % _badge(status),
        '<p class="muted">%s</p>' % _esc(source_note, home),
    ]
    if not (isinstance(settings, dict) and settings):
        recorded_rows = []
        for axis, label in (('x', 'A'), ('y', 'B'), ('extruder', 'E')):
            row = state_data.get(axis) if isinstance(state_data, dict) else None
            if isinstance(row, dict) and row.get('regs'):
                spd = (' @ %d mm/s' % row['speed']) if type(row.get('speed')) is int else ''
                recorded_rows.append('Motor %s last recorded registers: %s%s'
                                     % (label, row['regs'], spd))
        if recorded_rows:
            parts.append('<ul class="lines">')
            for line in recorded_rows:
                parts.append('<li>%s</li>' % _esc(line, home))
            parts.append('</ul>')
        parts.append('</section>')
        return ''.join(parts)

    printer_sec = settings.get('printer') if isinstance(settings.get('printer'), dict) else {}
    kinematics = printer_sec.get('kinematics') or 'unknown'
    max_vel = printer_sec.get('max_velocity')
    max_acc = printer_sec.get('max_accel')
    parts.append('<div class="kv-grid">')
    parts.append('<div class="kv"><span>Kinematics</span><strong>%s</strong></div>'
                 % _esc(kinematics, home))
    if max_vel is not None:
        parts.append('<div class="kv"><span>[printer] max_velocity</span><strong>%s mm/s</strong></div>'
                     % _esc(max_vel, home))
    if max_acc is not None:
        parts.append('<div class="kv"><span>[printer] max_accel</span><strong>%s mm/s²</strong></div>'
                     % _esc(max_acc, home))
    parts.append('</div>')

    rows_html = []
    any_partial = False
    if groups.is_generic_cartesian(settings):
        layout = groups.inspect_kinematics(settings)
        for grp in layout.xy_groups:
            axis_txt = '/'.join(a.upper() for a in grp.axes) or '?'
            grp_title = '%s · %s' % (axis_txt, grp.group_key)
            if not grp.drivers:
                rows_html.append(
                    '<tr><td><strong>%s</strong></td><td>—</td><td><code>—</code></td>'
                    '<td><code>no stepper</code></td><td>—</td><td>—</td><td>—</td></tr>'
                    % _esc(grp_title, home)
                )
                continue
            for idx, drv_bind in enumerate(grp.drivers):
                stepper = drv_bind.stepper_section
                drv = drv_bind.driver_model if drv_bind.supported_driver else None
                goal = drv_bind.autotune_goal
                tmc_sec = drv_bind.tmc_section or ''
                sec = (settings.get(tmc_sec) if tmc_sec in settings
                       else settings.get(tmc_sec.lower(), {})) if drv else {}
                default_regs = ('/'.join(str(v) for v in tmc.DRIVERS[drv].default.fields().values())
                                if drv else '—')
                if goal is not None:
                    cfg_regs = 'autotune_tmc (%s)' % goal
                elif drv:
                    cfg_regs, partial = _configured_registers_text(
                        settings, drv, stepper, tmc_section=tmc_sec
                    )
                    if partial:
                        any_partial = True
                        cfg_regs += '*'
                else:
                    cfg_regs = 'no TMC section'
                cur = sec.get('run_current') if isinstance(sec, dict) else None
                cur_text = ('%s A' % cur) if cur is not None else '—'
                st_sec = settings.get(drv_bind.stepper_key)
                msteps = st_sec.get('microsteps') if isinstance(st_sec, dict) else None
                extra = []
                if msteps is not None:
                    extra.append('%s microsteps' % msteps)
                if drv == '2240' and isinstance(sec, dict):
                    sc = sec.get('driver_slope_control', tmc.KLIPPER_DEFAULT_SLOPE_CONTROL)
                    extra.append('SC=%s' % sc)
                vib = (
                    _noise_change_text(grp.group_key, cfg_regs.rstrip('*'), state_data, goal is not None)
                    if idx == 0 else '—'
                )
                name_cell = (
                    '%s (%s)' % (grp_title, stepper)
                    if idx == 0 else '↳ %s' % stepper
                )
                rows_html.append(
                    '<tr><td><strong>%s</strong></td><td>%s</td><td><code>%s</code></td>'
                    '<td><code>%s</code></td><td>%s</td><td>%s</td><td>%s</td></tr>'
                    % (_esc(name_cell, home),
                       _esc(('TMC' + drv) if drv else '—', home),
                       _esc(default_regs, home),
                       _esc(cfg_regs, home),
                       _esc(cur_text, home),
                       _esc(', '.join(extra) or '—', home),
                       _esc(vib, home))
                )
        motor_groups = (('E', 'extruder', ['extruder']),)
    else:
        motor_groups = (
            ('A', 'x', analyze._settings_rail_steppers(settings, 'x')),
            ('B', 'y', analyze._settings_rail_steppers(settings, 'y')),
            ('E', 'extruder', ['extruder']),
        )
    for motor_label, axis_key, steppers in motor_groups:
        for idx, stepper in enumerate(steppers):
            drv = collect.driver_of(settings, stepper)
            goal = collect.autotune_goal(settings, stepper)
            if drv is None and stepper not in settings and goal is None:
                continue
            sec = settings.get('tmc%s %s' % (drv, stepper), {}) if drv else {}
            default_regs = '/'.join(str(v) for v in tmc.DRIVERS[drv].default.fields().values()) if drv else '—'
            if goal is not None:
                cfg_regs = 'autotune_tmc (%s)' % goal
            elif drv:
                cfg_regs, partial = _configured_registers_text(settings, drv, stepper)
                if partial:
                    any_partial = True
                    cfg_regs += '*'
            else:
                cfg_regs = 'no TMC section'
            cur = sec.get('run_current') if isinstance(sec, dict) else None
            cur_text = ('%s A' % cur) if cur is not None else '—'
            msteps = ((settings.get(stepper) or {}).get('microsteps')
                      if isinstance(settings.get(stepper), dict) else None)
            extra = []
            if msteps is not None:
                extra.append('%s microsteps' % msteps)
            if drv == '2240' and isinstance(sec, dict):
                sc = sec.get('driver_slope_control', tmc.KLIPPER_DEFAULT_SLOPE_CONTROL)
                extra.append('SC=%s' % sc)
            vib = (_noise_change_text(axis_key, cfg_regs.rstrip('*'), state_data, goal is not None)
                   if idx == 0 else '—')
            name_cell = '%s (%s)' % (motor_label, stepper) if idx == 0 else '↳ %s' % stepper
            rows_html.append(
                '<tr><td><strong>%s</strong></td><td>%s</td><td><code>%s</code></td>'
                '<td><code>%s</code></td><td>%s</td><td>%s</td><td>%s</td></tr>'
                % (_esc(name_cell, home),
                   _esc(('TMC' + drv) if drv else '—', home),
                   _esc(default_regs, home),
                   _esc(cfg_regs, home),
                   _esc(cur_text, home),
                   _esc(', '.join(extra) or '—', home),
                   _esc(vib, home))
            )
    if rows_html:
        parts.append(
            '<table><thead><tr><th>Motor</th><th>Driver</th><th>Default</th>'
            '<th>Configured</th><th>Current</th><th>Step setup</th><th>Last vs default</th>'
            '</tr></thead><tbody>' + ''.join(rows_html) + '</tbody></table>'
        )
        if any_partial:
            parts.append('<p class="muted">* Omitted driver_* lines use Klipper defaults for that chip.</p>')
    parts.append('</section>')
    return ''.join(parts)


def _render_generic_carriage_section(
        group_key: str,
        tune_entry: 'tuple[Path, dict] | None',
        scan_entry: 'tuple[Path, dict] | None',
        settings: 'dict | None',
        settings_source: str,
        since: float,
        restore_corrupt: bool,
        active_tune_review: bool,
        rev_record: dict,
        verif_record: dict,
        home: Path,
        name_map: 'dict[Path, tuple[str, bool]]') -> str:
    if tune_entry is None and scan_entry is None:
        return ''
    ref_man = tune_entry[1] if tune_entry is not None else scan_entry[1]
    carriage = str(ref_man.get('carriage') or group_key.partition(':')[2] or group_key)
    steppers = dataset.measured_steppers(ref_man) if isinstance(ref_man, dict) else []
    stepper_label = ', '.join(steppers) if steppers else group_key
    slug = re.sub(r'[^a-z0-9_-]+', '-', group_key.lower()).strip('-') or 'carriage'

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map
        )
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % escape(slug, quote=True),
        '<div class="sec-head"><h2>Carriage Chopper Tuning — %s (%s · %s)</h2>%s</div>'
        % (_esc(carriage, home), _esc(group_key, home), _esc(stepper_label, home), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = (manifest.get('tune_comparison')
                      if isinstance(manifest.get('tune_comparison'), dict) else {})
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))
        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _render_gantry_motor_section(axis: str, tune_entry: 'tuple[Path, dict] | None',
                                 scan_entry: 'tuple[Path, dict] | None',
                                 settings: 'dict | None', settings_source: str,
                                 since: float, restore_corrupt: bool,
                                 active_tune_review: bool, rev_record: dict,
                                 verif_record: dict, home: Path,
                                 name_map: 'dict[Path, tuple[str, bool]]') -> str:
    motor = 'A' if axis == 'x' else 'B'
    stepper_label = 'stepper_' + axis
    if tune_entry is None and scan_entry is None:
        return ''

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map)
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % motor.lower(),
        '<div class="sec-head"><h2>Gantry Chopper Tuning — Motor %s (%s)</h2>%s</div>'
        % (motor, stepper_label, _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]

    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = manifest.get('tune_comparison') if isinstance(manifest.get('tune_comparison'), dict) else {}
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))

        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _render_generic_carriage_section(
        group_key: str,
        tune_entry: 'tuple[Path, dict] | None',
        scan_entry: 'tuple[Path, dict] | None',
        settings: 'dict | None',
        settings_source: str,
        since: float,
        restore_corrupt: bool,
        active_tune_review: bool,
        rev_record: dict,
        verif_record: dict,
        home: Path,
        name_map: 'dict[Path, tuple[str, bool]]') -> str:
    if tune_entry is None and scan_entry is None:
        return ''
    ref_man = tune_entry[1] if tune_entry is not None else scan_entry[1]
    carriage = str(ref_man.get('carriage') or group_key.partition(':')[2] or group_key)
    steppers = dataset.measured_steppers(ref_man) if isinstance(ref_man, dict) else []
    stepper_label = ', '.join(steppers) if steppers else group_key
    slug = re.sub(r'[^a-z0-9_-]+', '-', group_key.lower()).strip('-') or 'carriage'

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map
        )
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % escape(slug, quote=True),
        '<div class="sec-head"><h2>Carriage Chopper Tuning — %s (%s · %s)</h2>%s</div>'
        % (_esc(carriage, home), _esc(group_key, home), _esc(stepper_label, home), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = (manifest.get('tune_comparison')
                      if isinstance(manifest.get('tune_comparison'), dict) else {})
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))
        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _classify_extruder(ext_state: dict, ext_mtime: float,
                       settings: 'dict | None', settings_source: str,
                       since_e: float, restore_corrupt: bool,
                       rev_record: dict) -> 'tuple[str, str]':
    driver_name = ext_state.get('driver')
    fields = ext_state.get('fields')
    before = ext_state.get('before')
    if (not isinstance(driver_name, str) or driver_name not in tmc.DRIVERS
            or not isinstance(fields, dict)
            or set(fields) != {'tbl', 'toff', 'hstrt', 'hend'}
            or any(type(v) is not int for v in fields.values())
            or not isinstance(before, dict)
            or not isinstance(before.get('registers'), dict)):
        return STATUS_STALE, 'Invalid extruder.json record; repeat CHOPPER_EXTRUDER.'
    check_copy = dict(ext_state)
    token = check_copy.pop('id', None)
    if token != review.review_id([], [check_copy]):
        return STATUS_STALE, 'Unverified extruder.json checksum; repeat CHOPPER_EXTRUDER.'
    if restore_corrupt or ext_mtime < since_e:
        return STATUS_STALE, 'Superseded by a later CHOPPER_RESTORE rollback.'

    is_ext_review = (
        isinstance(rev_record, dict)
        and rev_record.get('kind') == 'extruder'
        and rev_record.get('motors') == 'E'
        and rev_record.get('id') == review.measurement_id(rev_record, ext_state)
    )
    if settings is None:
        tail = ('No Klipper restart sent — confirm loaded settings on the printer.'
                if settings_source == 'no_restart'
                else 'Offline snapshot — live printer.cfg was not queried.')
        if ext_state.get('autotune'):
            return STATUS_MEASURED, 'Measured under klipper_tmc_autotune. ' + tail
        if is_ext_review:
            return (STATUS_PENDING,
                    'Waiting for review (confirm in Results or use the full REVIEW command '
                    'from extruder.log). ' + tail)
        return STATUS_MEASURED, tail

    try:
        now = review.measurement_settings(settings, 'E')
    except (SystemExit, KeyError, TypeError, ValueError):
        return STATUS_STALE, 'Extruder driver section missing or unreadable in current config.'

    required_before = ('driver', 'run_current', 'microsteps', 'interpolate',
                       'rotation_distance', 'stealthchop_threshold') + (
        ('slope_control',) if driver_name == '2240' else ()
    )
    if any(before.get(k) is None or now.get(k) is None for k in required_before):
        return (STATUS_MEASURED,
                'Incomplete extruder measurement conditions in extruder.json or config; '
                'check the log before saving.')

    for key, val in now.items():
        if key in ('registers', 'kinematics'):
            continue
        if (key == 'autotune' and driver_name == '2208' and val is None
                and isinstance(before.get('autotune'), str)):
            continue
        if before.get(key) != val:
            return STATUS_STALE, 'Extruder %s changed in config since CHOPPER_EXTRUDER.' % key

    if now.get('autotune'):
        return (STATUS_MEASURED,
                'Inspection run under klipper_tmc_autotune (cannot be saved while autotune_tmc is active).')

    expected_saved = dict(before['registers'], **fields)
    if now['registers'] == expected_saved:
        if expected_saved == before['registers']:
            return STATUS_SAVED, 'Active in config (run kept your existing extruder registers).'
        return STATUS_SAVED, 'Saved in [tmc%s extruder] and matching recorded measurement conditions.' % driver_name

    if not extruder.comparison_refusal(ext_state, settings):
        if is_ext_review:
            return (STATUS_PENDING,
                    'Candidate ready to save — confirm in Results or use the full REVIEW '
                    'command from extruder.log or the Klipper console.')
        return (STATUS_PENDING,
                'Unsaved extruder candidate — preview with CHOPPER_SAVE DRY_RUN=1 or check '
                'extruder.log before saving.')
    return STATUS_STALE, 'Configured extruder registers changed since CHOPPER_EXTRUDER.'


def _render_extruder_section(home: Path, settings: 'dict | None', settings_source: str,
                             since_e: float, restore_corrupt: bool, rev_record: dict) -> str:
    ext_path = home / 'extruder.json'
    if not ext_path.is_file():
        return ''
    ext_state = dataset.load_json(ext_path)
    if not ext_state:
        return (
            '<section data-block="extruder">'
            '<div class="sec-head"><h2>Extruder Chopper Tuning (Motor E)</h2>%s</div>'
            '<p class="muted">Unreadable extruder.json; repeat CHOPPER_EXTRUDER.</p></section>'
            % _badge(STATUS_STALE)
        )
    status, reason = _classify_extruder(
        ext_state, _safe_mtime(ext_path), settings, settings_source,
        since_e, restore_corrupt, rev_record)
    driver_name = str(ext_state.get('driver') or '')
    driver = tmc.DRIVERS.get(driver_name)
    fields = ext_state.get('fields') if isinstance(ext_state.get('fields'), dict) else {}
    before = ext_state.get('before') if isinstance(ext_state.get('before'), dict) else {}
    before_regs = before.get('registers') if isinstance(before.get('registers'), dict) else {}
    merged_fields = dict(before_regs, **fields) if before_regs and fields else fields
    speed = ext_state.get('speed')
    speed_txt = ('%g mm/s' % float(speed)) if type(speed) in (int, float) else '—'

    parts = [
        '<section data-block="extruder">',
        '<div class="sec-head"><h2>Extruder Chopper Tuning (Motor E)</h2>%s</div>' % _badge(status),
        '<p class="muted">%s</p>' % _esc(reason, home),
        '<div class="kv-grid">',
        '<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
        % escape(_combo_text(merged_fields, driver_name), quote=True),
        '<div class="kv"><span>Prior registers</span><strong><code>%s</code></strong></div>'
        % escape(_combo_text(before_regs, driver_name), quote=True),
        '<div class="kv"><span>Filament speed &amp; current</span><strong>%s · %s</strong></div>'
        % (escape(speed_txt, quote=True),
           escape(('%g A' % before['run_current']) if type(before.get('run_current')) in (int, float) else '—',
                  quote=True)),
    ]
    if (driver is not None and set(fields) >= {'tbl', 'toff', 'hstrt', 'hend'}
            and all(type(fields[k]) is int for k in ('tbl', 'toff', 'hstrt', 'hend'))):
        combo = tmc.Chopper(fields['tbl'], fields['toff'], fields['hstrt'], fields['hend'])
        parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                     % (tmc.chopper_freq_hz(combo, driver) / 1000.0, tmc.effective_hysteresis(combo)))
    parts.append('</div>')

    comp = ext_state.get('comparison')
    if isinstance(comp, list) and comp:
        bars = []
        stock_4 = {k: v for k, v in driver.default.fields().items() if k != 'tpfd'} if driver else {}
        prior_4 = {k: v for k, v in before_regs.items() if k != 'tpfd'}
        for row in comp[:5]:
            if not isinstance(row, dict) or not isinstance(row.get('fields'), dict):
                continue
            mags = row.get('magnitudes')
            if not isinstance(mags, list) or not mags or not all(type(v) in (int, float) for v in mags):
                continue
            rf = row['fields']
            mean_v = sum(mags) / len(mags)
            reg_str = _combo_text(rf, driver_name)
            if rf == fields:
                bars.append(('Selected ' + reg_str, mean_v, '%.0f mean' % mean_v, '#087d77'))
            elif rf == prior_4:
                bars.append(('Your prior ' + reg_str, mean_v, '%.0f mean' % mean_v, '#3b73a2'))
            elif rf == stock_4:
                bars.append(('Defaults ' + reg_str, mean_v, '%.0f mean' % mean_v, '#7d93a6'))
        if len(bars) >= 2:
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired extruder comparison at %s filament speed (lower vibration).' % speed_txt,
            ))
    parts.append('</section>')
    return ''.join(parts)


def _render_generic_carriage_section(
        group_key: str,
        tune_entry: 'tuple[Path, dict] | None',
        scan_entry: 'tuple[Path, dict] | None',
        settings: 'dict | None',
        settings_source: str,
        since: float,
        restore_corrupt: bool,
        active_tune_review: bool,
        rev_record: dict,
        verif_record: dict,
        home: Path,
        name_map: 'dict[Path, tuple[str, bool]]') -> str:
    if tune_entry is None and scan_entry is None:
        return ''
    ref_man = tune_entry[1] if tune_entry is not None else scan_entry[1]
    carriage = str(ref_man.get('carriage') or group_key.partition(':')[2] or group_key)
    steppers = dataset.measured_steppers(ref_man) if isinstance(ref_man, dict) else []
    stepper_label = ', '.join(steppers) if steppers else group_key
    slug = re.sub(r'[^a-z0-9_-]+', '-', group_key.lower()).strip('-') or 'carriage'

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map
        )
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % escape(slug, quote=True),
        '<div class="sec-head"><h2>Carriage Chopper Tuning — %s (%s · %s)</h2>%s</div>'
        % (_esc(carriage, home), _esc(group_key, home), _esc(stepper_label, home), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = (manifest.get('tune_comparison')
                      if isinstance(manifest.get('tune_comparison'), dict) else {})
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))
        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _valid_current_review(rev_record: dict, rows: dict) -> bool:
    if (not isinstance(rev_record, dict) or rev_record.get('kind') != 'current'
            or not isinstance(rev_record.get('motors'), str)
            or any(ch not in ('A', 'B') for ch in rev_record['motors'])
            or not isinstance(rev_record.get('settings'), dict) or not rev_record['settings']
            or any(m not in ('A', 'B') or not isinstance(v, dict)
                   for m, v in rev_record['settings'].items())
            or any(ch not in rev_record['settings'] for ch in rev_record['motors'])):
        return False
    subset = {m: rows.get(m) for m in rev_record['settings']}
    if any(v is None for v in subset.values()):
        return False
    return rev_record.get('id') == review.measurement_id(rev_record, subset)


def _render_current_section(home: Path, settings: 'dict | None', settings_source: str,
                            restored: 'dict[str, float]', restore_corrupt: bool,
                            rev_record: dict) -> str:
    cur_path = home / 'current.json'
    if not cur_path.is_file():
        return ''
    data = dataset.load_json(cur_path)
    rows = {}
    for motor in ('A', 'B'):
        entry = data.get(motor) if isinstance(data, dict) else None
        if (isinstance(entry, dict)
                and type(entry.get('recommended')) in (int, float)
                and type(entry.get('threshold')) in (int, float)
                and 0 < entry['threshold'] <= entry['recommended'] <= 100):
            rows[motor] = entry
    if not rows:
        return (
            '<section data-block="current">'
            '<div class="sec-head"><h2>Run Current Estimate (Free-Air Stress)</h2>%s</div>'
            '<p class="muted">Invalid current.json; repeat CHOPPER_CURRENT.</p></section>'
            % _badge(STATUS_STALE)
        )

    mtime = _safe_mtime(cur_path)
    is_cur_review = _valid_current_review(rev_record, rows)
    rev_measured_motors = set(rev_record['settings']) if is_cur_review else set()
    rev_save_motors = set(rev_record['motors']) if is_cur_review else set()
    rev_measured_at = rev_record.get('measured_at') if is_cur_review else None
    rev_rolled_back = (
        is_cur_review
        and type(rev_measured_at) is int
        and any(restored.get(m, 0.0) > rev_measured_at / 1e9 for m in rev_measured_motors)
    )

    configured_amps: 'dict[str, float]' = {}
    now_settings: 'dict[str, dict]' = {}
    multi_motor_set: 'set[str]' = set()
    autotune_set: 'set[str]' = set()
    incomplete_set: 'set[str]' = set()
    missing_driver_set: 'set[str]' = set()

    has_settings = isinstance(settings, dict) and bool(settings)
    if has_settings:
        for motor, axis in (('A', 'x'), ('B', 'y')):
            if motor not in rows:
                continue
            stepper = 'stepper_' + axis
            if len(analyze._settings_rail_steppers(settings, axis)) > 1:
                multi_motor_set.add(motor)
            if collect.autotune_goal(settings, stepper) is not None:
                autotune_set.add(motor)
            drv = collect.driver_of(settings, stepper)
            if drv is None:
                missing_driver_set.add(motor)
                continue
            sec = settings.get('tmc%s %s' % (drv, stepper), {})
            try:
                val = float(sec['run_current'])
                if math.isfinite(val) and val > 0:
                    configured_amps[motor] = val
                else:
                    incomplete_set.add(motor)
            except (KeyError, TypeError, ValueError):
                incomplete_set.add(motor)
                continue
            try:
                now_m = review.measurement_settings(settings, motor)
                req_keys = ('run_current', 'microsteps', 'interpolate',
                            'rotation_distance', 'kinematics') + (
                    ('slope_control',) if drv == '2240' else ()
                )
                if any(now_m.get(k) is None for k in req_keys):
                    incomplete_set.add(motor)
                else:
                    now_settings[motor] = now_m
            except (SystemExit, KeyError, TypeError, ValueError):
                incomplete_set.add(motor)

    rev_motor_matches: 'dict[str, bool]' = {}
    if has_settings and is_cur_review:
        for m, before in rev_record['settings'].items():
            if (m in multi_motor_set or m in missing_driver_set
                    or m in incomplete_set or m not in now_settings):
                rev_motor_matches[m] = False
                continue
            after = now_settings[m]
            req_keys = ('driver', 'run_current', 'microsteps', 'interpolate',
                        'rotation_distance', 'kinematics', 'stealthchop_threshold') + (
                ('slope_control',) if after.get('driver') == '2240' else ()
            )
            rev_motor_matches[m] = (
                not any(before.get(k) is None or after.get(k) is None for k in req_keys)
                and all(after.get(k) == before.get(k) for k in after)
            )
    rev_batch_incomplete = any(m in incomplete_set for m in rev_measured_motors)
    rev_batch_valid = (
        is_cur_review
        and not rev_rolled_back
        and bool(rev_save_motors)
        and all(rev_motor_matches.get(m, False) for m in rev_measured_motors)
    )

    per_motor: 'dict[str, tuple[str, str]]' = {}
    for motor, entry in rows.items():
        thr = float(entry['threshold'])
        rec = float(entry['recommended'])
        since_m = restored.get(motor, 0.0)
        if restore_corrupt or mtime < since_m or (motor in rev_measured_motors and rev_rolled_back):
            per_motor[motor] = (STATUS_STALE, 'Superseded by a later CHOPPER_RESTORE rollback.')
        elif motor in multi_motor_set:
            per_motor[motor] = (STATUS_STALE,
                                'Multi-motor axis configured; CHOPPER_CURRENT does not apply to AWD rails.')
        elif not has_settings:
            tail = ('No Klipper restart sent — confirm loaded settings on the printer.'
                    if settings_source == 'no_restart'
                    else 'Offline snapshot — live printer.cfg was not queried.')
            if motor in rev_save_motors:
                per_motor[motor] = (
                    STATUS_PENDING,
                    'Waiting for confirmation for motor %s (use Results or the full REVIEW '
                    'command from current.log). %s' % (rev_record['motors'], tail),
                )
            else:
                per_motor[motor] = (STATUS_MEASURED, 'Recorded free-air estimate. ' + tail)
        elif motor in missing_driver_set:
            per_motor[motor] = (STATUS_STALE, 'Missing supported TMC driver section in current config.')
        elif motor in rev_save_motors:
            before_cur = rev_record['settings'][motor].get('run_current')
            bounds_ok = type(before_cur) in (int, float) and (0 < thr <= rec < float(before_cur))
            if not bounds_ok:
                per_motor[motor] = (STATUS_STALE, 'Invalid current review bounds; repeat CHOPPER_CURRENT.')
            elif rev_batch_valid:
                at_note = ' (klipper_tmc_autotune is active)' if motor in autotune_set else ''
                per_motor[motor] = (
                    STATUS_PENDING,
                    'Waiting for confirmation for motor %s — confirm in Results or use the '
                    'full REVIEW command from current.log or the Klipper console%s.'
                    % (rev_record['motors'], at_note),
                )
            elif rev_batch_incomplete:
                per_motor[motor] = (
                    STATUS_MEASURED,
                    'Stepper/driver options are incomplete; measurement conditions cannot be confirmed.',
                )
            elif not rev_motor_matches.get(motor, False):
                per_motor[motor] = (
                    STATUS_STALE,
                    'Driver settings changed since CHOPPER_CURRENT; repeat before saving.',
                )
            else:
                per_motor[motor] = (
                    STATUS_STALE,
                    'Paired review expired after settings changed on the other axis; repeat CHOPPER_CURRENT.',
                )
        elif motor in configured_amps and math.isclose(configured_amps[motor], rec, abs_tol=1e-6):
            if motor in incomplete_set:
                per_motor[motor] = (
                    STATUS_MEASURED,
                    'Configured run_current equals %.2f A, but stepper/driver options are incomplete '
                    'to confirm conditions.' % rec,
                )
            elif motor in autotune_set:
                per_motor[motor] = (
                    STATUS_MEASURED,
                    'Configured run_current equals %.2f A while klipper_tmc_autotune is active; '
                    'current.json records amps only.' % rec,
                )
            else:
                per_motor[motor] = (
                    STATUS_SAVED,
                    'Configured run_current matches %.2f A (confirms run_current match only; '
                    'current.json does not store prior registers or microsteps).' % rec,
                )
        else:
            cfg_part = (
                'printer.cfg uses %.2f A' % configured_amps[motor]
                if motor in configured_amps else
                'run_current missing in printer.cfg'
            )
            if is_cur_review and motor not in rev_measured_motors:
                active_lbl = ('motor ' + rev_record['motors']) if rev_record['motors'] else 'unchanged current'
                per_motor[motor] = (
                    STATUS_MEASURED,
                    'Earlier unsaved estimate (%s; active review covers %s).' % (cfg_part, active_lbl),
                )
            else:
                per_motor[motor] = (
                    STATUS_MEASURED,
                    'Free-air skip threshold measured (%s).' % cfg_part,
                )

    unique_statuses = list(dict.fromkeys(st for st, _ in per_motor.values()))
    if len(unique_statuses) == 1:
        status = unique_statuses[0]
        if len(per_motor) == 1:
            (only_m, (_, only_note)), = per_motor.items()
            reason = 'Motor %s: %s' % (only_m, only_note)
        else:
            reason = ' '.join('Motor %s: %s' % (m, note) for m, (_, note) in per_motor.items())
    else:
        if STATUS_PENDING in unique_statuses:
            status = STATUS_PENDING
        elif all(s == STATUS_STALE for s in unique_statuses):
            status = STATUS_STALE
        else:
            status = STATUS_MEASURED
        reason = ' '.join(
            'Motor %s (%s): %s' % (m, STATUS_LABELS[st], note)
            for m, (st, note) in per_motor.items()
        )

    parts = [
        '<section data-block="current">',
        '<div class="sec-head"><h2>Run Current Estimate (Free-Air Stress)</h2>%s</div>' % _badge(status),
        '<p class="muted">%s</p>' % _esc(reason, home),
        '<table><thead><tr><th>Motor</th><th>Skip threshold</th><th>Recommended</th>'
        '<th>Margin</th><th>Configured</th><th>Status</th></tr></thead><tbody>',
    ]
    bars = []
    for motor, entry in rows.items():
        thr = float(entry['threshold'])
        rec = float(entry['recommended'])
        margin = entry.get('margin')
        margin_txt = ('%.1fx' % float(margin)) if type(margin) in (int, float) else '—'
        cfg = configured_amps.get(motor)
        cfg_txt = ('%.2f A' % cfg) if cfg is not None else '—'
        m_status, m_note = per_motor[motor]
        parts.append(
            '<tr data-motor="%s" data-motor-status="%s"><td><strong>Motor %s</strong></td>'
            '<td>%.2f A</td><td><strong>%.2f A</strong></td>'
            '<td>%s</td><td>%s</td>'
            '<td>%s<div class="muted" style="font-size:12px;margin-top:3px;">%s</div></td></tr>'
            % (motor, m_status, motor, thr, rec,
               escape(margin_txt, quote=True), escape(cfg_txt, quote=True),
               _badge(m_status), _esc(m_note, home))
        )
        bars.append(('Motor %s skip threshold' % motor, thr, '%.2f A' % thr, '#b83b24'))
        bars.append(('Motor %s recommended' % motor, rec, '%.2f A (%s)' % (rec, margin_txt), '#087d77'))
        if cfg is not None:
            bars.append(('Motor %s configured' % motor, cfg, '%.2f A' % cfg, '#3b73a2'))
    parts.append('</tbody></table>')
    parts.append(_svg_horizontal_bars(
        bars,
        caption='Free-air current comparison (A). Does not measure nozzle drag on plastic.',
    ))
    parts.append('</section>')
    return ''.join(parts)


def _render_generic_carriage_section(
        group_key: str,
        tune_entry: 'tuple[Path, dict] | None',
        scan_entry: 'tuple[Path, dict] | None',
        settings: 'dict | None',
        settings_source: str,
        since: float,
        restore_corrupt: bool,
        active_tune_review: bool,
        rev_record: dict,
        verif_record: dict,
        home: Path,
        name_map: 'dict[Path, tuple[str, bool]]') -> str:
    if tune_entry is None and scan_entry is None:
        return ''
    ref_man = tune_entry[1] if tune_entry is not None else scan_entry[1]
    carriage = str(ref_man.get('carriage') or group_key.partition(':')[2] or group_key)
    steppers = dataset.measured_steppers(ref_man) if isinstance(ref_man, dict) else []
    stepper_label = ', '.join(steppers) if steppers else group_key
    slug = re.sub(r'[^a-z0-9_-]+', '-', group_key.lower()).strip('-') or 'carriage'

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map
        )
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % escape(slug, quote=True),
        '<div class="sec-head"><h2>Carriage Chopper Tuning — %s (%s · %s)</h2>%s</div>'
        % (_esc(carriage, home), _esc(group_key, home), _esc(stepper_label, home), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = (manifest.get('tune_comparison')
                      if isinstance(manifest.get('tune_comparison'), dict) else {})
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))
        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _valid_ceiling_label(val) -> bool:
    if not isinstance(val, str):
        return False
    match = re.fullmatch(r'<?([0-9]{1,6}(?:\.[0-9]+)?)k?\+?', val)
    return bool(match and float(match.group(1)) > 0)


def _render_envelope_section(home: Path, since_ab: float, restore_corrupt: bool) -> str:
    env_path = home / 'envelope.json'
    if not env_path.is_file():
        return ''
    data = dataset.load_json(env_path)
    motors = {}
    for motor in ('A', 'B'):
        row = data.get(motor) if isinstance(data, dict) else None
        if (isinstance(row, dict)
                and _valid_ceiling_label(row.get('speed'))
                and _valid_ceiling_label(row.get('accel'))):
            motors[motor] = row
    if not motors:
        return (
            '<section data-block="envelope">'
            '<div class="sec-head"><h2>Torque &amp; Speed Envelope</h2>%s</div>'
            '<p class="muted">Invalid envelope.json; repeat CHOPPER_ENVELOPE.</p></section>'
            % _badge(STATUS_STALE)
        )
    if restore_corrupt or _safe_mtime(env_path) < since_ab:
        status = STATUS_STALE
        reason = 'Superseded by a later CHOPPER_RESTORE rollback.'
    else:
        status = STATUS_MEASURED
        reason = 'Diagnostic free-air torque ceilings at the configured run_current (no automatic config write).'

    parts = [
        '<section data-block="envelope">',
        '<div class="sec-head"><h2>Torque &amp; Speed Envelope</h2>%s</div>' % _badge(status),
        '<p class="muted">%s</p>' % _esc(reason, home),
        '<div class="kv-grid">',
    ]
    for motor, row in motors.items():
        parts.append(
            '<div class="kv"><span>Motor %s tested ceiling</span>'
            '<strong>%s mm/s · %s mm/s²</strong></div>'
            % (motor, escape(row['speed'], quote=True), escape(row['accel'], quote=True))
        )
    rec = data.get('recommend') if isinstance(data, dict) else None
    if isinstance(rec, dict) and type(rec.get('max_velocity')) in (int, float) and type(rec.get('max_accel')) in (int, float):
        approx = ' (AWD approximate)' if rec.get('approximate') == 'AWD' else ''
        prefix = 'Tested up to' if rec.get('untested') else 'Suggested cap'
        parts.append(
            '<div class="kv"><span>%s [printer]%s</span>'
            '<strong>≤ %g mm/s · ≤ %g mm/s²</strong></div>'
            % (escape(prefix, quote=True), escape(approx, quote=True),
               rec['max_velocity'], rec['max_accel'])
        )
        if type(rec.get('print_accel')) in (int, float) and rec['print_accel'] > 0:
            crisp = (' (crisp ≤ %g)' % rec['print_accel_crisp']
                     if type(rec.get('print_accel_crisp')) in (int, float) else '')
            parts.append(
                '<div class="kv"><span>Slicer print_accel</span><strong>≤ %g mm/s²%s</strong></div>'
                % (rec['print_accel'], escape(crisp, quote=True))
            )
    parts.append('</div></section>')
    return ''.join(parts)


def _render_belts_section(home: Path, since_ab: float, restore_corrupt: bool) -> str:
    belts_path = home / 'belts.json'
    if not belts_path.is_file():
        return ''
    peaks_data = dataset.load_json(belts_path)
    fa = peaks_data.get('A') if isinstance(peaks_data, dict) else None
    fb = peaks_data.get('B') if isinstance(peaks_data, dict) else None
    if not (type(fa) in (int, float) and type(fb) in (int, float)
            and math.isfinite(fa) and math.isfinite(fb) and 0 < fa <= 10000 and 0 < fb <= 10000):
        return (
            '<section data-block="belts">'
            '<div class="sec-head"><h2>CoreXY / H-Bot Belt Pluck Balance</h2>%s</div>'
            '<p class="muted">Invalid belts.json; repeat CHOPPER_BELTS.</p></section>'
            % _badge(STATUS_STALE)
        )
    gap = peaks_data.get('gap_pct')
    legacy = (
        set(peaks_data) == {'A', 'B'}
        or not (40 <= fa <= 1000 and 40 <= fb <= 1000)
        or 'harmonic_order' not in peaks_data
        or peaks_data.get('harmonic_order') is not None
        or type(gap) not in (int, float)
        or not (0 <= gap < 200)
    )
    if legacy:
        status = STATUS_STALE
        reason = 'Earlier belt estimate format; repeat CHOPPER_BELTS for verified pluck peaks.'
        gap_val = abs(fa - fb) / ((fa + fb) / 2.0) * 100.0
    elif restore_corrupt or _safe_mtime(belts_path) < since_ab:
        status = STATUS_STALE
        reason = 'Superseded by a later CHOPPER_RESTORE rollback.'
        gap_val = float(gap)
    else:
        status = STATUS_MEASURED
        gap_val = float(gap)
        reason = ('Measured pluck peaks (gap %.2f%%). Harmonic order is unknown — verify equal free '
                  'spans before adjusting tension.' % gap_val)

    parts = [
        '<section data-block="belts">',
        '<div class="sec-head"><h2>CoreXY / H-Bot Belt Pluck Balance</h2>%s</div>' % _badge(status),
        '<p class="muted">%s</p>' % _esc(reason, home),
        _svg_horizontal_bars([
            ('Belt A peak', float(fa), '%.1f Hz' % fa, '#087d77'),
            ('Belt B peak', float(fb), '%.1f Hz (gap %.2f%%)' % (fb, gap_val), '#3b73a2'),
        ], caption='Repeatable pluck peak frequencies on equal belt spans.'),
        '</section>',
    ]
    return ''.join(parts)


def _render_map_sections(home: Path, map_entries: 'dict[str, tuple[Path, dict]]',
                         settings: 'dict | None', since_ab: float,
                         restore_corrupt: bool,
                         name_map: 'dict[Path, tuple[str, bool]]') -> str:
    map_path = home / 'map.json'
    map_json = dataset.load_json(map_path) if map_path.is_file() else {}
    map_mtime = _safe_mtime(map_path) if map_path.is_file() else 0.0
    sections = []

    for axis, motor in (('x', 'A'), ('y', 'B')):
        entry = map_json.get(motor) if isinstance(map_json, dict) else None
        ds_pair = map_entries.get(axis)
        if entry is None and ds_pair is None:
            continue

        stale_reason = ''
        if restore_corrupt:
            stale_reason = 'Cannot verify restored.json rollback timestamp.'
        elif isinstance(entry, dict):
            if entry.get('method') != resonance_map.MAP_METHOD:
                stale_reason = 'Recorded with an older smoothed peak method; repeat CHOPPER_MAP.'
            elif entry.get('complete') is not True:
                stale_reason = 'Resonance map incomplete; repeat CHOPPER_MAP.'
            elif map_mtime and map_mtime < since_ab:
                stale_reason = 'Superseded by a later CHOPPER_RESTORE rollback.'
        elif ds_pair is not None:
            m_path, m_man = ds_pair
            if _dataset_mtime(m_path) < since_ab:
                stale_reason = 'Superseded by a later CHOPPER_RESTORE rollback.'
            elif m_man.get('cleanup_complete') is False:
                stale_reason = 'Resonance map did not complete driver cleanup; repeat CHOPPER_MAP.'

        if not stale_reason and settings is not None and ds_pair is not None:
            _, m_man = ds_pair
            cond_ok, _ = _check_motor_conditions(m_man, settings)
            if not cond_ok:
                stale_reason = 'Driver settings changed in config since this map was recorded.'
            else:
                drv_name = m_man.get('driver')
                rec_regs = m_man.get('registers')
                if (isinstance(drv_name, str) and drv_name in tmc.DRIVERS
                        and isinstance(rec_regs, dict)):
                    full_regs = tmc.baseline_chopper(
                        rec_regs, default=tmc.DRIVERS[drv_name].default).fields()
                    if not _safe_configured(settings, drv_name, 'stepper_' + axis, full_regs):
                        stale_reason = 'Configured driver_* registers changed after this map was recorded.'

        status = STATUS_STALE if stale_reason else STATUS_MEASURED
        reason = stale_reason or 'Vibration vs belt speed on the active chopper registers.'
        peaks_list = (entry.get('peaks') if isinstance(entry, dict) and isinstance(entry.get('peaks'), list)
                      else [])
        dips_list = (entry.get('dips') if isinstance(entry, dict) and isinstance(entry.get('dips'), list)
                     else [])
        advice = entry.get('advice') if isinstance(entry, dict) and isinstance(entry.get('advice'), str) else ''

        parts = [
            '<section data-block="map-%s">' % motor.lower(),
            '<div class="sec-head"><h2>Speed Resonance Map — Motor %s (stepper_%s)</h2>%s</div>'
            % (motor, axis, _badge(status)),
            '<p class="muted">%s</p>' % _esc(reason, home),
            '<div class="kv-grid">',
            '<div class="kv"><span>Vibration peaks (VFA risk)</span><strong>%s</strong></div>'
            % escape((', '.join('%d mm/s' % s for s in peaks_list)) if peaks_list else 'none', quote=True),
            '<div class="kv"><span>Low-vibration cruise dips</span><strong>%s</strong></div>'
            % escape((', '.join('%d mm/s' % s for s in dips_list)) if dips_list else 'none', quote=True),
            '</div>',
        ]
        if advice:
            parts.append('<div class="note-box"><strong>Print speed check:</strong> %s</div>'
                         % _esc(advice, home))
        if ds_pair is not None:
            m_path, _ = ds_pair
            try:
                curve = find_speed.build_curve(dataset.Dataset(m_path))
            except (SystemExit, OSError, ValueError, KeyError, TypeError):
                curve = []
            if len(curve) >= 2:
                if not peaks_list and not dips_list and status == STATUS_MEASURED:
                    mags = [m for _, m in curve]
                    peaks_list = [curve[i][0] for i in peaks.find_peaks(mags)]
                    dips_list = [curve[i][0] for i in peaks.find_valleys(mags)]
                parts.append(_svg_speed_curve(
                    curve,
                    peak_speeds=peaks_list,
                    dip_speeds=dips_list,
                    caption='Belt speed curve (mm/s). Red dots mark vibration peaks; teal dots mark low-vibration valleys.',
                ))
            parts.append('<p class="muted">Map report: <code>%s</code></p>'
                         % escape(_report_ref(m_path, name_map), quote=True))
        parts.append('</section>')
        sections.append(''.join(parts))
    return ''.join(sections)


def _render_repeatability_section(home: Path) -> str:
    rep_path = home / 'repeatability.json'
    if not rep_path.is_file():
        return ''
    rep = dataset.load_json(rep_path)
    if not rep:
        return ''
    complete = rep.get('complete') is True and rep.get('cleanup_complete') is True
    status = STATUS_MEASURED if complete else STATUS_STALE
    motor = rep.get('motor') if rep.get('motor') in ('A', 'B') else '?'
    speed = rep.get('speed') if type(rep.get('speed')) is int else 0
    reason = ('Eight-pair back-to-back repeatability check at %d mm/s (no register changes).' % speed
              if complete else 'Interrupted or incomplete repeatability run.')
    parts = [
        '<section data-block="repeatability">',
        '<div class="sec-head"><h2>Measurement Repeatability — Motor %s</h2>%s</div>'
        % (escape(motor, quote=True), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    lines = rep.get('lines')
    if isinstance(lines, list):
        clean_lines = [line for line in lines if isinstance(line, str) and line.strip()]
        if clean_lines:
            parts.append('<ul class="lines">')
            for line in clean_lines[:6]:
                parts.append('<li>%s</li>' % _esc(line, home))
            parts.append('</ul>')
    parts.append('</section>')
    return ''.join(parts)


def _render_generic_carriage_section(
        group_key: str,
        tune_entry: 'tuple[Path, dict] | None',
        scan_entry: 'tuple[Path, dict] | None',
        settings: 'dict | None',
        settings_source: str,
        since: float,
        restore_corrupt: bool,
        active_tune_review: bool,
        rev_record: dict,
        verif_record: dict,
        home: Path,
        name_map: 'dict[Path, tuple[str, bool]]') -> str:
    if tune_entry is None and scan_entry is None:
        return ''
    ref_man = tune_entry[1] if tune_entry is not None else scan_entry[1]
    carriage = str(ref_man.get('carriage') or group_key.partition(':')[2] or group_key)
    steppers = dataset.measured_steppers(ref_man) if isinstance(ref_man, dict) else []
    stepper_label = ', '.join(steppers) if steppers else group_key
    slug = re.sub(r'[^a-z0-9_-]+', '-', group_key.lower()).strip('-') or 'carriage'

    verify_kind, verify_note, verif_comps = '', '', []
    if tune_entry is not None:
        tune_path, manifest = tune_entry
        status, reason, combo, verify_kind, verify_note, verif_comps = _classify_tune_run(
            home, tune_path, manifest, settings, settings_source, since,
            restore_corrupt, active_tune_review, rev_record, verif_record, name_map
        )
    else:
        tune_path, manifest, combo = None, None, None
        scan_path, _ = scan_entry
        if restore_corrupt or _dataset_mtime(scan_path) < since:
            status = STATUS_STALE
            reason = 'Speed scan predates the latest CHOPPER_RESTORE rollback.'
        else:
            status = STATUS_MEASURED
            reason = 'Resonance speed scan recorded; CHOPPER_TUNE register search has not run yet.'

    parts = [
        '<section data-block="tune-%s">' % escape(slug, quote=True),
        '<div class="sec-head"><h2>Carriage Chopper Tuning — %s (%s · %s)</h2>%s</div>'
        % (_esc(carriage, home), _esc(group_key, home), _esc(stepper_label, home), _badge(status)),
        '<p class="muted">%s</p>' % _esc(reason, home),
    ]
    if tune_path is not None and manifest is not None:
        driver_name = str(manifest.get('driver') or '')
        driver = tmc.DRIVERS.get(driver_name)
        speeds = manifest.get('speeds') or []
        speed_text = (', '.join(str(s) for s in speeds) + ' mm/s') if speeds else '—'
        comparison = (manifest.get('tune_comparison')
                      if isinstance(manifest.get('tune_comparison'), dict) else {})
        orig_fields = (comparison.get('current') if isinstance(comparison.get('current'), dict)
                       else manifest.get('baseline_registers'))
        stock_fields = driver.default.fields() if driver else None
        cand_text = ('/'.join(str(v) for v in combo.fields().values()) if combo
                     else _combo_text(manifest.get('winner'), driver_name))
        amps = [row.get('run_current') for row in (manifest.get('motor_settings') or {}).values()
                if isinstance(row, dict) and row.get('run_current') is not None]
        amps_text = (' / '.join('%g' % float(a) for a in amps) + ' A') if amps else 'not recorded'

        parts.append('<div class="kv-grid">')
        parts.append('<div class="kv"><span>Selected registers</span><strong><code>%s</code></strong></div>'
                     % escape(cand_text, quote=True))
        parts.append('<div class="kv"><span>Prior / Default</span><strong><code>%s</code> / <code>%s</code></strong></div>'
                     % (escape(_combo_text(orig_fields, driver_name), quote=True),
                        escape(_combo_text(stock_fields, driver_name), quote=True)))
        parts.append('<div class="kv"><span>Tuning speed &amp; current</span><strong>%s · %s</strong></div>'
                     % (escape(speed_text, quote=True), escape(amps_text, quote=True)))
        if combo is not None and driver is not None:
            f_khz = tmc.chopper_freq_hz(combo, driver) / 1000.0
            h_eff = tmc.effective_hysteresis(combo)
            parts.append('<div class="kv"><span>Est. f_chop / hysteresis</span><strong>%.1f kHz · h_eff %d</strong></div>'
                         % (f_khz, h_eff))
        parts.append('</div>')

        selected_vals = comparison.get('selected') if isinstance(comparison.get('selected'), list) else []
        yours_vals = comparison.get('yours') if isinstance(comparison.get('yours'), list) else []
        default_vals = comparison.get('defaults') if isinstance(comparison.get('defaults'), list) else []
        bars = []
        if default_vals and all(type(v) in (int, float) for v in default_vals):
            mean_def = sum(default_vals) / len(default_vals)
            bars.append(('Klipper defaults', mean_def, '%.0f mean' % mean_def, '#7d93a6'))
        if yours_vals and all(type(v) in (int, float) for v in yours_vals):
            mean_yours = sum(yours_vals) / len(yours_vals)
            bars.append(('Your prior regs', mean_yours, '%.0f mean' % mean_yours, '#3b73a2'))
        if selected_vals and all(type(v) in (int, float) for v in selected_vals):
            mean_sel = sum(selected_vals) / len(selected_vals)
            vs_yours = review.vibration(selected_vals, yours_vals) if yours_vals else ''
            lbl_txt = '%.0f mean' % mean_sel + (' (%s vs yours)' % vs_yours if vs_yours else '')
            bars.append(('Selected ' + cand_text, mean_sel, lbl_txt, '#087d77'))
        if len(bars) >= 2:
            dir_note = ''
            dirs = comparison.get('directions')
            if isinstance(dirs, list) and len(dirs) == 2 and all(type(d) in (int, float) for d in dirs):
                dir_note = ' Mean vs yours: forward %+.1f%%, reverse %+.1f%%.' % (dirs[0], dirs[1])
            parts.append(_svg_horizontal_bars(
                bars,
                caption='Paired 4-round final comparison at %s (lower vibration).%s' % (speed_text, dir_note),
            ))

        if status != STATUS_STALE and verify_kind in ('unfinished', 'higher', 'inconclusive', 'lower'):
            if verify_kind == 'lower':
                parts.append('<div class="note-box"><strong>Verify passed:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'inconclusive':
                parts.append('<div class="note-box note-warn"><strong>Verify inconclusive:</strong> %s</div>'
                             % _esc(verify_note, home))
            elif verify_kind == 'unfinished':
                parts.append('<div class="note-box note-warn"><strong>Verify incomplete:</strong> %s</div>'
                             % _esc(verify_note, home))
            else:
                parts.append('<div class="note-box note-warn"><strong>Verify warning:</strong> %s</div>'
                             % _esc(verify_note, home))

        if status != STATUS_STALE and verif_comps:
            parts.append(_svg_verify_deltas(verif_comps))

        parts.append('<p class="muted">Tuning dataset: <code>%s</code></p>'
                     % escape(_report_ref(tune_path, name_map), quote=True))

    if scan_entry is not None:
        scan_path, _ = scan_entry
        try:
            curve = find_speed.build_curve(dataset.Dataset(scan_path))
        except (SystemExit, OSError, ValueError, KeyError, TypeError):
            curve = []
        if len(curve) >= 2:
            smoothed = peaks.smooth([m for _, m in curve])
            peak_idx = peaks.find_peaks(smoothed)
            peak_speeds = [curve[i][0] for i in peak_idx]
            primary = None
            if manifest and isinstance(manifest.get('speeds'), list) and len(manifest['speeds']) == 1:
                primary = manifest['speeds'][0]
            elif peak_idx:
                primary = peaks.recommend(curve, peak_idx)
            parts.append(_svg_speed_curve(
                curve,
                peak_speeds=peak_speeds,
                primary_speed=primary,
                caption='Speed scan on Klipper defaults (%s). Red dots mark peaks; dark ring marks tuning speed.'
                % ('peaks: ' + ', '.join('%d mm/s' % s for s in peak_speeds) if peak_speeds else 'no interior peak'),
            ))
        parts.append('<p class="muted">Speed scan report: <code>%s</code></p>'
                     % escape(_report_ref(scan_path, name_map), quote=True))

    parts.append('</section>')
    return ''.join(parts)


def _dataset_row_status(home: Path, run_path: Path, manifest: 'dict | None', ok_manifest: bool,
                        latest_tune_by_axis: dict, settings: 'dict | None',
                        settings_source: str, restored: dict, restore_corrupt: bool,
                        active_tune_review: bool, rev_record: dict, verif_record: dict,
                        name_map: 'dict[Path, tuple[str, bool]]',
                        *, latest_generic_tune_by_group: 'dict | None' = None) -> 'tuple[str, str]':
    if not ok_manifest or not isinstance(manifest, dict):
        return STATUS_STALE, 'Unreadable manifest'
    mode = manifest.get('mode')
    axis = manifest.get('axis')
    is_gen = analyze._is_generic_manifest(manifest)
    motor = 'A' if axis == 'x' else 'B' if axis == 'y' else '—'
    since = (
        _restore_since_for_manifest(manifest, restored)
        if (is_gen or motor in ('A', 'B')) else 0.0
    )
    mtime = _dataset_mtime(run_path)
    if manifest.get('cleanup_complete') is False:
        return STATUS_STALE, mode or 'incomplete'
    if mode not in dataset.NON_TUNING_MODES:
        gk = manifest.get('group_key') if is_gen else None
        is_latest = (
            (isinstance(gk, str) and (latest_generic_tune_by_group or {}).get(gk) == run_path)
            if is_gen else (axis in ('x', 'y') and latest_tune_by_axis.get(axis) == run_path)
        )
        if is_latest:
            st, *_ = _classify_tune_run(
                home, run_path, manifest, settings, settings_source, since,
                restore_corrupt, active_tune_review, rev_record, verif_record, name_map)
            return st, 'Tune / Collect'
        if dataset.validation_incomplete(manifest) or restore_corrupt or mtime < since:
            return STATUS_STALE, 'Tune / Collect'
        return STATUS_MEASURED, 'Tune / Collect (older run)'
    label = {
        'find-speed': 'Find Speed',
        'resonance-map': 'Resonance Map',
        'demo': 'Demo',
    }.get(str(mode), str(mode or 'Run'))
    if restore_corrupt or ((is_gen or motor in ('A', 'B')) and mtime < since):
        return STATUS_STALE, label
    return STATUS_MEASURED, label


def _render_datasets_section(all_dirs: 'list[Path]',
                             manifests_cache: 'dict[Path, tuple[dict | None, bool]]',
                             latest_tune_by_axis: dict,
                             settings: 'dict | None', settings_source: str,
                             restored: dict, restore_corrupt: bool,
                             active_tune_review: bool, rev_record: dict,
                             verif_record: dict, home: Path,
                             name_map: 'dict[Path, tuple[str, bool]]',
                             *, latest_generic_tune_by_group: 'dict | None' = None) -> str:
    if not all_dirs:
        return ''
    recent = list(reversed(all_dirs[-MAX_RECENT_DATASETS:]))
    rows_html = []
    newest_status = STATUS_MEASURED
    for idx, path in enumerate(recent):
        man, ok = manifests_cache.get(path) or _read_manifest_safe(path)
        st, mode_label = _dataset_row_status(
            home, path, man, ok, latest_tune_by_axis, settings, settings_source,
            restored, restore_corrupt, active_tune_review, rev_record, verif_record, name_map,
            latest_generic_tune_by_group=latest_generic_tune_by_group)
        if idx == 0 and st == STATUS_STALE:
            newest_status = STATUS_STALE
        axis = man.get('axis') if isinstance(man, dict) else None
        if isinstance(man, dict) and analyze._is_generic_manifest(man) and man.get('carriage'):
            motor = 'carriage %s' % man['carriage']
        else:
            motor = 'A' if axis == 'x' else 'B' if axis == 'y' else '—'
        speeds = man.get('speeds') if isinstance(man, dict) else None
        if isinstance(speeds, list) and speeds:
            if len(speeds) <= 3:
                spd_txt = ', '.join(str(s) for s in speeds) + ' mm/s'
            else:
                spd_txt = '%s..%s mm/s (%d)' % (speeds[0], speeds[-1], len(speeds))
        elif isinstance(man, dict) and type(man.get('speed')) in (int, float):
            spd_txt = '%g mm/s' % man['speed']
        else:
            spd_txt = '—'
        rows_html.append(
            '<tr><td><code>%s</code></td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td></tr>'
            % (escape(_report_ref(path, name_map), quote=True),
               _esc(mode_label, home),
               escape(motor, quote=True),
               escape(spd_txt, quote=True),
               escape(_raw_state_text(path, man), quote=True),
               _badge(st))
        )

    total = len(all_dirs)
    count_note = ('Showing %d newest of %d dataset folders in datasets/.'
                  % (len(recent), total) if total > len(recent)
                  else 'Showing all %d dataset folder(s) in datasets/.' % total)
    return (
        '<section data-block="datasets">'
        '<div class="sec-head"><h2>Recent Dataset Reports</h2>%s</div>'
        '<p class="muted">%s Download a folder\'s <code>report.html</code> from Mainsail or Fluidd '
        'for full heatmaps and rankings.</p>'
        '<table><thead><tr><th>Report / folder</th><th>Mode</th><th>Motor</th>'
        '<th>Speeds</th><th>Raw samples</th><th>Status</th></tr></thead><tbody>%s</tbody></table>'
        '</section>'
        % (_badge(newest_status), escape(count_note, quote=True), ''.join(rows_html))
    )


def render_summary(settings: 'dict | None' = None, *,
                   settings_source: str = 'offline',
                   now_utc: 'datetime | None' = None) -> str:
    """Build a standalone HTML/CSS/SVG snapshot of RESULTS_HOME with zero JS or tokens."""
    home = Path(dataset.RESULTS_HOME)
    stamp = (now_utc or datetime.now(timezone.utc)).astimezone(timezone.utc).strftime('%Y-%m-%d %H:%M:%S UTC')
    restored, restore_corrupt = _safe_restore_times(home)
    since_ab = max(restored['A'], restored['B'])
    state_data = dataset.load_json(home / 'state.json')
    rev_record = dataset.load_json(home / 'review.json')
    verif_record = dataset.load_json(home / 'verification.json')

    all_dirs = _list_datasets(home)
    name_map = _build_public_dataset_names(all_dirs)
    by_name = {p.name: p for p in all_dirs}
    manifests_cache: 'dict[Path, tuple[dict | None, bool]]' = {}

    tune_entries: 'dict[str, tuple[Path, dict]]' = {}
    scan_entries: 'dict[str, tuple[Path, dict]]' = {}
    map_entries: 'dict[str, tuple[Path, dict]]' = {}
    generic_tune_entries: 'dict[str, tuple[Path, dict]]' = {}
    generic_scan_entries: 'dict[str, tuple[Path, dict]]' = {}
    generic_group_order: 'list[str]' = []
    is_gen_cfg = isinstance(settings, dict) and groups.is_generic_cartesian(settings)
    if is_gen_cfg:
        for grp in groups.inspect_kinematics(settings).xy_groups:
            if grp.group_key not in generic_group_order:
                generic_group_order.append(grp.group_key)

    # Walk newest-first and stop reading old manifests once recent + per-axis latest runs are found.
    for idx, path in enumerate(reversed(all_dirs)):
        need_recent = idx < MAX_RECENT_DATASETS
        need_axes = (
            any(gk not in generic_tune_entries or gk not in generic_scan_entries
                for gk in generic_group_order)
            if is_gen_cfg else
            any(ax not in tune_entries or ax not in scan_entries or ax not in map_entries
                for ax in ('x', 'y'))
        )
        if not need_recent and not need_axes:
            break
        man, ok = _read_manifest_safe(path)
        manifests_cache[path] = (man, ok)
        if not ok or not isinstance(man, dict):
            continue
        axis = man.get('axis')
        mode = man.get('mode')
        if axis not in ('x', 'y'):
            continue
        if analyze._is_generic_manifest(man):
            gk = str(man.get('group_key') or ('carriage:' + str(man.get('carriage') or '?')))
            if gk not in generic_group_order:
                generic_group_order.append(gk)
            if mode == 'find-speed':
                generic_scan_entries.setdefault(gk, (path, man))
            elif mode not in dataset.NON_TUNING_MODES and 'search' in man:
                if gk in generic_tune_entries:
                    continue
                has_data = bool(man.get('winner')) or dataset.validation_incomplete(man)
                if not has_data:
                    try:
                        has_data = any(r.get('kind') == 'move' and r.get('status') == 'ok'
                                       for r in dataset.Dataset(path).records())
                    except OSError:
                        has_data = False
                if has_data:
                    generic_tune_entries[gk] = (path, man)
            continue
        if mode == 'find-speed':
            scan_entries.setdefault(axis, (path, man))
        elif mode == 'resonance-map':
            map_entries.setdefault(axis, (path, man))
        elif mode not in dataset.NON_TUNING_MODES and 'search' in man:
            if axis in tune_entries:
                continue
            has_data = bool(man.get('winner')) or dataset.validation_incomplete(man)
            if not has_data:
                try:
                    has_data = any(r.get('kind') == 'move' and r.get('status') == 'ok'
                                   for r in dataset.Dataset(path).records())
                except OSError:
                    has_data = False
            if has_data:
                tune_entries[axis] = (path, man)

    # Prefer the exact speed scan linked by each motor's or carriage's latest Tune run when present.
    for axis, (_, t_man) in tune_entries.items():
        ver = t_man.get('verification')
        scan_name = ver.get('scan') if isinstance(ver, dict) else None
        if isinstance(scan_name, str) and scan_name in by_name:
            linked_path = by_name[scan_name]
            l_man, l_ok = manifests_cache.get(linked_path) or _read_manifest_safe(linked_path)
            manifests_cache[linked_path] = (l_man, l_ok)
            if l_ok and isinstance(l_man, dict) and l_man.get('mode') == 'find-speed':
                scan_entries[axis] = (linked_path, l_man)
    for gk, (_, t_man) in generic_tune_entries.items():
        ver = t_man.get('verification')
        scan_name = ver.get('scan') if isinstance(ver, dict) else None
        if isinstance(scan_name, str) and scan_name in by_name:
            linked_path = by_name[scan_name]
            l_man, l_ok = manifests_cache.get(linked_path) or _read_manifest_safe(linked_path)
            manifests_cache[linked_path] = (l_man, l_ok)
            if l_ok and isinstance(l_man, dict) and l_man.get('mode') == 'find-speed':
                generic_scan_entries[gk] = (linked_path, l_man)

    active_tune_review = _valid_active_tune_review(
        rev_record, tune_entries, generic_tune_entries
    )
    latest_tune_by_axis = {ax: pair[0] for ax, pair in tune_entries.items()}
    latest_generic_tune_by_group = {gk: pair[0] for gk, pair in generic_tune_entries.items()}

    effective_source = (settings_source if isinstance(settings, dict) and settings
                        else ('no_restart' if settings_source == 'no_restart' else 'offline'))
    source_badge = {
        'live': 'Live Klipper settings',
        'post_write': 'Updated config files (Klipper restart sent)',
        'no_restart': 'No Klipper restart sent (live settings not re-queried)',
    }.get(effective_source, 'Offline (printer.cfg not queried)')

    generic_blocks = [
        _render_generic_carriage_section(
            gk,
            generic_tune_entries.get(gk),
            generic_scan_entries.get(gk),
            settings,
            effective_source,
            _restore_since_for_manifest(
                (generic_tune_entries.get(gk) or generic_scan_entries.get(gk))[1],
                restored,
            ),
            restore_corrupt,
            active_tune_review,
            rev_record,
            verif_record,
            home,
            name_map,
        )
        for gk in generic_group_order
        if gk in generic_tune_entries or gk in generic_scan_entries
    ]

    blocks = [
        _render_config_section(settings, effective_source, state_data, home),
        *generic_blocks,
        _render_gantry_motor_section('x', tune_entries.get('x'), scan_entries.get('x'),
                                     settings, effective_source, restored['A'], restore_corrupt,
                                     active_tune_review, rev_record, verif_record,
                                     home, name_map),
        _render_gantry_motor_section('y', tune_entries.get('y'), scan_entries.get('y'),
                                     settings, effective_source, restored['B'], restore_corrupt,
                                     active_tune_review, rev_record, verif_record,
                                     home, name_map),
        _render_extruder_section(home, settings, effective_source, restored['E'],
                                 restore_corrupt, rev_record),
        _render_current_section(home, settings, effective_source, restored,
                                restore_corrupt, rev_record),
        _render_envelope_section(home, since_ab, restore_corrupt),
        _render_belts_section(home, since_ab, restore_corrupt),
        _render_map_sections(home, map_entries, settings, since_ab,
                             restore_corrupt, name_map),
        _render_repeatability_section(home),
        _render_datasets_section(all_dirs, manifests_cache, latest_tune_by_axis,
                                 settings, effective_source, restored, restore_corrupt,
                                 active_tune_review, rev_record, verif_record,
                                 home, name_map,
                                 latest_generic_tune_by_group=latest_generic_tune_by_group),
    ]
    rendered_blocks = [b for b in blocks if b]
    if len(rendered_blocks) == 1:
        rendered_blocks.append(
            '<section data-block="empty">'
            '<div class="sec-head"><h2>Measurements</h2>%s</div>'
            '<p class="muted">No completed Chopper measurements recorded yet in '
            '<code>chopper-autotune/</code>. Run <code>CHOPPER_TUNE DRY_RUN=1</code> in the '
            'Klipper console to preview your first run.</p></section>'
            % _badge(STATUS_MEASURED)
        )

    header = (
        '<!doctype html><html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        '<meta http-equiv="Content-Security-Policy" '
        'content="default-src \'none\'; img-src \'self\' data:; style-src \'unsafe-inline\';">'
        '<title>Chopper Autotune · Summary Snapshot</title>'
        '<style>%s</style></head><body>'
        '<header>'
        '<div class="eyebrow">Chopper Autotune · Offline Snapshot</div>'
        '<h1>Printer Tuning Summary</h1>'
        '<p class="muted">Download <code>chopper-autotune/summary.html</code> from the '
        '<code>Config</code> tab in Mainsail or Fluidd and open it locally without internet or SSH. '
        'This file is a static point-in-time snapshot; re-download it after running commands or '
        'restarting Klipper.</p>'
        '<div class="meta-bar">'
        '<div><strong>Snapshot generated:</strong> %s</div>'
        '<div><strong>Config source:</strong> %s</div>'
        '</div>'
        '<div class="legend">'
        '<div>%s Active in <code>printer.cfg</code> with recorded conditions confirmed (in <code>Current</code>, confirms <code>run_current</code> match only).</div>'
        '<div>%s Candidate waiting for <code>CHOPPER_VERIFY</code> or <code>CHOPPER_SAVE</code>.</div>'
        '<div>%s Diagnostic reading, unrecorded legacy conditions, or offline snapshot.</div>'
        '<div>%s Superseded by rollback, changed driver settings, or an incomplete run.</div>'
        '</div>'
        '</header>'
        % (
            SUMMARY_STYLE,
            escape(stamp),
            escape(source_badge),
            _badge(STATUS_SAVED),
            _badge(STATUS_PENDING),
            _badge(STATUS_MEASURED),
            _badge(STATUS_STALE),
        )
    )
    return header + ''.join(rendered_blocks) + '</body></html>\n'


def _verify_safe_target(target: Path) -> None:
    parent = target.parent
    try:
        pst = os.lstat(parent)
    except FileNotFoundError:
        try:
            gpst = os.lstat(parent.parent)
        except OSError as exc:
            raise _UnsafeSummaryPath(exc.errno or errno.ENOENT,
                                     'Parent config directory unavailable', str(parent)) from None
        if not stat.S_ISDIR(gpst.st_mode):
            raise _UnsafeSummaryPath(errno.ELOOP,
                                     'Refusing to write summary.html under symbolic link', str(parent.parent))
    else:
        if not stat.S_ISDIR(pst.st_mode):
            raise _UnsafeSummaryPath(errno.ELOOP,
                                     'Refusing to write summary.html through symbolic link', str(parent))
    try:
        tst = os.lstat(target)
    except FileNotFoundError:
        return
    if not stat.S_ISREG(tst.st_mode):
        raise _UnsafeSummaryPath(errno.ELOOP,
                                 'Refusing to overwrite non-regular summary.html', str(target))


def write_summary(settings: 'dict | None' = None, *,
                  settings_source: str = 'offline',
                  now_utc: 'datetime | None' = None) -> Path:
    """Atomically write RESULTS_HOME / summary.html."""
    target = summary_path()
    parent = target.parent
    _verify_safe_target(target)
    payload = render_summary(settings, settings_source=settings_source, now_utc=now_utc).encode('utf-8')
    dataset._require_write_space(target, len(payload) + 4096, need_inode=True)
    parent.mkdir(parents=True, exist_ok=True)
    _verify_safe_target(target)
    tmp = target.with_name('.%s.%s.tmp' % (target.name, uuid4().hex))
    handle = tmp.open('xb')
    try:
        with handle as out:
            out.write(payload)
            out.flush()
            os.fsync(out.fileno())
        os.replace(tmp, target)
        try:
            dir_fd = os.open(parent, os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0))
            try:
                os.fsync(dir_fd)
            finally:
                os.close(dir_fd)
        except OSError:
            pass
    finally:
        tmp.unlink(missing_ok=True)
    return target


def invalidate_safely(home: 'Path | None' = None) -> None:
    """Remove an outdated regular summary.html inside a real RESULTS_HOME directory
    without ever traversing a symlinked RESULTS_HOME or unlinking a non-regular file."""
    target_home = Path(dataset.RESULTS_HOME) if home is None else Path(home)
    try:
        st = os.lstat(target_home)
    except OSError:
        return
    if not stat.S_ISDIR(st.st_mode):
        return
    flags = os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0)
    try:
        home_fd = os.open(target_home, flags)
    except OSError:
        return
    try:
        opened = os.fstat(home_fd)
        if not stat.S_ISDIR(opened.st_mode) or (opened.st_dev, opened.st_ino) != (st.st_dev, st.st_ino):
            return
        file_st = os.stat(SUMMARY_NAME, dir_fd=home_fd, follow_symlinks=False)
        if stat.S_ISREG(file_st.st_mode):
            os.unlink(SUMMARY_NAME, dir_fd=home_fd)
    except OSError:
        pass
    finally:
        os.close(home_fd)


def refresh_safely(settings: 'dict | None' = None, *,
                   settings_source: str = 'offline',
                   only_if_home_exists: bool = False) -> bool:
    """Best-effort summary update outside critical driver/config paths.
    Path/symlink refusals never delete anything; write failures remove our outdated regular file."""
    home = Path(dataset.RESULTS_HOME)
    try:
        home_lstat = os.lstat(home)
    except FileNotFoundError:
        if only_if_home_exists:
            return False
        if not home.parent.is_dir():
            return False
    except OSError as exc:
        try:
            print('Warning: could not update %s (%s)' % (SUMMARY_NAME, exc), file=sys.stderr)
        except OSError:
            pass
        return False
    else:
        if not stat.S_ISDIR(home_lstat.st_mode):
            try:
                print('Warning: could not update %s (refusing symbolic link or non-directory %s)'
                      % (SUMMARY_NAME, home.name), file=sys.stderr)
            except OSError:
                pass
            return False

    try:
        write_summary(settings, settings_source=settings_source)
        return True
    except _UnsafeSummaryPath as exc:
        try:
            print('Warning: could not update %s (%s)' % (SUMMARY_NAME, exc), file=sys.stderr)
        except OSError:
            pass
        return False
    except Exception as exc:
        invalidate_safely(home)
        try:
            print('Warning: could not update %s (%s)' % (SUMMARY_NAME, exc), file=sys.stderr)
        except OSError:
            pass
        return False
