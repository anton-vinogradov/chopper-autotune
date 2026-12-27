"""Tests for Stage 2.2: offline HTML/CSS/SVG summary snapshot summary.html without SSH."""
from __future__ import annotations

from datetime import datetime, timezone
import errno
from html.parser import HTMLParser
import os
from pathlib import Path
import re

import pytest

from chopper_autotune import (
    analyze,
    belts,
    cli,
    current,
    dataset,
    envelope,
    extruder,
    resonance_map,
    review,
    summary,
    tmc,
    tune,
    verify_save,
)
from test_save import FakeMoonraker


class _SummaryAuditor(HTMLParser):
    VOID_TAGS = frozenset({'meta', 'link', 'br', 'hr', 'img', 'input'})

    def __init__(self):
        super().__init__()
        self.stack: list[str] = []
        self.scripts: list[str] = []
        self.event_attrs: list[tuple[str, str]] = []
        self.external_attrs: list[tuple[str, str, str]] = []
        self.csp: str = ''
        self.sections: dict[str, list[str]] = {}
        self.motor_rows: dict[tuple[str, str], str] = {}
        self.svg_count = 0
        self.polyline_count = 0
        self.rect_count = 0
        self.circle_count = 0
        self._current_block: str | None = None
        self._in_sec_head_depth = 0
        self._table_rows_in_block: dict[str, int] = {}

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]):
        attr_map = {k.lower(): (v or '') for k, v in attrs}
        low = tag.lower()
        if low == 'script':
            self.scripts.append(low)
        for name, val in attr_map.items():
            if name.startswith('on'):
                self.event_attrs.append((low, name))
            if any(scheme in val.lower() for scheme in ('javascript:', 'http://', 'https://', '//')):
                self.external_attrs.append((low, name, val))
        if low == 'meta' and attr_map.get('http-equiv', '').lower() == 'content-security-policy':
            self.csp = attr_map.get('content', '')
        if low == 'section':
            block = attr_map.get('data-block', '')
            self._current_block = block
            self.sections.setdefault(block, [])
            self._table_rows_in_block.setdefault(block, 0)
        if low == 'div' and 'sec-head' in attr_map.get('class', '').split():
            self._in_sec_head_depth = 1
        elif self._in_sec_head_depth > 0 and low not in self.VOID_TAGS:
            self._in_sec_head_depth += 1
        if low == 'span' and 'data-status' in attr_map and self._in_sec_head_depth > 0 and self._current_block:
            self.sections[self._current_block].append(attr_map['data-status'])
        if low == 'tr' and self._current_block:
            self._table_rows_in_block[self._current_block] += 1
            if 'data-motor' in attr_map and 'data-motor-status' in attr_map:
                self.motor_rows[(self._current_block, attr_map['data-motor'])] = attr_map['data-motor-status']
        if low == 'svg':
            self.svg_count += 1
        elif low == 'polyline':
            self.polyline_count += 1
        elif low == 'rect':
            self.rect_count += 1
        elif low == 'circle':
            self.circle_count += 1
        if low not in self.VOID_TAGS:
            self.stack.append(low)

    def handle_endtag(self, tag: str):
        low = tag.lower()
        if low in self.VOID_TAGS:
            return
        assert self.stack and self.stack[-1] == low, (
            'Mismatched closing tag </%s>, expected </%s>' % (low, self.stack[-1] if self.stack else 'none')
        )
        self.stack.pop()
        if self._in_sec_head_depth > 0:
            self._in_sec_head_depth -= 1
        if low == 'section':
            self._current_block = None


def _base_settings(*, reg_x=(2, 3, 5, 0), reg_y=(2, 3, 5, 0), reg_e=(2, 3, 5, 0),
                   cur_x=1.2, cur_y=1.2, cur_e=0.6, autotune_x=False) -> dict:
    settings = {
        'printer': {'kinematics': 'corexy', 'max_velocity': '500', 'max_accel': '12000'},
        'stepper_x': {'microsteps': '32', 'rotation_distance': '40', 'position_max': '250'},
        'stepper_y': {'microsteps': '32', 'rotation_distance': '40', 'position_max': '250'},
        'extruder': {'microsteps': '16', 'rotation_distance': '22.67', 'min_extrude_temp': '170'},
        'tmc2209 stepper_x': {
            'run_current': str(cur_x),
            'interpolate': 'True',
            'stealthchop_threshold': '0',
            'driver_tbl': str(reg_x[0]),
            'driver_toff': str(reg_x[1]),
            'driver_hstrt': str(reg_x[2]),
            'driver_hend': str(reg_x[3]),
        },
        'tmc2209 stepper_y': {
            'run_current': str(cur_y),
            'interpolate': 'True',
            'stealthchop_threshold': '0',
            'driver_tbl': str(reg_y[0]),
            'driver_toff': str(reg_y[1]),
            'driver_hstrt': str(reg_y[2]),
            'driver_hend': str(reg_y[3]),
        },
        'tmc2209 extruder': {
            'run_current': str(cur_e),
            'interpolate': 'True',
            'stealthchop_threshold': '0',
            'driver_tbl': str(reg_e[0]),
            'driver_toff': str(reg_e[1]),
            'driver_hstrt': str(reg_e[2]),
            'driver_hend': str(reg_e[3]),
        },
    }
    if autotune_x:
        settings['autotune_tmc stepper_x'] = {'motor': 'ldo-42sth48-2004ac', 'tuning_goal': 'performance'}
    return settings


def _write_scan_dataset(root: Path, *, axis='x', speeds=range(30, 112, 4), peak=62,
                        mode='find-speed', write_html=True, mtime=None) -> Path:
    spd_list = list(speeds)
    ds = dataset.Dataset.create(root, {
        'version': '1.0.1',
        'created': '2026-12-27T04:00:00+00:00',
        'mode': mode,
        'capture': 'stream',
        'raw': False,
        'axis': axis,
        'stepper': 'stepper_' + axis,
        'driver': '2209',
        'motor_settings': {'stepper_' + axis: {'run_current': 1.2, 'microsteps': 32, 'interpolate': True}},
        'registers': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0},
        'speeds': spd_list,
        'iterations': 1,
        'klippy_socket': '/tmp/klippy_uds',
    })
    for spd in spd_list:
        mag = 400.0 + 1800.0 / (1.0 + ((spd - peak) / 8.0) ** 2)
        for direction in (1, -1):
            ds.append({
                'id': dataset.scan_id(spd, 0, direction),
                'kind': 'speed',
                'speed': spd,
                'iteration': 0,
                'direction': direction,
                'status': 'ok',
                'score': {'median_magnitude': round(mag, 1), 'clicks': 0, 'overflows': 0},
            })
    if write_html:
        (root / 'report.html').write_text('<!doctype html><title>scan</title>')
    if mtime is not None:
        os.utime(root / 'measurements.jsonl', (mtime, mtime))
        os.utime(root / 'manifest.json', (mtime, mtime))
    return root


def _write_tune_dataset(root: Path, *, axis='x', speed=62, winner=(1, 4, 5, 0),
                        prior=(2, 3, 5, 0), cur=1.2, scan_name=None,
                        autotune=None, write_html=False, mtime=None) -> tuple[Path, dict]:
    win_fields = {'tbl': winner[0], 'toff': winner[1], 'hstrt': winner[2], 'hend': winner[3]}
    pri_fields = {'tbl': prior[0], 'toff': prior[1], 'hstrt': prior[2], 'hend': prior[3]}
    stock_fields = tmc.DRIVERS['2209'].default.fields()
    references = {'yours': pri_fields}
    if stock_fields not in (win_fields, pri_fields):
        references['defaults'] = stock_fields
    manifest = {
        'version': '1.0.1',
        'created': '2026-12-27T04:10:00+00:00',
        'search': 'descent',
        'capture': 'stream',
        'raw': False,
        'axis': axis,
        'stepper': 'stepper_' + axis,
        'driver': '2209',
        'speeds': [speed],
        'iterations': 1,
        'validate': 3,
        'cleanup_complete': True,
        'motor_settings': {'stepper_' + axis: {'run_current': cur, 'microsteps': 32, 'interpolate': True}},
        'baseline_registers': pri_fields,
        'winner': win_fields,
        'kept': win_fields == pri_fields,
        'improvement': 1.48,
        'final_rounds': {
            'first': 4,
            'count': 4,
            'references': references,
        },
        'tune_comparison': {
            'current': pri_fields,
            'yours': [1520.0, 1500.0, 1510.0, 1490.0],
            'defaults': [1520.0, 1500.0, 1510.0, 1490.0],
            'selected': [980.0, 970.0, 990.0, 960.0],
            'directions': [-35.2, -35.8],
            'lower_by_direction': [4, 4],
        },
        'klippy_socket': '/Users/secret_host/printer_data/comms/klippy.sock',
    }
    if autotune:
        manifest['autotune'] = autotune
    if scan_name:
        manifest['verification'] = {
            'scan': scan_name,
            'incomplete': False,
            'checkpoints': [
                {'speed': speed, 'reason': 'tuning speed', 'uncertain': False},
                {'speed': 90, 'reason': 'weak peak', 'uncertain': False},
            ],
        }
    ds = dataset.Dataset.create(root, manifest)
    combo_rows = []
    seen_combos = set()
    for combo_fields, base_mag in ((win_fields, 975.0), (pri_fields, 1505.0), (stock_fields, 1505.0)):
        combo = tmc.Chopper(**combo_fields)
        if combo not in seen_combos:
            seen_combos.add(combo)
            combo_rows.append((combo, combo_fields, base_mag))
    for combo, combo_fields, base_mag in combo_rows:
        for it in (0, 4, 5, 6, 7):
            for direction in (1, -1):
                ds.append({
                    'id': dataset.measurement_id(combo, speed, it, direction),
                    'kind': 'move',
                    'phase': 'final' if it >= 4 else 'search',
                    **combo_fields,
                    'speed': speed,
                    'iteration': it,
                    'direction': direction,
                    'status': 'ok',
                    'score': {'median_magnitude': base_mag + it, 'clicks': 0, 'overflows': 0},
                })
    if write_html:
        (root / 'report.html').write_text('<!doctype html><title>tune</title>')
    if mtime is not None:
        os.utime(root / 'measurements.jsonl', (mtime, mtime))
        os.utime(root / 'manifest.json', (mtime, mtime))
    return root, ds.manifest()


def _audit_html(html_text: str) -> _SummaryAuditor:
    auditor = _SummaryAuditor()
    auditor.feed(html_text)
    auditor.close()
    assert auditor.stack == [], 'Unclosed HTML tags: %r' % (auditor.stack,)
    return auditor


def test_summary_is_self_contained_html_css_svg_without_javascript_or_external_urls():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    settings = _base_settings()

    scan_a = _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=62, mtime=1_800_000_100)
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=62,
                                   scan_name=scan_a.name, mtime=1_800_000_200)
    scan_b = _write_scan_dataset(base / '20261227_041000_speed_y', axis='y', peak=74, mtime=1_800_000_300)
    _, man_b = _write_tune_dataset(base / '20261227_041500_y', axis='y', speed=74,
                                   winner=(1, 5, 4, 2), scan_name=scan_b.name, mtime=1_800_000_400)
    _write_scan_dataset(base / '20261227_042000_map_x', axis='x', speeds=range(20, 210, 10),
                        peak=110, mode='resonance-map', mtime=1_800_000_500)

    token = review.publish(
        [review.result_line(man_a, 'A', False), review.result_line(man_b, 'B', False)],
        [man_a, man_b],
    )
    dataset.write_json(home / 'verification.json', {
        'mode': 'verify',
        'tune': token,
        'run': verify_save.run_id(man_a),
        'motor': 'A',
        'driver': '2209',
        'speeds': [62, 90],
        'outcome': 'keep',
        'verdict': 'Keep your settings.',
        'lines': ['62 mm/s forward -34.0%', '90 mm/s reverse +28.5%'],
        'comparisons': [
            {'speed': 62, 'direction': 'forward', 'trend': 'lower', 'change_pct': -34.0},
            {'speed': 62, 'direction': 'reverse', 'trend': 'lower', 'change_pct': -33.2},
            {'speed': 90, 'direction': 'forward', 'trend': 'lower', 'change_pct': -8.0},
            {'speed': 90, 'direction': 'reverse', 'trend': 'higher', 'change_pct': 28.5},
        ],
        'id': 'deadbeef12345678',
    })
    extruder.save_winner_state(
        '2209', tmc.Chopper(1, 4, 4, 1), None, tmc.Hearing(), settings, 5.0,
        [
            {'fields': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}, 'candidate': False, 'magnitudes': [620.0, 610.0, 615.0, 605.0], 'clicks': [0, 0, 0, 0]},
            {'fields': {'tbl': 1, 'toff': 4, 'hstrt': 4, 'hend': 1}, 'candidate': True, 'magnitudes': [410.0, 400.0, 405.0, 395.0], 'clicks': [0, 0, 0, 0]},
        ],
    )
    dataset.write_json(Path(current.STATE), {
        'A': {'threshold': 0.42, 'recommended': 0.85, 'margin': 2.0},
        'B': {'threshold': 0.44, 'recommended': 0.90, 'margin': 2.0},
    })
    envelope.save_state({
        'A': {'speed': '350+', 'accel': '25k'},
        'B': {'speed': '350+', 'accel': '25k'},
        'recommend': {'max_velocity': 350, 'max_accel': 12500, 'print_accel': 6200, 'print_accel_crisp': 4500},
    })
    belts.save_state(112.4, 113.8)
    resonance_map.save_state('A', [110], [80, 150], '120 mm/s -> quieter 150')

    fixed_now = datetime(2026, 12, 27, 6, 30, 15, tzinfo=timezone.utc)
    path = summary.write_summary(settings, settings_source='live', now_utc=fixed_now)
    text = path.read_text(encoding='utf-8')
    auditor = _audit_html(text)

    assert text.startswith('<!doctype html>')
    assert '2026-12-27 06:30:15 UTC' in text
    assert "default-src 'none'" in auditor.csp
    assert auditor.scripts == []
    assert auditor.event_attrs == []
    assert auditor.external_attrs == []
    assert '<script' not in text.lower()
    assert 'plotly' not in text.lower()
    assert 'http://' not in text.lower()
    assert 'https://' not in text.lower()
    assert auditor.svg_count >= 6
    assert auditor.polyline_count >= 3
    assert auditor.rect_count >= 8
    assert auditor.circle_count >= 4


def test_summary_stays_within_target_size_budget_even_with_hundreds_of_old_datasets():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    settings = _base_settings()

    for idx in range(180):
        old_dir = base / ('20261101_%06d_x' % idx)
        dataset.Dataset.create(old_dir, {
            'version': '1.0.1',
            'search': 'descent',
            'axis': 'x',
            'stepper': 'stepper_x',
            'driver': '2209',
            'speeds': [55],
            'winner': {'tbl': 1, 'toff': 4, 'hstrt': 5, 'hend': 0},
        })
        mtime = 1_750_000_000 + idx
        os.utime(old_dir / 'manifest.json', (mtime, mtime))

    # Dense 110-point STEP=1 scan to verify SVG downsampling keeps size bounded.
    scan_a = _write_scan_dataset(base / '20261227_050000_speed_x', axis='x',
                                 speeds=range(20, 130, 1), peak=64, mtime=1_800_010_100)
    _write_tune_dataset(base / '20261227_050500_x', axis='x', speed=64,
                        scan_name=scan_a.name, mtime=1_800_010_200)
    scan_b = _write_scan_dataset(base / '20261227_051000_speed_y', axis='y',
                                 speeds=range(20, 130, 1), peak=76, mtime=1_800_010_300)
    _write_tune_dataset(base / '20261227_051500_y', axis='y', speed=76,
                        scan_name=scan_b.name, mtime=1_800_010_400)
    belts.save_state(111.0, 113.0)
    dataset.write_json(Path(current.STATE), {
        'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0},
        'B': {'threshold': 0.42, 'recommended': 0.85, 'margin': 2.0},
    })

    out_path = summary.write_summary(settings, settings_source='live')
    raw_bytes = out_path.read_bytes()
    text = raw_bytes.decode('utf-8')
    auditor = _audit_html(text)

    assert 12 * 1024 <= len(raw_bytes) <= 32 * 1024, (
        'Expected summary.html around 15-30 KB, got %d bytes' % len(raw_bytes)
    )
    assert 'Showing 8 newest of 184 dataset folders in datasets/.' in text
    # 1 header row + 8 recent dataset rows in Recent Dataset Reports
    assert auditor._table_rows_in_block['datasets'] == 9


def test_every_rendered_section_carries_one_of_four_explicit_status_badges():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    settings = _base_settings()
    _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=62, mtime=1_800_000_100)
    _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=62, mtime=1_800_000_200)
    belts.save_state(112.0, 114.0)
    envelope.save_state({'A': {'speed': '350+', 'accel': '20k'}})
    dataset.write_json(home / 'repeatability.json', {
        'motor': 'A',
        'speed': 62,
        'complete': True,
        'cleanup_complete': True,
        'lines': ['Noise floor: 12.1', 'Forward median 980.0 (range 1.8%)'],
    })

    auditor = _audit_html(summary.render_summary(settings, settings_source='live'))
    valid_statuses = {'saved', 'pending', 'measured', 'stale'}
    assert set(auditor.sections) >= {'config', 'tune-a', 'envelope', 'belts', 'repeatability', 'datasets'}
    for block_name, badges in auditor.sections.items():
        assert len(badges) == 1, 'Section %r must have exactly 1 header badge, got %r' % (block_name, badges)
        assert badges[0] in valid_statuses


def test_unsaved_tune_candidate_is_pending_review_never_saved_to_config():
    base = dataset.RESULTS_HOME / 'datasets'
    settings = _base_settings(reg_x=(2, 3, 5, 0))
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0))
    review.publish([review.result_line(man_a, 'A', False)], [man_a])

    auditor = _audit_html(summary.render_summary(settings, settings_source='live'))
    assert auditor.sections['config'] == ['saved']
    assert auditor.sections['tune-a'] == ['pending']


def _save_test_files(cur_x: str = '1.20') -> dict[str, str]:
    printer_cfg = (
        '[include extra.cfg]\n\n'
        '[printer]\nkinematics: corexy\nmax_velocity: 500\nmax_accel: 12000\n\n'
        '[stepper_x]\nmicrosteps: 32\nrotation_distance: 40\n\n'
        '[stepper_y]\nmicrosteps: 32\nrotation_distance: 40\n\n'
        '[tmc2209 stepper_x]\nuart_pin: PA1\nrun_current: %s\n\n'
        '[tmc2209 stepper_y]\nuart_pin: PA2\nrun_current: 1.20\n'
        % cur_x
    )
    extra_cfg = (
        '[extruder]\nmicrosteps: 16\nrotation_distance: 22.67\n\n'
        '[tmc2209 extruder]\nuart_pin: PA3\nrun_current: 0.65\n'
    )
    return {'printer.cfg': printer_cfg, 'extra.cfg': extra_cfg}


def test_saved_tune_candidate_becomes_saved_to_config_after_chopper_save(monkeypatch):
    base = dataset.RESULTS_HOME / 'datasets'
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files,
                       settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])

    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
    assert 'RESTART' in mk.scripts
    assert summary.summary_path().is_file()

    html_text = summary.summary_path().read_text(encoding='utf-8')
    auditor = _audit_html(html_text)
    assert auditor.sections['config'] == ['saved']
    assert auditor.sections['tune-a'] == ['saved']
    assert '1/4/5/0' in html_text


def test_tune_candidate_becomes_stale_after_chopper_restore_backup(monkeypatch):
    base = dataset.RESULTS_HOME / 'datasets'
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])

    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
    mk.config_settings = analyze.file_settings(list(mk.files), mk.files.__getitem__)

    assert cli.main(['restore', 'BACKUP=1']) == 0
    auditor = _audit_html(summary.summary_path().read_text(encoding='utf-8'))
    assert auditor.sections['config'] == ['saved']
    assert auditor.sections['tune-a'] == ['stale']


def test_tune_run_becomes_stale_after_restore_current_even_though_registers_stay(monkeypatch):
    base = dataset.RESULTS_HOME / 'datasets'
    init_files = _save_test_files('1.80')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    analyze.run_save_currents(mk, [('2209', 'stepper_x', 0.8), ('2209', 'stepper_y', 0.8)])
    mk.config_settings = analyze.file_settings(list(mk.files), mk.files.__getitem__)

    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=0.8)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])
    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
    mk.config_settings = analyze.file_settings(list(mk.files), mk.files.__getitem__)

    assert _audit_html(summary.summary_path().read_text(encoding='utf-8')).sections['tune-a'] == ['saved']

    assert cli.main(['restore', 'CURRENT=1']) == 0
    plan = dataset.load_json(dataset.RESULTS_HOME / 'restore-preview.json')
    assert cli.main(['restore', 'CURRENT=1', 'REVIEW=' + plan['id']]) == 0

    html_text = summary.summary_path().read_text(encoding='utf-8')
    auditor = _audit_html(html_text)
    assert auditor.sections['config'] == ['saved']
    # Registers 1/4/5/0 remained in printer.cfg, but Tune @ 0.8 A is now Stale at restored current!
    assert '1/4/5/0' in html_text
    assert auditor.sections['tune-a'] == ['stale']


def test_tune_under_autotune_tmc_is_measured_never_saved_to_config():
    base = dataset.RESULTS_HOME / 'datasets'
    settings = _base_settings(reg_x=(1, 4, 5, 0), autotune_x=True)
    _write_tune_dataset(base / '20261227_040500_x', axis='x',
                        winner=(1, 4, 5, 0), prior=(2, 3, 5, 0),
                        autotune='2209:performance')

    auditor = _audit_html(summary.render_summary(settings, settings_source='live'))
    assert auditor.sections['tune-a'] == ['measured']


def test_offline_analyze_refresh_marks_unconfirmed_runs_measured_never_saved(monkeypatch):
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    base = dataset.RESULTS_HOME / 'datasets'
    run_path, _ = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                      winner=(1, 4, 5, 0), prior=(2, 3, 5, 0))

    assert cli.main(['analyze', 'DATASET=' + str(run_path)]) == 0
    assert summary.summary_path().is_file()

    html_text = summary.summary_path().read_text(encoding='utf-8')
    auditor = _audit_html(html_text)
    assert auditor.sections['config'] == ['measured']
    assert auditor.sections['tune-a'] == ['measured']
    assert 'saved' not in [b[0] for b in auditor.sections.values()]
    assert 'Offline (printer.cfg not queried)' in html_text


def test_offline_analyze_does_not_create_results_home_when_absent(tmp_path, monkeypatch):
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    absent_home = tmp_path / 'uninitialized-chopper-home'
    for mod in (dataset, analyze):
        monkeypatch.setattr(mod, 'RESULTS_HOME', absent_home)
    external_ds, _ = _write_tune_dataset(tmp_path / 'external_run_x', axis='x')

    assert not absent_home.exists()
    assert cli.main(['analyze', 'DATASET=' + str(external_ds)]) == 0
    assert (external_ds / 'report.html').is_file()
    assert not absent_home.exists()


def test_extruder_and_current_status_transitions_pending_saved_and_stale():
    settings = _base_settings(reg_e=(2, 3, 5, 0), cur_x=1.2, cur_y=1.2, cur_e=0.6)
    comp = [
        {'fields': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}, 'candidate': False, 'magnitudes': [600.0, 590.0, 595.0, 585.0], 'clicks': [0, 0, 0, 0]},
        {'fields': {'tbl': 1, 'toff': 4, 'hstrt': 4, 'hend': 1}, 'candidate': True, 'magnitudes': [390.0, 380.0, 385.0, 375.0], 'clicks': [0, 0, 0, 0]},
    ]
    extruder.save_winner_state('2209', tmc.Chopper(1, 4, 4, 1), None, tmc.Hearing(),
                               settings, 5.0, comp)
    cur_res = {'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0}}
    dataset.write_json(Path(current.STATE), cur_res)
    review.publish_measurement('current', settings, 'A', cur_res, ['A run_current 1.2 A -> 0.80 A'])

    pending_audit = _audit_html(summary.render_summary(settings, settings_source='live'))
    assert pending_audit.sections['extruder'] == ['pending']
    assert pending_audit.sections['current'] == ['pending']

    review.invalidate()
    saved_settings = _base_settings(reg_e=(1, 4, 4, 1), cur_x=0.80, cur_y=1.2, cur_e=0.6)
    saved_audit = _audit_html(summary.render_summary(saved_settings, settings_source='live'))
    assert saved_audit.sections['extruder'] == ['saved']
    assert saved_audit.sections['current'] == ['saved']

    changed_e_cur = _base_settings(reg_e=(1, 4, 4, 1), cur_x=0.80, cur_y=1.2, cur_e=0.75)
    changed_e_cur['stepper_x1'] = {'microsteps': '32'}
    changed_e_cur['tmc2209 stepper_x1'] = {'run_current': '0.80'}
    stale_audit = _audit_html(summary.render_summary(changed_e_cur, settings_source='live'))
    assert stale_audit.sections['extruder'] == ['stale']
    assert stale_audit.sections['current'] == ['stale']


def test_legacy_belts_and_old_method_maps_are_marked_stale():
    home = dataset.RESULTS_HOME
    dataset.write_json(home / 'belts.json', {'A': 110.0, 'B': 112.0})
    dataset.write_json(home / 'map.json', {
        'A': {'complete': True, 'method': 'smoothed_3pt', 'peaks': [60], 'dips': [90], 'advice': None},
    })

    auditor = _audit_html(summary.render_summary(_base_settings(), settings_source='live'))
    assert auditor.sections['belts'] == ['stale']
    assert auditor.sections['map-a'] == ['stale']


def test_summary_omits_all_review_and_whole_files_codes_and_private_host_fields():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    settings = _base_settings()

    scan_a = _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=62)
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=62, scan_name=scan_a.name)

    rev_lines = [
        'A 1/4/5/0 at 62 mm/s. Save with CHOPPER_SAVE MOTOR=A',
        'Moonraker http://192.168.1.55:7125 socket /tmp/klippy_uds',
    ]
    tune_token = review.review_id(rev_lines, [man_a])
    warn_rev = 'f0e1d2c3b4a59687'
    ver_plan_token = '1122334455667788'
    ver_rep_token = '8877665544332211'
    rep_plan_token = '99aa88bb77cc66dd'
    rep_done_token = 'dd66cc77bb88aa99'
    restore_token = '554433221100ffaa'
    clean_token = 'cafebabefeedface'
    whole_token = '0123456789abcdef'

    dataset.write_json(home / 'review.json', {
        'id': tune_token,
        'verify_revision': warn_rev,
        'motors': 'A',
        'lines': rev_lines,
        'verify_warnings': {
            'A': ('Motor A: +31.0%% at 90 mm/s. Confirm REVIEW=%s or WHOLE_FILES=%s in %s'
                  % (tune_token, whole_token, home)),
        },
    })
    dataset.write_json(home / 'verify-plan.json', {
        'id': ver_plan_token,
        'plan': {'socket': '/Users/secret/comms/klippy.sock', 'klipper_pid': 98765},
    })
    dataset.write_json(home / 'verification.json', {
        'id': ver_rep_token,
        'motor': 'A',
        'run': verify_save.run_id(man_a),
        'comparisons': [{'speed': 90, 'direction': 'reverse', 'trend': 'higher', 'change_pct': 31.0}],
    })
    dataset.write_json(home / 'repeatability-plan.json', {
        'id': rep_plan_token,
        'plan': {'socket': '/tmp/klippy_uds', 'klipper_pid': 54321},
    })
    dataset.write_json(home / 'repeatability.json', {
        'id': rep_done_token,
        'motor': 'A',
        'speed': 62,
        'complete': True,
        'cleanup_complete': True,
        'lines': ['Checked at ' + str(home) + ' via /tmp/klippy_uds REVIEW=' + rep_done_token],
    })
    dataset.write_json(home / 'restore-preview.json', {'id': restore_token, 'lines': ['undo']})
    dataset.write_json(home / 'clean-preview.json', {'id': clean_token, 'version': 2})
    ext = extruder.save_winner_state(
        '2209', tmc.Chopper(1, 4, 4, 1), None, tmc.Hearing(), settings, 5.0,
        [
            {'fields': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}, 'candidate': False, 'magnitudes': [600.0, 590.0, 595.0, 585.0], 'clicks': [0, 0, 0, 0]},
            {'fields': {'tbl': 1, 'toff': 4, 'hstrt': 4, 'hend': 1}, 'candidate': True, 'magnitudes': [400.0, 390.0, 395.0, 385.0], 'clicks': [0, 0, 0, 0]},
        ],
    )
    ext_token = ext['id']

    html_text = summary.render_summary(settings, settings_source='live')
    assert 'Motor A: +31.0% at 90 mm/s.' in html_text

    for secret in (
        tune_token, warn_rev, ver_plan_token, ver_rep_token,
        rep_plan_token, rep_done_token, restore_token, clean_token,
        whole_token, ext_token,
        '98765', '54321', 'klippy_uds', 'klippy.sock',
        '192.168.1.55', str(home), 'secret_host',
    ):
        assert secret not in html_text, 'Leaked secret/private value %r into summary.html' % secret
    assert re.search(r'\b(REVIEW|WHOLE_FILES)=[0-9a-fA-F]{8,}\b', html_text) is None


def test_summary_escapes_untrusted_strings_against_html_injection():
    home = dataset.RESULTS_HOME
    settings = _base_settings()
    settings['printer']['kinematics'] = '<script>alert("xss")</script>'
    resonance_map.save_state('A', [60], [90], '" onload="alert(2)" <img src=x onerror=alert(3)>')

    html_text = summary.render_summary(settings, settings_source='live')
    auditor = _audit_html(html_text)
    assert auditor.scripts == []
    assert auditor.event_attrs == []
    assert '&lt;script&gt;alert(&quot;xss&quot;)&lt;/script&gt;' in html_text


def test_summary_embeds_inline_svg_charts_and_honest_report_html_paths():
    base = dataset.RESULTS_HOME / 'datasets'
    scan_a = _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=62, write_html=True)
    tune_without_html, _ = _write_tune_dataset(
        base / '20261227_040500_x', axis='x', speed=62, scan_name=scan_a.name, write_html=False)
    tune_with_html, _ = _write_tune_dataset(
        base / '20261227_041500_y', axis='y', speed=74, write_html=True)

    html_text = summary.render_summary(_base_settings(), settings_source='live')
    assert f'datasets/{scan_a.name}/report.html' in html_text
    assert f'datasets/{tune_with_html.name}/report.html' in html_text
    assert f'datasets/{tune_without_html.name}/report.html' not in html_text
    assert f'datasets/{tune_without_html.name}/ (run CHOPPER_ANALYZE to build report.html)' in html_text


def test_read_only_status_dry_run_and_unconfirmed_previews_do_not_write_summary(
        stub_printer, monkeypatch):
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    orig_hw = tune.detect_hardware
    monkeypatch.setattr(tune, 'detect_hardware', lambda kl, axis, accel=True: orig_hw(kl, axis))
    stub_printer.settings = _base_settings()

    # 1. CHOPPER_STATUS leaves RESULTS_HOME absent.
    assert cli.main(['status', 'URL=http://127.0.0.1:1']) == 0
    assert not dataset.RESULTS_HOME.exists()

    # 2. CHOPPER_TUNE DRY_RUN=1 does not create summary.html.
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    assert not summary.summary_path().exists()

    # 3. CHOPPER_CLEAN without REVIEW= (preview) does not create summary.html.
    assert cli.main(['clean']) == 0
    assert not summary.summary_path().exists()


def test_summary_write_failure_never_interrupts_save_restart_and_removes_outdated_summary(
        monkeypatch, capsys):
    base = dataset.RESULTS_HOME / 'datasets'
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])

    # Pre-existing outdated summary.html on disk before CHOPPER_SAVE runs.
    outdated = summary.summary_path()
    outdated.parent.mkdir(parents=True, exist_ok=True)
    outdated.write_text('<!doctype html><p>OLD_STALE_FIGURES</p>', encoding='utf-8')

    real_require_space = dataset._require_write_space

    def enospc_on_summary(target_path, min_bytes, *, need_inode):
        if Path(target_path).name == summary.SUMMARY_NAME:
            raise OSError(errno.ENOSPC, 'No space left on device', str(target_path))
        return real_require_space(target_path, min_bytes, need_inode=need_inode)

    monkeypatch.setattr(dataset, '_require_write_space', enospc_on_summary)

    # Save + RESTART MUST succeed with exit code 0 despite ENOSPC on summary.html!
    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
    assert 'printer.cfg' in mk.uploads
    assert 'RESTART' in mk.scripts
    # Outdated summary.html was unlinked so stale figures are never disguised as current!
    assert not outdated.exists()
    assert list(dataset.RESULTS_HOME.glob('.summary.html.*.tmp')) == []
    assert 'Warning: could not update summary.html' in capsys.readouterr().err


def test_summary_write_failure_after_tune_preserves_driver_restore_and_removes_outdated_summary(
        stub_printer, monkeypatch, capsys):
    orig_hw = tune.detect_hardware
    monkeypatch.setattr(tune, 'detect_hardware', lambda kl, axis, accel=True: orig_hw(kl, axis))
    stub_printer.settings = _base_settings(reg_x=(0, 2, 2, 12))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: FakeMoonraker(
        _save_test_files('1.20'), settings=stub_printer.settings))

    outdated = summary.summary_path()
    outdated.parent.mkdir(parents=True, exist_ok=True)
    outdated.write_text('<!doctype html><p>OLD_TUNE_SUMMARY</p>', encoding='utf-8')

    restored_calls = []
    orig_restore = tune.collect

    def tracked_collect(kl, search_args, popup=False):
        rc, root = orig_restore(kl, search_args, popup=popup)
        restored_calls.append(rc)
        return rc, root

    monkeypatch.setattr(tune, 'collect', tracked_collect)
    real_require_space = dataset._require_write_space

    def enospc_on_summary(target_path, min_bytes, *, need_inode):
        if Path(target_path).name == summary.SUMMARY_NAME:
            raise OSError(errno.ENOSPC, 'No space left on device', str(target_path))
        return real_require_space(target_path, min_bytes, need_inode=need_inode)

    monkeypatch.setattr(dataset, '_require_write_space', enospc_on_summary)

    assert cli.main(['tune', 'MOTOR=A', 'SPEED=60']) == 0
    assert restored_calls == [0]
    assert (dataset.RESULTS_HOME / 'review.json').is_file()
    assert not outdated.exists()
    assert list(dataset.RESULTS_HOME.glob('.summary.html.*.tmp')) == []
    assert 'Warning: could not update summary.html' in capsys.readouterr().err


def test_summary_refuses_symlink_target_without_overwriting_linked_file(tmp_path, capsys):
    outside = tmp_path / 'outside_keep.html'
    outside.write_text('DO_NOT_TOUCH', encoding='utf-8')
    target = summary.summary_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    target.symlink_to(outside)

    assert summary.refresh_safely(_base_settings(), settings_source='live') is False
    assert outside.read_text(encoding='utf-8') == 'DO_NOT_TOUCH'
    assert target.is_symlink()
    assert 'Warning: could not update summary.html' in capsys.readouterr().err


def test_aborted_tune_after_review_invalidation_refreshes_existing_summary(
        stub_printer, monkeypatch):
    base = dataset.RESULTS_HOME / 'datasets'
    orig_hw = tune.detect_hardware
    monkeypatch.setattr(tune, 'detect_hardware', lambda kl, axis, accel=True: orig_hw(kl, axis))
    stub_printer.settings = _base_settings(reg_x=(2, 3, 5, 0))
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0))
    review.publish([review.result_line(man_a, 'A', False)], [man_a])
    summary.write_summary(stub_printer.settings, settings_source='live')
    assert 'Waiting for review' not in summary.summary_path().read_text(encoding='utf-8')
    assert 'Candidate ready for review' in summary.summary_path().read_text(encoding='utf-8')

    def abort_during_scan(kl, sweep, popup=False):
        raise SystemExit('simulated mid-run stop')

    monkeypatch.setattr(tune, 'scan', abort_during_scan)
    monkeypatch.setattr(cli, 'announce_failure', lambda args, msg: None)

    with pytest.raises(SystemExit, match='simulated mid-run stop'):
        cli.main(['tune', 'MOTOR=A'])

    assert not (dataset.RESULTS_HOME / 'review.json').exists()
    refreshed = summary.summary_path().read_text(encoding='utf-8')
    # review.json was invalidated before the abort, so summary.html no longer claims a live review.json
    assert 'Candidate ready for review' not in refreshed
    assert 'Unsaved candidate (active review was cleared;' in refreshed


def test_malformed_driver_options_degrade_to_stale_without_crashing():
    base = dataset.RESULTS_HOME / 'datasets'
    _write_tune_dataset(base / '20261227_040500_x', axis='x',
                        winner=(1, 4, 5, 0), prior=(2, 3, 5, 0))
    broken = _base_settings()
    broken['tmc2209 stepper_x']['driver_toff'] = 'not_an_int'
    broken['tmc2209 stepper_x']['stealthchop_threshold'] = 'bad_float'

    auditor = _audit_html(summary.render_summary(broken, settings_source='live'))
    assert auditor.sections['tune-a'] == ['stale']


def test_refresh_safely_skips_when_printer_config_parent_directory_does_not_exist(
        tmp_path, monkeypatch):
    remote_laptop_home = tmp_path / 'missing_printer_data' / 'config' / 'chopper-autotune'
    monkeypatch.setattr(dataset, 'RESULTS_HOME', remote_laptop_home)

    assert summary.refresh_safely(_base_settings(), settings_source='post_write') is False
    assert not remote_laptop_home.exists()
    assert not remote_laptop_home.parent.exists()


def test_adverse_verify_warning_in_verify_dir_persists_online_and_offline_after_other_motor_replaces_review():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    scan_a = _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=98, mtime=1_800_000_100)
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=98,
                                   scan_name=scan_a.name, mtime=1_800_000_200)
    run_key_a = verify_save.run_id(man_a)
    dataset.write_json(home / 'verify' / (run_key_a + '.json'), {
        'issues': [{'speed': 50, 'direction': 'reverse', 'change_pct': 32.4}],
        'unfinished': [],
    })

    # Later Tune B + Verify B replaces both review.json and verification.json.
    scan_b = _write_scan_dataset(base / '20261227_041000_speed_y', axis='y', peak=74, mtime=1_800_000_300)
    _, man_b = _write_tune_dataset(base / '20261227_041500_y', axis='y', speed=74,
                                   winner=(1, 5, 4, 2), scan_name=scan_b.name, mtime=1_800_000_400)
    token_b = review.publish([review.result_line(man_b, 'B', False)], [man_b])
    dataset.write_json(home / 'verification.json', {
        'mode': 'verify',
        'tune': token_b,
        'run': verify_save.run_id(man_b),
        'motor': 'B',
        'driver': '2209',
        'speeds': [74, 90],
        'outcome': 'lower',
        'issues': [],
        'comparisons': [
            {'speed': 74, 'direction': 'forward', 'trend': 'lower', 'change_pct': -22.0},
            {'speed': 74, 'direction': 'reverse', 'trend': 'lower', 'change_pct': -20.5},
        ],
    })

    for cfg, src in ((_base_settings(), 'live'), (None, 'offline')):
        rendered = summary.render_summary(cfg, settings_source=src)
        auditor = _audit_html(rendered)
        assert auditor.sections['tune-a'] == ['pending']
        assert '50 mm/s reverse (+32.4%)' in rendered
        assert 'Verify warning:' in rendered
        assert 'is blocked' in rendered
        assert 'can be saved with CHOPPER_SAVE MOTOR=A' not in rendered

    # Corrupt verify/<run_id>.json blocks saving and degrades Tune A to Stale.
    (home / 'verify' / (run_key_a + '.json')).write_text('{corrupt', encoding='utf-8')
    corrupt_html = summary.render_summary(_base_settings(), settings_source='live')
    assert _audit_html(corrupt_html).sections['tune-a'] == ['stale']
    assert 'Cannot read stored Verify result' in corrupt_html


def test_inconclusive_verify_is_labeled_inconclusive_never_higher_vibration():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    scan_a = _write_scan_dataset(base / '20261227_040000_speed_x', axis='x', peak=62)
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=62, scan_name=scan_a.name)
    dataset.write_json(home / 'verify' / (verify_save.run_id(man_a) + '.json'), {
        'issues': [{'speed': 50}],
        'unfinished': [],
    })

    rendered = summary.render_summary(_base_settings(), settings_source='live')
    auditor = _audit_html(rendered)
    assert auditor.sections['tune-a'] == ['pending']
    assert 'Verify inconclusive:' in rendered
    assert 'Verify A was inconclusive.' in rendered
    assert 'Vibration rose' not in rendered
    assert 'Verify warning:' not in rendered


def test_exposed_older_tune_run_does_not_inherit_verify_pass_from_replaced_newer_tune(
        tmp_path):
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    _write_tune_dataset(base / '20261227_040000_x', axis='x', speed=57,
                        winner=(1, 3, 5, 1), mtime=1_800_000_100)
    newer_dir, man_new = _write_tune_dataset(base / '20261227_041000_x', axis='x', speed=98,
                                             winner=(1, 4, 5, 0), mtime=1_800_000_200)
    rev_lines = [review.result_line(man_new, 'A', False)]
    token_new = review.publish(rev_lines, [man_new])
    rev_data = dataset.load_json(home / 'review.json')
    rev_data['verify_lower'] = {'A': [50, 98]}
    dataset.write_json(home / 'review.json', rev_data)
    assert rev_data['id'] == token_new

    # Move the newer 98 mm/s dataset out of datasets/ so 57 mm/s becomes latest.
    newer_dir.rename(tmp_path / newer_dir.name)

    rendered = summary.render_summary(_base_settings(), settings_source='live')
    auditor = _audit_html(rendered)
    assert auditor.sections['tune-a'] == ['pending']
    assert '57 mm/s' in rendered
    assert 'Verify passed' not in rendered
    assert '50, 98 mm/s' not in rendered
    assert 'Candidate ready for review' not in rendered


def test_legacy_tune_without_motor_settings_stays_measured_even_when_registers_match_config():
    base = dataset.RESULTS_HOME / 'datasets'
    run_dir, _ = _write_tune_dataset(base / '20261227_040500_x', axis='x', speed=62,
                                     winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    man_file = run_dir / 'manifest.json'
    legacy_man = dataset.load_json(man_file)
    legacy_man.pop('motor_settings', None)
    dataset.write_json(man_file, legacy_man)

    # Configured registers match 1/4/5/0, while run_current changed to 0.80 A.
    rendered = summary.render_summary(_base_settings(reg_x=(1, 4, 5, 0), cur_x=0.80),
                                      settings_source='live')
    auditor = _audit_html(rendered)
    assert auditor.sections['tune-a'] == ['measured']
    assert 'did not record full motor_settings' in rendered
    assert 'matching recorded measurement conditions' not in rendered
    assert '(lower vibration)' in rendered
    assert 'lower is quieter' not in rendered


def test_current_under_autotune_tmc_or_incomplete_stepper_options_stays_measured():
    dataset.write_json(Path(current.STATE), {
        'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0},
    })

    autotune_html = summary.render_summary(_base_settings(cur_x=0.80, autotune_x=True),
                                           settings_source='live')
    assert _audit_html(autotune_html).sections['current'] == ['measured']
    assert 'klipper_tmc_autotune is active' in autotune_html

    incomplete_cfg = _base_settings(cur_x=0.80, autotune_x=False)
    del incomplete_cfg['stepper_x']['microsteps']
    incomplete_html = summary.render_summary(incomplete_cfg, settings_source='live')
    assert _audit_html(incomplete_html).sections['current'] == ['measured']
    assert 'options are incomplete' in incomplete_html


def test_symlinked_results_home_refuses_without_unlinking_summary_in_target_directory(
        tmp_path, monkeypatch, capsys):
    real_dir = tmp_path / 'real_target_dir'
    real_dir.mkdir()
    kept_summary = real_dir / summary.SUMMARY_NAME
    kept_summary.write_text('KEEP_TARGET_SUMMARY', encoding='utf-8')

    link_home = tmp_path / 'printer_data' / 'config' / 'chopper-autotune'
    link_home.parent.mkdir(parents=True)
    link_home.symlink_to(real_dir)
    monkeypatch.setattr(dataset, 'RESULTS_HOME', link_home)

    assert summary.refresh_safely(_base_settings(), settings_source='live') is False
    summary.invalidate_safely()
    assert kept_summary.is_file()
    assert kept_summary.read_text(encoding='utf-8') == 'KEEP_TARGET_SUMMARY'
    assert 'refusing symbolic link' in capsys.readouterr().err


def test_custom_non_standard_dataset_folder_names_are_anonymized_everywhere():
    base = dataset.RESULTS_HOME / 'datasets'
    _write_scan_dataset(base / 'garage.local-192.168.10.24', axis='x', peak=62, mtime=1_800_000_100)
    inc_dir = base / 'voron-shop.lan-10.0.4.77'
    dataset.Dataset.create(inc_dir, {
        'version': '1.0.1',
        'search': 'descent',
        'axis': 'x',
        'stepper': 'stepper_x',
        'driver': '2209',
        'speeds': [62],
        'validate': 3,
        'cleanup_complete': True,
    })
    os.utime(inc_dir / 'manifest.json', (1_800_000_200, 1_800_000_200))

    rendered = summary.render_summary(_base_settings(), settings_source='live')
    _audit_html(rendered)
    assert '<custom-run-' in rendered or '&lt;custom-run-' in rendered
    for private_piece in ('garage', '192.168.10.24', 'voron-shop', '10.0.4.77'):
        assert private_piece not in rendered, 'Leaked %r from custom dataset folder name' % private_piece


def test_interrupted_restore_current_before_restart_removes_outdated_summary_and_keeps_it_gone_on_preview(
        monkeypatch):
    from chopper_autotune import collect as collect_mod
    from chopper_autotune import history as history_mod

    init_files = _save_test_files('1.80')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    dataset.write_json(Path(current.STATE), {
        'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0},
    })
    analyze.run_save_currents(mk, [('2209', 'stepper_x', 0.80)])
    mk.config_settings = analyze.file_settings(list(mk.files), mk.files.__getitem__)
    assert _audit_html(summary.summary_path().read_text(encoding='utf-8')).sections['current'] == ['saved']

    assert cli.main(['restore', 'CURRENT=1']) == 0
    plan = dataset.load_json(dataset.RESULTS_HOME / 'restore-preview.json')

    # Simulate a print starting right after printer.cfg upload, before RESTART.
    orig_upload = mk.upload_config

    def upload_then_busy(name, content):
        orig_upload(name, content)
        if name == 'printer.cfg':
            mk.printing = True

    monkeypatch.setattr(mk, 'upload_config', upload_then_busy)
    monkeypatch.setattr(cli, 'announce_failure', lambda args, msg: None)

    with pytest.raises(collect_mod.PrinterBusy):
        cli.main(['restore', 'CURRENT=1', 'REVIEW=' + plan['id']])

    assert mk.scripts.count('RESTART') == 1  # only the initial save restarted Klipper
    assert not summary.summary_path().exists()

    # Once idle again, a preview with run_current already back on disk does not resurrect an outdated summary.
    mk.printing = False
    assert cli.main(['restore', 'CURRENT=1']) == 0
    assert not summary.summary_path().exists()

    # Also check the recorded_error path (no RESTART sent): outdated summary.html is removed, never marked post_write.
    mk2 = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk2)
    analyze.run_save_currents(mk2, [('2209', 'stepper_x', 0.80)])
    mk2.config_settings = analyze.file_settings(list(mk2.files), mk2.files.__getitem__)
    assert summary.summary_path().is_file()

    assert cli.main(['restore', 'CURRENT=1']) == 0
    plan2 = dataset.load_json(dataset.RESULTS_HOME / 'restore-preview.json')
    calls = {'n': 0}
    orig_rec = analyze._record_restore

    def fail_second_record(sections):
        calls['n'] += 1
        if calls['n'] == 2:
            raise OSError(errno.ENOSPC, 'No space left on device')
        return orig_rec(sections)

    monkeypatch.setattr(history_mod.config, '_record_restore', fail_second_record)
    with pytest.raises(SystemExit, match='Klipper was not restarted'):
        cli.main(['restore', 'CURRENT=1', 'REVIEW=' + plan2['id']])
    assert mk2.scripts.count('RESTART') == 1
    assert not summary.summary_path().exists()


def test_no_restart_restore_paths_never_claim_restart_sent_or_saved_to_config(
        monkeypatch):
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(cli, 'announce_failure', lambda args, msg: None)

    base = dataset.RESULTS_HOME / 'datasets'
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])
    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0

    # User manually edits printer.cfg back to initial lines without restarting Klipper, then closes series via ALL=1.
    mk.files['printer.cfg'] = init_files['printer.cfg']
    assert cli.main(['restore', 'ALL=1']) == 0
    undo_plan = dataset.load_json(dataset.RESULTS_HOME / 'restore-preview.json')
    restarts_before = mk.scripts.count('RESTART')
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + undo_plan['id']]) == 0
    assert mk.scripts.count('RESTART') == restarts_before

    no_restart_html = summary.summary_path().read_text(encoding='utf-8')
    no_restart_audit = _audit_html(no_restart_html)
    assert 'No Klipper restart sent' in no_restart_html
    assert 'Updated config files (Klipper restart sent)' not in no_restart_html
    assert 'right after write and RESTART command' not in no_restart_html
    assert no_restart_audit.sections['config'] == ['measured']
    assert 'saved' not in [b[0] for b in no_restart_audit.sections.values()]


def test_early_socket_failure_after_review_invalidation_refreshes_existing_summary(
        monkeypatch):
    from chopper_autotune import collect as collect_mod

    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(cli, 'announce_failure', lambda args, msg: None)
    base = dataset.RESULTS_HOME / 'datasets'
    _, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)

    review.publish([review.result_line(man_a, 'A', False)], [man_a])
    summary.write_summary(_base_settings(reg_x=(2, 3, 5, 0)), settings_source='live')
    assert 'Candidate ready for review' in summary.summary_path().read_text(encoding='utf-8')

    monkeypatch.setattr(tune, 'find_socket', lambda sock: (_ for _ in ()).throw(SystemExit('no klippy socket')))
    with pytest.raises(SystemExit, match='no klippy socket'):
        cli.main(['tune', 'MOTOR=A'])
    after_tune_abort = summary.summary_path().read_text(encoding='utf-8')
    assert 'Candidate ready for review' not in after_tune_abort
    assert 'Waiting for review' not in after_tune_abort

    review.publish([review.result_line(man_a, 'A', False)], [man_a])
    summary.write_summary(_base_settings(reg_x=(2, 3, 5, 0)), settings_source='live')
    assert 'Candidate ready for review' in summary.summary_path().read_text(encoding='utf-8')

    monkeypatch.setattr(collect_mod, 'find_socket', lambda sock: (_ for _ in ()).throw(SystemExit('no klippy socket')))
    with pytest.raises(SystemExit, match='no klippy socket'):
        cli.main(['collect', 'MOTOR=A', 'SPEED=62'])
    after_collect_abort = summary.summary_path().read_text(encoding='utf-8')
    assert 'Candidate ready for review' not in after_collect_abort
    assert 'Waiting for review' not in after_collect_abort


def test_whole_files_restore_and_analyze_apply_make_zero_extra_moonraker_requests(monkeypatch):
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(cli, 'announce_failure', lambda args, msg: None)

    base = dataset.RESULTS_HOME / 'datasets'
    run_dir, man_a = _write_tune_dataset(base / '20261227_040500_x', axis='x',
                                         winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.2)
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)

    # 1. CHOPPER_ANALYZE APPLY=1: count mk.settings() calls (only run_apply + applied_line, zero for summary).
    summary.write_summary(_base_settings(), settings_source='live')
    settings_calls = {'n': 0}
    orig_settings = mk.settings

    def counted_settings():
        settings_calls['n'] += 1
        return orig_settings()

    monkeypatch.setattr(mk, 'settings', counted_settings)
    assert cli.main(['analyze', 'DATASET=' + str(run_dir), 'APPLY=1']) == 0
    assert settings_calls['n'] == 2  # run_apply + applied_line only; zero extra Moonraker calls!
    assert 'Offline (printer.cfg not queried)' in summary.summary_path().read_text(encoding='utf-8')

    # 2. CHOPPER_RESTORE BACKUP=1 WHOLE_FILES=<code>: zero Moonraker requests after RESTART!
    monkeypatch.setattr(mk, 'settings', orig_settings)
    token = review.publish([review.result_line(man_a, 'A', False)], [man_a])
    assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
    del mk.files[analyze.LAST_SAVE]

    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    m = re.search(r'WHOLE_FILES=([0-9a-f]+)', str(exc.value))
    assert m is not None
    whole_code = m.group(1)

    post_restart_calls: list[str] = []
    saw_restart = {'flag': False}
    orig_gcode = mk.gcode
    orig_list = mk.list_config_files
    orig_dl = mk.download_config

    def tracked_gcode(script):
        res = orig_gcode(script)
        if script == 'RESTART':
            saw_restart['flag'] = True
        return res

    def tracked_list():
        if saw_restart['flag']:
            post_restart_calls.append('list_config_files')
        return orig_list()

    def tracked_dl(name, missing_ok=False):
        if saw_restart['flag']:
            post_restart_calls.append('download_config:' + name)
        return orig_dl(name, missing_ok=missing_ok)

    def tracked_settings():
        if saw_restart['flag']:
            post_restart_calls.append('settings')
        return orig_settings()

    monkeypatch.setattr(mk, 'gcode', tracked_gcode)
    monkeypatch.setattr(mk, 'list_config_files', tracked_list)
    monkeypatch.setattr(mk, 'download_config', tracked_dl)
    monkeypatch.setattr(mk, 'settings', tracked_settings)

    assert cli.main(['restore', 'BACKUP=1', 'WHOLE_FILES=' + whole_code]) == 0
    assert saw_restart['flag'] is True
    assert post_restart_calls == []
    assert 'Offline (printer.cfg not queried)' in summary.summary_path().read_text(encoding='utf-8')


def test_svg_speed_curve_ticks_do_not_overlap_label_and_verify_svg_keeps_all_25_speeds_and_worst_increases():
    curve_svg = summary._svg_speed_curve([(20 + i * 10, 400.0 + i * 50.0) for i in range(10)],
                                         peak_speeds=[70], primary_speed=70)
    text_nodes = re.findall(r'<text x="([^"]+)" y="([^"]+)"[^>]*>([^<]+)</text>', curve_svg)
    label_nodes = [(x, y) for x, y, body in text_nodes if body == 'Speed (mm/s)']
    tick_nodes = [(x, y, body) for x, y, body in text_nodes
                  if body != 'Speed (mm/s)' and float(x) >= 48.0]
    assert len(label_nodes) == 1
    label_y = float(label_nodes[0][1])
    assert len(tick_nodes) == 6
    assert all(abs(float(y) - label_y) >= 8.0 for _, y, _ in tick_nodes)

    # Full 25 speeds * 2 directions = 50 rows renders every comparison without truncation.
    comps_50 = [
        {'speed': 20 + idx * 5, 'direction': direction, 'trend': 'lower', 'change_pct': -12.0}
        for idx in range(25)
        for direction in ('forward', 'reverse')
    ]
    svg_50 = summary._svg_verify_deltas(comps_50)
    assert '140 mm/s rev' in svg_50
    assert 'Showing ' not in svg_50

    # Above 50 rows, worst vibration increases at the end are never hidden and truncation is noted.
    comps_60 = [
        {'speed': 20 + idx * 5, 'direction': direction, 'trend': 'lower', 'change_pct': -10.0}
        for idx in range(30)
        for direction in ('forward', 'reverse')
    ]
    comps_60[-1] = {'speed': 165, 'direction': 'reverse', 'trend': 'higher', 'change_pct': 44.0}
    svg_60 = summary._svg_verify_deltas(comps_60)
    assert '165 mm/s rev' in svg_60
    assert '+44.0%' in svg_60
    assert 'Showing 50 of 60 comparisons (worst vibration increases included).' in svg_60


def test_independent_single_motor_current_runs_and_partial_review_motors_keep_per_motor_status(
        monkeypatch):
    init_files = _save_test_files('1.20')
    mk = FakeMoonraker(init_files, settings=analyze.file_settings(list(init_files), init_files.__getitem__))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    # Step 1: Current A 1.20 -> 0.80 without saving.
    res_a = {'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0}}
    dataset.save_json(current.STATE, res_a, merge=True)
    review.publish_measurement('current', mk.settings(), 'A', res_a, ['A run_current 1.2 A -> 0.80 A'])

    # Step 2: Current B 1.20 -> 0.90 (merges into current.json, replaces review.json with REVIEW for B only).
    res_b = {'B': {'threshold': 0.45, 'recommended': 0.90, 'margin': 2.0}}
    dataset.save_json(current.STATE, res_b, merge=True)
    cmd_b = review.publish_measurement('current', mk.settings(), 'B', res_b, ['B run_current 1.2 A -> 0.90 A'])
    token_b = cmd_b.split('REVIEW=', 1)[1]

    before_save_html = summary.render_summary(mk.settings(), settings_source='live')
    before_audit = _audit_html(before_save_html)
    assert before_audit.sections['current'] == ['pending']
    assert before_audit.motor_rows[('current', 'A')] == 'measured'
    assert before_audit.motor_rows[('current', 'B')] == 'pending'

    # Step 3: Save MOTOR=B REVIEW=<token_b>. B becomes Saved to config, while unsaved A stays Measured.
    assert cli.main(['save', 'MOTOR=B', 'REVIEW=' + token_b]) == 0
    after_save_html = summary.summary_path().read_text(encoding='utf-8')
    after_audit = _audit_html(after_save_html)
    assert after_audit.motor_rows[('current', 'A')] == 'measured'
    assert after_audit.motor_rows[('current', 'B')] == 'saved'
    assert 'confirms run_current match only' in after_save_html

    # Step 4: Dual-motor Current AB where B is already 0.90 A (unchanged) and A changes 1.20 -> 0.80 (motors='A').
    mk.config_settings = analyze.file_settings(list(mk.files), mk.files.__getitem__)
    res_ab = {
        'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0},
        'B': {'threshold': 0.45, 'recommended': 0.90, 'margin': 2.0},
    }
    dataset.save_json(current.STATE, res_ab, merge=True)
    review.publish_measurement(
        'current', mk.settings(), 'A', res_ab,
        ['A run_current 1.2 A -> 0.80 A', 'B run_current 0.9 A unchanged'],
    )
    partial_html = summary.render_summary(mk.settings(), settings_source='live')
    partial_audit = _audit_html(partial_html)
    assert partial_audit.motor_rows[('current', 'A')] == 'pending'
    assert partial_audit.motor_rows[('current', 'B')] == 'saved'


def test_short_custom_dataset_names_do_not_corrupt_numbers_kinematics_or_motor_labels():
    base = dataset.RESULTS_HOME / 'datasets'
    for idx, short_name in enumerate(('1', 'x', 'A'), 1):
        _write_scan_dataset(base / short_name, axis='x', peak=62, mtime=1_800_000_100 + idx)
    inc_dir = base / 'y'
    dataset.Dataset.create(inc_dir, {
        'version': '1.0.1',
        'search': 'descent',
        'axis': 'x',
        'stepper': 'stepper_x',
        'driver': '2209',
        'speeds': [62],
        'validate': 3,
        'cleanup_complete': True,
    })
    os.utime(inc_dir / 'manifest.json', (1_800_000_200, 1_800_000_200))

    rendered = summary.render_summary(_base_settings(cur_x=1.2, cur_y=1.2), settings_source='live')
    _audit_html(rendered)

    # Measured values and config labels remain completely intact.
    assert '1.2 A' in rendered
    assert 'corexy' in rendered
    assert 'stepper_x' in rendered
    assert 'stepper_y' in rendered
    assert 'Motor A' in rendered
    assert 'custom-run-1.2' not in rendered
    assert 'corecustom-run-' not in rendered
    assert 'stepper_custom-run-' not in rendered
    assert 'Motor custom-run-' not in rendered

    # Meanwhile the non-standard folder names themselves are anonymized in dataset paths and diagnostics.
    assert 'datasets/&lt;custom-run-1&gt;' in rendered
    assert 'Validation incomplete for run &lt;custom-run-4&gt;.' in rendered
    for raw_folder in ('datasets/1', 'datasets/x', 'datasets/A', 'datasets/y', 'run y'):
        assert raw_folder not in rendered


def test_static_summary_never_suggests_bare_executable_chopper_save_without_review_code():
    home = dataset.RESULTS_HOME
    base = home / 'datasets'
    settings = _base_settings(reg_x=(2, 3, 5, 0), reg_e=(2, 3, 5, 0), cur_x=1.20, cur_y=1.20)

    # Old unsaved Tune A (1/4/5/0) + Extruder E + active Current A review (1.20 -> 0.80).
    _write_tune_dataset(base / '20261227_040500_x', axis='x',
                        winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.20)
    extruder.save_winner_state(
        '2209', tmc.Chopper(1, 4, 4, 1), None, tmc.Hearing(), settings, 5.0,
        [
            {'fields': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}, 'candidate': False, 'magnitudes': [600.0, 590.0, 595.0, 585.0], 'clicks': [0, 0, 0, 0]},
            {'fields': {'tbl': 1, 'toff': 4, 'hstrt': 4, 'hend': 1}, 'candidate': True, 'magnitudes': [400.0, 390.0, 395.0, 385.0], 'clicks': [0, 0, 0, 0]},
        ],
    )
    res_a = {'A': {'threshold': 0.40, 'recommended': 0.80, 'margin': 2.0}}
    dataset.save_json(current.STATE, res_a, merge=True)
    cmd_cur = review.publish_measurement('current', settings, 'A', res_a, ['A run_current 1.2 A -> 0.80 A'])
    cur_token = cmd_cur.split('REVIEW=', 1)[1]

    for cfg, src in ((settings, 'live'), (None, 'offline')):
        html_cur = summary.render_summary(cfg, settings_source=src)
        _audit_html(html_cur)
        assert cur_token not in html_cur
        assert re.search(r'CHOPPER_SAVE\s+MOTOR=', html_cur) is None
        assert 'current.log' in html_cur
        assert 'Results' in html_cur

    # Also check active Tune review and active Extruder review: zero bare CHOPPER_SAVE MOTOR=... commands.
    _, man_a = _write_tune_dataset(base / '20261227_041000_x', axis='x',
                                   winner=(1, 4, 5, 0), prior=(2, 3, 5, 0), cur=1.20)
    tune_tok = review.publish([review.result_line(man_a, 'A', False)], [man_a])
    html_tune = summary.render_summary(settings, settings_source='live')
    assert tune_tok not in html_tune
    assert re.search(r'CHOPPER_SAVE\s+MOTOR=', html_tune) is None
    assert 'tune.log' in html_tune

    ext_state = dataset.load_json(home / 'extruder.json')
    cmd_ext = review.publish_measurement('extruder', settings, 'E', ext_state, ['E 2/3/5/0 -> 1/4/4/1'])
    ext_tok = cmd_ext.split('REVIEW=', 1)[1]
    html_ext = summary.render_summary(settings, settings_source='live')
    assert ext_tok not in html_ext
    assert re.search(r'CHOPPER_SAVE\s+MOTOR=', html_ext) is None
    assert 'extruder.log' in html_ext
