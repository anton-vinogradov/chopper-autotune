"""Tests for Stage 1.2: Tune NO_RAW=1 default, preflight/ongoing storage checks and CHOPPER_CLEAN."""
from __future__ import annotations

from collections import namedtuple
from contextlib import closing
import errno
import gzip
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import sqlite3
import subprocess
import sys
from types import SimpleNamespace

import pytest

import klipper_front
from chopper_autotune import analyze, clean, collect, dataset, review, tmc, tune, verify_save
from chopper_autotune.cli import build_parser, is_raw_explicit, main
from test_klipper_front import SOURCES, awd_cfg, printer_cfg, require
from test_rail import resonance_at, tune_through


REPO = Path(__file__).resolve().parents[1]
FakeStatVFS = namedtuple('FakeStatVFS', 'f_bavail f_bfree f_blocks f_frsize f_files f_favail f_fsid')


def _statvfs(*, bavail: int, frsize: int = 4096, files: int = 100_000,
             favail: int = 50_000, fsid: int = 1) -> FakeStatVFS:
    return FakeStatVFS(
        f_bavail=bavail,
        f_bfree=bavail,
        f_blocks=max(bavail, 250_000),
        f_frsize=frsize,
        f_files=files,
        f_favail=favail,
        f_fsid=fsid,
    )


_DEFAULT_RAW_SQLITE = object()


def _write_captures_sqlite(db_path: Path, capture_id: str = 'cap1',
                           sample_row: str = '0.100000,1.0,2.0,3.0') -> None:
    payload = gzip.compress(
        ('#time,accel_x,accel_y,accel_z\n%s\n' % sample_row).encode('ascii'),
        compresslevel=1,
    )
    with closing(sqlite3.connect(db_path)) as db:
        db.execute('CREATE TABLE IF NOT EXISTS captures (id TEXT PRIMARY KEY, csv_gz BLOB NOT NULL)')
        db.execute('INSERT OR REPLACE INTO captures (id, csv_gz) VALUES (?, ?)', (capture_id, payload))
        db.commit()


def _make_tuning_dataset(root: Path, *, axis: str = 'x', toff: int = 4,
                         driver: str = '2209',
                         tpfd: int | None = None,
                         confirmed_rail_tpfd: dict[str, int] | None = None,
                         raw_sqlite: bytes | object | None = _DEFAULT_RAW_SQLITE,
                         legacy_raw: dict[str, str] | None = None,
                         save_eligible: bool = True,
                         scan_name: str | None = None,
                         with_report: bool = True,
                         mtime: int = 1_700_000_000) -> Path:
    combo = tmc.Chopper(2, toff, 5, 0, tpfd)
    stock = tmc.DRIVERS[driver].default
    if tpfd is None and driver in ('2240', '5160'):
        stock = tmc.Chopper(stock.tbl, stock.toff, stock.hstrt, stock.hend, None)
    has_raw = (raw_sqlite is not None) or bool(legacy_raw)
    manifest = {
        'version': '1.0.1',
        'axis': axis,
        'stepper': 'stepper_' + axis,
        'driver': driver,
        'search': 'descent',
        'speeds': [60],
        'iterations': 1,
        'validate': 3,
        'trim': 0.1,
        'raw': has_raw,
        'cleanup_complete': save_eligible,
        'motor_settings': {'stepper_' + axis: {'run_current': 0.8, 'microsteps': 16, 'interpolate': True}},
        'tune_comparison': {
            'current': stock.fields(),
            'selected': [800.0] * 4,
            'yours': [1000.0] * 4,
            'defaults': [1000.0] * 4,
            'directions': [-20.0, -20.0],
            'lower_by_direction': [4, 4],
        },
    }
    if confirmed_rail_tpfd is not None:
        manifest['confirmed_rail_tpfd'] = confirmed_rail_tpfd
    if save_eligible:
        manifest['winner'] = combo.fields()
    if scan_name:
        manifest['verification'] = {
            'scan': scan_name,
            'checkpoints': [{'speed': 50, 'reason': 'weak peak', 'uncertain': False},
                            {'speed': 60, 'reason': 'peak', 'uncertain': False}],
            'bounds': [20, 120],
            'edges': {'tmc%s stepper_x' % driver: 1, 'tmc%s stepper_y' % driver: 1},
            'setup': {'rotation_distance': 40.0, 'gear_ratio': None,
                      'full_steps_per_rotation': 200, 'stealthchop_threshold': 0},
            'run_current': 0.8,
        }
    ds = dataset.Dataset.create(root, manifest)
    for c, mag in ((stock, 1000.0), (combo, 800.0)):
        for direction in (1, -1):
            mid = dataset.measurement_id(c, 60, 0, direction)
            row = {
                'id': mid,
                'kind': 'move',
                'status': 'ok',
                **c.fields(),
                'speed': 60,
                'iteration': 0,
                'direction': direction,
                'score': {'median_magnitude': mag, 'clicks': 0},
            }
            if legacy_raw and (mid + '.csv.gz') in legacy_raw:
                row['raw'] = 'raw/' + mid + '.csv.gz'
            ds.append(row)
    if with_report:
        (root / 'report.html').write_text('<!doctype html><title>report</title>')
    if raw_sqlite is _DEFAULT_RAW_SQLITE:
        _write_captures_sqlite(root / 'raw.sqlite3')
    elif isinstance(raw_sqlite, (bytes, bytearray)):
        (root / 'raw.sqlite3').write_bytes(raw_sqlite)
    if legacy_raw:
        raw_dir = root / 'raw'
        raw_dir.mkdir()
        for name, body in legacy_raw.items():
            if name.endswith('.gz'):
                with gzip.open(raw_dir / name, 'wt') as gz:
                    gz.write(body)
            else:
                (raw_dir / name).write_text(body)
    os.utime(ds.records_path, (mtime, mtime))
    os.utime(ds.manifest_path, (mtime, mtime))
    return root


def _make_scan_dataset(root: Path, *, axis: str = 'x',
                       raw_sqlite: bytes | object | None = _DEFAULT_RAW_SQLITE,
                       mtime: int = 1_699_999_900) -> Path:
    ds = dataset.Dataset.create(root, {
        'version': '1.0.1',
        'mode': 'find-speed',
        'axis': axis,
        'stepper': 'stepper_' + axis,
        'driver': '2209',
        'speeds': [50, 60, 70],
        'iterations': 1,
        'raw': raw_sqlite is not None,
    })
    for speed, mag in ((50, 400.0), (60, 1200.0), (70, 400.0)):
        for direction in (1, -1):
            ds.append({
                'id': dataset.scan_id(speed, 0, direction),
                'kind': 'speed',
                'status': 'ok',
                'speed': speed,
                'iteration': 0,
                'direction': direction,
                'score': {'median_magnitude': mag},
            })
    (root / 'report.html').write_text('<!doctype html><title>scan</title>')
    if raw_sqlite is _DEFAULT_RAW_SQLITE:
        _write_captures_sqlite(root / 'raw.sqlite3', capture_id='scan1')
    elif isinstance(raw_sqlite, (bytes, bytearray)):
        (root / 'raw.sqlite3').write_bytes(raw_sqlite)
    os.utime(ds.records_path, (mtime, mtime))
    os.utime(ds.manifest_path, (mtime, mtime))
    return root


def _connect_cli_printer(monkeypatch, cfg: str):
    source = SOURCES[-1]
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    mk = klipper_front.FrontMoonraker(source, cfg)
    front = mk.front
    for mod_name in ('chopper_autotune.klippy', 'chopper_autotune.tune',
                     'chopper_autotune.collect', 'chopper_autotune.find_speed',
                     'chopper_autotune.resonance_map'):
        monkeypatch.setattr(mod_name + '.Klippy', lambda path: SimpleNamespace(connect=lambda: front.connect()))
        monkeypatch.setattr(mod_name + '.find_socket', lambda explicit=None: '<front>')
    for mod_name in ('chopper_autotune.moonraker', 'chopper_autotune.tune',
                     'chopper_autotune.analyze'):
        monkeypatch.setattr(mod_name + '.Moonraker', lambda url='': mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    return mk


def test_default_tune_runs_without_sqlite_and_warns_before_motion(monkeypatch, capsys):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    monkeypatch.setitem(sys.modules, 'sqlite3', None)

    assert main(['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2:2', 'TOFF=3:4',
                 'HSTRT=5:5', 'HEND=0:0', 'ITERATIONS=1']) == 0
    out = capsys.readouterr().out
    notice_pos = out.find('Raw sample storage: off by default (NO_RAW=1)')
    motor_pos = out.find('=== Motor A ===')
    assert 0 <= notice_pos < motor_pos
    assert 'RECOMPUTE=1 will be unavailable' in out

    runs = list((dataset.RESULTS_HOME / 'datasets').iterdir())
    assert len(runs) == 1
    assert not (runs[0] / 'raw.sqlite3').exists()
    assert dataset.Dataset.open(runs[0]).manifest()['raw'] is False
    assert mk.front.moves

    assert main(['analyze', 'DATASET=' + str(runs[0]), 'NO_HTML=1']) == 0
    with pytest.raises(SystemExit, match='NO_RAW=1'):
        main(['analyze', 'DATASET=' + str(runs[0]), 'RECOMPUTE=1', 'NO_HTML=1'])


def test_explicit_no_raw_zero_in_tune_records_raw_sqlite_on_both_stages(monkeypatch, capsys):
    _connect_cli_printer(monkeypatch, printer_cfg())
    monkeypatch.setattr('chopper_autotune.tune.scan_args',
                        lambda args, axis: tune.sub_args(
                            args, ['find-speed', '--axis', axis, '--min-speed', '50',
                                   '--max-speed', '70', '--step', '10']))

    assert main(['tune', 'MOTOR=A', 'NO_RAW=0', 'TBL=2:2', 'TOFF=3:4',
                 'HSTRT=5:5', 'HEND=0:0', 'ITERATIONS=1']) == 0
    out = capsys.readouterr().out
    assert 'Raw sample storage: on (NO_RAW=0) for both the speed scan and register search.' in out

    runs = sorted((dataset.RESULTS_HOME / 'datasets').iterdir(), key=lambda p: p.name)
    assert len(runs) == 2
    scan_dir = next(p for p in runs if '_speed_' in p.name)
    search_dir = next(p for p in runs if '_speed_' not in p.name)
    for folder in (scan_dir, search_dir):
        assert (folder / 'raw.sqlite3').is_file()
        raw_expected, stored, total = dataset.Dataset.open(folder).raw_completeness()
        assert raw_expected is True and stored == total > 0


def test_collect_keeps_raw_samples_by_default(monkeypatch):
    _connect_cli_printer(monkeypatch, printer_cfg())
    parsed = build_parser().parse_args(['collect', '--speed', '60'])
    assert parsed.raw is True and is_raw_explicit(parsed) is False
    explicit = build_parser().parse_args(['collect', '--speed', '60', '--raw'])
    assert explicit.raw is True and is_raw_explicit(explicit) is True

    assert main(['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=grid', 'TBL=2:2', 'TOFF=3:3',
                 'HSTRT=5:5', 'HEND=0:0', 'VALIDATE=0']) == 0
    run_dir, = (dataset.RESULTS_HOME / 'datasets').iterdir()
    assert (run_dir / 'raw.sqlite3').is_file()


def test_tune_under_autotune_omits_other_motor_hint_when_other_motor_has_no_supported_tmc(
        monkeypatch, capsys):
    cfg = re.sub(r'\[tmc2209 stepper_y\][^\[]*', '', printer_cfg())
    cfg += '\n[autotune_tmc stepper_x]\nmotor: ldo-42sth48-2004ac\n'
    mk = _connect_cli_printer(monkeypatch, cfg)

    with pytest.raises(SystemExit, match='no supported TMC driver section found for stepper_y'):
        main(['tune', 'DRY_RUN=1'])
    dry_out = capsys.readouterr().out
    assert 'Note (motor A):' in dry_out
    assert 'Preview only motor B' not in dry_out
    assert 'To tune only motor B' not in dry_out

    with pytest.raises(SystemExit) as exc:
        main(['tune'])
    assert 'not tuning [tmc2209 stepper_x]' in str(exc.value)
    assert 'MOTOR=B' not in str(exc.value)
    assert not mk.front.homings and not mk.front.moves


@pytest.mark.parametrize('command, argv', [
    ('tune', ['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0']),
    ('collect', ['collect', 'MOTOR=A', 'SPEED=60', 'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0']),
    ('find-speed', ['find-speed', 'MOTOR=A', 'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10']),
    ('map', ['map', 'MOTOR=A', 'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10']),
])
@pytest.mark.parametrize('shortage', ['bytes', 'inodes'])
def test_preflight_stops_before_homing_or_motion_when_bytes_or_inodes_are_short(
        monkeypatch, command, argv, shortage):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())

    if shortage == 'bytes':
        fake = _statvfs(bavail=128, fsid=1)
    else:
        fake = _statvfs(bavail=200_000, favail=5, fsid=1)
    monkeypatch.setattr(os, 'statvfs', lambda _path: fake)

    with pytest.raises(SystemExit) as exc:
        main(argv)
    msg = str(exc.value)
    assert 'Not enough free storage' in msg and 'CHOPPER_CLEAN' in msg and 'Nothing moved.' in msg
    if shortage == 'inodes':
        assert 'inodes' in msg
    assert not mk.front.homings and not mk.front.moves
    assert not (dataset.RESULTS_HOME / 'datasets').exists()


def test_tune_motor_ab_accounts_for_both_motors_before_motor_a_moves(monkeypatch):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    # 10 MiB free: covers a single motor (1 speed scan HTML ~6 MiB + JSONL + 1 MiB state ~7.6 MiB),
    # but NOT two motors (2 speed scan HTMLs ~12 MiB + 2 JSONLs + 1 MiB state ~14 MiB).
    ten_mib = (10 * 1024 * 1024) // 4096
    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=ten_mib, fsid=1))

    with pytest.raises(SystemExit, match='Not enough free storage'):
        main(['tune', 'MOTOR=AB'])
    assert not mk.front.homings and not mk.front.moves


def test_preflight_checks_separate_mounts_independently(tmp_path, monkeypatch):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    usb_mount = tmp_path / 'usb-mount'
    usb_mount.mkdir()
    usb_ds = usb_mount / 'map_run'

    def fake_statvfs(path):
        text = str(path)
        if str(usb_mount) in text:
            # USB mount has only 1 MiB free (not enough for ~6 MiB report.html).
            return _statvfs(bavail=256, fsid=22)
        # RESULTS_HOME has 500 MiB free.
        return _statvfs(bavail=128_000, fsid=11)

    monkeypatch.setattr(os, 'statvfs', fake_statvfs)
    with pytest.raises(SystemExit) as exc:
        main(['map', 'MOTOR=A', 'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10', 'DATASET=' + str(usb_ds)])
    assert str(usb_mount) in str(exc.value)
    assert not mk.front.homings and not mk.front.moves

    # Flip: USB mount has 500 MiB free, while RESULTS_HOME has only 2 free inodes.
    def fake_statvfs_home_inodes(path):
        text = str(path)
        if str(usb_mount) in text:
            return _statvfs(bavail=128_000, fsid=22)
        return _statvfs(bavail=128_000, favail=2, fsid=11)

    monkeypatch.setattr(os, 'statvfs', fake_statvfs_home_inodes)
    with pytest.raises(SystemExit) as exc2:
        main(['map', 'MOTOR=A', 'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10', 'DATASET=' + str(usb_ds)])
    assert 'inodes' in str(exc2.value)
    assert not mk.front.homings and not mk.front.moves


@pytest.mark.parametrize('argv', [
    ['tune', 'MOTOR=A', 'SPEED=60', 'NO_RAW=0'],
    ['collect', 'MOTOR=A', 'SPEED=60', 'SEARCH=descent', 'NO_RAW=0'],
    ['find-speed', 'MOTOR=A', 'NO_RAW=0'],
    ['map', 'MOTOR=A', 'NO_RAW=0'],
])
def test_explicit_no_raw_zero_is_never_silently_disabled_when_raw_space_is_short(monkeypatch, argv):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    # 12 MiB free: covers mandatory files for a single run, but NOT explicit NO_RAW=0 raw captures + headroom.
    twelve_mib = (12 * 1024 * 1024) // 4096
    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=twelve_mib, fsid=1))

    with pytest.raises(SystemExit) as exc:
        main(argv)
    assert 'NO_RAW=0 was requested explicitly' in str(exc.value)
    assert not mk.front.homings and not mk.front.moves


def test_store_raw_samples_stops_when_free_inodes_drop_and_preserves_scores(tmp_path, monkeypatch, capsys):
    ds = dataset.Dataset.create(tmp_path / 'ds', {
        'driver': '2209', 'axis': 'x', 'stepper': 'stepper_x',
        'search': 'grid', 'speeds': [60], 'iterations': 1, 'validate': 0,
        'trim': 0.1, 'capture': 'stream', 'measure_time': 1.0, 'raw': True,
        'cleanup_complete': True,
    })
    calls = {'n': 0}

    def fake_statvfs(_path):
        calls['n'] += 1
        favail = 100 if calls['n'] <= 2 else 4
        return _statvfs(bavail=50_000, files=10_000, favail=favail, fsid=1)

    monkeypatch.setattr(os, 'statvfs', fake_statvfs)
    combo = tmc.Chopper(2, 3, 5, 0)
    samples = [[i / 1000.0, 50.0 * ((-1) ** i), 0.0, 0.0] for i in range(64)]
    refs = []
    for direction in (1, -1):
        mid = dataset.measurement_id(combo, 60, 0, direction)
        ref = ds.store_raw_samples(mid, samples)
        refs.append(ref)
        row = {
            'id': mid, 'kind': 'move', 'status': 'ok', **combo.fields(),
            'speed': 60, 'iteration': 0, 'direction': direction,
            'steady': [0.01, 0.05], 'score': {'median_magnitude': 50.0, 'clicks': 0},
        }
        if ref is not None:
            row['raw'] = ref
        ds.append(row)
    ds.flush_raw()
    out = capsys.readouterr().out
    assert refs[0] is not None and refs[1] is None
    assert 'free inodes below' in out
    assert analyze.run_analyze(build_parser().parse_args(['analyze', str(ds.root), '--no-html'])) == 0


def test_clean_preview_deletes_nothing_and_warns_about_irreversible_recompute_loss(capsys):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    latest_a = _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    assert main(['clean']) == 0
    out = capsys.readouterr().out
    assert (old_a / 'raw.sqlite3').is_file()
    assert (latest_a / 'raw.sqlite3').is_file()
    assert 'permanently disables CHOPPER_ANALYZE RECOMPUTE=1' in out
    assert 'NO_RAW=0 will not restore them' in out
    assert '20261201_100000_x' in out
    assert 'Protected raw archives kept untouched' in out and '20261210_100000_x' in out
    assert re.search(r'CHOPPER_CLEAN REVIEW=[0-9a-f]{16}', out)


def test_clean_protects_latest_save_eligible_current_review_and_scans_while_cleaning_old_and_crashed(capsys):
    base = dataset.RESULTS_HOME / 'datasets'
    old_scan_a = _make_scan_dataset(base / '20261201_095000_speed_x', axis='x', mtime=1_700_000_050)
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x',
                                 scan_name=old_scan_a.name, mtime=1_700_000_100)
    legacy_mid = dataset.measurement_id(tmc.Chopper(2, 4, 5, 0), 60, 0, 1)
    legacy_a = _make_tuning_dataset(
        base / '20261120_100000_x', axis='x', raw_sqlite=None,
        legacy_raw={'baseline.csv.gz': '#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n',
                    legacy_mid + '.csv.gz': '#time,accel_x,accel_y,accel_z\n0.1,4,5,6\n'},
        mtime=1_699_000_000,
    )
    good_scan_a = _make_scan_dataset(base / '20261210_095000_speed_x', axis='x', mtime=1_700_009_900)
    good_a = _make_tuning_dataset(base / '20261210_100000_x', axis='x',
                                  scan_name=good_scan_a.name, mtime=1_700_010_000)
    # Newer crashed #241 attempt on motor A (cleanup_complete=False): NOT save-eligible, should be cleaned!
    crashed_a = _make_tuning_dataset(base / '20261211_100000_x', axis='x',
                                     save_eligible=False, mtime=1_700_020_000)
    # Pending REVIEW on motor B + its speed scan: protected!
    rev_scan_b = _make_scan_dataset(base / '20261212_095000_speed_y', axis='y', mtime=1_700_029_900)
    rev_b = _make_tuning_dataset(base / '20261212_100000_y', axis='y',
                                 scan_name=rev_scan_b.name, mtime=1_700_030_000)
    review.publish(['B 2/4/5/0 at 60 mm/s'], [dataset.Dataset.open(rev_b).manifest()])

    assert main(['clean']) == 0
    preview_out = capsys.readouterr().out
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', preview_out).group(1)

    assert main(['clean', 'REVIEW=' + code]) == 0
    done_out = capsys.readouterr().out
    assert 'Deleted' in done_out

    # Old runs and crashed attempt lost ONLY raw artifacts; scores and reports stayed intact.
    for cleaned in (old_scan_a, old_a, legacy_a, crashed_a):
        assert not (cleaned / 'raw.sqlite3').exists()
        assert not (cleaned / 'raw').exists()
        assert (cleaned / 'manifest.json').is_file()
        assert (cleaned / 'measurements.jsonl').is_file()
        assert (cleaned / 'report.html').is_file()

    # Protected runs kept their raw.sqlite3 untouched.
    for kept in (good_scan_a, good_a, rev_scan_b, rev_b):
        assert (kept / 'raw.sqlite3').is_file()


def test_clean_never_mutates_manifest_and_preserves_adverse_verify_save_block(monkeypatch, capsys):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    base = dataset.RESULTS_HOME / 'datasets'
    scan_a = _make_scan_dataset(base / '20261201_095000_speed_x', axis='x', mtime=1_700_000_050)
    warned_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', toff=4,
                                    scan_name=scan_a.name, mtime=1_700_000_100)
    manifest_before = (warned_a / 'manifest.json').read_bytes()
    stat_before = (warned_a / 'manifest.json').stat()

    # Record an adverse Verify result against warned_a before a newer run supersedes it.
    run_man = dataset.Dataset.open(warned_a).manifest()
    token = review.publish(['A 2/4/5/0 at 60 mm/s'], [run_man])
    plan = {'motor': 'A', 'run': verify_save.run_id(run_man), 'tune': token, 'speeds': [50]}
    prev = verify_save.begin(plan, 'rev1')
    verify_save.finish(plan, {
        'outcome': 'keep',
        'issues': ['higher'],
        'comparisons': [{'speed': 50, 'direction': 'reverse', 'trend': 'higher', 'change_pct': 32.4}],
    }, prev)

    # A newer run on motor A makes warned_a eligible for CHOPPER_CLEAN.
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', toff=5, mtime=1_700_010_000)

    assert main(['clean']) == 0
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert main(['clean', 'REVIEW=' + code]) == 0
    capsys.readouterr()

    assert not (warned_a / 'raw.sqlite3').exists()
    assert (warned_a / 'manifest.json').read_bytes() == manifest_before
    assert (warned_a / 'manifest.json').stat().st_mtime_ns == stat_before.st_mtime_ns

    # Direct CHOPPER_ANALYZE DATASET=<warned_a> SAVE=1 is STILL blocked by Verify's stored warning!
    with pytest.raises(SystemExit, match='Vibration rose at 50 mm/s reverse'):
        main(['analyze', 'DATASET=' + str(warned_a), 'SAVE=1', 'NO_HTML=1'])
    assert not mk.uploads and mk.restarts == 0


def test_clean_refuses_while_another_chopper_command_holds_lock():
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)
    (dataset.RESULTS_HOME / '.running').write_text('tune')

    holder = subprocess.Popen(
        [sys.executable, '-c',
         'import fcntl, os, sys\n'
         'fd = os.open(sys.argv[1], os.O_RDONLY | os.O_DIRECTORY)\n'
         'fcntl.flock(fd, fcntl.LOCK_EX)\n'
         'sys.stdout.write("locked\\n"); sys.stdout.flush()\n'
         'sys.stdin.read()\n',
         str(dataset.RESULTS_HOME)],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    )
    try:
        assert holder.stdout.readline().strip() == 'locked'
        with pytest.raises(SystemExit, match=r'Another chopper command is running \(tune\)'):
            main(['clean'])
        assert (old_a / 'raw.sqlite3').is_file()
    finally:
        holder.stdin.close()
        holder.wait(timeout=5)


@pytest.mark.parametrize('where', [
    'results_home', 'datasets_dir', 'run_dir', 'raw_sqlite', 'raw_dir', 'raw_csv',
])
def test_clean_refuses_symlinks_without_following_them(tmp_path, monkeypatch, where):
    outside = tmp_path / 'outside_secret.dat'
    outside.write_bytes(b'do-not-touch')

    real_home = tmp_path / 'real_home'
    base = real_home / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    if where == 'results_home':
        link_home = tmp_path / 'linked_home'
        link_home.symlink_to(real_home)
        monkeypatch.setattr(dataset, 'RESULTS_HOME', link_home)
    else:
        monkeypatch.setattr(dataset, 'RESULTS_HOME', real_home)
        if where == 'datasets_dir':
            moved = tmp_path / 'moved_datasets'
            base.rename(moved)
            base.symlink_to(moved)
        elif where == 'run_dir':
            moved_run = tmp_path / 'moved_run'
            old_a.rename(moved_run)
            old_a.symlink_to(moved_run)
        elif where == 'raw_sqlite':
            (old_a / 'raw.sqlite3').unlink()
            (old_a / 'raw.sqlite3').symlink_to(outside)
        elif where == 'raw_dir':
            outside_dir = tmp_path / 'outside_raw_dir'
            outside_dir.mkdir()
            (outside_dir / 'm1.csv.gz').write_bytes(b'keep')
            (old_a / 'raw').symlink_to(outside_dir)
        elif where == 'raw_csv':
            (old_a / 'raw').mkdir()
            (old_a / 'raw' / 'm1.csv.gz').symlink_to(outside)

    with pytest.raises(SystemExit, match='symbolic link|non-regular'):
        main(['clean'])
    assert outside.read_bytes() == b'do-not-touch'


@pytest.mark.parametrize('rel_unfamiliar', ['notes.txt', 'raw/notes.txt'])
def test_clean_refuses_unfamiliar_files_inside_candidate_dataset(rel_unfamiliar):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    extra = old_a / rel_unfamiliar
    extra.parent.mkdir(parents=True, exist_ok=True)
    extra.write_text('user note')

    with pytest.raises(SystemExit, match='unfamiliar file'):
        main(['clean'])
    assert (old_a / 'raw.sqlite3').is_file()
    assert extra.read_text() == 'user note'


@pytest.mark.parametrize('mutation', ['modified_in_place', 'replaced_same_name'])
def test_clean_refuses_files_changed_after_preview_even_under_same_name(capsys, mutation):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    assert main(['clean']) == 0
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)

    target = old_a / 'raw.sqlite3'
    if mutation == 'modified_in_place':
        _write_captures_sqlite(target, capture_id='cap2', sample_row='0.200000,4.0,5.0,6.0')
    else:
        tmp = old_a / 'replacement.tmp'
        _write_captures_sqlite(tmp, capture_id='cap1', sample_row='0.200000,9.0,8.0,7.0')
        os.replace(tmp, target)

    with pytest.raises(SystemExit, match='changed after the preview'):
        main(['clean', 'REVIEW=' + code])
    assert target.is_file()


def test_clean_lists_actually_deleted_files_when_partial_unlink_error_occurs(capsys):
    if os.geteuid() == 0:
        pytest.skip('root bypasses directory write permissions')
    base = dataset.RESULTS_HOME / 'datasets'
    old1 = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    old2 = _make_tuning_dataset(base / '20261202_100000_x', axis='x', mtime=1_700_000_200)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    assert main(['clean']) == 0
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)

    old2.chmod(0o500)
    try:
        with pytest.raises(SystemExit) as exc:
            main(['clean', 'REVIEW=' + code])
    finally:
        old2.chmod(0o700)
    msg = str(exc.value)
    assert '20261202_100000_x/raw.sqlite3' in msg
    assert 'after deleting 1 of 2 file(s)' in msg
    assert 'Deleted files: 20261201_100000_x/raw.sqlite3' in msg
    assert not (old1 / 'raw.sqlite3').exists()
    assert (old2 / 'raw.sqlite3').is_file()


def test_clean_confirmed_review_still_deletes_verified_files_when_disk_hits_zero_after_preview(
        monkeypatch, capsys):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    latest_a = _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    assert main(['clean']) == 0
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)

    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=0, favail=0, fsid=1))
    assert main(['clean', 'REVIEW=' + code]) == 0
    assert not (old_a / 'raw.sqlite3').exists()
    assert (latest_a / 'raw.sqlite3').is_file()


@pytest.mark.parametrize('zero_kind', ['bytes', 'inodes'])
def test_clean_at_zero_free_bytes_or_inodes_deletes_nothing_and_prints_ssh_guide(
        tmp_path, monkeypatch, zero_kind):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    latest_a = _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    if zero_kind == 'bytes':
        fake = _statvfs(bavail=0, fsid=1)
    else:
        fake = _statvfs(bavail=50_000, favail=0, fsid=1)
    monkeypatch.setattr(os, 'statvfs', lambda _p: fake)

    with pytest.raises(SystemExit) as exc:
        main(['clean'])
    msg = str(exc.value)
    assert '0 free bytes or 0 free inodes' in msg
    assert 'Over SSH' in msg
    assert '20261201_100000_x/raw.sqlite3' in msg
    assert 'Nothing deleted.' in msg
    assert (old_a / 'raw.sqlite3').is_file()
    assert (latest_a / 'raw.sqlite3').is_file()

    # Also verify clean.sh launches via `run.sh --sync` without creating a .launch staging file.
    sub_home = tmp_path / 'sub_home'
    sub_base = sub_home / 'printer_data' / 'config' / 'chopper-autotune' / 'datasets'
    shutil.copytree(base, sub_base)
    root = tmp_path / 'launcher-install'
    root.mkdir()
    for name in ('run.sh', 'clean.sh'):
        shutil.copy(REPO / name, root / name)
    venv_bin = root / '.venv' / 'bin' / 'chopper-autotune'
    venv_bin.parent.mkdir(parents=True)
    venv_bin.write_text('#!/bin/bash\nexec "%s" -m chopper_autotune "$@"\n' % sys.executable)
    venv_bin.chmod(0o755)
    done = subprocess.run(
        ['bash', str(root / 'clean.sh'), 'DRY_RUN=1'],
        env=dict(os.environ, HOME=str(sub_home), PYTHONPATH=str(REPO)),
        capture_output=True, text=True, timeout=15,
    )
    assert done.returncode == 0
    assert '20261201_100000_x' in done.stdout
    assert not list((sub_base.parent).glob('.launch.*'))
    assert (sub_base / '20261201_100000_x' / 'raw.sqlite3').is_file()


@pytest.mark.parametrize('extra_name, extra_gzip', [
    ('service-notes.csv', False),
    ('service-notes.csv.gz', True),
    ('tbl2_toff4_hstrt5_hend0_v60_i9_fwd.csv.gz', False),
])
def test_clean_refuses_foreign_csv_inside_raw_before_first_deletion(extra_name, extra_gzip):
    base = dataset.RESULTS_HOME / 'datasets'
    old_sqlite = _make_tuning_dataset(base / '20261101_100000_x', axis='x', mtime=1_698_000_000)
    legacy_mid = dataset.measurement_id(tmc.Chopper(2, 4, 5, 0), 60, 0, 1)
    legacy = _make_tuning_dataset(
        base / '20261201_100000_x', axis='x', raw_sqlite=None,
        legacy_raw={legacy_mid + '.csv.gz': '#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n'},
        mtime=1_700_000_100,
    )
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    foreign = legacy / 'raw' / extra_name
    if extra_gzip:
        with gzip.open(foreign, 'wt') as gz:
            gz.write('part,qty\nbelt,2\n')
    else:
        foreign.write_text('part,qty\nbelt,2\n')

    with pytest.raises(SystemExit, match='Nothing deleted'):
        main(['clean'])
    assert (old_sqlite / 'raw.sqlite3').is_file()
    assert foreign.is_file()


@pytest.mark.parametrize('variant', ['minimal_demo_manifest', 'foreign_sqlite_table'])
def test_clean_refuses_unverified_folder_or_non_chopper_sqlite_before_first_deletion(variant):
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    inv = base / 'manual-inventory'
    inv.mkdir(parents=True)
    if variant == 'minimal_demo_manifest':
        (inv / 'manifest.json').write_text('{"mode": "demo"}\n')
    else:
        (inv / 'manifest.json').write_text(json.dumps({
            'mode': 'demo', 'axis': 'x', 'stepper': 'stepper_x', 'driver': '2209',
            'speed': 60, 'default': 'tbl2_toff3_hstrt5_hend0',
        }))
    with closing(sqlite3.connect(inv / 'raw.sqlite3')) as db:
        db.execute('CREATE TABLE inventory (sku TEXT PRIMARY KEY, count INTEGER)')
        db.execute('INSERT INTO inventory VALUES (?, ?)', ('2gt-belt', 4))
        db.commit()

    with pytest.raises(SystemExit, match='Nothing deleted'):
        main(['clean'])
    assert (old_a / 'raw.sqlite3').is_file()
    assert (inv / 'raw.sqlite3').is_file()


def test_clean_sqlite_verification_does_not_mutate_db_or_journals():
    base = dataset.RESULTS_HOME / 'datasets'
    old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    journal = old_a / 'raw.sqlite3-journal'
    journal.write_bytes(b'uncommitted-rollback-journal-bytes')
    db_path = old_a / 'raw.sqlite3'
    before_db = (db_path.read_bytes(), db_path.stat().st_mtime_ns, db_path.stat().st_ctime_ns)
    before_jr = (journal.read_bytes(), journal.stat().st_mtime_ns, journal.stat().st_ctime_ns)

    assert main(['clean', 'DRY_RUN=1']) == 0
    assert (db_path.read_bytes(), db_path.stat().st_mtime_ns, db_path.stat().st_ctime_ns) == before_db
    assert journal.is_file()
    assert (journal.read_bytes(), journal.stat().st_mtime_ns, journal.stat().st_ctime_ns) == before_jr


def test_manual_ssh_advice_shell_escapes_paths():
    tricky_home = Path("/tmp/printer's config $(touch pwn)/chopper-autotune")
    advice = clean._manual_ssh_advice(tricky_home, ["run 1; rm -rf /raw.sqlite3"])
    for line in advice.splitlines():
        if line.startswith('  ls ') or line.startswith('  rm '):
            tokens = shlex.split(line.strip())
            if tokens[0] == 'rm':
                assert tokens == [
                    'rm', '--',
                    str(tricky_home / 'datasets' / 'run 1; rm -rf /raw.sqlite3'),
                ]
            else:
                assert tokens[:2] == ['ls', '-lhtr']
                assert tokens[2] == str(tricky_home / 'datasets') + '/*/raw.sqlite3'


@pytest.mark.parametrize('kind', ['sqlite', 'csv_gz'])
def test_clean_refuses_copy2_in_place_overwrite_preserving_inode_size_and_mtime(
        tmp_path, capsys, kind):
    base = dataset.RESULTS_HOME / 'datasets'
    if kind == 'sqlite':
        old_a = _make_tuning_dataset(base / '20261201_100000_x', axis='x', mtime=1_700_000_100)
        target = old_a / 'raw.sqlite3'
        replacement = tmp_path / 'other_raw.sqlite3'
        _write_captures_sqlite(replacement, capture_id='cap1', sample_row='0.100000,9.0,8.0,7.0')
        orig_size = target.stat().st_size
        rep_bytes = replacement.read_bytes()
        assert len(rep_bytes) == orig_size
    else:
        mid = dataset.measurement_id(tmc.Chopper(2, 4, 5, 0), 60, 0, 1)
        old_a = _make_tuning_dataset(
            base / '20261201_100000_x', axis='x', raw_sqlite=None,
            legacy_raw={mid + '.csv.gz': '#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n'},
            mtime=1_700_000_100,
        )
        target = old_a / 'raw' / (mid + '.csv.gz')
        replacement = tmp_path / (mid + '.csv.gz')
        raw_a = gzip.compress(b'#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n', compresslevel=1, mtime=0)
        raw_b = gzip.compress(b'#time,accel_x,accel_y,accel_z\n0.2,9,8,7\n', compresslevel=1, mtime=0)
        target.write_bytes(raw_a)
        replacement.write_bytes(raw_b)
        assert target.stat().st_size == replacement.stat().st_size
    _make_tuning_dataset(base / '20261210_100000_x', axis='x', mtime=1_700_010_000)

    orig_stat = target.stat()
    os.utime(replacement, ns=(orig_stat.st_atime_ns, orig_stat.st_mtime_ns))

    assert main(['clean']) == 0
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)

    shutil.copy2(replacement, target)
    after_stat = target.stat()
    assert (after_stat.st_dev, after_stat.st_ino, after_stat.st_size, after_stat.st_mtime_ns) == (
        orig_stat.st_dev, orig_stat.st_ino, orig_stat.st_size, orig_stat.st_mtime_ns
    )
    replaced_bytes = target.read_bytes()

    with pytest.raises(SystemExit, match='changed after the preview'):
        main(['clean', 'REVIEW=' + code])
    assert target.read_bytes() == replaced_bytes


def test_clean_compact_preview_handles_10800_legacy_grid_files(capsys):
    home = dataset.RESULTS_HOME
    root = home / 'datasets'
    old = _make_tuning_dataset(root / '20260401_100000_x', raw_sqlite=None)
    raw = old / 'raw'
    raw.mkdir()
    ds = dataset.Dataset.open(old)
    manifest = dict(ds.manifest(), raw=True, search='grid', iterations=2700, validate=0)
    manifest.pop('winner', None)
    dataset.write_json(ds.manifest_path, manifest)
    example = ds.records()
    content = gzip.compress(b'#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n', compresslevel=1)
    with ds.records_path.open('w') as stream:
        for i in range(2700):
            for r in example:
                key = dataset.measurement_id(
                    tmc.Chopper(r['tbl'], r['toff'], r['hstrt'], r['hend']), 60, i, r['direction'])
                name = key + '.csv.gz'
                (raw / name).write_bytes(content)
                stream.write(json.dumps(dict(r, id=key, iteration=i, raw='raw/' + name)) + '\n')
    latest = _make_tuning_dataset(
        root / '20260401_110000_x', mtime=int(ds.records_path.stat().st_mtime) + 60)

    assert main(['clean']) == 0
    out = capsys.readouterr().out
    token = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', out).group(1)
    preview_size = (home / 'clean-preview.json').stat().st_size
    assert preview_size < 4096

    assert main(['clean', 'REVIEW=' + token]) == 0
    result = capsys.readouterr().out
    assert 'Deleted 10800 raw sample file(s) and 1 raw/ folder(s) across 1 run(s)' in result
    assert '20260401_100000_x: 10800 file(s) + raw/' in result
    assert len(result) < 2048
    assert (latest / 'raw.sqlite3').is_file()
    assert not raw.exists() and len(ds.records()) == 10800


def test_clean_protects_previous_valid_tmc5160_dataset_when_newer_lacks_confirmed_tpfd(capsys):
    base = dataset.RESULTS_HOME / 'datasets'
    older_valid = _make_tuning_dataset(
        base / '20261201_100000_x', axis='x', driver='5160', tpfd=None,
        confirmed_rail_tpfd={'stepper_x': 4}, mtime=1_700_000_100,
    )
    newer_unconfirmed = _make_tuning_dataset(
        base / '20261210_100000_x', axis='x', driver='5160', tpfd=None,
        confirmed_rail_tpfd=None, mtime=1_700_010_000,
    )

    assert main(['clean']) == 0
    out = capsys.readouterr().out
    assert '20261201_100000_x (latest save-eligible motor A dataset)' in out
    code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', out).group(1)

    assert main(['clean', 'REVIEW=' + code]) == 0
    capsys.readouterr()
    assert (older_valid / 'raw.sqlite3').is_file()
    assert not (newer_unconfirmed / 'raw.sqlite3').exists()


def test_collect_resume_with_new_register_range_does_not_subtract_unrelated_done_ids(
        tmp_path, monkeypatch):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    ds_dir = tmp_path / 'resumed_grid'
    assert main(['collect', 'MOTOR=A', 'SPEED=60', 'TBL=2', 'TOFF=3:4', 'HSTRT=0:3',
                 'HEND=0', 'ITERATIONS=12', 'SEARCH=grid', 'VALIDATE=0', 'NO_RAW=0',
                 'DATASET=' + str(ds_dir)]) == 0
    moves_before = len(mk.front.moves)
    assert moves_before > 0

    # 2400 blocks of 4096 bytes (~9.4 MiB): not enough for 192 new raw captures + 8 MiB headroom.
    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=2400, fsid=1))
    with pytest.raises(SystemExit, match='Not enough free storage'):
        main(['collect', 'MOTOR=A', 'SPEED=60', 'TBL=2', 'TOFF=3:4', 'HSTRT=0:3',
              'HEND=1', 'ITERATIONS=12', 'SEARCH=grid', 'VALIDATE=0', 'NO_RAW=0',
              'DATASET=' + str(ds_dir)])
    assert len(mk.front.moves) == moves_before


def test_tune_motor_ab_accounts_for_asymmetric_cartesian_scan_extension_before_motor_a_moves(
        monkeypatch, capsys):
    square_cfg = printer_cfg(kinematics='cartesian')
    asym_cfg = re.sub(
        r'(\[stepper_y\][^\[]*?position_max:\s*)250\b',
        r'\g<1>850',
        square_cfg,
        count=1,
    )
    assert re.search(r'\[stepper_x\][^\[]*?position_max:\s*250\b', asym_cfg)
    assert re.search(r'\[stepper_y\][^\[]*?position_max:\s*850\b', asym_cfg)

    # 55 MiB free: enough for square X=250, Y=250 (~47.2 MiB needed),
    # but below asymmetric X=250, Y=850 (~61.4 MiB needed due to Motor B's scan extension).
    blocks_55_mib = (55 * 1024 * 1024) // 4096
    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=blocks_55_mib, fsid=1))

    _connect_cli_printer(monkeypatch, square_cfg)
    assert main(['tune', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0',
                 'NO_RAW=0', 'MOTOR=AB', 'DRY_RUN=1']) == 0
    square_out = capsys.readouterr().out
    assert 'Not enough free storage' not in square_out

    mk_asym = _connect_cli_printer(monkeypatch, asym_cfg)
    with pytest.raises(SystemExit) as exc:
        main(['tune', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0', 'NO_RAW=0', 'MOTOR=AB'])
    assert 'Not enough free storage' in str(exc.value)
    assert 'Nothing moved.' in str(exc.value)
    assert not mk_asym.front.homings and not mk_asym.front.moves


@pytest.mark.parametrize('failure_mode', ['statvfs_error', 'status_none'])
def test_unverifiable_storage_stops_live_run_before_motion_and_warns_in_dry_run(
        monkeypatch, capsys, failure_mode):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    if failure_mode == 'statvfs_error':
        def unreadable(_path):
            raise OSError('storage information unavailable')
        monkeypatch.setattr(os, 'statvfs', unreadable)
    else:
        monkeypatch.setattr(dataset, 'disk_free_status', lambda *_a: None)

    assert main(['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2', 'TOFF=3:4',
                 'HSTRT=5', 'HEND=0', 'NO_RAW=0', 'DRY_RUN=1']) == 0
    dry_out = capsys.readouterr().out
    assert 'Warning: Cannot verify free storage on' in dry_out
    assert str(dataset.RESULTS_HOME.parent) in dry_out

    with pytest.raises(SystemExit) as exc:
        main(['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2', 'TOFF=3:4',
              'HSTRT=5', 'HEND=0', 'NO_RAW=0'])
    msg = str(exc.value)
    assert 'Cannot verify free storage on' in msg
    assert str(dataset.RESULTS_HOME.parent) in msg
    assert 'Nothing moved.' in msg
    assert not mk.front.homings and not mk.front.moves


def test_filesystem_without_fixed_inode_limit_still_passes_when_bytes_suffice(monkeypatch):
    _connect_cli_printer(monkeypatch, printer_cfg())
    # f_files=0 reports no fixed inode cap (disk_free_status returns (free_bytes, None)).
    monkeypatch.setattr(os, 'statvfs',
                        lambda _p: _statvfs(bavail=100_000, files=0, favail=0, fsid=1))
    assert main(['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2:2', 'TOFF=3:4',
                 'HSTRT=5:5', 'HEND=0:0', 'ITERATIONS=1']) == 0


def test_html_report_rechecks_actual_report_size_before_writing(tmp_path, monkeypatch):
    import plotly.graph_objects as go
    from chopper_autotune import html_report

    # 128 KiB free (32 blocks of 4096): passes a 64 KiB check, but must refuse a ~4.8 MB Plotly HTML page.
    monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=32, fsid=1))
    fig = go.Figure(data=[go.Scatter(x=[50, 60], y=[100.0, 200.0])])
    out_file = tmp_path / 'report.html'
    with pytest.raises(OSError) as exc:
        html_report.write_page(out_file, 'test', 'heading', ['line'], [('chart', 'note', fig)])
    assert exc.value.errno == errno.ENOSPC
    assert dataset.is_disk_write_error(exc.value)
    assert not out_file.exists()


def test_clean_compact_preview_handles_1600_dated_scan_folders(capsys):
    home = dataset.RESULTS_HOME
    root = home / 'datasets'
    root.mkdir(parents=True)
    csv_gz = gzip.compress(b'#time,accel_x,accel_y,accel_z\n0.1,1,2,3\n', compresslevel=1)
    scan_manifest = json.dumps({
        'version': '1.0.1', 'mode': 'find-speed', 'axis': 'x',
        'stepper': 'stepper_x', 'driver': '2209', 'speeds': [60],
        'iterations': 1, 'raw': True,
    }) + '\n'
    fwd_name = dataset.scan_id(60, 0, 1) + '.csv.gz'
    rev_name = dataset.scan_id(60, 0, -1) + '.csv.gz'
    scan_records = (
        json.dumps({'id': 'v060_i0_fwd', 'kind': 'speed', 'status': 'ok',
                    'speed': 60, 'iteration': 0, 'direction': 1,
                    'raw': 'raw/' + fwd_name, 'score': {'median_magnitude': 500.0}}) + '\n'
        + json.dumps({'id': 'v060_i0_rev', 'kind': 'speed', 'status': 'ok',
                      'speed': 60, 'iteration': 0, 'direction': -1,
                      'raw': 'raw/' + rev_name, 'score': {'median_magnitude': 500.0}}) + '\n'
    )
    for idx in range(1600):
        day, sec = divmod(idx, 60)
        folder = root / ('20260101_%02d%02d%02d_speed_x' % (day // 60, day % 60, sec))
        raw_dir = folder / 'raw'
        raw_dir.mkdir(parents=True)
        (folder / 'manifest.json').write_text(scan_manifest)
        (folder / 'measurements.jsonl').write_text(scan_records)
        (raw_dir / fwd_name).write_bytes(csv_gz)
        (raw_dir / rev_name).write_bytes(csv_gz)
        ts = 1_690_000_000 + idx
        os.utime(folder / 'measurements.jsonl', (ts, ts))
        os.utime(folder / 'manifest.json', (ts, ts))

    latest_scan = _make_scan_dataset(root / '20261210_095000_speed_x', axis='x', mtime=1_700_009_900)
    latest_tune = _make_tuning_dataset(
        root / '20261210_100000_x', axis='x', scan_name=latest_scan.name, mtime=1_700_010_000)

    assert main(['clean']) == 0
    out = capsys.readouterr().out
    token = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', out).group(1)
    preview_size = (home / 'clean-preview.json').stat().st_size
    assert preview_size < 1024

    assert main(['clean', 'REVIEW=' + token]) == 0
    done_out = capsys.readouterr().out
    assert 'Deleted 3200 raw sample file(s) and 1600 raw/ folder(s) across 1600 run(s)' in done_out
    assert (latest_scan / 'raw.sqlite3').is_file()
    assert (latest_tune / 'raw.sqlite3').is_file()


def test_mid_tune_storage_exhaustion_after_stage_one_does_not_claim_nothing_moved(monkeypatch):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())
    monkeypatch.setattr('chopper_autotune.tune.scan_args',
                        lambda args, axis: tune.sub_args(
                            args, ['find-speed', '--axis', axis, '--min-speed', '50',
                                   '--max-speed', '70', '--step', '10']))
    real_scan = tune.scan

    def scan_then_exhaust_disk(kl, sweep, popup=False):
        res = real_scan(kl, sweep, popup=popup)
        monkeypatch.setattr(os, 'statvfs', lambda _p: _statvfs(bavail=64, fsid=1))
        return res

    monkeypatch.setattr(tune, 'scan', scan_then_exhaust_disk)
    with pytest.raises(SystemExit) as exc:
        main(['tune', 'MOTOR=A', 'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
    msg = str(exc.value)
    assert mk.front.moves
    assert 'Not enough free storage' in msg
    assert 'Nothing moved.' not in msg
    assert 'Stopped before the next stage; no settings saved.' in msg


def test_detached_tune_sends_raw_notice_to_console_before_motion_while_dry_run_sends_no_gcode(
        monkeypatch, capsys):
    mk = _connect_cli_printer(monkeypatch, printer_cfg())

    # 1. Synchronous DRY_RUN=1 prints notice and sends zero G-code.
    assert main(['tune', 'MOTOR=A', 'SPEED=60', 'DRY_RUN=1']) == 0
    dry_out = capsys.readouterr().out
    assert 'Raw sample storage: off by default (NO_RAW=1)' in dry_out
    assert mk.front.scripts == []

    # 2. Detached background run (no CHOPPER_SYNC) sends RESPOND notice before homing/motion.
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    assert main(['tune', 'MOTOR=A', 'SPEED=60', 'TBL=2:2', 'TOFF=3:4',
                 'HSTRT=5:5', 'HEND=0:0', 'ITERATIONS=1']) == 0
    capsys.readouterr()
    respond_idx = next(
        i for i, script in enumerate(mk.front.scripts)
        if 'RESPOND PREFIX="Chopper:"' in script and 'NO_RAW=1' in script
    )
    first_motion_idx = next(
        i for i, script in enumerate(mk.front.scripts)
        if 'G28' in script or 'FORCE_MOVE' in script or 'SET_STEPPER_ENABLE' in script
    )
    assert respond_idx < first_motion_idx
