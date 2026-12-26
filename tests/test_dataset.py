import gzip
import sqlite3
from contextlib import closing
from functools import partial

import pytest

from chopper_autotune.analyze import aggregate
from chopper_autotune.dataset import Dataset


def test_roundtrip_and_resume(tmp_path):
    root = tmp_path / 'ds'
    ds = Dataset.create(root, {'driver': '2209'})
    ds.append({'id': 'a', 'status': 'ok'})
    ds.append({'id': 'b', 'status': 'failed'})

    reopened = Dataset.open(root)
    assert reopened.manifest() == {'driver': '2209'}
    assert len(reopened.records()) == 2
    assert reopened.done_ids() == {'a'}

    Dataset.create(root, {'driver': 'other'})
    assert Dataset.open(root).manifest() == {'driver': '2209'}


def test_open_missing_dataset(tmp_path):
    with pytest.raises(SystemExit):
        Dataset.open(tmp_path / 'nope')


def test_records_skip_corrupt_tail_line(tmp_path, capsys):
    ds = Dataset.create(tmp_path / 'ds', {})
    ds.append({'id': 'a', 'status': 'ok'})
    with ds.records_path.open('a') as f:
        f.write('{"id": "b", "status"')          # power loss mid-append
    assert [r['id'] for r in ds.records()] == ['a']
    assert ds.done_ids() == {'a'}
    assert 'corrupt line' in capsys.readouterr().out


@pytest.mark.parametrize('tail, expected', [
    (b'{"id": "b", "status"', ['a', 'c', 'd']),
    (b'{"id": "b", "status": "ok"}', ['a', 'b', 'c', 'd']),
])
def test_a_resume_keeps_the_first_move_after_an_unterminated_line(tmp_path, tail, expected):
    ds = Dataset.create(tmp_path, {})
    ds.append({'id': 'a', 'status': 'ok'})
    with ds.records_path.open('ab') as f:
        f.write(tail)
    resumed = Dataset.open(tmp_path)
    resumed.append({'id': 'c', 'status': 'ok'})
    resumed.append({'id': 'd', 'status': 'ok'})
    assert resumed.records_path.read_bytes().splitlines()[1] == tail
    assert [r['id'] for r in Dataset.open(tmp_path).records()] == expected


def test_update_manifest_merges(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {'driver': '2209'})
    ds.update_manifest(winner={'tbl': 2, 'toff': 1, 'hstrt': 4, 'hend': 14})
    assert Dataset.open(ds.root).manifest() == {
        'driver': '2209', 'winner': {'tbl': 2, 'toff': 1, 'hstrt': 4, 'hend': 14}}


def test_raw_storage_roundtrip(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {})

    rel = ds.store_raw_samples('m1', [[0.1, 1, 2, 3], [0.2, 4, 5, 6]])
    record = {'id': 'm1', 'raw': rel}
    with ds.open_raw(record) as f:
        lines = f.read().splitlines()
    assert lines[0] == '#time,accel_x,accel_y,accel_z'
    assert lines[1] == '0.100000,1.000000,2.000000,3.000000'
    assert len(lines) == 3


def test_save_json_merges_and_survives_garbage(tmp_path):
    from chopper_autotune.dataset import load_json, save_json
    path = tmp_path / 'state.json'
    save_json(path, {'A': 1})
    save_json(path, {'B': 2}, merge=True)
    assert load_json(path) == {'A': 1, 'B': 2}
    save_json(path, {'C': 3})                       # no merge: replaces
    assert load_json(path) == {'C': 3}
    path.write_text('{torn')                        # a torn file reads as empty, not a crash
    assert load_json(path) == {}
    save_json(path, {'D': 4}, merge=True)           # and merge over garbage still works
    assert load_json(path) == {'D': 4}
    assert not list(tmp_path.glob('.*.tmp'))        # atomic write leaves no droppings


def test_raw_captures_share_one_file_even_after_resume(tmp_path):
    root = tmp_path / 'ds'
    for moves in (range(6), range(6, 12)):
        ds = Dataset.create(root, {})
        for i in moves:
            mid = 'move_%d' % i
            raw = ds.store_raw_samples(mid, [[0.1, i, 2, 3]])
            ds.append({'id': mid, 'raw': raw})
        ds.flush_raw()

    reopened = Dataset.open(root)
    assert {path for path in root.rglob('*') if path.is_file()} == {
        reopened.manifest_path, reopened.records_path, root / 'raw.sqlite3'}
    records = reopened.records()
    assert len(records) == 12
    for i, record in enumerate(records):
        with reopened.open_raw(record) as capture:
            assert capture.readlines()[1] == '0.100000,%d.000000,2.000000,3.000000\n' % i


def test_recompute_reads_old_and_new_captures_in_one_run(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {})
    move = dict(kind='move', status='ok', tbl=1, toff=2, hstrt=2, hend=3, score={})
    (ds.root / 'raw').mkdir()
    with gzip.open(ds.root / 'raw/old.csv.gz', 'wt') as capture:
        capture.write('#time,accel_x,accel_y,accel_z\n')
        for i in range(16):
            capture.write('%d,%d,0,0\n' % (i, (-1) ** i))
    ds.append(dict(move, id='old', raw='raw/old.csv.gz'))

    resumed = Dataset.create(ds.root, {})
    raw = resumed.store_raw_samples('new', [[i, 3 * (-1) ** i, 0, 0] for i in range(16)])
    resumed.append(dict(move, id='new', raw=raw))
    resumed.flush_raw()
    result, = aggregate(Dataset.open(ds.root), recompute=True, trim_fraction=0)
    assert result['n'] == 2
    assert result['magnitude'] == 2


def test_recompute_retrims_the_cruise_only_and_counts_clicks_on_the_whole_move(tmp_path):
    ds = Dataset.create(tmp_path, {'trim': 0.1, 'capture': 'stream', 'measure_time': 1.0})
    # 0.5 to 1.5 s is the cruise. The click at 0.01 s is outside every steady window.
    samples = [[i / 1000, (-1) ** i * (100 if 800 <= i < 1200 else 300), 0, 0]
               for i in range(2000)]
    samples[10][1] = 30000
    raw = ds.store_raw_samples('m1', samples)
    ds.flush_raw()
    ds.append(dict(kind='move', status='ok', id='m1', raw=raw, tbl=1, toff=2, hstrt=2, hend=3,
                   steady=[0.6, 1.4], score={'median_magnitude': 42, 'clicks': 0}))
    original, = aggregate(ds, True, None)
    narrower, = aggregate(ds, True, 0.35)
    assert original['magnitude'] == pytest.approx(300., abs=1.)
    assert narrower['magnitude'] == pytest.approx(100., abs=1.)
    assert original['clicks'] == narrower['clicks'] == 1
    with pytest.raises(SystemExit, match='samples in the steady window'):
        aggregate(ds, True, 0.495)
    ds.manifest_path.write_text('{}')
    assert aggregate(ds, True, None) == [original]
    with pytest.raises(SystemExit, match='original cruise'):
        aggregate(ds, True, 0.35)


def test_analyze_leaves_trim_unspecified_by_default():
    from chopper_autotune.cli import build_parser
    assert build_parser().parse_args(['analyze', '--recompute']).trim is None


@pytest.mark.parametrize('recompute', [False, True])
@pytest.mark.parametrize('bad_return', [
    None,
    dict(status='failed'),
    dict(status='ok', score={'median_magnitude': 1, 'overflows': 1}),
    dict(status='ok', score={'median_magnitude': 0}),
], ids=['missing', 'failed', 'overflow', 'zero'])
def test_only_the_complete_repeat_contributes_to_the_mean_and_clicks(tmp_path, recompute, bad_return):
    from chopper_autotune import tmc
    from chopper_autotune.dataset import measurement_id

    ds = Dataset.create(tmp_path, dict(search='descent', speeds=[60], iterations=2, validate=3))
    combo = tmc.DRIVERS['2209'].default

    def move(iteration, direction, **fields):
        return dict(id=measurement_id(combo, 60, iteration, direction), kind='move', **combo.fields(),
                    speed=60, iteration=iteration, direction=direction, **fields)

    ds.append(move(0, 1, status='ok', score=dict(median_magnitude=1, clicks=3)))
    if bad_return:
        ds.append(move(0, -1, **bad_return))
    for direction in (1, -1):
        row = move(1, direction, status='ok', score=dict(median_magnitude=7, clicks=1))
        row['raw'] = ds.store_raw_samples(row['id'], [[i, 5 * (-1) ** i, 0, 0] for i in range(16)])
        ds.append(row)
    ds.flush_raw()
    result, = aggregate(Dataset.open(tmp_path), recompute=recompute, trim_fraction=0)
    assert (result['n'], result['magnitude'], result['clicks']) == (2, 5 if recompute else 7, 0 if recompute else 2)


@pytest.mark.parametrize('remaining', [{}, {'speed': 60, 'iteration': 0}])
def test_a_search_cannot_reuse_a_move_missing_its_direction(tmp_path, remaining):
    from chopper_autotune import tmc
    from chopper_autotune.dataset import measurement_id

    ds = Dataset.create(tmp_path, dict(search='grid', speeds=[60], iterations=1))
    combo = tmc.DRIVERS['2209'].default
    common = dict(kind='move', status='ok', **combo.fields(), score={'median_magnitude': 42})
    forward = measurement_id(combo, 60, 0, 1)
    ds.append(dict(common, id=forward, speed=60, iteration=0, direction=1))
    ds.append(dict(common, id=measurement_id(combo, 60, 0, -1), **remaining))
    assert ds.done_ids() == {forward}
    assert ds.ranking_moves() == []
    assert set(ds.pending_moves()) == {forward}


def test_resuming_a_labelled_move_without_an_id_reuses_its_coordinates(tmp_path):
    from chopper_autotune import tmc
    from chopper_autotune.dataset import measurement_id

    ds = Dataset.create(tmp_path, dict(search='grid', speeds=[60], iterations=1))
    combo = tmc.DRIVERS['2209'].default
    ds.append(dict(kind='move', status='ok', **combo.fields(), speed=60, iteration=0,
                   direction=1, score={'median_magnitude': 42}))
    expected = measurement_id(combo, 60, 0, 1)
    assert ds.done_ids() == set(ds.pending_moves()) == {expected}
    assert 'id' not in ds.records()[0]


@pytest.mark.parametrize('operation', ['resume', 'analysis'])
def test_two_clean_identical_strokes_make_a_pair_ambiguous(tmp_path, operation):
    from chopper_autotune import tmc
    from chopper_autotune.dataset import measurement_id

    ds = Dataset.create(tmp_path, dict(search='grid', speeds=[60], iterations=1))
    combo = tmc.DRIVERS['2209'].default
    for direction, magnitude in [(1, 200), (-1, 2000), (1, 200)]:
        ds.append(dict(id=measurement_id(combo, 60, 0, direction), kind='move', status='ok',
                       speed=60, direction=direction, iteration=0, **combo.fields(),
                       score={'median_magnitude': magnitude}))
    with pytest.raises(SystemExit, match='duplicate move .*_fwd.*new dataset'):
        if operation == 'resume':
            ds.done_ids()
        else:
            aggregate(ds, False, 0)


@pytest.mark.parametrize('samples, extra, reason', [
    (16, {}, 'invalid magnitude'),
    (16, {'steady': [17, 18]}, 'empty steady window'),
    (2, {}, 'unexpected accelerometer csv shape'),
])
def test_recompute_explains_which_capture_is_unusable(tmp_path, samples, extra, reason):
    ds = Dataset.create(tmp_path, {})
    raw = ds.store_raw_samples('m1', [[i, 0, 0, 0] for i in range(samples)])
    ds.append(dict(kind='move', status='ok', id='m1', raw=raw, tbl=1, toff=2, hstrt=2, hend=3,
                   score={'median_magnitude': 42}, **extra))
    with pytest.raises(SystemExit, match='Cannot recompute m1.*' + reason):
        aggregate(ds, recompute=True, trim_fraction=None)


@pytest.mark.parametrize('raw', ['raw/old.csv.gz', 'raw.sqlite3'])
def test_archived_captures_are_needed_only_for_recompute(tmp_path, raw):
    ds = Dataset.create(tmp_path / 'ds', {})
    ds.append(dict(kind='move', status='ok', id='m1', raw=raw, tbl=1, toff=2, hstrt=2, hend=3,
                   score={'median_magnitude': 42}))
    result, = aggregate(ds, recompute=False, trim_fraction=0)
    assert result['magnitude'] == 42
    with pytest.raises(SystemExit, match='Restore the file or run CHOPPER_ANALYZE without RECOMPUTE=1'):
        aggregate(ds, recompute=True, trim_fraction=0)
    assert not (ds.root / raw).exists()


def test_store_raw_failure_warns_instead_of_killing_the_run(tmp_path, capsys):
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'test'})
    (ds.root / 'raw.sqlite3').mkdir()               # nowhere to write
    ds.store_raw_samples('m1', [[0.1, 1, 2, 3]])
    ds.flush_raw()
    assert 'not stored' in capsys.readouterr().out


def test_failed_retry_cannot_read_the_interrupted_attempt(tmp_path, monkeypatch, capsys):
    ds = Dataset.create(tmp_path / 'ds', {})
    ds.store_raw_samples('m1', [[0, 1, 0, 0]])
    ds.flush_raw()  # stopped before the measurement reached measurements.jsonl

    retry = Dataset.create(ds.root, {})
    with closing(sqlite3.connect(ds.root / 'raw.sqlite3')) as lock:
        lock.execute('BEGIN IMMEDIATE')
        monkeypatch.setattr(sqlite3, 'connect', partial(sqlite3.connect, timeout=0))
        raw = retry.store_raw_samples('m1', [[0, 99, 0, 0]])
        retry.append({'id': 'm1', 'raw': raw})
        retry.flush_raw()
    assert 'database is locked' in capsys.readouterr().out

    reopened = Dataset.open(ds.root)
    with pytest.raises(SystemExit, match='no capture for m1'):
        reopened.open_raw(reopened.records()[0])


def test_interrupted_manifest_update_keeps_the_last_complete_plan(tmp_path, monkeypatch):
    import os
    ds = Dataset.create(tmp_path, {'speeds': [10, 20]})

    def interrupt(src, dst):
        raise OSError('disk full')

    monkeypatch.setattr(os, 'replace', interrupt)
    with pytest.raises(OSError, match='disk full'):
        ds.update_manifest(speeds=[10, 20, 30])
    assert ds.manifest() == {'speeds': [10, 20]}
    assert list(tmp_path.iterdir()) == [ds.manifest_path]


def test_writing_state_does_not_overwrite_another_writers_temporary_file(tmp_path):
    from chopper_autotune.dataset import save_json
    pending = tmp_path / '.review.json.tmp'
    pending.write_text('pending')
    save_json(tmp_path / 'review.json', {'motors': 'B'})
    assert pending.read_text() == 'pending'


@pytest.mark.parametrize('scenario', [
    'sqlite_full_in_queue',
    'low_headroom_reserve',
    'free_space_control',
])
def test_raw_queue_commit_failure_after_jsonl_append_preserves_score_analysis_and_refuses_recompute(
        tmp_path, monkeypatch, capsys, scenario):
    from collections import namedtuple
    import shutil
    import threading
    from chopper_autotune import analyze, dataset as dataset_mod, tmc
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import Dataset, measurement_id

    Usage = namedtuple('Usage', 'total used free')
    headroom = getattr(dataset_mod, 'RAW_HEADROOM_BYTES', 8 * 1024 * 1024)
    combos = [tmc.Chopper(2, 3, 5, 0), tmc.Chopper(2, 4, 5, 0), tmc.Chopper(2, 5, 5, 0)]
    root = tmp_path / 'ds'
    ds = Dataset.create(root, {
        'driver': '2209', 'axis': 'x', 'stepper': 'stepper_x',
        'search': 'grid', 'speeds': [60], 'iterations': 1, 'validate': 0,
        'trim': 0.1, 'capture': 'stream', 'measure_time': 1.0, 'raw': True,
        'cleanup_complete': True,
    })

    samples = [[i / 1000, (-1) ** i * 120, 0, 0] for i in range(400)]
    real_connect = sqlite3.connect
    gate_entered = threading.Event()
    release_first = threading.Event()
    connect_calls = []

    class FailingCommitConn:
        def __init__(self, inner):
            self._inner = inner

        def execute(self, *args, **kwargs):
            return self._inner.execute(*args, **kwargs)

        def commit(self):
            raise sqlite3.OperationalError('database or disk is full')

        def close(self):
            self._inner.close()

    def hooked_connect(target, *args, **kwargs):
        if isinstance(target, str) and 'mode=ro' in target:
            return real_connect(target, *args, **kwargs)
        connect_calls.append(str(target))
        gate_entered.set()
        assert release_first.wait(timeout=5.0)
        return FailingCommitConn(real_connect(target, *args, **kwargs))

    free_calls = {'n': 0}

    def fake_usage(_path):
        free_calls['n'] += 1
        free = headroom * 4 if free_calls['n'] <= 2 else headroom // 4
        return Usage(headroom * 8, headroom * 4, free)

    if scenario == 'sqlite_full_in_queue':
        monkeypatch.setattr(sqlite3, 'connect', hooked_connect)
    elif scenario == 'low_headroom_reserve':
        monkeypatch.setattr(shutil, 'disk_usage', fake_usage)

    moves = [(combo, direction, 90 + 10 * idx)
             for idx, combo in enumerate(combos) for direction in (1, -1)]
    for idx, (combo, direction, mag) in enumerate(moves):
        mid = measurement_id(combo, 60, 0, direction)
        raw_ref = ds.store_raw_samples(mid, samples)
        row = {
            'id': mid, 'kind': 'move', 'status': 'ok', 'phase': 'search',
            **combo.fields(), 'speed': 60, 'iteration': 0, 'direction': direction,
            'steady': [0.05, 0.35], 'score': {'median_magnitude': float(mag), 'clicks': 0},
        }
        if raw_ref is not None:
            row['raw'] = raw_ref
        ds.append(row)
        if scenario == 'sqlite_full_in_queue' and idx == 3:
            assert gate_entered.wait(timeout=5.0)
            release_first.set()
            ds.flush_raw()

    if scenario == 'sqlite_full_in_queue':
        release_first.set()
    ds.flush_raw()
    flush_out = capsys.readouterr().out

    # Reopen from disk as a fresh Dataset instance (simulating process restart).
    reopened = Dataset.open(root)

    if scenario == 'free_space_control':
        assert 'not stored' not in flush_out
        assert analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--no-html'])) == 0
        out = capsys.readouterr().out
        assert 'raw captures are incomplete' not in out
        assert analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--recompute', '--no-html'])) == 0
        if hasattr(reopened, 'raw_completeness'):
            assert reopened.raw_completeness() == (True, 6, 6)
        return

    expected_stored = 0 if scenario == 'sqlite_full_in_queue' else 2
    if scenario == 'sqlite_full_in_queue':
        # 4 rows in JSONL carried 'raw', yet none committed and queued siblings stopped immediately.
        assert sum(1 for r in reopened.records() if 'raw' in r) == 4
        assert len(connect_calls) == 1
        assert 'database or disk is full' in flush_out
    else:
        assert 'free disk space below' in flush_out

    assert analyze.run_analyze(
        build_parser().parse_args(['analyze', str(root), '--no-html'])) == 0
    out = capsys.readouterr().out
    assert 'raw captures are incomplete (%d of 6 stored)' % expected_stored in out
    assert 'driver_TOFF: 3' in out
    assert reopened.raw_completeness() == (True, expected_stored, 6)

    with pytest.raises(SystemExit) as exc:
        analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--recompute', '--no-html']))
    msg = str(exc.value)
    assert '--no-raw' not in msg and 'NO_RAW=1' not in msg
    assert 'incomplete' in msg or 'not stored' in msg


@pytest.mark.parametrize('retry_mode', [
    'queued_commit_failed',
    'skipped_after_full',
    'committed_retry_control',
])
def test_same_id_retry_after_restart_does_not_credit_earlier_attempt_raw_capture(
        tmp_path, monkeypatch, capsys, retry_mode):
    from collections import namedtuple
    import shutil
    from chopper_autotune import analyze, tmc
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import Dataset, measurement_id

    Usage = namedtuple('Usage', 'total used free')
    combo = tmc.Chopper(2, 3, 5, 0)
    root = tmp_path / 'retry_ds'
    ds = Dataset.create(root, {
        'driver': '2209', 'axis': 'x', 'stepper': 'stepper_x',
        'search': 'grid', 'speeds': [60], 'iterations': 1, 'validate': 0,
        'trim': 0.1, 'capture': 'stream', 'measure_time': 1.0, 'raw': True,
        'cleanup_complete': True,
    })
    fwd_id = measurement_id(combo, 60, 0, 1)
    rev_id = measurement_id(combo, 60, 0, -1)
    attempt1_samples = [[i / 1000, (-1) ** i * 500, 0, 0] for i in range(400)]
    clean_samples = [[i / 1000, (-1) ** i * 80, 0, 0] for i in range(400)]

    # Attempt 1 of fwd overflowed, but its raw capture committed to raw.sqlite3.
    raw_attempt1 = ds.store_raw_samples(fwd_id, attempt1_samples)
    ds.append({
        'id': fwd_id, 'kind': 'move', 'status': 'ok', 'phase': 'search',
        **combo.fields(), 'speed': 60, 'iteration': 0, 'direction': 1,
        'steady': [0.05, 0.35],
        'score': {'median_magnitude': 500.0, 'clicks': 0, 'overflows': 1},
        'raw': raw_attempt1,
    })
    raw_rev = ds.store_raw_samples(rev_id, clean_samples)
    ds.append({
        'id': rev_id, 'kind': 'move', 'status': 'ok', 'phase': 'search',
        **combo.fields(), 'speed': 60, 'iteration': 0, 'direction': -1,
        'steady': [0.05, 0.35],
        'score': {'median_magnitude': 80.0, 'clicks': 0},
        'raw': raw_rev,
    })
    ds.flush_raw()

    # Resume retries the same fwd_id cleanly.
    resumed = Dataset.open(root)
    real_connect = sqlite3.connect
    if retry_mode == 'queued_commit_failed':
        class FullConn:
            def __init__(self, inner):
                self._inner = inner

            def execute(self, *a, **kw):
                return self._inner.execute(*a, **kw)

            def commit(self):
                raise sqlite3.OperationalError('database or disk is full')

            def close(self):
                self._inner.close()

        def fail_rw_connect(target, *a, **kw):
            if isinstance(target, str) and 'mode=ro' in target:
                return real_connect(target, *a, **kw)
            return FullConn(real_connect(target, *a, **kw))

        monkeypatch.setattr(sqlite3, 'connect', fail_rw_connect)
    elif retry_mode == 'skipped_after_full':
        monkeypatch.setattr(shutil, 'disk_usage', lambda _p: Usage(10**9, 10**9, 0))

    raw_attempt2 = resumed.store_raw_samples(fwd_id, clean_samples)
    retry_row = {
        'id': fwd_id, 'kind': 'move', 'status': 'ok', 'phase': 'search',
        **combo.fields(), 'speed': 60, 'iteration': 0, 'direction': 1,
        'steady': [0.05, 0.35],
        'score': {'median_magnitude': 80.0, 'clicks': 0},
    }
    if raw_attempt2 is not None:
        retry_row['raw'] = raw_attempt2
    resumed.append(retry_row)
    resumed.flush_raw()
    capsys.readouterr()

    after_restart = Dataset.open(root)
    if retry_mode == 'committed_retry_control':
        assert analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--no-html'])) == 0
        out = capsys.readouterr().out
        assert 'raw captures are incomplete' not in out
        assert '80.0' in out and '500.0' not in out
        assert analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--recompute', '--no-html'])) == 0
        recomputed, = aggregate(after_restart, recompute=True, trim_fraction=None)
        assert recomputed['magnitude'] < 150.0
        if hasattr(after_restart, 'raw_completeness'):
            assert after_restart.raw_completeness() == (True, 2, 2)
        return

    # Reopen from disk after restart: raw.sqlite3 has 2 rows (attempt1 + rev),
    # yet the usable fwd attempt2 has NO confirmed raw capture!
    assert analyze.run_analyze(
        build_parser().parse_args(['analyze', str(root), '--no-html'])) == 0
    out = capsys.readouterr().out
    assert 'raw captures are incomplete (1 of 2 stored)' in out
    assert '80.0' in out and '500.0' not in out
    assert after_restart.raw_completeness() == (True, 1, 2)

    with pytest.raises(SystemExit) as exc:
        analyze.run_analyze(
            build_parser().parse_args(['analyze', str(root), '--recompute', '--no-html']))
    msg = str(exc.value)
    assert fwd_id in msg
    assert 'incomplete' in msg or 'not stored' in msg
