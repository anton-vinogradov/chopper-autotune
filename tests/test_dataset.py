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
