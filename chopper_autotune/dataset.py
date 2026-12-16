"""On-disk dataset shared by collect and analyze: manifest, measurements and raw captures."""
from __future__ import annotations

import gzip
import io
import json
import os
import sqlite3
from contextlib import closing
from pathlib import Path
from uuid import uuid4

from .tmc import Chopper

RESULTS_HOME = Path('~/printer_data/config/chopper-autotune').expanduser()
RAW_DB = 'raw.sqlite3'
NON_TUNING_MODES = ('find-speed', 'demo', 'resonance-map')


def scan_id(speed: int, iteration: int, direction: int) -> str:
    return 'v%03d_i%d_%s' % (speed, iteration, 'fwd' if direction > 0 else 'rev')


def measurement_id(combo: Chopper, speed: int, iteration: int, direction: int) -> str:
    return '%s_v%d_i%d_%s' % (combo.label(), speed, iteration, 'fwd' if direction > 0 else 'rev')


def valid_magnitude(value) -> bool:
    return type(value) in (float, int) and 0 < value <= 1e9


def load_json(path) -> dict:
    """Best-effort read of a small instrument-state JSON; {} when absent or unreadable."""
    try:
        with open(path) as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return {}


def save_json(path, data: dict, merge: bool = False):
    """Best-effort atomic write of an instrument-state JSON. The KlipperScreen panel may
    read these files at any moment, so write tmp + os.replace — a torn write must never
    leave broken JSON. merge=True folds the new keys over the file's current content
    (per-motor instruments must not erase each other's entries). Failures are swallowed:
    remembering a result is not allowed to kill the run that produced it."""
    path = Path(path)
    try:
        if merge:
            data = {**load_json(path), **data}
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name('.%s.tmp' % path.name)
        tmp.write_text(json.dumps(data))
        os.replace(tmp, path)
    except OSError:
        pass


def written(path: Path) -> float:
    """When a dataset last took data. Resuming a run keeps its original folder name."""
    records = path / 'measurements.jsonl'
    return (records if records.is_file() else path / 'manifest.json').stat().st_mtime


def validation_incomplete(manifest: dict) -> bool:
    """A search that requested repeat measurements records a winner only after they finish.
    Even a grid with VALIDATE=0 needs a completed restore. Older runs may omit both fields."""
    if manifest.get('cleanup_complete') is False:
        return True
    count = manifest.get('validate')
    return type(count) is int and count > 0 and not manifest.get('winner')


def measured_steppers(manifest: dict) -> 'list[str]':
    """The drivers a dataset measured, the ones its winner is for: a rail run's whole rail
    ('steppers'); else its one motor, as every dataset from before rails."""
    return manifest.get('steppers') or [manifest['stepper']]


def recorded_motor_settings(manifest: dict) -> dict:
    """Some older single-motor Tune runs recorded slope_control only for Verify."""
    settings = manifest.get('motor_settings')
    if not isinstance(settings, dict):
        return {}
    source = manifest.get('verification')
    if manifest.get('driver') != '2240' or not isinstance(source, dict):
        return settings
    setup = source.get('setup')
    stepper = manifest.get('stepper')
    if (isinstance(setup, dict) and 'slope_control' in setup and isinstance(stepper, str)
            and isinstance(settings.get(stepper), dict) and 'slope_control' not in settings[stepper]):
        return {**settings, stepper: dict(settings[stepper], slope_control=setup['slope_control'])}
    return settings


class Dataset:
    def __init__(self, root):
        self.root = Path(root)
        self.manifest_path = self.root / 'manifest.json'
        self.records_path = self.root / 'measurements.jsonl'
        self._raw_writer = None
        self._raw_gate = None
        self._raw_errors = []

    @classmethod
    def create(cls, root, manifest: dict) -> 'Dataset':
        ds = cls(root)
        ds.root.mkdir(parents=True, exist_ok=True)
        if not ds.manifest_path.exists():
            if ds.records_path.exists():
                raise SystemExit('measurements.jsonl has no manifest.json. Start a new dataset '
                                 'without DATASET= to avoid mixing runs')
            ds.manifest_path.write_text(json.dumps(manifest, indent=2) + '\n')
        return ds

    @classmethod
    def open(cls, root) -> 'Dataset':
        ds = cls(root)
        if not ds.manifest_path.exists():
            raise SystemExit('%s is not a dataset (no manifest.json)' % root)
        return ds

    def manifest(self) -> dict:
        return json.loads(self.manifest_path.read_text())

    def update_manifest(self, **fields):
        manifest = self.manifest()
        manifest.update(fields)
        self.manifest_path.write_text(json.dumps(manifest, indent=2) + '\n')

    def append(self, record: dict):
        with self.records_path.open('a') as f:
            f.write(json.dumps(record) + '\n')

    def records(self) -> 'list[dict]':
        if not self.records_path.exists():
            return []
        result = []
        with self.records_path.open() as f:
            for line in f:
                if not line.strip():
                    continue
                try:
                    result.append(json.loads(line))
                except ValueError:
                    # a crash mid-append leaves a truncated tail line; dropping that one
                    # measurement beats refusing to resume/analyze the whole dataset
                    print('%s: skipping a corrupt line' % self.records_path)
        return result

    def moves(self) -> 'list[dict]':
        """All successful moves, including a stroke whose return failed."""
        return [record for record in self.records()
                if record.get('kind') == 'move' and record.get('status') == 'ok']

    def ranking_moves(self) -> 'list[dict]':
        """A resumed search fills missing directions up to its current iteration
        count. Later rounds of a past comparison may never be completed. Counting
        just their quieter direction would bias the next choice of finalists."""
        moves = self.moves()
        run = self.manifest()
        iterations, validate = run.get('iterations'), run.get('validate')
        if (run.get('search') not in ('grid', 'descent') or run.get('mode') in NON_TUNING_MODES
                or type(iterations) is not int or iterations < 1
                or type(validate) is not int or validate < 1):
            return moves

        def repeat(move):
            return (move.get('iteration', -1) >= iterations and 'speed' in move
                    and move.get('direction') in (1, -1))

        def key(move, direction):
            return (move['tbl'], move['toff'], move['hstrt'], move['hend'], move.get('tpfd'),
                    move['speed'], move['iteration'], direction)

        seen = {key(move, move['direction']) for move in moves if repeat(move)}
        return [move for move in moves if not repeat(move) or key(move, -move['direction']) in seen]

    def done_ids(self) -> 'set[str]':
        return {r['id'] for r in self.records() if r.get('status') == 'ok'}

    def store_raw_samples(self, measurement_id: str, samples) -> str:
        """Queue the raw capture and return its file and row as raw.sqlite3#<capture_id>.
        Formatting + gzipping ~5k lines between moves added 7-10 minutes to a full
        grid (measured) — the writer thread does it while the next move runs. The
        semaphore bounds how many captures wait in RAM; flush_raw() joins the queue."""
        if self._raw_writer is None:
            from concurrent.futures import ThreadPoolExecutor
            from threading import Semaphore
            self._raw_writer = ThreadPoolExecutor(max_workers=1)
            self._raw_gate = Semaphore(4)

        # A stop can leave a capture without its JSONL record. A failed retry of
        # the same move must never read that earlier capture.
        capture_id = uuid4().hex

        def write():
            try:
                lines = ['#time,accel_x,accel_y,accel_z']
                lines += ['%.6f,%.6f,%.6f,%.6f' % (s[0], s[1], s[2], s[3]) for s in samples]
                # level 1: ~3x faster than the default 9, ~8% larger files
                data = gzip.compress(('\n'.join(lines) + '\n').encode('ascii'), compresslevel=1)
                # Moonraker scans every file under config. Store all captures together,
                # but commit each one so an interruption preserves earlier moves.
                with closing(sqlite3.connect(self.root / RAW_DB)) as db:
                    db.execute('CREATE TABLE IF NOT EXISTS captures '
                               '(id TEXT PRIMARY KEY, csv_gz BLOB NOT NULL)')
                    db.execute('INSERT INTO captures (id, csv_gz) VALUES (?, ?)', (capture_id, data))
                    db.commit()
            except (OSError, sqlite3.Error) as e:
                self._raw_errors.append('%s: %s' % (measurement_id, e))
            finally:
                self._raw_gate.release()

        self._raw_gate.acquire()
        self._raw_writer.submit(write)
        return RAW_DB + '#' + capture_id

    def flush_raw(self):
        """Wait for every queued raw write; call at the end of a run (and before reading
        raw back) so a SystemExit path still lands the captures the records reference."""
        if self._raw_writer is not None:
            self._raw_writer.shutdown(wait=True)
            self._raw_writer = None
        for failure in self._raw_errors:
            print('Warning: raw capture not stored (%s)' % failure)
        self._raw_errors = []

    def open_raw(self, record: dict):
        self.flush_raw()
        filename, _, capture_id = record['raw'].partition('#')
        path = self.root / filename
        try:
            # A resumed run can have both old CSV files and new captures in SQLite.
            if filename != RAW_DB:
                return gzip.open(path, 'rt')
            with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)) as db:
                # The first SQLite builds keyed captures by move ID.
                row = db.execute('SELECT csv_gz FROM captures WHERE id = ?',
                                 (capture_id or record['id'],)).fetchone()
            if row is None:
                raise OSError('no capture for %s' % record['id'])
        except (OSError, sqlite3.Error) as error:
            raise SystemExit('cannot read %s (%s). Restore the file or run CHOPPER_ANALYZE '
                             'without RECOMPUTE=1' % (path, error)) from error
        return gzip.open(io.BytesIO(row[0]), 'rt')
