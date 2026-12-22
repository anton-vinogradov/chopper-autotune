"""On-disk dataset shared by collect and analyze: manifest, measurements and raw captures."""
from __future__ import annotations

import gzip
import io
import json
import os
from contextlib import closing
from pathlib import Path
from uuid import uuid4

from .tmc import Chopper

RESULTS_HOME = Path('~/printer_data/config/chopper-autotune').expanduser()
RAW_DB = 'raw.sqlite3'
NON_TUNING_MODES = ('find-speed', 'demo', 'resonance-map')


def raw_storage():
    try:
        import sqlite3
    except ImportError as error:
        raise SystemExit('Raw captures require Python with sqlite3. Install SQLite support '
                         'or use RAW=0 for measurement and omit RECOMPUTE=1 for analysis.') from error
    return sqlite3


def scan_id(speed: int, iteration: int, direction: int) -> str:
    return 'v%03d_i%d_%s' % (speed, iteration, 'fwd' if direction > 0 else 'rev')


def measurement_id(combo: Chopper, speed: int, iteration: int, direction: int) -> str:
    return '%s_v%d_i%d_%s' % (combo.label(), speed, iteration, 'fwd' if direction > 0 else 'rev')


def valid_magnitude(value) -> bool:
    return type(value) in (float, int) and 0 < value <= 1e9


def valid_score(score, *, recompute: bool = False) -> bool:
    """Recomputation can supply a missing magnitude, but cannot recover lost samples."""
    if not isinstance(score, dict):
        return False
    overflows = score.get('overflows', 0)
    clicks = score.get('clicks', 0)
    return (type(overflows) is int and overflows == 0 and type(clicks) is int and clicks >= 0
            and (valid_magnitude(score.get('median_magnitude'))
                 or recompute and 'median_magnitude' not in score))


def valid_move(record: dict) -> bool:
    return record.get('status') == 'ok' and valid_score(record.get('score'))


def _valid_coordinates(move: dict, run: dict) -> bool:
    """Unlabelled readings are only usable in archives without a measurement plan."""
    if not any(k in move for k in ('speed', 'iteration', 'direction')):
        return 'speeds' not in run or 'iterations' not in run
    speed, iteration, direction = move.get('speed'), move.get('iteration'), move.get('direction')
    return (type(speed) is int and speed > 0 and type(iteration) is int and iteration >= 0
            and type(direction) is int and direction in (1, -1))


def move_combo(move: dict) -> Chopper:
    return Chopper(move.get('tbl'), move.get('toff'), move.get('hstrt'), move.get('hend'),
                   move.get('tpfd'))


def load_json(path) -> dict:
    """Best-effort read of a small instrument-state JSON; {} when absent or unreadable."""
    try:
        with open(path) as handle:
            data = json.load(handle)
            return data if isinstance(data, dict) else {}
    except (OSError, ValueError, RecursionError):
        return {}


def write_json(path: Path, data: dict):
    """Readers see either complete version. Keep the previous file if writing fails."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name('.%s.%s.tmp' % (path.name, uuid4().hex))
    handle = tmp.open('x')
    try:
        with handle as out:
            json.dump(data, out, indent=2)
            out.write('\n')
            out.flush()
            os.fsync(out.fileno())
        os.replace(tmp, path)
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        tmp.unlink(missing_ok=True)


def save_json(path, data: dict, merge: bool = False):
    """Best-effort state for the panel. Callers authorizing a write check the stored result."""
    path = Path(path)
    try:
        if merge:
            data = {**load_json(path), **data}
        write_json(path, data)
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
        self._appended = False
        self._raw_writer = None
        self._raw_gate = None
        self._raw_errors = []
        self._consecutive_overflows = 0

    @classmethod
    def create(cls, root, manifest: dict) -> 'Dataset':
        ds = cls(root)
        ds.root.mkdir(parents=True, exist_ok=True)
        if not ds.manifest_path.exists():
            if ds.records_path.exists():
                raise SystemExit('measurements.jsonl has no manifest.json. Start a new dataset '
                                 'without DATASET= to avoid mixing runs')
            write_json(ds.manifest_path, manifest)
        return ds

    @classmethod
    def open(cls, root) -> 'Dataset':
        ds = cls(root)
        if not ds.manifest_path.exists():
            raise SystemExit('%s is not a dataset (no manifest.json)' % root)
        return ds

    def manifest(self) -> dict:
        # A newer unreadable run may be for this motor. Never fall back to a
        # previous winner just because we cannot tell which motor was measured.
        try:
            manifest = json.loads(self.manifest_path.read_text())
            if isinstance(manifest, dict):
                return manifest
        except (OSError, ValueError, RecursionError):
            pass
        raise SystemExit('Cannot read %s. Check the dataset or repeat the run. '
                         'To inspect a different run, use CHOPPER_ANALYZE DATASET=…'
                         % self.manifest_path)

    def search_manifest(self) -> dict | None:
        manifest = self.manifest()
        if manifest.get('mode') in NON_TUNING_MODES:
            return None
        if manifest.get('axis') not in ('x', 'y') or 'search' not in manifest:
            raise SystemExit('Cannot identify the tuning run in %s. Check the dataset.'
                             % self.manifest_path)
        return manifest

    def update_manifest(self, **fields):
        manifest = self.manifest()
        manifest.update(fields)
        write_json(self.manifest_path, manifest)

    def drop_manifest(self, *keys: str):
        manifest = self.manifest()
        if any(key in manifest for key in keys):
            for key in keys:
                manifest.pop(key, None)
            write_json(self.manifest_path, manifest)

    def append(self, record: dict):
        with self.records_path.open('ab+') as f:
            # A crash can leave an unfinished line. Keep it separate from the first retry.
            if not self._appended and f.tell():
                f.seek(-1, os.SEEK_END)
                if f.read(1) != b'\n':
                    f.write(b'\n')
            f.write((json.dumps(record) + '\n').encode())
        self._appended = True

    def records(self) -> 'list[dict]':
        if not self.records_path.exists():
            return []
        result = []
        with self.records_path.open('rb') as f:
            for raw in f:
                if not raw.strip():
                    continue
                try:
                    row = json.loads(raw.decode('utf-8'))
                    if not isinstance(row, dict):
                        raise ValueError('expected JSON object')
                    result.append(row)
                except ValueError:
                    # a crash mid-append leaves a truncated tail line; dropping that one
                    # measurement beats refusing to resume/analyze the whole dataset
                    print('%s: skipping a corrupt line' % self.records_path)
        return result

    def moves(self) -> 'list[dict]':
        """All successful moves, including a stroke whose return failed."""
        return [record for record in self.records()
                if record.get('kind') == 'move' and record.get('status') == 'ok']

    def _usable_records(self, recompute: bool = False) -> 'tuple[list[dict], set[tuple]]':
        run = self.manifest()
        tuning = run.get('mode') not in NON_TUNING_MODES
        usable, seen = [], set()
        for row in self.records():
            if row.get('status') != 'ok':
                continue
            kind = row.get('kind')
            if kind in ('move', 'speed') and not valid_score(row.get('score'), recompute=recompute):
                continue
            if tuning and kind == 'move':
                if not _valid_coordinates(row, run):
                    continue
                if 'direction' in row:
                    combo = move_combo(row)
                    if any(type(n) is not int for n in combo.fields().values()):
                        continue
                    key = combo, row['speed'], row['iteration'], row['direction']
                    expected = measurement_id(*key)
                    if row.setdefault('id', expected) != expected:
                        raise SystemExit('Move ID does not match the recorded settings for %s. '
                                         'Start a new dataset without DATASET=.' % row['id'])
                    if key in seen:
                        raise SystemExit('duplicate move %s. Start a new dataset without DATASET=.'
                                         % (row.get('id', key),))
                    seen.add(key)
            usable.append(row)
        return usable, seen

    def _split_moves(self, recompute: bool) -> 'tuple[list[dict], dict[str, dict]]':
        records, seen = self._usable_records(recompute)
        ranked, pending = [], {}
        for move in records:
            if move.get('kind') != 'move':
                continue
            if (not seen or 'direction' not in move or
                    (move_combo(move), move['speed'], move['iteration'], -move['direction']) in seen):
                ranked.append(move)
            elif 'id' in move:
                pending[move['id']] = move
        return ranked, pending

    def ranking_moves(self, *, recompute: bool = False) -> 'list[dict]':
        """Counting only the quieter direction would bias the choice of finalists."""
        return self._split_moves(recompute)[0]

    def pending_moves(self) -> 'dict[str, dict]':
        """A resume only needs the other direction to finish these pairs."""
        return self._split_moves(False)[1]

    def done_ids(self) -> 'set[str]':
        usable, _ = self._usable_records()
        return {row['id'] for row in usable if 'id' in row}

    def store_raw_samples(self, measurement_id: str, samples) -> str:
        """Queue the raw capture and return its file and row as raw.sqlite3#<capture_id>.
        Formatting + gzipping ~5k lines between moves added 7-10 minutes to a full
        grid (measured) — the writer thread does it while the next move runs. The
        semaphore bounds how many captures wait in RAM; flush_raw() joins the queue."""
        sqlite3 = raw_storage()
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
        errors, self._raw_errors = self._raw_errors, []
        for failure in errors:
            try:
                print('Warning: raw capture not stored (%s)' % failure)
            except OSError:
                pass

    def open_raw(self, record: dict):
        self.flush_raw()
        filename, _, capture_id = record['raw'].partition('#')
        root = self.root.resolve()
        path = (self.root / filename).resolve()
        # A resumed run can have both old CSV files and new captures in SQLite.
        errors = (OSError,)
        try:
            if not filename or not path.is_relative_to(root) or path == root:
                raise OSError('raw path escapes dataset directory')
            if filename != RAW_DB:
                return gzip.open(path, 'rt')
            sqlite3 = raw_storage()
            errors = (OSError, sqlite3.Error)
            with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)) as db:
                # The first SQLite builds keyed captures by move ID.
                row = db.execute('SELECT csv_gz FROM captures WHERE id = ?',
                                 (capture_id or record['id'],)).fetchone()
            if row is None:
                raise OSError('no capture for %s' % record['id'])
        except errors as error:
            raise SystemExit('cannot read %s (%s). Restore the file or run CHOPPER_ANALYZE '
                             'without RECOMPUTE=1' % (path, error)) from error
        return gzip.open(io.BytesIO(row[0]), 'rt')
