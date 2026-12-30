"""On-disk dataset shared by collect and analyze: manifest, measurements and raw captures."""
from __future__ import annotations

from dataclasses import dataclass
import errno
import gzip
import io
import json
import os
import re
import shutil
import stat
import threading
from contextlib import closing
from pathlib import Path
from uuid import uuid4

from .tmc import Chopper

RESULTS_HOME = Path('~/printer_data/config/chopper-autotune').expanduser()
RAW_DB = 'raw.sqlite3'
RAW_HEADROOM_BYTES = 8 * 1024 * 1024
RAW_HEADROOM_INODES = 16
STATE_RESERVE_BYTES = 1 * 1024 * 1024
STATE_RESERVE_INODES = 16
DATASET_BASE_BYTES = 64 * 1024
RECORD_ESTIMATE_BYTES = 512
HTML_REPORT_BYTES = 6 * 1024 * 1024
DATASET_INODES = 8
RAW_CAPTURE_BYTES_PER_SEC = 56 * 1024
RAW_CAPTURE_MIN_BYTES = 32 * 1024
RAW_DB_INODES = 8
NON_TUNING_MODES = ('find-speed', 'demo', 'resonance-map')


@dataclass(frozen=True)
class StorageTarget:
    path: Path
    bytes_needed: int
    inodes_needed: int
    raw_bytes: int = 0
    raw_inodes: int = 0
    raw_explicit: bool = False


def _existing_target(path: Path) -> Path:
    target = Path(path)
    while not target.exists() and target != target.parent:
        target = target.parent
    return target


def default_datasets_dir() -> Path:
    """Standard datasets folder under printer_data when present, else ./datasets."""
    return RESULTS_HOME / 'datasets' if RESULTS_HOME.parent.is_dir() else Path('datasets')


def disk_free_bytes(path: Path) -> 'int | None':
    """O(1) filesystem free-space check via shutil.disk_usage; None when unavailable."""
    try:
        return shutil.disk_usage(_existing_target(path)).free
    except OSError:
        return None


def disk_free_status(path: Path) -> 'tuple[int, int | None] | None':
    """O(1) free bytes and free inodes (None when the filesystem reports no fixed inode cap)
    on `path` or its nearest existing parent directory; None when statvfs fails."""
    target = _existing_target(path)
    try:
        st = os.statvfs(target)
    except OSError:
        return None
    free_bytes = st.f_bavail * st.f_frsize
    free_inodes = st.f_favail if st.f_files > 0 else None
    return free_bytes, free_inodes


def _filesystem_key(path: Path) -> 'tuple[int, int] | None':
    target = _existing_target(path)
    try:
        dev = os.stat(target).st_dev
        fsid = getattr(os.statvfs(target), 'f_fsid', 0)
    except OSError:
        return None
    return dev, fsid


def state_storage_target(home: 'Path | None' = None) -> StorageTarget:
    return StorageTarget(
        path=RESULTS_HOME if home is None else Path(home),
        bytes_needed=STATE_RESERVE_BYTES,
        inodes_needed=STATE_RESERVE_INODES,
    )


def dataset_storage_target(path: Path, *, moves: int, html_report: bool,
                           raw: bool, raw_explicit: bool,
                           measure_time: float = 1.0) -> StorageTarget:
    count = max(1, int(moves))
    mandatory_bytes = DATASET_BASE_BYTES + count * RECORD_ESTIMATE_BYTES
    if html_report:
        mandatory_bytes += HTML_REPORT_BYTES
    raw_bytes = 0
    raw_inodes = 0
    if raw:
        per_capture = max(RAW_CAPTURE_MIN_BYTES,
                          int(RAW_CAPTURE_BYTES_PER_SEC * max(float(measure_time), 0.5)))
        raw_bytes = (count + 1) * per_capture
        raw_inodes = RAW_DB_INODES
    return StorageTarget(
        path=Path(path),
        bytes_needed=mandatory_bytes,
        inodes_needed=DATASET_INODES,
        raw_bytes=raw_bytes,
        raw_inodes=raw_inodes,
        raw_explicit=bool(raw and raw_explicit),
    )


def _format_space_amount(num_bytes: int) -> str:
    if num_bytes >= 1024 * 1024:
        return '%.1f MiB' % (num_bytes / (1024 * 1024))
    return '%d KiB' % max(1, (num_bytes + 1023) // 1024)


def require_storage(targets: 'list[StorageTarget]', *, dry_run: bool = False,
                    prior_motion: bool = False):
    """Verify free bytes and free inodes per target filesystem before motion starts.
    Other host processes can still consume disk space during a run, so mandatory and raw
    writes re-check storage as they proceed."""
    grouped: 'dict[tuple, list[StorageTarget]]' = {}
    for target in targets:
        key = _filesystem_key(target.path)
        group_key = ('fs', key) if key is not None else ('unverified', _existing_target(target.path))
        grouped.setdefault(group_key, []).append(target)

    tail = ('Stopped before the next stage; no settings saved.'
            if prior_motion else 'Nothing moved.')

    for group_key, group in grouped.items():
        probe_path = _existing_target(group[0].path)
        explicit_raw = any(t.raw_explicit for t in group)
        status = None if group_key[0] == 'unverified' else disk_free_status(probe_path)
        if status is None:
            raw_note = (
                ' NO_RAW=0 was requested explicitly and requires verified free storage.'
                if explicit_raw else ''
            )
            message = (
                'Cannot verify free storage on %s.%s '
                'Check permissions and available disk space (df -h and df -i) before running. %s'
                % (probe_path, raw_note, tail)
            )
            if dry_run:
                print('Warning: ' + message)
                continue
            raise SystemExit(message)
        free_bytes, free_inodes = status
        req_bytes = sum(t.bytes_needed for t in group)
        req_inodes = sum(t.inodes_needed for t in group)
        if explicit_raw:
            req_bytes += RAW_HEADROOM_BYTES + sum(t.raw_bytes for t in group if t.raw_explicit)
            req_inodes += RAW_HEADROOM_INODES + sum(t.raw_inodes for t in group if t.raw_explicit)

        deficits = []
        if free_bytes < req_bytes:
            deficits.append('%s available, at least %s needed'
                            % (_format_space_amount(free_bytes), _format_space_amount(req_bytes)))
        if free_inodes is not None and free_inodes < req_inodes:
            deficits.append('%d free inodes, at least %d needed' % (free_inodes, req_inodes))
        if not deficits:
            continue

        raw_note = (
            ' NO_RAW=0 was requested explicitly and is not disabled automatically '
            '(omit NO_RAW=0 or pass NO_RAW=1 if raw samples are not needed).'
            if explicit_raw else ''
        )
        message = (
            'Not enough free storage on %s (%s).%s '
            'Run CHOPPER_CLEAN to preview removing old raw sample archives, or free space '
            'on the host (check df -h and df -i). %s'
            % (probe_path, '; '.join(deficits), raw_note, tail)
        )
        if dry_run:
            print('Warning: ' + message)
        else:
            raise SystemExit(message)


def _require_write_space(path: Path, min_bytes: int, *, need_inode: bool):
    status = disk_free_status(path)
    if status is None:
        return
    free_bytes, free_inodes = status
    if free_bytes < min_bytes or (need_inode and free_inodes is not None and free_inodes < 1):
        err = OSError(errno.ENOSPC, 'No space left on device', str(path))
        err._chopper_disk_write = str(path)
        raise err


def _is_storage_full_error(error: BaseException) -> bool:
    if isinstance(error, OSError) and error.errno in (
            errno.ENOSPC, getattr(errno, 'EDQUOT', -1)):
        return True
    code = getattr(error, 'sqlite_errorcode', None)
    if type(code) is int and (code & 0xff) == 13:  # SQLITE_FULL
        return True
    text = str(error).lower()
    return any(marker in text for marker in (
        'no space left', 'disk quota exceeded', 'database or disk is full', 'disk full'))


def is_disk_write_error(error: BaseException) -> bool:
    return isinstance(error, OSError) and bool(getattr(error, '_chopper_disk_write', None))


def format_disk_write_error(error: OSError, *, raw_hint: bool = False) -> str:
    target = getattr(error, '_chopper_disk_write', None) or str(RESULTS_HOME)
    reason = error.strerror or str(error)
    if _is_storage_full_error(error):
        hint = (' Skip optional raw captures on the next run with NO_RAW=1.'
                if raw_hint else '')
        return ('Disk full while writing %s (%s). Free space on %s (check df -h and df -i, '
                'or run CHOPPER_CLEAN to preview removing old raw archives).%s '
                'No settings saved.' % (target, reason, RESULTS_HOME, hint))
    return ('Cannot write %s (%s). Check disk space and permissions in %s. '
            'No settings saved.' % (target, reason, RESULTS_HOME))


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
    payload = (json.dumps(data, indent=2) + '\n').encode('utf-8')
    try:
        _require_write_space(path, len(payload) + 4096, need_inode=True)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name('.%s.%s.tmp' % (path.name, uuid4().hex))
        handle = tmp.open('xb')
        try:
            with handle as out:
                out.write(payload)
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
    except OSError as error:
        error._chopper_disk_write = str(path)
        raise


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


STANDARD_RUN_RE = re.compile(
    r'([0-9]{8}_[0-9]{6})_(?:(speed|map|demo)_)?([xy])(?:_([2-9]|[1-9][0-9]+))?'
)
GENERIC_RUN_RE = re.compile(
    r'([0-9]{8}_[0-9]{6})_(?:(speed|map|demo)_)?([A-Za-z0-9_.-]+?)(?:_([2-9]|[1-9][0-9]+))?'
)


def standard_run_parts(name: str) -> 'tuple[str, str | None, str, int] | None':
    """Parse `<YYYYMMDD_HHMMSS>_[speed_|map_|demo_]<x|y>[_<n>=2..]` into its parts."""
    match = STANDARD_RUN_RE.fullmatch(name)
    if not match:
        return None
    prefix, mode, axis, suffix = match.groups()
    return prefix, mode, axis, int(suffix or 1)


def generic_run_parts(name: str) -> 'tuple[str, str | None, str, int] | None':
    """Parse `<YYYYMMDD_HHMMSS>_[speed_|map_|demo_]<carriage_slug>[_<n>=2..]` into its parts."""
    if STANDARD_RUN_RE.fullmatch(name):
        return None
    match = GENERIC_RUN_RE.fullmatch(name)
    if not match:
        return None
    prefix, mode, slug, suffix = match.groups()
    return prefix, mode, slug, int(suffix or 1)


def dataset_name_key(name: str) -> 'tuple[str, int]':
    """Order standard same-second suffixes numerically (`_2` < `_10`), custom names by string."""
    parts = standard_run_parts(name)
    if parts is not None:
        prefix, mode, axis, order = parts
        base = '%s_%s_%s' % (prefix, mode, axis) if mode else '%s_%s' % (prefix, axis)
        return base, order
    return name, 0


def validation_incomplete(manifest: dict) -> bool:
    """A search that requested repeat measurements records a winner only after they finish.
    Even a grid with VALIDATE=0 needs a completed restore. Older runs may omit both fields."""
    if manifest.get('cleanup_complete') is False:
        return True
    count = manifest.get('validate')
    return type(count) is int and count > 0 and not manifest.get('winner')


def retired_iteration_set(manifest: 'dict | None') -> 'set[int]':
    raw = manifest.get('retired_iterations') if isinstance(manifest, dict) else None
    if not isinstance(raw, list):
        return set()
    return {i for i in raw if type(i) is int and i >= 0}


def active_iteration_slots(count: int, retired: 'set[int] | frozenset[int]' = frozenset(),
                           start_index: int = 0) -> 'list[int]':
    if count <= 0:
        return []
    if not retired:
        return list(range(start_index, start_index + count))
    slots: 'list[int]' = []
    target = start_index + count
    idx = 0
    while len(slots) < target:
        if idx not in retired:
            slots.append(idx)
        idx += 1
    return slots[start_index:]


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
        self._raw_lock = threading.Lock()
        self._raw_errors = []
        self._raw_stopped = False
        self._raw_abort_queued = False
        self._raw_skipped = 0
        self._raw_attempted = False
        self._mandatory_reserve_bytes = RAW_HEADROOM_BYTES
        self._consecutive_overflows = 0
        self._move_phase = None

    @classmethod
    def create(cls, root, manifest: dict) -> 'Dataset':
        ds = cls(root)
        try:
            ds.root.mkdir(parents=True, exist_ok=True)
        except OSError as error:
            error._chopper_disk_write = str(ds.root)
            raise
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
        if record.get('kind') == 'move' and 'phase' not in record and self._move_phase:
            record = dict(record, phase=self._move_phase)
        payload = (json.dumps(record) + '\n').encode('utf-8')
        try:
            _require_write_space(self.records_path, len(payload),
                                 need_inode=not self.records_path.exists())
            with self.records_path.open('ab+') as f:
                f.seek(0, os.SEEK_END)
                start_pos = f.tell()
                try:
                    # A crash can leave an unfinished line. Keep it separate from the first retry.
                    if not self._appended and start_pos:
                        f.seek(-1, os.SEEK_END)
                        if f.read(1) != b'\n':
                            f.write(b'\n')
                            f.flush()
                            start_pos = f.tell()
                    f.write(payload)
                    f.flush()
                except OSError:
                    try:
                        f.seek(start_pos)
                        f.truncate(start_pos)
                    except OSError:
                        pass
                    raise
        except OSError as error:
            error._chopper_disk_write = str(self.records_path)
            raise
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

    def store_raw_samples(self, measurement_id: str, samples) -> 'str | None':
        """Queue the raw capture and return its file and row as raw.sqlite3#<capture_id>,
        or None once raw storage hits low headroom or disk full.
        Formatting + gzipping ~5k lines between moves added 7-10 minutes to a full
        grid (measured) — the writer thread does it while the next move runs. The
        semaphore bounds how many captures wait in RAM; flush_raw() joins the queue."""
        sqlite3 = raw_storage()
        self._raw_attempted = True
        with self._raw_lock:
            if self._raw_stopped:
                self._raw_skipped += 1
                return None
            reserve = max(RAW_HEADROOM_BYTES, self._mandatory_reserve_bytes)
            free = disk_free_bytes(self.root)
            if free is not None and free < reserve:
                self._raw_stopped = True
                self._raw_errors.append(
                    '%s: free disk space below %d MiB (%d KiB available); '
                    'skipping remaining raw captures'
                    % (measurement_id, reserve // (1024 * 1024), free // 1024)
                )
                return None
            status = disk_free_status(self.root)
            if status is not None and status[1] is not None and status[1] < RAW_HEADROOM_INODES:
                self._raw_stopped = True
                self._raw_errors.append(
                    '%s: free inodes below %d (%d available); '
                    'skipping remaining raw captures'
                    % (measurement_id, RAW_HEADROOM_INODES, status[1])
                )
                return None
            if self._raw_writer is None:
                from concurrent.futures import ThreadPoolExecutor
                from threading import Semaphore
                self._raw_writer = ThreadPoolExecutor(max_workers=1)
                self._raw_gate = Semaphore(4)
            writer = self._raw_writer
            gate = self._raw_gate

        # A stop can leave a capture without its JSONL record. A failed retry of
        # the same move must never read that earlier capture.
        capture_id = uuid4().hex

        def write():
            try:
                with self._raw_lock:
                    if self._raw_abort_queued:
                        self._raw_skipped += 1
                        return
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
                with self._raw_lock:
                    self._raw_errors.append('%s: %s' % (measurement_id, e))
                    if _is_storage_full_error(e):
                        self._raw_stopped = True
                        self._raw_abort_queued = True
            finally:
                gate.release()

        gate.acquire()
        writer.submit(write)
        return RAW_DB + '#' + capture_id

    def flush_raw(self):
        """Wait for every queued raw write; call at the end of a run (and before reading
        raw back) so a SystemExit path still lands the captures the records reference."""
        if self._raw_writer is not None:
            self._raw_writer.shutdown(wait=True)
            self._raw_writer = None
        with self._raw_lock:
            errors, self._raw_errors = self._raw_errors, []
            skipped, self._raw_skipped = self._raw_skipped, 0
        for failure in errors:
            try:
                print('Warning: raw capture not stored (%s)' % failure)
            except OSError:
                pass
        if skipped:
            try:
                print('Warning: %d additional raw capture(s) skipped; '
                      'recorded scores remain usable without RECOMPUTE=1' % skipped)
            except OSError:
                pass

    def confirmed_sqlite_ids(self) -> 'set[str]':
        """Return capture IDs actually committed in raw.sqlite3 without reading blobs."""
        self.flush_raw()
        db_path = self.root / RAW_DB
        try:
            if not stat.S_ISREG(db_path.lstat().st_mode):
                return set()
        except OSError:
            return set()
        try:
            sqlite3 = raw_storage()
        except SystemExit:
            return set()
        try:
            with closing(sqlite3.connect(db_path.resolve().as_uri() + '?mode=ro', uri=True)) as db:
                return {row[0] for row in db.execute('SELECT id FROM captures')
                        if isinstance(row[0], str)}
        except (OSError, sqlite3.Error):
            return set()

    def raw_capture_exists(self, record: dict,
                           sqlite_ids: 'set[str] | None' = None) -> bool:
        raw_ref = record.get('raw')
        if not isinstance(raw_ref, str) or not raw_ref:
            return False
        filename, sep, capture_id = raw_ref.partition('#')
        if not filename:
            return False
        try:
            root = self.root.resolve()
            path = (self.root / filename).resolve()
            if not path.is_relative_to(root) or path == root:
                return False
        except OSError:
            return False
        if filename == RAW_DB:
            key = capture_id if sep else record.get('id')
            if not isinstance(key, str) or not key:
                return False
            if sqlite_ids is None:
                sqlite_ids = self.confirmed_sqlite_ids()
            return key in sqlite_ids
        try:
            st = (self.root / filename).lstat()
            return stat.S_ISREG(st.st_mode) and st.st_size > 0
        except OSError:
            return False

    def raw_completeness(self, manifest: 'dict | None' = None) -> 'tuple[bool, int, int]':
        """Return (raw_expected, confirmed_stored, total_usable) across the dataset."""
        self.flush_raw()
        if isinstance(manifest, dict):
            run = manifest
        elif self.manifest_path.exists():
            try:
                run = self.manifest()
            except SystemExit:
                run = {}
        else:
            run = {}
        rows = self.records()
        try:
            db_is_reg = stat.S_ISREG((self.root / RAW_DB).lstat().st_mode)
        except OSError:
            db_is_reg = False
        raw_expected = bool(
            run.get('raw') is True
            or run.get('raw_incomplete')
            or self._raw_attempted
            or db_is_reg
            or any(isinstance(r.get('raw'), str) and r.get('raw') for r in rows)
        )
        usable_moves = {}
        usable_other = {}
        for idx, row in enumerate(rows):
            if row.get('status') != 'ok':
                continue
            kind = row.get('kind')
            if kind in ('move', 'speed') and not valid_score(row.get('score')):
                continue
            ident = row.get('id')
            key = ('id', ident) if isinstance(ident, str) and ident else ('idx', idx)
            if kind in ('move', 'speed'):
                usable_moves[key] = row
            else:
                usable_other[key] = row
        targets = list(usable_moves.values()) if usable_moves else list(usable_other.values())
        if not raw_expected or not targets:
            return raw_expected, 0, len(targets)
        sqlite_ids = self.confirmed_sqlite_ids()
        stored = sum(1 for row in targets if self.raw_capture_exists(row, sqlite_ids))
        return raw_expected, stored, len(targets)

    def finalize_raw_state(self, warn: bool = False) -> 'tuple[bool, int, int]':
        """Sync raw manifest flags after a run and warn once when optional captures are incomplete."""
        self.flush_raw()
        try:
            run = self.manifest()
        except SystemExit:
            run = {}
        rows = self.records()
        try:
            db_is_reg = stat.S_ISREG((self.root / RAW_DB).lstat().st_mode)
        except OSError:
            db_is_reg = False
        if (run.get('raw') is True and not self._raw_attempted
                and not run.get('raw_incomplete') and not db_is_reg
                and not any(isinstance(r.get('raw'), str) and r.get('raw') for r in rows)):
            try:
                self.update_manifest(raw=False)
                run['raw'] = False
            except OSError:
                pass
        raw_expected, raw_stored, raw_total = self.raw_completeness(run)
        if raw_expected and raw_total > 0 and raw_stored < raw_total:
            try:
                self.update_manifest(raw_incomplete=True)
            except OSError:
                pass
            if warn:
                try:
                    print('Warning: raw captures are incomplete (%d of %d stored); '
                          'recorded scores remain usable without RECOMPUTE=1.'
                          % (raw_stored, raw_total))
                except OSError:
                    pass
        return raw_expected, raw_stored, raw_total

    def open_raw(self, record: dict):
        self.flush_raw()
        filename, sep, capture_id = record['raw'].partition('#')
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
            key = capture_id if sep else record['id']
            if not key:
                raise OSError('no capture for %s; raw captures are incomplete'
                              % record.get('id', 'move'))
            with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True)) as db:
                # The first SQLite builds keyed captures by move ID.
                row = db.execute('SELECT csv_gz FROM captures WHERE id = ?', (key,)).fetchone()
            if row is None:
                raise OSError('no capture for %s; raw captures are incomplete'
                              % record.get('id', key))
        except errors as error:
            raise SystemExit('cannot read %s (%s). Restore the file or run CHOPPER_ANALYZE '
                             'without RECOMPUTE=1' % (path, error)) from error
        return gzip.open(io.BytesIO(row[0]), 'rt')
