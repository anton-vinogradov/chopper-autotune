"""Preview and delete old raw sample archives in standard datasets/ without touching scores."""
from __future__ import annotations

from contextlib import closing, contextmanager
import errno
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import stat
import zlib

from . import analyze, dataset, jobs, parameters, review, tmc


PREVIEW_FILE = 'clean-preview.json'
PREVIEW_VERSION = 2
PRESERVED_DATASET_FILES = frozenset({'manifest.json', 'measurements.jsonl', 'report.html'})
RAW_SQLITE_SIDECARS = frozenset({
    dataset.RAW_DB + '-journal',
    dataset.RAW_DB + '-wal',
    dataset.RAW_DB + '-shm',
})
RAW_SQLITE_FILES = frozenset({dataset.RAW_DB}) | RAW_SQLITE_SIDECARS
MANIFEST_MAX_BYTES = 128 * 1024
MEASUREMENT_MAX_BYTES = 64 * 1024 * 1024
PREVIEW_MAX_BYTES = 512 * 1024
ACCEL_CSV_HEADER = b'#time,accel_x,accel_y,accel_z\n'
SCAN_RAW_NAME_RE = re.compile(r'^v[0-9]{3,}_i[0-9]+_(?:fwd|rev)\.csv\.gz$')
MOVE_RAW_NAME_RE = re.compile(
    r'^tbl([0-9]+)_toff([0-9]+)_hstrt([0-9]+)_hend([0-9]+)(?:_tpfd([0-9]+))?'
    r'_v[0-9]+_i[0-9]+_(?:fwd|rev)\.csv\.gz$'
)


def _format_bytes(num_bytes: int) -> str:
    if num_bytes >= 1024 * 1024:
        return '%.1f MiB (%d bytes)' % (num_bytes / (1024 * 1024), num_bytes)
    if num_bytes >= 1024:
        return '%.1f KiB (%d bytes)' % (num_bytes / 1024, num_bytes)
    return '%d bytes' % num_bytes


def _manual_ssh_advice(home: Path, sample_candidates: 'list[str] | None' = None) -> str:
    datasets_dir = home / 'datasets'
    quoted_home = shlex.quote(str(home))
    quoted_datasets = shlex.quote(str(datasets_dir))
    lines = [
        'Automatic cleanup is disabled because %s has 0 free bytes or 0 free inodes '
        'and cannot record or verify the confirmation state.' % quoted_home,
        'Over SSH, inspect raw sample archives from oldest to newest:',
        '  ls -lhtr %s/*/raw.sqlite3' % quoted_datasets,
    ]
    if sample_candidates:
        oldest = datasets_dir / sample_candidates[0]
        lines.append(
            'Remove one older raw archive to free space and an inode '
            '(keep manifest.json, measurements.jsonl, report.html and your latest runs):'
        )
        lines.append('  rm -- %s' % shlex.quote(str(oldest)))
    else:
        lines.append(
            'Remove one older raw.sqlite3 (keep manifest.json, measurements.jsonl, '
            'report.html and the latest motor A/B runs), for example:'
        )
        lines.append('  rm -- %s/<older_run>/raw.sqlite3' % quoted_datasets)
    lines.append(
        'Note: removing raw.sqlite3 permanently disables CHOPPER_ANALYZE RECOMPUTE=1 for that run.'
    )
    lines.append('Once a few MiB and inodes are free, run CHOPPER_CLEAN again. Nothing deleted.')
    return '\n'.join(lines)


@contextmanager
def _lock_results_home(home: Path, *, write_marker: bool):
    """Acquire LOCK_EX on RESULTS_HOME without following symlinks or requiring free disk space."""
    try:
        st = os.lstat(home)
    except FileNotFoundError:
        yield None
        return
    except OSError as exc:
        if dataset._is_storage_full_error(exc):
            raise SystemExit(_manual_ssh_advice(home)) from None
        raise SystemExit('Cannot inspect %s (%s). Nothing deleted.'
                         % (home, exc.strerror or exc)) from None
    if not stat.S_ISDIR(st.st_mode):
        raise SystemExit('Refusing to clean: %s is a symbolic link or not a directory. '
                         'Nothing deleted.' % home)
    flags = os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0)
    try:
        home_fd = os.open(home, flags)
    except OSError as exc:
        if exc.errno == errno.ELOOP:
            raise SystemExit('Refusing to clean: %s is a symbolic link. Nothing deleted.'
                             % home) from None
        if dataset._is_storage_full_error(exc):
            raise SystemExit(_manual_ssh_advice(home)) from None
        raise SystemExit('Cannot open %s (%s). Nothing deleted.'
                         % (home, exc.strerror or exc)) from None
    wrote_marker = False
    try:
        opened = os.fstat(home_fd)
        if not stat.S_ISDIR(opened.st_mode) or (opened.st_dev, opened.st_ino) != (st.st_dev, st.st_ino):
            raise SystemExit('Refusing to clean: %s changed while opening. Nothing deleted.' % home)
        try:
            fcntl.flock(home_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            if exc.errno in (errno.EACCES, errno.EAGAIN):
                owner = _read_owner_hint(home_fd)
                suffix = ' (%s)' % owner if owner in jobs.KNOWN_OWNERS else ''
                raise SystemExit(
                    'Another chopper command is running%s. Wait for it to finish before '
                    'running CHOPPER_CLEAN. Nothing deleted.' % suffix
                ) from None
            if dataset._is_storage_full_error(exc):
                raise SystemExit(_manual_ssh_advice(home)) from None
            raise SystemExit('Cannot lock %s (%s). Nothing deleted.'
                             % (home, exc.strerror or exc)) from None
        if write_marker:
            wrote_marker = _try_write_running_marker(home_fd)
        yield home_fd
    finally:
        if wrote_marker:
            try:
                os.unlink('.running', dir_fd=home_fd)
            except OSError:
                pass
        os.close(home_fd)


def _read_owner_hint(home_fd: int) -> str:
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0)
    try:
        fd = os.open('.running', flags, dir_fd=home_fd)
    except OSError:
        return ''
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            return ''
        return os.read(fd, 32).decode('utf-8', 'ignore').strip()
    except OSError:
        return ''
    finally:
        os.close(fd)


def _try_write_running_marker(home_fd: int) -> bool:
    try:
        os.unlink('.running', dir_fd=home_fd)
    except FileNotFoundError:
        pass
    except OSError:
        return False
    flags = os.O_WRONLY | os.O_CREAT | os.O_EXCL | getattr(os, 'O_NOFOLLOW', 0)
    try:
        fd = os.open('.running', flags, 0o600, dir_fd=home_fd)
    except OSError:
        return False
    try:
        os.write(fd, b'clean')
        return True
    except OSError:
        try:
            os.unlink('.running', dir_fd=home_fd)
        except OSError:
            pass
        return False
    finally:
        os.close(fd)


def _read_bounded_json(dir_fd: int, name: str, limit: int) -> 'tuple[str, dict | None]':
    """Return ('missing'|'invalid'|'ok', parsed_dict) without following symlinks."""
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0)
    try:
        fd = os.open(name, flags, dir_fd=dir_fd)
    except FileNotFoundError:
        return 'missing', None
    except OSError:
        return 'invalid', None
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_size > limit:
            return 'invalid', None
        with os.fdopen(fd, 'rb') as handle:
            fd = -1
            raw = handle.read(limit + 1)
        if len(raw) > limit:
            return 'invalid', None
        parsed = json.loads(raw.decode('utf-8'))
        return ('ok', parsed) if isinstance(parsed, dict) else ('invalid', None)
    except (OSError, UnicodeDecodeError, ValueError, RecursionError):
        return 'invalid', None
    finally:
        if fd >= 0:
            os.close(fd)


def _is_chopper_manifest(manifest: dict) -> bool:
    axis = manifest.get('axis')
    driver = manifest.get('driver')
    if axis not in ('x', 'y') or not isinstance(driver, str) or driver not in tmc.DRIVERS:
        return False
    is_generic = analyze._is_generic_manifest(manifest)
    if is_generic:
        group_key = manifest.get('group_key')
        carriage = manifest.get('carriage')
        stepper = manifest.get('stepper')
        steppers = manifest.get('steppers')
        kin = manifest.get('kinematics')
        if ((kin != 'generic_cartesian' and not (kin is None and manifest.get('mode') == 'demo'))
                or manifest.get('motion') != 'generic_carriage'
                or not isinstance(group_key, str)
                or not group_key.startswith(('carriage:', 'dual_carriage:'))
                or not isinstance(carriage, str) or not carriage.strip()
                or any(ch.isspace() for ch in carriage)
                or not isinstance(stepper, str) or not stepper.startswith('stepper ')
                or not isinstance(steppers, list) or not steppers
                or steppers[0] != stepper
                or not all(isinstance(s, str) and s.startswith('stepper ') for s in steppers)):
            return False
    else:
        if manifest.get('stepper') != 'stepper_' + axis:
            return False
        steppers = manifest.get('steppers')
        if steppers is not None:
            pattern = r'stepper_%s(?:[1-9][0-9]?)?' % axis
            if (not isinstance(steppers, list) or not steppers
                    or steppers[0] != 'stepper_' + axis
                    or not all(isinstance(s, str) and re.fullmatch(pattern, s) for s in steppers)):
                return False
    mode = manifest.get('mode')
    if mode is None:
        if manifest.get('search') not in ('grid', 'descent'):
            return False
        speeds = manifest.get('speeds')
        if speeds is not None and (
                not isinstance(speeds, list) or not speeds
                or not all(type(s) is int and 0 < s <= 10_000 for s in speeds)):
            return False
        iters = manifest.get('iterations')
        if iters is not None and (type(iters) is not int or iters <= 0):
            return False
        return any(k in manifest for k in (
            'speeds', 'motor_settings', 'baseline_registers', 'winner'))
    if mode in ('find-speed', 'resonance-map'):
        speeds = manifest.get('speeds')
        iters = manifest.get('iterations')
        return (isinstance(speeds, list) and bool(speeds)
                and all(type(s) is int and 0 < s <= 10_000 for s in speeds)
                and type(iters) is int and iters > 0)
    if mode == 'demo':
        speed = manifest.get('speed')
        return (type(speed) is int and 0 < speed <= 10_000
                and isinstance(manifest.get('default'), str))
    return False


def _written_mtime_ns(run_fd: int, child_names: 'set[str]') -> int:
    target = 'measurements.jsonl' if 'measurements.jsonl' in child_names else 'manifest.json'
    st = os.stat(target, dir_fd=run_fd, follow_symlinks=False)
    if not stat.S_ISREG(st.st_mode):
        raise ValueError('non-regular ' + target)
    return st.st_mtime_ns


def _has_tuning_moves(ds: dataset.Dataset, manifest: dict) -> bool:
    if manifest.get('winner'):
        return True
    include_failures = dataset.validation_incomplete(manifest)
    try:
        records = ds.records()
    except OSError:
        return True
    return any(r.get('kind') == 'move' and (r.get('status') == 'ok' or include_failures)
               for r in records)


def _offline_save_info(run_path: Path, manifest: dict) -> 'dict | None':
    """Return offline Save metadata when `manifest` satisfies all offline CHOPPER_SAVE /
    CHOPPER_ANALYZE SAVE=1 invariants (including fixed_tpfd_refusal), else None."""
    if manifest.get('mode') in dataset.NON_TUNING_MODES:
        return None
    if manifest.get('axis') not in ('x', 'y') or manifest.get('search') not in ('grid', 'descent'):
        return None
    if dataset.validation_incomplete(manifest):
        return None
    if manifest.get('tune_comparison') is not None and not review.compared(manifest):
        return None
    driver_name = manifest.get('driver')
    driver = tmc.DRIVERS.get(driver_name) if isinstance(driver_name, str) else None
    if driver is None:
        return None
    steppers = dataset.measured_steppers(manifest)
    syn_settings = {s: {} for s in steppers}
    for s in steppers:
        syn_settings['tmc%s %s' % (driver_name, s)] = {}

    ds = dataset.Dataset(run_path)
    hearing = tmc.Hearing.of(None, manifest)
    saved = manifest.get('winner')
    chosen = None
    has_winner = False
    if saved is not None:
        if not isinstance(saved, dict):
            return None
        try:
            cand = tmc.Chopper(saved['tbl'], saved['toff'], saved['hstrt'], saved['hend'],
                               saved.get('tpfd'))
        except (KeyError, TypeError):
            return None
        if tmc.validate(cand, driver) is None:
            try:
                analyze.require_winner_data(ds, manifest)
            except SystemExit:
                return None
            if not hearing.skips(cand, driver):
                chosen = cand
                has_winner = True
    if chosen is None:
        try:
            space = tmc.Space.recorded(manifest)
            aggregates = analyze.aggregate(ds, False, manifest.get('trim') or 0.1)
            ranked = analyze.rank(aggregates, driver, hearing, space)
        except (KeyError, TypeError, ValueError, SystemExit):
            return None
        if not ranked:
            return None
        chosen = ranked[0]['chopper']
        has_winner = bool(saved)

    is_generic = analyze._is_generic_manifest(manifest)
    if is_generic:
        if tmc.validate(chosen, driver) is not None or manifest.get('autotune'):
            return None
        group_sig: 'tuple' = (
            manifest.get('group_key'),
            tuple(manifest.get('tmc_sections') or ()),
            tuple(steppers),
        )
    else:
        if analyze.save_refusal(syn_settings, driver_name, *steppers,
                                fields=chosen.fields(),
                                autotune=manifest.get('autotune')) is not None:
            return None
        group_sig = tuple(steppers)
    if driver.has_tpfd:
        if analyze.fixed_tpfd_refusal(manifest, chosen.fields(), ds=ds) is not None:
            return None
        if chosen.tpfd is None:
            confirmed = manifest.get('confirmed_rail_tpfd') or {}
            tpfd_sig: 'tuple | None' = ('fixed', tuple((s, confirmed.get(s)) for s in steppers))
        else:
            tpfd_sig = ('swept',)
    else:
        tpfd_sig = None
    return {
        'has_winner': has_winner,
        'compat_key': (driver_name, group_sig, tpfd_sig),
    }


def _is_gzip_accel_header(prefix: bytes) -> bool:
    if len(prefix) < 20 or prefix[:2] != b'\x1f\x8b':
        return False
    try:
        head = zlib.decompressobj(16 + zlib.MAX_WBITS).decompress(prefix, len(ACCEL_CSV_HEADER))
    except zlib.error:
        return False
    return head == ACCEL_CSV_HEADER


def _hash_open_regular_fd(fd: int) -> 'tuple[os.stat_result, bytes, str]':
    info = os.fstat(fd)
    if not stat.S_ISREG(info.st_mode):
        raise ValueError('not a regular file')
    hasher = hashlib.sha256()
    first_chunk = b''
    total = 0
    while True:
        chunk = os.read(fd, 65536)
        if not chunk:
            break
        if not first_chunk:
            first_chunk = chunk[:512]
        hasher.update(chunk)
        total += len(chunk)
    if total != info.st_size:
        raise ValueError('file size changed while hashing')
    return info, first_chunk, hasher.hexdigest()


def _read_linked_legacy_raw_names(run_path: Path, run_fd: int) -> 'set[str]':
    """Verify measurements.jsonl belongs to Chopper and collect linked pre-#181 raw/*.csv.gz names."""
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0)
    try:
        fd = os.open('measurements.jsonl', flags, dir_fd=run_fd)
    except FileNotFoundError:
        return set()
    except OSError as exc:
        raise SystemExit(
            'Refusing to clean: cannot read %s (%s). Nothing deleted.'
            % (run_path / 'measurements.jsonl', exc.strerror or exc)
        ) from None
    linked: 'set[str]' = set()
    try:
        info = os.fstat(fd)
        if not stat.S_ISREG(info.st_mode) or info.st_size > MEASUREMENT_MAX_BYTES:
            raise SystemExit(
                'Refusing to clean: invalid or oversized %s. Nothing deleted.'
                % (run_path / 'measurements.jsonl')
            )
        with os.fdopen(fd, 'rb') as stream:
            fd = -1
            raw_lines = stream.read(MEASUREMENT_MAX_BYTES + 1)
        if len(raw_lines) > MEASUREMENT_MAX_BYTES:
            raise SystemExit(
                'Refusing to clean: %s grew while reading. Nothing deleted.'
                % (run_path / 'measurements.jsonl')
            )
        lines = raw_lines.splitlines(keepends=True)
        for idx, line in enumerate(lines):
            stripped = line.strip()
            if not stripped:
                continue
            is_last_unterminated = (idx == len(lines) - 1 and not line.endswith(b'\n'))
            try:
                row = json.loads(stripped.decode('utf-8'))
            except (UnicodeDecodeError, ValueError, RecursionError):
                if is_last_unterminated:
                    continue
                raise SystemExit(
                    'Refusing to clean: unverified record in %s. Nothing deleted.'
                    % (run_path / 'measurements.jsonl')
                ) from None
            if not isinstance(row, dict) or row.get('kind') not in ('baseline', 'move', 'speed'):
                raise SystemExit(
                    'Refusing to clean: unverified record kind in %s. Nothing deleted.'
                    % (run_path / 'measurements.jsonl')
                )
            raw_ref = row.get('raw')
            if isinstance(raw_ref, str) and raw_ref.startswith('raw/'):
                leaf = raw_ref[4:]
                if not leaf or '/' in leaf or '#' in leaf or not leaf.endswith('.csv.gz'):
                    raise SystemExit(
                        'Refusing to clean: unverified raw reference %r in %s. Nothing deleted.'
                        % (raw_ref, run_path / 'measurements.jsonl')
                    )
                linked.add(leaf)
        return linked
    finally:
        if fd >= 0:
            os.close(fd)


def _matches_legacy_raw_name(name: str, manifest: dict) -> bool:
    if name == 'baseline.csv.gz':
        return True
    mode = manifest.get('mode')
    if mode in ('find-speed', 'resonance-map'):
        return SCAN_RAW_NAME_RE.fullmatch(name) is not None
    match = MOVE_RAW_NAME_RE.fullmatch(name)
    if match is None:
        return False
    driver = tmc.DRIVERS.get(manifest.get('driver'))
    if driver is None:
        return False
    tbl, toff, hstrt, hend = (int(match.group(i)) for i in (1, 2, 3, 4))
    tpfd = int(match.group(5)) if match.group(5) is not None else None
    if tpfd is not None and not driver.has_tpfd:
        return False
    return 0 <= tbl <= 3 and 0 <= toff <= 15 and 0 <= hstrt <= 7 and 0 <= hend <= 15


def _verify_and_hash_raw_sqlite(run_path: Path, run_fd: int, manifest: dict) -> dict:
    """Verify raw.sqlite3 is exclusively a Chopper captures DB without mutating DB or journals."""
    flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0)
    fd = os.open(dataset.RAW_DB, flags, dir_fd=run_fd)
    try:
        st, first_chunk, digest = _hash_open_regular_fd(fd)
    except (OSError, ValueError) as exc:
        raise SystemExit(
            'Refusing to clean: cannot verify %s (%s). Nothing deleted.'
            % (run_path / dataset.RAW_DB, exc)
        ) from None
    finally:
        os.close(fd)

    if st.st_size == 0:
        if manifest.get('raw') is not True and not manifest.get('raw_incomplete'):
            raise SystemExit(
                'Refusing to clean: unverified empty %s. Move unfamiliar files outside '
                'datasets/ first. Nothing deleted.' % (run_path / dataset.RAW_DB)
            )
    else:
        if not first_chunk.startswith(b'SQLite format 3\x00'):
            raise SystemExit(
                'Refusing to clean: unverified file in %s: %s is not a Chopper SQLite '
                'captures archive. Move unfamiliar files outside datasets/ first. Nothing deleted.'
                % (run_path, dataset.RAW_DB)
            )
        try:
            import sqlite3
        except ImportError:
            raise SystemExit(
                'Refusing to clean: Python sqlite3 support is required to verify %s before '
                'deletion. Nothing deleted.' % (run_path / dataset.RAW_DB)
            ) from None
        db_file = Path(os.path.abspath(run_path / dataset.RAW_DB))
        try:
            lst = os.lstat(db_file)
        except OSError as exc:
            raise SystemExit('Refusing to clean: cannot inspect %s (%s). Nothing deleted.'
                             % (db_file, exc.strerror or exc)) from None
        if ((lst.st_dev, lst.st_ino, lst.st_size, lst.st_mtime_ns, lst.st_ctime_ns)
                != (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns)):
            raise SystemExit('Refusing to clean: %s changed while verifying. Nothing deleted.'
                             % db_file)
        uri = db_file.as_uri() + '?mode=ro&immutable=1'
        try:
            with closing(sqlite3.connect(uri, uri=True)) as db:
                objects = db.execute(
                    "SELECT type, name FROM sqlite_master WHERE name NOT LIKE 'sqlite_%'"
                ).fetchall()
                if objects != [('table', 'captures')]:
                    raise ValueError('unexpected SQLite objects')
                cols = [(row[1], (row[2] or '').upper())
                        for row in db.execute('PRAGMA table_info(captures)').fetchall()]
                if cols != [('id', 'TEXT'), ('csv_gz', 'BLOB')]:
                    raise ValueError('unexpected captures schema')
                bad = db.execute(
                    "SELECT 1 FROM captures WHERE typeof(id) != 'text' "
                    "OR typeof(csv_gz) != 'blob' OR length(id) = 0 "
                    "OR length(csv_gz) < 20 OR substr(csv_gz, 1, 2) != X'1f8b' LIMIT 1"
                ).fetchone()
                if bad is not None:
                    raise ValueError('unexpected captures row')
                for (prefix,) in db.execute('SELECT substr(csv_gz, 1, 256) FROM captures LIMIT 16'):
                    if not _is_gzip_accel_header(bytes(prefix)):
                        raise ValueError('unexpected capture payload')
        except (OSError, ValueError, sqlite3.Error):
            raise SystemExit(
                'Refusing to clean: unverified SQLite schema or data in %s. '
                'Move unfamiliar files outside datasets/ first. Nothing deleted.'
                % (run_path / dataset.RAW_DB)
            ) from None
        after_st = os.stat(dataset.RAW_DB, dir_fd=run_fd, follow_symlinks=False)
        if ((after_st.st_dev, after_st.st_ino, after_st.st_size,
             after_st.st_mtime_ns, after_st.st_ctime_ns)
                != (st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns)):
            raise SystemExit('Refusing to clean: %s changed during verification. Nothing deleted.'
                             % db_file)

    return {
        'rel_path': '%s/%s' % (run_path.name, dataset.RAW_DB),
        'dev': st.st_dev,
        'ino': st.st_ino,
        'size': st.st_size,
        'mtime_ns': st.st_mtime_ns,
        'ctime_ns': st.st_ctime_ns,
        'sha256': digest,
    }


def _inspect_run_raw_targets(datasets_path: Path, run_name: str, run_fd: int,
                             child_names: 'list[str]',
                             manifest: dict) -> 'tuple[list[dict], dict | None]':
    """Validate every entry in an unprotected run folder and collect raw files/dirs to remove.
    Refuses immediately before any deletion on any unfamiliar or unverified file, dir or symlink."""
    run_path = datasets_path / run_name
    allowed_top = PRESERVED_DATASET_FILES | RAW_SQLITE_FILES | {'raw'}
    child_set = set(child_names)
    files_meta: 'list[dict]' = []
    raw_dir_meta: 'dict | None' = None

    if (child_set & RAW_SQLITE_SIDECARS) and dataset.RAW_DB not in child_set:
        sidecar = sorted(child_set & RAW_SQLITE_SIDECARS)[0]
        raise SystemExit(
            'Refusing to clean: SQLite sidecar without verified %s in %s: %s. '
            'Move unfamiliar files outside datasets/ first. Nothing deleted.'
            % (dataset.RAW_DB, run_path, sidecar)
        )

    linked_raw = (_read_linked_legacy_raw_names(run_path, run_fd)
                  if 'raw' in child_set and 'measurements.jsonl' in child_set else set())
    file_flags = os.O_RDONLY | getattr(os, 'O_NOFOLLOW', 0) | getattr(os, 'O_NONBLOCK', 0)

    for child in child_names:
        if child not in allowed_top:
            raise SystemExit(
                'Refusing to clean: unfamiliar file in %s: %s. '
                'Move unfamiliar files outside datasets/ first. Nothing deleted.'
                % (run_path, child)
            )
        st = os.stat(child, dir_fd=run_fd, follow_symlinks=False)
        if stat.S_ISLNK(st.st_mode):
            raise SystemExit(
                'Refusing to clean: symbolic link in %s: %s. Nothing deleted.'
                % (run_path, child)
            )
        if child == 'raw':
            if not stat.S_ISDIR(st.st_mode):
                raise SystemExit(
                    'Refusing to clean: %s is not a directory. Nothing deleted.'
                    % (run_path / 'raw')
                )
            raw_fd = os.open('raw', os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0),
                             dir_fd=run_fd)
            try:
                opened = os.fstat(raw_fd)
                if (opened.st_dev, opened.st_ino) != (st.st_dev, st.st_ino):
                    raise SystemExit('Refusing to clean: %s changed while scanning. Nothing deleted.'
                                     % (run_path / 'raw'))
                for raw_child in sorted(os.listdir(raw_fd)):
                    r_lst = os.stat(raw_child, dir_fd=raw_fd, follow_symlinks=False)
                    if stat.S_ISLNK(r_lst.st_mode):
                        raise SystemExit(
                            'Refusing to clean: symbolic link in %s: %s. Nothing deleted.'
                            % (run_path / 'raw', raw_child)
                        )
                    if not stat.S_ISREG(r_lst.st_mode):
                        raise SystemExit(
                            'Refusing to clean: non-regular entry in %s: %s. Nothing deleted.'
                            % (run_path / 'raw', raw_child)
                        )
                    if (not raw_child.endswith('.csv.gz')
                            or (raw_child not in linked_raw
                                and not _matches_legacy_raw_name(raw_child, manifest))):
                        raise SystemExit(
                            'Refusing to clean: unfamiliar or unlinked file in %s: %s. '
                            'Move unfamiliar files outside datasets/ first. Nothing deleted.'
                            % (run_path / 'raw', raw_child)
                        )
                    try:
                        rfd = os.open(raw_child, file_flags, dir_fd=raw_fd)
                    except OSError as exc:
                        raise SystemExit(
                            'Refusing to clean: cannot open %s (%s). Nothing deleted.'
                            % (run_path / 'raw' / raw_child, exc.strerror or exc)
                        ) from None
                    try:
                        rst, first_chunk, digest = _hash_open_regular_fd(rfd)
                    except (OSError, ValueError) as exc:
                        raise SystemExit(
                            'Refusing to clean: cannot verify %s (%s). Nothing deleted.'
                            % (run_path / 'raw' / raw_child, exc)
                        ) from None
                    finally:
                        os.close(rfd)
                    if (rst.st_dev, rst.st_ino) != (r_lst.st_dev, r_lst.st_ino):
                        raise SystemExit(
                            'Refusing to clean: %s changed while scanning. Nothing deleted.'
                            % (run_path / 'raw' / raw_child)
                        )
                    if not _is_gzip_accel_header(first_chunk):
                        raise SystemExit(
                            'Refusing to clean: unverified CSV archive in %s: %s does not have '
                            'Chopper accelerometer header. Move unfamiliar files outside '
                            'datasets/ first. Nothing deleted.'
                            % (run_path / 'raw', raw_child)
                        )
                    files_meta.append({
                        'rel_path': '%s/raw/%s' % (run_name, raw_child),
                        'dev': rst.st_dev,
                        'ino': rst.st_ino,
                        'size': rst.st_size,
                        'mtime_ns': rst.st_mtime_ns,
                        'ctime_ns': rst.st_ctime_ns,
                        'sha256': digest,
                    })
            finally:
                os.close(raw_fd)
            raw_dir_meta = {
                'rel_path': '%s/raw' % run_name,
                'dev': st.st_dev,
                'ino': st.st_ino,
            }
        else:
            if not stat.S_ISREG(st.st_mode):
                raise SystemExit(
                    'Refusing to clean: non-regular entry in %s: %s. Nothing deleted.'
                    % (run_path, child)
                )
            if child == dataset.RAW_DB:
                files_meta.append(_verify_and_hash_raw_sqlite(run_path, run_fd, manifest))
            elif child in RAW_SQLITE_SIDECARS:
                try:
                    sfd = os.open(child, file_flags, dir_fd=run_fd)
                except OSError as exc:
                    raise SystemExit(
                        'Refusing to clean: cannot open %s (%s). Nothing deleted.'
                        % (run_path / child, exc.strerror or exc)
                    ) from None
                try:
                    sst, _, sdigest = _hash_open_regular_fd(sfd)
                except (OSError, ValueError) as exc:
                    raise SystemExit(
                        'Refusing to clean: cannot verify %s (%s). Nothing deleted.'
                        % (run_path / child, exc)
                    ) from None
                finally:
                    os.close(sfd)
                if (sst.st_dev, sst.st_ino) != (st.st_dev, st.st_ino):
                    raise SystemExit(
                        'Refusing to clean: %s changed while scanning. Nothing deleted.'
                        % (run_path / child)
                    )
                files_meta.append({
                    'rel_path': '%s/%s' % (run_name, child),
                    'dev': sst.st_dev,
                    'ino': sst.st_ino,
                    'size': sst.st_size,
                    'mtime_ns': sst.st_mtime_ns,
                    'ctime_ns': sst.st_ctime_ns,
                    'sha256': sdigest,
                })
    return files_meta, raw_dir_meta


def _plan_digest(datasets_meta: dict, run_digests: 'list[dict]') -> str:
    payload = json.dumps([datasets_meta, run_digests],
                         sort_keys=True, separators=(',', ':')).encode('utf-8')
    return hashlib.sha256(payload).hexdigest()


def _scan_clean_plan(home: Path, home_fd: int) -> 'dict | None':
    """Scan RESULTS_HOME / 'datasets' under LOCK_EX without following symlinks."""
    datasets_path = home / 'datasets'
    try:
        ds_stat = os.stat('datasets', dir_fd=home_fd, follow_symlinks=False)
    except FileNotFoundError:
        return None
    if not stat.S_ISDIR(ds_stat.st_mode):
        raise SystemExit('Refusing to clean: %s is a symbolic link or not a directory. '
                         'Nothing deleted.' % datasets_path)

    flags = os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0)
    datasets_fd = os.open('datasets', flags, dir_fd=home_fd)
    try:
        opened_ds = os.fstat(datasets_fd)
        if (opened_ds.st_dev, opened_ds.st_ino) != (ds_stat.st_dev, ds_stat.st_ino):
            raise SystemExit('Refusing to clean: %s changed while opening. Nothing deleted.'
                             % datasets_path)

        recognized = []
        for entry_name in sorted(os.listdir(datasets_fd)):
            st = os.stat(entry_name, dir_fd=datasets_fd, follow_symlinks=False)
            if stat.S_ISLNK(st.st_mode):
                raise SystemExit('Refusing to clean: symbolic link in %s: %s. Nothing deleted.'
                                 % (datasets_path, entry_name))
            if not stat.S_ISDIR(st.st_mode):
                raise SystemExit('Refusing to clean: unfamiliar file in %s: %s. Nothing deleted.'
                                 % (datasets_path, entry_name))
            run_fd = os.open(entry_name, flags, dir_fd=datasets_fd)
            try:
                opened_run = os.fstat(run_fd)
                if (opened_run.st_dev, opened_run.st_ino) != (st.st_dev, st.st_ino):
                    raise SystemExit('Refusing to clean: %s changed while scanning. Nothing deleted.'
                                     % (datasets_path / entry_name))
                children = sorted(os.listdir(run_fd))
                if not children and dataset.standard_run_parts(entry_name) is not None:
                    continue
                child_set = set(children)
                state, manifest = _read_bounded_json(run_fd, 'manifest.json', MANIFEST_MAX_BYTES)
                if state != 'ok' or not _is_chopper_manifest(manifest):
                    raise SystemExit(
                        'Refusing to clean: unverified folder in %s: %s '
                        '(cannot confirm Chopper dataset manifest). '
                        'Move unfamiliar folders outside datasets/ first. Nothing deleted.'
                        % (datasets_path, entry_name)
                    )
                try:
                    mtime_ns = _written_mtime_ns(run_fd, child_set)
                except (OSError, ValueError) as exc:
                    raise SystemExit(
                        'Refusing to clean: unreadable dataset metadata in %s (%s). Nothing deleted.'
                        % (datasets_path / entry_name, exc)
                    ) from None
                has_raw_hint = bool(child_set & RAW_SQLITE_FILES) or ('raw' in child_set)
                recognized.append({
                    'name': entry_name,
                    'dev': opened_run.st_dev,
                    'ino': opened_run.st_ino,
                    'children': children,
                    'manifest': manifest,
                    'mtime_ns': mtime_ns,
                    'has_raw_hint': has_raw_hint,
                })
            finally:
                os.close(run_fd)

        recognized.sort(key=lambda item: (item['mtime_ns'], dataset.dataset_name_key(item['name'])))
        by_name = {item['name']: item for item in recognized}
        protected: 'dict[str, list[str]]' = {}

        def protect(name: str, reason: str):
            if name in by_name:
                reasons = protected.setdefault(name, [])
                if reason not in reasons:
                    reasons.append(reason)

        def _gen_target_url(man: dict) -> str:
            from . import groups
            return groups.normalize_moonraker_url(man.get('moonraker_url'))

        def protect_linked_scan(item: dict, label: str, *, fallback_preceding: bool):
            manifest = item['manifest']
            ver = manifest.get('verification')
            scan_name = ver.get('scan') if isinstance(ver, dict) else None
            if isinstance(scan_name, str) and scan_name in by_name:
                protect(scan_name, 'speed scan for %s' % label)
                return
            if fallback_preceding and not isinstance(ver, dict):
                is_gen = analyze._is_generic_manifest(manifest)
                axis = manifest.get('axis')
                g_key = manifest.get('group_key')
                t_url = _gen_target_url(manifest) if is_gen else ''
                for candidate in reversed(recognized):
                    c_man = candidate['manifest']
                    if (c_man.get('mode') == 'find-speed'
                            and analyze._is_generic_manifest(c_man) == is_gen
                            and (
                                (c_man.get('group_key') == g_key and _gen_target_url(c_man) == t_url)
                                if is_gen else c_man.get('axis') == axis
                            )
                            and candidate['mtime_ns'] <= item['mtime_ns']):
                        protect(candidate['name'], 'speed scan for %s' % label)
                        break

        # 1a. Latest save-eligible classic tuning dataset of each motor (A / x and B / y),
        # plus any older save-eligible dataset whose winner/config/TPFD signature differs offline.
        for axis in ('x', 'y'):
            motor = parameters.motor_label(axis)
            seen_compat: 'set[tuple]' = set()
            protected_winner_for_compat: 'set[tuple]' = set()
            found_primary = False
            for item in reversed(recognized):
                if analyze._is_generic_manifest(item['manifest']):
                    continue
                if item['manifest'].get('axis') != axis:
                    continue
                info = _offline_save_info(datasets_path / item['name'], item['manifest'])
                if info is None:
                    continue
                compat = info['compat_key']
                has_winner = info['has_winner']
                should_protect = False
                reason = ''
                if not found_primary:
                    found_primary = True
                    should_protect = True
                    reason = 'latest save-eligible motor %s dataset' % motor
                elif compat not in seen_compat:
                    should_protect = True
                    reason = 'save-eligible motor %s dataset (distinct driver/TPFD config)' % motor
                elif has_winner and compat not in protected_winner_for_compat:
                    should_protect = True
                    reason = 'latest validated motor %s dataset' % motor
                seen_compat.add(compat)
                if has_winner:
                    protected_winner_for_compat.add(compat)
                if should_protect:
                    protect(item['name'], reason)
                    protect_linked_scan(item, reason, fallback_preceding=True)

        # 1b. Latest save-eligible generic_cartesian tuning dataset per
        # (normalized Moonraker target URL, DriveGroup.group_key).
        generic_scopes = sorted({
            (_gen_target_url(item['manifest']), item['manifest']['group_key'])
            for item in recognized
            if analyze._is_generic_manifest(item['manifest'])
            and isinstance(item['manifest'].get('group_key'), str)
        })
        for t_url, g_key in generic_scopes:
            seen_compat = set()
            protected_winner_for_compat = set()
            found_primary = False
            for item in reversed(recognized):
                if not analyze._is_generic_manifest(item['manifest']):
                    continue
                if item['manifest'].get('group_key') != g_key or _gen_target_url(item['manifest']) != t_url:
                    continue
                info = _offline_save_info(datasets_path / item['name'], item['manifest'])
                if info is None:
                    continue
                compat = info['compat_key']
                has_winner = info['has_winner']
                should_protect = False
                reason = ''
                if not found_primary:
                    found_primary = True
                    should_protect = True
                    reason = 'latest save-eligible %s dataset' % g_key
                elif compat not in seen_compat:
                    should_protect = True
                    reason = 'save-eligible %s dataset (distinct driver/TPFD config)' % g_key
                elif has_winner and compat not in protected_winner_for_compat:
                    should_protect = True
                    reason = 'latest validated %s dataset' % g_key
                seen_compat.add(compat)
                if has_winner:
                    protected_winner_for_compat.add(compat)
                if should_protect:
                    protect(item['name'], reason)
                    protect_linked_scan(item, reason, fallback_preceding=True)

        # 2. Current pending REVIEW (review.json) and its speed scans.
        rev_state, rev_record = _read_bounded_json(home_fd, 'review.json', MANIFEST_MAX_BYTES)
        if rev_state == 'invalid':
            for axis in ('x', 'y'):
                motor = parameters.motor_label(axis)
                for item in reversed(recognized):
                    man = item['manifest']
                    if (not analyze._is_generic_manifest(man)
                            and man.get('mode') not in dataset.NON_TUNING_MODES
                            and man.get('axis') == axis):
                        protect(item['name'], 'unreadable review.json guard (motor %s)' % motor)
                        break
                for item in reversed(recognized):
                    man = item['manifest']
                    if (not analyze._is_generic_manifest(man)
                            and man.get('mode') == 'find-speed'
                            and man.get('axis') == axis):
                        protect(item['name'], 'unreadable review.json scan guard (motor %s)' % motor)
                        break
            for t_url, g_key in generic_scopes:
                for item in reversed(recognized):
                    man = item['manifest']
                    if (analyze._is_generic_manifest(man)
                            and man.get('mode') not in dataset.NON_TUNING_MODES
                            and man.get('group_key') == g_key
                            and _gen_target_url(man) == t_url):
                        protect(item['name'], 'unreadable review.json guard (%s)' % g_key)
                        break
                for item in reversed(recognized):
                    man = item['manifest']
                    if (analyze._is_generic_manifest(man)
                            and man.get('mode') == 'find-speed'
                            and man.get('group_key') == g_key
                            and _gen_target_url(man) == t_url):
                        protect(item['name'], 'unreadable review.json scan guard (%s)' % g_key)
                        break
        elif rev_state == 'ok' and rev_record.get('id') and not rev_record.get('kind'):
            if isinstance(rev_record.get('group_keys'), list):
                from . import groups as _groups_mod
                rev_url = _groups_mod.normalize_moonraker_url(rev_record.get('moonraker_url'))
                review_gkeys: 'set[str]' = {
                    k for k in rev_record['group_keys'] if isinstance(k, str) and k
                }
                unchanged = rev_record.get('unchanged')
                if isinstance(unchanged, dict):
                    review_gkeys |= {k for k in unchanged if isinstance(k, str) and ':' in k}
                tune_settings = rev_record.get('tune_settings')
                if isinstance(tune_settings, dict):
                    review_gkeys |= {k for k in tune_settings if isinstance(k, str) and ':' in k}
                if not review_gkeys:
                    review_gkeys = {gk for _u, gk in generic_scopes}
                for g_key in sorted(review_gkeys):
                    for item in reversed(recognized):
                        man = item['manifest']
                        if (not analyze._is_generic_manifest(man)
                                or man.get('mode') in dataset.NON_TUNING_MODES
                                or man.get('group_key') != g_key
                                or _gen_target_url(man) != rev_url
                                or 'search' not in man):
                            continue
                        if _has_tuning_moves(dataset.Dataset(datasets_path / item['name']), man):
                            protect(item['name'], 'current REVIEW (%s)' % g_key)
                            protect_linked_scan(item, 'current REVIEW (%s)' % g_key,
                                                fallback_preceding=True)
                            break
            else:
                review_axes: 'set[str]' = set()
                motors_field = rev_record.get('motors')
                if isinstance(motors_field, str):
                    for ch in motors_field:
                        if ch in analyze.MOTOR_AXES:
                            review_axes.add(analyze.MOTOR_AXES[ch])
                unchanged = rev_record.get('unchanged')
                if isinstance(unchanged, dict):
                    for stepper in unchanged:
                        if stepper in ('stepper_x', 'stepper_y'):
                            review_axes.add(stepper[-1])
                tune_settings = rev_record.get('tune_settings')
                if isinstance(tune_settings, dict):
                    for ch in tune_settings:
                        if ch in analyze.MOTOR_AXES:
                            review_axes.add(analyze.MOTOR_AXES[ch])
                if not review_axes:
                    review_axes = {'x', 'y'}
                for axis in sorted(review_axes):
                    motor = parameters.motor_label(axis)
                    for item in reversed(recognized):
                        man = item['manifest']
                        if (analyze._is_generic_manifest(man)
                                or man.get('mode') in dataset.NON_TUNING_MODES
                                or man.get('axis') != axis):
                            continue
                        if 'search' not in man:
                            continue
                        if _has_tuning_moves(dataset.Dataset(datasets_path / item['name']), man):
                            protect(item['name'], 'current REVIEW (motor %s)' % motor)
                            protect_linked_scan(item, 'current REVIEW (motor %s)' % motor,
                                                fallback_preceding=True)
                            break

        # 3. Inspect unprotected runs that hold raw artifacts.
        run_dirs_meta: 'list[dict]' = []
        files_meta: 'list[dict]' = []
        raw_dirs_meta: 'list[dict]' = []
        per_run_summary: 'list[dict]' = []
        run_digests: 'list[dict]' = []

        for item in recognized:
            if item['name'] in protected or not item['has_raw_hint']:
                continue
            run_fd = os.open(item['name'], flags, dir_fd=datasets_fd)
            try:
                opened_run = os.fstat(run_fd)
                if (opened_run.st_dev, opened_run.st_ino) != (item['dev'], item['ino']):
                    raise SystemExit('Refusing to clean: %s changed while scanning. Nothing deleted.'
                                     % (datasets_path / item['name']))
                children = sorted(os.listdir(run_fd))
                run_files, run_raw_dir = _inspect_run_raw_targets(
                    datasets_path, item['name'], run_fd, children, item['manifest'])
            finally:
                os.close(run_fd)
            if not run_files and run_raw_dir is None:
                continue
            run_bytes = sum(f['size'] for f in run_files)
            run_files_digest = hashlib.sha256(
                json.dumps(run_files, sort_keys=True, separators=(',', ':')).encode('utf-8')
            ).hexdigest()
            run_dirs_meta.append({
                'name': item['name'],
                'dev': item['dev'],
                'ino': item['ino'],
            })
            files_meta.extend(run_files)
            if run_raw_dir is not None:
                raw_dirs_meta.append(run_raw_dir)
            per_run_summary.append({
                'name': item['name'],
                'files': len(run_files),
                'bytes': run_bytes,
                'has_raw_dir': run_raw_dir is not None,
            })
            run_digests.append({
                'name': item['name'],
                'dev': item['dev'],
                'ino': item['ino'],
                'files': len(run_files),
                'bytes': run_bytes,
                'raw_dir': run_raw_dir,
                'files_sha256': run_files_digest,
            })

        datasets_meta = {'dev': opened_ds.st_dev, 'ino': opened_ds.st_ino}
        plan_sha256 = (_plan_digest(datasets_meta, run_digests)
                       if (files_meta or raw_dirs_meta) else '')
        code = plan_sha256[:16]
        protected_with_raw = [
            (item['name'], protected[item['name']])
            for item in recognized
            if item['name'] in protected and item['has_raw_hint']
        ]
        return {
            'id': code,
            'plan_sha256': plan_sha256,
            'datasets_dir': datasets_meta,
            'run_dirs': run_dirs_meta,
            'run_digests': run_digests,
            'files': files_meta,
            'raw_dirs': raw_dirs_meta,
            'per_run': per_run_summary,
            'protected_with_raw': protected_with_raw,
        }
    finally:
        os.close(datasets_fd)


def _try_unlink_preview(home_fd: int):
    try:
        os.unlink(PREVIEW_FILE, dir_fd=home_fd)
    except OSError:
        pass


def _print_plan_overview(home: Path, plan: dict):
    datasets_path = home / 'datasets'
    if plan['protected_with_raw']:
        print('Protected raw archives kept untouched:')
        for name, reasons in plan['protected_with_raw']:
            print('  %s (%s)' % (name, '; '.join(reasons)))
    total_bytes = sum(f['size'] for f in plan['files'])
    print('Old raw sample archives eligible for cleanup in %s:' % datasets_path)
    for row in plan['per_run']:
        extra = ' + raw/' if row['has_raw_dir'] else ''
        print('  %s: %d file(s)%s, %s'
              % (row['name'], row['files'], extra, _format_bytes(row['bytes'])))
    print('Reclaimable total: %s across %d file(s) in %d run(s).'
          % (_format_bytes(total_bytes), len(plan['files']), len(plan['per_run'])))
    print('Warning: deleting raw samples permanently disables CHOPPER_ANALYZE RECOMPUTE=1 '
          'for these runs. A future run with NO_RAW=0 will not restore them. '
          'Recorded scores, manifest.json, measurements.jsonl, report.html, backups '
          'and Verify warnings stay intact.')


def _preview_record(plan: dict) -> dict:
    return {
        'version': PREVIEW_VERSION,
        'id': plan['id'],
        'plan_sha256': plan['plan_sha256'],
        'datasets_dir': plan['datasets_dir'],
        'total_runs': len(plan['run_digests']),
        'total_files': len(plan['files']),
        'total_bytes': sum(f['size'] for f in plan['files']),
    }


def _execute_verified_deletion(home: Path, home_fd: int, stored: dict, fresh: dict) -> int:
    if stored != _preview_record(fresh):
        raise SystemExit(
            'Target raw files or protected runs changed after the preview. '
            'Run CHOPPER_CLEAN without REVIEW= to preview again. Nothing deleted.'
        )

    flags = os.O_RDONLY | os.O_DIRECTORY | getattr(os, 'O_NOFOLLOW', 0)
    datasets_path = home / 'datasets'
    run_meta_by_name = {entry['name']: entry for entry in fresh['run_dirs']}
    raw_dir_by_rel = {entry['rel_path']: entry for entry in fresh['raw_dirs']}
    files_by_run: 'dict[str, list[dict]]' = {}
    for target in fresh['files']:
        run_name = target['rel_path'].split('/', 1)[0]
        files_by_run.setdefault(run_name, []).append(target)

    deleted_files: 'list[str]' = []
    removed_dirs: 'list[str]' = []
    freed_bytes = 0

    datasets_fd = os.open('datasets', flags, dir_fd=home_fd)
    try:
        opened_ds = os.fstat(datasets_fd)
        if (opened_ds.st_dev, opened_ds.st_ino) != (
                fresh['datasets_dir']['dev'], fresh['datasets_dir']['ino']):
            raise SystemExit('Refusing to clean: %s changed before deletion. Nothing deleted.'
                             % datasets_path)

        current_rel = ''
        try:
            for run_entry in fresh['run_dirs']:
                run_name = run_entry['name']
                expected_run = run_meta_by_name[run_name]
                run_targets = files_by_run.get(run_name, [])
                raw_dir_key = '%s/raw' % run_name
                expected_raw = raw_dir_by_rel.get(raw_dir_key)

                run_fd = os.open(run_name, flags, dir_fd=datasets_fd)
                try:
                    opened_run = os.fstat(run_fd)
                    if (opened_run.st_dev, opened_run.st_ino) != (
                            expected_run['dev'], expected_run['ino']):
                        current_rel = (run_targets[0]['rel_path']
                                       if run_targets else raw_dir_key)
                        raise OSError(errno.EINVAL, 'run directory changed', current_rel)

                    raw_fd = -1
                    try:
                        for target in run_targets:
                            current_rel = target['rel_path']
                            parts = current_rel.split('/')
                            if len(parts) == 2:
                                leaf = parts[1]
                                parent_fd = run_fd
                            elif len(parts) == 3 and parts[1] == 'raw' and expected_raw is not None:
                                leaf = parts[2]
                                if raw_fd < 0:
                                    raw_fd = os.open('raw', flags, dir_fd=run_fd)
                                    opened_raw = os.fstat(raw_fd)
                                    if (opened_raw.st_dev, opened_raw.st_ino) != (
                                            expected_raw['dev'], expected_raw['ino']):
                                        raise OSError(errno.EINVAL, 'raw directory changed',
                                                      current_rel)
                                parent_fd = raw_fd
                            else:
                                raise OSError(errno.EINVAL, 'unexpected relative path', current_rel)

                            st = os.stat(leaf, dir_fd=parent_fd, follow_symlinks=False)
                            if (not stat.S_ISREG(st.st_mode)
                                    or (st.st_dev, st.st_ino, st.st_size,
                                        st.st_mtime_ns, st.st_ctime_ns)
                                    != (target['dev'], target['ino'], target['size'],
                                        target['mtime_ns'], target['ctime_ns'])):
                                raise OSError(errno.EINVAL, 'file changed after preview',
                                              current_rel)
                            os.unlink(leaf, dir_fd=parent_fd)
                            deleted_files.append(current_rel)
                            freed_bytes += target['size']
                    finally:
                        if raw_fd >= 0:
                            os.close(raw_fd)

                    if expected_raw is not None:
                        current_rel = raw_dir_key
                        st = os.stat('raw', dir_fd=run_fd, follow_symlinks=False)
                        if (not stat.S_ISDIR(st.st_mode)
                                or (st.st_dev, st.st_ino) != (
                                    expected_raw['dev'], expected_raw['ino'])):
                            raise OSError(errno.EINVAL, 'raw directory changed', current_rel)
                        os.rmdir('raw', dir_fd=run_fd)
                        removed_dirs.append(current_rel)
                finally:
                    os.close(run_fd)
        except OSError as exc:
            _try_unlink_preview(home_fd)
            failed_target = current_rel or exc.filename or 'clean'
            reason = '%s (%s)' % (failed_target, exc.strerror or exc)
            if deleted_files:
                raise SystemExit(
                    'Clean stopped on %s after deleting %d of %d file(s) (%s freed). '
                    'Deleted files: %s'
                    % (reason, len(deleted_files), len(fresh['files']),
                       _format_bytes(freed_bytes), ', '.join(deleted_files))
                ) from None
            raise SystemExit('Clean failed on %s. Nothing deleted.' % reason) from None
    finally:
        os.close(datasets_fd)

    _try_unlink_preview(home_fd)
    print('Deleted %d raw sample file(s)%s across %d run(s), freeing %s.'
          % (len(deleted_files),
             ' and %d raw/ folder(s)' % len(removed_dirs) if removed_dirs else '',
             len(fresh['run_dirs']),
             _format_bytes(freed_bytes)))
    if fresh['per_run']:
        print('Cleaned runs:')
        for row in fresh['per_run']:
            extra = ' + raw/' if row['has_raw_dir'] else ''
            print('  %s: %d file(s)%s, %s'
                  % (row['name'], row['files'], extra, _format_bytes(row['bytes'])))
    print('Preserved manifest.json, measurements.jsonl, report.html, backups and Verify warnings. '
          'CHOPPER_ANALYZE RECOMPUTE=1 is no longer available for the cleaned runs.')
    return 0


def run_clean(args) -> int:
    parameters.check_clean(args)
    home = dataset.RESULTS_HOME
    token = getattr(args, 'review', None)
    dry_run = bool(getattr(args, 'dry_run', False))

    with _lock_results_home(home, write_marker=not dry_run) as home_fd:
        if home_fd is None:
            if token is not None:
                raise SystemExit('Clean preview expired or missing. Run CHOPPER_CLEAN without '
                                 'REVIEW= first. Nothing deleted.')
            print('No datasets directory in %s. Nothing to clean.' % (home / 'datasets'))
            return 0

        if token is not None:
            state, stored = _read_bounded_json(home_fd, PREVIEW_FILE, PREVIEW_MAX_BYTES)
            if state != 'ok' or not stored.get('id') or stored.get('version') != PREVIEW_VERSION:
                space = dataset.disk_free_status(home)
                if space is not None and (space[0] == 0 or space[1] == 0):
                    raise SystemExit(_manual_ssh_advice(home))
                raise SystemExit(
                    'Clean preview expired or missing. Run CHOPPER_CLEAN without REVIEW= '
                    'to preview current files. Nothing deleted.'
                )
            if token != stored.get('id'):
                raise SystemExit(
                    'Clean REVIEW code does not match the latest preview. '
                    'Run CHOPPER_CLEAN without REVIEW= to preview again. Nothing deleted.'
                )
            fresh = _scan_clean_plan(home, home_fd)
            if fresh is None or (not fresh['files'] and not fresh['raw_dirs']):
                _try_unlink_preview(home_fd)
                raise SystemExit('Nothing to clean, or the preview has already been applied. '
                                 'Nothing deleted.')
            rc = _execute_verified_deletion(home, home_fd, stored, fresh)
            from . import summary
            summary.refresh_safely(None, settings_source='offline', only_if_home_exists=True)
            return rc

        plan = _scan_clean_plan(home, home_fd)
        if plan is None:
            print('No datasets directory in %s. Nothing to clean.' % (home / 'datasets'))
            return 0

        if not plan['files'] and not plan['raw_dirs']:
            if not dry_run:
                _try_unlink_preview(home_fd)
            if plan['protected_with_raw']:
                print('Protected raw archives kept untouched:')
                for name, reasons in plan['protected_with_raw']:
                    print('  %s (%s)' % (name, '; '.join(reasons)))
            print('No old raw sample archives to clean in %s.' % (home / 'datasets'))
            return 0

        _print_plan_overview(home, plan)
        if dry_run:
            print('DRY_RUN=1: preview only, no confirmation code stored and nothing deleted.')
            return 0

        record = _preview_record(plan)
        try:
            dataset.write_json(home / PREVIEW_FILE, record)
        except OSError as exc:
            sample_rel = [f['rel_path'] for f in plan['files']
                          if f['rel_path'].endswith('/' + dataset.RAW_DB)]
            if not sample_rel and plan['files']:
                sample_rel = [plan['files'][0]['rel_path']]
            if dataset._is_storage_full_error(exc):
                raise SystemExit(_manual_ssh_advice(home, sample_rel)) from None
            raise SystemExit('Cannot store clean preview %s (%s). Nothing deleted.'
                             % (home / PREVIEW_FILE, exc.strerror or exc)) from None

        print('To delete these raw sample archives, run: CHOPPER_CLEAN REVIEW=%s' % plan['id'])
        return 0
