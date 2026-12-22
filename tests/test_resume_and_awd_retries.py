"""Regression tests for cross-motor DATASET isolation, AWD overflow retries without extra G28, and validate_top resume invariance."""
from __future__ import annotations

import copy
import json

import pytest

import klipper_front
from chopper_autotune import analyze, cli, collect, dataset, find_speed, klippy, tmc
from chopper_autotune.klippy import Klippy
from test_klipper_front import SOURCES, awd_cfg, printer_cfg, require


def connect_printer(monkeypatch, source, cfg):
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    mk = klipper_front.FrontMoonraker(source, cfg)
    for mod in (klippy, collect, find_speed):
        monkeypatch.setattr(mod, 'Klippy', lambda path: mk.front)
        monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: '<front>')
    return mk


def test_collect_refuses_resuming_motor_a_dataset_with_motor_b_before_motion_or_file_changes(
        tmp_path, monkeypatch):
    mk = connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    front = mk.front
    ds_dir = tmp_path / 'shared_ds'

    # Run 2 moves on Motor A, then interrupt with Stop (143).
    wait = Klippy.wait_for_sample

    def stop_after_two_moves(client, *args, **kwargs):
        res = wait(client, *args, **kwargs)
        if len(front.moves) >= 2:
            raise SystemExit(143)
        return res

    monkeypatch.setattr(Klippy, 'wait_for_sample', stop_after_two_moves)
    with pytest.raises(SystemExit) as stopped:
        cli.main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid',
                  'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:1',
                  'ITERATIONS=1', 'VALIDATE=0', 'RAW=0', 'DATASET=' + str(ds_dir)])
    assert stopped.value.code == 143

    monkeypatch.setattr(Klippy, 'wait_for_sample', wait)
    manifest_before = (ds_dir / 'manifest.json').read_bytes()
    records_before = (ds_dir / 'measurements.jsonl').read_bytes()
    front.moves.clear()
    front.homings.clear()

    # Attempt to resume Motor A's dataset using MOTOR=B: must refuse before motion or writes, hinting SEED_FROM=.
    with pytest.raises(SystemExit, match='SEED_FROM='):
        cli.main(['collect', 'MOTOR=B', 'SPEED=98', 'SEARCH=grid',
                  'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:1',
                  'ITERATIONS=1', 'VALIDATE=0', 'RAW=0', 'DATASET=' + str(ds_dir)])
    assert front.moves == [] and front.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before
    assert (ds_dir / 'measurements.jsonl').read_bytes() == records_before


def test_awd_single_attempt_overflows_retry_without_extra_g28_and_record_retry_counts(
        tmp_path, monkeypatch, capsys):
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    ds_dir = tmp_path / 'awd_scan'

    capture = collect.capture_stream
    call_count = 0

    def overflow_every_first_attempt(hw, script, duration, check=None):
        nonlocal call_count
        res = capture(hw, script, duration, check=check)
        if not script.startswith('G4 '):
            call_count += 1
            if call_count % 2 == 1:
                hw.kl.overflows += 1
        return res

    monkeypatch.setattr(collect, 'capture_stream', overflow_every_first_attempt)
    assert cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=80', 'MAX_SPEED=90', 'STEP=5',
                     'ITERATIONS=1', 'DATASET=' + str(ds_dir)]) == 0

    # 3 speeds x 2 directions = 6 planned moves -> 12 capture attempts, but ONLY 2 G28s (start + end)!
    assert call_count == 12
    assert len(front.homings) == 2
    ds = dataset.Dataset.open(ds_dir)
    speed_rows = [r for r in ds.records() if r.get('kind') == 'speed']
    assert len(speed_rows) == 6
    assert all(r['status'] == 'ok' and r.get('attempts') == 2 and r.get('retried_overflows') == 1
               for r in speed_rows)
    out = capsys.readouterr().out
    assert 'accelerometer overflow(s) on attempt 1/2, retrying' in out


def test_awd_persistent_overflows_abort_scan_early_without_extra_g28(tmp_path, monkeypatch):
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    ds_dir = tmp_path / 'awd_persistent_overflow'

    capture = collect.capture_stream
    call_count = 0

    def overflow_every_attempt(hw, script, duration, check=None):
        nonlocal call_count
        res = capture(hw, script, duration, check=check)
        if not script.startswith('G4 '):
            call_count += 1
            hw.kl.overflows += 1
        return res

    monkeypatch.setattr(collect, 'capture_stream', overflow_every_attempt)
    with pytest.raises(collect.RunStopped, match='consecutive moves'):
        cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=20', 'MAX_SPEED=120', 'STEP=2',
                  'ITERATIONS=1', 'DATASET=' + str(ds_dir)])
    # Must stop after 4 consecutive failed moves (8 attempts), NOT all 102 moves (204 attempts / 104 G28s)!
    assert call_count == 8
    assert len(front.homings) == 2


def test_validate_top_stop_and_resume_preserves_winner_and_four_round_limit(
        tmp_path, monkeypatch):
    # Deterministic vibration schedule where candidate HEND=1 has (100, 130) on validation
    # iteration 1 (mean 115, temporarily above HEND=2..4 at 108..112) and (100, 100) on
    # validation iteration 2 (final mean 106, beating HEND=2 at 108), while later combos
    # regress on validation so multi-round validation is exercised up to MAX_VALIDATE_ROUNDS=4.
    def make_schedule():
        counts = {}

        def vibration_for(hend: int, iteration: int, direction: int) -> float:
            key = (hend, iteration, direction)
            counts[key] = counts.get(key, 0) + 1
            if hend == 1:
                if iteration == 0:
                    return 100.0
                if iteration == 1:
                    return 100.0 if direction == 1 else 130.0
                return 100.0
            if hend == 2:
                return 108.0
            # HEND 3..11 look lucky at iteration 0 (101..107) and regress to 140+ on validation!
            if 3 <= hend <= 11:
                return 100.5 + 0.5 * hend if iteration == 0 else 140.0 + hend
            return 200.0 + hend

        return vibration_for

    def run_grid_collect(ds_dir, stop_at_val_move=None):
        mk = connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
        vib = make_schedule()
        val_moves_seen = 0
        real_run_measurement = collect.run_measurement

        def controlled_measurement(hw, ds_, args, combo, speed, iteration, direction,
                                   travel, accel, motion, attempts=2):
            nonlocal val_moves_seen
            if 1 <= iteration < 3:
                val_moves_seen += 1
                if stop_at_val_move is not None and val_moves_seen == stop_at_val_move:
                    raise SystemExit(143)
            val = vib(combo.hend, iteration, direction)
            record = {
                'id': dataset.measurement_id(combo, speed, iteration, direction),
                'kind': 'move', 'source': args.source, 'status': 'ok',
                **combo.fields(), 'speed': speed, 'direction': direction,
                'iteration': iteration, 'ts': collect.now(),
                'score': {'median_magnitude': val, 'clicks': 0},
            }
            ds_.append(record)
            return record

        monkeypatch.setattr(collect, 'run_measurement', controlled_measurement)
        argv = ['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid',
                'TBL=2:2', 'TOFF=4:4', 'HSTRT=5:5', 'HEND=1:11',
                'ITERATIONS=1', 'VALIDATE=3', 'RAW=0', 'DATASET=' + str(ds_dir)]
        try:
            return cli.main(argv)
        finally:
            monkeypatch.setattr(collect, 'run_measurement', real_run_measurement)

    # 1. Uninterrupted reference run.
    clean_dir = tmp_path / 'clean'
    assert run_grid_collect(clean_dir) == 0
    clean_manifest = json.loads((clean_dir / 'manifest.json').read_text())
    assert clean_manifest['winner']['hend'] == 1
    clean_val_combos = {
        r['hend'] for r in dataset.Dataset.open(clean_dir).records()
        if r.get('kind') == 'move' and r.get('iteration') in (1, 2)
    }
    assert 2 not in clean_val_combos  # Round budget (4) expires before HEND=2 reaches validation

    # 2. Interrupted right before the second extra pair of HEND=1 (move 3 of round 1),
    # AND interrupted again in round 2, then resumed to completion.
    resumed_dir = tmp_path / 'resumed'
    with pytest.raises(SystemExit) as s1:
        run_grid_collect(resumed_dir, stop_at_val_move=3)
    assert s1.value.code == 143
    assert len(json.loads((resumed_dir / 'manifest.json').read_text())['validation_rounds']) == 1
    with pytest.raises(SystemExit) as s2:
        run_grid_collect(resumed_dir, stop_at_val_move=13)
    assert s2.value.code == 143
    assert len(json.loads((resumed_dir / 'manifest.json').read_text())['validation_rounds']) == 2
    assert run_grid_collect(resumed_dir, stop_at_val_move=None) == 0

    resumed_manifest = json.loads((resumed_dir / 'manifest.json').read_text())
    assert resumed_manifest['winner'] == clean_manifest['winner']
    assert 'validation_rounds' not in resumed_manifest
    resumed_val_combos = {
        r['hend'] for r in dataset.Dataset.open(resumed_dir).records()
        if r.get('kind') == 'move' and r.get('iteration') in (1, 2)
    }
    assert resumed_val_combos == clean_val_combos


def test_validate_top_mid_round_stop_cannot_flip_winner(tmp_path, monkeypatch):
    # HEND=1 is 100 at iteration 0, (100, 130) at iteration 1 (partial mean 110..115 > 108..109),
    # and (100, 100) at iteration 2 (full mean 105 < 108). Without persisting round 1 participants,
    # stopping after iteration 1 of HEND=1 dropped HEND=1 out of VALIDATE=2 and picked HEND=2!
    def vibration_for(hend: int, iteration: int, direction: int) -> float:
        if hend == 1:
            if iteration == 1 and direction == -1:
                return 130.0
            return 100.0
        if hend == 2:
            return 108.0
        return 109.0 + hend

    def run_once(ds_dir, stop_at_val_move=None):
        connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
        val_moves = 0
        real_run_measurement = collect.run_measurement

        def controlled(hw, ds_, args, combo, speed, iteration, direction,
                       travel, accel, motion, attempts=2):
            nonlocal val_moves
            if 1 <= iteration < 3:
                val_moves += 1
                if stop_at_val_move is not None and val_moves == stop_at_val_move:
                    raise SystemExit(143)
            record = {
                'id': dataset.measurement_id(combo, speed, iteration, direction),
                'kind': 'move', 'source': args.source, 'status': 'ok',
                **combo.fields(), 'speed': speed, 'direction': direction,
                'iteration': iteration, 'ts': collect.now(),
                'score': {'median_magnitude': vibration_for(combo.hend, iteration, direction), 'clicks': 0},
            }
            ds_.append(record)
            return record

        monkeypatch.setattr(collect, 'run_measurement', controlled)
        try:
            return cli.main(['collect', 'MOTOR=A', 'SPEED=98', 'SEARCH=grid',
                             'TBL=2:2', 'TOFF=4:4', 'HSTRT=5:5', 'HEND=1:4',
                             'ITERATIONS=1', 'VALIDATE=2', 'RAW=0', 'DATASET=' + str(ds_dir)])
        finally:
            monkeypatch.setattr(collect, 'run_measurement', real_run_measurement)

    clean_dir = tmp_path / 'clean_flip'
    assert run_once(clean_dir) == 0
    assert json.loads((clean_dir / 'manifest.json').read_text())['winner']['hend'] == 1

    resumed_dir = tmp_path / 'resumed_flip'
    with pytest.raises(SystemExit) as stopped:
        run_once(resumed_dir, stop_at_val_move=3)  # right before 2nd extra pair of HEND=1
    assert stopped.value.code == 143
    assert run_once(resumed_dir) == 0
    assert json.loads((resumed_dir / 'manifest.json').read_text())['winner']['hend'] == 1

