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


def test_collect_refuses_switching_between_fixed_and_swept_tpfd_on_resume(tmp_path, monkeypatch):
    require(SOURCES[-1])
    cfg = printer_cfg(driver='5160')
    first = klipper_front.Front(SOURCES[-1], cfg)
    ds_dir = tmp_path / 'tpfd_mode'
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '2:3', '--dataset', str(ds_dir), '--yes', '--no-raw', '--validate', '1']
    real_measure = collect.run_measurement

    def stop_before_val(hw, ds, args, combo, speed, i, *rest):
        if i == 1:
            raise collect.RunStopped('Stopped before validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_before_val)
        with pytest.raises(collect.RunStopped):
            from test_klipper_front import run_tool
            run_tool(first, collect.collect, argv)

    manifest_before = (ds_dir / 'manifest.json').read_bytes()
    records_before = (ds_dir / 'measurements.jsonl').read_bytes()
    second = klipper_front.Front(SOURCES[-1], cfg)
    from test_klipper_front import run_tool
    with pytest.raises(SystemExit, match='without DATASET='):
        run_tool(second, collect.collect, argv + ['--tpfd', '6'])
    assert second.moves == [] and second.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before
    assert (ds_dir / 'measurements.jsonl').read_bytes() == records_before


def test_collect_refuses_resuming_when_configured_fixed_tpfd_changed(tmp_path, monkeypatch):
    from test_klipper_front import run_tool
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2240')
    first = klipper_front.Front(SOURCES[-1], cfg)
    ds_dir = tmp_path / 'tpfd_fixed'
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(ds_dir), '--yes', '--no-raw', '--validate', '1']
    real_measure = collect.run_measurement

    def stop_mid_val(hw, ds, args, combo, speed, i, *rest):
        if i == 2 and rest[0] == -1:
            raise collect.RunStopped('Stopped mid validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_mid_val)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv)

    manifest_before = (ds_dir / 'manifest.json').read_bytes()
    changed_cfg = cfg.replace('[tmc2240 stepper_x]\n', '[tmc2240 stepper_x]\ndriver_TPFD: 6\n')
    second = klipper_front.Front(SOURCES[-1], changed_cfg)
    with pytest.raises(SystemExit, match='without DATASET='):
        run_tool(second, collect.collect, argv)
    assert second.moves == [] and second.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before


@pytest.mark.parametrize('mutated', [
    {'tbl': 1, 'toff': 1, 'hstrt': 5, 'hend': 2},  # invalid combination (toff=1 requires tbl>=2)
    {'tbl': 2, 'toff': 2, 'hstrt': 5, 'hend': 3},  # valid combination outside this run's HEND=2
], ids=['invalid-combo', 'foreign-combo'])
def test_collect_refuses_invalid_or_foreign_combo_in_saved_validation_rounds_before_motion(
        tmp_path, monkeypatch, mutated):
    from test_klipper_front import run_tool
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209')
    first = klipper_front.Front(SOURCES[-1], cfg)
    ds_dir = tmp_path / 'bad_round'
    argv = ['collect', '--speed', '58', '--tbl', '1:2', '--toff', '1:2', '--hstrt', '5',
            '--hend', '2', '--dataset', str(ds_dir), '--yes', '--no-raw', '--validate', '1']
    real_measure = collect.run_measurement

    def stop_before_val(hw, ds, args, combo, speed, i, *rest):
        if i == 1:
            raise collect.RunStopped('Stopped before validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_before_val)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv)

    ds = dataset.Dataset.open(ds_dir)
    rounds = ds.manifest()['validation_rounds']
    rounds[0][0] = dict(mutated)
    ds.update_manifest(validation_rounds=rounds)
    manifest_before = (ds_dir / 'manifest.json').read_bytes()

    second = klipper_front.Front(SOURCES[-1], cfg)
    with pytest.raises(SystemExit, match='without DATASET='):
        run_tool(second, collect.collect, argv)
    assert second.moves == [] and second.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before


def _prepare_pre_240_interrupted_grid(stub_printer, monkeypatch, folder):
    def level(combo, iteration):
        if combo.hend == 1:
            return 130.0 if iteration == 1 else 100.0
        return 500.0 if combo.hend == 0 else 109.0 + combo.hend

    stub_printer.magnitude = level
    real_measure = collect.run_measurement

    def interrupt(hw, ds, args, combo, speed, iteration, direction, *rest):
        if combo.hend == 1 and iteration == 2 and direction == -1:
            raise collect.RunStopped('Stopped between strokes')
        return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

    def run_collect_dir():
        parsed = cli.build_parser().parse_args([
            'collect', '--speed', '58', '--search', 'grid', '--tbl', '2', '--toff', '3',
            '--hstrt', '5', '--hend', '0:4', '--validate', '3', '--iterations', '1',
            '--yes', '--dataset', str(folder)])
        return collect.collect(stub_printer.kl(), parsed)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', interrupt)
        with pytest.raises(collect.RunStopped):
            run_collect_dir()
    dataset.Dataset.open(folder).drop_manifest('validation_rounds')
    return run_collect_dir


def test_collect_reconstructs_reproducible_pre_240_interrupted_validation_round(
        stub_printer, tmp_path, monkeypatch):
    pre240 = tmp_path / 'pre240'
    run_collect_dir = _prepare_pre_240_interrupted_grid(stub_printer, monkeypatch, pre240)
    assert 'validation_rounds' not in dataset.Dataset.open(pre240).manifest()
    code, _ = run_collect_dir()
    assert code == 0
    assert dataset.Dataset.open(pre240).manifest()['winner']['hend'] == 1


def test_collect_refuses_unreproducible_pre_240_interrupted_validation_round_before_motion(
        stub_printer, tmp_path, monkeypatch):
    tampered = tmp_path / 'tampered_pre240'
    run_collect_dir = _prepare_pre_240_interrupted_grid(stub_printer, monkeypatch, tampered)
    ds_bad = dataset.Dataset.open(tampered)
    bad_combo = tmc.Chopper(2, 3, 5, 0)
    ds_bad.append({
        'id': dataset.measurement_id(bad_combo, 58, 1, 1),
        'kind': 'move', 'source': 'stream', 'status': 'ok',
        **bad_combo.fields(), 'speed': 58, 'direction': 1, 'iteration': 1,
        'score': {'median_magnitude': 500.0, 'clicks': 0},
    })
    stub_printer.log.clear()
    with pytest.raises(SystemExit, match='without DATASET='):
        run_collect_dir()
    assert 'MOVE' not in stub_printer.log


@pytest.mark.parametrize('tail_samples', [31, 64])
def test_awd_short_stream_and_short_steady_overflows_retry_without_extra_g28(
        tmp_path, monkeypatch, tail_samples):
    from chopper_autotune import check_results
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    ds_dir = tmp_path / ('awd_short_%d' % tail_samples)
    real_samples_between = Klippy.samples_between
    seen = 0

    def truncated_first_attempt(self, start, end):
        nonlocal seen
        data = real_samples_between(self, start, end)
        seen += 1
        if seen > 1 and seen % 2 == 0:  # skip baseline (seen == 1), fail every 1st move attempt
            self.overflows += 1
            return data[-tail_samples:]
        return data

    monkeypatch.setattr(Klippy, 'samples_between', truncated_first_attempt)
    assert cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=80', 'MAX_SPEED=90', 'STEP=5',
                     'ITERATIONS=1', 'DATASET=' + str(ds_dir)]) == 0
    assert seen - 1 == 12
    assert len(front.homings) == 2
    summary = check_results.summarize(ds_dir)
    assert summary['quality']['overflow_flags'] == 6
    rows = [r for r in dataset.Dataset.open(ds_dir).records() if r.get('kind') == 'speed']
    assert all(r['status'] == 'ok' and r.get('attempts') == 2 and r.get('retried_overflows') == 1
               for r in rows)


def test_awd_persistent_short_stream_overflows_abort_early_without_extra_g28(tmp_path, monkeypatch):
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    ds_dir = tmp_path / 'awd_persistent_short'
    real_samples_between = Klippy.samples_between
    seen = 0

    def always_truncated(self, start, end):
        nonlocal seen
        data = real_samples_between(self, start, end)
        seen += 1
        if seen > 1:
            self.overflows += 1
            return data[-31:]
        return data

    monkeypatch.setattr(Klippy, 'samples_between', always_truncated)
    with pytest.raises(collect.RunStopped, match='consecutive moves'):
        cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=20', 'MAX_SPEED=120', 'STEP=2',
                  'ITERATIONS=1', 'DATASET=' + str(ds_dir)])
    assert seen - 1 == 8
    assert len(front.homings) == 2


def test_collect_refuses_legacy_awd_resume_without_recorded_rail_tpfd(tmp_path, monkeypatch):
    from test_klipper_front import run_tool
    require(SOURCES[-1])
    cfg = awd_cfg('voron-5160')
    first = klipper_front.Front(SOURCES[-1], cfg)
    ds_dir = tmp_path / 'legacy_awd_tpfd'
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(ds_dir), '--yes', '--no-raw', '--validate', '1']
    real_measure = collect.run_measurement

    def stop_mid_val(hw, ds, args, combo, speed, i, *rest):
        if i == 2 and combo.hend == 3 and rest[0] == -1:
            raise collect.RunStopped('Stopped mid validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_mid_val)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv)

    # Simulate an archive created before rail_tpfd was stored in manifest.json.
    ds = dataset.Dataset.open(ds_dir)
    ds.drop_manifest('rail_tpfd')
    manifest_before = (ds_dir / 'manifest.json').read_bytes()

    changed_cfg = cfg.replace('[tmc5160 stepper_x1]\n', '[tmc5160 stepper_x1]\ndriver_TPFD: 6\n')
    second = klipper_front.Front(SOURCES[-1], changed_cfg)
    with pytest.raises(SystemExit, match='without DATASET='):
        run_tool(second, collect.collect, argv)
    assert second.head_moves == [] and second.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before


@pytest.mark.parametrize('awd,search', [
    (False, 'grid'),
    (True, 'grid'),
    (False, 'descent'),
    (True, 'descent'),
])
def test_collect_reads_live_autotune_tpfd_and_refuses_resume_when_changed_before_motion(
        tmp_path, monkeypatch, awd, search):
    from test_klipper_front import run_tool
    require(SOURCES[-1])
    stepper = 'stepper_x1' if awd else 'stepper_x'
    cfg = awd_cfg('voron-5160') if awd else printer_cfg(driver='5160')
    for name in (['stepper_x', 'stepper_x1'] if awd else ['stepper_x']):
        cfg += '\n[autotune_tmc %s]\nmotor: ldo-42sth48-2004ac\n' % name
    ds_dir = tmp_path / ('managed_tpfd_%s_%s' % ('awd' if awd else 'single', search))
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '2:3', '--dataset', str(ds_dir), '--yes', '--no-raw',
            '--validate', '1', '--search', search]
    real_measure = collect.run_measurement

    def stop_first_return(hw, ds, args, combo, speed, i, *rest):
        if i == 0 and rest[0] == -1:
            raise collect.RunStopped('Stopped between directions')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    first = klipper_front.Front(SOURCES[-1], cfg)
    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_first_return)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv)

    manifest_before = (ds_dir / 'manifest.json').read_bytes()
    second = klipper_front.Front(SOURCES[-1], cfg)
    second.run('SET_TMC_FIELD STEPPER=%s FIELD=tpfd VALUE=6' % stepper)
    with pytest.raises((SystemExit, collect.RunStopped), match='without DATASET='):
        run_tool(second, collect.collect, argv)
    assert second.moves == [] and second.head_moves == [] and second.homings == []
    assert (ds_dir / 'manifest.json').read_bytes() == manifest_before


@pytest.mark.parametrize('extended', ['0:4', '3:4'])
def test_extending_completed_grid_and_stopping_mid_search_resumes_to_new_winner(
        stub_printer, monkeypatch, tmp_path, extended):
    folder = tmp_path / ('extended_' + extended.replace(':', '_'))
    stub_printer.magnitude = lambda combo, iteration: 300.0 - 30.0 * combo.hend

    def run_span(span):
        parsed = cli.build_parser().parse_args([
            'collect', '--speed', '58', '--search', 'grid', '--tbl', '2', '--toff', '3',
            '--hstrt', '5', '--hend', span, '--validate', '1', '--iterations', '1',
            '--yes', '--dataset', str(folder)])
        code, _ = collect.collect(stub_printer.kl(), parsed)
        assert code == 0
        return dataset.Dataset.open(folder).manifest()['winner']['hend']

    assert run_span('0:2') == 2
    real_measure = collect.run_measurement

    def stop_on_hend4_return(hw, ds, args, combo, speed, iteration, direction, *rest):
        if combo.hend == 4 and direction == -1:
            raise collect.RunStopped('Stopped mid extended grid')
        return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_on_hend4_return)
        with pytest.raises(collect.RunStopped):
            run_span(extended)
    assert run_span(extended) == 4


@pytest.mark.parametrize('search', ['grid', 'descent'])
def test_interrupted_final_comparison_does_not_contaminate_candidate_ranking_on_resume(
        stub_printer, monkeypatch, tmp_path, search):
    def level(combo, iteration):
        if combo.hend == 1:
            return 180.0 if iteration >= 3 else 100.0
        return 500.0 if combo.hend == 0 else (220.0 if iteration >= 3 else 110.0)

    stub_printer.magnitude = level
    real_measure = collect.run_measurement

    def stop_mid_final(hw, ds, args, combo, speed, iteration, direction, *rest):
        if combo.hend == 0 and iteration == 3 and direction == 1:
            raise collect.RunStopped('Stopped after finalist pair in round 1')
        return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

    def run_dir(root):
        parsed = cli.build_parser().parse_args([
            'collect', '--speed', '58', '--search', search, '--tbl', '2', '--toff', '3',
            '--hstrt', '5', '--hend', '0:2', '--validate', '2', '--iterations', '1',
            '--yes', '--dataset', str(root)])
        code, _ = collect.collect(stub_printer.kl(), parsed)
        assert code == 0
        return dataset.Dataset.open(root).manifest()['winner']['hend']

    clean_winner = run_dir(tmp_path / ('clean_' + search))
    assert clean_winner == 1

    resumed_root = tmp_path / ('resumed_' + search)
    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_mid_final)
        with pytest.raises(collect.RunStopped):
            run_dir(resumed_root)
    assert run_dir(resumed_root) == clean_winner


@pytest.mark.parametrize('tail_samples', [31, 64])
def test_awd_short_capture_without_overflow_flag_retries_without_rehoming_or_false_overflow_count(
        tmp_path, monkeypatch, tail_samples):
    from chopper_autotune import check_results
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    front = mk.front
    ds_dir = tmp_path / ('awd_short_no_flag_%d' % tail_samples)
    real_samples_between = Klippy.samples_between
    seen = 0

    def short_first_attempt(self, start, end):
        nonlocal seen
        data = real_samples_between(self, start, end)
        seen += 1
        if seen > 1 and seen % 2 == 0:
            return data[-tail_samples:]
        return data

    monkeypatch.setattr(Klippy, 'samples_between', short_first_attempt)
    assert cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=80', 'MAX_SPEED=90', 'STEP=5',
                     'ITERATIONS=1', 'DATASET=' + str(ds_dir)]) == 0
    assert seen - 1 == 12
    assert len(front.homings) == 2
    summary = check_results.summarize(ds_dir)
    assert summary['quality']['overflow_flags'] == 0
    rows = [r for r in dataset.Dataset.open(ds_dir).records() if r.get('kind') == 'speed']
    assert len(rows) == 6
    assert all(r['status'] == 'ok' and r.get('attempts') == 2
               and r.get('retry_reason') == 'short_capture'
               and 'retried_overflows' not in r
               for r in rows)


@pytest.mark.parametrize('lengths', [(31, None), (None, None)])
def test_check_results_counts_single_move_with_multiple_overflow_attempts_once(
        tmp_path, monkeypatch, lengths):
    from chopper_autotune import check_results
    mk = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-5160'))
    ds_dir = tmp_path / ('awd_count_%s_%s' % lengths)
    real_samples_between = Klippy.samples_between
    seen = 0

    def overflow_both_attempts_of_first_move(self, start, end):
        nonlocal seen
        data = real_samples_between(self, start, end)
        seen += 1
        if 2 <= seen <= 3:
            self.overflows += 1
            tail = lengths[seen - 2]
            return data[-tail:] if tail else data
        return data

    monkeypatch.setattr(Klippy, 'samples_between', overflow_both_attempts_of_first_move)
    cli.main(['find-speed', 'MOTOR=A', 'MIN_SPEED=80', 'MAX_SPEED=90', 'STEP=5',
              'ITERATIONS=1', 'DATASET=' + str(ds_dir)])
    summary = check_results.summarize(ds_dir)
    assert summary['quality']['overflow_flags'] == 1


@pytest.mark.parametrize('search', ['grid', 'descent'])
def test_lost_reference_in_final_preserves_finalist_on_resume_and_save(
        tmp_path, monkeypatch, search):
    from chopper_autotune import analyze
    from test_klipper_front import assert_clean, run_tool
    require(SOURCES[-1])
    real_measure = collect.run_measurement
    real_samples = Klippy.samples_between

    def execute(folder, drop_ref=False):
        mk = klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg())
        front = mk.front
        in_final = False
        lose_now = False

        def mark_move(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal in_final, lose_now
            in_final = iteration >= 3
            lose_now = drop_ref and combo.hend == 0 and iteration == 3 and direction == 1
            return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

        def vibration(move):
            hend = move['chips']['tmc2209 stepper_x']['hend']
            return ({0: 500, 1: 180, 2: 220} if in_final else {0: 500, 1: 100, 2: 110})[hend]

        def maybe_overflow(kl, start, end):
            data = real_samples(kl, start, end)
            if lose_now:
                kl.overflows += 1
            return data

        front.vibration = vibration
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark_move)
            patch.setattr(Klippy, 'samples_between', maybe_overflow)
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', search, '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', '0:2', '--validate', '2',
                '--iterations', '1', '--yes', '--no-raw', '--dataset', str(folder)])
        assert_clean(front)
        if drop_ref:
            assert code == 2 and not dataset.Dataset.open(folder).manifest().get('winner')
            return None
        assert code == 0
        with monkeypatch.context() as patch:
            patch.setattr(analyze, 'Moonraker', lambda url: mk)
            patch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))
            patch.setenv('CHOPPER_SYNC', '1')
            assert cli.main(['save', 'MOTOR=A']) == 0
            assert mk.restarts == 1
            return mk.front.chips['tmc2209 stepper_x'].chopper()['hend']

    clean = execute(tmp_path / 'clean' / '20261223_150000_x')
    assert clean == 1
    retry_dir = tmp_path / 'retry' / '20261223_150000_x'
    execute(retry_dir, drop_ref=True)
    assert execute(retry_dir) == clean


@pytest.mark.parametrize('provable', [True, False])
def test_legacy_interrupted_final_without_saved_finalist_reconstructs_or_refuses_unprovable(
        stub_printer, tmp_path, monkeypatch, provable):
    stub_printer.magnitude = lambda combo, iteration: (
        {0: 500.0, 1: 180.0, 2: 220.0} if iteration >= 3 else {0: 500.0, 1: 100.0, 2: 110.0}
    )[combo.hend]
    real_measure = collect.run_measurement

    def stop_before_ref(hw, ds, args, combo, speed, iteration, direction, *rest):
        if combo.hend == 0 and iteration == 3 and direction == 1:
            raise collect.RunStopped('Stopped mid final')
        return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

    def run_folder(root):
        args = cli.build_parser().parse_args([
            'collect', '--speed', '58', '--search', 'grid', '--tbl', '2', '--toff', '3',
            '--hstrt', '5', '--hend', '0:2', '--validate', '2', '--iterations', '1',
            '--yes', '--dataset', str(root)])
        status, _ = collect.collect(stub_printer.kl(), args)
        assert status == 0
        return dataset.Dataset.open(root).manifest()['winner']['hend']

    folder = tmp_path / ('legacy_final_%s' % provable)
    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_before_ref)
        with pytest.raises(collect.RunStopped):
            run_folder(folder)

    ds = dataset.Dataset.open(folder)
    ds.drop_manifest('validation_finalist', 'validation_rounds')
    if not provable:
        foreign = tmc.Chopper(2, 3, 5, 2)
        for d in (1, -1):
            ds.append({
                'id': collect.measurement_id(foreign, 58, 3, d),
                'kind': 'move', 'status': 'ok', 'speed': 58, 'iteration': 3, 'direction': d,
                **foreign.fields(), 'score': {'median_magnitude': 95.0, 'clicks': 0},
            })
    stub_printer.measured.clear()
    manifest_before = (folder / 'manifest.json').read_bytes()

    if provable:
        assert run_folder(folder) == 1
    else:
        with pytest.raises(SystemExit, match='without DATASET='):
            run_folder(folder)
        assert not stub_printer.measured
        assert (folder / 'manifest.json').read_bytes() == manifest_before
        assert cli.main(['analyze', 'DATASET=' + str(folder), 'NO_HTML=1']) == 0


def test_extending_completed_grid_isolates_prior_final_across_validation_retry(
        tmp_path, monkeypatch):
    from chopper_autotune import check_results
    from test_klipper_front import assert_clean, run_tool
    require(SOURCES[-1])
    real_measure = collect.run_measurement
    real_samples = Klippy.samples_between

    def run_grid_range(folder, hend_range, *, lose_validation_stroke=False):
        front = klipper_front.Front(SOURCES[-1], printer_cfg())
        lose_now = False
        lost_attempts = 0

        def mark_move(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal lose_now
            lose_now = (lose_validation_stroke and combo.hend == 2
                        and iteration == 1 and direction == -1)
            return real_measure(hw, ds, args, combo, speed, iteration, direction, *rest)

        def maybe_overflow(kl, start, end):
            nonlocal lost_attempts
            data = real_samples(kl, start, end)
            if lose_now:
                lost_attempts += 1
                kl.overflows += 1
            return data

        front.vibration = lambda move: {
            0: 500.0, 1: 200.0, 2: 100.0,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark_move)
            patch.setattr(Klippy, 'samples_between', maybe_overflow)
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', hend_range, '--validate', '1',
                '--iterations', '1', '--yes', '--no-raw', '--dataset', str(folder)])
        assert_clean(front)
        manifest = dataset.Dataset.open(folder).manifest()
        if lose_validation_stroke:
            assert lost_attempts == 2 and code == 2 and not manifest.get('winner')
            return None
        assert code == 0
        return manifest['winner']['hend']

    continuous = tmp_path / 'continuous' / '20261223_170000_x'
    assert run_grid_range(continuous, '0:2') == 2

    extended = tmp_path / 'extended' / '20261223_170000_x'
    assert run_grid_range(extended, '0:1') == 1
    run_grid_range(extended, '0:2', lose_validation_stroke=True)
    assert run_grid_range(extended, '0:2') == 2
    assert dataset.Dataset.open(extended).manifest()['final_rounds']['first'] == 7
    assert check_results.summarize(extended)['issues'] == []


@pytest.mark.parametrize('legacy', [False, True])
def test_single_motor_managed_tpfd_set_at_wake_is_recorded_and_legacy_archive_refused(
        tmp_path, monkeypatch, legacy):
    from test_klipper_front import assert_clean, run_tool
    require(SOURCES[-1])
    cfg = printer_cfg(driver='5160') + '\n[autotune_tmc stepper_x]\nmotor: ldo-42sth48-2004ac\n'
    folder = tmp_path / ('wake_tpfd_%s' % legacy)
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
            '--validate', '1', '--search', 'grid']
    first = klipper_front.Front(SOURCES[-1], cfg)
    real_wake = collect.wake_stepper
    real_measure = collect.run_measurement

    def wake_to_six(kl, stepper):
        real_wake(kl, stepper)
        if stepper == 'stepper_x':
            kl.gcode('SET_TMC_FIELD STEPPER=stepper_x FIELD=tpfd VALUE=6')

    def stop_mid_val(hw, ds, args, combo, speed, i, *rest):
        if i == 2 and combo.hend == 3 and rest[0] == -1:
            raise collect.RunStopped('Stopped mid validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect, 'wake_stepper', wake_to_six)
        patch.setattr(collect, 'run_measurement', stop_mid_val)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv)
    assert_clean(first)
    ds = dataset.Dataset.open(folder)
    if not legacy:
        assert ds.manifest().get('rail_tpfd') == {'stepper_x': 6}
        assert ds.manifest()['baseline_registers']['tpfd'] == 6
    else:
        ds.drop_manifest('rail_tpfd')
        ds.update_manifest(baseline_registers={**ds.manifest()['baseline_registers'], 'tpfd': 4})

    manifest_before = (folder / 'manifest.json').read_bytes()
    second = klipper_front.Front(SOURCES[-1], cfg)
    with pytest.raises((SystemExit, collect.RunStopped), match='without DATASET='):
        run_tool(second, collect.collect, argv)
    assert second.moves == [] and second.homings == []
    assert (folder / 'manifest.json').read_bytes() == manifest_before
    assert cli.main(['analyze', 'DATASET=' + str(folder), 'NO_HTML=1']) == 0


@pytest.mark.parametrize('twins', [False, True])
def test_unmanaged_tpfd_modified_by_homing_macro_stops_before_candidate_moves(
        tmp_path, monkeypatch, twins):
    from test_klipper_front import run_tool
    require(SOURCES[-1])
    target = 'stepper_x1' if twins else 'stepper_x'
    section = 'tmc5160 ' + target
    cfg = awd_cfg('voron-5160') if twins else printer_cfg(driver='5160')
    front = klipper_front.Front(SOURCES[-1], cfg)
    real_run = front.run

    def home_sets_tpfd(script):
        err = real_run(script)
        if 'G28 X Y' in script and not err:
            real_run('SET_TMC_FIELD STEPPER=%s FIELD=tpfd VALUE=6' % target)
        return err

    monkeypatch.setattr(front, 'run', home_sets_tpfd)
    folder = tmp_path / ('homing_tpfd_%s' % twins)
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
            '--validate', '1', '--search', 'grid']
    with pytest.raises((SystemExit, collect.RunStopped), match='TPFD'):
        run_tool(front, collect.collect, argv)
    executed = front.head_moves if twins else front.moves
    assert not any(m['chips'][section]['hend'] in (3, 4) for m in executed)


@pytest.mark.parametrize('twins', [False, True])
def test_collect_refuses_legacy_unconfirmed_fixed_tpfd_archive_before_motion_and_keeps_analyze(
        tmp_path, monkeypatch, twins):
    from test_klipper_front import assert_clean, run_tool
    require(SOURCES[-1])
    cfg = awd_cfg('voron-5160') if twins else printer_cfg(driver='5160')
    argv = ['collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--yes', '--no-raw', '--validate', '1', '--search', 'grid']
    real_measure = collect.run_measurement

    def stop_mid_val(hw, ds, args, combo, speed, i, *rest):
        if i == 2 and combo.hend == 3 and rest[0] == -1:
            raise collect.RunStopped('Stopped mid validation')
        return real_measure(hw, ds, args, combo, speed, i, *rest)

    # Fresh archive records post-wake confirmed_rail_tpfd and resumes cleanly.
    fresh_dir = tmp_path / ('fresh_tpfd_%s' % twins)
    first = klipper_front.Front(SOURCES[-1], cfg)
    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_mid_val)
        with pytest.raises(collect.RunStopped):
            run_tool(first, collect.collect, argv + ['--dataset', str(fresh_dir)])
    assert_clean(first)
    expected_tpfd = {'stepper_x': 4, 'stepper_x1': 4} if twins else {'stepper_x': 4}
    assert dataset.Dataset.open(fresh_dir).manifest().get('confirmed_rail_tpfd') == expected_tpfd
    resumed_front = klipper_front.Front(SOURCES[-1], cfg)
    status, _ = run_tool(resumed_front, collect.collect, argv + ['--dataset', str(fresh_dir)])
    assert status == 0

    # Legacy archive with pre-homing baseline_registers and rail_tpfd but no post-wake confirmation is refused.
    legacy_dir = tmp_path / ('legacy_tpfd_%s' % twins)
    old_front = klipper_front.Front(SOURCES[-1], cfg)
    with monkeypatch.context() as patch:
        patch.setattr(collect, 'run_measurement', stop_mid_val)
        with pytest.raises(collect.RunStopped):
            run_tool(old_front, collect.collect, argv + ['--dataset', str(legacy_dir)])
    ds = dataset.Dataset.open(legacy_dir)
    ds.drop_manifest('confirmed_rail_tpfd')
    manifest_before = (legacy_dir / 'manifest.json').read_bytes()

    second = klipper_front.Front(SOURCES[-1], cfg)
    with pytest.raises((SystemExit, collect.RunStopped), match='TPFD'):
        run_tool(second, collect.collect, argv + ['--dataset', str(legacy_dir)])
    assert not second.moves and not second.head_moves and not second.homings
    assert (legacy_dir / 'manifest.json').read_bytes() == manifest_before
    assert cli.main(['analyze', 'DATASET=' + str(legacy_dir), 'NO_HTML=1']) == 0


@pytest.mark.parametrize('iterations', [1, 2])
@pytest.mark.parametrize('interrupted', [False, True], ids=['continuous', 'interrupted'])
def test_grid_expansion_isolates_old_final_across_continuous_and_resumed_runs_through_save(
        tmp_path, monkeypatch, iterations, interrupted):
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    require(source)
    original = collect.run_measurement
    val_limit = iterations + collect.VALIDATE_EXTRA_ITERATIONS

    def run_search(folder, grid, stop_at=None):
        front = klipper_front.Front(source, printer_cfg())
        in_narrow_final = False
        seen_new_moves = 0

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal in_narrow_final, seen_new_moves
            in_narrow_final = grid == '0:1' and iteration >= val_limit
            seen_new_moves += 1
            if stop_at is not None and seen_new_moves == stop_at:
                raise collect.RunStopped('Simulated lost measurement')
            return original(hw, ds, args, combo, speed, iteration, direction, *rest)

        def vibration(move):
            hend = move['chips']['tmc2209 stepper_x']['hend']
            return {0: 500, 1: 125 if in_narrow_final else 200, 2: 175}[hend]

        front.vibration = vibration
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', grid, '--validate', '1',
                '--iterations', str(iterations), '--yes', '--no-raw',
                '--dataset', str(folder)])
        assert_clean(front)
        assert code == 0
        return dataset.Dataset.open(folder)

    fresh_dir = tmp_path / 'fresh' / '20261224_020000_x'
    fresh_ds = run_search(fresh_dir, '0:2')
    assert fresh_ds.manifest()['winner']['hend'] == 2

    ext_dir = tmp_path / 'extended' / '20261224_020000_x'
    narrow_ds = run_search(ext_dir, '0:1')
    assert narrow_ds.manifest()['winner']['hend'] == 1
    old_final_first = narrow_ds.manifest()['final_rounds']['first']
    assert old_final_first == val_limit
    old_final_ids = {
        r['id'] for r in narrow_ds.moves()
        if r['iteration'] >= old_final_first
    }
    assert len(old_final_ids) == 2 * 2 * collect.BACK_TO_BACK_ROUNDS

    if interrupted:
        # Interrupt first during validation of HEND=2, then during the new final comparison.
        with pytest.raises(collect.RunStopped):
            run_search(ext_dir, '0:2', stop_at=2 * iterations + 2)
        with pytest.raises(collect.RunStopped):
            run_search(ext_dir, '0:2', stop_at=4)
        # Also exercise fallback finalist reconstruction without saved validation_finalist.
        dataset.Dataset.open(ext_dir).drop_manifest('validation_finalist')
    expanded_ds = run_search(ext_dir, '0:2')
    assert expanded_ds.manifest()['winner']['hend'] == 2
    assert expanded_ds.manifest()['final_rounds']['first'] >= old_final_first + collect.BACK_TO_BACK_ROUNDS
    # Old final records remain intact in the archive for Analyze.
    assert old_final_ids <= {r['id'] for r in expanded_ds.moves()}
    assert cli.main(['analyze', 'DATASET=' + str(ext_dir), 'NO_HTML=1']) == 0

    mk = klipper_front.FrontMoonraker(source, printer_cfg())
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (ext_dir.parent,))
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    assert cli.main(['save', 'MOTOR=A']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc2209 stepper_x'].chopper()['hend'] == 2


@pytest.mark.parametrize('case', [
    'more_3',
    'overlap_4',
    'interrupted_overlap_4',
    'same_1_control',
    'steady_3_control',
])
def test_grid_expansion_with_raised_iterations_matches_fresh_search_across_interruptions(
        tmp_path, monkeypatch, case):
    from chopper_autotune import analyze
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    require(source)
    original = collect.run_measurement
    old_final = 200 if case == 'steady_3_control' else 125
    new_iterations = {'same_1_control': 1, 'more_3': 3, 'steady_3_control': 3}.get(case, 4)

    def run_search(folder, grid, iterations, *, stop_at=None):
        front = klipper_front.Front(source, printer_cfg())
        earlier_final = False
        new_count = 0

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal earlier_final, new_count
            earlier_final = (grid == '0:1'
                             and iteration >= args.iterations + collect.VALIDATE_EXTRA_ITERATIONS)
            new_count += 1
            if stop_at is not None and new_count == stop_at:
                raise collect.RunStopped('Interrupted raised-iteration expansion')
            return original(hw, ds, args, combo, speed, iteration, direction, *rest)

        front.vibration = lambda move: {
            0: 500, 1: old_final if earlier_final else 200, 2: 175,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', grid, '--validate', '1',
                '--iterations', str(iterations), '--yes', '--no-raw', '--dataset', str(folder)])
        assert_clean(front)
        assert code == 0
        return dataset.Dataset.open(folder)

    fresh_ds = run_search(tmp_path / 'clean' / '20261224_140000_x', '0:2', new_iterations)
    assert fresh_ds.manifest()['winner']['hend'] == 2

    ext_dir = tmp_path / 'extended' / '20261224_140000_x'
    narrow_ds = run_search(ext_dir, '0:1', 1)
    assert narrow_ds.manifest()['winner']['hend'] == 1
    assert narrow_ds.manifest()['final_rounds']['first'] == 3
    old_final_ids = {r['id'] for r in narrow_ds.moves() if r['iteration'] >= 3}
    assert len(old_final_ids) == 16

    if case == 'interrupted_overlap_4':
        with pytest.raises(collect.RunStopped):
            run_search(ext_dir, '0:2', new_iterations, stop_at=6)
        with pytest.raises(collect.RunStopped):
            run_search(ext_dir, '0:2', new_iterations, stop_at=8)

    expanded_ds = run_search(ext_dir, '0:2', new_iterations)
    assert expanded_ds.manifest()['winner']['hend'] == 2
    assert expanded_ds.manifest()['final_rounds']['first'] >= 7
    assert old_final_ids <= {r['id'] for r in expanded_ds.moves()}

    mk = klipper_front.FrontMoonraker(source, printer_cfg())
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (ext_dir.parent,))
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    assert cli.main(['save', 'MOTOR=A']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc2209 stepper_x'].chopper()['hend'] == 2


def test_grid_expansion_refuses_legacy_archive_without_separable_iteration_boundary(
        stub_printer, tmp_path):
    folder = tmp_path / 'legacy_unseparable'
    args1 = cli.build_parser().parse_args([
        'collect', '--speed', '58', '--search', 'grid', '--tbl', '2', '--toff', '3',
        '--hstrt', '5', '--hend', '0:1', '--validate', '1', '--iterations', '1',
        '--yes', '--dataset', str(folder)])
    assert collect.collect(stub_printer.kl(), args1)[0] == 0
    ds = dataset.Dataset.open(folder)
    ds.drop_manifest('iterations', 'final_rounds', 'validation_final_floor')
    rows = [{k: v for k, v in r.items() if k != 'phase'} for r in ds.records()]
    ds.records_path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
    manifest_before = (folder / 'manifest.json').read_bytes()
    records_before = (folder / 'measurements.jsonl').read_bytes()
    stub_printer.measured.clear()

    args2 = cli.build_parser().parse_args([
        'collect', '--speed', '58', '--search', 'grid', '--tbl', '2', '--toff', '3',
        '--hstrt', '5', '--hend', '0:2', '--validate', '1', '--iterations', '3',
        '--yes', '--dataset', str(folder)])
    with pytest.raises(SystemExit, match='without DATASET='):
        collect.collect(stub_printer.kl(), args2)
    assert not stub_printer.measured
    assert (folder / 'manifest.json').read_bytes() == manifest_before
    assert (folder / 'measurements.jsonl').read_bytes() == records_before


@pytest.mark.parametrize('history_mode', [
    'pre_upgrade_twice_widened',
    'pre_upgrade_once_control',
    'post_upgrade_twice_control',
])
def test_grid_expansion_refuses_pre_upgrade_twice_widened_archive_without_touching_files(
        history_mode, monkeypatch, tmp_path):
    import klipper_front
    from test_klipper_front import SOURCES, assert_clean, printer_cfg, run_tool

    source = SOURCES[-1]
    original_run_measurement = collect.run_measurement
    fronts = []

    def run_search(folder, hend, count, *, legacy_unretired: bool = False):
        front = klipper_front.Front(source, printer_cfg())
        fronts.append(front)
        old_final = False

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal old_final
            old_final = hend == '0:1' and iteration >= 3
            return original_run_measurement(hw, ds, args, combo, speed, iteration, direction, *rest)

        front.vibration = lambda move: {
            0: 500, 1: 125 if old_final else 200, 2: 175, 3: 600,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            if legacy_unretired:
                patch.setattr(dataset, 'retired_iteration_set', lambda _m: set())
                patch.setattr(dataset, 'active_iteration_slots',
                              lambda n, _r=frozenset(), start_index=0: list(
                                  range(start_index, start_index + max(0, n))))
            status, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '1',
                '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
        assert status == 0
        assert_clean(front)
        ds = dataset.Dataset.open(folder)
        if legacy_unretired:
            import json
            ds.drop_manifest('retired_iterations')
            rows = [{k: v for k, v in r.items() if k != 'phase'} for r in ds.records()]
            ds.records_path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
        return ds

    fresh = run_search(tmp_path / 'fresh' / '20261224_210000_x', '0:3', 4)
    assert fresh.manifest()['winner']['hend'] == 2

    folder = tmp_path / 'archive' / '20261224_210000_x'
    pre_legacy = history_mode != 'post_upgrade_twice_control'
    assert run_search(folder, '0:1', 1, legacy_unretired=pre_legacy).manifest()['final_rounds']['first'] == 3
    if history_mode != 'pre_upgrade_once_control':
        run_search(folder, '0:2', 4, legacy_unretired=pre_legacy)

    manifest_before = (folder / 'manifest.json').read_bytes()
    records_before = (folder / 'measurements.jsonl').read_bytes()

    if history_mode == 'pre_upgrade_twice_widened':
        with pytest.raises(SystemExit, match='without DATASET='):
            run_search(folder, '0:3', 4)
        assert not fronts[-1].homings and not fronts[-1].moves
        assert (folder / 'manifest.json').read_bytes() == manifest_before
        assert (folder / 'measurements.jsonl').read_bytes() == records_before
        return

    expanded = run_search(folder, '0:3', 4)
    assert expanded.manifest()['winner']['hend'] == 2


@pytest.mark.parametrize('iterations', [3, 4], ids=['no_overlap_control', 'overlap_retired_slots'])
def test_simulate_uses_active_iteration_slots_after_grid_expansion(iterations, tmp_path, capsys):
    import klipper_front
    from test_klipper_front import SOURCES, assert_clean, printer_cfg, run_tool

    source = SOURCES[-1]

    def run_search(folder, hend, count):
        front = klipper_front.Front(source, printer_cfg())
        front.vibration = lambda move: {
            0: 500, 1: 200, 2: 175,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        status, _ = run_tool(front, collect.collect, [
            'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
            '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '1',
            '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
        assert status == 0
        assert_clean(front)
        return dataset.Dataset.open(folder)

    fresh = run_search(tmp_path / 'fresh', '0:2', iterations)
    narrow = run_search(tmp_path / 'extended', '0:1', 1)
    assert narrow.manifest()['final_rounds']['first'] == 3
    extended = run_search(narrow.root, '0:2', iterations)
    assert extended.manifest()['winner']['hend'] == fresh.manifest()['winner']['hend'] == 2

    capsys.readouterr()
    assert cli.main(['simulate', str(fresh.root)]) == 0
    control_out = capsys.readouterr().out
    assert cli.main(['simulate', str(extended.root)]) == 0
    actual_out = capsys.readouterr().out
    assert 'Grid coverage: 3/3' in control_out and 'Global best:  tbl2_toff3_hstrt5_hend2' in control_out
    assert 'Grid coverage: 3/3' in actual_out and 'Global best:  tbl2_toff3_hstrt5_hend2' in actual_out


@pytest.mark.parametrize('scenario', [
    'fresh_twice_1_1_1',
    'fresh_twice_1_2_2',
    'fresh_twice_1_4_4_control',
    'legacy_long_twice_1_7_7',
    'legacy_long_once_1_7_control',
])
def test_explicit_move_phase_allows_repeated_expansions_and_blocks_long_legacy_widening(
        scenario, monkeypatch, tmp_path):
    import klipper_front
    from test_klipper_front import SOURCES, assert_clean, printer_cfg, run_tool

    source = SOURCES[-1]
    original_run_measurement = collect.run_measurement
    fronts = []

    if scenario.startswith('fresh_twice_'):
        middle = int(scenario.split('_')[3])

        def run_fresh(folder, hend, count):
            front = klipper_front.Front(source, printer_cfg())
            front.vibration = lambda move: {
                0: 500, 1: 200, 2: 175, 3: 125,
            }[move['chips']['tmc2209 stepper_x']['hend']]
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '1',
                '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
            assert code == 0
            assert_clean(front)
            ds = dataset.Dataset.open(folder)
            assert all(r.get('phase') in ('search', 'recheck', 'final') for r in ds.moves())
            return ds.manifest()['winner']['hend']

        assert run_fresh(tmp_path / 'fresh', '0:3', middle) == 3
        extended = tmp_path / 'extended'
        assert run_fresh(extended, '0:1', 1) == 1
        assert run_fresh(extended, '0:2', middle) == 2
        assert run_fresh(extended, '0:3', middle) == 3
        return

    def run_legacy_or_new(folder, hend, count, *, legacy: bool = False):
        front = klipper_front.Front(source, printer_cfg())
        fronts.append(front)
        old_final = False

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal old_final
            old_final = hend == '0:1' and iteration >= 3
            return original_run_measurement(hw, ds, args, combo, speed, iteration, direction, *rest)

        front.vibration = lambda move: {
            0: 500, 1: 100 if old_final else 200, 2: 175, 3: 600,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            if legacy:
                patch.setattr(dataset, 'retired_iteration_set', lambda _m: set())
                patch.setattr(dataset, 'active_iteration_slots',
                              lambda n, _r=frozenset(), start_index=0: list(
                                  range(start_index, start_index + max(0, n))))
            code, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '2',
                '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
        assert code == 0
        assert_clean(front)
        ds = dataset.Dataset.open(folder)
        if legacy:
            ds.drop_manifest('retired_iterations')
            rows = []
            for row in ds.records():
                row.pop('phase', None)
                rows.append(row)
            ds.records_path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
        return ds

    import json
    folder = tmp_path / 'archive' / '20261224_233000_x'
    assert run_legacy_or_new(folder, '0:1', 1, legacy=True).manifest()['final_rounds']['first'] == 3
    if scenario == 'legacy_long_twice_1_7_7':
        run_legacy_or_new(folder, '0:2', 7, legacy=True)
        manifest_before = (folder / 'manifest.json').read_bytes()
        records_before = (folder / 'measurements.jsonl').read_bytes()
        with pytest.raises(SystemExit, match='without DATASET='):
            run_legacy_or_new(folder, '0:3', 7, legacy=False)
        assert not fronts[-1].homings and not fronts[-1].moves
        assert (folder / 'manifest.json').read_bytes() == manifest_before
        assert (folder / 'measurements.jsonl').read_bytes() == records_before
        return

    expanded = run_legacy_or_new(folder, '0:3', 7, legacy=False)
    assert expanded.manifest()['winner']['hend'] == 2


@pytest.mark.parametrize('scenario', [
    'interrupted_twice_widened_legacy',
    'interrupted_clean_single_legacy_control',
    'interrupted_twice_widened_phased_control',
])
def test_resuming_pre_upgrade_interrupted_widened_grid_refuses_while_clean_interrupt_resumes(
        scenario, monkeypatch, tmp_path):
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    original_run_measurement = collect.run_measurement
    fronts = []

    def run_grid_step(folder, hend, count, *, legacy: bool, stop_on_iter7: bool):
        front = klipper_front.Front(source, printer_cfg())
        fronts.append(front)
        old_final = False

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            nonlocal old_final
            if stop_on_iter7 and hend == '0:2' and iteration == 7:
                raise KeyboardInterrupt
            old_final = hend == '0:1' and iteration >= 3
            return original_run_measurement(hw, ds, args, combo, speed, iteration, direction, *rest)

        front.vibration = lambda move: {
            0: 500, 1: 100 if old_final else 200, 2: 175, 3: 600,
        }[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            if legacy:
                patch.setattr(dataset, 'retired_iteration_set', lambda _m: set())
                patch.setattr(dataset, 'active_iteration_slots',
                              lambda n, _r=frozenset(), start_index=0: list(
                                  range(start_index, start_index + max(0, n))))
            if stop_on_iter7:
                with pytest.raises(KeyboardInterrupt):
                    run_tool(front, collect.collect, [
                        'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                        '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '2',
                        '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
            else:
                code, _ = run_tool(front, collect.collect, [
                    'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                    '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', '2',
                    '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
                assert code == 0
        assert_clean(front)
        ds = dataset.Dataset.open(folder)
        if legacy:
            ds.drop_manifest('retired_iterations')
            rows = [{k: v for k, v in r.items() if k != 'phase'} for r in ds.records()]
            ds.records_path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
        return ds

    fresh = run_grid_step(tmp_path / 'fresh', '0:2', 7, legacy=False, stop_on_iter7=False)
    assert fresh.manifest()['winner']['hend'] == 2

    folder = tmp_path / 'archive' / '20261225_014500_x'
    pre_legacy = scenario != 'interrupted_twice_widened_phased_control'
    if scenario != 'interrupted_clean_single_legacy_control':
        assert run_grid_step(folder, '0:1', 1, legacy=pre_legacy,
                             stop_on_iter7=False).manifest()['final_rounds']['first'] == 3
    interrupted = run_grid_step(folder, '0:2', 7, legacy=pre_legacy, stop_on_iter7=True)
    assert not interrupted.manifest().get('winner')

    manifest_before = (folder / 'manifest.json').read_bytes()
    records_before = (folder / 'measurements.jsonl').read_bytes()

    if scenario == 'interrupted_twice_widened_legacy':
        with pytest.raises(SystemExit, match='without DATASET='):
            run_grid_step(folder, '0:2', 7, legacy=False, stop_on_iter7=False)
        assert not fronts[-1].homings and not fronts[-1].moves
        assert (folder / 'manifest.json').read_bytes() == manifest_before
        assert (folder / 'measurements.jsonl').read_bytes() == records_before
        return

    resumed = run_grid_step(folder, '0:2', 7, legacy=False, stop_on_iter7=False)
    assert resumed.manifest()['winner']['hend'] == 2


@pytest.mark.parametrize('case', [
    'kept_defaults_widened',
    'validate_zero_raised_iterations',
    'ambiguous_pre_upgrade_control',
])
def test_post_upgrade_interrupted_widening_of_unphased_grid_without_final_resumes(
        case, monkeypatch, tmp_path):
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    original_run_measurement = collect.run_measurement

    if case == 'ambiguous_pre_upgrade_control':
        vib = {0: 500, 1: 150, 2: 175}
    elif case == 'kept_defaults_widened':
        vib = {0: 220, 1: 400, 2: 175}
    else:
        vib = {0: 500, 1: 200, 2: 175}

    def run_step(folder, hend, count, validate, *, legacy: bool, stop_before_recheck: bool):
        front = klipper_front.Front(source, printer_cfg())

        def mark(hw, ds, args, combo, speed, iteration, direction, *rest):
            if stop_before_recheck and iteration == count:
                raise KeyboardInterrupt
            return original_run_measurement(hw, ds, args, combo, speed, iteration, direction, *rest)

        front.vibration = lambda move: vib[move['chips']['tmc2209 stepper_x']['hend']]
        with monkeypatch.context() as patch:
            patch.setattr(collect, 'run_measurement', mark)
            if legacy:
                patch.setattr(dataset, 'retired_iteration_set', lambda _m: set())
                patch.setattr(dataset, 'active_iteration_slots',
                              lambda n, _r=frozenset(), start_index=0: list(
                                  range(start_index, start_index + max(0, n))))
            if stop_before_recheck:
                with pytest.raises(KeyboardInterrupt):
                    run_tool(front, collect.collect, [
                        'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                        '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', str(validate),
                        '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
            else:
                code, _ = run_tool(front, collect.collect, [
                    'collect', '--speed', '58', '--search', 'grid', '--tbl', '2',
                    '--toff', '3', '--hstrt', '5', '--hend', hend, '--validate', str(validate),
                    '--iterations', str(count), '--yes', '--no-raw', '--dataset', str(folder)])
                assert code == 0
        assert_clean(front)
        ds = dataset.Dataset.open(folder)
        if legacy:
            ds.drop_manifest('retired_iterations')
            rows = [{k: v for k, v in r.items() if k != 'phase'} for r in ds.records()]
            ds.records_path.write_text(''.join(json.dumps(r) + '\n' for r in rows))
        return ds, front

    folder = tmp_path / 'archive' / '20261225_030000_x'
    if case == 'ambiguous_pre_upgrade_control':
        first_ds, _ = run_step(folder, '0:1', 1, 2, legacy=True, stop_before_recheck=False)
        assert first_ds.manifest()['final_rounds']['first'] == 3
        run_step(folder, '0:2', 7, 2, legacy=True, stop_before_recheck=True)
        with pytest.raises(SystemExit, match='without DATASET='):
            run_step(folder, '0:2', 7, 2, legacy=False, stop_before_recheck=False)
        return

    expanded = ('0:2', 1, 3) if case == 'kept_defaults_widened' else ('0:2', 2, 2)
    old_moves = 12 if case == 'kept_defaults_widened' else 4
    seed_ds, _ = run_step(
        folder, '0:1', 1, 3 if case == 'kept_defaults_widened' else 0,
        legacy=True, stop_before_recheck=False)
    assert len(seed_ds.moves()) == old_moves and not seed_ds.manifest().get('final_rounds')

    fresh_ds, _ = run_step(
        tmp_path / 'fresh', *expanded, legacy=False, stop_before_recheck=False)
    assert fresh_ds.manifest()['winner']['hend'] == 2

    interrupted_ds, _ = run_step(folder, *expanded, legacy=False, stop_before_recheck=True)
    assert not interrupted_ds.manifest().get('winner')
    assert all(r.get('phase') == 'search' for r in interrupted_ds.moves()[old_moves:])

    resumed_ds, _ = run_step(folder, *expanded, legacy=False, stop_before_recheck=False)
    assert resumed_ds.manifest()['winner']['hend'] == 2
