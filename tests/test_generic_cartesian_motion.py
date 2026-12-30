"""Stage 3 integration tests: guarded generic_cartesian X/Y carriage motion, IDEX clearance,
continuous X/Y motor holding, stream liveness probe, firmware G28 failure handling,
CHOPPER_STOP, and independent multi-driver rollback."""
from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from chopper_autotune import (
    analyze,
    belts,
    cli,
    collect,
    current,
    dataset,
    demo,
    envelope,
    extruder,
    find_speed,
    jobs,
    klippy,
    rail,
    repeatability,
    resonance_map,
    review,
    tmc,
    tune,
    verify,
)
import klipper_front
from test_generic_cartesian_preview import _bind_front, _bind_results_home, _seed_results_home, _snapshot_tree
from test_generic_cartesian_sim import VOSTOK9_CFG, _edit_cfg, _require_master_source
from test_klipper_front import SOURCES, printer_cfg, require


def _vostok9_two_sensors_guard_cfg() -> str:
    return _edit_cfg(
        VOSTOK9_CFG,
        renames={'adxl345': 'adxl345 Tool0'},
        updates={
            'adxl345 Tool1': {'cs_pin': 'PB12'},
            'resonance_tester': {
                'accel_chip': None,
                'accel_chips': 'adxl345 Tool0, adxl345 Tool1',
            },
            'chopper_autotune_guard': {},
            'respond': {},
            'display_status': {},
        },
    )


def _vostok9_single_sensor_guard_cfg() -> str:
    return VOSTOK9_CFG + '\n[chopper_autotune_guard]\n\n[respond]\n\n[display_status]\n'


def test_classic_kinematics_rejects_carriage_and_chip_flags_without_gcode_or_wiping_review(
        tmp_path, monkeypatch):
    require(SOURCES[-1])
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    mk = klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg())
    _bind_front(monkeypatch, mk)

    # 1. Combining CARRIAGE= and MOTOR= fails before printer I/O.
    for argv in (
        ['tune', 'CARRIAGE=xc', 'MOTOR=A'],
        ['collect', 'CARRIAGE=xc', 'MOTOR=B', 'SPEED=60'],
        ['save', 'CARRIAGE=xc', 'MOTOR=A', 'REVIEW=0123456789abcdef'],
    ):
        with pytest.raises(SystemExit, match='either CARRIAGE=.*or MOTOR='):
            cli.main(argv)

    # 2. CARRIAGE= and CHIP= on classic CoreXY fail before G-code or review invalidation.
    for argv in (
        ['tune', 'CARRIAGE=xc'],
        ['tune', 'CHIP=adxl345'],
        ['collect', 'CARRIAGE=xc', 'SPEED=60'],
        ['collect', 'CHIP=adxl345', 'SPEED=60'],
        ['find-speed', 'CARRIAGE=xc'],
        ['demo', 'CARRIAGE=xc'],
        ['verify', 'CARRIAGE=xc'],
    ):
        with pytest.raises(SystemExit, match='generic_cartesian only'):
            cli.main(argv)

    # Detached classic CoreXY may announce failure via M118/M117, but executes zero motion/driver
    # commands and preserves review.json; foreground CHOPPER_SYNC=1 sends zero G-code at all.
    assert all(s.startswith(('M118 ', 'M117 ')) for s in mk.front.scripts)
    assert _snapshot_tree(seeded_home) == before

    mk.front.scripts.clear()
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    with pytest.raises(SystemExit, match='generic_cartesian only'):
        cli.main(['tune', 'CARRIAGE=xc'])
    assert mk.front.scripts == []
    assert _snapshot_tree(seeded_home) == before


def test_generic_cartesian_pre_motion_refusals_emit_zero_gcode_and_preserve_review(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)

    # 1. Missing chopper_autotune_guard module in Klipper.
    mk_no_guard = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk_no_guard)
    with pytest.raises(SystemExit, match='chopper_autotune_guard is not loaded'):
        cli.main(['tune', 'CARRIAGE=ylc'])
    assert mk_no_guard.front.scripts == []

    # 2. Guard loaded on two-sensor Vostok-9: test parameter and topology refusals.
    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    _bind_front(monkeypatch, mk)

    refusal_cases = [
        (['tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SAVE=1'], 'automatic saving is disabled'),
        (['tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SAVE=1', 'DRY_RUN=1'], 'automatic saving is disabled'),
        (['collect', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0', 'SPEED=60', 'CSV=1'], 'drop CSV=1'),
        (['tune', 'CARRIAGE=xc'], 'pass CHIP='),
        (['find-speed', 'CARRIAGE=wc'], 'pass CHIP='),
        (['tune', 'CARRIAGE=xc', 'CHIP=adxl345 tool0'], 'exact section case'),
        (['tune', 'CARRIAGE=xc', 'CHIP=lis2dw'], 'not a configured accelerometer'),
        (['tune', 'CARRIAGE=xc,wc', 'CHIP=adxl345 Tool0'], 'two carriages on axis X'),
        (['demo', 'CARRIAGE=xc,wc', 'CHIP=adxl345 Tool0'], 'two carriages on axis X'),
        (['tune', 'CARRIAGE=yrc', 'CHIP=adxl345 Tool0'], r'\[extra_carriage\].*CARRIAGE=ylc'),
        (['tune', 'CARRIAGE=zc', 'CHIP=adxl345 Tool0'], '#138'),
        (['tune', 'CARRIAGE=unknown', 'CHIP=adxl345 Tool0'], 'unknown CARRIAGE='),
        (['tune', 'MOTOR=A'], 'drop MOTOR='),
    ]
    for argv, pattern in refusal_cases:
        with pytest.raises(SystemExit, match=pattern):
            cli.main(argv)

    assert mk.front.scripts == []
    enable_state = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert all(enabled is False for enabled in enable_state.values())

    # 3. Live SET_STEPPER_CARRIAGES tampering on X blocks tuning Y (because G28 homes X and Y).
    assert mk.front.run('SET_STEPPER_CARRIAGES STEPPER=motor_x CARRIAGES=-xc') is None
    mk.front.scripts.clear()
    with pytest.raises(SystemExit, match='SET_STEPPER_CARRIAGES'):
        cli.main(['find-speed', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0'])
    assert mk.front.scripts == []

    # 4. Active COPY mode on IDEX blocks pre-motion with zero G-code.
    mk_copy = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    assert mk_copy.front.run('G28 X Y Z\nSET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY') is None
    mk_copy.front.scripts.clear()
    _bind_front(monkeypatch, mk_copy)
    with pytest.raises(SystemExit, match='COPY'):
        cli.main(['find-speed', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0'])
    assert mk_copy.front.scripts == []

    # 5. Zero safe_distance on multi-carriage IDEX axis is refused with zero G-code.
    zero_safe_cfg = _edit_cfg(
        _vostok9_two_sensors_guard_cfg(),
        updates={'dual_carriage wc': {'safe_distance': '0'}},
    )
    mk_zero = klipper_front.FrontMoonraker(source, zero_safe_cfg)
    _bind_front(monkeypatch, mk_zero)
    with pytest.raises(SystemExit, match='safe_distance > 0'):
        cli.main(['find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0'])
    assert mk_zero.front.scripts == []

    assert _snapshot_tree(seeded_home) == before


def test_carriage_dry_run_prints_motion_plan_and_quotes_chip_with_zero_gcode_and_zero_writes(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    absent_home = tmp_path / 'absent-home'
    _bind_results_home(monkeypatch, absent_home)
    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    _bind_front(monkeypatch, mk)

    assert cli.main(['tune', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0', 'DRY_RUN=1']) == 0
    out_tune = capsys.readouterr().out
    assert '=== Carriage xc (carriage:xc) ===' in out_tune
    assert '=== Carriage ylc (carriage:ylc) ===' in out_tune
    assert 'safe X range [-52.0, 300.0] mm' in out_tune
    assert 'safe Y range [0.0, 300.0] mm' in out_tune
    assert 'stepper motor_yl, stepper motor_yr' in out_tune

    assert cli.main(['find-speed', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1', 'DRY_RUN=1']) == 0
    out_wc = capsys.readouterr().out
    assert 'safe X range [0.0, 352.0] mm' in out_wc
    assert 'peer xc parked INACTIVE' in out_wc

    # command_line quotes CHIP with spaces and omits classic MOTOR= when CARRIAGE= is set.
    line = cli.command_line('tune', carriage='xc', chip='adxl345 Tool0', speed=58)
    assert line == 'CHOPPER_TUNE CARRIAGE=xc CHIP="adxl345 Tool0" SPEED=58'

    assert mk.front.scripts == []
    assert not absent_home.exists()


def test_find_speed_and_collect_on_xc_wc_and_coupled_ylc_preserve_addressing_and_group_keys(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)

    # 1. Speed scan on xc (single motor on IDEX X primary).
    assert cli.main([
        'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
        'MIN_SPEED=50', 'MAX_SPEED=70', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
    ]) == 0
    out_scan = capsys.readouterr().out
    assert 'IDEX axis X carriage xc: Klipper-tracked post-G28 coordinate -52.000 mm (via guarded PRIMARY switch, no G1)' in out_scan
    assert 'IDEX axis X carriage wc: Klipper-tracked post-G28 coordinate 352.000 mm (via guarded PRIMARY switch, no G1)' in out_scan
    assert 'CHIP="adxl345 Tool0"' in out_scan
    assert not any('SET_DUAL_CARRIAGE' in script for script in mk.front.scripts)
    assert any('CHOPPER_GUARD_ACTIVATE_CARRIAGE' in script for script in mk.front.scripts)

    # Verify zero raw G1 moves were sent — every toolhead move ran via CHOPPER_GUARD_MOVE on X only.
    assert not any(
        line.strip().startswith(('G0 ', 'G1 '))
        for script in mk.front.scripts
        for line in script.splitlines()
    )
    assert all(m['start'][1] == pytest.approx(m['end'][1]) for m in mk.front.head_moves)
    assert all(m['stepper_speeds']['stepper motor_w'] == 0.0 for m in mk.front.head_moves)

    # 2. Register search on xc, wc, and coupled ylc.
    for carriage, chip in (
        ('xc', 'adxl345 Tool0'),
        ('wc', 'adxl345 Tool1'),
        ('ylc', 'adxl345 Tool0'),
    ):
        before_moves = len(mk.front.head_moves)
        assert cli.main([
            'collect', f'CARRIAGE={carriage}', f'CHIP={chip}',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ]) == 0
        capsys.readouterr()
        new_moves = mk.front.head_moves[before_moves:]
        assert new_moves
        if carriage == 'xc':
            assert all(m['stepper_speeds']['stepper motor_x'] > 0.0 for m in new_moves)
            assert all(m['stepper_speeds']['stepper motor_w'] == 0.0 for m in new_moves)
            assert all(m['start'][1] == pytest.approx(m['end'][1]) for m in new_moves)
        elif carriage == 'wc':
            assert all(m['stepper_speeds']['stepper motor_w'] > 0.0 for m in new_moves)
            assert all(m['stepper_speeds']['stepper motor_x'] == 0.0 for m in new_moves)
            assert all(m['start'][1] == pytest.approx(m['end'][1]) for m in new_moves)
        else:
            # Coupled Y rail drives BOTH motor_yl and motor_yr synchronously while X stays parked.
            assert all(m['stepper_speeds']['stepper motor_yl'] > 0.0 for m in new_moves)
            assert all(m['stepper_speeds']['stepper motor_yr'] > 0.0 for m in new_moves)
            assert all(m['stepper_speeds']['stepper motor_x'] == 0.0 for m in new_moves)
            assert all(m['stepper_speeds']['stepper motor_w'] == 0.0 for m in new_moves)
            assert all(m['start'][0] == pytest.approx(m['end'][0]) for m in new_moves)

    # Verify SET_STEPPER_ENABLE quoted full names while SET_TMC_FIELD/DUMP_TMC used short mux names.
    joined_scripts = '\n'.join(mk.front.scripts)
    assert 'SET_STEPPER_ENABLE STEPPER="stepper motor_x" ENABLE=1' in joined_scripts
    assert 'SET_STEPPER_ENABLE STEPPER="stepper motor_w" ENABLE=1' in joined_scripts
    assert 'SET_STEPPER_ENABLE STEPPER="stepper motor_yl" ENABLE=1' in joined_scripts
    assert 'SET_STEPPER_ENABLE STEPPER="stepper motor_yr" ENABLE=1' in joined_scripts
    assert 'SET_TMC_FIELD STEPPER=motor_x ' in joined_scripts
    assert 'SET_TMC_FIELD STEPPER=motor_w ' in joined_scripts
    assert 'SET_TMC_FIELD STEPPER=motor_yl ' in joined_scripts
    assert 'SET_TMC_FIELD STEPPER=motor_yr ' in joined_scripts
    assert 'SET_TMC_FIELD STEPPER=stepper ' not in joined_scripts

    # Verify state.json stores all three distinct DriveGroup.group_key entries without collision.
    state = json.loads((home / 'state.json').read_text(encoding='utf-8'))
    assert {'carriage:xc', 'dual_carriage:wc', 'carriage:ylc'} <= set(state)
    assert all(state[k].get('regs') for k in ('carriage:xc', 'dual_carriage:wc', 'carriage:ylc'))

    # Resuming xc's dataset under CARRIAGE=wc is refused before motion or DUMP_TMC.
    xc_ds = next(
        p for p in sorted((home / 'datasets').iterdir())
        if json.loads((p / 'manifest.json').read_text(encoding='utf-8')).get('group_key') == 'carriage:xc'
        and json.loads((p / 'manifest.json').read_text(encoding='utf-8')).get('search') == 'grid'
    )
    mk.front.scripts.clear()
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    with pytest.raises(SystemExit, match='carriage:xc.*dual_carriage:wc'):
        cli.main([
            'collect', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
            f'DATASET={xc_ds}', 'SPEED=60', 'YES=1',
        ])
    assert mk.front.scripts == []


def test_tune_and_demo_sequential_carriages_publish_manual_save_and_separate_group_speeds(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)

    # 1. Tune xc at SPEED=54, wc at SPEED=68, then xc,ylc sequentially without SAVE=1.
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SPEED=54',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3', 'TPFD=4',
    ]) == 0
    assert cli.main([
        'tune', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1', 'SPEED=68',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3', 'TPFD=4',
    ]) == 0
    assert cli.main([
        'tune', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0', 'SPEED=62',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3', 'TPFD=4',
    ]) == 0
    out_tune = capsys.readouterr().out

    # No automatic config upload or Klipper restart occurred.
    assert mk.uploads == []
    assert mk.restarts == 0
    rev = json.loads((home / 'review.json').read_text(encoding='utf-8'))
    assert rev['carriages'] == ['ylc']
    assert rev['group_keys'] == ['carriage:ylc']
    assert 'CHOPPER_SAVE CARRIAGE=ylc REVIEW=' in out_tune

    # known_speed distinguishes carriage:xc (54) from dual_carriage:wc (68) on the same X axis.
    assert demo.known_speed('x', group_key='carriage:xc') == 54
    assert demo.known_speed('x', group_key='dual_carriage:wc') == 68
    assert demo.known_speed('y', group_key='carriage:ylc') == 62

    # 2. Simulate saved tuned registers in config and run sequential CHOPPER_DEMO on xc,ylc and wc.
    tuned_cfg = (
        _vostok9_two_sensors_guard_cfg()
        .replace('[tmc5160 stepper motor_x]\n', '[tmc5160 stepper motor_x]\ndriver_TOFF: 4\ndriver_HEND: 3\n')
        .replace('[tmc5160 stepper motor_w]\n', '[tmc5160 stepper motor_w]\ndriver_TOFF: 4\ndriver_HEND: 3\n')
        .replace('[tmc5160 stepper motor_yl]\n', '[tmc5160 stepper motor_yl]\ndriver_TOFF: 4\ndriver_HEND: 3\n')
        .replace('[tmc5160 stepper motor_yr]\n', '[tmc5160 stepper motor_yr]\ndriver_TOFF: 4\ndriver_HEND: 3\n')
    )
    mk_demo = klipper_front.FrontMoonraker(source, tuned_cfg)
    mk_demo.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk_demo.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk_demo)

    assert cli.main([
        'demo', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0',
        'ROUNDS=2', 'REPEATS=1', 'MEASURE_TIME=0.45',
    ]) == 0
    out_demo_xy = capsys.readouterr().out
    assert 'Using resonance speed 54 mm/s from the last motor xc run' in out_demo_xy
    assert 'Using resonance speed 62 mm/s from the last motor ylc run' in out_demo_xy
    # Every move in sequential generic_cartesian demo is strictly single-axis (never diagonal).
    assert all(
        m['start'][0] == pytest.approx(m['end'][0]) or m['start'][1] == pytest.approx(m['end'][1])
        for m in mk_demo.front.head_moves
    )

    assert cli.main([
        'demo', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
        'REPORT=1', 'ITERATIONS=2', 'MEASURE_TIME=0.45',
    ]) == 0
    out_demo_wc = capsys.readouterr().out
    assert 'Using resonance speed 68 mm/s from the last motor wc run' in out_demo_wc


def test_stream_liveness_probe_rejects_unmounted_flatline_nan_overflow_and_logs_crosstalk(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # 1. Wrong sensor chosen for wc (Tool0 sits on parked xc with 0 crosstalk -> ratio ~1.0 < 2.0).
    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'), crosstalk=0.0)
    mk.front.mount_sensor('adxl345 Tool1', ('wc',), crosstalk=0.0)
    _bind_front(monkeypatch, mk)

    with pytest.raises(SystemExit, match='failed stream liveness probe on CARRIAGE=wc'):
        cli.main([
            'collect', 'CARRIAGE=wc', 'CHIP=adxl345 Tool0',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    capsys.readouterr()

    # 2. Flatline, NaN, overflow, and dropped stream faults are all rejected during the probe.
    for fault_kwargs, pattern in (
        ({'flatline': True}, 'flatlined'),
        ({'non_finite': True}, 'non-finite'),
        ({'overflows': 2}, 'overflow'),
        ({'drop': True}, 'stalled|samples'),
    ):
        mk_fault = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
        mk_fault.front.mount_sensor('adxl345 Tool1', ('wc',))
        mk_fault.front.inject_sensor_fault('adxl345 Tool1', **fault_kwargs)
        _bind_front(monkeypatch, mk_fault)
        with pytest.raises(SystemExit, match=pattern):
            cli.main([
                'collect', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
                'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2',
                'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            ])
        capsys.readouterr()

    # 3. 4% frame crosstalk (> 2.0x standstill) passes liveness probe and logs explicit crosstalk caveat.
    mk_ct = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk_ct.front.mount_sensor('adxl345 Tool0', ('xc',), crosstalk=0.04)
    _bind_front(monkeypatch, mk_ct)
    assert cli.main([
        'collect', 'CARRIAGE=wc', 'CHIP=adxl345 Tool0',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    out_ct = capsys.readouterr().out
    assert 'shared-frame crosstalk can still exceed 2.0x on a parked carriage' in out_ct


@pytest.mark.parametrize('drop_mode', ['peer_off', 'twin_disable_reenable'])
def test_continuous_xy_holding_loss_mid_run_aborts_without_move_closing_park_or_save(
        drop_mode, tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _seed_results_home(home)
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk)

    orig_measure_move = collect.measure_move
    triggered = {'fired': False, 'moves_at_drop': 0, 'homings_at_drop': 0}

    def wrapped_measure_move(hw, ds, args, record, speed, cruise, travel, direction, accel, motion,
                             attempts=2):
        if not triggered['fired']:
            triggered['fired'] = True
            if drop_mode == 'peer_off':
                assert mk.front.run('SET_STEPPER_ENABLE STEPPER="stepper motor_w" ENABLE=0') is None
            else:
                assert mk.front.run(
                    'SET_STEPPER_ENABLE STEPPER="stepper motor_yl" ENABLE=0\n'
                    'SET_STEPPER_ENABLE STEPPER="stepper motor_yl" ENABLE=1'
                ) is None
            # Klipper keeps homed_axes == 'xyz' even though holding continuity broke!
            assert set('xyz') <= set(
                mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
            )
            triggered['moves_at_drop'] = len(mk.front.head_moves)
            triggered['homings_at_drop'] = len(mk.front.homings)
        return orig_measure_move(
            hw, ds, args, record, speed, cruise, travel, direction, accel, motion, attempts
        )

    monkeypatch.setattr(collect, 'measure_move', wrapped_measure_move)
    target_carr = 'xc' if drop_mode == 'peer_off' else 'ylc'

    with pytest.raises(collect.GantryUnhomed, match='continuous holding lost'):
        cli.main([
            'collect', f'CARRIAGE={target_carr}', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])

    # Zero toolhead move and zero closing G28/final park executed after holding broke!
    assert triggered['fired'] is True
    assert len(mk.front.head_moves) == triggered['moves_at_drop']
    assert len(mk.front.homings) == triggered['homings_at_drop']
    # Save confirmation was invalidated.
    assert not (home / 'review.json').exists()
    # Normal Chopper release cleared X/Y homing and disabled X/Y, while Z stays homed and holding!
    homed_after = mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    steppers_after = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert homed_after == 'z'
    assert steppers_after['stepper motor_z'] is True
    for xy_st in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
        assert steppers_after[xy_st] is False
    # Baseline TMC5160 registers were restored before releasing X/Y.
    for tmc_sec in (
        'tmc5160 stepper motor_x',
        'tmc5160 stepper motor_w',
        'tmc5160 stepper motor_yl',
        'tmc5160 stepper motor_yr',
    ):
        assert mk.front.chips[tmc_sec].chopper()['toff'] == tmc.KLIPPER_DEFAULT_TPFD.toff


def test_firmware_g28_failure_preserves_native_motor_off_without_reenabling_z_or_retrying_g28(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _seed_results_home(home)
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    assert mk.front.run('G28 X Y Z\nG1 Z15 F600\nM400') is None
    mk.front.head_moves.clear()
    mk.front.homings.clear()
    _bind_front(monkeypatch, mk)

    # Inject a real firmware homing failure inside kin.home so PrinterHoming.cmd_G28's
    # native exception handler runs stepper_enable.motor_off() (disabling ALL motors including Z).
    def fail_g28(_homing_state):
        raise mk.front.printer.command_error('Endstop x still triggered after retract')

    monkeypatch.setattr(mk.front.toolhead.get_kinematics(), 'home', fail_g28)
    mk.front.scripts.clear()

    with pytest.raises(collect.GantryUnhomed, match='disabled all motors.*check Z position'):
        cli.main([
            'find-speed', 'CARRIAGE=ylc', 'CHIP=adxl345',
            'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
        ])

    assert mk.front.head_moves == []
    # CHOPPER_GUARD_HOME was attempted once and never retried.
    guard_homes = [
        line for script in mk.front.scripts for line in script.splitlines()
        if line.strip().startswith('CHOPPER_GUARD_HOME')
    ]
    assert len(guard_homes) == 1
    # All motors (including Z!) remain disabled and unhomed as Klipper's native motor_off left them,
    # and no SET_STEPPER_ENABLE ran after CHOPPER_GUARD_HOME failed.
    idx_home = next(i for i, s in enumerate(mk.front.scripts) if 'CHOPPER_GUARD_HOME' in s)
    after_home_scripts = '\n'.join(mk.front.scripts[idx_home + 1:])
    assert 'SET_STEPPER_ENABLE' not in after_home_scripts
    assert mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == ''
    steppers_after = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert all(enabled is False for enabled in steppers_after.values())
    assert not (home / 'review.json').exists()


def test_chopper_stop_during_generic_carriage_run_restores_registers_rehomes_and_blocks_save(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)

    orig_measure_move = collect.measure_move
    moves_done = {'n': 0}

    def stop_on_second_move(*a, **kw):
        res = orig_measure_move(*a, **kw)
        moves_done['n'] += 1
        if moves_done['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(collect, 'measure_move', stop_on_second_move)

    with pytest.raises(SystemExit) as exc:
        cli.main([
            'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4:5', 'HSTRT=5', 'HEND=3',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert exc.value.code == 143

    # Both coupled Y drivers restored to stock baseline registers and closing guarded G28 ran.
    for tmc_sec in ('tmc5160 stepper motor_yl', 'tmc5160 stepper motor_yr'):
        assert mk.front.chips[tmc_sec].chopper()['toff'] == tmc.KLIPPER_DEFAULT_TPFD.toff
        assert mk.front.chips[tmc_sec].chopper()['hend'] == tmc.KLIPPER_DEFAULT_TPFD.hend
    assert len(mk.front.homings) == 2
    assert not (home / 'review.json').exists()
    ds_dir = next((home / 'datasets').iterdir())
    manifest = json.loads((ds_dir / 'manifest.json').read_text(encoding='utf-8'))
    assert manifest.get('cleanup_complete') is False
    assert manifest.get('winner') is None


def test_independent_driver_restore_recovers_second_y_twin_when_first_driver_write_fails(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _seed_results_home(home)
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk)

    orig_restore_chopper = rail.restore_chopper

    def fail_motor_yl_restore(kl, drive):
        if drive.tmc_stepper == 'motor_yl':
            raise klippy.KlippyError('Unable to write tmc spi motor_yl register CHOPCONF')
        return orig_restore_chopper(kl, drive)

    monkeypatch.setattr(rail, 'restore_chopper', fail_motor_yl_restore)

    with pytest.raises(collect.RegistersStuck, match='motor_yl'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])

    # motor_yr STILL recovered its stock baseline registers even though motor_yl failed first!
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['toff'] == tmc.KLIPPER_DEFAULT_TPFD.toff
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['hend'] == tmc.KLIPPER_DEFAULT_TPFD.hend
    # motor_yl remained on the failed candidate registers, closing G28 was skipped (only 1 G28 from prepare
    # plus initial G28 Z = 2 homings total), X/Y homing was cleared while Z stayed homed, and Save was blocked!
    assert mk.front.chips['tmc5160 stepper motor_yl'].chopper()['toff'] == 4
    assert [h['axes'] for h in mk.front.homings] == ['z', 'xy']
    assert mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == 'z'
    assert not (home / 'review.json').exists()


def test_long_custom_carriage_names_fit_16_column_lcd_display(tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    long_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        renames={'carriage ylc': 'carriage Gantry_Alpha_Long'},
        updates={
            'extra_carriage yrc': {'primary_carriage': 'Gantry_Alpha_Long'},
            'stepper motor_yl': {'carriages': 'Gantry_Alpha_Long'},
        },
    )
    mk = klipper_front.FrontMoonraker(source, long_cfg)
    mk.front.mount_sensor('adxl345', ('xc', 'Gantry_Alpha_Long'))
    _bind_front(monkeypatch, mk)

    assert cli.main([
        'tune', 'CARRIAGE=Gantry_Alpha_Long', 'CHIP=adxl345', 'SPEED=60',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3', 'TPFD=4',
    ]) == 0
    capsys.readouterr()


def test_collect_preserves_g91_relative_mode_and_modal_feedrate_on_success_and_error(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F500\nM204 S3200\nG91\nM400') is None
    _bind_front(monkeypatch, mk)

    # 1. Normal completion restores G91, modal F500, and M204 S3200.
    assert cli.main([
        'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    capsys.readouterr()

    gm_after = mk.front.status({
        'gcode_move': ['absolute_coordinates', 'speed'],
        'toolhead': ['max_accel', 'position'],
    })
    assert gm_after['gcode_move']['absolute_coordinates'] is False
    assert gm_after['gcode_move']['speed'] == pytest.approx(500.0)
    assert gm_after['toolhead']['max_accel'] == pytest.approx(3200.0)

    # Next relative move without F uses G91 and modal F500 (500/60 = 8.3333 mm/s).
    before_n = len(mk.front.head_moves)
    assert mk.front.run('G1 Z-2\nM400') is None
    rel_move = mk.front.head_moves[before_n]
    assert rel_move['end'][2] == pytest.approx(18.0)
    assert rel_move['speed'] == pytest.approx(500.0 / 60.0, rel=1e-4)

    # 2. Error exit during prepare/probe also restores G91, modal F500, and M204 S3200.
    mk.front.inject_sensor_fault('adxl345', flatline=True)
    with pytest.raises(SystemExit, match='flatlined'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    capsys.readouterr()

    gm_err = mk.front.status({
        'gcode_move': ['absolute_coordinates', 'speed'],
        'toolhead': ['max_accel', 'position'],
    })
    assert gm_err['gcode_move']['absolute_coordinates'] is False
    assert gm_err['gcode_move']['speed'] == pytest.approx(500.0)
    assert gm_err['toolhead']['max_accel'] == pytest.approx(3200.0)
    before_err_n = len(mk.front.head_moves)
    assert mk.front.run('G1 Z-1\nM400') is None
    assert mk.front.head_moves[before_err_n]['end'][2] == pytest.approx(17.0)
    assert mk.front.head_moves[before_err_n]['speed'] == pytest.approx(500.0 / 60.0, rel=1e-4)


def test_hijacked_set_dual_carriage_macro_is_refused_before_homing_and_never_executes(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)

    hijack_cfg = (
        _vostok9_two_sensors_guard_cfg()
        + '\n[gcode_macro SET_DUAL_CARRIAGE]\n'
        'rename_existing: _ORIG_DC\n'
        'gcode:\n'
        '  G1 Z10 F1800\n'
        '  _ORIG_DC {rawparams}\n'
    )
    mk = klipper_front.FrontMoonraker(source, hijack_cfg)
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600\nM400') is None
    mk.front.scripts.clear()
    mk.front.head_moves.clear()
    mk.front.homings.clear()
    _bind_front(monkeypatch, mk)

    for argv in (
        [
            'collect', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ],
        [
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
            'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
        ],
    ):
        with pytest.raises(SystemExit, match='SET_DUAL_CARRIAGE'):
            cli.main(argv)

    assert mk.front.scripts == []
    assert mk.front.head_moves == []
    assert mk.front.homings == []
    assert mk.front.status({'toolhead': ['position']})['toolhead']['position'][2] == pytest.approx(20.0)
    assert _snapshot_tree(seeded_home) == before


def test_holding_loss_right_before_closing_guard_home_aborts_without_g28_and_returns_nonzero(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _seed_results_home(home)
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600\nM400') is None
    mk.front.homings.clear()
    _bind_front(monkeypatch, mk)

    orig_run = mk.front.run
    home_calls = {'count': 0}

    def intercept_second_guard_home(script):
        if 'CHOPPER_GUARD_HOME' in script:
            home_calls['count'] += 1
            if home_calls['count'] == 2:
                orig_run(
                    'SET_STEPPER_ENABLE STEPPER="stepper motor_w" ENABLE=0\n'
                    'SET_STEPPER_ENABLE STEPPER="stepper motor_w" ENABLE=1'
                )
        return orig_run(script)

    monkeypatch.setattr(mk.front, 'run', intercept_second_guard_home)

    with pytest.raises(collect.GantryUnhomed, match='continuous holding lost'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])

    assert home_calls['count'] == 2
    # Only the initial G28 XY ran; the closing G28 was blocked inside CHOPPER_GUARD_HOME!
    assert len(mk.front.homings) == 1
    assert not (home / 'review.json').exists()
    assert mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == 'z'


def test_scaled_carriage_kinematics_enforce_motor_speed_caps_and_head_accel_limits_in_trapq(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # 1. carriages: 0.5*xc with max_velocity=100 caps motor speed at 50 mm/s.
    half_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'printer': {'max_velocity': '100', 'max_accel': '10000'},
            'stepper motor_x': {'carriages': '0.5*xc'},
        },
    )
    mk_half = klipper_front.FrontMoonraker(source, half_cfg)
    mk_half.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_half)

    for argv in (
        [
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ],
        ['find-speed', 'CARRIAGE=xc', 'CHIP=adxl345', 'YES=1'],
        ['tune', 'CARRIAGE=xc', 'CHIP=adxl345'],
    ):
        with pytest.raises(SystemExit, match='max_velocity.*50'):
            cli.main(argv)
    assert mk_half.front.scripts == []

    # Valid SPEED=40 (head 80 mm/s <= 100) and Find Speed 20..40 match trapq motor speeds.
    assert cli.main([
        'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
        'MIN_SPEED=20', 'MAX_SPEED=40', 'STEP=20', 'MEASURE_TIME=0.45', 'YES=1',
    ]) == 0
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=40',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3', 'TPFD=4',
    ]) == 0
    capsys.readouterr()
    assert all(m['speed'] <= 100.0 + 1e-6 for m in mk_half.front.head_moves)
    assert all(m['accel'] <= 10000.0 + 1e-6 for m in mk_half.front.head_moves)
    assert any(
        abs(m['stepper_speeds']['stepper motor_x'] - 40.0) < 1e-3
        and abs(m['speed'] - 80.0) < 1e-3
        for m in mk_half.front.head_moves
    )

    # 2. carriages: 2*xc with max_velocity=100 allows motor SPEED=120 (head 60 mm/s <= 100).
    double_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'printer': {'max_velocity': '100', 'max_accel': '10000'},
            'stepper motor_x': {'carriages': '2*xc'},
        },
    )
    mk_dbl = klipper_front.FrontMoonraker(source, double_cfg)
    mk_dbl.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_dbl)
    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
        'SPEED=120', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    capsys.readouterr()
    assert all(m['speed'] <= 100.0 + 1e-6 for m in mk_dbl.front.head_moves)
    assert any(
        abs(m['stepper_speeds']['stepper motor_x'] - 120.0) < 1e-3
        and abs(m['speed'] - 60.0) < 1e-3
        for m in mk_dbl.front.head_moves
    )

    # 3. carriages: 0.05*xc, max_velocity=500, max_accel=10000, SPEED=15:
    # M204 never exceeds configured max_accel (10000), probe succeeds, and trapq motor speed is 15.0.
    fine_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'printer': {'max_velocity': '500', 'max_accel': '10000'},
            'stepper motor_x': {'carriages': '0.05*xc'},
        },
    )
    mk_fine = klipper_front.FrontMoonraker(source, fine_cfg)
    mk_fine.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_fine)

    with pytest.raises(SystemExit, match='ACCEL=.*max_accel'):
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
            'SPEED=15', 'ACCEL=1000', 'SEARCH=grid', 'TBL=2', 'TOFF=4', 'HSTRT=5', 'HEND=3',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert mk_fine.front.scripts == []

    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
        'SPEED=15', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    capsys.readouterr()
    assert all(m['accel'] <= 10000.0 + 1e-6 for m in mk_fine.front.head_moves)
    assert all(m['speed'] <= 500.0 + 1e-6 for m in mk_fine.front.head_moves)
    assert any(
        abs(m['stepper_speeds']['stepper motor_x'] - 15.0) < 1e-3
        and abs(m['speed'] - 300.0) < 1e-3
        for m in mk_fine.front.head_moves
    )


def test_dataset_resume_refuses_different_chip_or_kinematic_scale_before_gcode_or_file_edits(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',), crosstalk=0.25)
    _bind_front(monkeypatch, mk)

    ds_collect = home / 'datasets' / 'manual_xc_collect'
    ds_scan = home / 'datasets' / 'manual_xc_scan'
    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'DATASET={ds_collect}',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    assert cli.main([
        'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'DATASET={ds_scan}',
        'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
    ]) == 0
    capsys.readouterr()

    # Seed an extruder review and snapshot all files before attempting invalid resumes.
    (home / 'review.json').write_text(
        json.dumps({'id': '0123456789abcdef', 'kind': 'extruder', 'lines': ['Extruder tuned']}),
        encoding='utf-8',
    )
    snap_before = _snapshot_tree(home)
    mk.front.scripts.clear()

    # 1. Different CHIP= on same CARRIAGE=xc is refused before G-code or file changes.
    for argv in (
        [
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345 Tool1', f'DATASET={ds_collect}',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ],
        [
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool1', f'DATASET={ds_scan}',
            'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
        ],
    ):
        with pytest.raises(SystemExit, match='adxl345 Tool0.*adxl345 Tool1'):
            cli.main(argv)
    assert mk.front.scripts == []
    assert _snapshot_tree(home) == snap_before

    # 2. Changed kinematic binding (0.5*xc under the same carriage:xc key) is refused too.
    scaled_cfg = _edit_cfg(
        _vostok9_two_sensors_guard_cfg(),
        updates={'stepper motor_x': {'carriages': '0.5*xc'}},
    )
    mk_scaled = klipper_front.FrontMoonraker(source, scaled_cfg)
    mk_scaled.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_scaled)
    for argv in (
        [
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'DATASET={ds_collect}',
            'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ],
        [
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'DATASET={ds_scan}',
            'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10', 'MEASURE_TIME=0.45', 'YES=1',
        ],
    ):
        with pytest.raises(SystemExit, match='kin_coeffs|vector|start a new dataset'):
            cli.main(argv)
    assert mk_scaled.front.scripts == []
    assert _snapshot_tree(home) == snap_before


def test_m220_speed_factor_refuses_pre_motion_preserving_m220_and_review_and_dry_run_explains_ignored_flags(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    assert mk.front.run('M220 S80') is None
    mk.front.scripts.clear()
    _bind_front(monkeypatch, mk)

    with pytest.raises(SystemExit, match='M220 S100'):
        cli.main(['tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SPEED=60'])

    assert mk.front.scripts == []
    assert mk.front.homings == []
    assert mk.front.status({'gcode_move': ['speed_factor']})['gcode_move']['speed_factor'] == pytest.approx(0.8)
    assert _snapshot_tree(seeded_home) == before

    # CHOPPER_TUNE DRY_RUN=1 without CARRIAGE= keeps the full overview while explaining
    # why CHIP=, MOTOR= (including MOTOR=AB and single-group MOTOR=B), and SAVE=1 are ignored.
    assert cli.main([
        'tune', 'DRY_RUN=1', 'MOTOR=AB', 'CHIP=adxl345 Tool0', 'SAVE=1',
    ]) == 0
    out_ab = capsys.readouterr().out
    assert '=== generic_cartesian preview' in out_ab
    assert 'MOTOR=AB' in out_ab
    assert 'CHIP="adxl345 Tool0"' in out_ab or 'adxl345 Tool0' in out_ab
    assert 'SAVE=1' in out_ab

    assert cli.main(['tune', 'DRY_RUN=1', 'MOTOR=B']) == 0
    out_b = capsys.readouterr().out
    assert 'MOTOR=B' in out_b
    assert 'CARRIAGE=' in out_b
    assert mk.front.scripts == []
    assert _snapshot_tree(seeded_home) == before


def test_overheating_driver_releases_xy_motors_and_clears_xy_homing_while_preserving_z_and_print_safety(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk)

    orig_run = mk.front.run
    meas_moves = 0

    def overheat_after_first_meas(script: str):
        nonlocal meas_moves
        res = orig_run(script)
        if 'CHOPPER_GUARD_MOVE' in script and 'WAIT=0' in script:
            meas_moves += 1
            if meas_moves == 1:
                # Probe move is WAIT=0 #1; first grid move is WAIT=0 #2 -> overheat on #2!
                pass
            elif meas_moves == 2:
                mk.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
                mk.front.printer.reactor.poll_drivers()
        return res

    monkeypatch.setattr(mk.front, 'run', overheat_after_first_meas)

    with pytest.raises(collect.DriverTooHot) as hot_exc:
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert 'motor disable not confirmed' not in str(hot_exc.value)
    st_after = mk.front.status({
        'toolhead': ['homed_axes'],
        'stepper_enable': ['steppers'],
    })
    assert st_after['toolhead']['homed_axes'] == 'z'
    steppers = st_after['stepper_enable']['steppers']
    for xy_name in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
        assert steppers[xy_name] is False
    assert steppers['stepper motor_z'] is True

    # Sub-case: if a print started concurrently when overheating is detected, do NOT disable
    # X/Y motors or home into the active print.
    mk_busy = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_busy.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_busy.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk_busy)
    orig_busy_run = mk_busy.front.run
    busy_meas = 0
    is_printing_flag = False
    mk_busy.front.printer.objects['print_stats'] = SimpleNamespace(
        get_status=lambda _t: {'state': 'printing' if is_printing_flag else 'standby'}
    )

    def overheat_with_active_print(script: str):
        nonlocal busy_meas, is_printing_flag
        res = orig_busy_run(script)
        if 'CHOPPER_GUARD_MOVE' in script and 'WAIT=0' in script:
            busy_meas += 1
            if busy_meas == 2:
                mk_busy.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
                klipper_front.sleep(1.1)
                mk_busy.front.printer.reactor.poll_drivers()
                is_printing_flag = True
        return res

    monkeypatch.setattr(mk_busy.front, 'run', overheat_with_active_print)
    with pytest.raises(collect.DriverTooHot, match='print is active'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    busy_steppers = mk_busy.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert busy_steppers['stepper motor_yl'] is True
    assert busy_steppers['stepper motor_z'] is True


def test_sigterm_or_unknown_holding_in_failed_stops_immediately_without_extra_moves(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk)

    orig_capture = collect.capture_stream
    capture_calls = 0

    def fail_first_meas_capture(hw, script, duration, check=None):
        nonlocal capture_calls
        if 'CHOPPER_GUARD_MOVE' in script:
            capture_calls += 1
            # Probe uses rail.capture_stream; call #1 here is the first grid measurement move.
            if capture_calls == 1:
                orig_capture(hw, script, duration, check)
                raise collect.KlippyError('simulated post-move stream error')
        return orig_capture(hw, script, duration, check)

    monkeypatch.setattr(collect, 'capture_stream', fail_first_meas_capture)

    orig_failed = rail.GenericCarriageMove.failed
    sigterm_sent = False

    def sigterm_inside_failed_query(self, error):
        nonlocal sigterm_sent
        orig_query = self._query_guard_bundle

        def query_raising_sigterm():
            nonlocal sigterm_sent
            if not sigterm_sent:
                sigterm_sent = True
                jobs.mark_stopped()
                raise SystemExit(143)
            return orig_query()

        self._query_guard_bundle = query_raising_sigterm
        try:
            return orig_failed(self, error)
        finally:
            self._query_guard_bundle = orig_query

    monkeypatch.setattr(rail.GenericCarriageMove, 'failed', sigterm_inside_failed_query)

    with pytest.raises(SystemExit) as stop_exc:
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:5', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert stop_exc.value.code == 143
    # Probe move (1) + first measurement move (1) = 2 total WAIT=0 moves; zero extra moves after SIGTERM!
    wait0_moves = [s for s in mk.front.scripts if 'CHOPPER_GUARD_MOVE' in s and 'WAIT=0' in s]
    assert len(wait0_moves) == 2

    # Sub-case: non-stop RPC error during _query_guard_bundle in failed() (unknown holding)
    # must abort immediately with GantryUnhomed instead of retrying more moves.
    mk2 = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk2.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk2.front.run('G28 Z\nG1 Z20 F600') is None
    _bind_front(monkeypatch, mk2)
    capture_calls = 0

    def rpc_error_inside_failed(self, error):
        orig_query = self._query_guard_bundle
        called = False

        def broken_query():
            nonlocal called
            if not called:
                called = True
                raise collect.KlippyError('temporary query failure')
            return orig_query()

        self._query_guard_bundle = broken_query
        try:
            return orig_failed(self, error)
        finally:
            self._query_guard_bundle = orig_query

    monkeypatch.setattr(rail.GenericCarriageMove, 'failed', rpc_error_inside_failed)
    with pytest.raises(collect.GantryUnhomed):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:5', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    wait0_moves_2 = [s for s in mk2.front.scripts if 'CHOPPER_GUARD_MOVE' in s and 'WAIT=0' in s]
    assert len(wait0_moves_2) == 2
    assert mk2.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == 'z'


def test_live_velocity_limit_and_m204_macro_override_are_rejected_and_tune_checks_speed_before_invalidation(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    # 1. Tune SPEED=600 (> max_velocity=500) must refuse BEFORE review.invalidate() or summary refresh.
    seeded_home = tmp_path / 'seeded-home'
    before_seeded = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    mk_tune = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk_tune.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_tune)

    with pytest.raises(SystemExit, match='max_velocity|SPEED|600'):
        cli.main(['tune', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0', 'SPEED=600'])
    assert mk_tune.front.scripts == []
    assert _snapshot_tree(seeded_home) == before_seeded

    # 2. Runtime SET_VELOCITY_LIMIT VELOCITY=30 right before F=3600 (60 mm/s) must be rejected
    # by CHOPPER_GUARD_MOVE without queuing a clamped 30 mm/s measurement move.
    home_vel = tmp_path / 'vel-home'
    _bind_results_home(monkeypatch, home_vel)
    mk_vel = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_vel.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_vel)
    orig_vel_run = mk_vel.front.run
    injected_vel = False

    def clamp_velocity_before_f3600(script: str):
        nonlocal injected_vel
        if not injected_vel and 'CHOPPER_GUARD_MOVE' in script and 'F=3600.000' in script:
            injected_vel = True
            orig_vel_run('SET_VELOCITY_LIMIT VELOCITY=30')
        return orig_vel_run(script)

    monkeypatch.setattr(mk_vel.front, 'run', clamp_velocity_before_f3600)
    with pytest.raises(SystemExit, match='max_velocity|SET_VELOCITY_LIMIT'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert not any(abs(m['speed'] - 30.0) < 1e-3 for m in mk_vel.front.head_moves)

    # 3. [gcode_macro M204] with rename_existing: M204.1 capping accel to S50 must be rejected
    # before recording under-accelerated moves.
    m204_cfg = (
        _vostok9_single_sensor_guard_cfg()
        + '\n[gcode_macro M204]\n'
        + 'rename_existing: M204.1\n'
        + 'gcode:\n'
        + '    M204.1 S50\n'
    )
    home_m204 = tmp_path / 'm204-home'
    _bind_results_home(monkeypatch, home_m204)
    mk_m204 = klipper_front.FrontMoonraker(source, m204_cfg)
    mk_m204.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_m204)
    with pytest.raises(SystemExit, match='max_accel|M204'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert not any(abs(m['accel'] - 50.0) < 1e-3 for m in mk_m204.front.head_moves)


def test_set_tmc_field_macro_and_corrupted_stream_windows_cannot_produce_false_winners(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    # 1. [gcode_macro SET_TMC_FIELD] skipping motor_yr must be refused before homing with 0 G-code.
    tmc_macro_cfg = (
        _vostok9_single_sensor_guard_cfg()
        + '\n[gcode_macro SET_TMC_FIELD]\n'
        + 'rename_existing: ORIG_SET_TMC_FIELD\n'
        + 'gcode:\n'
        + '    {% if params.STEPPER != "motor_yr" %}\n'
        + '    ORIG_SET_TMC_FIELD {rawparams}\n'
        + '    {% endif %}\n'
    )
    seeded_home = tmp_path / 'seeded-tmc'
    before_seeded = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    mk_macro = klipper_front.FrontMoonraker(source, tmc_macro_cfg)
    mk_macro.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_macro)

    with pytest.raises(SystemExit, match='SET_TMC_FIELD'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert mk_macro.front.scripts == []
    assert _snapshot_tree(seeded_home) == before_seeded

    # Also verify per-driver DUMP_TMC readback when motor_yr drops register writes without a macro.
    home_readback = tmp_path / 'readback-home'
    _bind_results_home(monkeypatch, home_readback)
    mk_rb = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_rb.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk_rb)
    yr_tmc = mk_rb.front.printer.lookup_object('tmc5160 stepper motor_yr')
    orig_set_field = yr_tmc.fields.set_field

    def drop_yr_toff4(field_name, field_value, reg_val=None, reg_name=None):
        if field_name == 'toff' and field_value == 4:
            return yr_tmc.fields.registers.get(reg_name or 'CHOPCONF', 0)
        return orig_set_field(field_name, field_value, reg_val, reg_name)

    monkeypatch.setattr(yr_tmc.fields, 'set_field', drop_yr_toff4)
    with pytest.raises(collect.RegistersStuck, match='motor_yr'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])

    # 2. Dropped middle samples (rows[74:183] -> ~35 of 144 steady samples) on TBL=3 and
    # frozen XYZ samples (rows[75:170]) on TOFF=5 under equal physical vibration must NOT win!
    home_corr = tmp_path / 'corrupt-home'
    _bind_results_home(monkeypatch, home_corr)
    mk_corr = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_corr.front.mount_sensor('adxl345', ('xc', 'ylc'))
    # Equal real vibration for all chopper combos so any "win" could only come from corruption.
    monkeypatch.setattr(
        mk_corr.front,
        'shake',
        lambda speed, _chopper: 40.0 + 600.0 * (1.0 if abs(speed - 60.0) < 5.0 else 0.1),
    )
    orig_samples = mk_corr.front.samples
    probe_done = False

    def corrupt_selected_combos(start: float, end: float, sensor=None):
        rows = orig_samples(start, end, sensor=sensor)
        if not probe_done or len(rows) < 200:
            return rows
        chop = mk_corr.front.chips['tmc5160 stepper motor_x'].chopper()
        if chop.get('tbl') == 3:
            return rows[:74] + rows[183:]
        if chop.get('toff') == 5:
            frozen = list(rows[75][1:4])
            out = [list(r) for r in rows]
            for idx in range(75, min(170, len(out))):
                out[idx][1:4] = frozen
            return out
        return rows

    orig_probe = rail.GenericCarriageMove.probe_stream_liveness

    def mark_probe_done(self):
        nonlocal probe_done
        probe_done = False
        res = orig_probe(self)
        probe_done = True
        return res

    monkeypatch.setattr(rail.GenericCarriageMove, 'probe_stream_liveness', mark_probe_done)
    monkeypatch.setattr(mk_corr.front, 'samples', corrupt_selected_combos)
    _bind_front(monkeypatch, mk_corr)

    ds_drop = home_corr / 'datasets' / 'drop_tbl3'
    code_drop = cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345', f'DATASET={ds_drop}',
        'SPEED=60', 'SEARCH=grid', 'TBL=2:3', 'TOFF=3', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ])
    man_drop = dataset.Dataset.open(ds_drop).manifest()
    assert code_drop != 0
    assert man_drop.get('winner') is None
    tbl3_rows = [
        r for r in dataset.Dataset.open(ds_drop).records()
        if r.get('kind') == 'move' and r.get('tbl') == 3
    ]
    assert tbl3_rows and all(r.get('status') == 'failed' for r in tbl3_rows)

    ds_freeze = home_corr / 'datasets' / 'freeze_toff5'
    code_freeze = cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345', f'DATASET={ds_freeze}',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=4:5', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ])
    man_freeze = dataset.Dataset.open(ds_freeze).manifest()
    assert code_freeze != 0
    assert man_freeze.get('winner') is None
    toff5_rows = [
        r for r in dataset.Dataset.open(ds_freeze).records()
        if r.get('kind') == 'move' and r.get('toff') == 5
    ]
    assert toff5_rows and all(r.get('status') == 'failed' for r in toff5_rows)

    # Demo --report on xc with tuned TOFF=5 and frozen packets must also refuse an incomplete comparison.
    cfg_tuned_toff5 = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'tmc5160 stepper motor_x': {
                'driver_TBL': '2',
                'driver_TOFF': '5',
                'driver_HSTRT': '5',
                'driver_HEND': '2',
            },
        },
    )
    mk_demo = klipper_front.FrontMoonraker(source, cfg_tuned_toff5)
    mk_demo.front.mount_sensor('adxl345', ('xc', 'ylc'))
    orig_demo_samples = mk_demo.front.samples

    def freeze_demo_toff5(start: float, end: float, sensor=None):
        rows = orig_demo_samples(start, end, sensor=sensor)
        if not probe_done or len(rows) < 200:
            return rows
        chop = mk_demo.front.chips['tmc5160 stepper motor_x'].chopper()
        if chop.get('toff') == 5:
            frozen = list(rows[75][1:4])
            out = [list(r) for r in rows]
            for idx in range(75, min(170, len(out))):
                out[idx][1:4] = frozen
            return out
        return rows

    monkeypatch.setattr(mk_demo.front, 'samples', freeze_demo_toff5)
    _bind_front(monkeypatch, mk_demo)
    # ITERATIONS=1 (2 failed tuned moves < 4 consecutive cap) hits _overall's 'incomplete demo';
    # ITERATIONS=2 (4 consecutive failed tuned moves) hits consecutive short-capture stop.
    with pytest.raises(collect.RunStopped, match='incomplete demo'):
        cli.main([
            'demo', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=60',
            'REPORT=1', 'ITERATIONS=1', 'MEASURE_TIME=0.45',
        ])
    with pytest.raises(collect.RunStopped, match='returned short captures on 4 consecutive moves'):
        cli.main([
            'demo', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=60',
            'REPORT=1', 'ITERATIONS=2', 'MEASURE_TIME=0.45',
        ])


def test_classic_analyze_and_save_refuse_carriage_before_mutating_and_tune_verify_hint_includes_chip_on_ylc(
        tmp_path, monkeypatch, capsys):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    home = tmp_path / 'classic-home'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg())
    _bind_front(monkeypatch, mk)

    ds_a = home / 'datasets' / 'classic_a'
    assert cli.main([
        'collect', 'MOTOR=A', f'DATASET={ds_a}', 'SPEED=60', 'SEARCH=grid',
        'TBL=1', 'TOFF=3:4', 'HSTRT=0', 'HEND=3', 'VALIDATE=1',
        'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    capsys.readouterr()

    cfg_before = mk.files['printer.cfg']
    restarts_before = mk.restarts
    chop_before = dict(mk.front.chips['tmc2209 stepper_x'].chopper())
    mk.front.scripts.clear()

    for argv in (
        ['analyze', 'CARRIAGE=wc', 'SAVE=1', 'NO_HTML=1'],
        ['analyze', 'CARRIAGE=wc', 'APPLY=1', 'NO_HTML=1'],
        ['analyze', 'CARRIAGE=wc', f'DATASET={ds_a}', 'NO_HTML=1'],
        ['analyze', 'CARRIAGE=wc', f'DATASET={ds_a}', 'SAVE=1', 'NO_HTML=1'],
        ['analyze', 'CARRIAGE=wc', f'DATASET={ds_a}', 'APPLY=1', 'NO_HTML=1'],
        ['save', 'CARRIAGE=wc'],
    ):
        with pytest.raises(SystemExit, match='drop CARRIAGE=|generic_cartesian only'):
            cli.main(argv)

    assert mk.files['printer.cfg'] == cfg_before
    assert mk.restarts == restarts_before
    assert mk.front.chips['tmc2209 stepper_x'].chopper() == chop_before
    assert mk.front.scripts == []

    # Verify hint on generic_cartesian ylc with two sensors includes CHIP="adxl345 Tool0".
    source = _require_master_source()
    home_gc = tmp_path / 'gc-hint-home'
    _bind_results_home(monkeypatch, home_gc)
    mk_gc = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk_gc.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    # Create a two-peak speed curve (at 40 and 80 mm/s) so Tune emits a Verify preview hint.
    monkeypatch.setattr(
        mk_gc.front,
        'shake',
        lambda speed, ch: (
            (40.0 + 700.0 * (2.71828 ** (-((speed - 45.0) / 6.0) ** 2))
             + 520.0 * (2.71828 ** (-((speed - 85.0) / 6.0) ** 2)))
            * (1.0 + 0.25 * abs(ch.get('toff', 4) - 4) + 0.1 * abs(ch.get('hend', 3) - 3))
        ),
    )
    _bind_front(monkeypatch, mk_gc)
    assert cli.main([
        'tune', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3',
    ]) == 0
    out_gc = capsys.readouterr().out
    assert 'CHOPPER_VERIFY CARRIAGE=ylc' in out_gc
    assert 'CHIP="adxl345 Tool0"' in out_gc


def test_firmware_g28_failure_on_initial_or_closing_home_never_touches_motors_after_motor_off(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    # 1. Initial G28 failure: Klipper's cmd_G28 calls motor_off(); zero SET_STEPPER_ENABLE after it.
    home_init = tmp_path / 'g28-init-home'
    _bind_results_home(monkeypatch, home_init)
    mk_init = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_init.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_init.front.run('G28 Z\nG1 Z20 F600\nSET_STEPPER_ENABLE STEPPER=extruder ENABLE=1') is None
    _bind_front(monkeypatch, mk_init)

    kin_init = mk_init.front.printer.lookup_object('toolhead').get_kinematics()
    orig_home_init = kin_init.home
    failed_init_idx = None

    def fail_initial_xy_home(homing_state):
        nonlocal failed_init_idx
        if set(homing_state.get_axes()) & {0, 1}:
            failed_init_idx = len(mk_init.front.scripts)
            raise mk_init.front.printer.command_error('Simulated endstop timeout on initial G28')
        return orig_home_init(homing_state)

    monkeypatch.setattr(kin_init, 'home', fail_initial_xy_home)
    with pytest.raises(collect.GantryUnhomed, match='leaving motors untouched.*check Z position'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert failed_init_idx is not None
    after_init_fail = mk_init.front.scripts[failed_init_idx:]
    assert not any('SET_STEPPER_ENABLE' in s for s in after_init_fail)
    st_init = mk_init.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
    assert not any(st_init['stepper_enable']['steppers'].values())
    assert st_init['toolhead']['homed_axes'] == ''

    # 2. Closing G28 failure: kin.home fails ONLY on the second (closing) XY G28.
    home_close = tmp_path / 'g28-close-home'
    _bind_results_home(monkeypatch, home_close)
    mk_close = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_close.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_close.front.run('G28 Z\nG1 Z20 F600\nSET_STEPPER_ENABLE STEPPER=extruder ENABLE=1') is None
    _bind_front(monkeypatch, mk_close)

    kin_close = mk_close.front.printer.lookup_object('toolhead').get_kinematics()
    orig_home_close = kin_close.home
    xy_home_calls = 0
    failed_close_idx = None

    def fail_second_xy_home(homing_state):
        nonlocal xy_home_calls, failed_close_idx
        if set(homing_state.get_axes()) & {0, 1}:
            xy_home_calls += 1
            if xy_home_calls >= 2:
                failed_close_idx = len(mk_close.front.scripts)
                raise mk_close.front.printer.command_error('Simulated endstop fault on closing G28')
        return orig_home_close(homing_state)

    monkeypatch.setattr(kin_close, 'home', fail_second_xy_home)
    with pytest.raises(collect.GantryUnhomed, match='leaving motors untouched.*check Z position'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert xy_home_calls == 2
    assert failed_close_idx is not None
    after_close_fail = mk_close.front.scripts[failed_close_idx:]
    assert not any('SET_STEPPER_ENABLE' in s for s in after_close_fail)
    st_close = mk_close.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
    assert not any(st_close['stepper_enable']['steppers'].values())
    assert st_close['toolhead']['homed_axes'] == ''


def test_normal_or_thermal_generic_xy_stop_preserves_enabled_extruder_and_z(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    home = tmp_path / 'preserve-e-home'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk.front.run('G28 Z\nG1 Z20 F600\nSET_STEPPER_ENABLE STEPPER=extruder ENABLE=1') is None
    mk.front.scripts.clear()
    _bind_front(monkeypatch, mk)

    orig_measure_move = collect.measure_move
    measured = 0

    def overheat_after_first_move(*args, **kwargs):
        nonlocal measured
        measured += 1
        if measured == 2:
            mk.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
            klipper_front.sleep(1.1)
            mk.front.printer.reactor.poll_drivers()
        return orig_measure_move(*args, **kwargs)

    monkeypatch.setattr(collect, 'measure_move', overheat_after_first_move)
    with pytest.raises(collect.DriverTooHot):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])

    st = mk.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
    steppers = st['stepper_enable']['steppers']
    for xy_name in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
        assert steppers[xy_name] is False
    assert steppers['stepper motor_z'] is True
    assert steppers['extruder'] is True
    assert st['toolhead']['homed_axes'] == 'z'
    assert not any('extruder' in s and 'ENABLE=0' in s for s in mk.front.scripts)


def test_thermal_otpw_after_home_or_probe_move_stops_before_centering_move(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    # 1. otpw triggered immediately after CHOPPER_GUARD_HOME must stop BEFORE Y300 -> 150 centering.
    home_a = tmp_path / 'otpw-after-home'
    _bind_results_home(monkeypatch, home_a)
    mk_a = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_a.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_a.front.run('G28 Z\nG1 Z20 F600') is None
    mk_a.front.head_moves.clear()
    _bind_front(monkeypatch, mk_a)

    orig_run_a = mk_a.front.run

    def heat_right_after_guard_home(script: str):
        err = orig_run_a(script)
        if err is None and 'CHOPPER_GUARD_HOME' in script:
            mk_a.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
            klipper_front.sleep(1.1)
            mk_a.front.printer.reactor.poll_drivers()
        return err

    monkeypatch.setattr(mk_a.front, 'run', heat_right_after_guard_home)
    with pytest.raises(collect.DriverTooHot, match='motor_yl'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert not any(abs(m['end'][1] - 150.0) < 1e-3 for m in mk_a.front.head_moves)
    st_a = mk_a.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
    for xy_name in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
        assert st_a['stepper_enable']['steppers'][xy_name] is False
    assert st_a['toolhead']['homed_axes'] == 'z'

    # 2. otpw triggered immediately after first WAIT=0 probe move (Y150 -> 165) must stop
    # BEFORE Y165 -> 150 return centering move.
    home_b = tmp_path / 'otpw-after-probe'
    _bind_results_home(monkeypatch, home_b)
    mk_b = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_b.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_b.front.run('G28 Z\nG1 Z20 F600') is None
    mk_b.front.head_moves.clear()
    _bind_front(monkeypatch, mk_b)

    orig_run_b = mk_b.front.run
    heated_probe = False

    def heat_right_after_first_wait0(script: str):
        nonlocal heated_probe
        err = orig_run_b(script)
        if err is None and not heated_probe and 'CHOPPER_GUARD_MOVE' in script and 'WAIT=0' in script:
            heated_probe = True
            mk_b.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
            klipper_front.sleep(1.1)
            mk_b.front.printer.reactor.poll_drivers()
        return err

    monkeypatch.setattr(mk_b.front, 'run', heat_right_after_first_wait0)
    with pytest.raises(collect.DriverTooHot, match='motor_yl'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert heated_probe is True
    # Only the initial centering move (300 -> 150) and the probe move (150 -> 165) ran;
    # the post-probe return move (165 -> 150) must NOT run!
    y_moves = [(round(m['start'][1], 1), round(m['end'][1], 1)) for m in mk_b.front.head_moves]
    assert (165.0, 150.0) not in y_moves
    st_b = mk_b.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
    for xy_name in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
        assert st_b['stepper_enable']['steppers'][xy_name] is False
    assert st_b['toolhead']['homed_axes'] == 'z'

    # 3. otpw triggered right after the approach move to Y=134.700 (start of first 30.6 mm stroke)
    # must stop inside capture_stream BEFORE executing 134.7 -> 165.3, with zero false position-loss
    # warning and with all 4 X/Y motors disabled (both in Collect and in Demo).
    for mode_name, cfg_src, argv in (
        (
            'collect',
            _vostok9_single_sensor_guard_cfg(),
            [
                'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
                'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
                'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            ],
        ),
        (
            'demo',
            _edit_cfg(
                _vostok9_single_sensor_guard_cfg(),
                updates={
                    'tmc5160 stepper motor_yl': {'driver_TOFF': '4'},
                    'tmc5160 stepper motor_yr': {'driver_TOFF': '4'},
                },
            ),
            [
                'demo', 'CARRIAGE=ylc', 'SPEED=60',
                'ROUNDS=1', 'REPEATS=1', 'MEASURE_TIME=0.45',
            ],
        ),
    ):
        home_c = tmp_path / f'otpw-after-approach-{mode_name}'
        _bind_results_home(monkeypatch, home_c)
        mk_c = klipper_front.FrontMoonraker(source, cfg_src)
        mk_c.front.mount_sensor('adxl345', ('xc', 'ylc'))
        assert mk_c.front.run('G28 Z\nG1 Z20 F600\nSET_STEPPER_ENABLE STEPPER=extruder ENABLE=1') is None
        mk_c.front.head_moves.clear()
        _bind_front(monkeypatch, mk_c)

        orig_run_c = mk_c.front.run
        heated_approach = False

        def heat_right_after_approach(script: str, mk_ref=mk_c, orig_fn=orig_run_c):
            nonlocal heated_approach
            err = orig_fn(script)
            if (
                err is None
                and not heated_approach
                and 'CHOPPER_GUARD_MOVE' in script
                and 'Y=134.700' in script
                and 'WAIT=1' in script
            ):
                heated_approach = True
                mk_ref.front.chips['tmc5160 stepper motor_yl'].registers['DRV_STATUS'] = 1 << 26
                klipper_front.sleep(1.1)
                mk_ref.front.printer.reactor.poll_drivers()
            return err

        monkeypatch.setattr(mk_c.front, 'run', heat_right_after_approach)
        with pytest.raises(collect.DriverTooHot, match='motor_yl') as hot_exc:
            cli.main(argv)
        assert heated_approach is True
        assert 'unconfirmed' not in str(hot_exc.value)
        y_strokes = [(round(m['start'][1], 1), round(m['end'][1], 1)) for m in mk_c.front.head_moves]
        assert (150.0, 134.7) in y_strokes
        assert (134.7, 165.3) not in y_strokes
        st_c = mk_c.front.status({'stepper_enable': ['steppers'], 'toolhead': ['homed_axes']})
        for xy_name in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr'):
            assert st_c['stepper_enable']['steppers'][xy_name] is False
        assert st_c['stepper_enable']['steppers']['stepper motor_z'] is True
        assert st_c['stepper_enable']['steppers']['extruder'] is True
        assert st_c['toolhead']['homed_axes'] == 'z'


def test_overridden_m204_or_g90_and_inflated_set_velocity_limit_accel_refuse_before_homing_or_mutating_state(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    # 1 & 2. [gcode_macro M204] with S50 or S20000 must refuse before homing and leave max_accel=10000.
    for idx, forced_accel in enumerate((50, 20000)):
        seeded = tmp_path / f'm204-{idx}'
        before_tree = _seed_results_home(seeded)
        _bind_results_home(monkeypatch, seeded)
        cfg = (
            _vostok9_single_sensor_guard_cfg()
            + '\n[gcode_macro M204]\n'
            + 'rename_existing: M204.1\n'
            + 'gcode:\n'
            + f'    M204.1 S{forced_accel}\n'
        )
        mk = klipper_front.FrontMoonraker(source, cfg)
        mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
        _bind_front(monkeypatch, mk)
        with pytest.raises(SystemExit, match='M204'):
            cli.main([
                'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
                'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
                'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            ])
        assert mk.front.scripts == []
        assert mk.front.status({'toolhead': ['max_accel']})['toolhead']['max_accel'] == 10000.0
        assert _snapshot_tree(seeded) == before_tree

    # 3. SET_VELOCITY_LIMIT ACCEL=20000 (> configured 10000) without macro must refuse before G28.
    seeded_svl = tmp_path / 'svl-accel-20000'
    before_svl = _seed_results_home(seeded_svl)
    _bind_results_home(monkeypatch, seeded_svl)
    mk_svl = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk_svl.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_svl.front.run('SET_VELOCITY_LIMIT ACCEL=20000') is None
    mk_svl.front.scripts.clear()
    _bind_front(monkeypatch, mk_svl)
    with pytest.raises(SystemExit, match='max_accel|SET_VELOCITY_LIMIT|20000'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert mk_svl.front.scripts == []
    assert _snapshot_tree(seeded_svl) == before_svl

    # 4. [gcode_macro G90] moving Z20 -> Z10 must refuse before G90/G28 so Z remains at 20.0.
    seeded_g90 = tmp_path / 'g90-macro'
    before_g90 = _seed_results_home(seeded_g90)
    _bind_results_home(monkeypatch, seeded_g90)
    g90_cfg = (
        _vostok9_single_sensor_guard_cfg()
        + '\n[gcode_macro G90]\n'
        + 'rename_existing: G90.1\n'
        + 'gcode:\n'
        + '    G1 Z10 F1800\n'
        + '    G90.1 {rawparams}\n'
    )
    mk_g90 = klipper_front.FrontMoonraker(source, g90_cfg)
    mk_g90.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_g90.front.run('G28 Z\nG1 Z20 F600') is None
    mk_g90.front.scripts.clear()
    _bind_front(monkeypatch, mk_g90)
    with pytest.raises(SystemExit, match='G90'):
        cli.main([
            'collect', 'CARRIAGE=ylc', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert mk_g90.front.scripts == []
    assert mk_g90.front.status({'toolhead': ['position']})['toolhead']['position'][2] == pytest.approx(20.0)
    assert _snapshot_tree(seeded_g90) == before_g90


def test_classic_corexy_tmc5160_autotune_managed_tpfd_resumes_cleanly_on_expanded_range(
        tmp_path, monkeypatch):
    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    home = tmp_path / 'corexy-tpfd-resume'
    _bind_results_home(monkeypatch, home)

    base_5160 = printer_cfg(driver='5160')
    cfg = (
        _edit_cfg(base_5160, updates={'tmc5160 stepper_x': {'driver_TPFD': '4'}})
        + '\n[autotune_tmc stepper_x]\nmotor: ldo-42sth48-2004ac\ntuning_goal: performance\n'
    )
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    assert mk.front.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=tpfd VALUE=6') is None
    _bind_front(monkeypatch, mk)

    ds_path = home / 'datasets' / 'corexy_5160_autotune'
    assert cli.main([
        'collect', 'MOTOR=A', f'DATASET={ds_path}', 'SPEED=60', 'SEARCH=grid',
        'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2:3',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    assert cli.main([
        'collect', 'MOTOR=A', f'DATASET={ds_path}', 'SPEED=60', 'SEARCH=grid',
        'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2:4',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    # If the live managed TPFD actually changes (6 -> 7), resume still catches it cleanly.
    assert mk.front.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=tpfd VALUE=7') is None
    with pytest.raises(SystemExit, match='fixed driver TPFD changed'):
        cli.main([
            'collect', 'MOTOR=A', f'DATASET={ds_path}', 'SPEED=60', 'SEARCH=grid',
            'TBL=2', 'TOFF=3', 'HSTRT=5', 'HEND=2:4',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])


def test_generic_temporary_registers_on_any_rail_member_refuse_before_invalidating_review_or_summary(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)

    for member_mux in ('motor_yl', 'motor_yr'):
        for cmd_argv, match_pat in (
            (
                ['tune', 'CARRIAGE=ylc', 'SPEED=55', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2:3'],
                'Temporary registers.*TOFF=4',
            ),
            (
                [
                    'collect', 'CARRIAGE=ylc', 'SPEED=55', 'SEARCH=grid',
                    'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
                    'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
                ],
                'Temporary registers.*TOFF=4',
            ),
            (
                ['find-speed', 'CARRIAGE=ylc', 'MIN_SPEED=50', 'MAX_SPEED=60', 'STEP=10'],
                'Temporary registers.*TOFF=4',
            ),
            (
                ['demo', 'CARRIAGE=ylc', 'SPEED=55'],
                'save or drop the registers set live',
            ),
        ):
            seeded = tmp_path / f'temp-regs-{member_mux}-{cmd_argv[0]}'
            before_tree = _seed_results_home(seeded)
            _bind_results_home(monkeypatch, seeded)
            mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
            mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
            assert mk.front.run(f'SET_TMC_FIELD STEPPER={member_mux} FIELD=toff VALUE=4') is None
            mk.front.head_moves.clear()
            _bind_front(monkeypatch, mk)

            with pytest.raises(SystemExit, match=match_pat):
                cli.main(cmd_argv)
            assert mk.front.head_moves == []
            assert _snapshot_tree(seeded) == before_tree
