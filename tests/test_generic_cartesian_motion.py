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
