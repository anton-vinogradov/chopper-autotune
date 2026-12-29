"""Unit tests for Klipper drive-group discovery across generic_cartesian and classic helpers."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys

import pytest

from chopper_autotune import collect, groups, rail


def _lower_settings(raw: dict) -> dict:
    """Simulate Klipper configfile.status['settings'] lowercasing (later keys overwrite earlier)."""
    lowered: dict = {}
    for sec, opts in raw.items():
        lowered[sec.lower()] = (
            {k.lower(): v for k, v in opts.items()} if isinstance(opts, dict) else opts
        )
    return lowered


def _vostok9_config(*, with_z: bool = True, with_extruder_autotune: bool = True) -> dict:
    cfg = {
        'printer': {
            'kinematics': 'generic_cartesian',
            'max_velocity': 500.0,
            'max_accel': 10000.0,
        },
        'adxl345': {'cs_pin': 'PA4'},
        'resonance_tester': {'accel_chip': 'adxl345'},
        'carriage xc': {
            'axis': 'x',
            'endstop_pin': 'PG6',
            'position_min': -52.0,
            'position_endstop': -52.0,
            'position_max': 302.0,
        },
        'dual_carriage wc': {
            'primary_carriage': 'xc',
            'endstop_pin': 'PG9',
            'position_min': -2.0,
            'position_endstop': 352.0,
            'position_max': 352.0,
            'safe_distance': 52.0,
        },
        'carriage ylc': {
            'axis': 'y',
            'endstop_pin': 'PG10',
            'position_min': 0.0,
            'position_endstop': 300.0,
            'position_max': 300.0,
        },
        'extra_carriage yrc': {
            'primary_carriage': 'ylc',
            'endstop_pin': 'PG11',
        },
        'stepper motor_x': {
            'carriages': 'xc',
            'rotation_distance': 40.0,
            'microsteps': 16,
            'full_steps_per_rotation': 200,
        },
        'tmc5160 stepper motor_x': {'cs_pin': 'PC1', 'run_current': 1.5, 'interpolate': True},
        'stepper motor_w': {
            'carriages': 'wc',
            'rotation_distance': 40.0,
            'microsteps': 16,
            'full_steps_per_rotation': 200,
        },
        'tmc5160 stepper motor_w': {'cs_pin': 'PC2', 'run_current': 1.5, 'interpolate': True},
        'stepper motor_yl': {
            'carriages': 'ylc',
            'rotation_distance': 40.0,
            'microsteps': 16,
            'full_steps_per_rotation': 200,
        },
        'tmc5160 stepper motor_yl': {'cs_pin': 'PC3', 'run_current': 1.5, 'interpolate': True},
        'stepper motor_yr': {
            'carriages': 'yrc',
            'rotation_distance': 40.0,
            'microsteps': 16,
            'full_steps_per_rotation': 200,
        },
        'tmc5160 stepper motor_yr': {'cs_pin': 'PC4', 'run_current': 1.5, 'interpolate': True},
        'extruder': {'rotation_distance': 22.67, 'microsteps': 16},
        'tmc2209 extruder': {'uart_pin': 'PC5', 'run_current': 0.6, 'interpolate': True},
    }
    if with_z:
        cfg['carriage zc'] = {
            'axis': 'z',
            'endstop_pin': 'PG12',
            'position_min': -2.0,
            'position_endstop': 0.0,
            'position_max': 290.0,
        }
        cfg['stepper motor_z'] = {
            'carriages': 'zc',
            'rotation_distance': 8.0,
            'microsteps': 16,
        }
        cfg['tmc5160 stepper motor_z'] = {'cs_pin': 'PC6', 'run_current': 1.2, 'interpolate': True}
    if with_extruder_autotune:
        cfg['autotune_tmc extruder'] = {'motor': 'ldo-36sth20-1004ahg', 'sg4_thrs': 10}
    return cfg


def test_vostok9_splits_two_x_carriages_and_couples_dual_y_rail():
    raw = _vostok9_config()
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)

    assert layout.kinematics == 'generic_cartesian'
    assert layout.supported_xy_motion is False
    assert layout.exact_case_known is True
    assert layout.config_errors == ()
    assert [g.group_key for g in layout.xy_groups] == [
        'carriage:xc',
        'dual_carriage:wc',
        'carriage:ylc',
    ]

    gx, gw, gy = layout.xy_groups
    assert gx.kind == 'idex_primary'
    assert gx.axes == ('x',)
    assert gx.label is None
    assert gx.carriages == ('xc',)
    assert gx.peer_carriages == ('wc',)
    assert [d.stepper_section for d in gx.drivers] == ['stepper motor_x']
    assert [d.tmc_section for d in gx.drivers] == ['tmc5160 stepper motor_x']
    assert [d.tmc_command_stepper for d in gx.drivers] == ['motor_x']
    assert gx.travel.complete is True
    assert (gx.travel.position_min, gx.travel.position_max) == (-52.0, 302.0)
    assert gx.sensor.status == 'unverified_carriage'
    assert gx.sensor.chip_section is None
    assert gx.sensor.candidate_sections == ('adxl345',)
    assert gx.motion_supported is False

    assert gw.kind == 'idex_dual'
    assert gw.axes == ('x',)
    assert gw.carriages == ('wc',)
    assert gw.peer_carriages == ('xc',)
    assert [d.stepper_section for d in gw.drivers] == ['stepper motor_w']
    assert [d.tmc_command_stepper for d in gw.drivers] == ['motor_w']
    assert gw.travel.safe_distance == 52.0
    assert gw.sensor.status == 'unverified_carriage'
    assert gw.motion_supported is False

    assert gy.kind == 'coupled_rail'
    assert gy.axes == ('y',)
    assert gy.carriages == ('ylc', 'yrc')
    assert gy.peer_carriages == ()
    assert [d.stepper_section for d in gy.drivers] == ['stepper motor_yl', 'stepper motor_yr']
    assert [d.tmc_command_stepper for d in gy.drivers] == ['motor_yl', 'motor_yr']
    assert gy.coupled_motors is True
    assert gy.config_issues == ()
    assert gy.sensor.status == 'config_only'
    assert gy.sensor.chip_section == 'adxl345'
    assert gy.sensor.command_chips == ('adxl345',)
    assert gy.motion_supported is False

    assert [g.group_key for g in layout.z_groups] == ['carriage:zc']
    assert layout.z_groups[0].kind == 'z_axis'
    assert layout.extruder is not None
    assert layout.extruder.stepper_section == 'extruder'
    assert layout.extruder.driver_model == '2209'
    assert layout.extruder.autotune_goal == 'auto'


@pytest.mark.parametrize('with_config_sections', [True, False])
def test_arbitrary_renamed_sections_and_settings_only_case_fallback(with_config_sections):
    raw = {
        'printer': {'kinematics': 'generic_cartesian', 'max_velocity': 300.0, 'max_accel': 5000.0},
        'adxl345 ToolHead': {'cs_pin': 'PA4'},
        'carriage Gantry_Alpha': {
            'axis': 'x', 'endstop_pin': 'PA0',
            'position_min': 0.0, 'position_endstop': 0.0, 'position_max': 250.0,
        },
        'dual_carriage Head_Beta': {
            'primary_carriage': 'Gantry_Alpha', 'endstop_pin': 'PA1',
            'position_min': 0.0, 'position_endstop': 250.0, 'position_max': 250.0,
        },
        'carriage Bridge_North': {
            'axis': 'y', 'endstop_pin': 'PA2',
            'position_min': 0.0, 'position_endstop': 0.0, 'position_max': 220.0,
        },
        'extra_carriage Bridge_South': {
            'primary_carriage': 'Bridge_North', 'endstop_pin': 'PA3',
        },
        'carriage Pillar_Vertical': {
            'axis': 'z', 'endstop_pin': 'PA5',
            'position_min': 0.0, 'position_endstop': 0.0, 'position_max': 200.0,
        },
        'stepper Drive_One': {'carriages': 'Gantry_Alpha', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2240 stepper Drive_One': {'cs_pin': 'PB0', 'run_current': 1.1},
        'stepper Drive_Two': {'carriages': 'Head_Beta', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2240 stepper Drive_Two': {'cs_pin': 'PB1', 'run_current': 1.1},
        'stepper Drive_Three': {'carriages': 'Bridge_North', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2240 stepper Drive_Three': {'cs_pin': 'PB2', 'run_current': 1.2},
        'stepper Drive_Four': {'carriages': 'Bridge_South', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2240 stepper Drive_Four': {'cs_pin': 'PB3', 'run_current': 1.2},
        'stepper Drive_Five': {'carriages': 'Pillar_Vertical', 'rotation_distance': 8.0, 'microsteps': 16},
        'tmc2209 stepper Drive_Five': {'uart_pin': 'PB4', 'run_current': 0.9},
    }
    settings = _lower_settings(raw)
    layout = groups.inspect_kinematics(settings, raw if with_config_sections else ())

    assert layout.config_errors == ()
    assert layout.exact_case_known is with_config_sections
    gx1, gx2, gy = layout.xy_groups
    if with_config_sections:
        assert gx1.group_key == 'carriage:Gantry_Alpha'
        assert gx1.drivers[0].stepper_section == 'stepper Drive_One'
        assert gx1.drivers[0].tmc_section == 'tmc2240 stepper Drive_One'
        assert gx1.drivers[0].tmc_command_stepper == 'Drive_One'
        assert gy.sensor.chip_section == 'adxl345 ToolHead'
        assert gy.sensor.case_unconfirmed is False
    else:
        assert gx1.group_key == 'carriage:gantry_alpha'
        assert gx1.drivers[0].stepper_section == 'stepper drive_one'
        assert gx1.drivers[0].tmc_command_stepper == 'drive_one'
        assert gy.sensor.chip_section == 'adxl345 toolhead'
        assert gy.sensor.case_unconfirmed is True
    assert gx1.group_key != gx2.group_key
    assert gy.coupled_motors is True


def test_case_colliding_sections_in_config_flag_ambiguity_and_clear_exact_address():
    raw = _vostok9_config()
    raw['stepper Motor_YR'] = {
        'carriages': 'yrc',
        'rotation_distance': 40.0,
        'microsteps': 16,
        'full_steps_per_rotation': 200,
    }
    raw['tmc5160 stepper Motor_YR'] = {'cs_pin': 'PC7', 'run_current': 1.5, 'interpolate': True}

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    assert layout.exact_case_known is False
    err_text = ' | '.join(layout.config_errors)
    assert '[stepper Motor_YR]' in err_text and '[stepper motor_yr]' in err_text
    assert '[tmc5160 stepper Motor_YR]' in err_text and '[tmc5160 stepper motor_yr]' in err_text

    gy = next(g for g in layout.xy_groups if g.axes == ('y',))
    gy_issues = ' | '.join(gy.config_issues)
    assert '[stepper Motor_YR]' in gy_issues and '[stepper motor_yr]' in gy_issues
    yr_drv = next(d for d in gy.drivers if d.stepper_key == 'stepper motor_yr')
    assert yr_drv.stepper_section == 'stepper motor_yr'
    assert yr_drv.tmc_section is None
    assert yr_drv.supported_driver is False
    assert yr_drv.tmc_command_stepper is None
    assert gy.motion_supported is False

    # If the colliding sections target different carriages, both affected rails flag ambiguity.
    cross = dict(raw)
    cross['stepper Motor_YR'] = dict(raw['stepper Motor_YR'], carriages='xc')
    cross_layout = groups.inspect_kinematics(_lower_settings(cross), cross)
    gx_cross = next(g for g in cross_layout.xy_groups if g.group_key == 'carriage:xc')
    gy_cross = next(g for g in cross_layout.xy_groups if g.group_key == 'carriage:ylc')
    assert any('Motor_YR' in issue for issue in gx_cross.config_issues)
    assert any('Motor_YR' in issue for issue in gy_cross.config_issues)


def test_simple_generic_cartesian_infers_default_axis_names_and_blocks_motion():
    raw = {
        'printer': {'kinematics': 'generic_cartesian', 'max_velocity': 300.0, 'max_accel': 4000.0},
        'adxl345': {'cs_pin': 'PA4'},
        'carriage x': {'endstop_pin': 'PA0', 'position_endstop': 0.0, 'position_max': 235.0},
        'carriage y': {'endstop_pin': 'PA1', 'position_endstop': 0.0, 'position_max': 235.0},
        'carriage z': {'endstop_pin': 'PA2', 'position_endstop': 0.0, 'position_max': 250.0},
        'stepper axis_a': {'carriages': 'x', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper axis_a': {'uart_pin': 'PC0', 'run_current': 0.9},
        'stepper axis_b': {'carriages': 'y', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper axis_b': {'uart_pin': 'PC1', 'run_current': 0.9},
        'stepper axis_c': {'carriages': 'z', 'rotation_distance': 8.0, 'microsteps': 16},
        'tmc2209 stepper axis_c': {'uart_pin': 'PC2', 'run_current': 0.8},
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)

    assert layout.config_errors == ()
    assert [g.group_key for g in layout.xy_groups] == ['carriage:x', 'carriage:y']
    for group in layout.xy_groups:
        assert group.kind == 'single'
        assert group.motion_supported is False
        assert group.sensor.status == 'config_only'
        assert (group.travel.position_min, group.travel.position_max) == (0.0, 235.0)


def test_direct_shared_carriage_and_extra_carriage_on_dual_carriage_couple_motors():
    raw = {
        'printer': {'kinematics': 'generic_cartesian', 'max_velocity': 400.0, 'max_accel': 8000.0},
        'carriage xc': {'axis': 'x', 'endstop_pin': 'PA0', 'position_endstop': 0.0, 'position_max': 300.0},
        'dual_carriage wc': {
            'axis': 'x', 'endstop_pin': 'PA1', 'position_endstop': 300.0, 'position_max': 300.0,
        },
        'extra_carriage wc_aux': {'primary_carriage': 'wc', 'endstop_pin': 'PA2'},
        'carriage yc': {'axis': 'y', 'endstop_pin': 'PA3', 'position_endstop': 0.0, 'position_max': 300.0},
        'carriage zc': {'axis': 'z', 'endstop_pin': 'PA4', 'position_endstop': 0.0, 'position_max': 250.0},
        'stepper sx': {'carriages': 'xc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc5160 stepper sx': {'cs_pin': 'PB0', 'run_current': 1.4},
        'stepper sw1': {'carriages': 'wc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc5160 stepper sw1': {'cs_pin': 'PB1', 'run_current': 1.4},
        'stepper sw2': {'carriages': 'wc_aux', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc5160 stepper sw2': {'cs_pin': 'PB2', 'run_current': 1.4},
        'stepper sy1': {'carriages': 'yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc5160 stepper sy1': {'cs_pin': 'PB3', 'run_current': 1.4},
        'stepper sy2': {'carriages': 'yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc5160 stepper sy2': {'cs_pin': 'PB4', 'run_current': 1.4},
        'stepper sz': {'carriages': 'zc', 'rotation_distance': 8.0, 'microsteps': 16},
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)

    assert layout.config_errors == ()
    gx, gw, gy = layout.xy_groups
    assert gx.kind == 'idex_primary'
    assert gw.kind == 'idex_dual'
    assert gw.carriages == ('wc', 'wc_aux')
    assert gw.coupled_motors is True
    assert [d.stepper_section for d in gw.drivers] == ['stepper sw1', 'stepper sw2']
    assert gy.kind == 'coupled_rail'
    assert gy.carriages == ('yc',)
    assert [d.stepper_section for d in gy.drivers] == ['stepper sy1', 'stepper sy2']


@pytest.mark.parametrize('wc_mode', ['COPY', 'MIRROR'])
def test_live_dual_carriage_status_flags_copy_and_mirror_on_single_rails(wc_mode):
    raw = _vostok9_config()
    live = {
        'dual_carriage': {
            'carriages': {
                'carriage xc': 'PRIMARY',
                'dual_carriage wc': wc_mode,
            },
        },
        'toolhead': {'homed_axes': 'xyz'},
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw, live_status=live)
    gx, gw, _ = layout.xy_groups

    assert gx.live_carriage_mode == 'PRIMARY'
    assert gw.live_carriage_mode == wc_mode
    assert gx.live_modes == (('xc', 'PRIMARY'), ('wc', wc_mode))
    assert gw.live_modes == (('wc', wc_mode), ('xc', 'PRIMARY'))
    assert any(wc_mode in b for b in gx.motion_blockers)
    assert any(wc_mode in b for b in gw.motion_blockers)
    assert gx.motion_supported is False
    assert gw.motion_supported is False


@pytest.mark.parametrize('wc_mode', ['COPY', 'MIRROR'])
def test_mixed_group_preserves_named_live_dual_carriage_modes_and_copy_mirror_warnings(wc_mode):
    raw = _vostok9_config()
    raw['stepper motor_x'] = dict(raw['stepper motor_x'], carriages='xc+ylc')
    raw['stepper motor_w'] = dict(raw['stepper motor_w'], carriages='wc-ylc')
    live = {
        'dual_carriage': {
            'carriages': {
                'carriage xc': 'PRIMARY',
                'dual_carriage wc': wc_mode,
            },
        },
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw, live_status=live)

    assert len(layout.xy_groups) == 1
    mixed = layout.xy_groups[0]
    assert mixed.kind == 'mixed_kinematics'
    assert mixed.live_modes == (('xc', 'PRIMARY'), ('wc', wc_mode))
    assert mixed.live_peer_modes == (('xc', 'PRIMARY'), ('wc', wc_mode))
    assert any(wc_mode in w for w in mixed.warnings)
    assert any(wc_mode in b for b in mixed.motion_blockers)
    assert mixed.motion_supported is False


def test_mixed_carriages_expression_couples_axes():
    raw = {
        'printer': {'kinematics': 'generic_cartesian', 'max_velocity': 300.0, 'max_accel': 5000.0},
        'carriage xc': {'axis': 'x', 'endstop_pin': 'PA0', 'position_endstop': 0.0, 'position_max': 250.0},
        'carriage yc': {'axis': 'y', 'endstop_pin': 'PA1', 'position_endstop': 0.0, 'position_max': 250.0},
        'carriage zc': {'axis': 'z', 'endstop_pin': 'PA2', 'position_endstop': 0.0, 'position_max': 250.0},
        'stepper core_a': {'carriages': 'xc-yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper core_a': {'uart_pin': 'PC0', 'run_current': 1.0},
        'stepper core_b': {'carriages': 'xc+yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper core_b': {'uart_pin': 'PC1', 'run_current': 1.0},
        'stepper sz': {'carriages': 'zc', 'rotation_distance': 8.0, 'microsteps': 16},
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)

    assert layout.config_errors == ()
    assert len(layout.xy_groups) == 1
    mixed = layout.xy_groups[0]
    assert mixed.kind == 'mixed_kinematics'
    assert mixed.axes == ('x', 'y')
    assert [d.stepper_section for d in mixed.drivers] == ['stepper core_a', 'stepper core_b']
    assert mixed.motion_supported is False
    assert any('mixed' in issue for issue in mixed.config_issues)


def test_carriages_expression_matches_klipper_whitespace_rules():
    raw = {
        'printer': {'kinematics': 'generic_cartesian', 'max_velocity': 300.0, 'max_accel': 5000.0},
        'carriage xc': {'axis': 'x', 'endstop_pin': 'PA0', 'position_endstop': 0.0, 'position_max': 250.0},
        'carriage yc': {'axis': 'y', 'endstop_pin': 'PA1', 'position_endstop': 0.0, 'position_max': 250.0},
        'carriage zc': {'axis': 'z', 'endstop_pin': 'PA2', 'position_endstop': 0.0, 'position_max': 250.0},
        'stepper core_a': {'carriages': 'xc - yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'stepper core_b': {'carriages': '0.5* xc+0.5*yc', 'rotation_distance': 40.0, 'microsteps': 16},
        'stepper sz': {'carriages': 'zc', 'rotation_distance': 8.0, 'microsteps': 16},
    }
    bad_layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    assert any('xc - yc' in err for err in bad_layout.config_errors)
    assert any('0.5* xc' in err for err in bad_layout.config_errors)

    valid = dict(raw)
    valid['stepper core_a'] = dict(raw['stepper core_a'], carriages=' -yc+xc ')
    valid['stepper core_b'] = dict(raw['stepper core_b'], carriages='0.5 *xc+0.5*yc')
    ok_layout = groups.inspect_kinematics(_lower_settings(valid), valid)
    assert ok_layout.config_errors == ()


def test_small_valid_kinematic_coefficients_are_not_falsely_rejected():
    raw = _vostok9_config()
    for sec in ('stepper motor_x', 'stepper motor_w', 'stepper motor_yl', 'stepper motor_yr', 'stepper motor_z'):
        raw[sec] = dict(raw[sec], carriages='0.01*' + raw[sec]['carriages'])

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    assert layout.config_errors == ()
    assert [g.group_key for g in layout.xy_groups] == [
        'carriage:xc',
        'dual_carriage:wc',
        'carriage:ylc',
    ]
    assert all(g.config_issues == () for g in layout.xy_groups)
    assert all(g.motion_supported is False for g in layout.xy_groups)


def test_missing_carriage_bounds_mark_travel_incomplete():
    raw = _vostok9_config()
    raw['carriage xc'] = {'axis': 'x', 'endstop_pin': 'PG6', 'position_min': 0.0}
    raw['carriage zc'] = {
        'axis': 'z',
        'endstop_pin': 'probe:z_virtual_endstop',
        'position_min': -2.0,
        'position_max': 290.0,
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gx = next(g for g in layout.xy_groups if g.group_key == 'carriage:xc')

    assert gx.travel.complete is False
    assert any('position_max' in issue for issue in gx.travel.issues)
    assert any('position_endstop' in issue for issue in gx.travel.issues)
    assert layout.z_groups[0].travel.complete is True


def test_unsupported_tmc_driver_model_is_flagged_on_group():
    raw = _vostok9_config()
    del raw['tmc5160 stepper motor_w']
    raw['tmc5262 stepper motor_w'] = {'cs_pin': 'PC2', 'run_current': 1.5}

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gw = next(g for g in layout.xy_groups if g.group_key == 'dual_carriage:wc')
    assert gw.drivers[0].driver_model == '5262'
    assert gw.drivers[0].supported_driver is False
    assert any('tmc5262' in issue.lower() for issue in gw.config_issues)


def test_coupled_rail_flags_mismatched_driver_models_and_partial_autotune():
    raw = _vostok9_config()
    del raw['tmc5160 stepper motor_yr']
    raw['tmc2209 stepper motor_yr'] = {'uart_pin': 'PC4', 'run_current': 1.2}
    raw['autotune_tmc stepper motor_yl'] = {'tuning_goal': 'performance'}

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gy = next(g for g in layout.xy_groups if g.group_key == 'carriage:ylc')
    issues_text = ' | '.join(gy.config_issues)
    assert 'TMC5160' in issues_text and 'TMC2209' in issues_text
    assert 'klipper_tmc_autotune' in issues_text


def test_coupled_rail_flags_mismatched_step_options_and_coefficients():
    raw = _vostok9_config()
    raw['stepper motor_yr'] = {
        'carriages': '0.5*yrc',
        'rotation_distance': 32.0,
        'microsteps': 32,
        'full_steps_per_rotation': 200,
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gy = next(g for g in layout.xy_groups if g.group_key == 'carriage:ylc')
    issues_text = ' | '.join(gy.config_issues)
    assert 'rotation_distance' in issues_text
    assert 'microsteps' in issues_text
    assert 'coefficient' in issues_text


def test_step_option_preserves_conversion_errors_instead_of_matching_none():
    classic_bad = _lower_settings({
        'printer': {'kinematics': 'corexy', 'max_velocity': 300.0, 'max_accel': 5000.0},
        'stepper_x': {'rotation_distance': 40.0, 'microsteps': 'bad_a'},
        'tmc5160 stepper_x': {'cs_pin': 'PC0', 'run_current': 1.4},
        'stepper_x1': {'rotation_distance': 40.0, 'microsteps': 'bad_b'},
        'tmc5160 stepper_x1': {'cs_pin': 'PC1', 'run_current': 1.4},
    })
    with pytest.raises(ValueError):
        groups.step_option(classic_bad, 'stepper_x', 'microsteps')
    with pytest.raises(ValueError):
        rail.refuse_unsupported(classic_bad, 'x')

    raw = _vostok9_config()
    raw['stepper motor_yl'] = dict(raw['stepper motor_yl'], microsteps='bad_a')
    raw['stepper motor_yr'] = dict(raw['stepper motor_yr'], microsteps='bad_b')
    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gy = next(g for g in layout.xy_groups if g.group_key == 'carriage:ylc')
    issues_text = ' | '.join(gy.config_issues)
    assert 'bad_a' in issues_text and 'bad_b' in issues_text


def test_tmc_mux_short_name_collision_disables_ambiguous_stepper_address():
    raw = _vostok9_config()
    raw['manual_stepper motor_x'] = {'rotation_distance': 40.0, 'microsteps': 16}
    raw['tmc2209 manual_stepper motor_x'] = {'uart_pin': 'PB1', 'run_current': 0.8}

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    gx = next(g for g in layout.xy_groups if g.group_key == 'carriage:xc')
    assert gx.drivers[0].supported_driver is False
    assert any('STEPPER=motor_x' in issue for issue in gx.config_issues)


def test_extra_carriage_chaining_to_extra_carriage_is_rejected():
    raw = _vostok9_config()
    raw['extra_carriage yrc_tail'] = {'primary_carriage': 'yrc', 'endstop_pin': 'PG13'}
    raw['stepper motor_yr_tail'] = {'carriages': 'yrc_tail', 'rotation_distance': 40.0, 'microsteps': 16}

    layout = groups.inspect_kinematics(_lower_settings(raw), raw)
    assert any('yrc_tail' in err and 'yrc' in err for err in layout.config_errors)


def test_orphan_tmc_stepper_creates_unresolved_group_without_guessing():
    partial = {
        'printer': {'kinematics': 'generic_cartesian'},
        'tmc5160 stepper motor_X': {},
        'tmc5160 stepper motor_yl': {},
    }
    layout = groups.inspect_kinematics(_lower_settings(partial), partial)
    assert [g.group_key for g in layout.xy_groups] == [
        'unresolved:stepper motor_X',
        'unresolved:stepper motor_yl',
    ]
    assert layout.xy_groups[0].drivers[0].tmc_section == 'tmc5160 stepper motor_X'
    assert all(g.motion_supported is False for g in layout.xy_groups)


def test_beacon_and_beacon_model_sections_do_not_pollute_implicit_sensors():
    raw = _vostok9_config()
    del raw['resonance_tester']
    raw['beacon'] = {'serial': '/dev/ttyACM0'}
    raw['beacon model default'] = {'model_coef': '1.23'}
    settings = _lower_settings(raw)

    assert collect.resolve_accel_chip(settings, 'y') == 'adxl345'
    layout = groups.inspect_kinematics(settings, raw)
    gx, _, gy = layout.xy_groups
    assert gy.sensor.status == 'config_only'
    assert gy.sensor.chip_section == 'adxl345'
    assert gy.sensor.command_chips == ('adxl345',)
    assert gx.sensor.status == 'unverified_carriage'
    assert gx.sensor.candidate_sections == ('adxl345',)
    assert gx.sensor.command_chips == ('adxl345',)

    # [beacon] alone does not guarantee an accelerometer (depends on BEACON_HAS_ACCEL).
    beacon_only = dict(raw)
    del beacon_only['adxl345']
    no_accel_layout = groups.inspect_kinematics(_lower_settings(beacon_only), beacon_only)
    assert all(g.sensor.status == 'missing' for g in no_accel_layout.xy_groups)

    # Explicit [resonance_tester] accel_chip: beacon is honored, while beacon model is rejected.
    explicit_beacon = dict(beacon_only, resonance_tester={'accel_chip': 'beacon'})
    eb_layout = groups.inspect_kinematics(_lower_settings(explicit_beacon), explicit_beacon)
    gy_eb = next(g for g in eb_layout.xy_groups if g.group_key == 'carriage:ylc')
    assert gy_eb.sensor.status == 'config_only'
    assert gy_eb.sensor.chip_section == 'beacon'
    assert gy_eb.sensor.command_chips == ('beacon',)

    bad_profile = dict(beacon_only, resonance_tester={'accel_chip': 'beacon model default'})
    bp_layout = groups.inspect_kinematics(_lower_settings(bad_profile), bad_profile)
    gy_bp = next(g for g in bp_layout.xy_groups if g.group_key == 'carriage:ylc')
    assert gy_bp.sensor.status == 'missing'


def test_missing_or_unconfigured_resonance_tester_chip_is_flagged():
    raw = _vostok9_config()
    raw['resonance_tester'] = {'accel_chip_x': 'adxl345'}
    no_y_chip = groups.inspect_kinematics(_lower_settings(raw), raw)
    gy = next(g for g in no_y_chip.xy_groups if g.root_carriage == 'ylc')
    assert gy.sensor.status == 'missing'
    assert 'accel_chip_y' in gy.sensor.reason

    raw['resonance_tester'] = {'accel_chip': 'adxl345 nonexistent'}
    ghost_chip = groups.inspect_kinematics(_lower_settings(raw), raw)
    gy2 = next(g for g in ghost_chip.xy_groups if g.root_carriage == 'ylc')
    assert gy2.sensor.status == 'missing'
    assert 'adxl345 nonexistent' in gy2.sensor.reason


def test_multiple_implicit_accelerometers_are_ambiguous_and_order_deterministic():
    raw = _vostok9_config()
    raw['adxl345 bed'] = {'cs_pin': 'PA8'}
    del raw['resonance_tester']
    settings = _lower_settings(raw)

    forward = groups.inspect_kinematics(settings, raw)
    reversed_settings = dict(reversed(list(settings.items())))
    reversed_raw = dict(reversed(list(raw.items())))
    backward = groups.inspect_kinematics(reversed_settings, reversed_raw)

    assert forward == backward
    gy = next(g for g in forward.xy_groups if g.root_carriage == 'ylc')
    assert gy.sensor.status == 'ambiguous'


def test_importing_groups_does_not_load_numpy():
    repo_root = str(Path(__file__).resolve().parents[1])
    env = dict(os.environ)
    existing_pp = env.get('PYTHONPATH', '')
    env['PYTHONPATH'] = repo_root if not existing_pp else (repo_root + os.pathsep + existing_pp)
    proc = subprocess.run(
        [sys.executable, '-c', 'import sys, chopper_autotune.groups; print("numpy" in sys.modules)'],
        cwd=repo_root, env=env, capture_output=True, text=True, check=True,
    )
    assert proc.stdout.strip() == 'False'


def test_classic_dual_carriage_on_y_axis_attaches_to_y_and_reads_top_level_modes():
    raw = {
        'printer': {'kinematics': 'cartesian', 'max_velocity': 300.0, 'max_accel': 3000.0},
        'adxl345': {'cs_pin': 'PA4'},
        'dual_carriage': {
            'axis': 'y',
            'position_min': 0.0,
            'position_endstop': 220.0,
            'position_max': 220.0,
            'rotation_distance': 40.0,
            'microsteps': 16,
        },
        'tmc2209 dual_carriage': {'uart_pin': 'PC2', 'run_current': 0.9},
        'stepper_x': {'position_max': 220.0, 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper_x': {'uart_pin': 'PC0', 'run_current': 0.9},
        'stepper_y': {'position_max': 220.0, 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper_y': {'uart_pin': 'PC1', 'run_current': 0.9},
    }
    live = {
        'dual_carriage': {
            'carriages': {'stepper_y': 'PRIMARY', 'dual_carriage': 'COPY'},
            'carriage_0': 'PRIMARY',
            'carriage_1': 'COPY',
        },
    }
    layout = groups.inspect_kinematics(_lower_settings(raw), raw, live_status=live)
    assert [g.group_key for g in layout.xy_groups] == ['x', 'y', 'dual_carriage']

    gx, gy, gdc = layout.xy_groups
    assert gx.axes == ('x',)
    assert gx.peer_carriages == ()
    assert gx.motion_supported is None

    assert gy.axes == ('y',)
    assert gy.kind == 'idex_primary'
    assert gy.peer_carriages == ('dual_carriage',)
    assert gy.sensor.status == 'unverified_carriage'
    assert gy.live_carriage_mode == 'PRIMARY'
    assert gy.live_peer_modes == (('dual_carriage', 'COPY'),)
    assert gy.motion_supported is False

    assert gdc.axes == ('y',)
    assert gdc.kind == 'idex_dual'
    assert gdc.peer_carriages == ('stepper_y',)
    assert gdc.live_carriage_mode == 'COPY'
    assert gdc.motion_supported is False

    # Legacy status with only carriage_0 / carriage_1 keys (without 'carriages') also resolves.
    legacy_live = {'dual_carriage': {'carriage_0': 'INACTIVE', 'carriage_1': 'PRIMARY'}}
    legacy_layout = groups.inspect_kinematics(_lower_settings(raw), raw, live_status=legacy_live)
    _, gy2, gdc2 = legacy_layout.xy_groups
    assert gy2.live_carriage_mode == 'INACTIVE'
    assert gy2.live_peer_modes == (('dual_carriage', 'PRIMARY'),)
    assert gdc2.live_carriage_mode == 'PRIMARY'


def test_classic_corexy_awd_and_corexz_grouping():
    raw = {
        'printer': {'kinematics': 'corexy', 'max_velocity': 500.0, 'max_accel': 12000.0},
        'adxl345': {'cs_pin': 'PA4'},
        'resonance_tester': {'accel_chip': 'adxl345'},
        'stepper_x': {'position_min': 0.0, 'position_endstop': 300.0, 'position_max': 300.0,
                      'rotation_distance': 40.0, 'microsteps': 32},
        'tmc5160 stepper_x': {'cs_pin': 'PC0', 'run_current': 1.6},
        'stepper_x1': {'rotation_distance': 40.0, 'microsteps': 32},
        'tmc5160 stepper_x1': {'cs_pin': 'PC1', 'run_current': 1.6},
        'stepper_y': {'position_min': 0.0, 'position_endstop': 300.0, 'position_max': 300.0,
                      'rotation_distance': 40.0, 'microsteps': 32},
        'tmc5160 stepper_y': {'cs_pin': 'PC2', 'run_current': 1.6},
    }
    settings = _lower_settings(raw)
    rail.refuse_unsupported(settings, 'x')
    rail.refuse_unsupported(settings, 'y')
    layout = groups.inspect_kinematics(settings, raw)

    assert layout.kinematics == 'corexy'
    assert layout.supported_xy_motion is None
    assert [(g.group_key, g.label, g.kind, g.motion_supported) for g in layout.xy_groups] == [
        ('x', 'A', 'coupled_rail', None),
        ('y', 'B', 'single', None),
    ]
    ga, gb = layout.xy_groups
    assert [d.stepper_section for d in ga.drivers] == ['stepper_x', 'stepper_x1']
    assert [d.stepper_section for d in gb.drivers] == ['stepper_y']

    corexz = {
        'printer': {'kinematics': 'corexz', 'max_velocity': 300.0, 'max_accel': 3000.0},
        'adxl345': {'cs_pin': 'PA4'},
        'stepper_x': {'position_max': 220.0, 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper_x': {'uart_pin': 'PC0', 'run_current': 0.9},
        'stepper_y': {'position_max': 220.0, 'rotation_distance': 40.0, 'microsteps': 16},
        'tmc2209 stepper_y': {'uart_pin': 'PC1', 'run_current': 0.9},
    }
    cxz_layout = groups.inspect_kinematics(_lower_settings(corexz), corexz)
    assert cxz_layout.supported_xy_motion is False
    assert all(g.motion_supported is False for g in cxz_layout.xy_groups)
