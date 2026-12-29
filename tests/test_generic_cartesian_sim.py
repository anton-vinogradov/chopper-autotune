"""Simulator contract tests for Klipper generic_cartesian and IDEX using real Klipper modules."""
from __future__ import annotations

import os
import textwrap

import pytest

from chopper_autotune import groups
import klipper_front

MASTER_PIN = 'klipper-ce7002bedf37e938bb483572949f3703ac6476cb'


def _require_master_source() -> str:
    src_dir = os.path.join(klipper_front.SRC, MASTER_PIN)
    required = ('generic_cartesian.py', 'kinematic_stepper.py', 'idex_modes.py', 'mathutil.py')
    if all(os.path.isfile(os.path.join(src_dir, name)) for name in required):
        return MASTER_PIN
    msg = 'missing generic_cartesian Klipper sources in %s; run tests/fetch_klipper_sources.sh' % src_dir
    if os.environ.get('CHOPPER_CONTRACT'):
        pytest.fail(msg)
    pytest.skip(msg)


VOSTOK9_CFG = textwrap.dedent("""\
    [printer]
    kinematics: generic_cartesian
    max_velocity: 500
    max_accel: 10000

    [adxl345]
    cs_pin: PA4

    [resonance_tester]
    accel_chip: adxl345
    probe_points: 150, 150, 20

    [carriage xc]
    axis: x
    endstop_pin: PG6
    position_min: -52
    position_endstop: -52
    position_max: 302

    [dual_carriage wc]
    primary_carriage: xc
    endstop_pin: PG9
    position_min: -2
    position_endstop: 352
    position_max: 352
    safe_distance: 52

    [carriage ylc]
    axis: y
    endstop_pin: PG10
    position_min: 0
    position_endstop: 300
    position_max: 300

    [extra_carriage yrc]
    primary_carriage: ylc
    endstop_pin: PG11

    [carriage zc]
    axis: z
    endstop_pin: PG12
    position_min: -2
    position_endstop: 0
    position_max: 290

    [stepper motor_x]
    carriages: xc
    step_pin: PF13
    dir_pin: PF12
    enable_pin: !PF14
    microsteps: 16
    rotation_distance: 40

    [tmc5160 stepper motor_x]
    cs_pin: PC1
    run_current: 1.5
    interpolate: True

    [stepper motor_w]
    carriages: wc
    step_pin: PG0
    dir_pin: PG1
    enable_pin: !PF15
    microsteps: 16
    rotation_distance: 40

    [tmc5160 stepper motor_w]
    cs_pin: PC2
    run_current: 1.5
    interpolate: True

    [stepper motor_yl]
    carriages: ylc
    step_pin: PF11
    dir_pin: PG3
    enable_pin: !PG5
    microsteps: 16
    rotation_distance: 40

    [tmc5160 stepper motor_yl]
    cs_pin: PC3
    run_current: 1.5
    interpolate: True

    [stepper motor_yr]
    carriages: yrc
    step_pin: PG4
    dir_pin: PC1
    enable_pin: !PA0
    microsteps: 16
    rotation_distance: 40

    [tmc5160 stepper motor_yr]
    cs_pin: PC4
    run_current: 1.5
    interpolate: True

    [stepper motor_z]
    carriages: zc
    step_pin: PF9
    dir_pin: PF10
    enable_pin: !PG2
    microsteps: 16
    rotation_distance: 8

    [tmc5160 stepper motor_z]
    cs_pin: PC6
    run_current: 1.2
    interpolate: True

    [extruder]
    step_pin: PE2
    dir_pin: PE3
    enable_pin: !PD4
    microsteps: 16
    rotation_distance: 22.67
    nozzle_diameter: 0.4
    filament_diameter: 1.75
    heater_pin: PA2
    sensor_type: thermistor
    sensor_pin: PF4
    control: pid
    pid_Kp: 22.2
    pid_Ki: 1.08
    pid_Kd: 114
    min_temp: 0
    max_temp: 300

    [tmc2209 extruder]
    uart_pin: PC5
    run_current: 0.6
    interpolate: True

    [autotune_tmc extruder]
    motor: ldo-36sth20-1004ahg
    sg4_thrs: 10
""")


def _query_layout_readonly(front: klipper_front.Front) -> groups.KinematicsLayout:
    """Query configfile, dual_carriage, and toolhead over Klippy socket without G-code."""
    import contextlib

    before = len(front.scripts)
    with contextlib.closing(front.connect()) as kl:
        resp = kl.request('objects/query', {
            'objects': {
                'configfile': ['config', 'settings'],
                'dual_carriage': None,
                'toolhead': ['homed_axes', 'position'],
            },
        })['status']
    assert front.scripts[before:] == []
    assert front.crashes == []
    cfg = resp['configfile']
    return groups.inspect_kinematics(cfg['settings'], cfg['config'], live_status=resp)


def test_vostok9_sim_loads_real_generic_cartesian_and_readonly_query_sends_zero_gcode():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)

    layout = _query_layout_readonly(front)
    assert front.scripts == []
    assert front.moves == []
    assert front.head_moves == []

    assert layout.kinematics == 'generic_cartesian'
    assert layout.supported_xy_motion is False
    assert layout.config_errors == ()
    assert [g.group_key for g in layout.xy_groups] == [
        'carriage:xc',
        'dual_carriage:wc',
        'carriage:ylc',
    ]

    gx, gw, gy = layout.xy_groups
    assert gx.live_carriage_mode == 'PRIMARY'
    assert gw.live_carriage_mode == 'INACTIVE'
    assert [d.stepper_section for d in gy.drivers] == ['stepper motor_yl', 'stepper motor_yr']
    assert [d.tmc_command_stepper for d in gy.drivers] == ['motor_yl', 'motor_yr']
    assert [d.stepper_section for d in layout.z_groups[0].drivers] == ['stepper motor_z']
    assert layout.extruder is not None
    assert layout.extruder.autotune_goal == 'auto'
    assert all(g.motion_supported is False for g in layout.xy_groups)

    # Match groups.inspect_kinematics against real GenericPrinterRail steppers inside Klipper.
    kin = front.toolhead.get_kinematics()
    assert [s.get_name() for s in kin.carriages['xc'].get_rail().get_steppers()] == ['stepper motor_x']
    assert [s.get_name() for s in kin.carriages['wc'].get_rail().get_steppers()] == ['stepper motor_w']
    assert [s.get_name() for s in kin.carriages['ylc'].get_rail().get_steppers()] == [
        'stepper motor_yl',
        'stepper motor_yr',
    ]


def test_real_klipper_splits_tmc_short_name_from_stepper_enable_full_section_name():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)

    # DUMP_TMC registers only the short last word ('motor_x'), rejecting full section name.
    assert front.run('DUMP_TMC STEPPER=motor_x REGISTER=CHOPCONF') is None
    err_tmc = front.run('DUMP_TMC STEPPER="stepper motor_x" REGISTER=CHOPCONF')
    assert err_tmc is not None

    # SET_STEPPER_ENABLE and FORCE_MOVE register the full section name ('stepper motor_x').
    assert front.run('SET_STEPPER_ENABLE STEPPER="stepper motor_x" ENABLE=1') is None
    err_en = front.run('SET_STEPPER_ENABLE STEPPER=motor_x ENABLE=1')
    assert err_en is not None


def test_simple_generic_cartesian_default_axis_carriages_on_sim():
    source = _require_master_source()
    simple_cfg = textwrap.dedent("""\
        [printer]
        kinematics: generic_cartesian
        max_velocity: 300
        max_accel: 4000

        [adxl345]
        cs_pin: PA4

        [carriage x]
        endstop_pin: PA0
        position_endstop: 0
        position_max: 235

        [carriage y]
        endstop_pin: PA1
        position_endstop: 0
        position_max: 235

        [carriage z]
        endstop_pin: PA2
        position_endstop: 0
        position_max: 250

        [stepper sx]
        carriages: x
        step_pin: PB0
        dir_pin: PB1
        enable_pin: !PB2
        microsteps: 16
        rotation_distance: 40

        [tmc2209 stepper sx]
        uart_pin: PC0
        run_current: 0.9

        [stepper sy]
        carriages: y
        step_pin: PB3
        dir_pin: PB4
        enable_pin: !PB5
        microsteps: 16
        rotation_distance: 40

        [tmc2209 stepper sy]
        uart_pin: PC1
        run_current: 0.9

        [stepper sz]
        carriages: z
        step_pin: PB6
        dir_pin: PB7
        enable_pin: !PB8
        microsteps: 16
        rotation_distance: 8
    """)
    simple_front = klipper_front.Front(source, simple_cfg)
    simple_layout = _query_layout_readonly(simple_front)
    assert [g.group_key for g in simple_layout.xy_groups] == ['carriage:x', 'carriage:y']
    assert all(g.kind == 'single' and g.motion_supported is False for g in simple_layout.xy_groups)


def test_unpaired_dual_carriage_extra_carriage_and_shared_rail_on_sim():
    source = _require_master_source()
    unpaired_dc_cfg = textwrap.dedent("""\
        [printer]
        kinematics: generic_cartesian
        max_velocity: 400
        max_accel: 8000

        [carriage xc]
        axis: x
        endstop_pin: PA0
        position_endstop: 0
        position_max: 300

        [dual_carriage wc]
        axis: x
        endstop_pin: PA1
        position_endstop: 300
        position_max: 300

        [extra_carriage wc_aux]
        primary_carriage: wc
        endstop_pin: PA2

        [carriage yc]
        axis: y
        endstop_pin: PA3
        position_endstop: 0
        position_max: 300

        [carriage zc]
        axis: z
        endstop_pin: PA4
        position_endstop: 0
        position_max: 250

        [stepper sx]
        carriages: xc
        step_pin: PB0
        dir_pin: PB1
        microsteps: 16
        rotation_distance: 40

        [tmc5160 stepper sx]
        cs_pin: PC0
        run_current: 1.4

        [stepper sw1]
        carriages: wc
        step_pin: PB2
        dir_pin: PB3
        microsteps: 16
        rotation_distance: 40

        [tmc5160 stepper sw1]
        cs_pin: PC1
        run_current: 1.4

        [stepper sw2]
        carriages: wc_aux
        step_pin: PB4
        dir_pin: PB5
        microsteps: 16
        rotation_distance: 40

        [tmc5160 stepper sw2]
        cs_pin: PC2
        run_current: 1.4

        [stepper sy1]
        carriages: yc
        step_pin: PB6
        dir_pin: PB7
        microsteps: 16
        rotation_distance: 40

        [tmc5160 stepper sy1]
        cs_pin: PC3
        run_current: 1.4

        [stepper sy2]
        carriages: yc
        step_pin: PB10
        dir_pin: PB11
        microsteps: 16
        rotation_distance: 40

        [tmc5160 stepper sy2]
        cs_pin: PC4
        run_current: 1.4

        [stepper sz]
        carriages: zc
        step_pin: PB8
        dir_pin: PB9
        microsteps: 16
        rotation_distance: 8
    """)
    dc_front = klipper_front.Front(source, unpaired_dc_cfg)
    dc_layout = _query_layout_readonly(dc_front)
    _, gw, gy = dc_layout.xy_groups
    assert gw.group_key == 'dual_carriage:wc'
    assert gw.carriages == ('wc', 'wc_aux')
    assert [d.stepper_section for d in gw.drivers] == ['stepper sw1', 'stepper sw2']
    assert gy.group_key == 'carriage:yc'
    assert gy.kind == 'coupled_rail'
    assert [d.stepper_section for d in gy.drivers] == ['stepper sy1', 'stepper sy2']
    kin = dc_front.toolhead.get_kinematics()
    assert [s.get_name() for s in kin.carriages['yc'].get_rail().get_steppers()] == [
        'stepper sy1',
        'stepper sy2',
    ]


def test_active_carriage_switch_and_copy_mirror_modes_via_real_idex_modes():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)

    # Real idex_modes refuses COPY/MIRROR before homing X.
    unhomed_err = front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY')
    assert unhomed_err is not None and 'must be homed' in unhomed_err

    # Fixture setup: home and switch active carriage to wc.
    assert front.run('G28') is None
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    setup_count = len(front.scripts)

    switched = _query_layout_readonly(front)
    assert front.scripts[setup_count:] == []
    gx, gw, _ = switched.xy_groups
    assert gx.live_carriage_mode == 'INACTIVE'
    assert gw.live_carriage_mode == 'PRIMARY'
    assert gx.motion_supported is False
    assert gw.motion_supported is False

    # Fixture setup: activate xc as PRIMARY and put wc into COPY, then MIRROR.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=xc MODE=PRIMARY') is None
    for mode in ('COPY', 'MIRROR'):
        assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=' + mode) is None
        after_mode_setup = len(front.scripts)
        coupled_layout = _query_layout_readonly(front)
        assert front.scripts[after_mode_setup:] == []
        gx_m, gw_m, _ = coupled_layout.xy_groups
        assert gx_m.live_carriage_mode == 'PRIMARY'
        assert gw_m.live_carriage_mode == mode
        assert any(mode in w for w in gx_m.warnings)
        assert any(mode in b for b in gx_m.motion_blockers)
        assert any(mode in b for b in gw_m.motion_blockers)


def test_runtime_set_stepper_carriages_mutates_live_coeffs_without_changing_configfile():
    source = _require_master_source()
    mixed_cfg = textwrap.dedent("""\
        [printer]
        kinematics: generic_cartesian
        max_velocity: 300
        max_accel: 5000

        [carriage xc]
        axis: x
        endstop_pin: PA0
        position_endstop: 0
        position_max: 250

        [carriage yc]
        axis: y
        endstop_pin: PA1
        position_endstop: 0
        position_max: 250

        [carriage zc]
        axis: z
        endstop_pin: PA2
        position_endstop: 0
        position_max: 250

        [stepper core_a]
        carriages: xc-yc
        step_pin: PB0
        dir_pin: PB1
        microsteps: 16
        rotation_distance: 40

        [tmc2209 stepper core_a]
        uart_pin: PC0
        run_current: 1.0

        [stepper core_b]
        carriages: xc+yc
        step_pin: PB2
        dir_pin: PB3
        microsteps: 16
        rotation_distance: 40

        [tmc2209 stepper core_b]
        uart_pin: PC1
        run_current: 1.0

        [stepper sz]
        carriages: zc
        step_pin: PB4
        dir_pin: PB5
        microsteps: 16
        rotation_distance: 8
    """)
    front = klipper_front.Front(source, mixed_cfg)

    # Real Klipper allows changing coefficients at runtime while configfile keeps the startup string.
    assert front.run('SET_STEPPER_CARRIAGES STEPPER=core_a CARRIAGES=0.5*xc-0.5*yc') is None
    kin = front.toolhead.get_kinematics()
    core_a = next(s for s in kin.kin_steppers if s.get_name(short=True) == 'core_a')
    assert core_a.get_kin_coeffs() == (0.5, -0.5, 0.0)

    # Real Klipper rejects adding/removing carriages via SET_STEPPER_CARRIAGES.
    add_err = front.run('SET_STEPPER_CARRIAGES STEPPER=core_b CARRIAGES=xc')
    assert add_err is not None and 'cannot add or remove' in add_err

    setup_count = len(front.scripts)
    layout = _query_layout_readonly(front)
    assert front.scripts[setup_count:] == []
    assert len(layout.xy_groups) == 1
    assert layout.xy_groups[0].kind == 'mixed_kinematics'
    assert layout.xy_groups[0].motion_supported is False


@pytest.mark.parametrize('mutate_fn', [
    lambda cfg: cfg.replace('carriages: xc', 'carriages: xc - ylc'),
    lambda cfg: cfg + '\n[extra_carriage yrc2]\nprimary_carriage: yrc\nendstop_pin: PG14\n',
    lambda cfg: cfg.replace('position_max: 302\n', ''),
    lambda cfg: cfg.replace('carriages: xc\n', 'carriages: xc+ylc\n').replace(
        'carriages: ylc\n', 'carriages: 2*xc+2*ylc\n'
    ).replace('carriages: yrc\n', 'carriages: 2*xc+2*yrc\n'),
])
def test_real_klipper_rejects_invalid_or_singular_generic_cartesian_configs(mutate_fn):
    source = _require_master_source()
    with pytest.raises(klipper_front.ConfigError):
        klipper_front.Front(source, mutate_fn(VOSTOK9_CFG))


def test_real_klipper_accepts_small_scaled_coefficients():
    source = _require_master_source()
    scaled_cfg = (
        VOSTOK9_CFG
        .replace('carriages: xc\n', 'carriages: 0.01*xc\n')
        .replace('carriages: wc\n', 'carriages: 0.01*wc\n')
        .replace('carriages: ylc\n', 'carriages: 0.01*ylc\n')
        .replace('carriages: yrc\n', 'carriages: 0.01*yrc\n')
        .replace('carriages: zc\n', 'carriages: 0.01*zc\n')
    )
    scaled_front = klipper_front.Front(source, scaled_cfg)
    scaled_layout = _query_layout_readonly(scaled_front)
    assert scaled_layout.config_errors == ()
    assert [g.group_key for g in scaled_layout.xy_groups] == [
        'carriage:xc',
        'dual_carriage:wc',
        'carriage:ylc',
    ]


def test_mixed_idex_carriage_linkage_preserves_live_copy_mode_on_sim():
    source = _require_master_source()
    mixed_idex_cfg = (
        VOSTOK9_CFG
        .replace('carriages: xc\n', 'carriages: xc+ylc\n')
        .replace('carriages: wc\n', 'carriages: wc-ylc\n')
    )
    mixed_front = klipper_front.Front(source, mixed_idex_cfg)
    assert mixed_front.run('G28') is None
    assert mixed_front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY') is None
    setup_count = len(mixed_front.scripts)

    mixed_layout = _query_layout_readonly(mixed_front)
    assert mixed_front.scripts[setup_count:] == []
    assert len(mixed_layout.xy_groups) == 1
    mixed_group = mixed_layout.xy_groups[0]
    assert mixed_group.kind == 'mixed_kinematics'
    assert mixed_group.live_modes == (('xc', 'PRIMARY'), ('wc', 'COPY'))
    assert any('COPY' in w for w in mixed_group.warnings)
    assert any('COPY' in b for b in mixed_group.motion_blockers)


def test_coupled_rail_driver_mismatches_load_in_klipper_but_groups_block_them():
    source = _require_master_source()
    mismatched_cfg = VOSTOK9_CFG.replace(
        '[tmc5160 stepper motor_yr]\ncs_pin: PC4\nrun_current: 1.5\ninterpolate: True',
        '[tmc2209 stepper motor_yr]\nuart_pin: PC4\nrun_current: 1.2\ninterpolate: True',
    ).replace(
        '[stepper motor_yr]\ncarriages: yrc\nstep_pin: PG4\ndir_pin: PC1\nenable_pin: !PA0\nmicrosteps: 16',
        '[stepper motor_yr]\ncarriages: yrc\nstep_pin: PG4\ndir_pin: PC1\nenable_pin: !PA0\nmicrosteps: 32',
    )
    front = klipper_front.Front(source, mismatched_cfg)
    layout = _query_layout_readonly(front)
    assert front.scripts == []

    gy = next(g for g in layout.xy_groups if g.group_key == 'carriage:ylc')
    issues_text = ' | '.join(gy.config_issues)
    assert 'TMC5160' in issues_text and 'TMC2209' in issues_text
    assert 'microsteps' in issues_text
    assert gy.motion_supported is False
