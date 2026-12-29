"""Simulator contract tests for Klipper generic_cartesian and IDEX using real Klipper modules."""
from __future__ import annotations

import configparser
import contextlib
import io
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


# X/Y carriages (xc, wc, ylc, yrc), X/Y/Z steppers (motor_x, motor_w, motor_yl, motor_yr,
# motor_z), 5x TMC5160, TMC2209 extruder with [autotune_tmc extruder], and [adxl345] follow
# #246 and #issuecomment-8196000802. The Z carriage section name ([carriage zc]) and motor_z -> zc
# linkage, MCU pin assignments, travel numbers, and heater PID constants below are synthetic
# simulator fixture values required by Klipper's config loader (every pin unique).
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
    dir_pin: PG15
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


def _edit_cfg(base_cfg: str, *,
              updates: 'dict[str, dict[str, str | None]] | None' = None,
              renames: 'dict[str, str] | None' = None) -> str:
    """Deterministically edit INI sections/options without fragile multi-line string replace."""
    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(base_cfg)
    for old_sec, new_sec in (renames or {}).items():
        assert parser.has_section(old_sec), f'missing section {old_sec!r}'
        items = list(parser.items(old_sec))
        parser.remove_section(old_sec)
        parser.add_section(new_sec)
        for k, v in items:
            parser.set(new_sec, k, v)
    for sec, opts in (updates or {}).items():
        if not parser.has_section(sec):
            parser.add_section(sec)
        for opt, val in opts.items():
            if val is None:
                assert parser.remove_option(sec, opt), f'missing option {opt!r} in {sec!r}'
            else:
                parser.set(sec, opt, str(val))
    buf = io.StringIO()
    parser.write(buf)
    return buf.getvalue()


def _query_status_readonly(front: klipper_front.Front) -> dict:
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
    return resp


def _query_layout_readonly(front: klipper_front.Front) -> groups.KinematicsLayout:
    """Query configfile, dual_carriage, and toolhead over Klippy socket without G-code."""
    resp = _query_status_readonly(front)
    cfg = resp['configfile']
    return groups.inspect_kinematics(cfg['settings'], cfg['config'], live_status=resp)


def test_vostok9_fixture_uses_unique_pins():
    parser = configparser.RawConfigParser(strict=False)
    parser.read_string(VOSTOK9_CFG)
    seen_pins: dict[str, tuple[str, str]] = {}
    for sec in parser.sections():
        for opt, val in parser.items(sec):
            if opt.endswith('_pin'):
                pin = val.strip().lstrip('!^~')
                assert pin not in seen_pins, (
                    f'duplicate pin {pin} in [{sec}] {opt} and {seen_pins[pin]}'
                )
                seen_pins[pin] = (sec, opt)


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

    assert front.run('DUMP_TMC STEPPER=motor_x REGISTER=CHOPCONF') is None
    err_tmc = front.run('DUMP_TMC STEPPER="stepper motor_x" REGISTER=CHOPCONF')
    assert err_tmc is not None
    assert 'STEPPER' in err_tmc and 'stepper motor_x' in err_tmc

    assert front.run('SET_STEPPER_ENABLE STEPPER="stepper motor_x" ENABLE=1') is None
    err_en = front.run('SET_STEPPER_ENABLE STEPPER=motor_x ENABLE=1')
    assert err_en is not None
    assert 'STEPPER' in err_en and 'motor_x' in err_en


def test_sim_active_rail_tracks_idex_transform_and_refuses_generic_cartesian_vibration():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)

    assert front.run('G28') is None
    assert front.rail('x') == ['stepper motor_x']

    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.rail('x') == ['stepper motor_w']

    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=xc MODE=PRIMARY') is None
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY') is None
    assert front.rail('x') == ['stepper motor_x', 'stepper motor_w']

    # Pseudo-physics vibration synthesis is explicitly refused on generic_cartesian.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=INACTIVE') is None
    assert front.run('G1 X150 F1200\nM400') is None
    assert front.head_moves
    with pytest.raises(NotImplementedError, match='generic_cartesian'):
        front.head_vibration(front.head_moves[-1])
    with pytest.raises(NotImplementedError, match='generic_cartesian'):
        front.samples(0.0, front.toolhead.print_time + 0.1)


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

    unhomed_err = front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY')
    assert unhomed_err is not None and 'must be homed' in unhomed_err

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

    assert front.run('SET_STEPPER_CARRIAGES STEPPER=core_a CARRIAGES=0.5*xc-0.5*yc') is None
    kin = front.toolhead.get_kinematics()
    core_a = next(s for s in kin.kin_steppers if s.get_name(short=True) == 'core_a')
    assert core_a.get_kin_coeffs() == (0.5, -0.5, 0.0)

    add_err = front.run('SET_STEPPER_CARRIAGES STEPPER=core_b CARRIAGES=xc')
    assert add_err is not None and 'cannot add or remove' in add_err

    setup_count = len(front.scripts)
    resp = _query_status_readonly(front)
    assert front.scripts[setup_count:] == []
    # configfile.settings and configfile.config still report the startup 'xc-yc' expression.
    assert resp['configfile']['settings']['stepper core_a']['carriages'] == 'xc-yc'
    assert resp['configfile']['config']['stepper core_a']['carriages'] == 'xc-yc'

    layout = groups.inspect_kinematics(
        resp['configfile']['settings'], resp['configfile']['config'], live_status=resp)
    assert len(layout.xy_groups) == 1
    assert layout.xy_groups[0].kind == 'mixed_kinematics'
    assert layout.xy_groups[0].motion_supported is False


@pytest.mark.parametrize(('mutate_fn', 'expected_match'), [
    (
        lambda cfg: _edit_cfg(cfg, updates={'stepper motor_x': {'carriages': 'xc - ylc'}}),
        r"Invalid ' ylc'",
    ),
    (
        lambda cfg: _edit_cfg(cfg, updates={
            'extra_carriage yrc2': {'primary_carriage': 'yrc', 'endstop_pin': 'PG14'},
        }),
        r"Choice 'yrc' for option 'primary_carriage'",
    ),
    (
        lambda cfg: _edit_cfg(cfg, updates={'carriage xc': {'position_max': None}}),
        r"Option 'position_max' in section 'carriage xc' must be specified",
    ),
    (
        lambda cfg: _edit_cfg(cfg, updates={
            'stepper motor_x': {'carriages': 'xc+ylc'},
            'stepper motor_yl': {'carriages': '2*xc+2*ylc'},
            'stepper motor_yr': {'carriages': '2*xc+2*yrc'},
        }),
        r'allow independent movements',
    ),
])
def test_real_klipper_rejects_invalid_or_singular_generic_cartesian_configs(mutate_fn, expected_match):
    source = _require_master_source()
    with pytest.raises(klipper_front.ConfigError, match=expected_match):
        klipper_front.Front(source, mutate_fn(VOSTOK9_CFG))


def test_real_klipper_accepts_small_scaled_coefficients():
    source = _require_master_source()
    scaled_cfg = _edit_cfg(VOSTOK9_CFG, updates={
        'stepper motor_x': {'carriages': '0.01*xc'},
        'stepper motor_w': {'carriages': '0.01*wc'},
        'stepper motor_yl': {'carriages': '0.01*ylc'},
        'stepper motor_yr': {'carriages': '0.01*yrc'},
        'stepper motor_z': {'carriages': '0.01*zc'},
    })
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
    mixed_idex_cfg = _edit_cfg(VOSTOK9_CFG, updates={
        'stepper motor_x': {'carriages': 'xc+ylc'},
        'stepper motor_w': {'carriages': 'wc-ylc'},
    })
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
    mismatched_cfg = _edit_cfg(
        VOSTOK9_CFG,
        renames={'tmc5160 stepper motor_yr': 'tmc2209 stepper motor_yr'},
        updates={
            'tmc2209 stepper motor_yr': {'cs_pin': None, 'uart_pin': 'PC4', 'run_current': '1.2'},
            'stepper motor_yr': {'microsteps': '32'},
        },
    )
    front = klipper_front.Front(source, mismatched_cfg)
    layout = _query_layout_readonly(front)
    assert front.scripts == []

    gy = next(g for g in layout.xy_groups if g.group_key == 'carriage:ylc')
    issues_text = ' | '.join(gy.config_issues)
    assert 'TMC5160' in issues_text and 'TMC2209' in issues_text
    assert 'microsteps' in issues_text and '32' in issues_text
    assert gy.motion_supported is False


def test_release_modules_restores_sys_modules_if_extra_import_fails(monkeypatch):
    source = _require_master_source()
    orig_load = klipper_front.load
    before_keys = set(klipper_front.sys.modules)

    def boom_on_mathutil(name: str, path: str):
        if name == 'mathutil':
            raise RuntimeError('simulated mathutil load failure')
        return orig_load(name, path)

    monkeypatch.setattr(klipper_front, 'load', boom_on_mathutil)
    dummy_front = type('DummyFront', (), {})()
    with pytest.raises(RuntimeError, match='simulated mathutil load failure'):
        with klipper_front.release_modules(source, dummy_front):
            pass

    assert set(klipper_front.sys.modules) == before_keys
