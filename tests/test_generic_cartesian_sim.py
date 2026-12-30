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

    # FORCE_MOVE vibration synthesis remains refused on generic_cartesian; toolhead G1
    # moves synthesize vibration per active carriage and sensor mount.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=INACTIVE') is None
    assert front.run('G1 X150 F3600\nM400') is None
    assert front.head_moves
    assert front.head_vibration(front.head_moves[-1]) > klipper_front.STANDSTILL_MG
    samples = front.samples(0.0, front.toolhead.print_time + 0.1)
    assert len(samples) > 10
    with pytest.raises(NotImplementedError, match='generic_cartesian'):
        front.vibration({'stepper': 'stepper motor_x', 'speed': 60.0, 'chips': {}})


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


def _vostok9_with_guard(extra_cfg: str = '') -> str:
    return '[chopper_autotune_guard]\n\n' + VOSTOK9_CFG + ('\n' + extra_cfg if extra_cfg else '')


def _encode_guard_expected(spec: dict) -> str:
    import json
    return json.dumps(spec, sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


def _vostok9_expected_xy() -> str:
    return _encode_guard_expected({
        'stepper motor_x': {'carriages': ['xc'], 'coeffs': [1.0, 0.0, 0.0]},
        'stepper motor_w': {'carriages': ['wc'], 'coeffs': [1.0, 0.0, 0.0]},
        'stepper motor_yl': {'carriages': ['ylc'], 'coeffs': [0.0, 1.0, 0.0]},
        'stepper motor_yr': {'carriages': ['yrc'], 'coeffs': [0.0, 1.0, 0.0]},
    })


def test_idex_rehome_after_wc_primary_restores_primary_carriage_xc():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)

    assert front.run('G28 X Y') is None
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.run('G1 X200 F6000\nM400') is None
    assert front.rail('x') == ['stepper motor_w']

    # Real idex_modes.DualCarriages.home restores primary_rails[0] (xc) to PRIMARY at its endstop.
    assert front.run('G28 X') is None
    status = front.status({'dual_carriage': None, 'toolhead': ['homed_axes', 'position']})
    assert status['dual_carriage']['carriages'] == {
        'carriage xc': 'PRIMARY',
        'dual_carriage wc': 'INACTIVE',
    }
    assert front.rail('x') == ['stepper motor_x']
    assert status['toolhead']['position'][0] == pytest.approx(-52.0)

    # Toggling wc PRIMARY without G1 reads wc's tracked endstop park coordinate (352.0).
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.status({'toolhead': ['position']})['toolhead']['position'][0] == pytest.approx(352.0)


def test_idex_same_direction_homing_homes_outer_carriage_before_inner():
    source = _require_master_source()
    same_dir_cfg = _edit_cfg(VOSTOK9_CFG, updates={
        'carriage xc': {'position_min': '0', 'position_endstop': '290', 'position_max': '300'},
        'dual_carriage wc': {
            'position_min': '50',
            'position_endstop': '352',
            'position_max': '352',
            'safe_distance': '55',
        },
    })
    front = klipper_front.Front(source, same_dir_cfg)

    assert front.run('G28 X') is None
    assert front.homings[-1]['rails']['x'] == ['wc', 'xc']
    status = front.status({'dual_carriage': None, 'toolhead': ['position']})
    assert status['dual_carriage']['carriages'] == {
        'carriage xc': 'PRIMARY',
        'dual_carriage wc': 'INACTIVE',
    }
    assert status['toolhead']['position'][0] == pytest.approx(290.0)
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.status({'toolhead': ['position']})['toolhead']['position'][0] == pytest.approx(352.0)


def test_guard_status_exposes_live_set_stepper_carriages_mutation_before_g28():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())

    assert front.run('SET_STEPPER_CARRIAGES STEPPER=motor_x CARRIAGES=2*xc') is None
    setup_scripts = len(front.scripts)
    with contextlib.closing(front.connect()) as kl:
        resp = kl.request('objects/query', {
            'objects': {
                'configfile': ['config', 'settings'],
                'chopper_autotune_guard': None,
            },
        })['status']
    assert front.scripts[setup_scripts:] == []
    assert resp['configfile']['settings']['stepper motor_x']['carriages'] == 'xc'
    guard = resp['chopper_autotune_guard']
    assert guard['version'] == 1
    assert guard['generic_cartesian'] is True
    assert guard['kin_steppers']['stepper motor_x']['coeffs'] == [2.0, 0.0, 0.0]


def test_guard_home_blocks_mutated_x_coeff_before_xy_g28_even_for_y_workflow():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())

    assert front.run('SET_STEPPER_CARRIAGES STEPPER=motor_x CARRIAGES=2*xc') is None
    err = front.run('CHOPPER_GUARD_HOME TOKEN=home-1 AXES=xy EXPECTED=%s' % _vostok9_expected_xy())
    assert err is not None
    assert 'stepper motor_x' in err and '2' in err
    assert front.homings == []
    assert front.status({'chopper_autotune_guard': None})['chopper_autotune_guard']['last_token'] is None


def test_guard_move_blocks_midrun_set_stepper_carriages_with_zero_head_moves():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())
    expected = _vostok9_expected_xy()

    assert front.run('CHOPPER_GUARD_HOME TOKEN=h1 AXES=xy EXPECTED=%s' % expected) is None
    assert front.status({'chopper_autotune_guard': None})['chopper_autotune_guard']['last_token'] == 'h1'

    assert front.run('SET_STEPPER_CARRIAGES STEPPER=motor_yl CARRIAGES=-ylc') is None
    before_moves = len(front.head_moves)
    err = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m1 EXPECTED=%s CARRIAGE=ylc AXIS=y X=100 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err is not None
    assert 'stepper motor_yl' in err
    assert len(front.head_moves) == before_moves
    assert front.status({'chopper_autotune_guard': None})['chopper_autotune_guard']['last_token'] == 'h1'


def test_guard_move_blocks_g92_offset_g91_and_m220_speed_factor():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())
    expected = _vostok9_expected_xy()

    assert front.run('CHOPPER_GUARD_HOME TOKEN=h1 AXES=xy EXPECTED=%s' % expected) is None
    assert front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m0 EXPECTED=%s CARRIAGE=xc AXIS=x X=100 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    ) is None
    assert len(front.head_moves) == 1

    # G92 shifts position - gcode_position while leaving homing_origin at 0.0.
    assert front.run('G92 X0') is None
    gm = front.status({'gcode_move': ['homing_origin', 'position', 'gcode_position']})['gcode_move']
    assert gm['homing_origin'][0] == pytest.approx(0.0)
    assert gm['position'][0] - gm['gcode_position'][0] == pytest.approx(100.0)
    err_g92 = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m1 EXPECTED=%s CARRIAGE=xc AXIS=x X=120 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_g92 is not None and 'base' in err_g92.lower()
    assert len(front.head_moves) == 1

    # Reset G92 via G92 X100, then verify G91 relative mode and M220 speed_factor are caught.
    assert front.run('G92 X100\nG91') is None
    err_g91 = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m2 EXPECTED=%s CARRIAGE=xc AXIS=x X=120 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_g91 is not None and 'G90' in err_g91
    assert len(front.head_moves) == 1

    assert front.run('G90\nM220 S80') is None
    err_m220 = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m3 EXPECTED=%s CARRIAGE=xc AXIS=x X=120 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_m220 is not None and 'speed_factor' in err_m220
    assert len(front.head_moves) == 1


def test_guard_move_enforces_idex_safe_distance_and_blocks_copy_mirror_or_zero_clearance():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())
    expected = _vostok9_expected_xy()

    assert front.run('CHOPPER_GUARD_HOME TOKEN=h1 AXES=xy EXPECTED=%s' % expected) is None
    # wc is parked at 352 with safe_distance=52 -> xc max safe coordinate is 300.0 even though
    # xc.position_max is 302.0.
    err_range = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m_oob EXPECTED=%s CARRIAGE=xc AXIS=x X=301 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_range is not None and 'range' in err_range.lower()
    assert front.head_moves == []

    # COPY mode on peer carriage must be rejected.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY') is None
    err_copy = front.run(
        'CHOPPER_GUARD_MOVE TOKEN=m_copy EXPECTED=%s CARRIAGE=xc AXIS=x X=100 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_copy is not None and 'COPY' in err_copy
    assert front.head_moves == []

    # Zero safe_distance disables collision checks in idex_modes.py -> guard must refuse.
    zero_safe_cfg = _vostok9_with_guard()
    zero_safe_cfg = _edit_cfg(zero_safe_cfg, updates={'dual_carriage wc': {'safe_distance': '0'}})
    front_zero = klipper_front.Front(source, zero_safe_cfg)
    assert front_zero.run('CHOPPER_GUARD_HOME TOKEN=hz AXES=xy EXPECTED=%s' % expected) is None
    err_zero = front_zero.run(
        'CHOPPER_GUARD_MOVE TOKEN=mz EXPECTED=%s CARRIAGE=xc AXIS=x X=100 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % expected
    )
    assert err_zero is not None and 'safe_distance' in err_zero
    assert front_zero.head_moves == []

    # Excessive safe_distance producing a zero-width (lo == hi) locked range in idex_modes.py
    # must fail closed during CHOPPER_GUARD_HOME.
    locked_cfg = _edit_cfg(_vostok9_with_guard(), updates={
        'dual_carriage wc': {'safe_distance': '500'},
    })
    front_locked = klipper_front.Front(source, locked_cfg)
    err_locked = front_locked.run(
        'CHOPPER_GUARD_HOME TOKEN=hl AXES=xy EXPECTED=%s' % expected
    )
    assert err_locked is not None and 'zero-width' in err_locked
    assert front_locked.status({'chopper_autotune_guard': None})['chopper_autotune_guard']['last_token'] is None


def test_unknown_or_macro_intercepted_guard_move_executes_zero_g1():
    source = _require_master_source()
    # Without [chopper_autotune_guard], Klipper's cmd_default prints Unknown command,
    # and because there is no trailing G1 line, zero moves execute.
    front_missing = klipper_front.Front(source, VOSTOK9_CFG)
    assert front_missing.run('G28 X Y') is None
    assert front_missing.run(
        'CHOPPER_GUARD_MOVE TOKEN=t1 EXPECTED=%s CARRIAGE=xc AXIS=x X=120 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % _vostok9_expected_xy()
    ) is None
    assert front_missing.head_moves == []
    assert any('Unknown command:"CHOPPER_GUARD_MOVE"' in line for line in front_missing.console)

    # With a user macro overriding CHOPPER_GUARD_MOVE (when guard module is unloaded),
    # no G1 runs and chopper_autotune_guard status object is absent / unconfirmed.
    hijacked_cfg = VOSTOK9_CFG + '\n[gcode_macro CHOPPER_GUARD_MOVE]\ngcode:\n    M118 hijacked\n'
    front_hijack = klipper_front.Front(source, hijacked_cfg)
    assert front_hijack.run('G28 X Y') is None
    assert front_hijack.run(
        'CHOPPER_GUARD_MOVE TOKEN=t2 EXPECTED=%s CARRIAGE=xc AXIS=x X=120 Y=150 F=3600 '
        'BASE_X=0 BASE_Y=0 WAIT=1' % _vostok9_expected_xy()
    ) is None
    assert front_hijack.head_moves == []
    assert 'chopper_autotune_guard' not in front_hijack.status({'chopper_autotune_guard': None})


def test_guard_clear_xy_homing_preserves_z_homing_without_force_move():
    source = _require_master_source()
    front = klipper_front.Front(source, _vostok9_with_guard())
    # VOSTOK9_CFG has no [force_move] enable_force_move: True -> SET_KINEMATIC_POSITION is absent.
    cmds = front.status({'gcode': ['commands']})['gcode']['commands']
    assert 'SET_KINEMATIC_POSITION' not in cmds
    assert front.run('G28 X Y Z') is None
    assert front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == 'xyz'

    assert front.run('CHOPPER_GUARD_CLEAR_XY_HOMING TOKEN=clr1') is None
    status = front.status({'toolhead': ['homed_axes'], 'chopper_autotune_guard': None})
    assert status['toolhead']['homed_axes'] == 'z'
    assert status['chopper_autotune_guard']['last_token'] == 'clr1'


def test_sim_snapshots_coefficients_per_move_across_xc_wc_xc_switches():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)
    front.mount_sensor('adxl345', ('xc', 'ylc'))

    assert front.run('G28 X Y') is None
    # Move 1: xc active at 60 mm/s (F3600) with noisy toff=1 on motor_x.
    assert front.run('SET_TMC_FIELD STEPPER=motor_x FIELD=toff VALUE=1') is None
    assert front.run('SET_TMC_FIELD STEPPER=motor_w FIELD=toff VALUE=4') is None
    assert front.run('G1 X120 F3600\nM400') is None
    m1 = front.head_moves[-1]

    # Move 2: switch to wc PRIMARY (sensor still on parked xc!) and move wc at 60 mm/s.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.run('G1 X200 F3600\nM400') is None
    m2 = front.head_moves[-1]

    # Move 3: switch back to xc PRIMARY, tune motor_x to quiet toff=4, hend=3, move xc at 60 mm/s.
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=xc MODE=PRIMARY') is None
    assert front.run('SET_TMC_FIELD STEPPER=motor_x FIELD=toff VALUE=4\n'
                     'SET_TMC_FIELD STEPPER=motor_x FIELD=hend VALUE=3') is None
    assert front.run('G1 X40 F3600\nM400') is None
    m3 = front.head_moves[-1]

    # Querying vibration retroactively after all 3 moves must use each move's own snapshot.
    v1 = front.head_vibration(m1, sensor='adxl345')
    v2 = front.head_vibration(m2, sensor='adxl345')
    v3 = front.head_vibration(m3, sensor='adxl345')
    assert v2 == pytest.approx(klipper_front.STANDSTILL_MG)
    assert v1 > v3 > klipper_front.STANDSTILL_MG


def test_sim_routes_two_independent_sensor_subscriptions_by_method_and_name():
    source = _require_master_source()
    dual_sensor_cfg = _edit_cfg(VOSTOK9_CFG, renames={'adxl345': 'adxl345 head_x'}, updates={
        'lis2dw head_w': {'cs_pin': 'PA15'},
        'resonance_tester': {'accel_chip': None, 'accel_chips': 'adxl345 head_x, lis2dw head_w'},
    })
    front = klipper_front.Front(source, dual_sensor_cfg)
    front.mount_sensor('adxl345 head_x', ('xc', 'ylc'))
    front.mount_sensor('lis2dw head_w', ('wc', 'ylc'))

    with contextlib.closing(front.connect()) as kl_x, contextlib.closing(front.connect()) as kl_w:
        kl_x.subscribe_accel('adxl345 head_x')
        kl_w.subscribe_accel('lis2dw head_w')

        kl_x.gcode('G28 X Y')
        t0 = kl_x.print_time()
        kl_x.gcode('G1 X120 F3600\nM400')
        t1 = kl_x.print_time()
        kl_x.wait_for_sample(t1)
        kl_w.wait_for_sample(t1)

        sx_on_xc = kl_x.samples_between(t0 + 0.2, t1 - 0.2)
        sw_on_xc = kl_w.samples_between(t0 + 0.2, t1 - 0.2)
        assert max(abs(row[1]) for row in sx_on_xc) > 200.0
        assert max(abs(row[1]) for row in sw_on_xc) <= klipper_front.STANDSTILL_MG + 1e-6

        kl_x.gcode('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY')
        t2 = kl_x.print_time()
        kl_x.gcode('G1 X220 F3600\nM400')
        t3 = kl_x.print_time()
        kl_x.wait_for_sample(t3)
        kl_w.wait_for_sample(t3)

        sx_on_wc = kl_x.samples_between(t2 + 0.2, t3 - 0.2)
        sw_on_wc = kl_w.samples_between(t2 + 0.2, t3 - 0.2)
        assert max(abs(row[1]) for row in sx_on_wc) <= klipper_front.STANDSTILL_MG + 1e-6
        assert max(abs(row[1]) for row in sw_on_wc) > 200.0


def test_sim_models_frame_crosstalk_above_2x_standstill_and_fault_injection():
    source = _require_master_source()
    front = klipper_front.Front(source, VOSTOK9_CFG)
    # 2% frame crosstalk from moving wc (640 mg at 60 mm/s on toff=4, hend=3) onto parked xc
    # yields 12.8 mg = 2.56x the 5.0 mg standstill floor.
    front.mount_sensor('adxl345', ('xc',), crosstalk=0.02)

    assert front.run('G28 X Y') is None
    assert front.run('SET_TMC_FIELD STEPPER=motor_w FIELD=toff VALUE=4\n'
                     'SET_TMC_FIELD STEPPER=motor_w FIELD=hend VALUE=3') is None
    assert front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    assert front.run('G1 X200 F3600\nM400') is None
    parked_mg = front.head_vibration(front.head_moves[-1], sensor='adxl345')
    assert parked_mg == pytest.approx(12.8)
    assert parked_mg / klipper_front.STANDSTILL_MG == pytest.approx(2.56)

    # Bad-data / overflow / stalled-stream fault injection per sensor.
    with contextlib.closing(front.connect()) as kl:
        kl.subscribe_accel('adxl345')
        front.inject_sensor_fault('adxl345', overflows=3)
        kl.gcode('G4 P50')
        assert kl.overflows == 3

        front.inject_sensor_fault('adxl345', non_finite=True)
        t0 = kl.print_time()
        kl.gcode('G4 P100')
        t1 = kl.print_time()
        kl.wait_for_sample(t1)
        batch = kl.samples_between(t0, t1)
        assert any(not (row[1] == row[1]) for row in batch)
