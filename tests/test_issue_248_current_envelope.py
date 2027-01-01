"""Single-guarantee regression tests for Issue #248:
- idle [bed_mesh] with mesh_matrix=[[]] vs active [[0.0]] / unnamed / named meshes;
- speed-dependent 25 ms multi-MCU homing overshoot on min/max and asymmetric CoreXY rails;
- [endstop_phase stepper_x/y] refusal before motion while allowing Z / bare section;
- G28 Y -> G28 X measurement homing order, Y repeatability stop, and no-retry G28 on failure;
- MotionSession 0.01 mm precision after GET_POSITION and conservative busy restore when unconfirmed.
"""
from __future__ import annotations

from types import SimpleNamespace
import pytest

import klipper_front
# Import summary before machine() / _connect_cli() monkeypatch klippy.Klippy to a lambda,
# so summary.Klippy binds to the real Klippy class for isinstance() checks in later tests.
import chopper_autotune.summary  # noqa: F401
from chopper_autotune import collect, current, demo, envelope
from chopper_autotune.cli import main
from chopper_autotune.klippy import Klippy, KlippyError
from test_klipper_front import (AT_RUNTIME, SOURCES, TUNED, assert_clean, limits_in_force,
                                printer_cfg, require, run_tool)
from test_stop_and_restore import _connect_cli, awd_cfg

LATEST = SOURCES[-1]


def _homing_settings(kinematics='corexy', *, end_x=0.0, end_y=0.0, max_xy=300.0,
                     speed=80.0, second_speed=20.0, retract=5.0,
                     micro_x=16, micro_y=16, extra=None):
    def rail(end, micro):
        sec = {
            'position_endstop': end,
            'position_min': min(0.0, end - 1.0),
            'position_max': max(max_xy, end),
            'endstop_pin': 'PA1',
            'microsteps': micro,
            'rotation_distance': 40,
            'homing_speed': speed,
            'homing_retract_dist': retract,
        }
        if second_speed is not None:
            sec['second_homing_speed'] = second_speed
        return sec

    cfg = {
        'printer': {'kinematics': kinematics},
        'stepper_x': rail(end_x, micro_x),
        'stepper_y': rail(end_y, micro_y),
    }
    if extra:
        cfg.update(extra)
    return cfg


# --- 1. Unified active_bed_mesh rule across Current, Envelope, Demo, Repeatability, and busy-restore ---


@pytest.mark.parametrize('tool', ['current', 'envelope', 'demo', 'repeatability'])
def test_idle_bed_mesh_empty_matrix_does_not_block_xy_tools(monkeypatch, tool):
    require(LATEST)
    extra = '[bed_mesh]\n[bed_mesh saved]\n'
    if tool == 'repeatability':
        from test_repeatability_front import PLAN, machine
        mk = machine(monkeypatch, printer_cfg(extra=extra))
        assert mk.front.status({'bed_mesh': None})['bed_mesh']['mesh_matrix'] == [[]]
        assert main(PLAN) == 0
        return
    base_cfg = printer_cfg(extra=extra)
    if tool == 'demo':
        base_cfg = base_cfg.replace(*TUNED).replace(
            '[tmc2209 stepper_y]\n', TUNED[1].replace('stepper_x', 'stepper_y'))
        monkeypatch.setattr(demo, 'known_speed', lambda _axis: 60)
    front = klipper_front.Front(LATEST, base_cfg)
    assert front.status({'bed_mesh': None})['bed_mesh']['mesh_matrix'] == [[]]
    if tool == 'demo':
        assert run_tool(front, demo.showcase_together, ['demo', '--rounds', '1', '--repeats', '1']) == 0
    else:
        handler = current.current_tune if tool == 'current' else envelope.envelope
        assert run_tool(front, handler, [tool, '--motor', 'a', '--yes']) == 0
    assert_clean(front)


@pytest.mark.parametrize('tool', ['current', 'envelope', 'demo', 'repeatability'])
def test_unnamed_active_zero_mesh_matrix_blocks_xy_tools_before_motion(monkeypatch, tool):
    require(LATEST)
    extra = '[bed_mesh]\n'
    if tool == 'repeatability':
        from test_repeatability_front import PLAN, machine
        mk = machine(monkeypatch, printer_cfg(extra=extra))
        mk.front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
        with pytest.raises(SystemExit, match='Active bed mesh'):
            main(PLAN)
        assert not mk.front.homings and not mk.front.moves
        return
    base_cfg = printer_cfg(extra=extra)
    if tool == 'demo':
        base_cfg = base_cfg.replace(*TUNED).replace(
            '[tmc2209 stepper_y]\n', TUNED[1].replace('stepper_x', 'stepper_y'))
        monkeypatch.setattr(demo, 'known_speed', lambda _axis: 60)
    front = klipper_front.Front(LATEST, base_cfg)
    front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
    with pytest.raises(SystemExit, match='Active bed mesh'):
        if tool == 'demo':
            run_tool(front, demo.showcase_together, ['demo', '--rounds', '1', '--repeats', '1'])
        else:
            handler = current.current_tune if tool == 'current' else envelope.envelope
            run_tool(front, handler, [tool, '--motor', 'a', '--yes'])
    assert not front.homings and not front.head_moves and not front.moves


@pytest.mark.parametrize('mode', ['current', 'collect'])
def test_unnamed_active_bed_mesh_marks_print_takeover_in_busy_restore(monkeypatch, mode):
    require(LATEST)
    cfg = (printer_cfg(extra='[bed_mesh]\n') if mode == 'current'
           else awd_cfg('meijjaa') + '\n[bed_mesh]\nmesh_min: 20, 20\nmesh_max: 280, 190\n')
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    assert front.run(AT_RUNTIME) is None
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    boundary = []

    if mode == 'current':
        real_out = Klippy.gcode_output

        def hook_out(kl, script):
            ans = real_out(kl, script)
            if 'M400\nGET_POSITION' in script and not boundary:
                state['state'] = 'printing'
                front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
                boundary.append(len(front.scripts))
            return ans

        monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
        cmd = ['current', 'MOTOR=A', 'YES=1']
    else:
        real_gcode = Klippy.gcode

        def hook_gcode(kl, script):
            ans = real_gcode(kl, script)
            if not boundary and len(front.head_moves) >= 2 and script.startswith('G1 X') and 'M400' in script:
                state['state'] = 'printing'
                front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
                boundary.append(len(front.scripts))
            return ans

        monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
        cmd = ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
               'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0']

    with pytest.raises(SystemExit) as exc:
        main(cmd)
    assert exc.value.code != 0 and len(boundary) == 1
    writes_after = [
        line.strip() for s in front.scripts[boundary[0]:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ', 'SET_TMC_FIELD '))
    ]
    assert writes_after == []
    assert any('bed_mesh (unnamed)' in line for line in front.console)


def test_rail_run_clears_unnamed_active_bed_mesh_without_profile_reload(monkeypatch, capsys):
    require(LATEST)
    cfg = awd_cfg('meijjaa') + '\n[bed_mesh]\nmesh_min: 20, 20\nmesh_max: 280, 190\n'
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
    assert main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
                 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0']) == 0
    out = capsys.readouterr().out
    assert 'bed mesh unnamed is no saved profile: cleared for the run' in out
    assert any('BED_MESH_CLEAR' in s for s in front.scripts)
    assert not any('BED_MESH_PROFILE' in s for s in front.scripts)
    assert front.status({'bed_mesh': None})['bed_mesh']['mesh_matrix'] == [[]]


# --- 2. 25 ms speed-dependent overshoot window, min/max directionality, asymmetric CoreXY, high-S parsing ---


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_issue_248_can_overshoot_values_pass_at_second_homing_speed_20(tool):
    require(LATEST)
    cfg = printer_cfg().replace(
        '[stepper_x]\n',
        '[stepper_x]\nhoming_speed: 80\nsecond_homing_speed: 20\nhoming_retract_dist: 5\n',
    )
    front = klipper_front.Front(LATEST, cfg)
    seq = iter([0.0875, 0.125, 0.0875, 0.125] * 20)
    front.homing_overshoot['x'] = lambda _head: next(seq)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    assert run_tool(front, handler, [tool, '--motor', 'a', '--yes']) == 0
    assert_clean(front)


def test_slow_default_homing_has_no_constant_half_mm_overshoot_floor():
    # Default homing_speed=5 -> second_homing_speed=2.5 mm/s -> 25 ms = 0.0625 mm (+ 1 step + 0.001 = 0.076 mm).
    ok_reports = iter([['mcu: stepper_x:-4 stepper_y:-4', 'toolhead: X:-0.050000 Y:0.000000']])
    kl_ok = SimpleNamespace(gcode_output=lambda _s: next(ok_reports))
    ref_ok = current.Referee(kl_ok, _homing_settings(speed=5.0, second_speed=None, retract=5.0),
                             {'max_accel': 1000})
    assert ref_ok._read(ref_ok.home, homed=True) == ([0, 0], (-0.05, 0.0))

    too_far = iter([['mcu: stepper_x:-10 stepper_y:-10', 'toolhead: X:-0.125000 Y:0.000000']])
    kl_bad = SimpleNamespace(gcode_output=lambda _s: next(too_far))
    ref_bad = current.Referee(kl_bad, _homing_settings(speed=5.0, second_speed=None, retract=5.0),
                              {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref_bad._read(ref_bad.home, homed=True)


def test_zero_retract_uses_first_homing_speed_and_caps_overshoot_at_two_mm():
    reports = iter([['mcu: stepper_x:-10 stepper_y:-10', 'toolhead: X:-0.125000 Y:0.000000']])
    kl = SimpleNamespace(gcode_output=lambda _s: next(reports))
    ref = current.Referee(kl, _homing_settings(speed=20.0, second_speed=2.5, retract=0.0),
                          {'max_accel': 1000})
    assert ref._read(ref.home, homed=True) == ([0, 0], (-0.125, 0.0))

    capped = iter([['mcu: stepper_x:-200 stepper_y:-200', 'toolhead: X:-2.500000 Y:0.000000']])
    kl_cap = SimpleNamespace(gcode_output=lambda _s: next(capped))
    ref_cap = current.Referee(kl_cap, _homing_settings(speed=200.0, second_speed=200.0, retract=5.0),
                              {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref_cap._read(ref_cap.home, homed=True)


@pytest.mark.parametrize('end_x, end_y', [(0.0, 0.0), (250.0, 250.0), (0.0, 250.0)])
def test_overshoot_allows_both_axes_into_endstops_and_rejects_reverse_bed_direction(end_x, end_y):
    require(LATEST)
    base = printer_cfg()
    assert 'position_endstop: 0\nposition_max: 250' in base
    parts = base.split('position_endstop: 0\nposition_max: 250')
    assert len(parts) == 3
    cfg = (parts[0]
           + ('position_endstop: %g\nposition_min: -2\nposition_max: 252\n'
              'homing_speed: 80\nsecond_homing_speed: 20' % end_x)
           + parts[1]
           + ('position_endstop: %g\nposition_min: -2\nposition_max: 252\n'
              'homing_speed: 80\nsecond_homing_speed: 20' % end_y)
           + parts[2])
    front = klipper_front.Front(LATEST, cfg)
    front.homing_overshoot = {'x': 0.125, 'y': 0.0875}
    kl = front.connect()
    try:
        ref = current.Referee(kl, kl.settings(), current.live_limits(kl))
        ref.home_start()
        ref.calibrate()
        assert ref.slipped() == pytest.approx(0.0)
    finally:
        kl.close()

    # Reverse offset (into the bed instead of into the endstop) must fail immediately.
    sign_x = 1.0 if end_x > 125.0 else -1.0
    bad_x = end_x - sign_x * 0.025
    bad_belt_a = round(((bad_x - end_x) + 0.0) * 80)
    bad_report = ['mcu: stepper_x:%d stepper_y:%d' % (bad_belt_a, bad_belt_a),
                  'toolhead: X:%.6f Y:%.6f' % (bad_x, end_y)]
    ref_rev = current.Referee(SimpleNamespace(gcode_output=lambda _s: bad_report),
                              _homing_settings(end_x=end_x, end_y=end_y, max_xy=250.0),
                              {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref_rev._read(ref_rev.home, homed=True)


def test_asymmetric_corexy_step_densities_normalize_before_rounding_without_widening_symmetric():
    # Sa = 80 (16 microsteps), Sb = 160 (32 microsteps): over_a = -7 (-0.0875), over_b = -15 (-0.09375)
    # gives ΔX = -0.090625, ΔY = +0.003125 (small reverse shift on Y).
    asym = _homing_settings('corexy', micro_x=16, micro_y=32)
    rep = ['mcu: stepper_x:93 stepper_y:185', 'toolhead: X:-0.090625 Y:0.003125']
    ref_asym = current.Referee(SimpleNamespace(gcode_output=lambda _s: rep), asym, {'max_accel': 1000})
    counts, got = ref_asym._read(ref_asym.home, homed=True)
    assert counts == [100, 200] and got == (-0.090625, 0.003125)
    ref_asym.start = counts
    rep2 = ['mcu: stepper_x:90 stepper_y:181', 'toolhead: X:-0.121875 Y:-0.003125']
    ref_asym2 = current.Referee(SimpleNamespace(gcode_output=lambda _s: rep2), asym, {'max_accel': 1000})
    ref_asym2.start = counts
    counts2, _ = ref_asym2._read(ref_asym2.home, homed=True)
    assert counts2 == [100, 200] and ref_asym2._delta(counts2) == (0.0, 0.0)

    # Equal-step CoreXY (Sa = Sb = 80) keeps reverse tolerance at 0.001 mm and rejects ΔY = +0.003125.
    sym = _homing_settings('corexy', micro_x=16, micro_y=16)
    ref_sym = current.Referee(SimpleNamespace(gcode_output=lambda _s: rep), sym, {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref_sym._read(ref_sym.home, homed=True)


@pytest.mark.parametrize('bad_mcu, bad_toolhead', [
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:-0.000781 Y:0.000000'),           # -0.5 step at S=640
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:-0.003906 Y:0.000000'),           # -2.5 steps at S=640
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:0.000000 Y:0.1abc'),              # trailing chars on Y
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:0.0abc Y:0.000000'),              # trailing chars on X
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:0.000000 Y:0.000000 X:0.000000'), # duplicate valid X
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:0.000000 Y:0.000000 Y:'),         # duplicate empty Y
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:0.000000 X:bad Y:0.000000'),      # duplicate invalid X
    ('mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:nan Y:0.000000'),                 # non-finite X
    ('mcu: stepper_x:0 stepper_y:0 stepper_x:garbage', 'toolhead: X:0.000000 Y:0.000000'),
    ('mcu: stepper_x:0 stepper_y:0 stepper_y:', 'toolhead: X:0.000000 Y:0.000000'),
])
def test_high_step_density_rejects_half_step_ambiguity_and_malformed_coordinates(bad_mcu, bad_toolhead):
    high_s = _homing_settings('corexy', micro_x=128, micro_y=128)   # S = 640 steps/mm
    # Valid -3 microsteps (-3 / 640 = -0.0046875 -> %.6f prints -0.004688) passes:
    ok_rep = ['mcu: stepper_x:-3 stepper_y:-3', 'toolhead: X:-0.004688 Y:0.000000 Z:10.000000']
    ref_ok = current.Referee(SimpleNamespace(gcode_output=lambda _s: ok_rep), high_s, {'max_accel': 1000})
    assert ref_ok._read(ref_ok.home, homed=True) == ([0, 0], (-0.004688, 0.0))

    bad_rep = [bad_mcu, bad_toolhead]
    ref_bad = current.Referee(SimpleNamespace(gcode_output=lambda _s: bad_rep), high_s, {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref_bad._read(ref_bad.home, homed=True)


def test_asymmetric_corexy_simultaneous_dual_axis_overshoot_fractional_reanchor_is_refused():
    require(LATEST)
    cfg = printer_cfg().replace(
        'enable_pin: !P20\nmicrosteps: 16',
        'enable_pin: !P20\nmicrosteps: 16\nposition_min: -1\nhoming_speed: 80\nsecond_homing_speed: 20',
    ).replace(
        'enable_pin: !P21\nmicrosteps: 16',
        'enable_pin: !P21\nmicrosteps: 32\nposition_min: -1\nhoming_speed: 80\nsecond_homing_speed: 20',
    )
    front = klipper_front.Front(LATEST, cfg)
    kl = front.connect()
    try:
        ref = current.Referee(kl, kl.settings(), current.live_limits(kl))
        assert ref.steps == [80.0, 160.0]
        assert ref.final_speeds == [20.0, 20.0]
        # G28 Y overshoots (-7, +15) -> Y=-0.090625; G28 X re-anchors at fractional step Y=-0.090625
        # and overshoots (-7, -15) -> X=-0.090625, Y=-0.087500 -> fractional raw_steps (-14.25, -0.5).
        front.homing_overshoot = {'y': (-7, 15), 'x': (-7, -15)}
        with pytest.raises(collect.GantryUnhomed, match='GET_POSITION did not confirm'):
            ref.home_start()
        # Positive control at the exact same 80/160 step density and 20 mm/s homing speed:
        # symmetric motor overshoot y=(-7, +14) gives integer step anchor Y=-0.087500 and succeeds.
        front.homing_overshoot = {'y': (-7, 14), 'x': (-7, -15)}
        ref_ctrl = current.Referee(kl, kl.settings(), current.live_limits(kl))
        assert ref_ctrl.steps == [80.0, 160.0] and ref_ctrl.final_speeds == [20.0, 20.0]
        ref_ctrl.home_start()
        ref_ctrl.calibrate()
        assert ref_ctrl.slipped() == pytest.approx(0.0)
    finally:
        kl.close()


def test_probe_point_retains_strict_one_micron_tolerance_despite_fast_homing_window():
    reports = iter([
        ['mcu: stepper_x:-7 stepper_y:-7', 'toolhead: X:-0.087500 Y:0.000000'],
        ['mcu: stepper_x:720 stepper_y:240', 'toolhead: X:6.005000 Y:3.000000'],
    ])
    kl = SimpleNamespace(gcode=lambda _s: None, gcode_output=lambda _s: next(reports))
    ref = current.Referee(kl, _homing_settings(speed=80.0, second_speed=20.0), {'max_accel': 1000})
    with pytest.raises(SystemExit, match='GET_POSITION'):
        ref.calibrate()


def test_real_point_three_mm_slip_and_signed_32bit_wrap_are_detected_on_top_of_overshoot():
    # 1. Real 0.30 mm slip on X alongside varying overshoot (-0.0875 -> -0.125 mm) on live front:
    require(LATEST)
    cfg = printer_cfg().replace(
        '[stepper_x]\n',
        '[stepper_x]\nhoming_speed: 80\nsecond_homing_speed: 20\n',
    )
    front = klipper_front.Front(LATEST, cfg)
    overs = iter([0.0875, 0.125, 0.100, 0.125])
    front.homing_overshoot['x'] = lambda _head: next(overs)
    kl = front.connect()
    try:
        ref = current.Referee(kl, kl.settings(), current.live_limits(kl))
        ref.home_start()
        ref.calibrate()
        kl.gcode('G1 X125 Y125 F3000\nM400')
        front.toolhead.get_kinematics().head[0] += 0.30
        assert ref.slipped() == pytest.approx(0.30, abs=1e-4)
    finally:
        kl.close()

    # 2. Signed 32-bit wrap combined with overshoot:
    # start trigger = 2**31 - 15 (with -7 overshoot on both CoreXY motors -> mcu A = 2**31 - 22, B = -7)
    # end trigger = -2**31 + 25 (+40 steps = +0.5 mm belt A move, with -10 overshoot -> A = -2**31 + 15, B = -10)
    wrap_reports = iter([
        ['mcu: stepper_x:%d stepper_y:-7' % (2**31 - 22), 'toolhead: X:-0.087500 Y:0.000000'],
        ['mcu: stepper_x:%d stepper_y:-10' % (-2**31 + 15), 'toolhead: X:-0.125000 Y:0.000000'],
    ])
    kl_wrap = SimpleNamespace(gcode_output=lambda _s: next(wrap_reports))
    ref_wrap = current.Referee(kl_wrap, _homing_settings(), {'max_accel': 1000})
    ref_wrap.start, _ = ref_wrap._read(ref_wrap.home, homed=True)
    end_counts, _ = ref_wrap._read(ref_wrap.home, homed=True)
    # ΔA = +40 steps (+0.5 mm), ΔB = 0 steps -> CoreXY ΔX = +0.25 mm, ΔY = +0.25 mm
    assert ref_wrap._delta(end_counts) == pytest.approx((0.25, 0.25))


# --- 3. [endstop_phase] guard on XY steppers vs Z / bare section ---


@pytest.mark.parametrize('section, blocked', [
    ('endstop_phase stepper_x', True),
    ('endstop_phase stepper_y', True),
    ('endstop_phase stepper_x1', True),
    ('endstop_phase', False),
    ('endstop_phase stepper_z', False),
])
def test_endstop_phase_on_xy_rails_is_refused_before_motion_while_z_is_allowed(section, blocked):
    extra = {section: {}}
    if section == 'endstop_phase stepper_x1':
        extra['stepper_x1'] = {'microsteps': 16, 'rotation_distance': 40}
    settings = _homing_settings(extra=extra)
    if blocked:
        with pytest.raises(SystemExit, match=r'Cannot verify repeatable X/Y homing with \[%s\]' % section):
            current.Referee(None, settings, {'max_accel': 1000})
    else:
        ref = current.Referee(None, settings, {'max_accel': 1000})
        assert ref.home == [0.0, 0.0]


# --- 4. G28 Y -> G28 X order, Y repeatability > 0.1 mm stop, failure without retry G28 ---


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_y_then_x_homing_eliminates_y_dependent_x_drift_and_keeps_closing_g28_xy(tool):
    require(LATEST)
    cfg = printer_cfg().replace(
        '[stepper_x]\n',
        '[stepper_x]\nhoming_speed: 80\nsecond_homing_speed: 20\n',
    )
    front = klipper_front.Front(LATEST, cfg)
    # 0.002 * Y = +0.25 mm shift at Y=125 vs +0.006 mm at Y=3 (would fail 0.1 mm under G28 X Y)
    front.endstop_trigger_offset['x'] = lambda head: 0.002 * head[1]
    front.homing_overshoot['x'] = 0.0875
    handler = current.current_tune if tool == 'current' else envelope.envelope
    assert run_tool(front, handler, [tool, '--motor', 'a', '--yes']) == 0
    axes_seq = [h['axes'] for h in front.homings]
    # Every measurement homing is a ('y', 'x') pair; only the final closing rehome_unless_hot is 'xy'.
    assert axes_seq[-1] == 'xy'
    measurement_axes = axes_seq[:-1]
    assert len(measurement_axes) >= 6 and len(measurement_axes) % 2 == 0
    assert all(measurement_axes[i:i + 2] == ['y', 'x'] for i in range(0, len(measurement_axes), 2))
    assert_clean(front)


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_y_endstop_scatter_above_point_one_mm_still_stops_calibration(tool):
    require(LATEST)
    front = klipper_front.Front(LATEST, printer_cfg())
    y_offsets = iter([0.0, 0.15])
    front.endstop_trigger_offset['y'] = lambda _head: next(y_offsets, 0.15)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    with pytest.raises(SystemExit, match=r'did not repeat within 0\.1 mm'):
        run_tool(front, handler, [tool, '--motor', 'a', '--yes'])


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('when, which_axis, exc_cls', [
    ('initial', 'y', KlippyError),
    ('initial', 'x', TimeoutError),
    ('slipped', 'y', KlippyError),
    ('slipped', 'x', TimeoutError),
])
def test_failed_or_timed_out_y_or_x_home_never_retries_g28_in_restore(
        monkeypatch, tool, when, which_axis, exc_cls):
    require(LATEST)
    front = klipper_front.Front(LATEST, printer_cfg())
    assert front.run('G91\nM204 S2400') is None
    orig_g28 = front.gcode.register_command('G28', None)
    g28_calls = []
    failed_at = []
    pending_timeout = []

    def hooked_g28(gcmd):
        params = gcmd.get_command_parameters()
        axes = ''.join(a for a in 'XYZ' if a in params).lower() or 'xyz'
        g28_calls.append(axes)
        target_call = (1 if which_axis == 'y' else 2) if when == 'initial' else (3 if which_axis == 'y' else 4)
        if len(g28_calls) == target_call:
            failed_at.append(len(g28_calls))
            if exc_cls is TimeoutError:
                pending_timeout.append(which_axis)
                return orig_g28(gcmd)
            raise gcmd.error('Endstop %s still triggered after retract' % which_axis)
        return orig_g28(gcmd)

    real_gcode = Klippy.gcode

    def client_gcode(kl, script):
        ans = real_gcode(kl, script)
        if pending_timeout:
            ax = pending_timeout.pop()
            raise TimeoutError('CAN trsync timeout on G28 ' + ax.upper())
        return ans

    front.gcode.register_command('G28', hooked_g28)
    monkeypatch.setattr(Klippy, 'gcode', client_gcode)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    with pytest.raises(collect.GantryUnhomed, match='X/Y homing failed'):
        run_tool(front, handler, [tool, '--motor', 'a', '--yes'])
    # Exactly the failing G28 call was the last G28 ever sent — restore sent ZERO retry G28s!
    assert failed_at == [len(g28_calls)]
    assert not front.status({'gcode_move': ['absolute_coordinates']})['gcode_move']['absolute_coordinates']
    assert front.status({'toolhead': ['max_accel']})['toolhead']['max_accel'] == 2400


# --- 5. MotionSession 0.01 mm precision after GET_POSITION & unconfirmed-position busy protection ---


@pytest.mark.parametrize('moved_mm', [0.0, 0.02])
def test_motion_session_keeps_ten_micron_precision_at_confirmed_overshoot_position(
        monkeypatch, moved_mm):
    require(LATEST)
    cfg = printer_cfg().replace(
        '[stepper_x]\n',
        '[stepper_x]\nposition_min: -1\nhoming_speed: 80\nsecond_homing_speed: 20\n',
    )
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    front.homing_overshoot['x'] = 0.125  # confirmed haltpos X = -0.125, Y = 0.0
    assert front.run(AT_RUNTIME) is None
    prior = limits_in_force(front)
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_out = Klippy.gcode_output
    boundary = []

    def hook_out(kl, script):
        ans = real_out(kl, script)
        if script == 'M400\nGET_POSITION' and not boundary:
            state['state'] = 'printing'
            if moved_mm:
                assert front.run('G90\nG1 X%.3f Y0.000 F600\nM400' % (-0.125 + moved_mm)) is None
            boundary.append(len(front.console))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    with pytest.raises(SystemExit) as exc:
        main(['current', 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    console_after = '\n'.join(front.console[boundary[0]:])
    if moved_mm == 0.0:
        assert limits_in_force(front) == prior
        assert 'toolhead position' not in console_after
    else:
        assert 'print already set toolhead position' in console_after
        assert limits_in_force(front)['minimum_cruise_ratio'] == 0.0


@pytest.mark.parametrize('window', ['initial_home_timeout', 'in_flight_rung_timeout'])
def test_print_takeover_with_unconfirmed_position_never_overwrites_settings(monkeypatch, window):
    require(LATEST)
    mk = _connect_cli(monkeypatch, LATEST, printer_cfg())
    front = mk.front
    assert front.run(AT_RUNTIME) is None
    chip_x = front.chips['tmc2209 stepper_x']
    initial_irun = chip_x.field('irun')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_gcode = Klippy.gcode
    boundary = []

    def hook_gcode(kl, script):
        if window == 'initial_home_timeout' and 'G28 Y\nG28 X\nG90' in script and not boundary:
            real_gcode(kl, script)
            state['state'] = 'printing'
            boundary.append((len(front.scripts), len(front.console)))
            raise TimeoutError('lost reply during initial G28')
        if (window == 'in_flight_rung_timeout' and script.count('G1 X') == 2
                and chip_x.field('irun') < initial_irun and not boundary):
            state['state'] = 'printing'
            boundary.append((len(front.scripts), len(front.console), chip_x.field('irun')))
            raise TimeoutError('lost reply during G1 stroke')
        return real_gcode(kl, script)

    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    with pytest.raises(SystemExit) as exc:
        main(['current', 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0][:2]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_CURRENT ', 'SET_TMC_FIELD ', 'G28'))
    ]
    assert writes_after == []
    console_after = '\n'.join(front.console[c_idx:])
    assert 'toolhead position unconfirmed' in console_after
    assert 'print already set toolhead position' not in console_after
    if window == 'in_flight_rung_timeout':
        assert chip_x.field('irun') == boundary[0][2]
        assert 'run_current on stepper_x' in console_after


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('phase', ['after_initial_home', 'before_calibrate_read', 'after_slipped_home'])
def test_post_g28_print_move_within_overshoot_band_blocks_busy_restore(monkeypatch, tool, phase):
    require(LATEST)
    cfg = printer_cfg().replace(
        '[stepper_x]\n',
        '[stepper_x]\nposition_min: -1\nhoming_speed: 80\nsecond_homing_speed: 20\n',
    )
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    front.homing_overshoot['x'] = 0.125
    assert front.run(AT_RUNTIME) is None
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_out = Klippy.gcode_output
    boundary = []

    def hook_out(kl, script):
        if phase == 'before_calibrate_read' and script == 'M400\nGET_POSITION' and not boundary:
            state['state'] = 'printing'
            assert front.run('G90\nG1 X-0.100 Y0.000 F600\nM400') is None
            boundary.append((len(front.scripts), len(front.console)))
            return real_out(kl, script)
        ans = real_out(kl, script)
        if not boundary:
            hit = ((phase == 'after_initial_home' and 'G28 Y\nG28 X\nG90\nM400\nGET_POSITION' in script)
                   or (phase == 'after_slipped_home' and 'G28 Y\nG28 X\nM400\nGET_POSITION' in script))
            if hit:
                state['state'] = 'printing'
                assert front.run('G90\nG1 X-0.100 Y0.000 F600\nM400') is None
                boundary.append((len(front.scripts), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    with pytest.raises(SystemExit) as exc:
        main([tool, 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_CURRENT ', 'SET_TMC_FIELD ', 'G28'))
    ]
    assert writes_after == []
    pos = front.status({'gcode_move': ['gcode_position', 'absolute_coordinates']})['gcode_move']
    assert pos['gcode_position'][:2] == pytest.approx([-0.100, 0.0], abs=1e-6)
    assert pos['absolute_coordinates'] is True
    assert 'print already set toolhead position' in '\n'.join(front.console[c_idx:])


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('takeover', ['named_mesh', 'unnamed_mesh', 'xy_move'])
def test_mid_busy_restore_takeover_stops_remaining_writes_in_current_and_envelope(
        monkeypatch, tool, takeover):
    require(LATEST)
    cfg = printer_cfg(extra='[bed_mesh]\n[bed_mesh saved]\n').replace(
        'uart_pin: P30', 'uart_pin: P30\nstealthchop_threshold: 999999')
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    assert front.run(AT_RUNTIME) is None
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_out = Klippy.gcode_output
    real_gcode = Klippy.gcode
    busy_started = []
    boundary = []

    def hook_out(kl, script):
        ans = real_out(kl, script)
        if script == 'M400\nGET_POSITION' and not busy_started:
            state['state'] = 'printing'
            busy_started.append(True)
        return ans

    def hook_gcode(kl, script):
        ans = real_gcode(kl, script)
        first_restore = (script.startswith('SET_TMC_FIELD ') if tool == 'envelope'
                         else script == 'G91')
        if busy_started and not boundary and first_restore:
            if takeover == 'named_mesh':
                assert front.run('BED_MESH_PROFILE LOAD=saved') is None
            elif takeover == 'unnamed_mesh':
                front.printer.objects['bed_mesh'].mesh_matrix = [[0.0]]
            else:
                assert front.run('G90\nG1 X0.050 Y0.000 F600\nM400') is None
            boundary.append((len(front.scripts), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    with pytest.raises(SystemExit) as exc:
        main([tool, 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_CURRENT ', 'SET_TMC_FIELD ', 'G28'))
    ]
    assert writes_after == []
    assert limits_in_force(front)['speed_factor'] == pytest.approx(1.0)
    assert 'print already set' in '\n'.join(front.console[c_idx:])


@pytest.mark.parametrize('takeover', [
    'status_only_reloads_default',
    'named_mesh_after_first_drive',
    'unnamed_mesh_after_first_drive',
    'xy_move_after_first_drive',
])
def test_mid_busy_restore_takeover_stops_remaining_writes_in_awd_collect(monkeypatch, takeover):
    from test_rail import MESH

    require(LATEST)
    cfg = awd_cfg('meijjaa') + MESH + '\n[bed_mesh saved]\nversion: 1\n'
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    assert front.run('BED_MESH_PROFILE LOAD=default\n' + AT_RUNTIME) is None
    prior = limits_in_force(front)
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    orig_toff = chip_x.field('toff')
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_gcode = Klippy.gcode
    busy_started = []
    boundary = []

    def hook_gcode(kl, script):
        ans = real_gcode(kl, script)
        if not busy_started and len(front.head_moves) >= 2 and script.startswith('G1 X') and 'M400' in script:
            state['state'] = 'printing'
            busy_started.append(chip_x1.field('toff'))
        elif (takeover != 'status_only_reloads_default' and busy_started and not boundary
              and 'SET_TMC_FIELD STEPPER=stepper_x ' in script):
            if takeover == 'named_mesh_after_first_drive':
                assert front.run('BED_MESH_PROFILE LOAD=saved') is None
            elif takeover == 'unnamed_mesh_after_first_drive':
                mesh.mesh_matrix = [[0.0]]
            else:
                cx, cy = front.status({'gcode_move': ['gcode_position']})['gcode_move']['gcode_position'][:2]
                assert front.run('G90\nG1 X%.3f Y%.3f F600\nM400' % (cx + 0.05, cy)) is None
            boundary.append((len(front.scripts), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    assert exc.value.code != 0 and len(busy_started) == 1
    if takeover == 'status_only_reloads_default':
        assert mesh.loaded == 'default'
        assert chip_x.field('toff') == orig_toff and chip_x1.field('toff') == orig_toff
        assert limits_in_force(front) == prior
        return

    assert len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_FIELD ', 'BED_MESH_', 'G28'))
    ]
    assert writes_after == []
    assert chip_x1.field('toff') == busy_started[0] != orig_toff
    console_after = '\n'.join(front.console[c_idx:])
    assert 'print already set' in console_after
    assert 'DUMP_TMC on stepper_x1' in console_after


@pytest.mark.parametrize('bad_mesh', [
    None,
    {},
    {'profile_name': None, 'mesh_matrix': [[]]},
    {'profile_name': '', 'mesh_matrix': []},
    {'profile_name': '', 'mesh_matrix': [0.1, 0.2]},
    {'profile_name': '', 'mesh_matrix': [[float('nan')]]},
])
def test_missing_or_malformed_bed_mesh_status_refuses_motion_and_blocks_busy_overwrite(
        monkeypatch, bad_mesh):
    assert current.bed_mesh_state(bad_mesh) is None
    kl_stub = SimpleNamespace(request=lambda _m, _p: {'status': {'bed_mesh': bad_mesh}})
    with pytest.raises(SystemExit, match=r'Cannot confirm \[bed_mesh\] status'):
        current.check_xy_path(kl_stub, {'bed_mesh': {}}, {'xy_offset': (0.0, 0.0)})

    require(LATEST)
    mk = _connect_cli(monkeypatch, LATEST, awd_cfg('meijjaa') + '\n[bed_mesh]\nmesh_min: 20,20\nmesh_max: 280,190\n')
    front = mk.front
    if bad_mesh is None:
        front.printer.objects.pop('bed_mesh', None)
    else:
        front.printer.objects['bed_mesh'] = SimpleNamespace(get_status=lambda _t: bad_mesh)
    with pytest.raises(SystemExit, match=r'Cannot confirm \[bed_mesh\] status'):
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    assert not front.homings and not front.head_moves
    assert not any(front.status({'stepper_enable': None})['stepper_enable']['steppers'].values())

    # Busy restore also treats malformed bed_mesh status as unconfirmed and sends zero writes:
    mk_busy = _connect_cli(monkeypatch, LATEST, printer_cfg(extra='[bed_mesh]\n'))
    front_b = mk_busy.front
    assert front_b.run(AT_RUNTIME) is None
    state = {'state': 'standby'}
    front_b.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk_busy, 'is_printing', lambda: state['state'] == 'printing')
    real_out = Klippy.gcode_output
    boundary = []

    def hook_out(kl, script):
        ans = real_out(kl, script)
        if script == 'M400\nGET_POSITION' and not boundary:
            state['state'] = 'printing'
            if bad_mesh is None:
                front_b.printer.objects.pop('bed_mesh', None)
            else:
                front_b.printer.objects['bed_mesh'] = SimpleNamespace(get_status=lambda _t: bad_mesh)
            boundary.append((len(front_b.scripts), len(front_b.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    with pytest.raises(SystemExit) as exc:
        main(['current', 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front_b.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ', 'G28'))
    ]
    assert writes_after == []
    assert 'bed_mesh status unconfirmed' in '\n'.join(front_b.console[c_idx:])


@pytest.mark.parametrize('bad_pos', [
    None,
    [0.0],
    [float('nan'), 0.0, 0.0, 0.0],
    [0.0, float('inf'), 0.0, 0.0],
    [True, 0.0, 0.0, 0.0],
])
def test_non_finite_or_malformed_gcode_position_is_treated_as_unconfirmed(bad_pos):
    assert current.extract_gcode_xy({'gcode_move': {'gcode_position': bad_pos}}) is None
    assert current.extract_gcode_xy({'gcode_move': None}) is None


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_print_starting_during_output_subscribe_prevents_g28_in_current_and_envelope(
        monkeypatch, tool):
    require(LATEST)
    mk = _connect_cli(monkeypatch, LATEST, printer_cfg())
    front = mk.front
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_req = Klippy.request
    subscribed = []

    def hook_req(kl, method, params=None, *args, **kwargs):
        ans = real_req(kl, method, params, *args, **kwargs)
        if method == 'gcode/subscribe_output' and not subscribed:
            state['state'] = 'printing'
            subscribed.append(True)
        return ans

    monkeypatch.setattr(Klippy, 'request', hook_req)
    with pytest.raises(SystemExit) as exc:
        main([tool, 'MOTOR=A', 'YES=1'])
    assert exc.value.code != 0 and subscribed == [True]
    assert front.homings == []


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('phase', ['initial', 'slipped'])
def test_missing_toolhead_line_in_combined_g28_output_raises_gantry_unhomed_without_retry_g28(
        monkeypatch, tool, phase):
    require(LATEST)
    front = klipper_front.Front(LATEST, printer_cfg())
    real_out = Klippy.gcode_output
    dropped = []

    def hook_out(kl, script):
        lines = real_out(kl, script)
        hit = ((phase == 'initial' and 'G28 Y\nG28 X\nG90\nM400\nGET_POSITION' in script)
               or (phase == 'slipped' and 'G28 Y\nG28 X\nM400\nGET_POSITION' in script))
        if hit and not dropped:
            dropped.append(len(front.homings))
            return [line for line in lines if 'toolhead:' not in line]
        return lines

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    with pytest.raises(collect.GantryUnhomed, match='GET_POSITION did not confirm'):
        run_tool(front, handler, [tool, '--motor', 'a', '--yes'])
    assert dropped == [len(front.homings)]
    axes_seq = [h['axes'] for h in front.homings]
    assert 'xy' not in axes_seq


@pytest.mark.parametrize('mode', ['current', 'collect'])
@pytest.mark.parametrize('exc_cls', [TimeoutError, KlippyError])
@pytest.mark.parametrize('takeover', ['named_mesh', 'unnamed_mesh', 'xy_move'])
def test_mid_busy_restore_lost_reply_or_error_never_continues_overwriting_after_takeover(
        monkeypatch, mode, exc_cls, takeover):
    from test_rail import MESH

    require(LATEST)
    cfg = (printer_cfg(extra='[bed_mesh]\n[bed_mesh saved]\n') if mode == 'current'
           else awd_cfg('meijjaa') + MESH + '\n[bed_mesh saved]\nversion: 1\n')
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    if mode == 'collect':
        assert front.run('BED_MESH_PROFILE LOAD=default') is None
    assert front.run(AT_RUNTIME) is None
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_out = Klippy.gcode_output
    real_gcode = Klippy.gcode
    busy_started = []
    boundary = []

    if mode == 'current':
        def hook_out(kl, script):
            ans = real_out(kl, script)
            if script == 'M400\nGET_POSITION' and not busy_started:
                state['state'] = 'printing'
                busy_started.append(True)
            return ans

        monkeypatch.setattr(Klippy, 'gcode_output', hook_out)

    def hook_gcode(kl, script):
        if (mode == 'collect' and not busy_started and len(front.head_moves) >= 2
                and script.startswith('G1 X') and 'M400' in script):
            ans = real_gcode(kl, script)
            state['state'] = 'printing'
            busy_started.append(front.chips['tmc5160 stepper_x1'].field('toff'))
            return ans
        first_write = (script == 'G91' if mode == 'current'
                       else 'SET_TMC_FIELD STEPPER=stepper_x ' in script)
        if busy_started and not boundary and first_write:
            real_gcode(kl, script)
            if takeover == 'named_mesh':
                assert front.run('BED_MESH_PROFILE LOAD=saved') is None
            elif takeover == 'unnamed_mesh':
                mesh.mesh_matrix = [[0.0]]
            else:
                cx, cy = front.status({'gcode_move': ['gcode_position']})['gcode_move']['gcode_position'][:2]
                assert front.run('G90\nG1 X%.3f Y%.3f F600\nM400' % (cx + 0.05, cy)) is None
            boundary.append((len(front.scripts), len(front.console)))
            raise exc_cls('simulated lost reply after restore write')
        return real_gcode(kl, script)

    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    cmd = (['current', 'MOTOR=A', 'YES=1'] if mode == 'current'
           else ['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
                 'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    with pytest.raises(SystemExit) as exc:
        main(cmd)
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_CURRENT ', 'SET_TMC_FIELD ',
                                    'BED_MESH_', 'G28'))
    ]
    assert writes_after == []
    if mode == 'current':
        assert limits_in_force(front)['minimum_cruise_ratio'] == 0.0
        assert limits_in_force(front)['speed_factor'] == pytest.approx(1.0)
    else:
        assert front.chips['tmc5160 stepper_x1'].field('toff') == busy_started[0]
        assert 'DUMP_TMC on stepper_x1' in '\n'.join(front.console[c_idx:])
    assert 'print already set' in '\n'.join(front.console[c_idx:])


@pytest.mark.parametrize('takeover', ['named_mesh', 'unnamed_mesh', 'xy_move'])
def test_mesh_or_xy_takeover_after_first_dump_tmc_prevents_overwriting_first_drive_in_collect(
        monkeypatch, takeover):
    from test_rail import MESH

    require(LATEST)
    cfg = awd_cfg('meijjaa') + MESH + '\n[bed_mesh saved]\nversion: 1\n'
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    assert front.run('BED_MESH_PROFILE LOAD=default\n' + AT_RUNTIME) is None
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_gcode = Klippy.gcode
    busy_started = []
    boundary = []

    def hook_gcode(kl, script):
        ans = real_gcode(kl, script)
        if not busy_started and len(front.head_moves) >= 2 and script.startswith('G1 X') and 'M400' in script:
            state['state'] = 'printing'
            busy_started.append((chip_x.field('toff'), chip_x1.field('toff')))
        elif (busy_started and not boundary
              and 'DUMP_TMC STEPPER=stepper_x REGISTER=CHOPCONF' in script):
            if takeover == 'named_mesh':
                assert front.run('BED_MESH_PROFILE LOAD=saved') is None
            elif takeover == 'unnamed_mesh':
                mesh.mesh_matrix = [[0.0]]
            else:
                cx, cy = front.status({'gcode_move': ['gcode_position']})['gcode_move']['gcode_position'][:2]
                assert front.run('G90\nG1 X%.3f Y%.3f F600\nM400' % (cx + 0.05, cy)) is None
            boundary.append((len(front.scripts), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    assert exc.value.code != 0 and len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_FIELD ', 'BED_MESH_', 'G28'))
    ]
    assert writes_after == []
    assert (chip_x.field('toff'), chip_x1.field('toff')) == busy_started[0]
    console_after = '\n'.join(front.console[c_idx:])
    assert 'print already set' in console_after
    assert 'stepper_x, stepper_x1' in console_after


@pytest.mark.parametrize('takeover', ['status_only_control', 'named_mesh', 'unnamed_mesh', 'xy_move'])
def test_stealthchop_mode_write_after_chopconf_restore_stops_on_mid_driver_takeover(
        monkeypatch, takeover):
    from test_rail import MESH

    require(LATEST)
    cfg = (awd_cfg('meijjaa') + MESH + '\n[bed_mesh saved]\nversion: 1\n').replace(
        '[tmc5160 stepper_x]\n',
        '[tmc5160 stepper_x]\nstealthchop_threshold: 999999\n',
    ).replace(
        '[tmc5160 stepper_x1]\n',
        '[tmc5160 stepper_x1]\nstealthchop_threshold: 999999\n',
    )
    mk = _connect_cli(monkeypatch, LATEST, cfg)
    front = mk.front
    mesh = front.printer.objects['bed_mesh']
    assert front.run('BED_MESH_PROFILE LOAD=default\n' + AT_RUNTIME) is None
    prior = limits_in_force(front)
    chip_x = front.chips['tmc5160 stepper_x']
    chip_x1 = front.chips['tmc5160 stepper_x1']
    orig_toff = chip_x.field('toff')
    assert chip_x.field('en_pwm_mode') == 1 and chip_x1.field('en_pwm_mode') == 1
    state = {'state': 'standby'}
    front.printer.objects['print_stats'] = SimpleNamespace(get_status=lambda _t: state.copy())
    monkeypatch.setattr(mk, 'is_printing', lambda: state['state'] == 'printing')
    real_gcode = Klippy.gcode
    busy_started = []
    boundary = []

    def hook_gcode(kl, script):
        ans = real_gcode(kl, script)
        if not busy_started and len(front.head_moves) >= 2 and script.startswith('G1 X') and 'M400' in script:
            state['state'] = 'printing'
            busy_started.append(True)
        elif (takeover != 'status_only_control' and busy_started and not boundary
              and 'SET_TMC_FIELD STEPPER=stepper_x ' in script
              and 'FIELD=en_pwm_mode' not in script):
            if takeover == 'named_mesh':
                assert front.run('BED_MESH_PROFILE LOAD=saved') is None
            elif takeover == 'unnamed_mesh':
                mesh.mesh_matrix = [[0.0]]
            else:
                cx, cy = front.status({'gcode_move': ['gcode_position']})['gcode_move']['gcode_position'][:2]
                assert front.run('G90\nG1 X%.3f Y%.3f F600\nM400' % (cx + 0.05, cy)) is None
            boundary.append((len(front.scripts), len(front.console)))
        return ans

    monkeypatch.setattr(Klippy, 'gcode', hook_gcode)
    with pytest.raises(SystemExit) as exc:
        main(['collect', 'MOTOR=A', 'RAW=0', 'SPEED=60', 'TBL=1:1', 'TOFF=5:5',
              'HSTRT=4:4', 'HEND=3:3', 'ITERATIONS=1', 'VALIDATE=0'])
    assert exc.value.code != 0 and busy_started == [True]
    if takeover == 'status_only_control':
        assert chip_x.field('toff') == orig_toff and chip_x1.field('toff') == orig_toff
        assert chip_x.field('en_pwm_mode') == 1 and chip_x1.field('en_pwm_mode') == 1
        assert mesh.loaded == 'default' and limits_in_force(front) == prior
        return

    assert len(boundary) == 1
    s_idx, c_idx = boundary[0]
    writes_after = [
        line.strip() for s in front.scripts[s_idx:] for line in s.splitlines()
        if line.strip().startswith(('M204 ', 'M220 ', 'G91', 'SET_VELOCITY_LIMIT ',
                                    'SET_INPUT_SHAPER ', 'SET_TMC_FIELD ', 'BED_MESH_', 'G28'))
    ]
    assert writes_after == []
    assert chip_x.field('en_pwm_mode') == 0 and chip_x1.field('en_pwm_mode') == 0
    console_after = '\n'.join(front.console[c_idx:])
    assert 'print already set' in console_after
    assert 'stepper_x, stepper_x1' in console_after


@pytest.mark.parametrize('tool', ['current', 'envelope'])
@pytest.mark.parametrize('exc_cls', [TimeoutError, KlippyError])
def test_calibrate_get_position_transport_error_raises_gantry_unhomed_without_retry_g28(
        monkeypatch, tool, exc_cls):
    require(LATEST)
    front = klipper_front.Front(LATEST, printer_cfg())
    real_out = Klippy.gcode_output
    failed_at = []

    def hook_out(kl, script):
        if script == 'M400\nGET_POSITION' and not failed_at:
            failed_at.append(len(front.homings))
            raise exc_cls('lost GET_POSITION snapshot at calibrate start')
        return real_out(kl, script)

    monkeypatch.setattr(Klippy, 'gcode_output', hook_out)
    handler = current.current_tune if tool == 'current' else envelope.envelope
    with pytest.raises(collect.GantryUnhomed, match='lost GET_POSITION snapshot'):
        run_tool(front, handler, [tool, '--motor', 'a', '--yes'])
    assert failed_at == [len(front.homings)]
    assert [h['axes'] for h in front.homings] == ['y', 'x']
