"""Estimate the current that holds a free-air stress pattern, using repeat XY homing."""
from __future__ import annotations

import math
import os
import re
import sys

from . import review
from .collect import (GantryUnhomed, LCD_WIDTH, RunStopped, Screen, ThermalGuard, confirmed,
                      coupled_xy, detect_hardware, full_steps_per_mm,
                      home_xy, motor_label, refuse_blind_z_hop, refuse_if_printing,
                      refuse_multi_motor, run_restore, xy_driver_sections)
from .dataset import save_json
from .klippy import Klippy, KlippyError, find_socket

BELT_SPEEDS = (100, 150, 200)
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/current.json')
STROKES_PER_SPEED = 3
SLIP_HEAD_MM = 0.3         # residual head offset on either axis


def stress_vector(kinematics: str, motor: str) -> 'tuple[float, float]':
    """Head direction that loads ONLY the given motor: on coupled-XY kinematics a
    pure X move splits the load between both motors, so the single-motor stress is
    the X=Y (motor A) / X=-Y (motor B) diagonal; on Cartesian each motor owns its axis."""
    if coupled_xy(kinematics):
        return (1.0, 1.0) if motor == 'x' else (1.0, -1.0)
    return (1.0, 0.0) if motor == 'x' else (0.0, 1.0)


def bisect_threshold(holds, lo: float, hi: float, resolution: float) -> float:
    """Smallest verified holding current: hi is known to hold, lo known to slip."""
    while hi - lo > resolution:
        mid = round((lo + hi) / 2, 3)
        # 0.301 - 0.300 can exceed 0.001 even though no milliamps remain between them.
        if not lo < mid < hi:
            break
        if holds(mid):
            hi = mid
        else:
            lo = mid
    return hi


class Referee:
    """Compare step counts at the same two physical endstops after each stress test.

    Klipper's MCU_stepper.set_position preserves get_mcu_position() across coordinate
    resets. note_homing_end reads the MCU counter back. At identical XY coordinates,
    extra steps to reach the switches measure net position loss, including homing error.
    Skips that cancel within the pattern remain invisible.
    """

    def __init__(self, kl: Klippy, settings: dict, limits: dict, currents: 'dict | None' = None):
        self.kl = kl
        self.currents = currents
        self.accel = limits['max_accel']
        for name in ('homing_override', 'gcode_macro g28', 'ratos_homing', 'dual_carriage'):
            if name in settings:
                raise SystemExit('Cannot verify repeatable X/Y homing with [%s]. Nothing moved.' % name)
        if (settings.get('beacon') or {}).get('home_xy_position') is not None:
            raise SystemExit('Cannot verify repeatable X/Y homing with Beacon homing. Nothing moved.')
        kinematics = settings['printer']['kinematics']
        self.coupled = coupled_xy(kinematics)
        if not self.coupled and kinematics not in ('cartesian', 'limited_cartesian'):
            raise SystemExit('Cannot verify X/Y position on %s. Nothing moved.' % kinematics)
        self.home, self.steps, self.probe = [], [], []
        for axis in 'xy':
            rail = settings['stepper_' + axis]
            pin = rail.get('endstop_pin')
            if not pin or 'virtual_endstop' in pin.lower():
                raise SystemExit('Both X and Y need physical endstops. Cannot use sensorless '
                                 'homing on %s. Nothing moved.' % axis.upper())
            end = float(rail['position_endstop'])
            low, high = float(rail.get('position_min', 0)), float(rail['position_max'])
            # Move a short distance into the travel, exciting both belts on CoreXY.
            distance = 6. if axis == 'x' else 3.
            toward_max = rail.get('homing_positive_dir')
            if toward_max is None:
                toward_max = end > (low + high) / 2
            target = end - distance if toward_max else end + distance
            if not low <= target <= high:
                raise SystemExit('Too little travel for the X/Y homing check. Nothing moved.')
            self.home.append(end)
            self.probe.append(target)
            self.steps.append(full_steps_per_mm(rail) * int(rail['microsteps']))
        self.start = None

    def _read(self, expected):
        report = '\n'.join(self.kl.gcode_output('M400\nGET_POSITION'))
        counters = re.findall(r'(?m)^(?:// )?mcu: (.*)$', report)
        position = re.findall(r'(?m)^(?:// )?toolhead: X:([-\d.]+) Y:([-\d.]+)', report)
        try:
            if len(counters) != 1 or len(position) != 1 or any(
                    abs(float(got) - want) > 0.001 for got, want in zip(position[0], expected)):
                raise ValueError
            values = []
            for axis in 'xy':
                value, = re.findall(r'\bstepper_%s:(-?\d+)(?=\s|$)' % axis, counters[0])
                values.append(int(value))
            return values
        except ValueError:
            raise SystemExit('GET_POSITION did not confirm X/Y coordinates and step counts. '
                             'Check homing before retrying.')

    def _delta(self, end):
        # MCU position is a signed 32-bit counter. The shortest wrapped delta
        # between two homes is unambiguous over the travel of one stress test.
        x, y = [((b - a + 2**31) % 2**32 - 2**31) / steps
                for a, b, steps in zip(self.start, end, self.steps)]
        return ((x + y) / 2, (x - y) / 2) if self.coupled else (x, y)

    def calibrate(self):
        if self.currents:
            check_currents(self.kl, self.currents)
        self.start = self._read(self.home)
        self.kl.gcode('G90\nG1 X%.3f Y%.3f F600\nM400' % tuple(self.probe))
        dx, dy = self._delta(self._read(self.probe))
        if any(abs(actual - (target - end)) > 0.05 for actual, target, end in
               zip((dx, dy), self.probe, self.home)):
            raise SystemExit('X/Y step counters failed the known-distance check. Check GET_POSITION.')
        if abs(self.slipped()) > 0.1:
            raise SystemExit('X/Y homing did not repeat within 0.1 mm. Check both endstops.')

    def slipped(self) -> float:
        """Re-home both axes directly. Do not approach the switches with a G1 after a slip."""
        if self.currents:
            check_currents(self.kl, self.currents)
        try:
            home_xy(self.kl, 'M204 S%s\nG28 X Y' % self.accel)
        except (KlippyError, TimeoutError, OSError) as failure:
            raise GantryUnhomed('X/Y homing failed (%s). Check both axes before retrying.' % failure)
        if self.currents:
            check_currents(self.kl, self.currents)
        end = self._read(self.home)
        delta = self._delta(end)
        self.start = end
        return -max(delta, key=abs)


AXIS_LIMIT_LIFTED = 1000000


def stroke_peak(span: float, vec: 'tuple[float, float]', accel: float) -> float:
    """The belt speed a stress stroke reaches: standstill to standstill over 2*span along
    vec, braking as hard as it accelerates (free_strokes)."""
    factor = math.hypot(*vec)                   # belt speed per unit of head feed
    return math.sqrt(2 * span * factor * accel) * factor


def stroke_accel(speed: float, span: float, vec: 'tuple[float, float]') -> int:
    """The accel, in hundreds, a stress stroke needs to reach this belt speed."""
    return int(math.ceil(speed ** 2 / (2 * span * math.hypot(*vec) ** 3) / 100.0)) * 100


def velocity_caps(kinematics: str, vec: 'tuple[float, float]', max_velocity: float,
                  limits: 'dict | None' = None) -> 'dict[str, tuple[float, float]]':
    """{option: (its value, the belt speed it lets a stroke along vec run)}. max_velocity
    caps the head and a belt runs |vec| times the head speed, except on Kalico's
    limited_corexy, where it caps the belt itself; limited_cartesian caps each axis too
    (max_x_velocity, max_y_velocity: the values in force, axis_limits)."""
    factor = math.hypot(*vec)
    caps = {'max_velocity': (max_velocity, max_velocity if kinematics == 'limited_corexy'
                             else max_velocity * factor)}
    for axis, part, value in zip('xy', vec, limits['velocities'] if limits else ()):
        if part:                    # a stroke there runs along its motor's axis: its belt
            caps['max_%s_velocity' % axis] = (value, value)
    return caps


def belt_cap(caps: 'dict[str, tuple[float, float]]') -> float:
    return min(cap for _, cap in caps.values())


def velocity_needs(caps: 'dict[str, tuple[float, float]]', speed: float) -> 'list[str]':
    """The velocity limits to raise, and to what, for a stroke to reach this belt speed."""
    return ['%s to %d' % (option, math.ceil(speed * value / cap))
            for option, (value, cap) in caps.items() if cap < speed]


def belt_top(span: float, vec: 'tuple[float, float]', accel: float, cap: float) -> float:
    """The fastest belt speed a stress stroke runs: its peak, or the belt_cap."""
    return min(stroke_peak(span, vec, accel), cap)


def accel_along(kinematics: str, vec: 'tuple[float, float]', accel: float,
                limits: 'dict | None' = None) -> float:
    """The acceleration a head move along vec gets for M204 S<accel>: Kalico's limited_*
    kinematics cap it by the per-axis limits in force (axis_limits) the way their
    check_move does, scaled by M204 with scale_xy_accel."""
    if not limits:
        return accel
    (ax, ay), (x, y) = limits['accels'], vec
    length = math.hypot(x, y)
    if kinematics == 'limited_corexy':
        cap = length / max(abs(x / ax + y / ay), abs(x / ax - y / ay))
        scale = max(ax, ay)
    else:
        cap = min(ax / max(abs(x) / length, sys.float_info.epsilon),
                  ay / max(abs(y) / length, sys.float_info.epsilon))
        scale = math.hypot(ax, ay)
    return min(accel, cap * accel / scale if limits['scale'] else cap)


def config_limits(settings: dict, kinematics: str) -> 'dict | None':
    """Kalico's per-axis limits of limited_* as the config sets them, in axis_limits' shape:
    a dry run sends no G-code (SET_KINEMATICS_LIMIT reports the ones in force)."""
    if not kinematics.startswith('limited_'):
        return None
    printer = settings['printer']
    accels = [float(printer.get('max_%s_accel' % axis, printer['max_accel'])) for axis in 'xy']
    top = math.sqrt(2) * float(printer['max_velocity'])
    velocities = [float(printer.get('max_%s_velocity' % axis, top))
                  for axis in 'xy'] if kinematics == 'limited_cartesian' else []
    return {'accels': accels, 'velocities': velocities, 'scale': bool(printer.get('scale_xy_accel'))}


def planned_limits(kl, settings, kinematics, dry_run):
    if dry_run:
        if kinematics.startswith('limited_'):
            print('Preview uses the configured per-axis limits. The run checks the live limits.')
        return config_limits(settings, kinematics)
    return axis_limits(kl, kinematics)


def axis_limits(kl: Klippy, kinematics: str) -> 'dict | None':
    """The per-axis limits Kalico's limited_* kinematics hold now, set at runtime or not:
    SET_KINEMATICS_LIMIT without parameters reports them. None on other kinematics."""
    if not kinematics.startswith('limited_'):
        return None
    report = '\n'.join(kl.gcode_output('SET_KINEMATICS_LIMIT'))

    def values(name):
        found = re.search(r'max_%s: [(\[]([^)\]]*)' % name, report)
        return [float(value) for value in found.group(1).split(',')] if found else None
    accels, velocities = values('accels'), values('velocities')
    if (not accels or len(accels) < 2 or (kinematics == 'limited_cartesian') != bool(velocities)
            or (velocities and len(velocities) < 2)):
        raise SystemExit('SET_KINEMATICS_LIMIT did not report the %s limits (%r). '
                         'Check the X/Y limits before moving.' % (kinematics, report))
    return {'accels': accels[:2], 'velocities': (velocities or [])[:2],
            'scale': 'limits scale with' in report}


def accel_caps(limits: dict, lifted: str = '') -> str:
    """SET_KINEMATICS_LIMIT with the per-axis accel limits in force, those of the axes in
    `lifted` out of the way. SCALE=0 while lifted: with scale_xy_accel the other axis's
    limit would shrink against the lifted one."""
    return 'SET_KINEMATICS_LIMIT SCALE=%d %s' % (0 if lifted else limits['scale'], ' '.join(
        '%s_ACCEL=%s' % (axis.upper(), AXIS_LIMIT_LIFTED if axis in lifted else repr(value))
        for axis, value in zip('xy', limits['accels'])))


def restore_axis_limits(kl: Klippy, kinematics: str, limits: 'dict | None'):
    if limits:
        kl.gcode(accel_caps(limits))
        if axis_limits(kl, kinematics) != limits:
            raise GantryUnhomed('Check SET_KINEMATICS_LIMIT before homing. '
                                'Kalico did not restore the X/Y limits.')


def lift_axis_limits(kl: Klippy, kinematics: str, limits: 'dict | None', motor: str):
    """Kalico's limited_* kinematics cap each axis's acceleration whatever M204 asks: a
    stroke would run below its rung, and a rung never run would 'hold'. Lifted for this
    motor's strokes: on limited_corexy both axes (the strokes run diagonals), on
    limited_cartesian its own. The velocity limits stay in force."""
    if limits:
        kl.gcode(accel_caps(limits, 'xy' if coupled_xy(kinematics) else motor))


def live_limits(kl: Klippy) -> dict:
    """What the next moves obey, set at runtime or not: the toolhead's max_velocity,
    max_accel (M204) and minimum_cruise_ratio, gcode_move's speed_factor (M220, 1.0 at
    100%)."""
    status = kl.request('objects/query', {'objects': {
        'toolhead': ['max_velocity', 'max_accel', 'minimum_cruise_ratio'],
        'gcode_move': ['speed_factor', 'homing_origin', 'absolute_coordinates']}})['status']
    move = status['gcode_move']
    return dict(status['toolhead'], speed_factor=move['speed_factor'],
                absolute_coordinates=move.get('absolute_coordinates', True),
                xy_offset=move.get('homing_origin', (0., 0.))[:2])


def motion_restores(kl: Klippy, limits: dict) -> list:
    """Register the way back before the first G28 and G90, even on a Stop."""
    steps = [lambda: kl.gcode('M204 S%s' % limits['max_accel'])]
    if not limits['absolute_coordinates']:
        steps.append(lambda: kl.gcode('G91'))
    return steps


def expected_current(driver: str, section: dict, amps: 'float | None' = None) -> float:
    """Klipper reports the quantized current, except on the TMC2660. Rounding
    run_current to two decimals can accept the adjacent IRUN setting instead."""
    configured = float(section['run_current'])
    if amps is None:
        amps = configured
    if driver == '2660':
        return amps

    def quantized(full_scale):
        levels = min(32, max(1, int(amps * 32 / full_scale + .5)))
        return full_scale * levels / 32

    if driver in ('2130', '2208', '2209'):
        # Klipper's TMC2130CurrentHelper uses the lower VREF while it fits.
        resistance = (float(section.get('sense_resistor', .110)) + .020) * math.sqrt(2)
        low = .18 / resistance
        if amps <= low:
            return quantized(low)
        return min(low, quantized(.32 / resistance), key=lambda value: abs(amps - value))

    if driver == '5160':
        full_scale = .325 / (float(section.get('sense_resistor', .075)) * math.sqrt(2))
    elif driver == '2240':
        rref = float(section.get('rref', 12000))
        ranges = [k / rref / math.sqrt(2) for k in (11750, 24000, 36000, 36000)]
        # The range stays fixed when SET_TMC_CURRENT lowers the current.
        full_scale = (ranges[int(section['current_range'])] if 'current_range' in section
                      else next(value for value in ranges if value >= configured))
    else:
        raise SystemExit('Cannot verify run_current for TMC%s.' % driver)

    # Kalico exposes home_current, rounds GLOBALSCALER down and supports a fixed CS.
    cs = section.get('driver_cs')
    levels = int(cs) + 1 if cs is not None else 32
    scaler = amps * 256 * 32 / (full_scale * levels)
    kalico = 'home_current' in section
    rounded = int(scaler) if kalico else int(scaler + .5)
    if kalico and rounded < 32 and (driver == '2240' or cs is not None):
        raise SystemExit('TMC%s cannot set %.6g A in this range. Raise MIN_CURRENT and retry.'
                         % (driver, amps))
    scaled = full_scale * min(256, max(32, rounded)) / 256
    return quantized(scaled) if cs is None else scaled * levels / 32


def expected_currents(settings: dict, motors: str = 'xy', amps: 'float | None' = None) -> dict:
    steppers = tuple('stepper_' + axis for axis in motors)
    expected = {}
    for name in xy_driver_sections(settings):
        driver, stepper = name.split()
        if stepper.startswith(steppers):
            expected[name] = expected_current(driver[3:], settings[name], amps)
    return expected


def check_reported_currents(kl: Klippy, expected: dict):
    objects = {name: ['run_current'] for name in expected}
    try:
        status = kl.request('objects/query', {'objects': objects})['status']
    except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
        raise RunStopped('Cannot read run_current (%s). Check Klipper before retrying.'
                         % failure) from failure
    for name, value in expected.items():
        data = status.get(name) if isinstance(status, dict) else None
        live = data.get('run_current') if isinstance(data, dict) else None
        if type(live) not in (int, float) or not math.isclose(value, live):
            reported = '%s A' % live if live is not None else 'unavailable'
            raise RunStopped('Cannot confirm run_current on %s. Klipper reports %s, expected '
                             '%.6g A. Check temporary overrides and restore the configured '
                             'current before retrying.' % (name, reported, value))


def check_currents(kl: Klippy, expected: dict):
    # A failed check also rules out the final G28, even if a later query works.
    try:
        check_reported_currents(kl, expected)
    except RunStopped as failure:
        raise GantryUnhomed(str(failure)) from failure


def check_xy_path(kl: Klippy, settings: dict, limits: dict):
    """These strokes use absolute head coordinates. Leave offsets and meshes untouched."""
    if any(limits['xy_offset']):
        raise SystemExit('Clear the X/Y G-code offset before running. Nothing moved.')
    if 'bed_mesh' in settings:
        mesh = kl.request('objects/query', {'objects': {
            'bed_mesh': ['profile_name', 'mesh_matrix']}})['status']['bed_mesh']
        if mesh.get('profile_name') or mesh.get('mesh_matrix'):
            raise SystemExit('Active bed mesh. Save it if needed, clear it and retry. Nothing moved.')


def shaper_freqs(kl: Klippy) -> 'dict[str, str]':
    """The X/Y input shaper frequencies in force: SET_INPUT_SHAPER without parameters
    reports them ('shaper_type_x:mzv shaper_freq_x:40.000 ...'), no status object does."""
    return dict(re.findall(r'shaper_freq_([xy]):(\S+)', '\n'.join(kl.gcode_output('SET_INPUT_SHAPER'))))


def free_strokes(kl: Klippy, settings: dict, limits: dict, restores: list):
    """Let the strokes run as planned, each change's way back registered before the change
    (a Stop may land on any command):
    - minimum_cruise_ratio 0: Klipper brakes short moves early (0.5 by default), a 50 mm
      stroke at 3000 mm/s2 peaked at 274 mm/s and a 300 mm/s rung 'held' at that;
    - M220 S100: a speed factor left from a print scales every stroke;
    - no input shaping: it smooths what the motors get below the planned move, a
      stroke's peak and its accel alike (unshaped is the harder load)."""
    restores.append(lambda: kl.gcode('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=%s'
                                     % limits['minimum_cruise_ratio']))
    kl.gcode('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=0')
    if limits['speed_factor'] != 1:
        restores.append(lambda: kl.gcode('M220 S%s' % (limits['speed_factor'] * 100)))
        kl.gcode('M220 S100')
    if 'input_shaper' in settings:
        freqs = shaper_freqs(kl)
        if any(float(freq) for freq in freqs.values()):
            restores.append(lambda: kl.gcode('SET_INPUT_SHAPER ' + ' '.join(
                'SHAPER_FREQ_%s=%s' % (axis.upper(), freq) for axis, freq in sorted(freqs.items()))))
            kl.gcode('SET_INPUT_SHAPER ' + ' '.join(
                'SHAPER_FREQ_%s=0' % axis.upper() for axis in sorted(freqs)))


def start_strokes(kl, board, motor, vec, span, accel, per_axis):
    # The approach can move the heavy bed even when testing only X. Finish
    # it under the printer's limits before applying the stress acceleration.
    cx, cy = board.center
    kl.gcode('G90\nG1 X%.1f Y%.1f F6000\nM400' % (cx - span * vec[0], cy - span * vec[1]))
    if per_axis:
        lift_axis_limits(kl, board.kinematics, per_axis, motor)
    kl.gcode('M204 S%.0f' % accel)


def run_rung(kl: Klippy, board, motor: str, current: float, configured: float,
             vec: 'tuple[float, float]', span: float, accel: float, check=lambda: None,
             expected: 'dict | None' = None, per_axis=None):
    """One rung at `current`. check() runs before every stroke pair (about a second each,
    Klipper's own polling cadence): a whole rung is 15-30 s of load, a driver that
    warns of over-temperature may shut down within seconds (#133)."""
    cx, cy = board.center
    check()
    start_strokes(kl, board, motor, vec, span, accel, per_axis)
    # %r: the exact current (the bisection's 3 decimals, the config's 0.566), not 0.57
    kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r' % (motor, current))
    if expected is not None:
        check_currents(kl, expected)
    factor = math.hypot(*vec)                   # belt speed per unit of head feed
    for belt in BELT_SPEEDS:
        feed = belt / factor * 60
        for _ in range(STROKES_PER_SPEED):
            check()
            # a stroke reverses through zero speed anyway: pausing between pairs keeps the load
            kl.gcode('G1 X%.1f Y%.1f F%.0f\nG1 X%.1f Y%.1f F%.0f\nM400'
                     % (cx + span * vec[0], cy + span * vec[1], feed,
                        cx - span * vec[0], cy - span * vec[1], feed))
    kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r' % (motor, configured))
    if per_axis:
        restore_axis_limits(kl, board.kinematics, per_axis)


def unify_recommendation(recommended: 'dict[str, float]', configured: 'dict[str, float]',
                         coupled: bool, per_motor: bool) -> 'dict[str, float]':
    """On coupled XY both motors get the MAX of the two recommendations: they share
    one kinematics, and their measured threshold gap is mechanical drag — which
    drifts with tension and wear (measured: a per-motor 0.60 A hit a speed ceiling
    its twin at 0.95 A did not). NEVER above each motor's own configured
    run_current though: the config is the motor's rating boundary, and the A/B
    motors are not guaranteed to be the same part. Cartesian axes keep per-motor
    values (the X and Y motors often ARE different parts)."""
    if per_motor or not coupled or len(recommended) < 2:
        return recommended
    top = max(recommended.values())
    return {m: min(top, configured[m]) for m in recommended}


def amps_text(amps: float) -> str:
    """A coupled motor can inherit a three-decimal current limit. Never round it up."""
    fixed = '%.2f' % amps
    return fixed if float(fixed) == amps else str(amps)


def run_current_tune(args) -> int:
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        return current_tune(kl, args)
    finally:
        kl.close()


def current_tune(kl: Klippy, args) -> int:
    if not args.dry_run:
        review.invalidate()
    if not math.isfinite(args.margin) or args.margin < 1:
        raise SystemExit('Use MARGIN=1 or higher to cover the measured threshold. Nothing moved.')
    if not math.isfinite(args.resolution) or args.resolution < 0.001:
        raise SystemExit('Use RESOLUTION=0.001 or higher. Nothing moved.')
    motors = ['x', 'y'] if args.axis == 'xy' else [args.axis]
    settings = kl.settings()
    refuse_multi_motor(settings, ''.join(motors))
    hw = {m: detect_hardware(kl, m, accel=False) for m in motors}
    board = hw[motors[0]]
    configured = {m: float(settings['tmc%s stepper_%s' % (hw[m].driver.name, m)]['run_current'])
                  for m in motors}
    if not 0 < args.min_current <= min(configured.values()):
        raise SystemExit('Use MIN_CURRENT above zero and no higher than the lowest run_current '
                         'of the selected motors (%g A). Nothing moved.' % min(configured.values()))
    span = min(25.0, board.axis_span / 8)
    limits = live_limits(kl)
    per_axis = planned_limits(kl, settings, board.kinematics, args.dry_run)
    accels = {}
    for m in motors:
        vec = stress_vector(board.kinematics, m)
        top = BELT_SPEEDS[-1]
        caps = velocity_caps(board.kinematics, vec, limits['max_velocity'], per_axis)
        if belt_cap(caps) < top:
            # the action first: the display shows its first characters (failure_display)
            raise SystemExit('raise %s or more: now %s, it caps motor %s at %.0f of the %d mm/s '
                             'the pattern needs. Nothing was moved'
                             % (' and '.join(velocity_needs(caps, top)),
                                ', '.join('%g' % value for value, cap in caps.values() if cap < top),
                                motor_label(m), belt_cap(caps), top))
        # the printer's own load by default: what its per-axis limits give this stroke on
        # Kalico's limited_* kinematics; an ACCEL given runs as asked (lift_axis_limits)
        accels[m] = args.accel or accel_along(board.kinematics, vec, board.max_accel, per_axis)
        if stroke_peak(span, vec, accels[m]) < top:
            raise SystemExit('raise ACCEL to %d or more: at %.0f a stroke of motor %s peaks at %.0f '
                             'of the %d mm/s the pattern needs. Nothing was moved'
                             % (stroke_accel(top, span, vec), accels[m], motor_label(m),
                                stroke_peak(span, vec, accels[m]), top))

    expected = expected_currents(settings)  # G28 X Y uses both axes even for MOTOR=A
    ref = Referee(kl, settings, limits, expected)
    print('Current tuning on motor(s) %s: free-air pattern (single-motor load, belts %s mm/s, '
          '±%.0f mm), endstop referee, margin %.1fx over the measured skip threshold'
          % ('+'.join(motor_label(m) for m in motors), '/'.join(map(str, BELT_SPEEDS)), span,
             args.margin))
    print('MARGIN multiplies the measured current threshold; this test does not measure '
          'torque reserve against nozzle contact or motion above its belt speeds. '
          'After saving and re-tuning, verify with representative prints. '
          'If steps are lost, restore the previous working run_current and re-tune.')
    for m in motors:
        capped = (' (what the per-axis limits give it of max_accel %g)' % board.max_accel
                  if not args.accel and accels[m] < board.max_accel else '')
        print('  motor %s: configured run_current %.2f A, strokes at %.0f mm/s2%s'
              % (motor_label(m), configured[m], accels[m], capped))
    if not args.dry_run and not confirmed(args):
        return 1
    check_xy_path(kl, settings, limits)
    if args.dry_run:
        return 0

    refuse_if_printing(kl)
    expected_currents(settings, args.axis, args.min_current)  # check the floor before homing
    screen = Screen(kl, board.display)
    guard = ThermalGuard(kl, settings)
    recommended, thresholds = {}, {}
    refuse_blind_z_hop(kl, settings)
    guard.preflight()
    check_currents(kl, expected)
    restores = motion_restores(kl, limits)
    try:
        home_xy(kl, 'G28 X Y\nG90')
        free_strokes(kl, settings, limits, restores)
        if per_axis:
            restores.append(lambda: restore_axis_limits(kl, board.kinematics, per_axis))
        for m in motors:
            label = motor_label(m)
            guard.check()
            ref.calibrate()
            vec = stress_vector(board.kinematics, m)
            rungs = []

            def holds(current, m=m, vec=vec, ref=ref, label=label):
                screen.update('Chopper current %s @ %.2fA' % (label, current), force=True,
                              short='%s test %.2fA' % (label, current))
                run_rung(kl, board, m, current, configured[m], vec, span, accels[m], guard.check,
                         expected | expected_currents(settings, m, current), per_axis)
                guard.check()
                slip = ref.slipped()
                held = slip is not None and abs(slip) < SLIP_HEAD_MM
                rungs.append((current, held))
                print('  motor %s @ %.2f A: %s'
                      % (label, current, 'holds' if held
                         else 'SLIP %s' % ('out of range' if slip is None else '%+.2f mm' % slip)))
                return held

            print('\n=== Motor %s ===' % label)
            if not holds(configured[m]):
                raise SystemExit('motor %s skips at its CONFIGURED current on the free-air '
                                 'pattern — fix that before tuning current' % label)
            if holds(args.min_current):
                threshold = args.min_current
                print('  holds even at the search floor %.2f A' % threshold)
            else:
                threshold = bisect_threshold(holds, args.min_current, configured[m],
                                             args.resolution)
            thresholds[m] = threshold
            recommended[m] = min(configured[m], round(threshold * args.margin, 2))
            print('  skip threshold ~%s A -> recommended run_current %s A (%.1fx margin)'
                  % (amps_text(threshold), amps_text(recommended[m]), args.margin))
            screen.update('Chopper: %s current %.2fA' % (label, recommended[m]), force=True,
                          short='%s run %.2fA' % (label, recommended[m]))
    finally:
        run_restore(
            *[lambda m=m: kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r'
                                   % (m, configured[m])) for m in motors],
            lambda: check_currents(kl, expected), *restores, home=kl)

    unified = unify_recommendation(recommended, configured, coupled_xy(board.kinematics),
                                   args.per_motor)
    if unified != recommended:
        print('\nCoupled-XY drive: both motors get the max of the recommendations '
              '(%s A, capped by each motor\'s configured current) — shared '
              'kinematics, and the threshold gap is mechanical drag that drifts. '
              'PER_MOTOR=1 keeps the measured split.' % amps_text(max(unified.values())))
        recommended = unified
    changed = [m for m in motors if recommended[m] != configured[m]]
    if any(not 0 < thresholds[m] <= recommended[m] < configured[m] for m in changed):
        raise SystemExit('Check MARGIN and MIN_CURRENT. The rounded current must cover the measured '
                         'threshold. Nothing saved.')
    result = {motor_label(m): {'threshold': thresholds[m], 'recommended': recommended[m],
                               'margin': args.margin} for m in motors}
    save_json(STATE, result, merge=True)
    lines = []
    for m in motors:
        change = '-> %s A' % amps_text(recommended[m]) if m in changed else 'unchanged'
        lines.append('%s run_current %s A %s (held at %s A)' %
                     (motor_label(m), configured[m], change, thresholds[m]))
    lines.append('Experimental free-air test. Skips can cancel. Verify with a print.')
    if args.save:
        print('SAVE=1 requires review. This homing check is experimental. No config was written.')
    motors_to_save = ''.join(map(motor_label, changed))
    command = review.publish_measurement('current', settings, motors_to_save, result, lines)
    tail = ' — to save: ' + command if command else ''
    short = ' '.join('%s %sA' % (motor_label(m), amps_text(recommended[m])) for m in motors)
    screen.final('Current: ' + ' · '.join(lines) + tail,
                 short if len(short) <= LCD_WIDTH else 'See current.log')
    print('\n=== Summary ===')
    for m in motors:
        print('[tmc%s stepper_%s]\nrun_current: %s' % (hw[m].driver.name, m, amps_text(recommended[m])))
    if not changed:
        print('Nothing to save: recommended current equals the configured one')
    else:
        print('To save: ' + command)
    return 0
