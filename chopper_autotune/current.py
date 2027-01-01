"""Estimate the current that holds a free-air stress pattern, using repeat XY homing."""
from __future__ import annotations

import math
import os
import re
import sys

from . import parameters, review
from .collect import (DriverTooHot, GantryUnhomed, LCD_WIDTH, PrinterBusy, RunStopped, Screen,
                      ThermalGuard, _SigtermHold, _is_stop, _log_restore, confirmed,
                      coupled_xy, detect_hardware, exit_spreadcycle, finalize_thermal_stop,
                      full_steps_per_mm, home_xy, live_stealth, motion_started, motor_label,
                      rail_twins, refuse_blind_z_hop, refuse_if_printing, refuse_multi_motor,
                      release_gantry_if_idle, run_restore, xy_driver_sections)
from .dataset import save_json
from .klippy import Klippy, KlippyDisconnected, KlippyError, find_socket

BELT_SPEEDS = (100, 150, 200)
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/current.json')
STROKES_PER_SPEED = 3
SLIP_HEAD_MM = 0.3         # residual head offset on either axis
TRSYNC_TIMEOUT_SEC = 0.025
MAX_HOMING_OVERSHOOT_MM = 2.0
HOME_XY_PAIR = 'G28 Y\nG28 X'


def stress_vector(kinematics: str, motor: str) -> 'tuple[float, float]':
    """Head direction that loads ONLY the given motor: on coupled-XY kinematics a
    pure X move splits the load between both motors, so the single-motor stress is
    the X=Y (motor A) / X=-Y (motor B) diagonal; on Cartesian each motor owns its axis."""
    if coupled_xy(kinematics):
        return (1.0, 1.0) if motor == 'x' else (1.0, -1.0)
    return (1.0, 0.0) if motor == 'x' else (0.0, 1.0)


def _is_lost_reply(exc: BaseException) -> bool:
    return (isinstance(exc, (KlippyDisconnected, TimeoutError, OSError))
            or (isinstance(exc, KlippyError) and 'timed out' in str(exc).lower()))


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
        xy_steppers = ({'stepper_x', 'stepper_y'}
                       | {twin for axis in 'xy' for twin in rail_twins(settings, axis)})
        for name in settings:
            parts = name.split()
            if len(parts) == 2 and parts[0].lower() == 'endstop_phase' and parts[1].lower() in xy_steppers:
                raise SystemExit('Cannot verify repeatable X/Y homing with [%s]. Nothing moved.' % name)
        if (settings.get('beacon') or {}).get('home_xy_position') is not None:
            raise SystemExit('Cannot verify repeatable X/Y homing with Beacon homing. Nothing moved.')
        kinematics = settings['printer']['kinematics']
        self.coupled = coupled_xy(kinematics)
        if not self.coupled and kinematics not in ('cartesian', 'limited_cartesian'):
            raise SystemExit('Cannot verify X/Y position on %s. Nothing moved.' % kinematics)
        self.home, self.steps, self.probe = [], [], []
        self.signs, self.final_speeds = [], []
        for axis in 'xy':
            rail = settings['stepper_' + axis]
            pin = rail.get('endstop_pin')
            if not pin or 'virtual_endstop' in pin.lower():
                raise SystemExit('Both X and Y need physical endstops. Cannot use sensorless '
                                 'homing on %s. Nothing moved.' % axis.upper())
            end = float(rail['position_endstop'])
            raw_min = rail.get('position_min')
            low = 0.0 if raw_min is None else float(raw_min)
            high = float(rail['position_max'])
            # Move a short distance into the travel, exciting both belts on CoreXY.
            distance = 6. if axis == 'x' else 3.
            toward_max = rail.get('homing_positive_dir')
            if toward_max is None:
                toward_max = end > (low + high) / 2
            target = end - distance if toward_max else end + distance
            if not low <= target <= high:
                raise SystemExit('Too little travel for the X/Y homing check. Nothing moved.')
            raw_speed = rail.get('homing_speed')
            homing_speed = 5.0 if raw_speed is None else float(raw_speed)
            raw_retract = rail.get('homing_retract_dist')
            retract_dist = 5.0 if raw_retract is None else float(raw_retract)
            raw_second = rail.get('second_homing_speed')
            second_speed = (homing_speed / 2.0) if raw_second is None else float(raw_second)
            self.home.append(end)
            self.probe.append(target)
            self.steps.append(full_steps_per_mm(rail) * int(rail['microsteps']))
            self.signs.append(1.0 if toward_max else -1.0)
            self.final_speeds.append(homing_speed if retract_dist == 0.0 else second_speed)
        self.start = None
        self._homed_xy: 'tuple[float, float] | None' = None

    def _parse_position(self, report: str, expected, *,
                        homed: bool = False) -> 'tuple[list[int], tuple[float, float]]':
        counters = re.findall(r'(?m)^(?:// )?mcu: (.*)$', report)
        toolheads = re.findall(r'(?m)^(?:// )?toolhead: (.*)$', report)
        try:
            if len(counters) != 1 or len(toolheads) != 1:
                raise ValueError
            coords = []
            for axis in 'XY':
                tokens = re.findall(r'(?:^|\s)%s:(\S*)' % axis, toolheads[0])
                if len(tokens) != 1 or not re.fullmatch(r'[+-]?\d+(?:\.\d+)?', tokens[0]):
                    raise ValueError
                val = float(tokens[0])
                if not math.isfinite(val):
                    raise ValueError
                coords.append(val)
            values = []
            for axis in 'xy':
                found = re.findall(r'(?:^|\s)stepper_%s:(\S*)' % axis, counters[0])
                if len(found) != 1 or not re.fullmatch(r'-?\d+', found[0]):
                    raise ValueError
                values.append(int(found[0]))
            dx, dy = coords[0] - expected[0], coords[1] - expected[1]
            if not homed:
                if abs(dx) > 0.001 or abs(dy) > 0.001:
                    raise ValueError
                return values, (coords[0], coords[1])
            cross_back = (0.25 * (1.0 / self.steps[0] + 1.0 / self.steps[1])
                          if self.coupled and self.steps[0] != self.steps[1] else 0.0)
            for idx, diff in enumerate((dx, dy)):
                into = self.signs[idx] * diff
                step_quant = (0.5 * (1.0 / self.steps[0] + 1.0 / self.steps[1])
                              if self.coupled else (1.0 / self.steps[idx]))
                max_into = (min(MAX_HOMING_OVERSHOOT_MM,
                                self.final_speeds[idx] * TRSYNC_TIMEOUT_SEC)
                            + step_quant + 0.001)
                if into > max_into or -into > cross_back + 0.001:
                    raise ValueError
            runs = (dx + dy, dx - dy) if self.coupled else (dx, dy)
            print_mm = 1e-6 if self.coupled else 0.5e-6
            adjusted = []
            for value, run, steps in zip(values, runs, self.steps):
                raw = run * steps
                nearest = round(raw)
                if abs(raw - nearest) > print_mm * steps + 1e-5:
                    raise ValueError
                adjusted.append(value - nearest)
            return adjusted, (coords[0], coords[1])
        except ValueError:
            raise GantryUnhomed('GET_POSITION did not confirm X/Y coordinates and step counts. '
                                'Check homing before retrying.')

    def _read(self, expected, *, homed: bool = False) -> 'tuple[list[int], tuple[float, float]]':
        try:
            report = '\n'.join(self.kl.gcode_output('M400\nGET_POSITION'))
        except (KlippyError, TimeoutError, OSError) as failure:
            raise GantryUnhomed('GET_POSITION did not confirm X/Y coordinates and step counts (%s). '
                                'Check homing before retrying.' % failure) from failure
        return self._parse_position(report, expected, homed=homed)

    def _delta(self, end):
        # MCU position is a signed 32-bit counter. The shortest wrapped delta
        # between two homes is unambiguous over the travel of one stress test.
        x, y = [((b - a + 2**31) % 2**32 - 2**31) / steps
                for a, b, steps in zip(self.start, end, self.steps)]
        return ((x + y) / 2, (x - y) / 2) if self.coupled else (x, y)

    def home_start(self):
        """Home Y then X and read GET_POSITION in the same G-code script so a concurrent
        print cannot move the head between G28 and the position snapshot; wrap homing
        failures in GantryUnhomed so restore never runs a second G28 after a failed home."""
        session = _session_for(self.kl)
        if session is not None:
            session.record_homed()
        try:
            lines = home_xy(self.kl, HOME_XY_PAIR + '\nG90\nM400\nGET_POSITION', output=True)
        except (KlippyError, TimeoutError, OSError) as failure:
            raise GantryUnhomed('X/Y homing failed (%s). Check both axes before retrying.'
                                % failure) from failure
        _, actual_xy = self._parse_position('\n'.join(lines), self.home, homed=True)
        self._homed_xy = actual_xy
        if session is not None:
            session.note_xy(*actual_xy)

    def calibrate(self):
        session = _session_for(self.kl)
        if self.currents:
            check_currents(self.kl, self.currents)
        start_counts, actual_xy = self._read(self.home, homed=True)
        if (self._homed_xy is not None
                and any(abs(a - b) > 0.001 for a, b in zip(actual_xy, self._homed_xy))):
            raise GantryUnhomed('GET_POSITION did not confirm X/Y coordinates and step counts. '
                                'Check homing before retrying.')
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        self.start = start_counts
        self._homed_xy = actual_xy
        if session is not None:
            session.note_xy(*actual_xy)
            session.clear_xy()
        self.kl.gcode('G90\nG1 X%.3f Y%.3f F600\nM400' % tuple(self.probe))
        if session is not None:
            session.note_xy(*self.probe)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        probe_counts, _ = self._read(self.probe)
        dx, dy = self._delta(probe_counts)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        if any(abs(actual - (target - end)) > 0.05 for actual, target, end in
               zip((dx, dy), self.probe, self.home)):
            raise SystemExit('X/Y step counters failed the known-distance check. Check GET_POSITION.')
        if abs(self.slipped()) > 0.1:
            raise SystemExit('X/Y homing did not repeat within 0.1 mm. Check both endstops.')

    def slipped(self) -> float:
        """Re-home Y then X directly and read GET_POSITION in the same G-code script."""
        session = _session_for(self.kl)
        if self.currents:
            check_currents(self.kl, self.currents)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        if session is not None:
            session.note_accel(self.accel)
            session.clear_xy()
        try:
            lines = home_xy(self.kl, 'M204 S%s\n%s\nM400\nGET_POSITION'
                            % (self.accel, HOME_XY_PAIR), output=True)
        except (KlippyError, TimeoutError, OSError) as failure:
            raise GantryUnhomed('X/Y homing failed (%s). Check both axes before retrying.'
                                % failure) from failure
        end, actual_xy = self._parse_position('\n'.join(lines), self.home, homed=True)
        self._homed_xy = actual_xy
        if session is not None:
            session.note_xy(*actual_xy)
        if self.currents:
            check_currents(self.kl, self.currents)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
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
    restore_accel = lambda: kl.gcode('M204 S%s' % limits['max_accel'])
    restore_accel._applied_key = 'max_accel'
    steps = [restore_accel]
    if not limits['absolute_coordinates']:
        restore_mode = lambda: kl.gcode('G91')
        restore_mode._applied_key = 'absolute_coordinates'
        steps.append(restore_mode)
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


def extract_gcode_xy(queried: object) -> 'tuple[float, float] | None':
    gm = queried.get('gcode_move') if isinstance(queried, dict) else None
    pos = gm.get('gcode_position') if isinstance(gm, dict) else None
    if not isinstance(pos, (list, tuple)) or len(pos) < 2:
        return None
    coords = []
    for val in pos[:2]:
        if type(val) not in (int, float) or not math.isfinite(val):
            return None
        coords.append(float(val))
    return (coords[0], coords[1])


def bed_mesh_state(mesh: object) -> 'str | None':
    """The active [bed_mesh] label ('unnamed' when calibrated without a profile name),
    '' when confirmed idle (profile_name='' and mesh_matrix=[[]]), or None when the
    status object is missing or malformed."""
    if not isinstance(mesh, dict):
        return None
    name = mesh.get('profile_name')
    if not isinstance(name, str):
        return None
    if name:
        return name
    matrix = mesh.get('mesh_matrix')
    if not isinstance(matrix, (list, tuple)) or not matrix:
        return None
    if any(not isinstance(row, (list, tuple)) for row in matrix):
        return None
    for row in matrix:
        for cell in row:
            if type(cell) not in (int, float) or not math.isfinite(cell):
                return None
    if any(len(row) > 0 for row in matrix):
        return 'unnamed'
    return ''


def active_bed_mesh(mesh: object) -> str:
    return bed_mesh_state(mesh) or ''


def check_xy_path(kl: Klippy, settings: dict, limits: dict):
    """These strokes use absolute head coordinates. Leave offsets and meshes untouched."""
    if any(limits['xy_offset']):
        raise SystemExit('Clear the X/Y G-code offset before running. Nothing moved.')
    if 'bed_mesh' in settings:
        mesh = kl.request('objects/query', {'objects': {
            'bed_mesh': ['profile_name', 'mesh_matrix']}})['status'].get('bed_mesh')
        state = bed_mesh_state(mesh)
        if state is None:
            raise SystemExit('Cannot confirm [bed_mesh] status. Check Klipper before retrying. '
                             'Nothing moved.')
        if state:
            raise SystemExit('Active bed mesh. Save it if needed, clear it and retry. Nothing moved.')


def shaper_freqs(kl: Klippy) -> 'dict[str, str]':
    """The X/Y input shaper frequencies in force: SET_INPUT_SHAPER without parameters
    reports them ('shaper_type_x:mzv shaper_freq_x:40.000 ...'), no status object does."""
    return dict(re.findall(r'shaper_freq_([xy]):(\S+)', '\n'.join(kl.gcode_output('SET_INPUT_SHAPER'))))


def untouched_limits_taken(initial_limits: dict, live_now: dict, applied: dict) -> 'list[str]':
    taken = []
    if not math.isclose(float(live_now['max_velocity']), float(initial_limits['max_velocity']),
                        rel_tol=0.0, abs_tol=1e-3):
        taken.append('max_velocity (%g)' % live_now['max_velocity'])
    if 'max_accel' not in applied and not math.isclose(
            float(live_now['max_accel']), float(initial_limits['max_accel']),
            rel_tol=0.0, abs_tol=1e-2):
        taken.append('M204 acceleration (%g)' % live_now['max_accel'])
    if 'absolute_coordinates' not in applied and (
            bool(live_now.get('absolute_coordinates', True))
            is not bool(initial_limits.get('absolute_coordinates', True))):
        taken.append('coordinate mode (%s)'
                     % ('G90' if live_now.get('absolute_coordinates', True) else 'G91'))
    if 'minimum_cruise_ratio' not in applied and not math.isclose(
            float(live_now['minimum_cruise_ratio']), float(initial_limits['minimum_cruise_ratio']),
            rel_tol=0.0, abs_tol=1e-6):
        taken.append('minimum_cruise_ratio (%g)' % live_now['minimum_cruise_ratio'])
    if 'speed_factor' not in applied and not math.isclose(
            float(live_now['speed_factor']), float(initial_limits['speed_factor']),
            rel_tol=1e-6, abs_tol=1e-6):
        taken.append('M220 speed factor (%g%%)' % (live_now['speed_factor'] * 100))
    return taken


_ACTIVE_SESSIONS: 'dict[int, MotionSession]' = {}


def _session_for(kl) -> 'MotionSession | None':
    return _ACTIVE_SESSIONS.get(id(kl))


class MotionSession:
    """Track temporary motion settings, forced driver modes, and active trial currents so
    normal and print-interrupted cleanups check live ownership before every restore write."""

    def __init__(self, kl: Klippy, settings: dict, limits: dict,
                 per_axis: 'dict | None' = None, kinematics: str = ''):
        self.kl = kl
        self.settings = settings
        self.limits = limits
        self.per_axis = per_axis
        self.kinematics = kinematics
        self.applied: dict = {}
        self.expected_xy: 'tuple[float, float] | None' = None
        self.chopper_accel = float(limits['max_accel'])
        self.lifted_axes = ''
        self.forced_drives: list = []
        self._drive_exit: dict = {}

    def bind(self):
        _ACTIVE_SESSIONS[id(self.kl)] = self

    def unbind(self):
        if _ACTIVE_SESSIONS.get(id(self.kl)) is self:
            _ACTIVE_SESSIONS.pop(id(self.kl), None)

    def clear_xy(self):
        self.expected_xy = None

    def note_xy(self, x: float, y: float):
        self.expected_xy = (round(float(x), 6), round(float(y), 6))

    def note_accel(self, accel_val: float):
        prior_accel = float(self.limits['max_accel'])
        self.chopper_accel = float(accel_val)
        if 'max_accel' in self.applied:
            self.applied['max_accel']['changed'] = not math.isclose(
                self.chopper_accel, prior_accel, rel_tol=0.0, abs_tol=1e-2)
            self.applied['max_accel']['summary'] = (
                'M204 acceleration %g (was %g)' % (self.chopper_accel, prior_accel))

    def record_homed(self):
        self.clear_xy()
        prior_abs = bool(self.limits.get('absolute_coordinates', True))
        prior_accel = float(self.limits['max_accel'])
        restore_accel = lambda: self.kl.gcode('M204 S%s' % self.limits['max_accel'])
        restore_accel._applied_key = 'max_accel'
        self.applied['max_accel'] = {
            'changed': not math.isclose(self.chopper_accel, prior_accel, rel_tol=0.0, abs_tol=1e-2),
            'summary': 'M204 acceleration %g (was %g)' % (self.chopper_accel, prior_accel),
            'check': 'M204 acceleration',
            'ours': lambda state: math.isclose(float(state['limits']['max_accel']),
                                               self.chopper_accel, rel_tol=0.0, abs_tol=1e-2),
            'prior': lambda state: math.isclose(float(state['limits']['max_accel']),
                                                prior_accel, rel_tol=0.0, abs_tol=1e-2),
            'restore': restore_accel,
            'taken': lambda state: 'M204 acceleration (%g)' % state['limits']['max_accel'],
        }
        restore_mode = None
        if not prior_abs:
            restore_mode = lambda: self.kl.gcode('G91')
            restore_mode._applied_key = 'absolute_coordinates'
        self.applied['absolute_coordinates'] = {
            'changed': not prior_abs,
            'summary': 'coordinate mode G90 (was G91)',
            'check': 'coordinate mode (G90/G91)',
            'ours': lambda state: bool(state['limits']['absolute_coordinates']) is True,
            'prior': lambda state: bool(state['limits']['absolute_coordinates']) is prior_abs,
            'restore': restore_mode,
            'taken': lambda state: 'coordinate mode (G91)',
        }

    def register_per_axis(self):
        if not self.per_axis:
            return
        restore_fn = lambda: restore_axis_limits(self.kl, self.kinematics, self.per_axis)
        restore_fn._applied_key = 'per_axis'

        def expected_caps():
            if not self.lifted_axes:
                return self.per_axis
            accels = [AXIS_LIMIT_LIFTED if a in self.lifted_axes else v
                      for a, v in zip('xy', self.per_axis['accels'])]
            return {'accels': accels, 'velocities': self.per_axis['velocities'], 'scale': False}

        self.applied['per_axis'] = {
            'changed': False,
            'summary': 'SET_KINEMATICS_LIMIT lifted',
            'check': 'SET_KINEMATICS_LIMIT',
            'ours': lambda state: state.get('per_axis') == expected_caps(),
            'prior': lambda state: state.get('per_axis') == self.per_axis,
            'restore': restore_fn,
            'taken': lambda state: 'SET_KINEMATICS_LIMIT (%s)' % state.get('per_axis'),
        }

    def note_lifted(self, axes: str):
        if not self.per_axis:
            return
        if 'per_axis' not in self.applied:
            self.register_per_axis()
        self.lifted_axes = axes
        self.applied['per_axis']['changed'] = bool(axes)
        self.applied['per_axis']['summary'] = (
            'SET_KINEMATICS_LIMIT lifted on %s' % axes.upper() if axes
            else 'SET_KINEMATICS_LIMIT')

    def enter_drive_spreadcycle(self, drive, exit_fn=None):
        if drive not in self.forced_drives:
            self.forced_drives.append(drive)
        self._drive_exit[id(drive)] = exit_fn or exit_spreadcycle

    def exit_drive_spreadcycle(self, drive):
        if drive in self.forced_drives:
            self.forced_drives.remove(drive)
        self._drive_exit.pop(id(drive), None)

    def _query_live_state(self) -> dict:
        limits = live_limits(self.kl)
        objects = {'gcode_move': ['gcode_position']}
        if 'bed_mesh' in self.settings:
            objects['bed_mesh'] = ['profile_name', 'mesh_matrix']
        queried = self.kl.request('objects/query', {'objects': objects})['status']
        gcode_xy = extract_gcode_xy(queried)
        mesh_name = bed_mesh_state(queried.get('bed_mesh')) if 'bed_mesh' in self.settings else ''
        shaper = shaper_freqs(self.kl) if 'input_shaper' in self.applied else {}
        axis_now = (axis_limits(self.kl, self.kinematics)
                    if 'per_axis' in self.applied and self.per_axis else None)
        return {'limits': limits, 'gcode_xy': gcode_xy, 'mesh': mesh_name,
                'shaper': shaper, 'per_axis': axis_now}

    def _inspect_busy_state(self, state: dict, restored_keys: 'set[str]',
                            ambiguous_keys: 'set[str]' = frozenset()) -> 'tuple[list[str], list[str]]':
        unconfirmed: 'list[str]' = []
        taken: 'list[str]' = []
        live_xy = state.get('gcode_xy')
        if self.expected_xy is None or live_xy is None:
            unconfirmed.append('toolhead position unconfirmed')
        elif any(abs(a - b) > 1e-2 for a, b in zip(live_xy, self.expected_xy)):
            taken.append('toolhead position X%.1f Y%.1f' % live_xy)
        if 'bed_mesh' in self.settings:
            if state['mesh'] is None:
                unconfirmed.append('bed_mesh status unconfirmed')
            elif state['mesh']:
                taken.append('bed_mesh (%s)' % state['mesh'])
        taken.extend(untouched_limits_taken(self.limits, state['limits'], self.applied))
        for key, item in self.applied.items():
            if item.get('restored_in_close') or key in restored_keys:
                if not item['prior'](state):
                    taken.append(item['taken'](state))
            elif key in ambiguous_keys:
                if not (item['prior'](state) or item['ours'](state)):
                    taken.append(item['taken'](state))
            elif not item['ours'](state):
                taken.append(item['taken'](state))
        return unconfirmed, taken

    def _warn_busy(self, busy: BaseException, left: 'list[str]', checks: 'list[str]',
                   note: str = '', *, raise_exc: bool = True) -> str:
        inv_warn = review.try_invalidate()
        if inv_warn:
            note = ('%s; %s' % (note, inv_warn)) if note else inv_warn
        checks_text = ', '.join(dict.fromkeys(checks)) or 'active print settings'
        left_text = ', '.join(dict.fromkeys(left)) or 'temporary tuning settings'
        detail = ' (%s)' % note if note else ''
        warning = ('check %s: print is active%s; left changed by Chopper: %s. '
                   'This run cannot be saved' % (checks_text, detail, left_text))
        if not raise_exc:
            return warning
        _log_restore(warning)
        try:
            Screen(self.kl, False).tell(warning)
        except Exception:
            pass
        cause = ' '.join(str(busy).split())
        if cause and cause not in warning:
            warning = '%s (after: %s)' % (warning, cause)
        exc_cls = PrinterBusy if isinstance(busy, PrinterBusy) else RunStopped
        raise exc_cls(warning) from busy

    def _restore_on_busy(self, busy: BaseException, *, flying, current_info=None,
                         raise_on_unconfirmed: bool = True) -> str:
        inv_warn = review.try_invalidate()
        if inv_warn:
            _log_restore('WARNING: ' + inv_warn)
            try:
                Screen(self.kl, False).tell('WARNING: ' + inv_warn)
            except Exception:
                pass
        taken_by_print: 'list[str]' = []
        errors: 'list[str]' = []
        left: 'list[str]' = []
        checks: 'list[str]' = []

        dirty_drives = [d for d in self.forced_drives if getattr(d, 'stealth', None)]
        changed_items = [item for item in self.applied.values()
                         if item['changed'] and not item.get('restored_in_close')]
        pending_motors: 'list[str]' = []
        if current_info is not None:
            motors_order, hw, configured, expected_cfg, unrestored, trial_map = current_info
            pending_motors = [m for m in motors_order if m in unrestored]

        if not self.applied and not dirty_drives and not pending_motors:
            if flying is None and raise_on_unconfirmed:
                raise busy
            return ''

        try:
            state = self._query_live_state()
        except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
            for m in pending_motors:
                left.append('run_current on stepper_%s' % m)
                checks.append('SET_TMC_CURRENT on stepper_%s' % m)
            for item in changed_items:
                left.append(item['summary'])
                checks.append(item['check'])
            for drive in dirty_drives:
                left.append('TMC mode on ' + drive.stepper)
                checks.append('DUMP_TMC on ' + drive.stepper)
            return self._warn_busy(
                busy, left, checks, 'could not read live state: %s' % failure,
                raise_exc=raise_on_unconfirmed)

        restored_keys: 'set[str]' = set()
        ambiguous_keys: 'set[str]' = set()
        unconfirmed_notes, taken_by_print = self._inspect_busy_state(
            state, restored_keys, ambiguous_keys)
        still_chopper = [
            (key, item) for key, item in self.applied.items()
            if not item.get('restored_in_close') and item['ours'](state) and item['changed']
        ]
        drives_list = list(dirty_drives)

        def finish_partial(rem_motors, rem_drives, rem_items, latest_state,
                           unconf: 'list[str]', taken: 'list[str]') -> str:
            for m in rem_motors:
                left.append('run_current on stepper_%s' % m)
                checks.append('SET_TMC_CURRENT on stepper_%s' % m)
            for drive in rem_drives:
                left.append('TMC mode on ' + drive.stepper)
                checks.append('DUMP_TMC on ' + drive.stepper)
            for _key, rem in rem_items:
                if latest_state is None or rem['ours'](latest_state):
                    left.append(rem['summary'])
                    checks.append(rem['check'])
            if left or errors:
                notes = list(unconf)
                if taken:
                    notes.append('print already set ' + ', '.join(dict.fromkeys(taken)))
                if errors:
                    notes.extend(errors)
                return self._warn_busy(
                    busy, left, checks, '; '.join(dict.fromkeys(notes)),
                    raise_exc=raise_on_unconfirmed)
            if flying is None and raise_on_unconfirmed:
                raise busy
            return ''

        def reprobe_state() -> 'tuple[dict | None, list[str], list[str]]':
            try:
                latest = self._query_live_state()
            except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
                errors.append(str(failure))
                return None, [], []
            u_now, t_now = self._inspect_busy_state(latest, restored_keys, ambiguous_keys)
            return latest, u_now, t_now

        if unconfirmed_notes or taken_by_print:
            rem_motors: 'list[str]' = []
            if pending_motors:
                sec_for = {m: 'tmc%s stepper_%s' % (hw[m].driver.name, m) for m in pending_motors}
                try:
                    cur_status = self.kl.request(
                        'objects/query',
                        {'objects': {sec: ['run_current'] for sec in sec_for.values()}})['status']
                except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
                    errors.append(str(failure))
                    rem_motors.extend(pending_motors)
                else:
                    for m in pending_motors:
                        sec = sec_for[m]
                        data = cur_status.get(sec) if isinstance(cur_status, dict) else None
                        live_cur = data.get('run_current') if isinstance(data, dict) else None
                        want_cfg = expected_cfg[sec]
                        want_trial = trial_map.get(m, want_cfg)
                        if type(live_cur) in (int, float) and math.isclose(live_cur, want_cfg):
                            unrestored.discard(m)
                        elif type(live_cur) in (int, float) and not math.isclose(live_cur, want_trial):
                            taken_by_print.append('run_current on stepper_%s (%g A)' % (m, live_cur))
                        else:
                            rem_motors.append(m)
            return finish_partial(rem_motors, drives_list, still_chopper,
                                  state, unconfirmed_notes, taken_by_print)

        need_recheck = False
        for m_idx, m in enumerate(pending_motors):
            sec = 'tmc%s stepper_%s' % (hw[m].driver.name, m)
            want_cfg = expected_cfg[sec]
            want_trial = trial_map.get(m, want_cfg)
            try:
                cur_now = self.kl.request(
                    'objects/query', {'objects': {sec: ['run_current']}})['status']
            except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
                errors.append(str(failure))
                return finish_partial(pending_motors[m_idx:], drives_list, still_chopper,
                                      None, [], [])
            need_recheck = True
            data = cur_now.get(sec) if isinstance(cur_now, dict) else None
            live_cur = data.get('run_current') if isinstance(data, dict) else None
            if type(live_cur) in (int, float) and math.isclose(live_cur, want_cfg):
                unrestored.discard(m)
                continue
            latest, u_now, t_now = reprobe_state()
            if latest is None:
                return finish_partial(pending_motors[m_idx:], drives_list, still_chopper,
                                      None, [], [])
            taken_cur = (type(live_cur) in (int, float)
                         and not math.isclose(live_cur, want_trial))
            if taken_cur:
                t_now.append('run_current on stepper_%s (%g A)' % (m, live_cur))
            elif not (type(live_cur) in (int, float) and math.isclose(live_cur, want_trial)):
                u_now.append('run_current on stepper_%s unavailable' % m)
            if u_now or t_now:
                rem_m = ([] if taken_cur else [m]) + pending_motors[m_idx + 1:]
                return finish_partial(rem_m, drives_list, still_chopper,
                                      latest, u_now, t_now)
            try:
                self.kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r'
                              % (m, configured[m]))
                check_reported_currents(self.kl, {sec: want_cfg})
                unrestored.discard(m)
            except BaseException as failure:
                if _is_stop(failure):
                    raise
                errors.append(str(failure))
                left.append('run_current on stepper_%s' % m)
                checks.append('SET_TMC_CURRENT on stepper_%s' % m)
                if _is_lost_reply(failure):
                    latest, u_now, t_now = reprobe_state()
                    return finish_partial(pending_motors[m_idx + 1:], drives_list, still_chopper,
                                          latest, u_now, t_now)

        for d_idx, drive in enumerate(drives_list):
            if getattr(drive.driver, 'spreadcycle_switch', None):
                st = live_stealth(self.kl, drive.stepper, drive.driver)
                need_recheck = True
                if st is True:
                    self.exit_drive_spreadcycle(drive)
                    continue
                if st is None:
                    latest, u_now, t_now = reprobe_state()
                    u_drv = ['could not confirm live driver mode on %s' % drive.stepper]
                    return finish_partial([], drives_list[d_idx:], still_chopper,
                                          latest, u_drv + u_now, t_now)
            if need_recheck:
                latest, u_now, t_now = reprobe_state()
                if latest is None or u_now or t_now:
                    return finish_partial([], drives_list[d_idx:], still_chopper,
                                          latest, u_now, t_now)
            need_recheck = True
            try:
                fn = self._drive_exit.get(id(drive), exit_spreadcycle)
                fn(self.kl, drive)
                self.exit_drive_spreadcycle(drive)
            except BaseException as failure:
                if _is_stop(failure):
                    raise
                errors.append(str(failure))
                left.append('TMC mode on ' + drive.stepper)
                checks.append('DUMP_TMC on ' + drive.stepper)
                if _is_lost_reply(failure):
                    latest, u_now, t_now = reprobe_state()
                    return finish_partial([], drives_list[d_idx + 1:], still_chopper,
                                          latest, u_now, t_now)

        restored_items = []
        for idx, (key, item) in enumerate(still_chopper):
            if item['restore'] is None:
                left.append(item['summary'])
                checks.append(item['check'])
                continue
            if need_recheck:
                latest, u_now, t_now = reprobe_state()
                if latest is None or u_now or t_now:
                    return finish_partial([], [], still_chopper[idx:], latest, u_now, t_now)
            need_recheck = True
            ambiguous_keys.add(key)
            try:
                item['restore']()
                ambiguous_keys.discard(key)
                restored_keys.add(key)
                restored_items.append(item)
            except BaseException as failure:
                if _is_stop(failure):
                    raise
                errors.append(str(failure))
                left.append(item['summary'])
                checks.append(item['check'])
                if _is_lost_reply(failure):
                    latest, u_now, t_now = reprobe_state()
                    return finish_partial([], [], still_chopper[idx + 1:], latest, u_now, t_now)

        if restored_items:
            try:
                after_state = self._query_live_state()
            except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
                errors.append(str(failure))
                for item in restored_items:
                    left.append(item['summary'])
                    checks.append(item['check'])
            else:
                for item in restored_items:
                    if not item['prior'](after_state):
                        left.append(item['summary'])
                        checks.append(item['check'])

        if left or errors:
            return self._warn_busy(
                busy, left, checks, '; '.join(errors), raise_exc=raise_on_unconfirmed)
        if flying is None and raise_on_unconfirmed:
            raise busy
        return ''

    def restore(self, flying, *, restores: list, hold: _SigtermHold,
                current_info=None, idle_current_steps=(), check_all_currents=None,
                restore_runner=None):
        runner = restore_runner or run_restore
        busy = flying if isinstance(flying, PrinterBusy) else None
        busy_err = ''
        if busy is None and hasattr(self.kl, 'is_printing'):
            try:
                if self.kl.is_printing() is not False:
                    busy = PrinterBusy('final homing skipped; leaving the motors to the print')
            except BaseException as exc:
                if _is_stop(exc):
                    raise
                busy_err = ' '.join(str(exc).split())
                busy = PrinterBusy('cannot check print state — final homing skipped (%s)' % exc)
        if busy is not None:
            if isinstance(flying, DriverTooHot):
                hold.hold()
                normal_return = False
                try:
                    extra = self._restore_on_busy(
                        busy, flying=flying, current_info=current_info,
                        raise_on_unconfirmed=False)
                    updated = finalize_thermal_stop(
                        self.kl, flying, busy=not busy_err, busy_error=busy_err,
                        extra_notes=(extra,) if extra else ())
                    normal_return = True
                    if updated is not flying:
                        raise updated from flying
                    return
                finally:
                    hold.release(normal_return, flying)
            self._restore_on_busy(busy, flying=flying, current_info=current_info)
            return

        mid_busy: 'list[PrinterBusy | None]' = [None]

        def guard_print() -> bool:
            if mid_busy[0] is not None:
                return False
            if hasattr(self.kl, 'is_printing'):
                try:
                    refuse_if_printing(
                        self.kl, 'final homing skipped; leaving the motors to the print')
                except PrinterBusy as exc:
                    mid_busy[0] = exc
                    return False
            return True

        steps = []
        for fn in idle_current_steps:
            steps.append(lambda fn=fn: fn() if guard_print() else None)
        for drive in list(self.forced_drives):
            exit_fn = self._drive_exit.get(id(drive), exit_spreadcycle)

            def restore_mode(drive=drive, exit_fn=exit_fn):
                if not guard_print():
                    return
                exit_fn(self.kl, drive)
                self.exit_drive_spreadcycle(drive)
            steps.append(restore_mode)
        for fn in restores:
            key = getattr(fn, '_applied_key', None)

            def restore_limit(fn=fn, key=key):
                if not guard_print():
                    return
                fn()
                if key and key in self.applied:
                    self.applied[key]['restored_in_close'] = True
            steps.append(restore_limit)
        if check_all_currents is not None:
            steps.append(lambda: check_all_currents() if guard_print() else None)

        try:
            runner(*steps, home=self.kl, hold=hold)
        except DriverTooHot:
            if mid_busy[0] is not None and isinstance(flying, DriverTooHot):
                extra = self._restore_on_busy(
                    mid_busy[0], flying=flying, current_info=current_info,
                    raise_on_unconfirmed=False)
                updated = finalize_thermal_stop(
                    self.kl, flying, busy=True, extra_notes=(extra,) if extra else ())
                if updated is not flying:
                    raise updated from flying
                return
            raise
        except PrinterBusy as late_busy:
            self._restore_on_busy(mid_busy[0] or late_busy, flying=flying,
                                  current_info=current_info)
            return
        if mid_busy[0] is not None:
            self._restore_on_busy(mid_busy[0], flying=flying, current_info=current_info)


def free_strokes(kl: Klippy, settings: dict, limits: dict, restores: list,
                 applied: 'dict | None' = None):
    """Let the strokes run as planned, each change's way back registered before the change
    (a Stop may land on any command):
    - minimum_cruise_ratio 0: Klipper brakes short moves early (0.5 by default), a 50 mm
      stroke at 3000 mm/s2 peaked at 274 mm/s and a 300 mm/s rung 'held' at that;
    - M220 S100: a speed factor left from a print scales every stroke;
    - no input shaping: it smooths what the motors get below the planned move, a
      stroke's peak and its accel alike (unshaped is the harder load)."""
    if applied is None:
        active = _session_for(kl)
        if active is not None:
            applied = active.applied
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    prior_cruise = float(limits['minimum_cruise_ratio'])
    restore_cruise = lambda: kl.gcode('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=%s'
                                      % limits['minimum_cruise_ratio'])
    restore_cruise._applied_key = 'minimum_cruise_ratio'
    restores.append(restore_cruise)
    if applied is not None:
        applied['minimum_cruise_ratio'] = {
            'changed': not math.isclose(prior_cruise, 0.0, rel_tol=0.0, abs_tol=1e-6),
            'summary': 'minimum_cruise_ratio 0 (was %g)' % prior_cruise,
            'check': 'SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO',
            'ours': lambda state: math.isclose(float(state['limits']['minimum_cruise_ratio']),
                                               0.0, rel_tol=0.0, abs_tol=1e-6),
            'prior': lambda state: math.isclose(float(state['limits']['minimum_cruise_ratio']),
                                                prior_cruise, rel_tol=0.0, abs_tol=1e-6),
            'restore': restore_cruise,
            'taken': lambda state: 'minimum_cruise_ratio (%g)'
                                   % state['limits']['minimum_cruise_ratio'],
        }
    kl.gcode('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=0')
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    prior_sf = float(limits['speed_factor'])
    if limits['speed_factor'] != 1:
        restore_sf = lambda: kl.gcode('M220 S%s' % (limits['speed_factor'] * 100))
        restore_sf._applied_key = 'speed_factor'
        restores.append(restore_sf)
        if applied is not None:
            applied['speed_factor'] = {
                'changed': True,
                'summary': 'M220 speed factor 100%% (was %g%%)' % (prior_sf * 100),
                'check': 'M220 speed factor',
                'ours': lambda state: math.isclose(float(state['limits']['speed_factor']),
                                                   1.0, rel_tol=0.0, abs_tol=1e-4),
                'prior': lambda state: math.isclose(float(state['limits']['speed_factor']),
                                                    prior_sf, rel_tol=1e-6, abs_tol=1e-6),
                'restore': restore_sf,
                'taken': lambda state: 'M220 speed factor (%g%%)'
                                       % (state['limits']['speed_factor'] * 100),
            }
        kl.gcode('M220 S100')
    elif applied is not None:
        applied['speed_factor'] = {
            'changed': False,
            'summary': 'M220 speed factor 100%',
            'check': 'M220 speed factor',
            'ours': lambda state: math.isclose(float(state['limits']['speed_factor']),
                                               1.0, rel_tol=0.0, abs_tol=1e-4),
            'prior': lambda state: math.isclose(float(state['limits']['speed_factor']),
                                                1.0, rel_tol=0.0, abs_tol=1e-4),
            'restore': None,
            'taken': lambda state: 'M220 speed factor (%g%%)'
                                   % (state['limits']['speed_factor'] * 100),
        }
    if 'input_shaper' in settings:
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
        freqs = shaper_freqs(kl)
        if any(float(freq) for freq in freqs.values()):
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            restore_shaper = lambda: kl.gcode('SET_INPUT_SHAPER ' + ' '.join(
                'SHAPER_FREQ_%s=%s' % (axis.upper(), freq) for axis, freq in sorted(freqs.items())))
            restore_shaper._applied_key = 'input_shaper'
            restores.append(restore_shaper)
            if applied is not None:
                prior_freqs = {axis: float(freq) for axis, freq in freqs.items()}
                applied['input_shaper'] = {
                    'changed': True,
                    'summary': 'input_shaper off (was %s)'
                               % ', '.join('%s=%s' % item for item in sorted(freqs.items())),
                    'check': 'SET_INPUT_SHAPER',
                    'ours': lambda state: all(math.isclose(float(state['shaper'].get(a, 0.0)),
                                                           0.0, rel_tol=0.0, abs_tol=1e-3)
                                              for a in prior_freqs),
                    'prior': lambda state: all(math.isclose(float(state['shaper'].get(a, -1.0)),
                                                            val, rel_tol=0.0, abs_tol=1e-2)
                                               for a, val in prior_freqs.items()),
                    'restore': restore_shaper,
                    'taken': lambda state: 'SET_INPUT_SHAPER (%s)'
                                           % ', '.join('%s=%s' % item
                                                       for item in sorted(state['shaper'].items())),
                }
            kl.gcode('SET_INPUT_SHAPER ' + ' '.join(
                'SHAPER_FREQ_%s=0' % axis.upper() for axis in sorted(freqs)))


def start_strokes(kl, board, motor, vec, span, accel, per_axis, session: 'MotionSession | None' = None):
    # The approach can move the heavy bed even when testing only X. Finish
    # it under the printer's limits before applying the stress acceleration.
    if session is None:
        session = _session_for(kl)
    cx, cy = board.center
    x0 = float('%.1f' % (cx - span * vec[0]))
    y0 = float('%.1f' % (cy - span * vec[1]))
    if session is not None:
        session.clear_xy()
    kl.gcode('G90\nG1 X%.1f Y%.1f F6000\nM400' % (x0, y0))
    if session is not None:
        session.note_xy(x0, y0)
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    if per_axis:
        lift_axis_limits(kl, board.kinematics, per_axis, motor)
        if session is not None:
            session.note_lifted('xy' if coupled_xy(board.kinematics) else motor)
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
    if session is not None:
        session.note_accel(float('%.0f' % accel))
    kl.gcode('M204 S%.0f' % accel)


def run_rung(kl: Klippy, board, motor: str, current: float, configured: float,
             vec: 'tuple[float, float]', span: float, accel: float, check=lambda: None,
             expected: 'dict | None' = None, per_axis=None,
             before_write=lambda: None, after_restore=lambda: None,
             session: 'MotionSession | None' = None):
    """One rung at `current`. check() runs before every stroke pair (about a second each,
    Klipper's own polling cadence): a whole rung is 15-30 s of load, a driver that
    warns of over-temperature may shut down within seconds (#133)."""
    if session is None:
        session = _session_for(kl)
    cx, cy = board.center
    x0 = float('%.1f' % (cx - span * vec[0]))
    y0 = float('%.1f' % (cy - span * vec[1]))
    check()
    start_strokes(kl, board, motor, vec, span, accel, per_axis)
    check()
    # %r: the exact current (the bisection's 3 decimals, the config's 0.566), not 0.57
    before_write()
    kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r' % (motor, current))
    if expected is not None:
        check_currents(kl, expected)
    factor = math.hypot(*vec)                   # belt speed per unit of head feed
    for belt in BELT_SPEEDS:
        feed = belt / factor * 60
        for _ in range(STROKES_PER_SPEED):
            check()
            # a stroke reverses through zero speed anyway: pausing between pairs keeps the load
            if session is not None:
                session.clear_xy()
            kl.gcode('G1 X%.1f Y%.1f F%.0f\nG1 X%.1f Y%.1f F%.0f\nM400'
                     % (cx + span * vec[0], cy + span * vec[1], feed,
                        cx - span * vec[0], cy - span * vec[1], feed))
            if session is not None:
                session.note_xy(x0, y0)
    check()
    kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r' % (motor, configured))
    after_restore()
    if per_axis:
        check()
        restore_axis_limits(kl, board.kinematics, per_axis)
        if session is not None:
            session.note_lifted('')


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
    from . import groups
    completed = False
    blocked_kinematics = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        code = current_tune(kl, args)
        completed = code == 0
        return code
    except groups.GenericCartesianMotionBlocked:
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and not blocked_kinematics:
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=not completed)


def current_tune(kl: Klippy, args) -> int:
    from . import groups
    parameters.check_current(args)
    motors = ['x', 'y'] if args.axis == 'xy' else [args.axis]
    try:
        settings = kl.settings()
    except BaseException:
        if not args.dry_run:
            review.invalidate()
        raise
    groups.refuse_generic_cartesian_xy(settings, 'current')
    if not args.dry_run:
        review.invalidate()
    refuse_multi_motor(settings, ''.join(motors))
    hw = {m: detect_hardware(kl, m, accel=False) for m in motors}
    board = hw[motors[0]]
    configured = {m: float(settings['tmc%s stepper_%s' % (hw[m].driver.name, m)]['run_current'])
                  for m in motors}
    if not args.min_current <= min(configured.values()):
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
    session = MotionSession(kl, settings, limits, per_axis, board.kinematics)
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
    try:
        check_currents(kl, expected)
        restores = motion_restores(kl, limits)
    except PrinterBusy:
        raise
    except BaseException:
        run_restore(getattr(guard, 'undo_preflight', lambda: release_gantry_if_idle(kl)))
        raise
    homed = False
    dirty_motors: 'set[str]' = set()
    unrestored_motors: 'set[str]' = set()
    active_trial_expected: 'dict[str, float]' = {}
    hold = _SigtermHold()
    session.bind()
    try:
        ref.home_start()
        homed = True
        guard.check()
        free_strokes(kl, settings, limits, restores)
        if per_axis:
            session.register_per_axis()
            restore_pa = session.applied['per_axis']['restore']
            restores.append(restore_pa)
        for m in motors:
            label = motor_label(m)
            guard.check()
            ref.calibrate()
            vec = stress_vector(board.kinematics, m)
            rungs = []

            def holds(current, m=m, vec=vec, ref=ref, label=label):
                sec = 'tmc%s stepper_%s' % (hw[m].driver.name, m)
                trial_expected = expected_currents(settings, m, current)[sec]

                def mark_dirty(m=m, trial_expected=trial_expected):
                    dirty_motors.add(m)
                    unrestored_motors.add(m)
                    active_trial_expected[m] = trial_expected

                def mark_restored(m=m):
                    check_currents(kl, expected_currents(settings, m))
                    unrestored_motors.discard(m)
                    active_trial_expected.pop(m, None)

                screen.update('Chopper current %s @ %.2fA' % (label, current), force=True,
                              short='%s test %.2fA' % (label, current))
                run_rung(kl, board, m, current, configured[m], vec, span, accels[m], guard.check,
                         expected | expected_currents(settings, m, current), per_axis,
                         mark_dirty, mark_restored)
                dirty_motors.add(m)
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
            recommended[m] = min(configured[m], math.ceil(threshold * args.margin * 100 - 1e-9) / 100)
            print('  skip threshold ~%s A -> recommended run_current %s A (%.1fx margin)'
                  % (amps_text(threshold), amps_text(recommended[m]), args.margin))
            screen.update('Chopper: %s current %.2fA' % (label, recommended[m]), force=True,
                          short='%s run %.2fA' % (label, recommended[m]))
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        try:
            hold.hold()
            if not (homed or motion_started(kl)):
                run_restore(getattr(guard, 'undo_preflight', lambda: release_gantry_if_idle(kl)),
                            hold=hold)
            else:
                flying = sys.exc_info()[1]
                restore_motors = [m for m in motors if m in dirty_motors]
                idle_current_steps = [
                    *[lambda m=m: (kl.gcode('SET_TMC_CURRENT STEPPER=stepper_%s CURRENT=%r'
                                            % (m, configured[m])),
                                   unrestored_motors.discard(m),
                                   active_trial_expected.pop(m, None))
                      for m in restore_motors],
                ]
                current_info = (motors, hw, configured, expected,
                                unrestored_motors, active_trial_expected)
                session.restore(flying, restores=restores, hold=hold,
                                current_info=current_info,
                                idle_current_steps=idle_current_steps,
                                check_all_currents=lambda: check_currents(kl, expected),
                                restore_runner=run_restore)
        finally:
            session.unbind()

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
