"""A rail: the motors Klipper steps together on one axis, stepper_x and its twins
stepper_x1... (AWD, a two-motor gantry, #129). COLLECT, FIND_SPEED, TUNE and DEMO run a
rail whole: every driver gets the same registers (set_rail_fields), and the rail moves by a
G1 of the head along the vector that turns its belt alone, with every X/Y motor on from the
first homing to the last. MAP and CURRENT drive one motor: they refuse such an axis
(refuse_multi_motor)."""
from __future__ import annotations

import math
import sys
from uuid import uuid4

import numpy as np

from . import review, tmc
from .groups import KINEMATICS, RUNNING_OPTIONS, STEP_OPTIONS, step_option
from .collect import (DriverTooHot, ForceMove, GantryUnhomed, Hardware, PrinterBusy,
                      RegistersStuck, RunStopped, Screen, ShortStreamError, ThermalGuard,
                      _SigtermHold, _drive_tmc_section, _drive_tmc_stepper, _is_stop, _log_restore,
                      _motors_free_to_touch, autotune_goal, capture_stream, check_force_move_xy,
                      confirm_home_registers, driver_of, exit_spreadcycle, expected_trial_chopper,
                      finalize_thermal_stop, gear_factor, home_xy, live_chopper, live_stealth,
                      motion_started, motor_label, rail_steppers, rail_twins,
                      refuse_after_shutdown, refuse_blind_z_hop, refuse_if_printing,
                      release_gantry, release_gantry_if_idle, restore_chopper, restore_drivers,
                      run_restore, set_rail_fields, travel_for, untouched_autotune,
                      validate_generic_stream_window, xy_driver_sections)
from .parameters import MIN_STEADY_SAMPLES
from .current import (accel_along, active_bed_mesh, axis_limits, bed_mesh_state, belt_cap,
                      config_limits, extract_gcode_xy, free_strokes, live_limits, motion_restores,
                      shaper_freqs, stress_vector, untouched_limits_taken, velocity_caps,
                      velocity_needs)
from .klippy import Klippy, KlippyDisconnected, KlippyError

EDGE_MM = 25.0              # kept between a move and each bed edge, or EDGE_SHARE of the axis
EDGE_SHARE = 0.1
MIN_Z_MM = 5.0
APPROACH_FEED = 6000
FAILED_IN_A_ROW = 4         # attempts: then the run stops instead of re-homing before each next


def refuse_unsupported(settings: dict, axis: str):
    """A rail runs only where one register set and one G1 move all its motors alike:
    checked from the config before anything moves, the dry run too. Each refusal starts
    with what to do or what fails (failure_display)."""
    rail = rail_steppers(settings, axis)
    names, motor = ', '.join(rail), motor_label(axis)
    kinematics = (settings.get('printer') or {}).get('kinematics', '')
    if kinematics not in KINEMATICS:
        raise SystemExit('not on %s with two motors on an axis (motor %s: %s): cartesian and CoreXY '
                         'only. Nothing was moved' % (kinematics, motor, names))
    if 'dual_carriage' in settings:
        raise SystemExit('not with [dual_carriage] and two motors on an axis (motor %s: %s): a G1 '
                         'moves the active carriage alone. Nothing was moved' % (motor, names))
    models = {stepper: driver_of(settings, stepper) for stepper in rail}
    missing = [stepper for stepper, model in models.items() if model is None]
    if missing:
        raise SystemExit('%s: no TMC section the tool can set (%s), and every driver of motor %s '
                         'gets the registers. Nothing was moved'
                         % (', '.join(missing), ', '.join('tmc' + name for name in sorted(tmc.DRIVERS)),
                            motor))
    if len(set(models.values())) > 1:
        raise SystemExit('use one driver model on motor %s (%s): one register set runs another '
                         'chopper on each. Nothing was moved'
                         % (motor, ', '.join('%s TMC%s' % item for item in models.items())))
    managed = [stepper for stepper in rail if autotune_goal(settings, stepper) is not None]
    if managed and len(managed) < len(rail):
        raise SystemExit('put klipper_tmc_autotune on all of %s or on none: it manages %s only, and '
                         'the motor would end on two choppers. Nothing was moved'
                         % (names, ', '.join(managed)))
    for option in STEP_OPTIONS:
        values = {stepper: step_option(settings, stepper, option) for stepper in rail}
        if len(set(values.values())) > 1:
            raise SystemExit('match %s on motor %s (%s): motors of one axis that step differently '
                             'pull apart on every move. Nothing was moved'
                             % (option, motor, ', '.join(
                                 '%s %s' % (stepper, 'unset' if value is None else '%g' % value)
                                 for stepper, value in values.items())))


def tilted(settings: dict) -> bool:
    """[bed_tilt] tilts the bed by config: every G1 of X or Y moves Z along (its move
    transform), and with Z unhomed fails ('Must home axis first')."""
    tilt = settings.get('bed_tilt') or {}
    return any(float(tilt.get(option) or 0) for option in ('x_adjust', 'y_adjust'))


def refuse_rail_run(kl: Klippy, csv: bool, dry_run: bool):
    """What a rail run needs of this run and of the printer now, before anything moves:
    the stream, no print (a dry run moves nothing), and room under the nozzle (a rail
    moves the head across most of the bed at the height it finds), a homed Z under a
    tilted bed."""
    if csv:
        raise SystemExit('drop CSV=1: runs on a two-motor axis need the stream, the default. '
                         'Nothing was moved')
    if not dry_run:
        refuse_if_printing(kl)          # the G1 Z10 or G28 advised below would spoil a print
    toolhead = kl.request('objects/query', {'objects': {'toolhead': ['homed_axes', 'position']}})[
        'status']['toolhead']
    if 'z' in toolhead['homed_axes'] and toolhead['position'][2] < MIN_Z_MM:
        raise SystemExit('raise Z to %g mm or more (G1 Z10), then retry: a two-motor axis moves the '
                         'head across most of the bed, now at Z %.1f. Nothing was moved'
                         % (MIN_Z_MM, toolhead['position'][2]))
    if 'z' not in toolhead['homed_axes'] and tilted(kl.settings()):
        raise SystemExit('home all axes (G28), then retry: [bed_tilt] moves Z on every move of a '
                         'two-motor axis, and Z is not homed. Nothing was moved')


def config_registers(drive: Hardware) -> str:
    """The chopper registers the config gives the driver: its driver_* lines, Klipper's own
    for the rest."""
    return tmc.Chopper(**dict(drive.driver.default.fields(), **drive.baseline)).label()


def refuse_cut(caps: dict, speed: float, what: str):
    """Refuse a speed G1 would cut: max_velocity caps a move without an error, and the
    window would measure a slower belt than the run asked (caps: velocity_caps)."""
    cap = belt_cap(caps)
    if cap < speed:
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('raise %s or more: now %s, it caps %s at %.0f of the %d mm/s the run '
                         'needs. Nothing was moved'
                         % (' and '.join(velocity_needs(caps, speed)),
                            ', '.join('%g' % value for value, limit in caps.values() if limit < speed),
                            what, cap, speed))


def rails_first(kl: Klippy, settings: dict, axes: 'list[str]', run: str) -> 'list[str]':
    """The axes of a run of both motors, a rail before a motor alone on its axis: that one
    runs with every X/Y motor off (FORCE_MOVE), and before the rail's run its motors would
    come back on apart, unsynced. Said where both kinds meet."""
    rails = [axis for axis in axes if rail_twins(settings, axis)]
    if not rails or len(rails) == len(axes):
        return axes
    # Check the second motor before the pair starts moving.
    check_force_move_xy(kl)
    ordered = sorted(axes, key=lambda axis: axis not in rails)
    alone = next(axis for axis in ordered if axis not in rails)
    print('note: motor %s goes first, because motor %s runs alone on its axis, with every X/Y '
          'motor off%s'
          % (motor_label(rails[0]), motor_label(alone), '. Run G28 and SYNC_MOTORS again after the '
             '%s' % run if 'motors_sync' in settings else ''))
    return ordered


def resync_first(settings: dict, axes: 'list[str]', axis: str) -> str:
    """What a later run of the rail on `axis` needs first, after a run of `axes` (in
    rails_first's order) went on from it to a motor alone: that one ran with every X/Y
    motor off, and a [motors_sync] lost its sync; '' otherwise."""
    alone = [later for later in axes[axes.index(axis) + 1:] if not rail_twins(settings, later)]
    if not alone or not rail_twins(settings, axis) or 'motors_sync' not in settings:
        return ''
    return ('Motor %s then ran alone, with every X/Y motor off, so the motors of %s lost their '
            'sync. Run G28 and SYNC_MOTORS first.' % (motor_label(alone[0]), motor_label(axis)))


def motion_for(kl: Klippy, hw: Hardware, args):
    """How the run moves the motor: guarded generic_cartesian carriage, classic rail, or FORCE_MOVE."""
    if getattr(hw, 'carriage', ''):
        return GenericCarriageMove(kl, hw, args)
    return RailMove(kl, hw, args) if hw.twins else ForceMove(kl, hw)


class RailMove:
    """How a run moves a rail: one G1 of the head along stress_vector (the axis on
    cartesian; a diagonal on CoreXY, where the other rail's belt holds still), through the
    center of the bed and back. Speeds, accels and travel stay belt mm, as a FORCE_MOVE's:
    the head gets F = v/k*60 and M204 S = a/k, k the belt mm per head mm. Klipper keeps
    the position, so no drift to account and no homing on a schedule: a homing can leave
    the two motors of a belt apart (#164). The X/Y motors stay on the whole run, and the
    re-home after a failed attempt runs on the registers the drivers had before the run,
    never on a candidate's: a sensorless homing was tuned on those. The show of both
    motors moves several rails (`also`) by one G1 along the head's course `vec`, in head mm
    (k = 1), each rail on its own registers."""

    def __init__(self, kl: Klippy, hw: Hardware, args, also: 'tuple[Hardware, ...]' = (),
                 vec: 'tuple[float, float] | None' = None):
        self.kl, self.hw = kl, hw
        self.rails = [hw, *also]
        self.settings = settings = kl.settings()
        refuse_rail_run(kl, args.csv, args.dry_run)
        self.vec = vec or stress_vector(hw.kinematics, hw.stepper.rsplit('_', 1)[-1])
        self.k = math.hypot(*self.vec)
        self.unit = tuple(part / self.k for part in self.vec)
        self.bed = [(float(settings['stepper_' + axis].get('position_min', 0.0)),
                     float(settings['stepper_' + axis]['position_max'])) for axis in 'xy']
        self.edges = [max(EDGE_MM, EDGE_SHARE * (hi - lo)) for lo, hi in self.bed]
        # each axis the move runs along keeps its edge: the head goes L/(2k)*|unit| each way
        self.limit = min(2 * self.k * ((hi - lo) / 2 - edge) / abs(part)
                         for (lo, hi), edge, part in zip(self.bed, self.edges, self.unit) if part)
        status = kl.request('objects/query', {'objects': {
            'toolhead': ['homed_axes'],
            'bed_mesh': ['profile_name', 'profiles', 'mesh_matrix']}})['status']
        self.homed = status['toolhead']['homed_axes']
        self.origin = self.offset()
        raw_mesh = status.get('bed_mesh')
        if 'bed_mesh' in settings and bed_mesh_state(raw_mesh) is None:
            raise SystemExit('Cannot confirm [bed_mesh] status. Check Klipper before retrying. '
                             'Nothing moved.')
        self.mesh = raw_mesh or {}
        self.limits = live_limits(kl)
        self.per_axis, self.per_axis_source = ((config_limits(settings, hw.kinematics), 'by config')
                                               if args.dry_run else
                                               (axis_limits(kl, hw.kinematics), 'now'))
        self.caps = self.belt_caps(hw.stepper.rsplit('_', 1)[-1])
        self.cap = belt_cap(self.caps)
        self.speed_cap = int(math.floor(self.cap + 1e-6))
        self.asked = hw.max_accel / 10
        self.guard = None
        self.stumbled = False
        self.failures = 0
        self.restores, self.reloads, self.freed = [], [], []
        self._applied = {}
        self._expected_xy = None
        self._prepared_xy = None
        self._prepared_script = None
        self._in_flight_xy = None
        self._reply_lost = False
        self._lost_reason = ''
        self.preserve_review = bool(getattr(args, 'preserve_review', False))

    def _maybe_invalidate_review(self) -> str:
        return '' if getattr(self, 'preserve_review', False) else review.try_invalidate()

    @property
    def drives(self) -> 'list[Hardware]':
        return [drive for rail in self.rails for drive in rail.rail]

    @property
    def motors(self) -> str:
        """'motor A', or 'motors A and B' for a move of both."""
        return ('motor ' if len(self.rails) == 1 else 'motors ') + ' and '.join(
            rail.motor for rail in self.rails)

    def belt_caps(self, axis: str) -> dict:
        """velocity_caps of the belt of `axis`: along the vector that turns it alone, the
        per-axis limits in force counted."""
        return velocity_caps(self.hw.kinematics, stress_vector(self.hw.kinematics, axis),
                             self.limits['max_velocity'], self.per_axis)

    @property
    def resync(self) -> str:
        """The tail of a stop that switched the motors off: [motors_sync] lost its sync."""
        return '; run SYNC_MOTORS after you home again' if 'motors_sync' in self.settings else ''

    @property
    def standstill(self) -> tuple:
        """The noise floor runs with the motors holding: the guard checks it too."""
        return (self.guard.check,)

    def offset(self) -> 'list[float]':
        """The G-code offset in X and Y (homing_origin): Klipper adds it to every G1 after a
        homing (gcode_move base_position)."""
        return self.kl.request('objects/query', {'objects': {'gcode_move': ['homing_origin']}})[
            'status']['gcode_move']['homing_origin'][:2]

    def reach(self, asked: float) -> float:
        """The belt accel a move gets for M204 S<asked/k>: Kalico's limited_* may cap it."""
        return self.k * accel_along(self.hw.kinematics, self.vec, asked / self.k, self.per_axis)

    def per_axis_cut(self) -> str:
        """What the moves get of the accel asked, said where Kalico's per-axis limits cut it."""
        reached = self.reach(self.asked)
        return ('; per-axis limits (%s) give it %.0f' % (self.per_axis_source, reached)
                if reached < self.asked - 1e-6 else '')

    def accel(self, asked: 'float | None', top: float, cruise: float) -> float:
        """The run's belt accel as the moves get it. ACCEL= when given; else the tools'
        max_accel/10 when the top speed's move fits the travel with the cruise asked, the
        least multiple of 100 that fits up to the belt's own ceiling (max_accel of the
        head along the vector, k*max_accel), or that ceiling, where the cruise shrinks."""
        if not asked:
            ceiling = self.k * self.hw.max_accel

            def fits(value):
                return travel_for(top, self.reach(value), cruise) <= self.limit
            asked = self.hw.max_accel / 10
            if not fits(asked):
                asked = next((value for value in range(100, int(ceiling) + 1, 100) if fits(value)),
                             ceiling)
        self.asked = asked
        return self.reach(asked)

    def ends(self, travel: float, direction: int) -> 'list[list[float]]':
        """Where a move of `travel` belt mm starts and ends, in G-code coordinates: across
        the center of the bed, forth for direction 1, back for -1."""
        half = travel / (2 * self.k)
        return [[center + sign * half * part - origin
                 for center, part, origin in zip(self.hw.center, self.unit, self.origin)]
                for sign in (-direction, direction)]

    def margin(self, travel: float) -> float:
        """How near a move of `travel` comes to a bed edge."""
        half = travel / (2 * self.k)
        return min((hi - lo) / 2 - half * abs(part)
                   for (lo, hi), part in zip(self.bed, self.unit) if part)

    def course(self) -> str:
        if self.k > 1:
            other = motor_label('y' if self.hw.stepper.endswith('_x') else 'x')
            return 'on the X%sY diagonal (motor %s holds still)' % ('+' if self.vec[1] > 0 else '-',
                                                                     other)
        return 'along %s' % ('X' if self.vec[0] else 'Y')

    def plan(self, moves: 'list[tuple[float, float]]', extension: 'int | None' = None):
        """Say what the run does, before anything moves (the dry run prints the same), and
        refuse a speed G1 would cut (refuse_cut)."""
        hw = self.hw
        speeds = [speed for speed, _ in moves]
        refuse_cut(self.caps, max(speeds), 'motor ' + hw.motor)
        print('Motor %s is a rail of %d TMC%s drivers (%s): one G1 of the head moves them together %s; '
              'speeds and accels in belt mm, as on one motor'
              % (hw.motor, len(hw.rail), hw.driver.name, ', '.join(drive.stepper for drive in hw.rail),
                 self.course()))
        low, high = min(speeds), max(speeds)
        print('  head: F%s for %s mm/s of belt, M204 S%.0f for %.0f mm/s2 of belt%s'
              % ('%.0f' % (low / self.k * 60) + ('-%.0f' % (high / self.k * 60) if high > low else ''),
                 '%g' % low + ('-%g' % high if high > low else ''), self.asked / self.k, self.asked,
                 self.per_axis_cut()))
        print('  max_velocity %g caps the belt at %.0f mm/s' % (self.limits['max_velocity'], self.cap))
        if extension:
            print('  a curve still rising at the top extends the scan up to %d mm/s' % extension)
        self.conditions(*max(moves, key=lambda move: move[1]))

    def conditions(self, speed: float, travel: float):
        """What every move of the rails meets, said before anything moves: where the longest
        one (`travel` at `speed`) runs, what the run frees for its moves, each driver, how
        the drivers of a rail differ, the notes."""
        settings = self.settings
        start, end = self.ends(travel, 1)
        print('  moves through the bed center, the longest from X%.1f Y%.1f to X%.1f Y%.1f (G-code '
              'coordinates); nearest a bed edge %.1f mm, at %s mm/s (kept: X %g, Y %g mm)'
              % (start[0], start[1], end[0], end[1], self.margin(travel), '%g' % round(speed, 1),
                 *self.edges))
        freed = ['minimum_cruise_ratio %g -> 0' % self.limits['minimum_cruise_ratio']]
        if self.limits['speed_factor'] != 1:
            freed.append('speed factor %g%% -> 100%%' % (self.limits['speed_factor'] * 100))
        shaper = settings.get('input_shaper') or {}
        freqs = {axis: float(shaper.get('shaper_freq_' + axis) or 0) for axis in 'xy'}
        if any(freqs.values()):
            freed.append('input shaper (by config %s) -> off' % ', '.join(
                '%s %g Hz' % (axis.upper(), freq) for axis, freq in freqs.items()))
        print('  for the moves: %s (every homing runs on your own settings)' % ', '.join(freed))
        for drive in self.drives:
            print('  %s' % self.describe(drive))
        for rail in self.rails:
            differ = self.differences(rail)
            if differ:
                print('WARNING: the drivers of motor %s differ in %s: one register set may run them '
                      'unlike' % (rail.motor, '; '.join(differ)))
            homing = {
                drive.stepper: (
                    self.settings.get(_drive_tmc_section(drive))
                    if _drive_tmc_section(drive) in self.settings
                    else self.settings[_drive_tmc_section(drive).lower()]
                ).get('home_current')
                for drive in rail.rail
            }
            if len(set(map(str, homing.values()))) > 1:
                print('WARNING: the drivers of motor %s home at different currents (Kalico '
                      'home_current: %s). A change of current can move a stepper, so a G28 can '
                      'leave %s apart. The run homes at its start and after a failed move. If a '
                      'mid-run homing leaves them apart, the run compares register sets measured '
                      'before and after it'
                      % (rail.motor, ', '.join('%s %s' % (stepper, '%g A' % float(current) if current
                                                          else 'its run_current')
                                               for stepper, current in homing.items()),
                         ' and '.join(homing)))
        self.notes()

    def describe(self, drive: Hardware) -> str:
        """One driver as the run finds it in the config."""
        from .analyze import shares_enable
        sec_key = _drive_tmc_section(drive)
        section = (
            self.settings.get(sec_key)
            if sec_key in self.settings
            else self.settings[sec_key.lower()]
        )
        if drive.autotune is not None:
            chopper = ('klipper_tmc_autotune (%s) sets registers and mode, read at the start'
                       % drive.autotune)
        else:
            chopper = 'registers %s, %s' % (config_registers(drive), 'stealthChop, spreadCycle '
                                            'for the run' if drive.stealth else 'spreadCycle')
        return '%s: %s; run_current %g A; %s' % (
            drive.stepper, chopper, float(section.get('run_current') or 0),
            'shares its enable pin (a re-enable puts the config toff back)'
            if shares_enable(self.settings, drive.stepper) else 'its own enable pin')

    def differences(self, rail: Hardware) -> 'list[str]':
        """What the drivers of the rail run unlike beside the registers the run sets."""
        sections = {
            drive.stepper: (
                self.settings.get(_drive_tmc_section(drive))
                if _drive_tmc_section(drive) in self.settings
                else self.settings[_drive_tmc_section(drive).lower()]
            )
            for drive in rail.rail
        }
        found = []
        registers = {drive.stepper: config_registers(drive)
                     for drive in rail.rail if drive.autotune is None}
        for name, values in [('registers', registers)] + [
                (option, {stepper: section.get(option) for stepper, section in sections.items()})
                for option in RUNNING_OPTIONS]:
            if len(set(map(str, values.values()))) > 1:
                found.append('%s (%s)' % (name, ', '.join('%s %s' % item for item in values.items())))
        return found

    def notes(self):
        settings = self.settings
        if 'z' not in self.homed:
            print('note: Z is not homed: the head crosses most of the bed at the height it is at; '
                  'clear clips, a brush or a purge bucket from its way, or home Z and raise it')
        name = active_bed_mesh(self.mesh)
        if name:
            raw_name = self.mesh.get('profile_name') or ''
            saved = bool(raw_name) and raw_name in (self.mesh.get('profiles') or {})
            print('note: the bed mesh %s is cleared for the run%s' % (
                name, ' and loaded back after it' if saved
                else '; no saved profile, the next print makes its own'))
        if 'skew_correction' in settings:
            print('note: [skew_correction] stays on: a loaded profile moves the other axis a little '
                  'along')
        if 'z_thermal_adjust' in settings:
            print('note: [z_thermal_adjust] stays on: it moves Z during the moves')
        if tilted(settings):
            print('note: [bed_tilt] stays on: it moves Z along every move')
        if 'motors_sync' in settings:
            print('note: [motors_sync]: run G28 and SYNC_MOTORS before the run; the run keeps the '
                  'motors on. A stop on heat switches them off with SET_STEPPER_ENABLE, and '
                  'motors_sync does not see it (its applied flag stays true): run SYNC_MOTORS '
                  'by hand after such a stop')
        holding, held = [], []
        raw_cfg = (
            self.hw.generic_plan.raw_config
            if getattr(self.hw, 'generic_plan', None) is not None
            else None
        )
        for name in xy_driver_sections(settings, raw_cfg):
            # Klipper records hold_current's default, the driver's maximum: the full run current
            sec = settings.get(name) if name in settings else (settings.get(name.lower()) or {})
            hold = float(sec.get('hold_current') or float('inf'))
            run = float(sec.get('run_current') or 0)
            stepper = name.split(' ', 1)[1]
            holding.append('%s %s' % (stepper, '%g A' % hold if hold < run
                                      else 'its run_current %g A' % run))
            if hold >= run:
                held.append(stepper)
        print('Every X/Y motor holds under current the whole run: %s' % ', '.join(holding))
        if held:
            print('WARNING: %s stay at their full run_current the whole run, the waiting ones '
                  'too, so a waiting driver heats like a moving one: cool the drivers (#133). '
                  'Klipper advises against a hold_current below run_current: a change of '
                  'current can move a motor' % ', '.join(held))

    def manifest_fields(self) -> dict:
        fields = {'motion': 'rail', 'steppers': [drive.stepper for drive in self.hw.rail],
                  'vector': list(self.vec), 'head_accel': round(self.asked / self.k, 3),
                  'edges': self.edges, 'noise_floor': 'motors holding'}
        if self.hw.driver.has_tpfd:
            fields['rail_tpfd'] = {drive.stepper: (drive.baseline or {}).get('tpfd', self.hw.driver.default.tpfd)
                                   for drive in self.hw.rail}
        return fields

    def prepare(self):
        """Home XY and go to the center, then free the moves of what would cut them
        (free_strokes, a print's M204; the bed mesh before the homing: the move to the
        center needs Z with it), each way back registered before its change. A driver
        still hot from an earlier stop ends the run first. The motors stay on from here to
        the end of the run."""
        kl, settings = self.kl, self.settings
        print('Preparing: home XY and go to the center; every X/Y motor stays on until the run ends')
        self.guard = ThermalGuard(kl, settings)
        refuse_blind_z_hop(kl, settings)        # before any motion or motor enable
        self.guard.preflight()
        try:
            self.limits = limits = live_limits(kl)
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            self.clear_mesh()
            self.restores.extend(motion_restores(kl, limits))
            self.home()
            freed = len(self.restores)
            free_strokes(kl, settings, limits, self.restores, self._applied)
            self.freed = self.restores[freed:]
        except PrinterBusy as busy:
            self._restore_on_busy(busy)
            raise
        except BaseException as exc:
            if self._reply_lost:
                self._warn_unconfirmed_position(exc)
            printing = False
            if hasattr(kl, 'is_printing'):
                try:
                    printing = bool(kl.is_printing())
                except BaseException as print_exc:
                    if _is_stop(print_exc):
                        raise
                    printing = False
            if printing:
                self._restore_on_busy(PrinterBusy('printer is busy printing or paused'))
                raise
            if motion_started(kl):
                run_restore(*self.restores, *self.reloads, lambda: release_gantry_if_idle(kl),
                            preserve_review=getattr(self, 'preserve_review', False))
            else:
                reloads = self.reloads if _motors_free_to_touch(kl) else ()
                run_restore(*reloads, self.undo_preflight,
                            preserve_review=getattr(self, 'preserve_review', False))
            raise

    def undo_preflight(self):
        undo = getattr(self.guard, 'undo_preflight', None)
        if undo is not None:
            undo()
        else:
            release_gantry_if_idle(self.kl)

    def clear_mesh(self):
        """A loaded mesh moves Z under every G1: with Z unhomed each move fails, and the Z
        motors would sound in the window. Loaded back after the closing homing; an
        adaptive mesh, no saved profile, is not (the next print makes its own)."""
        kl = self.kl
        mesh = kl.request('objects/query', {'objects': {
            'bed_mesh': ['profile_name', 'profiles', 'mesh_matrix']}})['status'].get('bed_mesh')
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
        if 'bed_mesh' in self.settings:
            name = bed_mesh_state(mesh)
            if name is None:
                raise SystemExit('Cannot confirm [bed_mesh] status. Check Klipper before retrying. '
                                 'Nothing moved.')
        else:
            name = active_bed_mesh(mesh)
        if not name:
            return
        raw_name = mesh.get('profile_name') or ''
        saved = bool(raw_name) and raw_name in (mesh.get('profiles') or {})
        if saved:
            reload_mesh = lambda: kl.gcode('BED_MESH_PROFILE LOAD="%s"' % name)
            reload_mesh._applied_key = 'bed_mesh'
            self.reloads.append(reload_mesh)
        else:
            reload_mesh = None
            print('note: the bed mesh %s is no saved profile: cleared for the run, not loaded back'
                  % name)
        self._applied['bed_mesh'] = {
            'changed': True,
            'summary': 'bed_mesh %r cleared' % name,
            'check': 'BED_MESH_PROFILE LOAD=%s' % name if saved
                     else 're-calibrate bed_mesh (%s had no saved profile)' % name,
            'ours': lambda state: state['mesh'] == '',
            'prior': lambda state: state['mesh'] == name,
            'restore': reload_mesh,
            'taken': lambda state: 'bed_mesh (%s)' % (state['mesh'] or 'unconfirmed'),
        }
        kl.gcode('BED_MESH_CLEAR')

    @staticmethod
    def _is_lost_reply(exc: BaseException) -> bool:
        return (isinstance(exc, (KlippyDisconnected, TimeoutError, OSError))
                or (isinstance(exc, KlippyError) and 'timed out' in str(exc).lower()))

    def _clear_prepared_move(self):
        self._prepared_xy = None
        self._prepared_script = None
        if getattr(self.kl, '_prepared_rail_move', None) is self:
            self.kl._prepared_rail_move = None

    def begin_move(self, target_xy: 'tuple[float, float]'):
        self._in_flight_xy = target_xy
        self._reply_lost = False
        self._lost_reason = ''

    def confirm_move(self, target_xy: 'tuple[float, float]'):
        self._expected_xy = target_xy
        self._in_flight_xy = None
        if self._prepared_xy == target_xy:
            self._clear_prepared_move()

    def abort_move(self, exc: BaseException):
        self._clear_prepared_move()
        if self._is_lost_reply(exc):
            self._reply_lost = True
            self._lost_reason = ' '.join(str(exc).split())
        elif not _is_stop(exc):
            self._in_flight_xy = None

    def begin_prepared_move(self):
        if self._prepared_xy is not None:
            self.begin_move(self._prepared_xy)

    def confirm_prepared_move(self):
        if self._in_flight_xy is not None:
            self.confirm_move(self._in_flight_xy)
        self._clear_prepared_move()

    def abort_prepared_move(self, exc: BaseException):
        self.abort_move(exc)

    def _record_home_changes(self):
        target_accel = float('%.3f' % (self.asked / self.k))
        prior_accel = float(self.limits['max_accel'])
        prior_abs = bool(self.limits.get('absolute_coordinates', True))
        self._applied['absolute_coordinates'] = {
            'changed': not prior_abs,
            'summary': 'coordinate mode G90 (was G91)',
            'check': 'coordinate mode (G90/G91)',
            'ours': lambda state: bool(state['limits']['absolute_coordinates']) is True,
            'prior': lambda state: bool(state['limits']['absolute_coordinates']) is prior_abs,
            'restore': (lambda: self.kl.gcode('G91')) if not prior_abs else None,
            'taken': lambda state: 'coordinate mode (G91)',
        }
        self._applied['max_accel'] = {
            'changed': not math.isclose(target_accel, prior_accel, rel_tol=0.0, abs_tol=1e-3),
            'summary': 'M204 acceleration %g (was %g)' % (target_accel, prior_accel),
            'check': 'M204 acceleration',
            'ours': lambda state: math.isclose(float(state['limits']['max_accel']), target_accel,
                                               rel_tol=0.0, abs_tol=1e-2),
            'prior': lambda state: math.isclose(float(state['limits']['max_accel']), prior_accel,
                                                rel_tol=0.0, abs_tol=1e-2),
            'restore': lambda: self.kl.gcode('M204 S%s' % self.limits['max_accel']),
            'taken': lambda state: 'M204 acceleration (%g)' % state['limits']['max_accel'],
        }

    def home(self):
        """G28 on the accel the run found, as the closing one: a homing takes the
        toolhead's, and a sensorless one was tuned on that, not on the run's M204; then
        the run's to the center. The run's freed limits are not in force here (prepare,
        rehome): a sensorless homing with the input shaper off stopped early on the
        second touch (#164)."""
        center = [at - origin for at, origin in zip(self.hw.center, self.origin)]
        target_xy = (round(center[0], 3), round(center[1], 3))
        refuse_blind_z_hop(self.kl, self.settings)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        self._clear_prepared_move()
        self._record_home_changes()
        self.begin_move(target_xy)
        try:
            home_xy(self.kl, 'M204 S%s\nG28 X Y\nG90\nM204 S%.3f\nG1 X%.3f Y%.3f F%d\nM400'
                    % (self.limits['max_accel'], self.asked / self.k, center[0], center[1],
                       APPROACH_FEED))
        except BaseException as exc:
            self.abort_move(exc)
            raise
        self.confirm_move(target_xy)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)

    def __call__(self, direction: int, travel: float):
        """Before each attempt: the guard, the G-code offset in force (a SET_GCODE_OFFSET
        mid-run moves every G1 by it), a re-home after a failed attempt, then the head to
        the start of this move. A repeat from where the last move ended would run no distance (Klipper
        skips it) and the window would land on the standstill."""
        self.guard.check()
        if not self.stumbled:
            self.failures = 0
        self.origin = self.offset()
        if self.stumbled:
            self.rehome()
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        start, _ = self.ends(travel, direction)
        target_xy = (round(start[0], 3), round(start[1], 3))
        self._clear_prepared_move()
        self.begin_move(target_xy)
        try:
            self.kl.gcode('M204 S%.3f\nG1 X%.3f Y%.3f F%d\nM400'
                          % (self.asked / self.k, start[0], start[1], APPROACH_FEED))
        except BaseException as exc:
            self.abort_move(exc)
            raise
        self.confirm_move(target_xy)

    def script(self, distance: float, speed: float, accel: float) -> str:
        _, end = self.ends(abs(distance), 1 if distance > 0 else -1)
        cmd = 'G1 X%.3f Y%.3f F%.3f' % (end[0], end[1], speed / self.k * 60)
        self._prepared_xy = (round(end[0], 3), round(end[1], 3))
        self._prepared_script = cmd
        self.kl._prepared_rail_move = self
        return cmd

    def failed(self, error: Exception):
        """After a failed attempt the next move starts from a fresh homing, up to
        FAILED_IN_A_ROW attempts in a row: a cause that fails every move would re-home
        before each one to the end of the run. A move that needs an axis homed stops the
        run at once, as a shutdown does: X or Y lost (M84, a failed G28), or Z (a mesh or
        [z_thermal_adjust] lifts it under the moves)."""
        why = ' '.join(str(error).split())
        if self._reply_lost:
            raise RunStopped('last move completion unconfirmed (%s); stopping without re-homing'
                             % (self._lost_reason or why)) from error
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        # the display shows 'FAIL ' and the first characters of these (failure_display)
        if not set('xy') <= set(self.kl.homed_axes()):
            raise GantryUnhomed('home X and Y again: they lost their homing mid-run (%s), so the run '
                                'stopped; the X/Y motors are off%s' % (why, self.resync))
        if 'Must home axis first' in str(error):
            raise GantryUnhomed('home all axes (G28), then retry: a move needs Z homed (%s), so the '
                                'run stopped; the X/Y motors are off%s' % (why, self.resync))
        self.failures += 1
        if self.failures >= FAILED_IN_A_ROW:
            raise RunStopped('fix what fails, then run again: %d moves of %s failed in a row, '
                             'the last with: %s. The run stopped rather than re-home before every '
                             'move' % (self.failures, self.motors, why))
        self.stumbled = True

    def rehome(self):
        """G28 on the registers and mode each driver had before the run, then the run's
        own again, on each rail: a sensorless homing on a candidate may stop early or not at
        all, and a rail left on its own registers would play them in the run's place."""
        kl = self.kl
        print('Re-homing on the drivers\' own registers')
        rehome_errors = []
        failed_ids: 'set[int]' = set()
        for drive in self.drives:
            try:
                restore_chopper(kl, drive)
            except KlippyError as failure:
                failed_ids.add(id(drive))
                rehome_errors.append(failure)
        for drive in self.drives:
            try:
                exit_spreadcycle(kl, drive)
            except (KlippyError, GantryUnhomed) as failure:
                failed_ids.add(id(drive))
                rehome_errors.append(failure)
        for drive in self.drives:
            try:
                confirm_home_registers(kl, drive)
                if id(drive) not in failed_ids:
                    drive._active_chopper = tmc.baseline_chopper(
                        drive.baseline, default=drive.driver.default).fields()
                    drive._dirty = False
            except (KlippyError, GantryUnhomed) as failure:
                failed_ids.add(id(drive))
                rehome_errors.append(failure)
        for step in self.freed:
            try:
                step()
            except KlippyError as failure:
                rehome_errors.append(failure)
        for key in ('minimum_cruise_ratio', 'speed_factor', 'input_shaper'):
            self._applied.pop(key, None)
        if rehome_errors:
            first = rehome_errors[0]
            if isinstance(first, KlippyError):
                self.stuck(first)
            raise first
        self.home()
        try:
            for drive in self.drives:
                if drive.settled:
                    confirm_home_registers(kl, drive)
            new_freed = []
            free_strokes(kl, self.settings, self.limits, new_freed, self._applied)
            base_count = len(self.restores) - len(self.freed)
            self.restores[base_count:] = new_freed
            self.freed = self.restores[base_count:]
            for drive in self.drives:
                if drive.stealth:
                    field, force, _ = drive.stealth
                    kl.gcode(tmc.set_fields_script(_drive_tmc_stepper(drive), {field: force}))
                    drive._dirty = True
            for rail in self.rails:
                if rail.candidate:
                    set_rail_fields(kl, rail, rail.candidate)
        except KlippyError as failure:
            self.stuck(failure)
        self.stumbled = False

    @staticmethod
    def stuck(failure: KlippyError):
        refuse_after_shutdown(failure)
        # the display shows 'FAIL ' and the first characters of this (failure_display)
        raise RegistersStuck('check the X/Y drivers (DUMP_TMC): a register write around a re-home '
                             'failed (%s), so the run stopped' % ' '.join(str(failure).split()))

    def _query_live_state(self) -> dict:
        kl = self.kl
        limits = live_limits(kl)
        want_mesh = 'bed_mesh' in self.settings or 'bed_mesh' in self._applied
        objects = {'gcode_move': ['gcode_position']}
        if want_mesh:
            objects['bed_mesh'] = ['profile_name', 'mesh_matrix']
        queried = kl.request('objects/query', {'objects': objects})['status']
        gcode_xy = extract_gcode_xy(queried)
        mesh_name = bed_mesh_state(queried.get('bed_mesh')) if want_mesh else ''
        shaper = shaper_freqs(kl) if 'input_shaper' in self._applied else {}
        return {
            'limits': limits,
            'gcode_xy': gcode_xy,
            'mesh': mesh_name,
            'shaper': shaper,
        }

    def _inspect_busy_state(self, state: dict, restored_keys: 'set[str]',
                            ambiguous_keys: 'set[str]' = frozenset()) -> 'tuple[list[str], list[str]]':
        unconfirmed: 'list[str]' = []
        taken: 'list[str]' = []
        live_xy = state.get('gcode_xy')
        if live_xy is None or (self._expected_xy is None and motion_started(self.kl)):
            unconfirmed.append('toolhead position unconfirmed')
        elif (self._expected_xy is not None
              and any(abs(a - b) > 1e-2 for a, b in zip(live_xy, self._expected_xy))):
            taken.append('toolhead position X%.1f Y%.1f' % live_xy)
        want_mesh = 'bed_mesh' in self.settings or 'bed_mesh' in self._applied
        if want_mesh and state['mesh'] is None:
            unconfirmed.append('bed_mesh status unconfirmed')
        elif 'bed_mesh' not in self._applied and 'bed_mesh' in self.settings and state['mesh']:
            taken.append('bed_mesh (%s)' % state['mesh'])
        taken.extend(untouched_limits_taken(self.limits, state['limits'], self._applied))
        for key, item in self._applied.items():
            if key == 'bed_mesh' and state['mesh'] is None:
                continue
            if item.get('restored_in_close') or key in restored_keys:
                if not item['prior'](state):
                    taken.append(item['taken'](state))
            elif key in ambiguous_keys:
                if not (item['prior'](state) or item['ours'](state)):
                    taken.append(item['taken'](state))
            elif not item['ours'](state):
                taken.append(item['taken'](state))
        return unconfirmed, taken

    def _warn_unconfirmed_busy(self, busy: BaseException, left: 'list[str]', checks: 'list[str]',
                               note: str = '', *, raise_exc: bool = True) -> str:
        inv_warn = self._maybe_invalidate_review()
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

    def _warn_unconfirmed_position(self, cause: BaseException | None, after=(),
                                   *, raise_exc: bool = True) -> str:
        for fn in after:
            try:
                fn()
            except BaseException:
                pass
        inv_warn = self._maybe_invalidate_review()
        dirty_drives = [drive for drive in self.drives if getattr(drive, '_dirty', False)]
        changed_items = [item for item in self._applied.values() if item['changed']]
        left = [item['summary'] for item in changed_items]
        checks = [item['check'] for item in changed_items]
        if dirty_drives:
            names = ', '.join(drive.stepper for drive in dirty_drives)
            left.append('TMC registers/mode on ' + names)
            checks.append('DUMP_TMC on ' + names)
        checks_text = ', '.join(dict.fromkeys(checks)) or 'printer settings and position'
        left_text = ', '.join(dict.fromkeys(left)) or 'temporary tuning settings'
        reason = self._lost_reason or (' '.join(str(cause).split()) if cause else 'reply not received')
        warning = ('check %s: last move completion unconfirmed (%s); '
                   'left changed by Chopper: %s. This run cannot be saved'
                   % (checks_text, reason, left_text))
        if inv_warn:
            warning = '%s (%s)' % (warning, inv_warn)
        if not raise_exc:
            return warning
        _log_restore(warning)
        try:
            Screen(self.kl, False).tell(warning)
        except Exception:
            pass
        raise RunStopped(warning) from cause

    def _classify_dirty_drive_on_busy(self, drive: Hardware) -> 'tuple[str, str]':
        if untouched_autotune(drive):
            drive._dirty = False
            return 'clean', ''
        baseline_fields = tmc.baseline_chopper(
            drive.baseline, default=drive.driver.default).fields()
        trial_fields = expected_trial_chopper(drive)
        live = live_chopper(self.kl, drive.stepper, drive.driver, tmc_stepper=_drive_tmc_stepper(drive))
        if live is None:
            return 'uncertain', 'could not confirm live CHOPCONF on %s' % drive.stepper
        st = (live_stealth(self.kl, drive.stepper, drive.driver, tmc_stepper=_drive_tmc_stepper(drive))
              if drive.driver.spreadcycle_switch else False)
        if drive.driver.spreadcycle_switch and st is None and drive.stealth:
            return 'uncertain', 'could not confirm live driver mode on %s' % drive.stepper
        if live == baseline_fields:
            if drive.stealth:
                if st is True:
                    drive._dirty = False
                    return 'clean', ''
                if st is False:
                    return 'ours_mode_only', ''
                return 'uncertain', 'could not confirm live driver mode on %s' % drive.stepper
            if st is True:
                return 'taken', 'TMC mode on %s' % drive.stepper
            drive._dirty = False
            return 'clean', ''
        if live != trial_fields:
            return 'taken', 'TMC registers on %s' % drive.stepper
        if st is True:
            return 'taken', 'TMC mode on %s' % drive.stepper
        return 'ours', ''

    def _restore_on_busy(self, busy: BaseException, after=(), *,
                         raise_on_unconfirmed: bool = True) -> str:
        if self._reply_lost or self._in_flight_xy is not None:
            return self._warn_unconfirmed_position(
                busy, after=after, raise_exc=raise_on_unconfirmed)
        for fn in after:
            try:
                fn()
            except BaseException:
                pass
        inv_warn = self._maybe_invalidate_review()
        if inv_warn:
            _log_restore('WARNING: ' + inv_warn)
            try:
                Screen(self.kl, False).tell('WARNING: ' + inv_warn)
            except Exception:
                pass
        dirty_drives = [drive for drive in self.drives if getattr(drive, '_dirty', False)]
        changed_items = [item for item in self._applied.values()
                         if item['changed'] and not item.get('restored_in_close')]
        if not self._applied and not dirty_drives:
            return inv_warn if not raise_on_unconfirmed else ''
        try:
            state = self._query_live_state()
        except (KlippyError, OSError, TimeoutError, KeyError, TypeError) as failure:
            left = [item['summary'] for item in changed_items]
            checks = [item['check'] for item in changed_items]
            if dirty_drives:
                names = ', '.join(drive.stepper for drive in dirty_drives)
                left.append('TMC registers/mode on ' + names)
                checks.append('DUMP_TMC on ' + names)
            return self._warn_unconfirmed_busy(
                busy, left, checks, 'could not read live state: %s' % failure,
                raise_exc=raise_on_unconfirmed)

        restored_keys: 'set[str]' = set()
        ambiguous_keys: 'set[str]' = set()
        unconfirmed_notes, taken_by_print = self._inspect_busy_state(
            state, restored_keys, ambiguous_keys)
        still_chopper = [
            (key, item) for key, item in self._applied.items()
            if not item.get('restored_in_close') and item['changed']
            and ((key == 'bed_mesh' and state['mesh'] is None) or item['ours'](state))
        ]
        errors: 'list[str]' = []
        left: 'list[str]' = []
        checks: 'list[str]' = []

        def warn_remaining(rem_drives: 'list[Hardware]', rem_items, latest_state,
                           unconf: 'list[str]', taken: 'list[str]',
                           extra_notes: 'list[str] | tuple[str, ...]' = ()) -> str:
            if rem_drives:
                names = ', '.join(d.stepper for d in rem_drives)
                left.append('TMC registers/mode on ' + names)
                checks.append('DUMP_TMC on ' + names)
            for rem_key, rem in rem_items:
                if (latest_state is None
                        or (rem_key == 'bed_mesh' and latest_state['mesh'] is None)
                        or rem['ours'](latest_state)):
                    left.append(rem['summary'])
                    checks.append(rem['check'])
            notes = list(errors)
            notes.extend(unconf)
            if taken:
                notes.append('print already set ' + ', '.join(dict.fromkeys(taken)))
            notes.extend(extra_notes)
            if left or errors:
                return self._warn_unconfirmed_busy(
                    busy, left, checks, '; '.join(dict.fromkeys(n for n in notes if n)),
                    raise_exc=raise_on_unconfirmed)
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
            return warn_remaining(dirty_drives, still_chopper, state,
                                  unconfirmed_notes, taken_by_print)

        drives_to_restore: 'list[tuple[Hardware, str]]' = []
        unconfirmed_drives: 'list[Hardware]' = []
        drive_notes: 'list[str]' = []
        for idx, drive in enumerate(dirty_drives):
            kind, reason = self._classify_dirty_drive_on_busy(drive)
            if kind in ('ours', 'ours_mode_only'):
                drives_to_restore.append((drive, kind))
            elif kind == 'taken':
                taken_by_print.append(reason)
                if drive.stealth and reason.startswith('TMC registers'):
                    unconfirmed_drives.append(drive)
                unconfirmed_drives.extend(dirty_drives[idx + 1:])
                break
            elif kind == 'uncertain':
                unconfirmed_drives.append(drive)
                if reason:
                    drive_notes.append(reason)

        if taken_by_print or unconfirmed_drives:
            seen_ids = {id(x) for x, _ in drives_to_restore}
            pending_drives = [d for d, _ in drives_to_restore] + [
                d for d in unconfirmed_drives if id(d) not in seen_ids
            ]
            return warn_remaining(pending_drives, still_chopper, state,
                                  [], taken_by_print, extra_notes=drive_notes)

        need_recheck = bool(dirty_drives)
        for idx, (drive, kind) in enumerate(drives_to_restore):
            if len(dirty_drives) > 1 or idx > 0:
                now_kind, now_reason = self._classify_dirty_drive_on_busy(drive)
                need_recheck = True
                if now_kind == 'clean':
                    continue
                if now_kind not in ('ours', 'ours_mode_only'):
                    rem_drives = ([drive] if now_kind == 'uncertain' else []) + [
                        d for d, _ in drives_to_restore[idx + 1:]
                    ]
                    latest, u_now, t_now = reprobe_state()
                    if now_kind == 'taken':
                        t_now.append(now_reason)
                    return warn_remaining(
                        rem_drives, still_chopper, latest, u_now, t_now,
                        extra_notes=(now_reason,) if now_kind != 'taken' and now_reason else (),
                    )
                kind = now_kind
            latest, u_now, t_now = reprobe_state()
            if latest is None or u_now or t_now:
                return warn_remaining([d for d, _ in drives_to_restore[idx:]],
                                      still_chopper, latest, u_now, t_now)
            need_recheck = True
            try:
                if kind == 'ours':
                    restore_chopper(self.kl, drive)
                    drive._active_chopper = tmc.baseline_chopper(
                        drive.baseline, default=drive.driver.default).fields()
                    if drive.stealth and not untouched_autotune(drive):
                        mode_kind, mode_reason = self._classify_dirty_drive_on_busy(drive)
                        latest_mode, u_mode, t_mode = reprobe_state()
                        if mode_kind == 'clean':
                            if latest_mode is None or u_mode or t_mode:
                                return warn_remaining([d for d, _ in drives_to_restore[idx + 1:]],
                                                      still_chopper, latest_mode, u_mode, t_mode)
                            continue
                        if mode_kind != 'ours_mode_only' or latest_mode is None or u_mode or t_mode:
                            if mode_kind == 'taken':
                                t_mode.append(mode_reason)
                            return warn_remaining(
                                [drive, *[d for d, _ in drives_to_restore[idx + 1:]]],
                                still_chopper, latest_mode, u_mode, t_mode,
                                extra_notes=(mode_reason,) if mode_kind == 'uncertain' and mode_reason else (),
                            )
                exit_spreadcycle(self.kl, drive)
                if drive.settled and kind == 'ours':
                    confirm_home_registers(self.kl, drive)
                drive._dirty = False
            except BaseException as failure:
                if _is_stop(failure):
                    raise
                errors.append(str(failure))
                left.append('TMC registers/mode on ' + drive.stepper)
                checks.append('DUMP_TMC on ' + drive.stepper)
                if self._is_lost_reply(failure):
                    latest, u_now, t_now = reprobe_state()
                    return warn_remaining([d for d, _ in drives_to_restore[idx + 1:]],
                                          still_chopper, latest, u_now, t_now)

        restored_items = []
        for idx, (key, item) in enumerate(still_chopper):
            if item['restore'] is None:
                left.append(item['summary'])
                checks.append(item['check'])
                continue
            if need_recheck:
                latest, u_now, t_now = reprobe_state()
                if latest is None or u_now or t_now:
                    return warn_remaining([], still_chopper[idx:], latest, u_now, t_now)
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
                if self._is_lost_reply(failure):
                    latest, u_now, t_now = reprobe_state()
                    return warn_remaining([], still_chopper[idx + 1:], latest, u_now, t_now)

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
            return self._warn_unconfirmed_busy(
                busy, left, checks, '; '.join(errors), raise_exc=raise_on_unconfirmed)
        self._applied.clear()
        self.restores.clear()
        self.reloads.clear()
        self.freed.clear()
        return inv_warn if not raise_on_unconfirmed else ''

    def restore(self, *after, banner: 'str | None' = None, hold=None):
        orig_flying = sys.exc_info()[1]
        flying = orig_flying
        detected_hot = None
        if not self._reply_lost and not isinstance(flying, DriverTooHot):
            check_thermal = getattr(self.guard, 'check_thermal', None)
            if check_thermal is not None:
                try:
                    check_thermal()
                except DriverTooHot as hot_now:
                    detected_hot = hot_now
                    flying = hot_now
                except BaseException as exc:
                    if _is_stop(exc):
                        raise
        if isinstance(flying, DriverTooHot):
            printing = isinstance(orig_flying, PrinterBusy)
            busy_err = ''
            if not printing and hasattr(self.kl, 'is_printing'):
                try:
                    printing = self.kl.is_printing() is not False
                except BaseException as exc:
                    if _is_stop(exc):
                        raise
                    printing = True
                    busy_err = ' '.join(str(exc).split())
            if printing:
                if hold is None:
                    hold = _SigtermHold()
                hold.hold()
                normal_return = False
                try:
                    extra = self._restore_on_busy(
                        flying, after=after, raise_on_unconfirmed=False)
                    updated = finalize_thermal_stop(
                        self.kl, flying, busy=not busy_err, busy_error=busy_err,
                        extra_notes=(extra,) if extra else ())
                    if updated is not flying or detected_hot is not None:
                        raise updated from (orig_flying if detected_hot is not None else flying)
                    normal_return = True
                    return False
                finally:
                    hold.release(normal_return, flying)
        if self._reply_lost:
            if hold is None:
                hold = _SigtermHold()
            hold.hold()
            normal_return = False
            try:
                self._warn_unconfirmed_position(flying, after=after)
                normal_return = True
                return False
            finally:
                hold.release(normal_return, flying)
        busy = flying if isinstance(flying, PrinterBusy) else None
        detected_here = False
        if busy is None and hasattr(self.kl, 'is_printing'):
            try:
                if self.kl.is_printing():
                    busy = PrinterBusy('final homing skipped; leaving the motors to the print')
                    detected_here = True
            except BaseException as exc:
                if _is_stop(exc):
                    raise
        if busy is not None:
            if hold is None:
                hold = _SigtermHold()
            hold.hold()
            normal_return = False
            try:
                self._restore_on_busy(busy, after=after)
                normal_return = True
                if detected_here and flying is None:
                    raise busy
                return False
            finally:
                hold.release(normal_return, flying)
        # Restore the motion limits before homing and reload the bed mesh afterwards,
        # checking before every printer-modifying step whether a print job took over.
        if hold is None:
            hold = _SigtermHold()
        hold.hold()
        normal_return = False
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

        failed_drive_ids: 'set[int]' = set()
        driver_steps = []
        for drive in self.drives:
            def restore_drive_chopper(drive=drive):
                if not guard_print():
                    return
                try:
                    restore_chopper(self.kl, drive)
                    drive._active_chopper = tmc.baseline_chopper(
                        drive.baseline, default=drive.driver.default).fields()
                except BaseException:
                    failed_drive_ids.add(id(drive))
                    raise
            driver_steps.append(restore_drive_chopper)
        for drive in self.drives:
            def restore_drive_mode(drive=drive):
                if not guard_print():
                    return
                try:
                    exit_spreadcycle(self.kl, drive)
                except BaseException:
                    failed_drive_ids.add(id(drive))
                    raise
            driver_steps.append(restore_drive_mode)
        for drive in self.drives:
            def confirm_drive(drive=drive):
                if not guard_print():
                    return
                if drive.settled:
                    try:
                        confirm_home_registers(self.kl, drive)
                    except BaseException:
                        failed_drive_ids.add(id(drive))
                        raise
                if id(drive) not in failed_drive_ids:
                    drive._dirty = False
            driver_steps.append(confirm_drive)

        limit_steps = []
        for fn in self.restores:
            key = getattr(fn, '_applied_key', None)

            def run_limit(fn=fn, key=key):
                if not guard_print():
                    return
                fn()
                if key and key in self._applied:
                    self._applied[key]['restored_in_close'] = True
            limit_steps.append(run_limit)

        reload_steps = []
        for fn in self.reloads:
            key = getattr(fn, '_applied_key', None)

            def run_reload(fn=fn, key=key):
                if not guard_print():
                    return
                fn()
                if key and key in self._applied:
                    self._applied[key]['restored_in_close'] = True
            reload_steps.append(run_reload)

        pre_home_thermal = getattr(self.guard, 'check_thermal', None)
        pre_home = (lambda _kl: pre_home_thermal()) if pre_home_thermal is not None else None
        home_target = self._closing_home_target()
        try:
            try:
                result = run_restore(*driver_steps, *limit_steps, home=home_target,
                                     after=(*reload_steps, *after), resync=self.resync,
                                     before_home=pre_home, banner=banner, hold=hold,
                                     finalize_hot=lambda: mid_busy[0] is None,
                                     flying_override=detected_hot,
                                     preserve_review=getattr(self, 'preserve_review', False))
            except DriverTooHot as hot_from_restore:
                flying = flying if isinstance(flying, DriverTooHot) else hot_from_restore
                if mid_busy[0] is not None:
                    extra = self._restore_on_busy(
                        mid_busy[0], after=after, raise_on_unconfirmed=False)
                    updated = finalize_thermal_stop(
                        self.kl, flying, busy=True, extra_notes=(extra,) if extra else ())
                    if updated is not flying or detected_hot is not None or flying is hot_from_restore:
                        raise updated from (orig_flying if not isinstance(orig_flying, DriverTooHot) else flying)
                    normal_return = True
                    return False
                raise
            except PrinterBusy as late_busy:
                chosen_busy = mid_busy[0] or late_busy
                self._restore_on_busy(chosen_busy, after=())
                if flying is None:
                    raise chosen_busy
                normal_return = True
                return False
            if mid_busy[0] is not None or not result:
                if mid_busy[0] is not None:
                    if isinstance(flying, DriverTooHot):
                        extra = self._restore_on_busy(
                            mid_busy[0], after=after, raise_on_unconfirmed=False)
                        updated = finalize_thermal_stop(
                            self.kl, flying, busy=True, extra_notes=(extra,) if extra else ())
                        if updated is not flying or detected_hot is not None:
                            raise updated from (orig_flying if detected_hot is not None else flying)
                        normal_return = True
                        return False
                    self._restore_on_busy(mid_busy[0], after=())
                    if flying is None:
                        raise mid_busy[0]
                    normal_return = True
                    return False
            if detected_hot is not None:
                raise detected_hot from orig_flying
            normal_return = True
            return result
        finally:
            hold.release(normal_return, flying)

    def _closing_home_target(self):
        return self.kl


STREAM_PROBE_MIN_RATIO = 2.0
STREAM_PROBE_HZ_RANGE = (200.0, 20000.0)


def _live_gcode_speed(kl: Klippy) -> 'float | None':
    """Query modal G-code feedrate (`gcode_move.speed`) separately from classic live_limits()."""
    try:
        gm = kl.request('objects/query', {'objects': {'gcode_move': ['speed']}})[
            'status'
        ].get('gcode_move') or {}
    except (KlippyError, OSError, TimeoutError, KeyError, TypeError):
        return None
    spd = gm.get('speed')
    if isinstance(spd, (int, float)) and math.isfinite(spd) and spd > 0.0:
        return float(spd)
    return None


class GenericCarriageMove(RailMove):
    """Single-axis guarded motion for generic_cartesian carriages (single, coupled rail,
    idex_primary, idex_dual).

    Uses CHOPPER_GUARD_HOME for homing, reads IDEX parked carriage coordinates after G28
    solely via SET_DUAL_CARRIAGE MODE=PRIMARY without G1, verifies continuous X/Y motor
    holding from homing through every CHOPPER_GUARD_MOVE and before closing G28, preserves
    Klipper's native motor_off state on firmware G28 errors without touching Z, and runs a
    stream liveness probe before measurements begin.
    """

    def __init__(self, kl: Klippy, hw: Hardware, args):
        from . import groups

        self.kl, self.hw = kl, hw
        self.rails = [hw]
        self.settings = settings = kl.settings()
        self.target = hw.generic_target
        self.plan_ctx = hw.generic_plan
        if self.target is None or self.plan_ctx is None:
            raise groups.GenericCartesianMotionBlocked(
                'generic_cartesian motion requires a resolved GenericMotionPlan'
            )
        refuse_rail_run(kl, args.csv, args.dry_run)

        self.carriage = hw.carriage
        self.axis_name = hw.axis_name
        self.axis_idx = 'xy'.index(self.axis_name)
        self.other_idx = 1 - self.axis_idx
        self.k = float(self.target.kin_scale)
        self.unit = (1.0, 0.0) if self.axis_idx == 0 else (0.0, 1.0)
        self.vec = (self.k, 0.0) if self.axis_idx == 0 else (0.0, self.k)

        lo, hi = self.target.axis_range
        self.axis_range = (float(lo), float(hi))
        other_end = float(self.target.other_axis_endstop)
        self._stationary_gcode_coord = other_end
        self.bed = (
            [(lo, hi), (other_end, other_end)]
            if self.axis_idx == 0
            else [(other_end, other_end), (lo, hi)]
        )
        edge = max(EDGE_MM, EDGE_SHARE * (hi - lo))
        self.edges = [edge, 0.0] if self.axis_idx == 0 else [0.0, edge]
        avail_half = (hi - lo) / 2.0 - edge
        if not (avail_half > 0.0):
            raise groups.GenericCartesianMotionBlocked(
                'CARRIAGE=%s safe range [%g, %g] mm is too narrow after keeping %g mm edge margins '
                'on generic_cartesian'
                % (self.carriage, lo, hi, edge)
            )
        self.limit = 2.0 * self.k * avail_half

        status = kl.request('objects/query', {'objects': {
            'toolhead': ['homed_axes'],
            'bed_mesh': ['profile_name', 'profiles', 'mesh_matrix'],
        }})['status']
        self.homed = status['toolhead']['homed_axes']
        self.origin = self.offset()
        raw_mesh = status.get('bed_mesh')
        if 'bed_mesh' in settings and bed_mesh_state(raw_mesh) is None:
            raise SystemExit('Cannot confirm [bed_mesh] status. Check Klipper before retrying. '
                             'Nothing moved.')
        self.mesh = raw_mesh or {}
        self.limits = live_limits(kl)
        self.per_axis, self.per_axis_source = (
            (config_limits(settings, 'cartesian'), 'by config')
            if args.dry_run
            else (axis_limits(kl, 'cartesian'), 'now')
        )
        self.caps = velocity_caps(
            'cartesian', self.vec, self.limits['max_velocity'], self.per_axis
        )
        self.cap = belt_cap(self.caps)
        self.speed_cap = int(math.floor(self.cap + 1e-6))
        self.asked = self.k * (hw.max_accel / 10.0)
        self.guard = None
        self.stumbled = False
        self.failures = 0
        self.restores, self.reloads, self.freed = [], [], []
        self._applied = {}
        self._expected_xy = None
        self._prepared_xy = None
        self._prepared_script = None
        self._prepared_token = None
        self._in_flight_xy = None
        self._reply_lost = False
        self._lost_reason = ''
        self.preserve_review = bool(getattr(args, 'preserve_review', False))
        groups.reject_generic_moonraker_url_secrets(getattr(args, 'url', None))
        norm_url = groups.normalize_moonraker_url(getattr(args, 'url', None))
        self._moonraker_url = (
            norm_url if norm_url != groups.DEFAULT_MOONRAKER_URL else None
        )
        raw_sock = getattr(args, 'socket', None)
        self._explicit_socket = (
            str(raw_sock).strip()
            if isinstance(raw_sock, str) and raw_sock.strip()
            else None
        )
        self._preflight_done = False
        self._expected_hex = self.plan_ctx.expected_xy_hex
        self._idex_primary: 'dict[str, str]' = {}
        self._idex_parked: 'dict[str, float]' = {}
        self._holding_lost = False
        self._holding_reason = ''
        self._firmware_g28_motor_off = False
        self._firmware_g28_reason = ''
        self._initial_homed = False
        self._strokes_freed = False
        self.stream_hz: 'float | None' = None

    def _approach_feed(self) -> float:
        return min(float(APPROACH_FEED), float(self.limits['max_velocity']) * 60.0)

    def accel(self, asked: 'float | None', top: float, cruise: float) -> float:
        from . import groups

        max_head_accel = float(self.hw.max_accel)
        ceiling = self.k * max_head_accel
        if asked is not None:
            if asked > ceiling + 1e-6:
                cap_disp = '%g' % (math.floor(ceiling) if ceiling >= 1.0 else round(ceiling, 3))
                raise groups.GenericCartesianMotionBlocked(
                    'lower ACCEL= to %s or less (or raise max_accel to %d): CARRIAGE=%s '
                    '(kinematic scale %g) needs %.0f mm/s2 head acceleration for ACCEL=%g, '
                    'above max_accel %.0f. Nothing was moved'
                    % (
                        cap_disp,
                        math.ceil(asked / self.k),
                        self.carriage,
                        self.k,
                        asked / self.k,
                        asked,
                        max_head_accel,
                    )
                )
        else:
            def fits(value):
                return travel_for(top, self.reach(value), cruise) <= self.limit

            default_head = max_head_accel / 10.0
            asked = self.k * default_head
            if not fits(asked):
                start_step = max(100, int(math.ceil(default_head / 100.0)) * 100)
                head_choice = next(
                    (
                        float(head_a)
                        for head_a in range(start_step, int(max_head_accel) + 1, 100)
                        if fits(self.k * head_a)
                    ),
                    max_head_accel,
                )
                asked = self.k * head_choice
        self.asked = asked
        return self.reach(asked)

    @property
    def motors(self) -> str:
        return 'carriage ' + self.carriage

    def course(self) -> str:
        peer_note = (
            ' (peer %s parked INACTIVE)' % self.target.peer_carriage
            if self.target.peer_carriage
            else ''
        )
        return 'along %s on carriage %s%s' % (
            self.axis_name.upper(),
            self.carriage,
            peer_note,
        )

    def ends(self, travel: float, direction: int) -> 'list[list[float]]':
        half = travel / (2.0 * self.k)
        center_ax = (self.axis_range[0] + self.axis_range[1]) / 2.0
        out = []
        for sign in (-direction, direction):
            coord = center_ax + sign * half - self.origin[self.axis_idx]
            pair = [self._stationary_gcode_coord, self._stationary_gcode_coord]
            pair[self.axis_idx] = coord
            out.append(pair)
        return out

    def margin(self, travel: float) -> float:
        half = travel / (2.0 * self.k)
        return (self.axis_range[1] - self.axis_range[0]) / 2.0 - half

    def plan(self, moves: 'list[tuple[float, float]]', extension: 'int | None' = None):
        from . import groups

        hw = self.hw
        speeds = [speed for speed, _ in moves]
        try:
            refuse_cut(self.caps, max(speeds), 'carriage ' + self.carriage)
        except SystemExit as exc:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
        print(
            'Carriage %s (%s) uses %d TMC%s driver%s (%s) %s; '
            'guarded single-axis moves via CHOPPER_GUARD_MOVE, accelerometer %s'
            % (
                self.carriage,
                hw.group_key,
                len(hw.rail),
                hw.driver.name,
                's' if len(hw.rail) > 1 else '',
                ', '.join(drive.stepper for drive in hw.rail),
                self.course(),
                hw.accel_chip,
            )
        )
        low, high = min(speeds), max(speeds)
        print(
            '  head: F%s for %s mm/s of motor, M204 S%.0f for %.0f mm/s2%s'
            % (
                '%.0f' % (low / self.k * 60)
                + ('-%.0f' % (high / self.k * 60) if high > low else ''),
                '%g' % low + ('-%g' % high if high > low else ''),
                self.asked / self.k,
                self.asked,
                self.per_axis_cut(),
            )
        )
        print(
            '  safe %s range [%.1f, %.1f] mm (edge margin %.1f mm); '
            'max_velocity %g caps speed at %.0f mm/s'
            % (
                self.axis_name.upper(),
                self.axis_range[0],
                self.axis_range[1],
                self.edges[self.axis_idx],
                self.limits['max_velocity'],
                self.cap,
            )
        )
        if extension:
            print('  a curve still rising at the top extends the scan up to %d mm/s' % extension)
        self.conditions(*max(moves, key=lambda move: move[1]))

    def manifest_fields(self) -> dict:
        from . import groups

        grp = self.target.group
        fields = {
            'motion': 'generic_carriage',
            'group_key': grp.group_key,
            'carriage': self.carriage,
            'carriages': list(grp.carriages),
            'peer_carriages': list(grp.peer_carriages),
            'group_kind': grp.kind,
            'steppers': [drive.stepper for drive in self.hw.rail],
            'tmc_sections': [drive.tmc_section for drive in self.hw.rail],
            'tmc_steppers': [drive.tmc_stepper for drive in self.hw.rail],
            'kin_coeffs': {
                drv.stepper_section: [[c_name, float(c_val)] for c_name, c_val in drv.kin_coeffs]
                for drv in grp.drivers
            },
            'hardware_binding': groups.extract_group_hardware_binding(
                self.settings, grp, self.plan_ctx.raw_config
            ),
            'raw_hardware_binding': groups.raw_group_explicit_options(
                self.plan_ctx.raw_config, grp
            ),
            'vector': list(self.vec),
            'head_accel': round(self.asked / self.k, 3),
            'edges': self.edges,
            'axis_safe_range': [round(self.axis_range[0], 3), round(self.axis_range[1], 3)],
            'noise_floor': 'motors holding',
        }
        if self._moonraker_url:
            fields['moonraker_url'] = self._moonraker_url
        if self._explicit_socket:
            fields['explicit_socket'] = self._explicit_socket
        if self.hw.driver.has_tpfd:
            fields['rail_tpfd'] = {
                drive.stepper: (drive.baseline or {}).get('tpfd', self.hw.driver.default.tpfd)
                for drive in self.hw.rail
            }
        return fields

    def _query_guard_bundle(self) -> dict:
        return self.kl.request('objects/query', {
            'objects': {
                'chopper_autotune_guard': None,
                'toolhead': ['homed_axes', 'position'],
                'gcode_move': [
                    'homing_origin',
                    'position',
                    'gcode_position',
                    'speed_factor',
                    'absolute_coordinates',
                ],
                'stepper_enable': ['steppers'],
            },
        })['status']

    def _abort_on_holding_loss(self, problems) -> None:
        detail = (
            ', '.join(str(p) for p in problems)
            if isinstance(problems, (list, tuple)) and problems
            else (str(problems) if problems else 'X/Y stepper disabled since homing')
        )
        self._holding_lost = True
        self._holding_reason = detail
        self._maybe_invalidate_review()
        raise GantryUnhomed(
            'X/Y continuous holding lost since homing (%s); stopping without move, '
            'final parking, or save. Run a fresh G28 before moving again%s'
            % (detail, self.resync)
        )

    def _require_guard_receipt(self, expected_token: str, expected_op: str, *,
                               require_holding: bool = True) -> dict:
        bundle = self._query_guard_bundle()
        guard = bundle.get('chopper_autotune_guard')
        if not isinstance(guard, dict):
            self._maybe_invalidate_review()
            raise GantryUnhomed(
                'chopper_autotune_guard status unavailable after %s; stopping run' % expected_op
            )
        if (not guard.get('commands_intact')
                or not guard.get('g28_intact')
                or guard.get('dc_intact') is False
                or guard.get('tmc_intact') is False
                or guard.get('modal_intact') is False):
            self._maybe_invalidate_review()
            raise GantryUnhomed(
                'CHOPPER_GUARD, G28, SET_DUAL_CARRIAGE, TMC, or modal handler changed at runtime (%s); '
                'stopping run'
                % (
                    guard.get('g28_reason')
                    or guard.get('dc_reason')
                    or guard.get('tmc_reason')
                    or guard.get('modal_reason')
                    or ', '.join(guard.get('hijacked_commands') or ())
                )
            )
        if guard.get('non_finite'):
            self._maybe_invalidate_review()
            raise GantryUnhomed(
                'non-finite runtime kinematics values detected (%s); stopping run'
                % ', '.join(str(v) for v in guard['non_finite'])
            )
        if guard.get('last_token') != expected_token or guard.get('last_op') != expected_op:
            self._maybe_invalidate_review()
            raise GantryUnhomed(
                'CHOPPER_GUARD_%s receipt mismatch (token %r != %r); command was intercepted'
                % (expected_op.upper(), guard.get('last_token'), expected_token)
            )
        if require_holding and not guard.get('holding_ok'):
            self._abort_on_holding_loss(guard.get('holding_problems'))
        return bundle

    def _check_guard_holding_before_action(self) -> dict:
        bundle = self._query_guard_bundle()
        guard = bundle.get('chopper_autotune_guard')
        if not isinstance(guard, dict) or not guard.get('holding_ok'):
            problems = (guard or {}).get('holding_problems') if isinstance(guard, dict) else None
            self._abort_on_holding_loss(problems)
        return bundle

    def _inspect_home_failure(self, exc: BaseException) -> None:
        refuse_after_shutdown(exc)
        text = ' '.join(str(exc).split())
        if 'continuous holding lost' in text:
            self._abort_on_holding_loss(text)
        all_off = False
        z_unhomed = False
        try:
            bundle = self._query_guard_bundle()
            steppers = (bundle.get('stepper_enable') or {}).get('steppers')
            if isinstance(steppers, dict) and steppers and not any(steppers.values()):
                all_off = True
            homed = (bundle.get('toolhead') or {}).get('homed_axes') or ''
            if 'z' in self.homed and 'z' not in homed:
                z_unhomed = True
        except BaseException as probe_exc:
            if _is_stop(probe_exc):
                raise
        if ('Klipper G28 failure' in text) or all_off or z_unhomed:
            self._firmware_g28_motor_off = True
            self._firmware_g28_reason = text
            self._maybe_invalidate_review()
            raise GantryUnhomed(
                'firmware G28 failed (%s): Klipper disabled all motors (including Z) and '
                'cleared homing; leaving motors untouched — check Z position before continuing'
                % text
            ) from exc

    def _guard_modal_intact(self) -> bool:
        try:
            bundle = self._query_guard_bundle()
            guard = bundle.get('chopper_autotune_guard')
            return isinstance(guard, dict) and guard.get('modal_intact') is not False
        except BaseException as exc:
            if _is_stop(exc):
                raise
            return False

    def _run_guarded_home(self, *, require_holding: bool,
                          set_accel: bool = True,
                          set_g90: bool = True) -> dict:
        refuse_blind_z_hop(self.kl, self.settings)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        tok = uuid4().hex
        self.kl._motion_started = True
        cmd = (
            'CHOPPER_GUARD_HOME TOKEN=%s AXES=xy EXPECTED=%s REQUIRE_HOLDING=%d SET_G90=%d'
            % (
                tok,
                self._expected_hex,
                1 if require_holding else 0,
                1 if set_g90 else 0,
            )
        )
        if set_accel:
            cmd += ' ACCEL=%.3f' % float(self.limits['max_accel'])
        try:
            self.kl.gcode(cmd)
        except BaseException as exc:
            self._inspect_home_failure(exc)
            raise
        return self._require_guard_receipt(tok, 'home', require_holding=True)

    def _activate_idex_carriage(self, carriage: str) -> dict:
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        tok = uuid4().hex
        try:
            self.kl.gcode(
                'CHOPPER_GUARD_ACTIVATE_CARRIAGE TOKEN=%s EXPECTED=%s CARRIAGE=%s'
                % (tok, self._expected_hex, carriage)
            )
        except BaseException as exc:
            if 'continuous holding lost' in str(exc):
                self._abort_on_holding_loss(str(exc))
            raise
        return self._require_guard_receipt(tok, 'activate_carriage', require_holding=True)

    def _measure_idex_parked_positions_without_g1(self, home_bundle: dict) -> dict:
        guard = home_bundle['chopper_autotune_guard']
        dc_info = guard.get('dual_carriage') or {}
        self._idex_primary.clear()
        self._idex_parked.clear()
        if not isinstance(dc_info, dict) or not dc_info:
            return home_bundle

        latest_bundle = home_bundle
        for ax_idx in (0, 1):
            ax_name = 'xy'[ax_idx]
            axis_entries = [
                (c_name, info)
                for c_name, info in dc_info.items()
                if isinstance(info, dict) and info.get('axis') == ax_idx
            ]
            if not axis_entries:
                continue
            current_prim = next(
                (c_name for c_name, info in axis_entries if info.get('mode') == 'PRIMARY'),
                axis_entries[0][0],
            )
            want_primary = self.carriage if ax_idx == self.axis_idx else current_prim
            tracked_coords: 'dict[str, float]' = {}
            for c_name, _info in axis_entries:
                snap = self._activate_idex_carriage(c_name)
                pos = snap['toolhead']['position']
                coord = float(pos[ax_idx])
                if not math.isfinite(coord):
                    self._maybe_invalidate_review()
                    raise GantryUnhomed(
                        'non-finite post-G28 position on carriage %s' % c_name
                    )
                tracked_coords[c_name] = coord
                print(
                    '  IDEX axis %s carriage %s: Klipper-tracked post-G28 coordinate %.3f mm '
                    '(via guarded PRIMARY switch, no G1)'
                    % (ax_name.upper(), c_name, coord)
                )

            latest_bundle = self._activate_idex_carriage(want_primary)
            after_guard = latest_bundle['chopper_autotune_guard']
            after_dc = after_guard.get('dual_carriage') or {}
            homed_now = latest_bundle['toolhead']['homed_axes']
            if not set('xy') <= set(homed_now):
                self._maybe_invalidate_review()
                raise GantryUnhomed(
                    'X/Y homing lost during IDEX carriage activation (homed=%r)' % homed_now
                )
            prim_state = after_dc.get(want_primary) or {}
            if (prim_state.get('mode') != 'PRIMARY'
                    or abs(float(prim_state.get('scale', 0.0)) - 1.0) > 1e-9
                    or abs(float(prim_state.get('offset', 1.0))) > 1e-5):
                self._maybe_invalidate_review()
                raise GantryUnhomed(
                    'carriage %s is not cleanly active in PRIMARY mode after switch (%r)'
                    % (want_primary, prim_state)
                )
            self._idex_primary[ax_name] = want_primary

            if len(axis_entries) > 1:
                peers = [c_name for c_name, _ in axis_entries if c_name != want_primary]
                peer_name = peers[0]
                peer_state = after_dc.get(peer_name) or {}
                peer_coord = tracked_coords[peer_name]
                sdist = prim_state.get('safe_dist')
                if (peer_state.get('mode') != 'INACTIVE'
                        or abs(float(peer_state.get('scale', 1.0))) > 1e-9
                        or abs(float(peer_state.get('tracked_pos', peer_coord + 999.0)) - peer_coord) > 1e-3
                        or sdist is None or not (float(sdist) > 0.0)
                        or abs(tracked_coords[want_primary] - peer_coord) < float(sdist) - 1e-6):
                    self._maybe_invalidate_review()
                    raise GantryUnhomed(
                        'IDEX clearance or INACTIVE park verification failed between %s and %s '
                        'on axis %s'
                        % (want_primary, peer_name, ax_name.upper())
                    )
                self._idex_parked[ax_name] = peer_coord

            if ax_idx == self.axis_idx:
                live_ranges = after_guard.get('kin_ranges') or {}
                if ax_name in live_ranges and len(live_ranges[ax_name]) == 2:
                    r_lo, r_hi = float(live_ranges[ax_name][0]), float(live_ranges[ax_name][1])
                    new_lo = max(self.axis_range[0], r_lo)
                    new_hi = min(self.axis_range[1], r_hi)
                    if not (new_hi - new_lo > 2.0 * self.edges[self.axis_idx]):
                        self._maybe_invalidate_review()
                        raise GantryUnhomed(
                            'live post-G28 IDEX range [%g, %g] on axis %s is narrower than '
                            'required margins'
                            % (new_lo, new_hi, ax_name.upper())
                        )
                    self.axis_range = (new_lo, new_hi)
        return latest_bundle

    def _build_guard_move_cmd(
        self,
        coord: float,
        feed_mm_min: float,
        *,
        wait: bool,
        expected_head_accel: 'float | None' = None,
        set_accel: bool = False,
        check_mcr: bool = False,
    ) -> 'tuple[str, str]':
        tok = uuid4().hex
        accel_val = (
            float(expected_head_accel)
            if expected_head_accel is not None
            else float(self.asked) / self.k
        )
        parts = [
            'CHOPPER_GUARD_MOVE',
            'TOKEN=' + tok,
            'EXPECTED=' + self._expected_hex,
            'CARRIAGE=' + self.carriage,
            'AXIS=' + self.axis_name,
            '%s=%.3f' % (self.axis_name.upper(), coord),
            'F=%.3f' % feed_mm_min,
            'ACCEL=%.3f' % accel_val,
            'SET_ACCEL=%d' % (1 if set_accel else 0),
            'CHECK_MCR=%d' % (1 if check_mcr else 0),
            'BASE_X=0',
            'BASE_Y=0',
            'SPEED_FACTOR=1',
            'WAIT=%d' % (1 if wait else 0),
        ]
        for ax_name in ('x', 'y'):
            if ax_name in self._idex_primary:
                parts.append('PRIMARY_%s=%s' % (ax_name.upper(), self._idex_primary[ax_name]))
            if ax_name in self._idex_parked:
                parts.append('PARKED_%s=%.3f' % (ax_name.upper(), self._idex_parked[ax_name]))
                if ax_name == self.axis_name:
                    parts.append('PEER_POS=%.3f' % self._idex_parked[ax_name])
        return tok, ' '.join(parts)

    def _exec_guard_move(self, coord: float, feed_mm_min: float, *, set_accel: bool = True) -> None:
        if self.guard is not None:
            self.guard.check()
        self._check_guard_holding_before_action()
        check_force_move_xy(self.kl)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        head_accel = float(self.asked) / self.k
        tok, move_cmd = self._build_guard_move_cmd(
            coord,
            feed_mm_min,
            wait=True,
            expected_head_accel=head_accel,
            set_accel=set_accel,
            check_mcr=self._strokes_freed,
        )
        pair = [self._stationary_gcode_coord, self._stationary_gcode_coord]
        pair[self.axis_idx] = coord
        target_xy = (round(pair[0], 3), round(pair[1], 3))
        self._clear_prepared_move()
        self.begin_move(target_xy)
        try:
            self.kl.gcode(move_cmd)
        except BaseException as exc:
            self.abort_move(exc)
            if 'continuous holding lost' in str(exc):
                self._abort_on_holding_loss(str(exc))
            raise
        self.confirm_move(target_xy)
        self._require_guard_receipt(tok, 'move', require_holding=True)

    def home(self):
        self._clear_prepared_move()
        self._record_home_changes()
        req_hold = self._initial_homed
        home_bundle = self._run_guarded_home(require_holding=req_hold)
        self._initial_homed = True
        after_idex = self._measure_idex_parked_positions_without_g1(home_bundle)
        check_force_move_xy(self.kl)
        self.origin = [0.0, 0.0]
        gpos = after_idex['gcode_move']['gcode_position']
        self._stationary_gcode_coord = float(gpos[self.other_idx])
        center_ax = (self.axis_range[0] + self.axis_range[1]) / 2.0
        self._exec_guard_move(center_ax, self._approach_feed(), set_accel=True)
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)

    def probe_stream_liveness(self) -> None:
        """Verify live finite accelerometer streaming with 0 overflows, plausible sample
        rate, non-flatline noise floor, and move/idle AC RMS >= 2.0 before measuring."""
        idle_sec = 0.20
        settle_sec = 0.05
        ov_idle = self.kl.overflows
        try:
            _t0, idle_data = capture_stream(
                self.hw,
                'G4 P%d' % int(round((idle_sec + settle_sec) * 1000)),
                idle_sec,
                self.guard.check,
            )
        except (KlippyError, ValueError, TimeoutError, OSError) as exc:
            refuse_after_shutdown(exc)
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s stream probe failed at standstill on CARRIAGE=%s (%s); '
                'check sensor connection'
                % (self.hw.accel_chip, self.carriage, ' '.join(str(exc).split()))
            ) from exc
        if self.kl.overflows != ov_idle:
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s reported %d overflow(s) during stream probe standstill '
                'on CARRIAGE=%s'
                % (self.hw.accel_chip, self.kl.overflows - ov_idle, self.carriage)
            )
        if (idle_data.ndim != 2 or idle_data.shape[1] != 4
                or len(idle_data) < MIN_STEADY_SAMPLES
                or not np.isfinite(idle_data).all()):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s returned malformed or non-finite samples during stream probe '
                'on CARRIAGE=%s'
                % (self.hw.accel_chip, self.carriage)
            )
        dt_idle = np.diff(idle_data[:, 0])
        span_idle = float(idle_data[-1, 0] - idle_data[0, 0])
        if not (np.all(dt_idle > 0.0) and span_idle > 0.0):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s returned non-monotonic timestamps during stream probe '
                'on CARRIAGE=%s'
                % (self.hw.accel_chip, self.carriage)
            )
        fs_idle = (len(idle_data) - 1) / span_idle
        if not (STREAM_PROBE_HZ_RANGE[0] <= fs_idle <= STREAM_PROBE_HZ_RANGE[1]):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s sample rate %.1f Hz is outside %g..%g Hz on CARRIAGE=%s'
                % (self.hw.accel_chip, fs_idle, *STREAM_PROBE_HZ_RANGE, self.carriage)
            )
        idle_ac = idle_data[:, 1:4] - np.mean(idle_data[:, 1:4], axis=0)
        rms_idle = float(np.sqrt(np.mean(np.sum(idle_ac * idle_ac, axis=1))))
        if not (math.isfinite(rms_idle) and rms_idle > 1e-6):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s stream is flatlined (AC RMS %.3g) on CARRIAGE=%s; '
                'check sensor wiring and bus'
                % (self.hw.accel_chip, rms_idle, self.carriage)
            )

        center_ax = (self.axis_range[0] + self.axis_range[1]) / 2.0
        avail_carriage_mm = (self.limit / (2.0 * self.k)) * 0.8
        probe_carriage_mm = min(15.0, avail_carriage_mm)
        max_head_v = float(self.limits['max_velocity'])
        head_accel = max(1.0, float(self.asked) / self.k)
        head_speed = min(max_head_v * 0.5, 50.0, max(5.0, probe_carriage_mm / 0.25))
        head_speed = min(head_speed, max_head_v)
        if head_speed * head_speed <= head_accel * probe_carriage_mm:
            probe_dur = probe_carriage_mm / head_speed + head_speed / head_accel
        else:
            probe_dur = 2.0 * math.sqrt(probe_carriage_mm / head_accel)
        probe_target = center_ax + probe_carriage_mm

        if self.guard is not None:
            self.guard.check()
        self._check_guard_holding_before_action()
        check_force_move_xy(self.kl)
        ov_move = self.kl.overflows
        tok, move_cmd = self._build_guard_move_cmd(
            probe_target,
            head_speed * 60.0,
            wait=False,
            expected_head_accel=head_accel,
            set_accel=True,
            check_mcr=self._strokes_freed,
        )
        pair = [self._stationary_gcode_coord, self._stationary_gcode_coord]
        pair[self.axis_idx] = probe_target
        self._prepared_xy = (round(pair[0], 3), round(pair[1], 3))
        self._prepared_script = move_cmd
        self._prepared_token = tok
        self.kl._prepared_rail_move = self

        try:
            _t1, move_data = capture_stream(self.hw, move_cmd, probe_dur, self.guard.check)
        except (KlippyError, ValueError, TimeoutError, OSError) as exc:
            refuse_after_shutdown(exc)
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s stream probe failed during move on CARRIAGE=%s (%s); '
                'check sensor connection'
                % (self.hw.accel_chip, self.carriage, ' '.join(str(exc).split()))
            ) from exc
        self._exec_guard_move(center_ax, self._approach_feed(), set_accel=True)

        if self.kl.overflows != ov_move:
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s reported %d overflow(s) during stream probe move on CARRIAGE=%s'
                % (self.hw.accel_chip, self.kl.overflows - ov_move, self.carriage)
            )
        if (move_data.ndim != 2 or move_data.shape[1] != 4
                or len(move_data) < MIN_STEADY_SAMPLES
                or not np.isfinite(move_data).all()):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s returned malformed or non-finite samples during probe move '
                'on CARRIAGE=%s'
                % (self.hw.accel_chip, self.carriage)
            )
        dt_move = np.diff(move_data[:, 0])
        span_move = float(move_data[-1, 0] - move_data[0, 0])
        if not (np.all(dt_move > 0.0) and span_move > 0.0):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s returned non-monotonic timestamps during probe move '
                'on CARRIAGE=%s'
                % (self.hw.accel_chip, self.carriage)
            )
        fs_move = (len(move_data) - 1) / span_move
        if not (STREAM_PROBE_HZ_RANGE[0] <= fs_move <= STREAM_PROBE_HZ_RANGE[1]):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s move sample rate %.1f Hz is outside %g..%g Hz on CARRIAGE=%s'
                % (self.hw.accel_chip, fs_move, *STREAM_PROBE_HZ_RANGE, self.carriage)
            )
        try:
            validate_generic_stream_window(
                move_data,
                move_data,
                float(move_data[0, 0]),
                float(move_data[-1, 0]),
                expected_hz=fs_idle,
            )
        except ShortStreamError as err:
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s failed stream integrity check during probe on CARRIAGE=%s (%s)'
                % (self.hw.accel_chip, self.carriage, err)
            ) from err
        self.stream_hz = fs_move
        move_ac = move_data[:, 1:4] - np.mean(move_data[:, 1:4], axis=0)
        rms_move = float(np.sqrt(np.mean(np.sum(move_ac * move_ac, axis=1))))
        ratio = rms_move / rms_idle
        if not (math.isfinite(ratio) and ratio >= STREAM_PROBE_MIN_RATIO):
            self._maybe_invalidate_review()
            raise RunStopped(
                'accelerometer %s failed stream liveness probe on CARRIAGE=%s '
                '(move/idle RMS %.2fx < %.1fx; %.1f vs %.1f): verify CHIP=%s is rigidly '
                'mounted on carriage %s'
                % (
                    self.hw.accel_chip,
                    self.carriage,
                    ratio,
                    STREAM_PROBE_MIN_RATIO,
                    rms_move,
                    rms_idle,
                    self.hw.accel_chip,
                    self.carriage,
                )
            )
        print(
            '  accelerometer %s stream probe ok: %.0f Hz, move/idle RMS %.1fx (%.0f vs %.0f); '
            'note: shared-frame crosstalk can still exceed %.1fx on a parked carriage, '
            'so always confirm physical CHIP=%s mounting on %s'
            % (
                self.hw.accel_chip,
                fs_move,
                ratio,
                rms_move,
                rms_idle,
                STREAM_PROBE_MIN_RATIO,
                self.hw.accel_chip,
                self.carriage,
            )
        )

    def preflight(self):
        self.guard = ThermalGuard(self.kl, self.settings, raw_config=self.plan_ctx.raw_config)
        refuse_blind_z_hop(self.kl, self.settings)
        self.guard.preflight()
        self._preflight_done = True

    def prepare(self):
        kl, settings = self.kl, self.settings
        print(
            'Preparing: guarded G28 XY, verify IDEX clearance and continuous X/Y motor holding '
            'for carriage %s'
            % self.carriage
        )
        if not getattr(self, '_preflight_done', False):
            self.preflight()
        try:
            self.limits = limits = live_limits(kl)
            prior_feed = _live_gcode_speed(kl)
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            self.clear_mesh()
            for step_fn in motion_restores(kl, limits):
                key = getattr(step_fn, '_applied_key', None)

                def _guarded_step(fn=step_fn):
                    if not self._guard_modal_intact():
                        raise RunStopped('refusing to execute overridden modal/limit command during restore')
                    fn()

                if key:
                    _guarded_step._applied_key = key
                self.restores.append(_guarded_step)
            if prior_feed is not None:
                feed_val = float(prior_feed)

                def _restore_feed_if_changed(f=feed_val):
                    if not self._guard_modal_intact():
                        raise RunStopped('refusing to execute overridden G1 command during restore')
                    cur_f = _live_gcode_speed(kl)
                    if not (
                        cur_f is not None
                        and math.isclose(cur_f, f, rel_tol=0.0, abs_tol=1e-6)
                    ):
                        kl.gcode('G1 F%.6g' % f)

                _restore_feed_if_changed._applied_key = 'gcode_speed'
                self.restores.append(_restore_feed_if_changed)
            self.home()
            freed = len(self.restores)
            free_strokes(
                kl, settings, dict(limits, speed_factor=1.0), self.restores, self._applied
            )
            self.freed = self.restores[freed:]
            self._strokes_freed = True
            self.probe_stream_liveness()
        except PrinterBusy as busy:
            self._restore_on_busy(busy)
            raise
        except BaseException as exc:
            if self._reply_lost:
                self._warn_unconfirmed_position(exc)
            printing = False
            if hasattr(kl, 'is_printing'):
                try:
                    printing = bool(kl.is_printing())
                except BaseException as print_exc:
                    if _is_stop(print_exc):
                        raise
                    printing = False
            if printing:
                self._restore_on_busy(PrinterBusy('printer is busy printing or paused'))
                raise
            if self._firmware_g28_motor_off:
                # Preserve Klipper's native motor_off() state (including Z off / xyz cleared):
                # restore only host G-code limits / saved mesh name without enabling motors or homing.
                run_restore(*self.restores, *self.reloads,
                            preserve_review=getattr(self, 'preserve_review', False))
            elif isinstance(exc, DriverTooHot) and motion_started(kl):
                run_restore(*self.restores, home=self._closing_home_target(), after=self.reloads,
                            preserve_review=getattr(self, 'preserve_review', False))
            elif motion_started(kl):
                run_restore(*self.restores, *self.reloads, lambda: release_gantry_if_idle(kl),
                            preserve_review=getattr(self, 'preserve_review', False))
            else:
                reloads = self.reloads if _motors_free_to_touch(kl) else ()
                run_restore(*reloads, self.undo_preflight,
                            preserve_review=getattr(self, 'preserve_review', False))
            if isinstance(exc, KlippyError):
                refuse_after_shutdown(exc)
                raise RunStopped(
                    'guarded setup failed on CARRIAGE=%s (%s)'
                    % (self.carriage, ' '.join(str(exc).split()))
                ) from exc
            raise

    def rehome(self):
        self._strokes_freed = False
        super().rehome()
        self._strokes_freed = True

    def __call__(self, direction: int, travel: float):
        from . import jobs
        jobs.raise_if_stopped()
        self.guard.check()
        self._check_guard_holding_before_action()
        if not self.stumbled:
            self.failures = 0
        check_force_move_xy(self.kl)
        self.origin = [0.0, 0.0]
        if self.stumbled:
            self.rehome()
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        start, _ = self.ends(travel, direction)
        self._exec_guard_move(start[self.axis_idx], self._approach_feed(), set_accel=True)

    def _clear_prepared_move(self):
        self._prepared_token = None
        super()._clear_prepared_move()

    def script(self, distance: float, speed: float, accel: float) -> str:
        _, end = self.ends(abs(distance), 1 if distance > 0 else -1)
        coord = end[self.axis_idx]
        tok, cmd = self._build_guard_move_cmd(
            coord,
            speed / self.k * 60.0,
            wait=False,
            expected_head_accel=accel / self.k,
            set_accel=True,
            check_mcr=self._strokes_freed,
        )
        self._prepared_xy = (round(end[0], 3), round(end[1], 3))
        self._prepared_script = cmd
        self._prepared_token = tok
        self.kl._prepared_rail_move = self
        return cmd

    def confirm_prepared_move(self):
        tok = self._prepared_token
        super().confirm_prepared_move()
        if tok is not None:
            self._require_guard_receipt(tok, 'move', require_holding=True)

    def failed(self, error: Exception):
        from . import jobs
        jobs.raise_if_stopped()
        why = ' '.join(str(error).split())
        if self._reply_lost:
            raise RunStopped(
                'last move completion unconfirmed (%s); stopping without re-homing'
                % (self._lost_reason or why)
            ) from error
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        if 'continuous holding lost' in why:
            self._abort_on_holding_loss(why)
        try:
            bundle = self._query_guard_bundle()
        except BaseException as exc:
            if _is_stop(exc):
                raise
            refuse_after_shutdown(exc)
            self._abort_on_holding_loss(
                'cannot confirm guard holding state (%s)' % ' '.join(str(exc).split())
            )
        guard = bundle.get('chopper_autotune_guard') if isinstance(bundle, dict) else None
        if not isinstance(guard, dict) or not guard.get('holding_ok'):
            problems = (
                guard.get('holding_problems')
                if isinstance(guard, dict)
                else 'chopper_autotune_guard status missing'
            )
            self._abort_on_holding_loss(problems)
        guard_fatal_markers = (
            'exceeds live toolhead max_velocity',
            'exceeds configured [printer] max_velocity',
            'does not match expected',
            'exceeds configured [printer] max_accel',
            'minimum_cruise_ratio',
            'max_accel_to_decel',
            'speed_factor changed',
            'G-code base offset changed',
            'G90 absolute coordinates required',
            'coordinate transform',
            'outside safe IDEX/kinematic range',
            'refusing guarded move',
            'CHOPPER_GUARD',
            'overridden',
            'intercepted',
            'was replaced',
        )
        if any(marker in why for marker in guard_fatal_markers):
            self._maybe_invalidate_review()
            raise RunStopped(
                'guarded move refused on CARRIAGE=%s (%s); stopping run'
                % (self.carriage, why)
            ) from error
        super().failed(error)

    def _closing_home(self):
        flying = sys.exc_info()[1]
        if isinstance(flying, DriverTooHot):
            release_on_thermal_stop = __import__(
                'chopper_autotune.collect', fromlist=['release_on_thermal_stop']
            ).release_on_thermal_stop
            release_on_thermal_stop(self.kl, flying, cycle=True)
            return
        self._check_guard_holding_before_action()
        self._run_guarded_home(require_holding=True, set_accel=False, set_g90=False)

    def _closing_home_target(self):
        def _target():
            self._closing_home()
        _target.__chopper_kl__ = self.kl
        _target.__chopper_skip_release__ = lambda: self._firmware_g28_motor_off
        return _target

    def restore(self, *after, banner: 'str | None' = None, hold=None):
        if self._firmware_g28_motor_off:
            self._maybe_invalidate_review()
            run_restore(*self.restores, *self.reloads, after=after, banner=banner, hold=hold,
                        preserve_review=getattr(self, 'preserve_review', False))
            return False
        if self._holding_lost:
            self._maybe_invalidate_review()
        return super().restore(*after, banner=banner, hold=hold)
