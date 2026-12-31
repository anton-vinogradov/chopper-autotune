"""Collection phase: drive the printer over a register/speed grid, record a dataset.

Runs on the printer host: talks to the klippy unix socket directly and streams
accelerometer samples over it; CSV files are the fallback path (--csv).
"""
from __future__ import annotations

import glob
import itertools
import math
import os
import re
import signal
import statistics
import sys
import tempfile
import time
from contextlib import contextmanager
from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
from pathlib import Path
from typing import Optional
from uuid import uuid4

import numpy as np

from . import __version__, jobs, parameters, tmc
from .groups import (classic_rail_steppers, classic_rail_twins, gear_factor,
                     supported_driver_of)
from .tmc import (autotune_advice, autotune_carry_over, autotune_carry_over_block,
                  autotune_goal, autotune_tag, tmc_sections)
from .dataset import (NON_TUNING_MODES, Dataset, RESULTS_HOME, format_disk_write_error,
                      is_disk_write_error, measured_steppers, measurement_id,
                      recorded_motor_settings, save_json, valid_move, valid_score,
                      validation_incomplete)
from .klippy import (ACCEL_SECTIONS, ConsoleFenceLost, Klippy, KlippyDisconnected, KlippyError,
                     accel_command_chip, find_socket)
from .metrics import parse_accel_csv, transients, vibration_score, window
from .parameters import MIN_MEASURE_TIME, MIN_STEADY_SAMPLES, motor_label, travel_for

CSV_WAIT_SEC = 30.0
MOVE_MARGIN = 0.4
PARK_INTERVAL_MOVES = 400
OVERHEAD_STREAM_SEC = 0.3
OVERHEAD_CSV_SEC = 3.0
VALIDATE_EXTRA_ITERATIONS = 2
MAX_VALIDATE_ROUNDS = 4
# the winner against Klipper defaults and the motor's own registers, in turns; a win
# counts only when it holds in every round: 4 of 4 by chance is 1 in 16
BACK_TO_BACK_ROUNDS = 4
KLIPPY_DIR = os.path.expanduser('~/chopper-autotune/.venv/chopper-klippy')
if not os.path.isdir(KLIPPY_DIR):
    from .host_setup import firmware
    KLIPPY_DIR = str(firmware() or '')
THERMAL_FLAGS = ('otpw', 'ot', 't120', 't143', 't150', 't157')
# TMC2240 die sensor: otpw fires at 120 C by default, shutdown near 165 C; the ADC reads
# the chip average while the output stages run hotter (datasheet), so stop earlier. In
# #133 drivers shut down at an average of 111.7 to 121.0 C, five of six with no otpw first
THERMAL_LIMIT_C = 100.0
# the die sensor's datasheet range: a reading outside it is a broken read, not a
# temperature (#133: an ADC_TEMP of 0 read as -265 C and would pass any limit)
PLAUSIBLE_DIE_C = (-40.0, 165.0)
PREFLIGHT_SEC = 1.5           # Klipper polls an enabled driver once a second


def coupled_xy(kinematics: str) -> bool:
    """True when stepper_x/stepper_y jointly drive X and Y (CoreXY/H-Bot, and Kalico's
    limited_corexy, CoreXY with per-axis limits): a pure X move splits the load between
    both motors, and per-motor speeds need a diagonal."""
    return kinematics in ('corexy', 'hbot', 'limited_corexy')


@dataclass
class Hardware:
    kl: Klippy
    stepper: str
    driver: tmc.Driver
    accel_chip: str
    kinematics: str
    axis_span: float
    center: 'tuple[float, float]'
    max_accel: float
    baseline: 'dict[str, int]'
    stealth: 'Optional[tuple[str, int, int]]' = None
    display: bool = False
    autotune: 'str | None' = None                  # the klipper_tmc_autotune goal, if any
    settled: bool = False                          # mode and registers to put back are known
    measure_chip: str = ''                         # CHIP= of ACCELEROMETER_MEASURE (--csv)
    twins: 'list[Hardware]' = field(default_factory=list)     # the rail's other drivers (rail_of)
    candidate: 'dict | None' = None                # the registers set_rail_fields wrote last
    run_current: 'float | None' = None
    microsteps: 'int | None' = None
    interpolate: 'bool | None' = None
    slope_control: 'int | None' = None
    tmc_stepper: str = ''                          # STEPPER= in DUMP_TMC / SET_TMC_FIELD
    tmc_section: str = ''                          # exact-case [tmcXXXX ...] section name
    axis_name: str = ''                            # 'x' or 'y'
    group_key: str = ''                            # 'x'/'y' or DriveGroup.group_key ('carriage:xc')
    carriage: str = ''                             # generic_cartesian root carriage ('xc', 'wc', 'ylc')
    generic_target: object = field(default=None, repr=False)
    generic_plan: object = field(default=None, repr=False)

    def __post_init__(self):
        if not self.tmc_stepper:
            self.tmc_stepper = self.stepper.split()[-1] if ' ' in self.stepper else self.stepper
        if not self.tmc_section:
            self.tmc_section = 'tmc%s %s' % (self.driver.name, self.stepper)
        if not self.axis_name:
            if self.stepper.startswith('stepper_x'):
                self.axis_name = 'x'
            elif self.stepper.startswith('stepper_y'):
                self.axis_name = 'y'
            elif '_' in self.stepper and ' ' not in self.stepper:
                self.axis_name = self.stepper.rsplit('_', 1)[-1]
        if not self.group_key:
            self.group_key = self.axis_name

    @property
    def motor(self) -> str:
        if self.carriage:
            return self.carriage
        return motor_label(self.axis_name or self.stepper.rsplit('_', 1)[-1])

    @property
    def rail(self) -> 'list[Hardware]':
        """The drivers of this motor's rail, which Klipper steps together: its own, then the
        twins rail_of found."""
        return [self, *self.twins]


def _quote_stepper_arg(stepper: str) -> str:
    return ('"%s"' % stepper) if ' ' in stepper else stepper


def _tmc_cmd_stepper(stepper: str, tmc_stepper: str = '') -> str:
    return tmc_stepper or (stepper.split()[-1] if ' ' in stepper else stepper)


def _drive_tmc_stepper(drive) -> str:
    return getattr(drive, 'tmc_stepper', None) or _tmc_cmd_stepper(drive.stepper)


def _drive_tmc_section(drive) -> str:
    return getattr(drive, 'tmc_section', None) or ('tmc%s %s' % (drive.driver.name, drive.stepper))


def resolve_accel_chip(settings: dict, axis: str, sections=lambda: ()) -> str:
    """The chip [resonance_tester] names, in Kalico's order: a single accel_chips entry,
    the per-axis chip of a two-chip setup, accel_chip. Else the single accelerometer
    section in the config — never a guessed name (a bare 'adxl345' on a config with
    only [adxl345 hotend] would stream nothing). Several accel_chips entries measure
    together in Kalico; which one moves with this motor is not written anywhere.
    sections: the section names as written, asked only for that single section."""
    resonance = settings.get('resonance_tester') or {}
    chips = [chip.strip() for chip in (resonance.get('accel_chips') or '').split(',') if chip.strip()]
    if len(chips) == 1:
        return chips[0]
    # beside several accel_chips, Kalico reads accel_chip without using it: a leftover
    per_axis = resonance.get('accel_chip_' + axis) or resonance.get('accel_chip_x')
    chip = per_axis if chips else per_axis or resonance.get('accel_chip')
    if chip:
        return chip
    if chips:
        raise SystemExit('cannot pick the accelerometer: [resonance_tester] accel_chips lists '
                         'several (%s) — add accel_chip_x and accel_chip_y there to name the '
                         'chip each motor moves (Kalico keeps using accel_chips)' % ', '.join(chips))
    found = [name for name in settings if name.split()[0] in ACCEL_SECTIONS]
    if len(found) == 1:
        # settings has the names lower-cased; CHIP= and the stream take them as written
        return next((name for name in sections() if name.lower() == found[0]), found[0])
    raise SystemExit('cannot pick the accelerometer: %s — set [resonance_tester] accel_chip'
                     % ('no accelerometer section in the config' if not found
                        else 'several sections (%s)' % ', '.join(found)))


def full_steps_per_mm(rail: dict) -> float:
    return (float(rail.get('full_steps_per_rotation') or 200) * gear_factor(rail.get('gear_ratio'))
            / float(rail['rotation_distance']))


def live_stealth(kl: Klippy, stepper: str, driver: tmc.Driver, *,
                 tmc_stepper: str = '') -> 'bool | None':
    """Whether the driver has stealthChop on RIGHT NOW, read from the live GCONF: the
    config's stealthchop_threshold is not the whole truth — klipper_tmc_autotune sets the
    mode at runtime without that option (silent and autoswitch goals, and its default auto
    goal outside X/Y for motors above 0.3 Nm). Sends G-code, so callers must already be
    past the dry-run and printing guards. None = could not read."""
    if not driver.spreadcycle_switch:
        return None
    field, _, stealth_value = driver.spreadcycle_switch
    mux_name = _tmc_cmd_stepper(stepper, tmc_stepper)
    try:
        lines = kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=GCONF' % mux_name)
    except (KlippyError, TimeoutError, OSError) as why:
        _log_restore('could not read the %s driver mode (%s)' % (stepper, why))
        return None
    value = tmc.parse_dump_field(lines, 'GCONF', field)
    if value is None:
        _log_restore('could not read the %s driver mode: DUMP_TMC printed no GCONF line' % stepper)
    return None if value is None else value == stealth_value


# klipper_tmc_autotune's auto goal runs these in spreadCycle (performance); elsewhere
# it depends on the motor's torque, which only its motor database knows
AUTOTUNE_PERFORMANCE_MOTORS = ('stepper_x', 'stepper_y', 'dual_carriage', 'stepper_x1',
                               'stepper_y1', 'stepper_a', 'stepper_b', 'stepper_c')


def autotune_stealth(settings: dict, stepper: str) -> 'bool | None':
    """The driver mode a klipper_tmc_autotune goal sets: silent and autoswitch clear
    en_spreadcycle, performance sets it. None: no autotune, or its auto goal on a motor
    only its database can place."""
    goal = autotune_goal(settings, stepper)
    if goal in ('silent', 'autoswitch'):
        return True
    if goal == 'performance' or (goal == 'auto' and stepper in AUTOTUNE_PERFORMANCE_MOTORS):
        return False
    return None


def chopper_before_motion(kl: Klippy, stepper: str, config: tmc.Chopper, *,
                          tmc_stepper: str = '') -> 'dict | None':
    """Read the fields a scan, search or demo would overwrite on this driver."""
    from .analyze import shares_enable
    mux_name = _tmc_cmd_stepper(stepper, tmc_stepper)
    lines = kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=CHOPCONF' % mux_name)
    live = {name: tmc.parse_dump_field(lines, 'CHOPCONF', name) for name in config.fields()}
    if None in live.values():
        return None
    # Without a dedicated enable pin Klipper sets TOFF to zero while disabled.
    if (live['toff'] == 0 and shares_enable(kl.settings(), stepper)
            and kl.stepper_states().get(stepper) is False):
        live['toff'] = config.toff
    return live


def require_chopper_before_motion(kl: Klippy, stepper: str, config: tmc.Chopper, *,
                                  tmc_stepper: str = '') -> dict:
    try:
        if tmc_stepper and tmc_stepper != stepper:
            live = chopper_before_motion(kl, stepper, config, tmc_stepper=tmc_stepper)
        else:
            live = chopper_before_motion(kl, stepper, config)
    except (KlippyError, OSError) as exc:
        refuse_after_shutdown(exc)
        raise RunStopped('Check DUMP_TMC on %s. Cannot read CHOPCONF (%s). No motion started.'
                         % (stepper, exc)) from exc
    if live is None:
        raise RunStopped('Check DUMP_TMC on %s. Missing CHOPCONF data. No motion started.' % stepper)
    return live


def refuse_live_changes(kl: Klippy, hw: Hardware):
    """A managed driver has its own live restore path after it is enabled."""
    for drive in hw.rail:
        if drive.autotune is not None:
            continue
        config = tmc.baseline_chopper(drive.baseline, default=drive.driver.default)
        live = require_chopper_before_motion(
            kl, drive.stepper, config, tmc_stepper=_drive_tmc_stepper(drive)
        )
        changes = ['%s=%d (loaded %s=%d)' % (name.upper(), live[name], name.upper(), value)
                   for name, value in config.fields().items() if live[name] != value]
        if changes:
            raise RunStopped('Check motor %s (%s). Temporary registers: %s. No motion started. '
                             'The run would undo these settings. Keep them by updating your config '
                             'before restarting Klipper, or restart without saving to discard them.'
                             % (hw.motor, drive.stepper, ', '.join(changes)))
    if not hw.twins and not hw.carriage:
        # A resume clears the previous winner before ForceMove checks again at motor enable.
        protect_toff(kl, kl.settings())


def _read_managed_tpfd_before_motion(kl: Klippy, hw: Hardware, space: tmc.Space):
    """When TPFD is fixed on a TPFD-capable driver under klipper_tmc_autotune, candidate
    writes leave CHOPCONF.tpfd as-is. Read each managed driver's live TPFD before motion or
    manifest updates so resume checks compare the real value on every driver of the rail."""
    if not hw.driver.has_tpfd or space.tpfd is not None:
        return
    for drive in hw.rail:
        if drive.autotune is None:
            continue
        config = tmc.baseline_chopper(drive.baseline, default=drive.driver.default)
        live = require_chopper_before_motion(
            kl, drive.stepper, config, tmc_stepper=_drive_tmc_stepper(drive)
        )
        drive.baseline = dict(drive.baseline, tpfd=live['tpfd'])


def live_chopper(kl: Klippy, stepper: str, driver: tmc.Driver, *,
                 tmc_stepper: str = '') -> 'dict | None':
    """The chopper registers the driver runs RIGHT NOW, from CHOPCONF: on a motor
    klipper_tmc_autotune manages they are its values, not the config's driver_* lines.
    Read after the stepper is enabled; toff 0 (a switched-off driver) or a missing line
    counts as unreadable. Sends G-code, like live_stealth."""
    mux_name = _tmc_cmd_stepper(stepper, tmc_stepper)
    try:
        lines = kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=CHOPCONF' % mux_name)
    except (KlippyError, TimeoutError, OSError) as why:
        _log_restore('could not read the %s chopper registers (%s)' % (stepper, why))
        return None
    fields = ('tbl', 'toff', 'hstrt', 'hend') + (('tpfd',) if driver.has_tpfd else ())
    values = {field: tmc.parse_dump_field(lines, 'CHOPCONF', field) for field in fields}
    if None in values.values() or not values['toff']:
        _log_restore('could not read the %s chopper registers: no usable CHOPCONF line' % stepper)
        return None
    return values


def resolve_autotune_baseline(kl: Klippy, hw: Hardware, restores: bool = True):
    """On a motor klipper_tmc_autotune manages, the run puts back what the driver ran,
    read live: its registers. The config's driver_* lines would leave the motor, and the
    re-home right after the run, on a chopper its StallGuard threshold was not tuned for.
    With restores=False, Envelope only reports the registers it can read."""
    if hw.autotune is None:
        return
    if restores:
        hw.baseline = managed_registers(kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw))
    else:
        live = live_chopper(kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw))
        if live is not None:
            print('%s: klipper_tmc_autotune registers %s' % (hw.stepper, live))
        return live


def managed_registers(kl: Klippy, stepper: str, driver: tmc.Driver, *,
                      tmc_stepper: str = '') -> dict:
    live = live_chopper(kl, stepper, driver, tmc_stepper=tmc_stepper)
    if live is None:
        raise RunStopped('check %s with DUMP_TMC: cannot read the klipper_tmc_autotune '
                         'registers to put back after the run' % stepper)
    print('%s: klipper_tmc_autotune registers %s, put back at the end' % (stepper, live))
    return live


def resolve_stealth(kl: Klippy, hw: Hardware):
    """Settle hw.stealth from the live driver: forced when the driver runs stealthChop
    OR the config asks for it — a spreadCycle left behind by a killed run still gets
    its stealthChop back at the end. Falls back to a klipper_tmc_autotune goal, then to
    the config, when unreadable."""
    if not hw.driver.spreadcycle_switch:
        return
    live = live_stealth(kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw))
    if hw.autotune is not None and live is not None:
        # autotune sets the mode at every start, whatever stealthchop_threshold says: the
        # live read is what to put back, not a mode a killed run left behind
        hw.stealth = hw.driver.spreadcycle_switch if live else None
        return
    by_autotune = autotune_stealth(kl.settings(), hw.stepper) if live is None else None
    if by_autotune is not None:
        print('%s: klipper_tmc_autotune runs it in %s' % (hw.stepper, 'stealthChop' if by_autotune
                                                          else 'spreadCycle'))
        hw.stealth = hw.driver.spreadcycle_switch if by_autotune else None
    elif live is None:
        print('trusting the config for the %s driver mode' % hw.stepper)
    elif live and not hw.stealth:
        print(unexpected_stealth(hw.stepper))
        hw.stealth = hw.driver.spreadcycle_switch


def unexpected_stealth(name: str) -> str:
    """Why a driver the config keeps in spreadCycle for moves can report stealthChop.
    Forcing spreadCycle and restoring the read value afterwards is right either way."""
    return ('%s reports stealthChop although the config does not enable it for moves '
            '(stealthchop_threshold: 0 keeps it at standstill; '
            'klipper_tmc_autotune turns it on at runtime: silent and autoswitch goals, and its '
            'default auto goal on Z and the extruder with a motor above 0.3 Nm)' % name)


def autotune_refusal(driver_name: str, *steppers: str, settings: 'dict | None' = None) -> str:
    """The display shows the first 120 characters (failure_display): they point at the
    log, since removing the section alone would drop the StallGuard threshold with it."""
    return ('not saving %s: autotune resets its chopper at start; the log says what to do. %s'
            % (tmc_sections(driver_name, *steppers),
               autotune_advice(settings or {}, driver_name, *steppers)))


def autotune_start_refusal(driver_name: str, *steppers: str, settings: 'dict | None' = None,
                           allow_preview: str = '', allow_command: str = '',
                           action_warning: str = '',
                           single_preview: str = '', single_motor_command: str = '',
                           single_motor: str = '') -> str:
    """Refuse Tune or Extruder before homing or heating when autotune_tmc manages a selected
    motor without explicit ALLOW_AUTOTUNE=1. Keep 'remove' out of the first 120 characters
    shown on the display, point to DRY_RUN=1 previews first, and place any multi-line
    carry-over snippet at the end for the log."""
    cfg_settings = settings or {}
    tails = []
    warn = (' (%s)' % action_warning) if action_warning else ''
    if single_motor and (single_preview or single_motor_command):
        if single_preview and single_motor_command:
            tails.append('To tune only motor %s, preview first with %s; without DRY_RUN=1%s: %s.'
                         % (single_motor, single_preview, warn, single_motor_command))
        else:
            tails.append('To tune only motor %s: %s.'
                         % (single_motor, single_preview or single_motor_command))
    if allow_preview and allow_command:
        tails.append('To measure without saving, preview first with %s; without DRY_RUN=1%s: %s.'
                     % (allow_preview, warn, allow_command))
    elif allow_command:
        tails.append('To measure without saving%s: %s' % (warn, allow_command))
    tail = (' ' + ' '.join(tails)) if tails else ''
    block = autotune_carry_over_block(cfg_settings, driver_name, *steppers)
    snippet = ('\n' + block) if block else ''
    return ('not tuning %s: autotune resets its chopper at start; the log says what to do. %s%s%s'
            % (tmc_sections(driver_name, *steppers),
               autotune_advice(cfg_settings, driver_name, *steppers), tail, snippet))


AUTOTUNE_MEASURED = ('klipper_tmc_autotune managed the motor during the run, and its CoolStep '
                     'lowers the current under load, while the chopper optimum depends on the '
                     'current: tune again once autotune is off for this motor (docs/SETUP.md: With '
                     'klipper_tmc_autotune; a sensorless motor needs its homing re-tuned first)')


def measured_under_autotune(driver_name: str, *steppers: str) -> str:
    """The display's 120 characters (failure_display) point at the log, like autotune_refusal."""
    return ('not saving %s: measured under autotune; the log says what to do. %s'
            % (tmc_sections(driver_name, *steppers), AUTOTUNE_MEASURED))


def autotune_manages(settings: dict, manifest: dict) -> bool:
    """klipper_tmc_autotune manages a driver the run measured now, any of a rail's (a
    TMC2208 included, whose result carries no 'measured under autotune' tag): pasting or
    saving the result would be undone at the next Klipper start."""
    return any(autotune_goal(settings, stepper) is not None
               for stepper in measured_steppers(manifest))


def refuse_autotune_save(settings: dict, driver_name: str, *steppers: str):
    """Saved driver_* values on a motor klipper_tmc_autotune manages never reach the
    driver: say so instead of saving them (and restarting Klipper for nothing). A rail
    saves whole, so autotune on any of its drivers refuses it, naming those."""
    managed = [stepper for stepper in steppers if autotune_goal(settings, stepper) is not None]
    if managed:
        raise SystemExit(autotune_refusal(driver_name, *managed, settings=settings))


def rail_twins(settings: dict, axis: str) -> 'list[str]':
    """Extra steppers on a rail, found the way Klipper finds them (stepper.py
    LookupMultiRail): stepper_x1, stepper_x2, ... up to the first gap."""
    return classic_rail_twins(settings, axis)


def rail_steppers(settings: dict, axis: str) -> 'list[str]':
    """Every stepper of an axis's rail: stepper_x, then its twins."""
    return classic_rail_steppers(settings, axis)


def refuse_corexz(settings: dict):
    """CoreXZ, Kalico's limited_corexz too: the X motors carry Z as well, a one-motor
    move drives the gantry up or down."""
    kinematics = (settings.get('printer') or {}).get('kinematics', '')
    if kinematics.endswith('corexz'):
        raise SystemExit('%s: the X motors move Z too; one-motor moves are not supported '
                         'there, nothing was moved' % kinematics)


def refuse_multi_motor(settings: dict, axes: str = 'xy', rails: bool = False):
    """A second motor on an axis (AWD, a two-motor gantry, #129) makes the axis a rail
    Klipper steps whole. The runs that drive a rail whole (rails: COLLECT, FIND_SPEED,
    TUNE, DEMO) take the rails they support (rail.refuse_unsupported); the tools that drive
    or tune one motor refuse such an axis, where the twin would idle on the belt, hold
    against it after a re-home, and miss the registers and the current. Before anything
    moves, dry run included; only the axes the run drives count (a dual-Y gantry can
    still tune X)."""
    refuse_corexz(settings)
    twins = [name for axis in axes for name in rail_twins(settings, axis)]
    if not twins:
        return
    if rails:
        from .rail import refuse_unsupported
        for axis in axes:
            if rail_twins(settings, axis):
                refuse_unsupported(settings, axis)
        return
    raise SystemExit('not on two-motor axes yet (#129): %s share%s an axis with '
                     'stepper_x/stepper_y. On such an axis, use CHOPPER_TUNE, CHOPPER_COLLECT, '
                     'CHOPPER_FIND_SPEED, CHOPPER_DEMO or CHOPPER_ENVELOPE. Nothing was moved'
                     % (', '.join(twins), '' if len(twins) > 1 else 's'))


def _generic_xy_stepper_lows(settings: dict) -> 'set[str]':
    from . import groups
    if not groups.is_generic_cartesian(settings):
        return set()
    layout = groups.inspect_kinematics(settings)
    return {drv.stepper_key for g in layout.xy_groups for drv in g.drivers}


def motors_off_but_z(kl: Klippy, cycle: bool = False) -> str:
    """Switch off the gantry and head motors: X/Y (twins included), the extruders next to
    the accelerometer, a dual carriage. Z keeps holding and its homing: M18 would unhome
    Z (see home_xy). Other steppers (a cutter, an MMU lane) are left alone. Names go in
    quotes: an extruder_stepper's name has a space. cycle: X/Y are enabled first, then
    disabled — after Klipper's own motor_off a register restore can re-energize an X/Y
    driver Klipper counts as off, and a plain ENABLE=0 is skipped for it."""
    from . import groups
    settings = kl.settings()
    is_gc = groups.is_generic_cartesian(settings)
    generic_low = _generic_xy_stepper_lows(settings) if is_gc else set()
    gantry = (
        set() if is_gc
        else ({'stepper_x', 'stepper_y'} | {twin for axis in 'xy' for twin in rail_twins(settings, axis)})
    )
    try:
        names = list(kl.stepper_states())
    except BaseException as exc:
        if _is_stop(exc):
            raise
        if is_gc:
            raw_secs = kl.config_sections() if hasattr(kl, 'config_sections') else ()
            case_map = {s.lower(): s for s in raw_secs if isinstance(s, str)}
            names = [
                case_map.get(name, name)
                for name in settings
                if name in generic_low
            ]
        else:
            names = [name.split(' ', 1)[1] if name.startswith('extruder_stepper ') else name
                     for name in settings
                     if name in gantry or name == 'extruder'
                     or name.startswith('extruder_stepper ') or name == 'dual_carriage']
    lines = []
    for name in names:
        is_gantry = (name.lower() in generic_low) if is_gc else (name in gantry)
        if is_gantry or (not is_gc and (name.lower().startswith('extruder') or name == 'dual_carriage')):
            for state in (1, 0) if cycle and is_gantry else (0,):
                lines.append('SET_STEPPER_ENABLE STEPPER="%s" ENABLE=%d' % (name, state))
    return '\n'.join(lines)


_KLIPPER_EXTRAS = {}


def process_start(pid: int, proc: str = '/proc') -> 'float | None':
    """When a Linux process started, in epoch seconds (to 10 ms); None when /proc cannot
    tell. The boot time comes from uptime: /proc/stat btime is cut to whole seconds, and a
    service restart right after a git pull would read as older than the pulled files."""
    try:
        with open(os.path.join(proc, str(int(pid)), 'stat')) as stat:
            ticks = int(stat.read().rsplit(')', 1)[1].split()[19])     # field 22: starttime
        with open(os.path.join(proc, 'uptime')) as uptime:
            since_boot = float(uptime.read().split()[0])
        return time.time() - since_boot + ticks / os.sysconf('SC_CLK_TCK')
    except (OSError, TypeError, ValueError, IndexError):
        return None


def klipper_extra(kl: Klippy, filename: str, any_age: bool = False) -> str:
    """The running Klipper's own klippy/extras/<filename> (info: klipper_path), '' when it
    cannot be read. RESTART and FIRMWARE_RESTART keep the modules the process imported,
    so after a git pull without a service restart the file can be newer than the code
    that runs: it counts only when it is older than the Klipper process (process_id),
    unless any_age, which tells code pulled but not yet running from code too old (see
    require_current_klipper). The checks read the code itself: forks and commits between
    releases make a version number unreliable."""
    try:
        info = kl.info()
    except KlippyError:
        return ''
    key = (info.get('klipper_path'), info.get('process_id'), filename)
    if key not in _KLIPPER_EXTRAS:
        _KLIPPER_EXTRAS[key] = ('', False)
        try:
            path = os.path.join(info['klipper_path'], 'klippy', 'extras', filename)
            with open(path) as source:
                text = source.read()
            started = process_start(info.get('process_id'))
            _KLIPPER_EXTRAS[key] = (text, started is not None and os.path.getmtime(path) <= started)
        except (OSError, TypeError, KeyError):
            pass
    text, current = _KLIPPER_EXTRAS[key]
    return text if current or any_age else ''


def require_current_klipper(kl: Klippy):
    """The tools support the current Klipper (v0.13 and later) and Kalico (v2026.08.00
    and later), told apart by SET_KINEMATIC_POSITION CLEAR_HOMED in the running code: older
    code marks every axis homed with that command, and measures FORCE_MOVE on the
    standstill after the move (Klipper before December 2023)."""
    if 'CLEAR_HOMED' in klipper_extra(kl, 'force_move.py'):
        return
    source = klipper_extra(kl, 'force_move.py', any_age=True)
    if 'CLEAR_HOMED' in source:
        raise UnsupportedKlipper('Klipper was updated but still runs its old code: restart the '
                                 'klipper service, then retry. Nothing was moved')
    if source:
        raise UnsupportedKlipper('this Klipper is too old: chopper-autotune needs Klipper v0.13 or '
                                 'later, or Kalico v2026.08.00 or later. Nothing was moved')
    raise UnsupportedKlipper("cannot check the Klipper version: the running Klipper's "
                             'klippy/extras/force_move.py cannot be read. Nothing was moved')


def release_gantry(kl: Klippy, cycle: bool = False):
    """Hand the gantry to the user's hands: the gantry and head motors off, and the X/Y
    homing forgotten (hands move the head next; SET_STEPPER_ENABLE alone keeps the axes
    homed at a stale position). Z keeps holding and its homing, homed or not."""
    from . import groups
    settings = kl.settings()
    lines = [line for line in (motors_off_but_z(kl, cycle),) if line]
    if set(kl.homed_axes()) & set('xy'):
        if groups.is_generic_cartesian(settings):
            lines.append('CHOPPER_GUARD_CLEAR_XY_HOMING TOKEN=%s' % uuid4().hex)
        else:
            lines.append('SET_KINEMATIC_POSITION SET_HOMED= CLEAR_HOMED=XY')
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl, 'leaving the motors to the print')
    if lines:
        kl.gcode('\n'.join(lines))


def motion_started(kl: Klippy) -> bool:
    return bool(getattr(kl, '_motion_started', False))


def _motors_free_to_touch(kl: Klippy) -> bool:
    if not hasattr(kl, 'is_printing'):
        return True
    try:
        return kl.is_printing() is False
    except BaseException as failure:
        if _is_stop(failure):
            return True
        raise RunStopped('Cannot confirm whether Klipper is printing (%s); leaving motors '
                         'untouched. Check print status before moving or disabling motors.'
                         % ' '.join(str(failure).split())) from failure


def release_gantry_if_idle(kl: Klippy, cycle: bool = False):
    if _motors_free_to_touch(kl):
        try:
            if cycle:
                release_gantry(kl, cycle=True)
            else:
                release_gantry(kl)
        except PrinterBusy as exc:
            if 'cannot check print state' in str(exc):
                raise RunStopped('Cannot confirm whether Klipper is printing (%s); leaving motors '
                                 'untouched. Check print status before moving or disabling motors.'
                                 % ' '.join(str(exc).split())) from exc


class RunStopped(SystemExit):
    """A stop of the whole run, never a per-motor skip (see demo.run_demo)."""


class GantryUnhomed(RunStopped):
    """A move needs an axis homed that is not, and the run stops and hands the gantry over
    (decision 7): X or Y lost its homing mid-run (M84, a failed G28), where the motors of a
    rail may have settled apart while off and a [motors_sync] lost its sync; or Z, which a
    mesh or [z_thermal_adjust] moves under the moves."""


class RegistersStuck(RunStopped):
    """A register or mode write around a homing failed: no G28 on registers unknown."""


class HeaterStuck(RunStopped):
    """A requested hotend shutdown could not be confirmed: always surface this warning."""


def refused(stop: BaseException) -> bool:
    """A refusal of one motor: a SystemExit with a message, not a RunStopped. The integer
    code is the SIGTERM handler's (CHOPPER_STOP), which stops everything."""
    return isinstance(stop, SystemExit) and isinstance(stop.code, str) \
        and not isinstance(stop, RunStopped)


class UnsupportedKlipper(RunStopped):
    """The running Klipper is not a current one (see require_current_klipper)."""


class ZNotHomed(RunStopped):
    """A G28 X/Y would lift an unhomed Z blindly (see home_xy)."""


class PrinterBusy(RunStopped):
    """A print runs, is paused or could not be ruled out."""


def homing_z_hop(settings: dict) -> float:
    """How far this printer's G28 lifts an UNHOMED Z on every X/Y homing, leaving it
    unhomed: [safe_z_home] z_hop, RatOS [ratos_homing] z_hop, [beacon] home_z_hop (its
    homing replaces G28 only with home_xy_position)."""
    hops = [(settings.get('safe_z_home') or {}).get('z_hop'),
            (settings.get('ratos_homing') or {}).get('z_hop')]
    beacon = settings.get('beacon') or {}
    if beacon.get('home_xy_position') is not None:
        hops.append(beacon.get('home_z_hop'))
    return max(float(hop or 0) for hop in hops)


def refuse_blind_z_hop(kl: Klippy, settings: dict):
    """Klipper's own tools answer 'Must home axis first'; homing Z here would lower the
    nozzle onto whatever stands on the bed. Checked at every job start, before motion."""
    override = settings.get('homing_override') or {}
    if override.get('set_position_z') is not None:
        _log_restore('note: [homing_override] set_position_z resets Z on every X/Y homing and may move '
                     'it; home all axes (G28) after the run and watch the Z travel')
    hop = homing_z_hop(settings)
    if hop and 'z' not in kl.homed_axes():
        # the display shows 'FAIL ' and the first characters of this (failure_display)
        raise ZNotHomed('Z not homed: clear the bed, run G28, then retry (G28 X Y would lift Z %g mm '
                        'blind)' % hop)


def home_xy(kl: Klippy, script: str, *, output: bool = False):
    """Every X/Y homing of the tools goes through here. With Z unhomed, a z_hop homing
    lifts Z blindly on each call and leaves it unhomed, so a job re-homing X/Y again and
    again climbed the gantry into the frame (M18 had unhomed Z; a failed G28 does too:
    Klipper then switches every motor off)."""
    if output and hasattr(kl, 'ensure_output_subscribed'):
        kl.ensure_output_subscribed()
    refuse_blind_z_hop(kl, kl.settings())
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    kl._motion_started = True
    if output:
        return kl.gcode_output(script)
    kl.gcode(script)


class DriverTooHot(RunStopped):
    """A driver warned of over-temperature: the run stops before the driver shuts itself
    down (GSTAT drv_err shuts Klipper down with it, #133)."""

    def __init__(self, message: str, *, section: str = '', why: str = '', hint: str = ''):
        super().__init__(message)
        self.section = section
        self.why = why
        self.hint = hint

    def with_outcome(self, detail: str) -> 'DriverTooHot':
        if self.section and self.why:
            text = '%s overheating (%s): %s%s (#133)' % (self.section, self.why, detail, self.hint)
        else:
            base = re.sub(r':\s*motors off,\s*let it cool', '', str(self.code))
            text = '%s (%s)' % (base, detail)
        return DriverTooHot(text, section=self.section, why=self.why, hint=self.hint)


def _query_xy_motors_state(kl) -> 'tuple[bool, list[str], str]':
    generic_low: 'set[str]' = set()
    if hasattr(kl, 'settings'):
        try:
            generic_low = _generic_xy_stepper_lows(kl.settings())
        except BaseException as exc:
            if _is_stop(exc):
                raise
    if type(kl).__module__.endswith('.klippy'):
        try:
            states = kl.stepper_states()
        except BaseException as exc:
            if _is_stop(exc):
                raise
            return False, [], ' '.join(str(exc).split())
        if not isinstance(states, dict):
            return False, [], 'stepper_enable status missing'
        on = [
            name for name, active in states.items()
            if active and (name.startswith(('stepper_x', 'stepper_y')) or name.lower() in generic_low)
        ]
        return True, on, ''
    if hasattr(kl, 'request'):
        try:
            res = kl.request('objects/query', {'objects': {
                'stepper_enable': ['steppers'],
                'configfile': ['settings'],
            }})
        except BaseException as exc:
            if _is_stop(exc):
                raise
            return False, [], ' '.join(str(exc).split())
        status = (res or {}).get('status') or {}
        if not generic_low:
            cfg = (status.get('configfile') or {}).get('settings')
            if isinstance(cfg, dict):
                generic_low = _generic_xy_stepper_lows(cfg)
        enable = status.get('stepper_enable')
        if isinstance(enable, dict) and isinstance(enable.get('steppers'), dict):
            on = [
                name for name, active in enable['steppers'].items()
                if active and (name.startswith(('stepper_x', 'stepper_y')) or name.lower() in generic_low)
            ]
            return True, on, ''
    return True, [], ''


def finalize_thermal_stop(kl, hot: DriverTooHot, *, busy: bool = False,
                          busy_error: str = '', release_error: str = '',
                          extra_notes: 'list[str] | tuple[str, ...]' = ()) -> DriverTooHot:
    known, on, state_err = _query_xy_motors_state(kl)
    if not busy and not busy_error and not release_error and known and not on and not extra_notes:
        return hot
    if busy and not busy_error:
        if known and on:
            detail = ('print is active, X/Y motors remain enabled (%s); '
                      'pause or stop the print and cool the driver' % ', '.join(on))
        elif known:
            detail = 'print is active, X/Y motor disable skipped; cool the driver'
        else:
            detail = ('print is active and motor state not confirmed (%s); '
                      'check stepper power and cool the driver' % state_err)
    else:
        reasons = [r for r in (
            busy_error,
            release_error,
            state_err,
            ('still enabled: ' + ', '.join(on)) if (known and on) else '',
        ) if r]
        why_unconfirmed = '; '.join(reasons) or 'restore incomplete'
        detail = ('motor disable not confirmed (%s); check stepper power and cool the driver'
                  % why_unconfirmed)
    if extra_notes:
        detail = '%s; %s' % (detail, '; '.join(extra_notes))
    updated = hot.with_outcome(detail)
    line = 'WARNING: ' + str(updated.code)
    _log_restore(line)
    if hasattr(kl, 'gcode'):
        try:
            Screen(kl, False).tell(line)
        except Exception:
            pass
    return updated


def release_on_thermal_stop(kl, hot: DriverTooHot, *, cycle: bool = False,
                            hold: '_SigtermHold | None' = None,
                            release_fn=None):
    if hold is None:
        hold = _SigtermHold()
    hold.hold()
    normal_return = False
    try:
        busy = False
        busy_err = ''
        if hasattr(kl, 'is_printing'):
            try:
                busy = kl.is_printing() is not False
            except BaseException as exc:
                if _is_stop(exc):
                    raise
                busy = True
                busy_err = ' '.join(str(exc).split())
        release_err = ''
        if not busy:
            try:
                if release_fn is not None:
                    release_fn()
                else:
                    release_gantry(kl, cycle=cycle)
            except PrinterBusy as busy_exc:
                busy = True
                if 'cannot check print state' in str(busy_exc):
                    busy_err = ' '.join(str(busy_exc).split())
            except BaseException as exc:
                if _is_stop(exc):
                    raise
                release_err = ' '.join(str(exc).split())
        updated = finalize_thermal_stop(kl, hot, busy=busy and not busy_err,
                                        busy_error=busy_err, release_error=release_err)
        normal_return = True
        if updated is not hot:
            raise updated from hot
    finally:
        hold.release(normal_return, hot)


class KlipperShutdown(RunStopped):
    """Klipper went into shutdown: every command fails from here on (#133)."""


def xy_driver_sections(settings: dict, raw_config=None) -> 'list[str]':
    """The TMC sections of every X/Y motor, twins included."""
    from . import groups
    if groups.is_generic_cartesian(settings):
        layout = groups.inspect_kinematics(settings, raw_config or ())
        return [
            drv.tmc_section
            for g in layout.xy_groups
            for drv in g.drivers
            if drv.tmc_section and drv.supported_driver
        ]
    steppers = {'stepper_x', 'stepper_y'} | {twin for axis in 'xy' for twin in rail_twins(settings, axis)}
    return [name for name in settings if name.startswith('tmc') and name.split(' ', 1)[-1] in steppers]


def protect_toff(kl: Klippy, settings: dict):
    """Parking or a failed temperature check can disable both X and Y, even for one motor."""
    from .analyze import shares_enable
    for section in xy_driver_sections(settings):
        driver, stepper = section.split(' ', 1)
        if driver.removeprefix('tmc') not in tmc.DRIVERS or not shares_enable(settings, stepper):
            continue
        config = driver_config(settings, stepper)
        loaded = tmc.baseline_chopper(config['baseline'], default=config['driver'].default)
        live = require_chopper_before_motion(kl, stepper, loaded)
        if live['toff'] != loaded.toff:
            raise RunStopped('%s has TOFF=%d and no dedicated enable pin. Parking could reset '
                             'TOFF to %d. Check your temporary settings before retrying. Nothing moved.'
                             % (stepper, live['toff'], loaded.toff))


class ThermalGuard:
    """Reads the status Klipper already polls from each X/Y driver, once a second while
    the motor is enabled (None while it is off): the drv_status warning flags, and the
    die temperature a TMC2240 reports. preflight() before the first move of a run,
    check() before every move after that."""

    def __init__(self, kl: Klippy, settings: dict, *, raw_config=None):
        from . import groups
        self.kl = kl
        if raw_config is None and groups.is_generic_cartesian(settings) and hasattr(kl, 'config_sections'):
            try:
                raw_config = kl.config_sections()
            except Exception:
                raw_config = ()
        self.sections = xy_driver_sections(settings, raw_config)
        self.subscribed = False

        def sec_opts(name: str) -> dict:
            sec = settings.get(name) if name in settings else settings.get(name.lower())
            return sec if isinstance(sec, dict) else {}

        # Klipper leaves a TMC2240 at slope_control 0, the slowest switching edges (the
        # most heat); klipper_tmc_autotune sets 3 "to cool down 2240s"
        self.slow = [name for name in self.sections if name.lower().startswith('tmc2240 ')
                     and not int(sec_opts(name).get('driver_slope_control') or 0)
                     and ('autotune_tmc ' + name.split(' ', 1)[1].lower()) not in settings]
        if self.slow:
            print('note: %s at Klipper\'s default slope_control 0, the slowest and hottest '
                  'switching edges; klipper_tmc_autotune sets 3 (driver_SLOPE_CONTROL: 3)'
                  % ', '.join(self.slow))
        # Klipper records hold_current's default, the driver's maximum: not set means the
        # full run current at standstill, and one bridge can then carry the sine peak
        held = [name for name in self.sections if name.lower().startswith('tmc2240 ')
                and float(sec_opts(name).get('hold_current') or float('inf'))
                >= float(sec_opts(name).get('run_current') or 0)]
        if held:
            print('note: %s stay at their full run_current at standstill, so a standstill heats '
                  'the driver like a move (#133): cool the drivers. Klipper advises against a '
                  'hold_current below run_current: a change of current can move a motor'
                  % ', '.join(held))
        self.unreadable = set()
        self.turned_on = []
        # SET_STEPPER_ENABLE leaves motors_sync's applied flag true: its macros would skip
        self.sync = '; then SYNC_MOTORS by hand' if 'motors_sync' in settings \
            and any(rail_twins(settings, axis) for axis in 'xy') else ''

    def check_thermal(self):
        if not self.sections:
            return
        if not self.subscribed:
            # a live copy: checking before every move costs no round trip to Klipper
            self.kl.subscribe_status({section: ['drv_status', 'temperature']
                                      for section in self.sections})
            self.subscribed = True
        status = self.kl.status()
        for section in self.sections:
            values = status.get(section) or {}
            flags = [flag for flag in THERMAL_FLAGS if (values.get('drv_status') or {}).get(flag)]
            temperature = values.get('temperature')
            if temperature is not None and not PLAUSIBLE_DIE_C[0] <= temperature <= PLAUSIBLE_DIE_C[1]:
                if section not in self.unreadable:
                    self.unreadable.add(section)
                    _log_restore('WARNING: %s reports a die temperature of %.0f C, which it cannot '
                                 'have: the guard watches its flags only' % (section, temperature))
                temperature = None
            if flags or (temperature is not None and temperature >= THERMAL_LIMIT_C):
                why = flags[0] if flags else '%.0f C' % temperature
                hint = ('; set driver_SLOPE_CONTROL: 3' if section in self.slow else '') + self.sync
                # the display shows 'FAIL ' and the first characters of this (failure_display)
                raise DriverTooHot('%s overheating (%s): motors off, let it cool%s (#133)'
                                   % (section, why, hint),
                                   section=section, why=why, hint=hint)

    def check(self):
        self.check_thermal()
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)

    def undo_preflight(self):
        turned_on, self.turned_on = self.turned_on, []
        if not turned_on or not _motors_free_to_touch(self.kl):
            return
        self.kl.gcode('\n'.join('SET_STEPPER_ENABLE STEPPER="%s" ENABLE=0' % name
                                for name in turned_on))

    def preflight(self):
        """A driver still hot from an earlier stop must not get a fresh run. Off motors
        publish no status, so enable them (no motion), let Klipper poll, then check. Too
        hot: the gantry goes off again and Z keeps holding (release_gantry)."""
        self.kl._motion_started = False
        if not self.sections:
            return
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        steppers = [name.split(' ', 1)[1] for name in self.sections]
        before = self.kl.stepper_states() if hasattr(self.kl, 'stepper_states') else {}
        if hasattr(self.kl, 'is_printing'):
            refuse_if_printing(self.kl)
        self.turned_on = [stepper for stepper in steppers if not before.get(stepper, False)]
        try:
            self.kl.gcode('\n'.join('SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % _quote_stepper_arg(stepper)
                                    for stepper in steppers))
            time.sleep(PREFLIGHT_SEC)
            self.check()
        except PrinterBusy:
            self.turned_on = []
            raise
        except DriverTooHot as hot:
            self.turned_on = []
            release_on_thermal_stop(self.kl, hot)
            raise
        except BaseException:
            run_restore(self.undo_preflight)
            raise


def rehome_unless_hot(kl: Klippy):
    """The closing re-home of a run. After a thermal stop G28 would put the hot driver
    straight back under current: the gantry is released instead — X/Y off and their
    homing forgotten (FORCE_MOVE has left the head away from where Klipper thinks), Z
    keeps holding and its homing. The on-off cycle: a register restore may have
    re-energized a driver Klipper counts as off. With Z unhomed by then (a failed
    homing), the gantry is released instead of lifting Z."""
    flying = sys.exc_info()[1]
    if isinstance(flying, DriverTooHot):
        release_on_thermal_stop(kl, flying, cycle=True)
        return
    try:
        home_xy(kl, 'G28 X Y')
    except ZNotHomed as refused:
        _log_restore('not re-homing: %s' % refused)
        release_gantry(kl, cycle=True)
        raise


def wake_stepper(kl: Klippy, stepper: str):
    """Enable the stepper BEFORE any register write: enabling re-sends the driver
    registers, and on a stepper without a dedicated enable pin it resets toff (Klipper
    restores its own copy, klipper_tmc_autotune re-applies its value) — a write landing
    before the first move, which enables the motor, would be silently undone."""
    kl.gcode('SET_STEPPER_ENABLE STEPPER=%s ENABLE=1' % _quote_stepper_arg(stepper))


def driver_of(settings: dict, stepper: str) -> 'str | None':
    """The supported TMC driver ('2209') of a stepper's [tmcXXXX <stepper>] section."""
    return supported_driver_of(settings, stepper)


def driver_config(settings: dict, stepper: str, *,
                  tmc_section: str = '', tmc_stepper: str = '') -> dict:
    """One driver as the config sets it up, as Hardware fields: its supported TMC model,
    the chopper registers of its driver_* lines, the stealthChop the config asks for, the
    klipper_tmc_autotune goal."""
    name = driver_of(settings, stepper)
    if name is None:
        raise SystemExit('no supported TMC driver section found for %s' % stepper)
    driver = tmc.DRIVERS[name]
    resolved_tmc_sec = tmc_section or ('tmc%s %s' % (name, stepper))
    section = (
        settings.get(resolved_tmc_sec)
        if resolved_tmc_sec in settings
        else settings['tmc%s %s' % (name, stepper.lower())]
    )
    st_section = settings.get(stepper) if stepper in settings else (settings.get(stepper.lower()) or {})

    baseline = {}
    for register in ('tbl', 'toff', 'hstrt', 'hend') + (('tpfd',) if driver.has_tpfd else ()):
        value = section.get('driver_' + register)
        if value is not None:
            baseline[register] = int(value)

    stealth = None
    if driver.spreadcycle_switch and float(section.get('stealthchop_threshold') or 0) > 0:
        stealth = driver.spreadcycle_switch
    slope = None
    if name == '2240':
        slope = section.get('driver_slope_control', tmc.KLIPPER_DEFAULT_SLOPE_CONTROL)
    return {'stepper': stepper, 'driver': driver, 'baseline': baseline, 'stealth': stealth,
            'tmc_section': resolved_tmc_sec,
            'tmc_stepper': tmc_stepper or (stepper.split()[-1] if ' ' in stepper else stepper),
            'run_current': section.get('run_current'),
            'microsteps': st_section.get('microsteps'),
            'interpolate': section.get('interpolate'),
            'slope_control': slope,
            'autotune': autotune_goal(settings, stepper)}


def detect_hardware(kl: Klippy, axis: str, accel: bool = True) -> Hardware:
    require_current_klipper(kl)                     # every tool that moves starts here
    settings = kl.settings()
    own = driver_config(settings, 'stepper_' + axis)

    spans, centers = {}, {}
    for ax in ('x', 'y'):
        rail = settings.get('stepper_' + ax)
        if rail is None or rail.get('position_max') is None:
            raise SystemExit('unsupported kinematics: no stepper_%s with position_max' % ax)
        lo, hi = float(rail.get('position_min', 0.0)), float(rail['position_max'])
        spans[ax], centers[ax] = hi - lo, (lo + hi) / 2

    kinematics = settings['printer']['kinematics']
    span = min(spans.values()) if 'core' in kinematics or 'hbot' in kinematics else spans[axis]

    # the endstop-referee tools never stream: no demanding a chip they won't use
    chip = resolve_accel_chip(settings, axis, lambda: kl.config_sections()) if accel else ''
    return Hardware(
        kl=kl,
        accel_chip=chip,
        kinematics=kinematics,
        axis_span=span,
        center=(centers['x'], centers['y']),
        max_accel=float(settings['printer']['max_accel']),
        # display_status is usually an implicit runtime object (auto-loaded on
        # Mainsail/Fluidd setups), not a config section — check the live objects
        display='display_status' in kl.object_list(),
        measure_chip=accel_command_chip(settings, chip) if chip else '',
        **own,
    )


def detect_generic_hardware(kl: Klippy, settings: dict, plan, target,
                            *, accel: bool = True) -> Hardware:
    """Build Hardware (and hw.twins) from a resolved GenericMotionTarget without motor-name guessing."""
    require_current_klipper(kl)
    lead = target.group.drivers[0]
    own = driver_config(
        settings,
        lead.stepper_section,
        tmc_section=lead.tmc_section or '',
        tmc_stepper=lead.tmc_command_stepper or '',
    )
    lo, hi = target.axis_range
    span = hi - lo
    center_ax = (lo + hi) / 2.0
    center = (
        (center_ax, target.other_axis_endstop)
        if target.axis == 'x'
        else (target.other_axis_endstop, center_ax)
    )
    chip = target.accel_chip if accel else ''
    hw = Hardware(
        kl=kl,
        accel_chip=chip,
        kinematics='generic_cartesian',
        axis_span=span,
        center=center,
        max_accel=float(settings['printer']['max_accel']),
        display='display_status' in kl.object_list(),
        measure_chip=accel_command_chip(settings, chip) if chip else '',
        axis_name=target.axis,
        group_key=target.group.group_key,
        carriage=target.carriage,
        generic_target=target,
        generic_plan=plan,
        **own,
    )
    hw.twins = [
        replace(
            hw,
            twins=[],
            **driver_config(
                settings,
                drv.stepper_section,
                tmc_section=drv.tmc_section or '',
                tmc_stepper=drv.tmc_command_stepper or '',
            ),
        )
        for drv in target.group.drivers[1:]
    ]
    return hw


def rail_of(hw: Hardware) -> Hardware:
    """hw with the other drivers of its rail (rail_twins) in hw.twins, each set up from
    its own section as detect_hardware sets up the motor's. Asked for by the runs that
    write the rail's registers; the other tools keep driving stepper_x/stepper_y alone."""
    if hw.carriage:
        return hw
    settings = hw.kl.settings()
    hw.twins = [replace(hw, twins=[], **driver_config(settings, twin))
                for twin in rail_twins(settings, hw.stepper.rsplit('_', 1)[-1])]
    return hw


def report_motor_settings(hw: Hardware) -> dict:
    """Log the Klipper configuration for each driver. Its live current can differ."""
    settings = {}
    for drive in hw.rail:
        values = {'run_current': drive.run_current, 'microsteps': drive.microsteps,
                  'interpolate': drive.interpolate}
        if drive.slope_control is not None:
            values['slope_control'] = drive.slope_control
        settings[drive.stepper] = values
        print('Klipper settings for %s: %s' % (drive.stepper, ', '.join(
            '%s=%s' % (key, value if value is not None else 'unknown')
            for key, value in values.items())))
    return settings


def check_motor_settings(stored: dict, settings: dict):
    """Compare only settings the original run recorded. Never backfill older datasets."""
    recorded = recorded_motor_settings(stored)
    for stepper, old in recorded.items():
        if 'slope_control' in old and 'slope_control' not in settings.get(stepper, {}):
            raise SystemExit('start a new dataset (no DATASET=). Cannot confirm slope_control '
                             'for %s with the current drivers.' % stepper)
    for stepper, values in settings.items():
        for key, value in values.items():
            previous = recorded.get(stepper, {}).get(key)
            if key == 'slope_control' and previous is None:
                print('Warning: cannot check the original slope_control for %s. '
                      'If unsure, start a new dataset without DATASET=.' % stepper)
            if previous is not None and value is not None and previous != value:
                raise SystemExit('start a new dataset (no DATASET=): %s %s was %s, now %s'
                                 % (stepper, key, previous, value))


def expected_trial_chopper(drive: Hardware) -> dict:
    active = getattr(drive, '_active_chopper', None)
    if isinstance(active, dict):
        return dict(active)
    base = tmc.baseline_chopper(drive.baseline, default=drive.driver.default).fields()
    if drive.candidate:
        base.update({k: v for k, v in drive.candidate.items() if v is not None})
    return base


def set_rail_fields(kl: Klippy, hw: Hardware, fields: dict):
    """The same registers into every driver of the rail, in one script: SET_TMC_FIELD
    writes at the toolhead's last move time, so all of them switch at one instant. A
    rail's re-home puts them back after (rail.RailMove)."""
    kl.gcode('\n'.join(tmc.set_fields_script(_drive_tmc_stepper(drive), fields) for drive in hw.rail))
    hw.candidate = dict(fields)
    for drive in hw.rail:
        drive.candidate = dict(fields)
        expected = tmc.baseline_chopper(drive.baseline, default=drive.driver.default).fields()
        expected.update({k: v for k, v in fields.items() if v is not None})
        drive._active_chopper = expected
        drive._dirty = True
    if getattr(hw, 'carriage', '') and all(drive.settled for drive in hw.rail):
        for drive in hw.rail:
            live = live_chopper(
                kl, drive.stepper, drive.driver, tmc_stepper=_drive_tmc_stepper(drive)
            )
            if live != drive._active_chopper:
                raise RegistersStuck(
                    'Cannot confirm test registers on %s (expected %s, live %s). '
                    'Check SET_TMC_FIELD and DUMP_TMC.'
                    % (drive.stepper, drive._active_chopper, live)
                )


def build_plan(driver: tmc.Driver, space: tmc.Space, speeds: 'list[int]',
               hearing: tmc.Hearing = tmc.Hearing()) -> 'list[tuple[tmc.Chopper, int]]':
    tpfd_values = list(space.tpfd.values()) if space.tpfd is not None and driver.has_tpfd else [None]
    plan = []
    for combo, tpfd in itertools.product(space.combos(driver), tpfd_values):
        combo = replace(combo, tpfd=tpfd)
        if hearing.skips(combo, driver):
            continue
        plan.extend((combo, speed) for speed in speeds)
    return plan


def refuse_nothing_to_try(driver: tmc.Driver, space: tmc.Space, hearing: tmc.Hearing):
    """Say before anything moves or heats that a run would measure nothing: the driver
    takes no combo of the ranges under the hysteresis cap, or SKIP_AUDIBLE skips them all
    (TBL and TOFF alone set the chopper frequency, so no other register can lift it above
    the limit)."""
    combos = space.combos(driver)
    if not combos:
        # the action first: the display shows its first characters (failure_display)
        uncapped = replace(space, max_hysteresis=tmc.HYST_CAP).combos(driver)
        if uncapped:
            lowest = min(tmc.effective_hysteresis(c) for c in uncapped)
            raise SystemExit('set MAX_HYSTERESIS=%d: the lowest hysteresis of %s on TMC%s is %d'
                             % (lowest, space.ranges_text(), driver.name, lowest))
        raise SystemExit('widen ranges: no combination of %s fits the TMC%s limits'
                         % (space.ranges_text(), driver.name))
    if not hearing.skip:
        return
    top = max(tmc.chopper_freq_hz(c, driver) for c in combos)
    if top < hearing.limit_hz:
        raise SystemExit('SKIP_AUDIBLE leaves nothing to try: the fastest TMC%s chopper the '
                         'TBL/TOFF ranges allow runs at %.1f kHz, below AUDIBLE_KHZ=%g. '
                         'Lower AUDIBLE_KHZ or widen TBL/TOFF'
                         % (driver.name, top / 1000, hearing.limit_hz / 1000))


def fit_measure_time(speeds: 'list[int]', accel: float, limit: float,
                     requested: float, keep_limit: bool = False) -> float:
    """The cruise time that fits the axis at the fastest requested speed. A high
    resonance speed can push the default cruise past the travel limit (measured: motor B
    at 96 mm/s needed 129 mm against a 104 mm cap, which used to abort the tune) — shrink
    instead: ranking is invariant down to ~0.4 s of cruise (window study). keep_limit: the
    limit keeps the bed edges (a rail), the cruise rounds down to stay inside it."""
    fit = min((limit - s * s / accel) / s for s in speeds)
    if fit >= requested:
        return requested
    if fit < MIN_MEASURE_TIME:
        raise SystemExit('even a %.2fs cruise does not fit %.0fmm at %d mm/s — raise --accel'
                         % (MIN_MEASURE_TIME, limit, max(speeds)))
    return int(fit * 100) / 100 if keep_limit else round(fit, 2)


def steady_window(t_end: float, speed: float, accel: float, measure_time: float,
                  guard_fraction: float) -> 'tuple[float, float]':
    """Exact cruise-phase bounds of a trapezoidal move that finished at print time t_end."""
    accel_time = speed / accel
    guard = guard_fraction * measure_time
    return t_end - accel_time - measure_time + guard, t_end - accel_time - guard


def default_dataset_root(stamp: str) -> Path:
    """Under printer_data when present, so Mainsail/Fluidd file manager shows the results."""
    from .dataset import default_datasets_dir
    base = default_datasets_dir()
    root = base / stamp
    index = 2
    while (root / 'manifest.json').exists() or (root / 'measurements.jsonl').exists():
        root = base / ('%s_%d' % (stamp, index))
        index += 1
    return root


def capture_span(path: str) -> float:
    """Seconds of data in a Klipper raw-accel CSV, reading only the file's edges (the
    last line may still be mid-write — skipped defensively)."""
    first = last = None
    with open(path, 'rb') as fh:
        for line in fh:
            if not line.startswith(b'#') and b',' in line:
                first = float(line.split(b',', 1)[0])
                break
        fh.seek(0, os.SEEK_END)
        fh.seek(-min(fh.tell(), 4096), os.SEEK_END)
        for line in reversed(fh.read().splitlines()):
            try:
                last = float(line.split(b',', 1)[0])
                break
            except (ValueError, IndexError):
                continue
    return (last - first) if first is not None and last is not None else 0.0


def capture_dirs() -> 'list[str]':
    """Where accelerometer CSVs land when the console named none: Klipper writes them to
    /tmp, Kalico to klippy's temp directory, its TMPDIR, which a tool RUN_SHELL_COMMAND
    starts inherits."""
    return sorted({os.path.realpath(d) for d in ('/tmp', tempfile.gettempdir())})


WRITTEN = re.compile(r'Writing raw accelerometer data to (.+) file')
CAPTURE_MTIME_SLACK_SEC = 1.0      # a file system with coarse mtimes rounds a fresh file down


def written_files(lines: 'list[str]') -> 'list[str]':
    """The raw files ACCELEROMETER_MEASURE and TEST_RESONANCES name in the console: where
    klippy's TMPDIR put them, also for a tool started over SSH that does not share it."""
    return [match.group(1) for match in map(WRITTEN.search, lines) if match]


def capture_pattern(written: 'list[str]', pattern: str) -> str:
    """The file the console named, else `pattern` in the capture directories."""
    return glob.escape(written[0]) if written else pattern


def capture_files(pattern: str) -> 'list[str]':
    """The files `pattern` names in every capture directory; an absolute pattern names
    its own directory alone."""
    return sorted({path for d in capture_dirs() for path in glob.glob(os.path.join(d, pattern))})


def await_flushed(pattern: str, min_span_sec: float = 0.0, timeout: float = 30.0,
                  poll: float = 0.1, newer_than: float = 0.0) -> str:
    """Wait for a Klipper accel CSV matching `pattern` to appear AND finish flushing.
    The background writer flushes in batches after the command returns — a size that
    merely stopped growing for one poll can still be a TRUNCATED capture (measured: a
    cut sweep read as a phantom 156 Hz peak). Demand the size stay stable across two
    polls AND the capture cover the expected duration. `newer_than`: a file left from an
    earlier run under the same name, where the tool cannot clean up, is not this one."""
    deadline = time.time() + timeout
    last, stable = -1, 0
    while time.time() < deadline:
        files = [path for path in capture_files(pattern) if os.path.getmtime(path) >= newer_than]
        if files:
            path = max(files, key=os.path.getmtime)
            size = os.path.getsize(path)
            stable = stable + 1 if size > 0 and size == last else 0
            last = size
            if stable >= 2 and capture_span(path) >= 0.9 * min_span_sec:
                return path
        time.sleep(poll)
    raise TimeoutError('capture for %s incomplete after %.0fs' % (pattern, timeout))


def wait_for_csv(name: str, min_span_sec: float = 0.0, timeout: float = CSV_WAIT_SEC,
                 written: 'list[str]' = (), newer_than: float = 0.0) -> Path:
    pattern = capture_pattern(list(written), '*-%s.csv' % name)
    try:
        # 0.05s polls: this wait sits on the hot path of EVERY csv measurement, and the
        # old fixed 0.3+0.2s settle alone cost 40-90 minutes over a full grid
        return Path(await_flushed(pattern, min_span_sec, timeout, poll=0.05, newer_than=newer_than))
    except TimeoutError:
        raise TimeoutError('accelerometer csv for %s did not appear/flush: %s'
                           % (name, ' or '.join(searched(pattern))))


def searched(pattern: str) -> 'list[str]':
    """Where capture_files(pattern) looks, for an error to say."""
    return sorted({os.path.join(d, pattern) for d in capture_dirs()})


def drop_stale_csv(name: str):
    for stale in capture_files('*-%s.csv' % name):
        os.unlink(stale)


def now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec='seconds')


def check_force_move_xy(kl: Klippy, center: tuple[float, float] | None = None):
    """G92 can shift the next G0 even when SET_GCODE_OFFSET reports zero.
    FORCE_MOVE counts travel from the planned center without checking the rails."""
    objects = {'gcode_move': ['homing_origin', 'position', 'gcode_position']}
    if center is not None:
        objects['toolhead'] = ['position']

    def xy(position) -> tuple[float, float]:
        if (not isinstance(position, (list, tuple)) or len(position) < 2
                or not all(type(v) in (float, int) and math.isfinite(v) for v in position[:2])):
            raise ValueError('invalid X/Y coordinates')
        return tuple(position[:2])

    try:
        status = kl.request('objects/query', {'objects': objects})['status']
        move = status['gcode_move']
        if any(xy(move['homing_origin'])) or xy(move['position']) != xy(move['gcode_position']):
            raise GantryUnhomed('X/Y G-code offset detected. Check SET_GCODE_OFFSET and G92 '
                                'before retrying with unshifted X/Y coordinates.')
        if center is not None and xy(status['toolhead']['position']) != center:
            raise GantryUnhomed('Head away from center. Check the homing and parking macros '
                                'before moving again.')
    except (KlippyError, OSError, KeyError, TypeError, ValueError, OverflowError) as error:
        raise GantryUnhomed('Cannot confirm X/Y coordinates (%s). Check Klipper and offsets '
                            'before moving again.' % error) from error


def park(kl: Klippy, hw: Hardware, release: bool = True):
    busy = 'parking interrupted. Check the job and home X/Y when idle before moving again'
    refuse_if_printing(kl, busy)
    check_force_move_xy(kl)
    # G90: a macro may have left relative moves on, and G0 would then move by the center
    absolute = kl.absolute_coordinates()
    restore_mode = 'G90' if absolute else 'G91'
    center = tuple(round(value, 1) for value in hw.center)
    homed = False
    try:
        home_xy(kl, 'G28 X Y')
        homed = True
        # A print can take over the queue between the two scripts.
        refuse_if_printing(kl, busy)
        check_force_move_xy(kl)
        park_script = ('G90\nG0 X%.1f Y%.1f F6000\nM400' % center
                       + ('\n' + motors_off_but_z(kl) if release else ''))
        refuse_if_printing(kl, busy)
        kl.gcode(park_script)
        refuse_if_printing(kl, busy)
        if kl.absolute_coordinates() != absolute:
            refuse_if_printing(kl, busy)
            kl.gcode(restore_mode)
    except (PrinterBusy, ZNotHomed):
        raise
    except BaseException:
        if homed or motion_started(kl):
            run_restore(lambda: kl.gcode(restore_mode) if _motors_free_to_touch(kl) else None)
        raise
    check_force_move_xy(kl, center)


def refuse_if_printing(printer, action: str = 'not moving anything'):
    """An unreadable job state must also stop the run, including its other motors."""
    try:
        printing = printer.is_printing()
    except Exception as error:
        raise PrinterBusy('cannot check print state — %s. Check Klipper and retry when idle (%s)'
                          % (action, error)) from error
    if printing is not False:
        raise PrinterBusy('printer is busy printing or paused — %s' % action)


def confirmed(args) -> bool:
    """'Proceed?' before a run moves the printer, asked only at a terminal: a macro's run
    has no one to answer, its stdin is /dev/null (run.sh), where input() fails."""
    if args.yes or not (sys.stdin and sys.stdin.isatty()):
        return True
    if input('Proceed? [y/N] ').strip().lower() in ('y', 'yes'):
        return True
    print('Aborted')
    return False


def _is_stop(exc: 'BaseException | None') -> bool:
    return isinstance(exc, KeyboardInterrupt) or (
        isinstance(exc, SystemExit) and not isinstance(exc.code, str))


def _log_restore(text: str):
    try:
        print(text)
    except OSError:
        pass


class _SigtermHold:
    """Hold SIGTERM across the transition into cleanup and through driver/heater/homing restore."""

    def __init__(self):
        self.previous = None
        self.received = None
        self.active = False

    def hold(self):
        if self.active:
            return
        previous = signal.getsignal(signal.SIGTERM)
        if previous == signal.SIG_IGN:
            return

        def record(signum, frame):
            jobs.mark_stopped()
            self.received = signum, frame
        record._is_sigterm_hold = True

        self.previous = previous
        self.active = True
        try:
            signal.signal(signal.SIGTERM, record)
        except ValueError:
            self.previous = None
            self.active = False

    def release(self, normal_return: bool, flying):
        if not self.active:
            return
        previous = self.previous
        self.previous = None
        self.active = False
        signal.signal(signal.SIGTERM, previous)
        received = self.received
        self.received = None
        if getattr(previous, '_is_sigterm_hold', False):
            if received is not None:
                previous(*received)
            return
        if normal_return and (received is not None or jobs.stop_requested()) and (
                flying is None or refused(flying)):
            if callable(previous) and received is not None:
                previous(*received)
            else:
                sys.exit(143)


def run_restore(*steps, home: 'Klippy | None' = None, after=(), resync: str = '',
                before_home=None, banner: 'str | None' = None,
                hold: '_SigtermHold | None' = None, finalize_hot=True,
                flying_override: 'BaseException | None' = None,
                orig_busy: bool = False,
                preserve_review: bool = False):
    """Finish independent cleanup even on a second Stop. A failed driver or motion
    restore rules out homing on the test settings. Only a successful cleanup may
    lead to another motor, a result or a save."""
    flying = flying_override if flying_override is not None else sys.exc_info()[1]
    if hold is None:
        hold = _SigtermHold()
    hold.hold()
    normal_return = False
    try:
        if banner is not None:
            _log_restore(banner)
        result = _run_restore(steps, home, after, resync, before_home, flying,
                              finalize_hot=finalize_hot, orig_busy=orig_busy,
                              preserve_review=preserve_review)
        normal_return = True
        return result
    finally:
        hold.release(normal_return, flying)


def _run_restore(steps, home, after, resync, before_home, flying, *,
                 finalize_hot=True, orig_busy: bool = False,
                 preserve_review: bool = False):
    orig_flying = flying
    detected_in_restore = None
    failures = []

    def attempt(step):
        try:
            step()
        except BaseException as failure:
            failures.append(failure)
            _log_restore('restore step failed: %s' % failure)

    for step in steps:
        attempt(step)

    had_step_failure = bool(failures)
    step_failures = [failure for failure in failures if not _is_stop(failure)]
    error = None
    busy = False
    busy_err = ''
    thermal_release_err = ''
    if home is not None:
        home_kl = getattr(home, '__chopper_kl__', None) if callable(home) else home

        def _skip_release() -> bool:
            fn = getattr(home, '__chopper_skip_release__', None)
            return bool(callable(fn) and fn())

        # A concurrent print rules out both homing and disabling its motors.
        if before_home is not None:
            try:
                before_home(home_kl if home_kl is not None else home)
            except DriverTooHot as late_hot:
                if not isinstance(flying, DriverTooHot):
                    flying = late_hot
                    detected_in_restore = late_hot
        emergency_hot = isinstance(flying, DriverTooHot)
        busy = orig_busy or isinstance(flying, PrinterBusy)
        if not busy and home_kl is not None and hasattr(home_kl, 'is_printing'):
            try:
                if home_kl.is_printing() is not False:
                    busy = True
                    if not emergency_hot:
                        refuse_if_printing(
                            home_kl, 'final homing skipped; leaving the motors to the print'
                        )
            except PrinterBusy as busy_failure:
                failures.append(busy_failure)
                _log_restore('restore step failed: %s' % busy_failure)
                busy = True
            except BaseException as exc:
                if _is_stop(exc):
                    raise
                busy = True
                busy_err = ' '.join(str(exc).split())
                if not emergency_hot:
                    busy_failure = PrinterBusy(
                        'cannot check print state — final homing skipped (%s)' % busy_err)
                    failures.append(busy_failure)
                    _log_restore('restore step failed: %s' % busy_failure)
        should_finalize_hot = finalize_hot() if callable(finalize_hot) else bool(finalize_hot)
        if emergency_hot:
            if not busy and should_finalize_hot and home_kl is not None and not _skip_release():
                try:
                    release_gantry(home_kl, cycle=True)
                except PrinterBusy as busy_exc:
                    busy = True
                    if 'cannot check print state' in str(busy_exc):
                        busy_err = ' '.join(str(busy_exc).split())
                except BaseException as exc:
                    if _is_stop(exc):
                        raise
                    thermal_release_err = ' '.join(str(exc).split())
        elif step_failures:
            from . import review
            inv_warn = '' if preserve_review else review.try_invalidate()
            joined_steps = '; '.join(dict.fromkeys(
                ' '.join(str(f).split()) for f in step_failures
            ))
            inv_suffix = (' (%s)' % inv_warn) if inv_warn else ''
            error = RegistersStuck('check the X/Y drivers (DUMP_TMC) and motion limits before '
                                   'you home by hand: restore failed (%s)%s%s'
                                   % (joined_steps, resync, inv_suffix))
            _log_restore('Not homing: a driver could not be put back or a motion setting failed. %s'
                         % error)
        elif not had_step_failure and not busy and not isinstance(flying, GantryUnhomed):
            rehome_fn = home if callable(home) else (lambda: rehome_unless_hot(home))
            attempt(rehome_fn)
            home_failures = [failure for failure in failures if not _is_stop(failure)]
            if any(isinstance(failure, PrinterBusy) for failure in home_failures):
                busy = True
            elif home_failures and not isinstance(home_failures[0], ZNotHomed):
                if isinstance(home_failures[0], GantryUnhomed):
                    error = home_failures[0]
                else:
                    error = GantryUnhomed('home X and Y again: the final homing failed (%s)%s'
                                          % (' '.join(str(home_failures[0]).split()), resync))
        release_kl = home_kl
        if (release_kl is not None and not _skip_release()
                and not emergency_hot and not busy
                and (failures or error or isinstance(flying, GantryUnhomed))):
            attempt(lambda: release_gantry_if_idle(release_kl, cycle=True))
    for step in after:
        attempt(step)

    if home is not None and isinstance(flying, DriverTooHot):
        hot_kl = (
            (getattr(home, '__chopper_kl__', None) if callable(home) else home)
            or home
        )
        should_finalize_hot = finalize_hot() if callable(finalize_hot) else bool(finalize_hot)
        if not should_finalize_hot:
            if detected_in_restore is not None:
                raise detected_in_restore from orig_flying
            return False
        extra = (['restore step failed (%s), check DUMP_TMC'
                  % '; '.join(dict.fromkeys(' '.join(str(f).split()) for f in step_failures))]
                 if step_failures else ())
        updated = finalize_thermal_stop(hot_kl, flying, busy=busy and not busy_err,
                                        busy_error=busy_err, release_error=thermal_release_err,
                                        extra_notes=extra)
        if updated is not flying or detected_in_restore is not None:
            raise updated from (orig_flying if detected_in_restore is not None else flying)
        return False

    if not failures:
        return not busy
    real = [failure for failure in failures if not _is_stop(failure)]
    if not real:
        if flying is not None and not refused(flying) and not _is_stop(flying):
            return False
        raise failures[0]
    restore_exc = None
    for failure in real:
        if isinstance(failure, HeaterStuck):
            restore_exc = failure
            break
    if restore_exc is None:
        if isinstance(flying, KlipperShutdown):
            return False
        if isinstance(flying, (GantryUnhomed, RegistersStuck, ZNotHomed, HeaterStuck)):
            return False
        if isinstance(flying, DriverTooHot) and all(isinstance(failure, DriverTooHot) for failure in real):
            return False
        if isinstance(flying, PrinterBusy) and all(isinstance(failure, PrinterBusy) for failure in real):
            return False
        if isinstance(real[0], ZNotHomed):
            restore_exc = real[0]
        else:
            for failure in real:
                refuse_after_shutdown(failure)
            if error is not None:
                restore_exc = error
            else:
                stop_failure = next((f for f in real if isinstance(f, RunStopped)
                                     and not isinstance(f, PrinterBusy)), None)
                if stop_failure is not None:
                    detail = '; '.join(dict.fromkeys(
                        ' '.join(str(f).split()) for f in real
                        if f is not stop_failure and not isinstance(f, PrinterBusy)))
                    restore_exc = (type(stop_failure)('%s (%s)' % (stop_failure, detail))
                                   if detail and detail not in str(stop_failure) else stop_failure)
                elif isinstance(real[0], RunStopped):
                    restore_exc = real[0]
                else:
                    restore_exc = RunStopped(
                        'restore failed: %s. Check the log and printer settings before continuing'
                        % real[0])
    if flying is not None and not refused(flying) and not _is_stop(flying):
        cause = ' '.join(str(flying).split())
        if cause and cause not in str(restore_exc):
            restore_exc = type(restore_exc)('%s (after: %s)' % (restore_exc, cause))
        raise restore_exc from flying
    raise restore_exc


def confirm_home_registers(kl: Klippy, hw: Hardware):
    original = tmc.baseline_chopper(hw.baseline, default=hw.driver.default).fields()
    if live_chopper(kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw)) != original:
        raise GantryUnhomed('Cannot confirm the original registers on %s. Check DUMP_TMC before homing.'
                            % hw.stepper)


def restore_drivers(kl: Klippy, drives, *limits, after=(), resync: str = '',
                    banner: 'str | None' = None, hold: '_SigtermHold | None' = None,
                    flying_override: 'BaseException | None' = None,
                    before_home=None, guard=None):
    orig_flying = sys.exc_info()[1]
    detected_hot = None
    check_thermal = getattr(guard, 'check_thermal', None)
    if flying_override is None and not isinstance(orig_flying, DriverTooHot) and check_thermal is not None:
        try:
            check_thermal()
        except DriverTooHot as hot_now:
            detected_hot = hot_now
            flying_override = hot_now
        except BaseException as exc:
            if _is_stop(exc):
                raise
    if before_home is None and check_thermal is not None:
        before_home = lambda _kl: check_thermal()
    flying = flying_override if flying_override is not None else orig_flying
    is_busy = isinstance(orig_flying, PrinterBusy) or isinstance(flying, PrinterBusy)
    if not is_busy and hasattr(kl, 'is_printing'):
        try:
            is_busy = kl.is_printing() is not False
        except BaseException as exc:
            if _is_stop(exc):
                raise
            is_busy = True
    if is_busy:
        active = [drive for drive in drives if getattr(drive, '_dirty', False)]
    else:
        active = list(drives)
    if is_busy and active and type(kl).__module__.endswith('.klippy'):
        from . import review
        allowed = []
        skipped_notes = []
        for drive in active:
            if untouched_autotune(drive):
                drive._dirty = False
                continue
            baseline_fields = tmc.baseline_chopper(
                drive.baseline, default=drive.driver.default).fields()
            trial_fields = expected_trial_chopper(drive)
            live = live_chopper(kl, drive.stepper, drive.driver, tmc_stepper=_drive_tmc_stepper(drive))
            if live is None:
                skipped_notes.append('%s (could not read live CHOPCONF)' % drive.stepper)
            elif live == trial_fields:
                allowed.append(drive)
            elif live == baseline_fields and not drive.stealth:
                drive._dirty = False
            elif live == baseline_fields and drive.stealth:
                allowed.append(drive)
            else:
                skipped_notes.append('%s (print already changed TMC registers)' % drive.stepper)
        if skipped_notes:
            inv_warn = review.try_invalidate()
            warn = ('check DUMP_TMC on %s: print is active; did not overwrite TMC registers (%s)'
                    % (', '.join(d.stepper for d in active), '; '.join(skipped_notes)))
            if inv_warn:
                warn = '%s; %s' % (warn, inv_warn)
            _log_restore(warn)
            try:
                Screen(kl, False).tell(warn)
            except Exception:
                pass
        active = allowed
    failed_drives: 'set[int]' = set()
    per_drive_steps = []
    for drive in active:
        def _restore_c(drive=drive):
            try:
                restore_chopper(kl, drive)
            except BaseException:
                failed_drives.add(id(drive))
                raise
        per_drive_steps.append(_restore_c)
    for drive in active:
        def _exit_sc(drive=drive):
            try:
                exit_spreadcycle(kl, drive)
            except BaseException:
                failed_drives.add(id(drive))
                raise
        per_drive_steps.append(_exit_sc)
    for drive in active:
        def _confirm_c(drive=drive):
            if drive.settled:
                try:
                    confirm_home_registers(kl, drive)
                except BaseException:
                    failed_drives.add(id(drive))
                    raise
            if id(drive) not in failed_drives:
                drive._dirty = False
        per_drive_steps.append(_confirm_c)
    steps = (*per_drive_steps, *limits)
    result = run_restore(*steps, home=kl, after=after, resync=resync,
                         before_home=before_home, banner=banner, hold=hold,
                         flying_override=flying_override,
                         orig_busy=isinstance(orig_flying, PrinterBusy))
    if detected_hot is not None:
        raise detected_hot from orig_flying
    return result


def accepted_commands(kl: Klippy) -> 'set[str] | None':
    """The G-code commands Klipper takes right now (the gcode object's status): an unknown
    one is no error there, it only prints 'Unknown command', so a channel cannot find out
    by failing. Without [respond] there is no RESPOND or M118, without [display_status]
    no M117, and after a shutdown only what runs then (M118 and RESPOND, not M117).
    None when it cannot be read: then every channel is tried."""
    try:
        status = kl.request('objects/query', {'objects': {'gcode': ['commands']}})
        return set(status['status']['gcode']['commands'])
    except Exception:
        return None


class Screen:
    """Progress to the display via M117 (display_status -> KlipperScreen / LCD / web
    header) and to the console via a prefixed RESPOND (Mainsail / Fluidd / KlipperScreen
    console).

    The console uses a custom prefix rather than M118/`echo: `: KlipperScreen pops up a
    dismissable notification for every `echo: ` line, which during a run would cover the
    panel and swallow touch input (e.g. the Stop button). A non-`echo:` prefix still
    shows in every console but raises no popup.

    The display gets `short` when a text does not fit a 16-character LCD row (a 12864's;
    a 2004 shows 20): the main part first, ASCII only (display_text). The console always
    gets the whole text.

    Each channel is used only where Klipper takes its command (accepted_commands), and
    disables itself on error so a missing one never stops a run. A stage of a longer run
    (`popup=False`: the speed scan and the register search inside CHOPPER_TUNE) ends in
    the console without a popup: the motors still have work to do.
    """

    CONSOLE_PREFIX = 'Chopper:'                     # RESPOND puts the space in itself

    INTERVAL_SEC = 5.0

    def __init__(self, kl: Klippy, display: bool, popup: bool = True):
        self.kl = kl
        commands = accepted_commands(kl)
        self.display = display and (commands is None or 'M117' in commands)
        self.console = commands is None or 'RESPOND' in commands
        self.popup = popup and (commands is None or 'M118' in commands)
        self.last = 0.0

    def update(self, text: str, force: bool = False, short: 'str | None' = None):
        if not (self.display or self.console):
            return
        if not force and time.monotonic() - self.last < self.INTERVAL_SEC:
            return
        self.last = time.monotonic()
        if self.display:
            self.display = self._send('M117 %s' % display_text(short or text))
        self.tell(text)

    def final(self, text: str, short: 'str | None' = None):
        """End-of-run verdict: the display line PLUS a KlipperScreen popup (M118's `echo:`
        raises one), which is the console line too. Popups are banned for progress —
        mid-run they cover the panel and its Stop button — but one is right at the end."""
        if self.display:
            self.display = self._send('M117 %s' % display_text(short or text))
        if self.popup:
            self._send('M118 %s' % console_safe(text))
        else:
            self.tell(text)

    def tell(self, text: str):
        """A console line alone: the display keeps what it shows."""
        if self.console:
            self.console = self._send('RESPOND PREFIX="%s" MSG="%s"' % (
                self.CONSOLE_PREFIX, console_text(text)))

    def _send(self, command: str) -> bool:
        # the display is a best-effort channel: no failure of it may kill a run
        try:
            self.kl.gcode(command)
            return True
        except Exception:
            return False


def tell_next(kl: Klippy, lines: 'list[str]'):
    """The commands to run next, ready to paste, each at the end of its own line: to the
    log, and to the console under the verdict the display keeps."""
    if not lines:
        return
    _log_restore('\n' + '\n'.join(lines))
    screen = Screen(kl, False)
    for line in lines:
        screen.tell(line)


LCD_WIDTH = 16
DISPLAY_ASCII = (('\u2014', '-'), ('\u00b7', '|'), ('\u2192', '>'), ('\u2026', '...'), ('~', '-'))


def display_text(text: str) -> str:
    """A text as M117 shows it on an LCD: it draws bytes, so a character beyond ASCII
    comes out as two or three glyphs of garbage, and '~' starts glyph markup there."""
    for char, plain in DISPLAY_ASCII:
        text = text.replace(char, plain)
    return text.encode('ascii', 'ignore').decode()


def fit_row(head: str, items: 'list[str]') -> str:
    """`head` and as many of `items` as a 16-character LCD row takes, the first first;
    a '+' says some did not fit."""
    if items and len(head) + 1 + len(items[0]) + (1 if len(items) > 1 else 0) > LCD_WIDTH:
        room = max(1, LCD_WIDTH - len(head) - 2)
        return '%s %s+' % (head, items[0][:room])
    row = head
    for index, item in enumerate(items):
        longer = row + (' ' if index == 0 else ',') + item
        rest = index + 1 < len(items)
        if len(longer) + rest > LCD_WIDTH:
            return row + '+'
        row = longer
    return row


def lcd_short(motor: str, tail: str) -> str:
    """Format `<motor> <tail>` within a 16-character LCD row without altering classic A/B/E."""
    full = '%s %s' % (motor, tail)
    if len(motor) <= 1 or len(display_text(full)) <= LCD_WIDTH:
        return full
    clean_motor = display_text(motor).strip() or motor[:1]
    clean_tail = display_text(tail)
    room = LCD_WIDTH - 1 - len(clean_tail)
    if room >= 1:
        return '%s %s' % (clean_motor[:room], clean_tail)
    return clean_tail[:LCD_WIDTH]


def failure_display(message: str) -> str:
    """A failure on the display: 'FAIL' and the reason, which starts with what to do or
    what failed. A 16-character LCD row keeps its first words, the Mainsail header and
    KlipperScreen's status line up to 120 characters."""
    return display_text('FAIL ' + message.split(' FAILED: ', 1)[-1])[:120]


def console_text(text: str) -> str:
    """A display text as RESPOND's MSG: without the tool's name the prefix already gives,
    and with no double quote, which would end MSG."""
    return console_safe(re.sub(r'^Chopper:?\s+', '', text)).replace('"', "'")


def console_safe(text: str) -> str:
    """A console line every console shows: KlipperScreen's reads it as Pango markup and
    drops a line a '<' or '&' makes invalid."""
    return text.replace('<', '\u2039').replace('&', 'and')


def eta_text(seconds: float) -> str:
    if 0 < seconds < 60:
        return '%ds' % max(1, round(seconds))
    return '%d:%02d' % (seconds // 3600, seconds % 3600 // 60)


def enter_spreadcycle(kl: Klippy, hw: Hardware, restores: bool = True):
    """Chopper registers only act in spreadCycle; stealthChop would measure noise.
    Runs after the dry-run/printing guards: it wakes the stepper, reads the live mode
    and forces spreadCycle when needed."""
    wake_stepper(kl, hw.stepper)
    resolve_stealth(kl, hw)
    live = resolve_autotune_baseline(kl, hw, restores)
    hw.settled = True
    hw._active_chopper = tmc.baseline_chopper(hw.baseline, default=hw.driver.default).fields()
    hw._dirty = True
    if hw.stealth:
        field, force, _ = hw.stealth
        print('stealthChop is active: forcing spreadCycle for the test')
        kl.gcode(tmc.set_fields_script(_drive_tmc_stepper(hw), {field: force}))
        if getattr(hw, 'carriage', '') and live_stealth(
                kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw)) is not False:
            raise RegistersStuck(
                'Cannot confirm spreadCycle mode on %s. Check SET_TMC_FIELD and DUMP_TMC.'
                % hw.stepper
            )
    return live


def untouched_autotune(hw: Hardware) -> bool:
    """A run stopped before enter_spreadcycle has written nothing: on autotune's motor
    the config's registers and mode would replace its own, so leave the driver alone.
    Other motors keep the repair of what a killed run left behind."""
    return hw.autotune is not None and not hw.settled


def restore_chopper(kl: Klippy, hw: Hardware):
    """Put back the registers the driver ran before the run (see resolve_autotune_baseline)."""
    if not untouched_autotune(hw):
        fields = tmc.baseline_chopper(hw.baseline, default=hw.driver.default).fields()
        kl.gcode(tmc.set_fields_script(_drive_tmc_stepper(hw), fields))


def exit_spreadcycle(kl: Klippy, hw: Hardware):
    if untouched_autotune(hw):
        return
    if hw.stealth:
        field, _, restore = hw.stealth
        kl.gcode(tmc.set_fields_script(_drive_tmc_stepper(hw), {field: restore}))
    if (hw.settled and hw.driver.spreadcycle_switch
            and live_stealth(kl, hw.stepper, hw.driver, tmc_stepper=_drive_tmc_stepper(hw)) != bool(hw.stealth)):
        raise GantryUnhomed('Cannot confirm the original driver mode on %s. Check DUMP_TMC before homing.'
                            % hw.stepper)


class ShortStreamError(ValueError):
    """M400 finished, but too few accelerometer samples remained in the capture window."""


GENERIC_STREAM_HZ_RANGE = (200.0, 20000.0)


def validate_generic_stream_window(
    data: np.ndarray,
    sliced: np.ndarray,
    steady_start: float,
    steady_end: float,
    *,
    expected_hz: 'float | None' = None,
) -> float:
    """Reject gappy, truncated, rate-collapsed, or XYZ-frozen stream windows on generic_cartesian."""
    if (data.ndim != 2 or data.shape[1] != 4
            or len(data) < MIN_STEADY_SAMPLES
            or not np.isfinite(data).all()):
        raise ShortStreamError('malformed or non-finite accelerometer stream capture')
    if (sliced.ndim != 2 or sliced.shape[1] != 4
            or len(sliced) < MIN_STEADY_SAMPLES
            or not np.isfinite(sliced).all()):
        raise ShortStreamError('only %d valid samples in the steady window' % len(sliced))
    dt_all = np.diff(data[:, 0])
    dt_win = np.diff(sliced[:, 0])
    if not (np.all(dt_all > 0.0) and np.all(dt_win > 0.0)):
        raise ShortStreamError('non-monotonic timestamps in accelerometer stream capture')
    dt_med = float(np.median(dt_all))
    if not (dt_med > 0.0):
        raise ShortStreamError('invalid accelerometer timestamp step')
    fs_med = 1.0 / dt_med
    if not (GENERIC_STREAM_HZ_RANGE[0] <= fs_med <= GENERIC_STREAM_HZ_RANGE[1]):
        raise ShortStreamError(
            'accelerometer sample rate %.1f Hz is outside %g..%g Hz'
            % (fs_med, *GENERIC_STREAM_HZ_RANGE)
        )
    if expected_hz is not None and math.isfinite(expected_hz) and expected_hz > 0.0:
        if not (0.70 * expected_hz <= fs_med <= 1.30 * expected_hz):
            raise ShortStreamError(
                'accelerometer sample rate shifted to %.1f Hz (expected ~%.1f Hz)'
                % (fs_med, expected_hz)
            )
        fs_ref = float(expected_hz)
    else:
        fs_ref = fs_med

    steady_dur = float(steady_end - steady_start)
    if steady_dur > 0.0:
        expected_n = steady_dur * fs_ref
        min_req = max(MIN_STEADY_SAMPLES, int(math.ceil(0.80 * expected_n)))
        if len(sliced) < min_req:
            raise ShortStreamError(
                'only %d of ~%.0f expected samples in the steady window (dropped packets)'
                % (len(sliced), expected_n)
            )
        covered = float(sliced[-1, 0] - sliced[0, 0])
        edge_slack = max(6.0 / fs_ref, 0.15 * steady_dur)
        if covered + edge_slack < steady_dur:
            raise ShortStreamError(
                'steady window covers %.3fs of %.3fs expected span'
                % (covered, steady_dur)
            )
    max_gap = float(np.max(dt_win))
    if max_gap > 8.0 / fs_ref:
        raise ShortStreamError(
            'timestamp gap %.4fs exceeds 8 sample periods at %.0f Hz'
            % (max_gap, fs_ref)
        )

    step_d = np.linalg.norm(np.diff(sliced[:, 1:4], axis=0), axis=1)
    frozen_mask = step_d <= 1e-9
    max_run = 0
    cur_run = 0
    for is_frozen in frozen_mask:
        if is_frozen:
            cur_run += 1
            if cur_run > max_run:
                max_run = cur_run
        else:
            cur_run = 0
    frozen_share = float(np.mean(frozen_mask)) if len(frozen_mask) else 0.0
    med_xyz = np.median(sliced[:, 1:4], axis=0)
    pinned_share = float(np.mean(np.linalg.norm(sliced[:, 1:4] - med_xyz, axis=1) <= 1e-6))
    if max_run >= 8 or frozen_share >= 0.20 or pinned_share >= 0.25:
        raise ShortStreamError(
            'frozen or stuck accelerometer XYZ samples in steady window '
            '(max run %d, unchanged %.0f%%)'
            % (max_run + 1, frozen_share * 100.0)
        )
    return fs_ref


def _prepared_rail_move(kl: Klippy, script: str):
    motion = getattr(kl, '_prepared_rail_move', None)
    if motion is not None and getattr(motion, '_prepared_script', None) == script:
        return motion
    return None


def capture_stream(hw: Hardware, script: str, duration: float,
                   check=None) -> 'tuple[float, np.ndarray]':
    """Run script and return the samples of its last `duration` seconds. Call check()
    after the queue drains, just before sending the script. Check a plain dwell (G4 P<ms>)
    in 1 s pieces because the motors still draw current at standstill (#133)."""
    buffer_sec = getattr(hw.kl, 'buffer_sec', None)
    if isinstance(buffer_sec, (int, float)) and duration > buffer_sec:
        raise ValueError('capture window %.2fs exceeds %.2fs stream buffer' % (duration, buffer_sec))
    hw.kl.gcode('M400')
    dwell = re.fullmatch(r'G4 P(\d+)', script)
    if check is not None and dwell:
        left = int(dwell.group(1))
        while left > 0:
            check()
            if hasattr(hw.kl, 'is_printing'):
                refuse_if_printing(hw.kl)
            hw.kl.gcode('G4 P%d\nM400' % min(1000, left))
            left -= 1000
    else:
        motion = _prepared_rail_move(hw.kl, script)
        eff_check = check
        if eff_check is None and motion is not None and getattr(motion, 'carriage', ''):
            eff_check = getattr(getattr(motion, 'guard', None), 'check', None)
        try:
            if eff_check is not None:
                eff_check()
            if hasattr(hw.kl, 'is_printing'):
                refuse_if_printing(hw.kl)
        except BaseException:
            if motion is not None:
                motion._clear_prepared_move()
            raise
        if motion is not None:
            motion.begin_prepared_move()
        try:
            hw.kl.gcode(script + '\nM400')
        except BaseException as exc:
            if motion is not None:
                motion.abort_prepared_move(exc)
            raise
        if motion is not None:
            motion.confirm_prepared_move()
    t_end = hw.kl.print_time()
    try:
        hw.kl.wait_for_sample(t_end)
    except KlippyError:
        # a shutdown lets the running M400 return and the stream just stops: name the cause
        try:
            info = hw.kl.info()
        except (KlippyError, OSError):
            info = {}
        if info.get('state') == 'shutdown':
            refuse_after_shutdown(KlippyError(info.get('state_message') or 'Printer is shutdown'))
        raise
    samples = hw.kl.samples_between(t_end - duration, t_end)
    if len(samples) < MIN_STEADY_SAMPLES:
        raise ShortStreamError('only %d samples streamed for a %.2fs window' % (len(samples), duration))
    return t_end, np.array(samples, dtype=float)


def capture_csv(hw: Hardware, name: str, script: str, min_span_sec: float = 0.0,
                check=None) -> np.ndarray:
    measure = 'ACCELEROMETER_MEASURE CHIP=%s NAME=%s' % (hw.measure_chip, name)
    if hasattr(hw.kl, 'is_printing'):
        hw.kl.gcode('M400')
        if check is not None:
            check()
        refuse_if_printing(hw.kl)
        steps = [measure, script, 'M400', measure]
    else:
        if check is not None:
            check()
        steps = ['M400', measure, script, 'M400', measure]
    drop_stale_csv(name)
    started = time.time() - CAPTURE_MTIME_SLACK_SEC
    motion = _prepared_rail_move(hw.kl, script)
    if motion is not None:
        motion.begin_prepared_move()
    try:
        lines = hw.kl.gcode_output('\n'.join(steps))
    except ConsoleFenceLost:
        lines = []          # the script ran to its end: the chip stopped and wrote the file
        if motion is not None:
            motion.confirm_prepared_move()
    except BaseException as exc:
        if motion is not None:
            motion.abort_prepared_move(exc)
        if isinstance(exc, KlippyError):
            # Klipper toggles measurement per chip, not per name: a mid-script failure can
            # leave the chip capturing and silently corrupt every following csv
            try:
                hw.kl.gcode(measure)
            except KlippyError:
                pass
        raise
    else:
        if motion is not None:
            motion.confirm_prepared_move()
    csv_path = wait_for_csv(name, min_span_sec, written=written_files(lines), newer_than=started)
    with open(csv_path) as f:
        data = parse_accel_csv(f)
    os.unlink(csv_path)
    return data


def measure_baseline(hw: Hardware, ds: Dataset, args, done: set, *check):
    """The noise floor; check: the guard, when the motors hold under current meanwhile
    (capture_stream)."""
    if 'baseline' in done:
        return
    record = {'id': 'baseline', 'kind': 'baseline', 'source': args.source, 'ts': now()}
    dwell = 'G4 P%d' % int(args.measure_time * 1000)
    lost = 0
    if args.csv:
        data = capture_csv(hw, 'baseline', dwell, args.measure_time, *check)
    else:
        before = hw.kl.overflows
        _, data = capture_stream(hw, dwell, args.measure_time, *check)
        lost = hw.kl.overflows - before
    record['score'] = vibration_score(data, args.trim if args.csv else 0.0)
    if lost:
        record['score']['overflows'] = lost
    if args.raw:
        raw_ref = ds.store_raw_samples('baseline', data)
        if raw_ref is not None:
            record['raw'] = raw_ref
    record['status'] = 'ok'
    ds.append(record)
    if lost:
        print('Baseline unavailable. The accelerometer lost samples at rest.')
    else:
        print('Baseline noise: median magnitude %.1f' % record['score']['median_magnitude'])


def refuse_after_shutdown(error: Exception):
    """Klipper in shutdown answers every command with the same error: a run that went on
    retried 95 moves after a driver shut down (#133). Stop at the first, with its cause."""
    text = str(error)
    if isinstance(error, KlippyDisconnected):
        raise RunStopped('%s. The last command may have run. Check the printer before retrying.'
                         % text) from error
    if 'Printer is shutdown' in text or 'FIRMWARE_RESTART' in text:
        cause = ' '.join(text.split('\n', 1)[0].replace('gcode/script failed: ', '').split())
        raise KlipperShutdown('Klipper shut down (%s): the run stops here; fix the cause, then '
                              'FIRMWARE_RESTART' % cause)


MAX_CONSECUTIVE_OVERFLOWS = 4


def _rail_motion_confirmed(hw: Hardware, motion: 'ForceMove',
                           travel: float, direction: int) -> bool:
    """After M400 on a multi-motor rail, confirm X and Y remain homed at the planned end."""
    kl = getattr(hw, 'kl', None) if hw is not None else None
    if kl is None or not hasattr(motion, 'drives'):
        return True
    if hasattr(kl, 'homed_axes') and not set('xy') <= set(kl.homed_axes()):
        return False
    if hasattr(motion, 'ends') and hasattr(kl, 'request'):
        try:
            status = kl.request('objects/query',
                                {'objects': {'gcode_move': ['gcode_position']}})['status']
            gpos = status['gcode_move']['gcode_position']
            _, end = motion.ends(travel, 1 if direction > 0 else -1)
            if (not isinstance(gpos, (list, tuple)) or len(gpos) < 2
                    or not all(type(v) in (int, float) and math.isfinite(v) for v in gpos[:2])
                    or abs(gpos[0] - end[0]) > 0.05 or abs(gpos[1] - end[1]) > 0.05):
                return False
        except (KlippyError, OSError, KeyError, TypeError, ValueError, OverflowError):
            return False
    return True


def measure_move(hw: Hardware, ds: Dataset, args, record: dict, speed: float, cruise: float,
                 travel: float, direction: int, accel: float, motion: 'ForceMove',
                 attempts: int = 2) -> dict:
    """One move of the run's motion with capture and scoring; cruise is the steady-window
    duration.

    motion is called before each attempt: a retry re-runs the physical move, so drift
    accounting must see it too; it hears of each failed motion attempt (motion.failed).
    """
    duration = travel / speed + speed / accel
    retried_overflows = 0
    retried_short = False
    move_overflowed = False
    move_short = False
    for attempt in range(1, attempts + 1):
        jobs.raise_if_stopped()
        try:
            check = getattr(getattr(motion, 'guard', None), 'check', None)
            if check is not None:
                check()
            if hw is not None and hasattr(hw.kl, 'is_printing'):
                refuse_if_printing(hw.kl)
            motion(direction, travel)
            move = motion.script(travel * direction, speed, accel)
            if args.csv:
                data = capture_csv(hw, record['id'], move, duration)
                record['score'] = vibration_score(data, args.trim)
            else:
                overflows = hw.kl.overflows
                short_err = None
                is_generic_move = bool(
                    getattr(hw, 'carriage', '') or getattr(motion, 'carriage', '')
                )
                try:
                    t_end, data = (
                        capture_stream(hw, move, duration, check)
                        if (is_generic_move and check is not None)
                        else capture_stream(hw, move, duration)
                    )
                except ShortStreamError as err:
                    short_err = err
                lost = hw.kl.overflows - overflows
                if short_err is None:
                    steady = steady_window(t_end, speed, accel, cruise, args.trim)
                    sliced = window(data, *steady)
                    if len(sliced) < MIN_STEADY_SAMPLES:
                        short_err = ShortStreamError(
                            'only %d samples in the steady window' % len(sliced))
                    elif getattr(hw, 'carriage', '') or getattr(motion, 'carriage', ''):
                        try:
                            validate_generic_stream_window(
                                data,
                                sliced,
                                steady[0],
                                steady[1],
                                expected_hz=getattr(motion, 'stream_hz', None),
                            )
                        except ShortStreamError as err:
                            short_err = err
                if (lost or short_err is not None) and not _rail_motion_confirmed(
                        hw, motion, travel, direction):
                    raise (short_err or ValueError(
                        '%d accelerometer overflow(s) with unconfirmed X/Y position' % lost))
                if lost:
                    move_overflowed = True
                    if attempt < attempts:
                        retried_overflows += lost
                        detail = ' (%s)' % short_err if short_err is not None else ''
                        print('  %s: %d accelerometer overflow(s) on attempt %d/%d%s, retrying'
                              % (record.get('id', 'move'), lost, attempt, attempts, detail))
                        continue
                    if short_err is not None:
                        retried_overflows += lost
                        if attempt > 1:
                            record['attempts'] = attempt
                        record['retried_overflows'] = retried_overflows
                        record['retry_reason'] = 'overflow'
                        record['status'] = 'failed'
                        record['error'] = '%d accelerometer overflow(s): %s' % (lost, short_err)
                        print('  %s failed: %s' % (record['id'], record['error']))
                        break
                elif short_err is not None:
                    move_short = True
                    if attempt < attempts:
                        retried_short = True
                        print('  %s: short capture (%s) on attempt %d/%d, retrying'
                              % (record.get('id', 'move'), short_err, attempt, attempts))
                        continue
                    if attempt > 1:
                        record['attempts'] = attempt
                    record['retry_reason'] = 'overflow' if retried_overflows else 'short_capture'
                    if retried_overflows:
                        record['retried_overflows'] = retried_overflows
                    record['status'] = 'failed'
                    record['error'] = str(short_err)
                    print('  %s failed: %s' % (record['id'], record['error']))
                    break
                record['steady'] = [round(steady[0], 6), round(steady[1], 6)]
                record['score'] = vibration_score(sliced, 0.0)
                if lost:
                    record['score']['overflows'] = lost
            # transients over the full capture: reversal clicks live outside the steady slice
            record['score'].update(transients(data))
            if args.raw:
                raw_ref = ds.store_raw_samples(record['id'], data)
                if raw_ref is not None:
                    record['raw'] = raw_ref
            if attempt > 1:
                record['attempts'] = attempt
            if retried_overflows:
                record['retried_overflows'] = retried_overflows
                record['retry_reason'] = 'overflow'
            elif retried_short:
                record['retry_reason'] = 'short_capture'
            record['status'] = 'ok'
            break
        except (KlippyError, TimeoutError, ValueError, OSError) as e:
            refuse_after_shutdown(e)
            motion.failed(e)
            if attempt == attempts:
                if attempt > 1:
                    record['attempts'] = attempt
                if retried_overflows:
                    record['retried_overflows'] = retried_overflows
                    record['retry_reason'] = 'overflow'
                elif retried_short:
                    record['retry_reason'] = 'short_capture'
                record['status'] = 'failed'
                record['error'] = str(e)
                print('  %s failed: %s' % (record['id'], e))
    check_thermal = getattr(getattr(motion, 'guard', None), 'check_thermal', None)
    try:
        ds.append(record)
    except BaseException:
        if check_thermal is not None:
            check_thermal()
        raise
    if attempts > 1 and hasattr(ds, '_consecutive_overflows'):
        unrecovered = ((record.get('status') == 'ok' and record.get('score', {}).get('overflows'))
                       or (record.get('status') == 'failed' and (move_overflowed or move_short)))
        if unrecovered:
            ds._consecutive_overflows += 1
            if ds._consecutive_overflows >= MAX_CONSECUTIVE_OVERFLOWS:
                if check_thermal is not None:
                    check_thermal()
                problem = 'overflowed' if move_overflowed else 'returned short captures'
                raise RunStopped('Accelerometer %s on %d consecutive moves (last %s). '
                                 'Check the sensor connection and bus load before retrying.'
                                 % (problem, ds._consecutive_overflows, record.get('id', 'move')))
        elif record.get('status') == 'ok':
            ds._consecutive_overflows = 0
    if check_thermal is not None:
        check_thermal()
    return record


def run_measurement(hw: Hardware, ds: Dataset, args, combo: tmc.Chopper, speed: int,
                    iteration: int, direction: int, travel: float, accel: float,
                    motion: 'ForceMove', attempts: int = 2) -> dict:
    record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
              'source': args.source, **combo.fields(), 'speed': speed,
              'direction': direction, 'iteration': iteration, 'ts': now()}
    return measure_move(hw, ds, args, record, speed, args.measure_time, travel, direction, accel,
                        motion, attempts)


def resume_after_park(kl: Klippy, hw: Hardware):
    """Check the registers after a fresh enable. Only a run that set a candidate
    may write its chopper back. Map must preserve the owner's live settings."""
    wake_stepper(kl, hw.stepper)
    if hw.driver.spreadcycle_switch and (hw.candidate or hw.stealth):
        field, force, _ = hw.driver.spreadcycle_switch
        kl.gcode(tmc.set_fields_script(hw.stepper, {field: force}))
    expected = tmc.baseline_chopper(hw.baseline, default=hw.driver.default).fields()
    if hw.candidate:
        expected.update(hw.candidate)
        kl.gcode(tmc.set_fields_script(hw.stepper, expected))
    if live_chopper(kl, hw.stepper, hw.driver) != expected or (
            hw.driver.spreadcycle_switch and live_stealth(kl, hw.stepper, hw.driver) is not False):
        raise RegistersStuck('Cannot confirm the test registers after homing. Check DUMP_TMC.')
    hw._active_chopper = dict(expected)
    hw._dirty = True


def repark(kl: Klippy, hw: Hardware):
    """Home on the same baseline each time. A G28 macro or a fresh enable may reset TOFF."""
    try:
        if hw.candidate:
            restore_chopper(kl, hw)
        exit_spreadcycle(kl, hw)
        confirm_home_registers(kl, hw)
        hw._dirty = False
        try:
            park(kl, hw)
        except (KlippyError, ValueError, TimeoutError, OSError) as failure:
            refuse_after_shutdown(failure)
            raise GantryUnhomed('Mid-run homing failed (%s). Home X and Y again.' % failure)
        resume_after_park(kl, hw)
    except (KlippyError, ValueError, TimeoutError, OSError) as failure:
        refuse_after_shutdown(failure)
        raise RegistersStuck('Check the drivers before continuing. Re-home failed (%s).' % failure)


def make_parker(kl: Klippy, hw: Hardware, guard: 'ThermalGuard | None' = None, rehome=repark):
    """Consulted before every physical move, retries included: stops on a driver
    over-temperature warning, re-homes on the periodic cadence and whenever accumulated
    net drift would leave the move no safe headroom — retries and direction-unbalanced
    resumes must never random-walk into a rail."""
    state = {'moves': 0, 'net': 0.0}
    headroom = hw.axis_span / 2 - 10.0
    guard = guard or ThermalGuard(kl, kl.settings())

    def before_move(direction: int, travel: float):
        guard.check()
        if state['moves'] >= PARK_INTERVAL_MOVES or abs(state['net'] + direction * travel) > headroom:
            print('Re-homing to reset accumulated drift')
            rehome(kl, hw)
            state['moves'] = 0
            state['net'] = 0.0
        state['moves'] += 1
        state['net'] += direction * travel
    return before_move


class ForceMove:
    """How a run moves the motor it measures when it is alone on its axis: a FORCE_MOVE of
    its stepper alone, out from the center of the bed and back. Klipper keeps no position
    for it: the gantry and head motors go off before the first move, and make_parker
    re-homes before the drift could reach a rail. The run takes from here the G-code of
    each move, the travel a move may take, the accel, the preparation and the way back,
    and calls it before each attempt of a move. A motor with twins moves as a rail
    (rail.RailMove), the same way round."""

    standstill = ()                     # no check while the noise floor runs: motors off
    speed_cap = float('inf')            # FORCE_MOVE knows no max_velocity

    def __init__(self, kl: Klippy, hw: Hardware):
        check_force_move_xy(kl)
        self.kl = kl
        self.hw = hw
        self.limit = min(hw.axis_span * MOVE_MARGIN, hw.axis_span / 2 - 10.0)
        self.default_accel = hw.max_accel / 10
        self.guard = None
        self.parker = None

    def accel(self, asked: 'float | None', top: float, cruise: float) -> float:
        return asked or self.default_accel

    def plan(self, moves: 'list[tuple[float, float]]', extension: 'int | None' = None):
        """A rail says here what it will do; one motor's plan line is the run's own."""

    def manifest_fields(self) -> dict:
        if self.hw.driver.has_tpfd:
            return {'rail_tpfd': {drive.stepper: (drive.baseline or {}).get('tpfd', self.hw.driver.default.tpfd)
                                  for drive in self.hw.rail}}
        return {}

    def script(self, distance: float, speed: float, accel: float) -> str:
        return ('FORCE_MOVE STEPPER=%s DISTANCE=%.3f VELOCITY=%.1f ACCEL=%.0f'
                % (self.hw.stepper, distance, speed, accel))

    def prepare(self):
        self.preflight()
        try:
            self.park()
        except PrinterBusy:
            raise
        except BaseException:
            cleanup = ((lambda: release_gantry_if_idle(self.kl))
                       if motion_started(self.kl) else self.undo_preflight)
            run_restore(cleanup)
            raise

    def preflight(self):
        """Check X/Y, Z and temporary TOFF before the driver temperature poll enables X/Y."""
        check_force_move_xy(self.kl)
        settings = self.kl.settings()
        self.guard = ThermalGuard(self.kl, settings)
        refuse_blind_z_hop(self.kl, settings)
        protect_toff(self.kl, settings)
        self.guard.preflight()

    def undo_preflight(self):
        undo = getattr(self.guard, 'undo_preflight', None)
        if undo is not None:
            undo()
        else:
            release_gantry_if_idle(self.kl)

    def park(self):
        print('Preparing: home XY, park at center, switch the gantry and head motors off')
        park(self.kl, self.hw)
        self.parker = make_parker(self.kl, self.hw, self.guard)

    def __call__(self, direction: int, travel: float):
        self.parker(direction, travel)

    def failed(self, error: Exception):
        """The retry runs the same move again."""

    def restore(self, *after, banner: 'str | None' = None, hold: '_SigtermHold | None' = None):
        return restore_drivers(self.kl, self.hw.rail, after=after, banner=banner,
                               hold=hold, guard=self.guard)


def measure_combo(hw: Hardware, ds: Dataset, args, combo: tmc.Chopper, speeds: 'list[int]',
                  iterations: int, first_iteration: int, travel: float, accel: float,
                  done: set, motion: ForceMove, pending: 'dict | None' = None,
                  *, iteration_slots: 'list[int] | None' = None,
                  phase: str = 'search',
                  recheck_slots: 'set[int] | None' = None
                  ) -> 'tuple[int, int, list[float], int]':
    """Count individual new moves, but score only complete forward/return pairs.
    A resumed search can finish a pair whose first good move is in pending."""
    check = getattr(getattr(motion, 'guard', None), 'check', None)
    if check is not None:
        check()
    if hw is not None and hasattr(hw.kl, 'is_printing'):
        refuse_if_printing(hw.kl)
    set_rail_fields(hw.kl, hw, combo.fields())
    ok = failed = clicks = 0
    magnitudes = []
    slots = (iteration_slots if iteration_slots is not None
             else range(first_iteration, first_iteration + iterations))
    for speed in speeds:
        for iteration in slots:
            pair = []
            for direction in (1, -1):
                mid = measurement_id(combo, speed, iteration, direction)
                if mid in done:
                    if pending and mid in pending:
                        pair.append(pending[mid]['score'])
                    continue
                prev_phase = getattr(ds, '_move_phase', None)
                ds._move_phase = ('recheck' if (recheck_slots and iteration in recheck_slots)
                                  else phase)
                try:
                    record = run_measurement(hw, ds, args, combo, speed, iteration, direction,
                                             travel, accel, motion)
                finally:
                    ds._move_phase = prev_phase
                if record['status'] != 'ok':
                    failed += 1
                elif not valid_score(record.get('score')):
                    failed += 1
                    print('Invalid measurement %s. Check sensor data and overflows.' % mid)
                else:
                    ok += 1
                    pair.append(record['score'])
            if len(pair) == 2:
                for score in pair:
                    magnitudes.append(score['median_magnitude'])
                    clicks += score.get('clicks', 0)
    return ok, failed, magnitudes, clicks


def rail_snippet(driver: tmc.Driver, steppers: 'list[str]', combo: tmc.Chopper,
                 *, sections: 'list[str] | None' = None) -> str:
    """The config lines of a winner: a section for each driver of the motor's rail."""
    if sections and len(sections) == len(steppers):
        return '\n\n'.join(
            tmc.cfg_snippet(driver, stepper, combo, section=sec)
            for stepper, sec in zip(steppers, sections)
        )
    return '\n\n'.join(tmc.cfg_snippet(driver, stepper, combo) for stepper in steppers)


def shown_registers(hw: Hardware, combo: tmc.Chopper) -> tmc.Chopper:
    """The registers the panel reads back after a save: a winner spelled without tpfd
    leaves the config's TPFD line (or the stock value) in force on a TPFD driver."""
    if hw.driver.has_tpfd and combo.tpfd is None:
        return replace(combo, tpfd=hw.baseline.get('tpfd', hw.driver.default.tpfd))
    return combo


def current_registers(hw: Hardware, stock: tmc.Chopper) -> 'tmc.Chopper | None':
    """The motor's registers before the run, spelled like the run's candidates: tpfd
    None when the run leaves that register alone. None for a rail whose drivers run
    different ones: the motor has no registers of its own to keep."""
    own = set()
    for drive in getattr(hw, 'rail', None) or [hw]:
        current = tmc.baseline_chopper(getattr(drive, 'baseline', None) or {}, default=stock)
        own.add(replace(current, tpfd=None) if stock.tpfd is None else current)
    return own.pop() if len(own) == 1 else None


def block_rivals(hw: Hardware, args) -> 'tuple[list[tmc.Chopper], str]':
    """What the back-to-back rounds measure against the winner: Klipper defaults and the
    motor's own registers, each once, unless the driver cannot take it, it is outside the
    ranges or the hearing skips it; and why the own registers are left out, if they are."""
    hearing = tmc.Hearing.of(args)
    space = tmc.Space.of(args, hw.driver)
    stock = tmc.stock_chopper(hw.driver, getattr(args, 'tpfd', None) is not None)
    current = current_registers(hw, stock)
    why = {None: 'the drivers of the rail run different registers'}
    for combo in (stock, current):
        if combo is None:
            continue
        if tmc.validate(combo, hw.driver) is not None:
            why[combo] = 'past the tmc%s limits' % hw.driver.name
        elif space.outside(combo):
            why[combo] = space.outside(combo)
        elif hearing.skips(combo, hw.driver):
            why[combo] = 'below %g kHz, SKIP_AUDIBLE' % (hearing.limit_hz / 1000)
    return [combo for combo in dict.fromkeys((stock, current)) if combo not in why], \
        why.get(current, '')


def round_order(sets: list, index: int) -> list:
    """The sets in the order round `index`, counted from 0, plays them: as given, and
    reversed every other round. Each pair of rounds plays every set at mirrored places, so
    all the sets get the same mean place, and a drift that grows at a steady rate over the
    run (heat) adds the same to each."""
    return sets if index % 2 == 0 else sets[::-1]


def back_to_back(hw: Hardware, ds: Dataset, args, combos: 'list[tmc.Chopper]',
                 speeds: 'list[int]', travel: float, accel: float, done: set,
                 motion) -> 'tuple[dict, int, int]':
    """Measure the combos in turns, speed by speed, a round at a time, in round_order.
    Every move is fresh: new iterations, past any the dataset holds for these combos, so
    no move the pick saw, or an earlier session took, counts. Returns per combo and round
    the mean magnitude, the clicks and the score with the audible and the click penalties
    but without the ranking's tie-breaker (tmc.edge_penalty), or nothing when a move
    failed; and the counts."""
    from .dataset import active_iteration_slots, retired_iteration_set
    from .search import heard_score
    hearing = tmc.Hearing.of(args)
    manifest = ds.manifest() if hasattr(ds, 'manifest') else {}
    raw_floor = manifest.get('validation_final_floor')
    floor = raw_floor if type(raw_floor) is int else 0
    retired = retired_iteration_set(manifest)
    active_slots = active_iteration_slots(args.iterations + VALIDATE_EXTRA_ITERATIONS, retired)
    active_floor = (max(active_slots) + 1) if active_slots else 0
    taken = [record['iteration'] for record in ds.records()
             if record.get('kind') == 'move' and type(record.get('iteration')) is int]
    first = max([active_floor, floor] + [i + 1 for i in taken])
    ok = failed = 0
    for index in range(BACK_TO_BACK_ROUNDS):
        for speed in speeds:
            for combo in round_order(combos, index):
                combo_ok, combo_failed, _, _ = measure_combo(
                    hw, ds, args, combo, [speed], 1, first + index, travel, accel, done,
                    motion, phase='final')
                ok += combo_ok
                failed += combo_failed
    measured = {record['id']: record for record in ds.records() if record.get('kind') == 'move'}
    rounds = {}
    for combo in combos:
        rounds[combo] = []
        for index in range(BACK_TO_BACK_ROUNDS):
            moves = [measured.get(measurement_id(combo, speed, first + index, direction))
                     for speed in speeds for direction in (1, -1)]
            if not all(move and move['status'] == 'ok' for move in moves):
                print('The back-to-back comparison is missing one or more moves')
                return {}, ok, failed
            bad = [move for move in moves if not valid_score(move.get('score'))]
            if bad:
                print('Invalid final measurement %s: check sensor data and overflows'
                      % bad[0]['id'])
                return {}, ok, failed
            magnitudes = [move['score']['median_magnitude'] for move in moves]
            clicks = sum(move['score'].get('clicks', 0) for move in moves)
            rounds[combo].append({'iteration': first + index, 'magnitudes': magnitudes,
                                  'magnitude': statistics.mean(magnitudes), 'clicks': clicks,
                                  'score': heard_score(combo, magnitudes, hw.driver, hearing,
                                                       clicks / len(moves))})
    return rounds, ok, failed


def quieter_every_round(rounds: dict, combo: tmc.Chopper, rival: tmc.Chopper,
                        by: str = 'score') -> bool:
    return all(mine[by] < theirs[by] for mine, theirs in zip(rounds[combo], rounds[rival]))


def mean_magnitude(rounds: dict, combo: tmc.Chopper) -> float:
    return statistics.mean(one['magnitude'] for one in rounds[combo])


def penalties_of(hw: Hardware, args, rounds: dict, loser: tmc.Chopper,
                 winner: tmc.Chopper) -> str:
    """What the rounds penalize the loser for and the winner not as much, in words: clicks, a
    chopper frequency below the run's audible limit, or both."""
    hearing = tmc.Hearing.of(args)
    penalties = ['clicks'] if any(mine['clicks'] > theirs['clicks'] for mine, theirs
                                  in zip(rounds[loser], rounds[winner])) else []
    if hearing.weight and hearing.audible(loser, hw.driver) \
            and not hearing.audible(winner, hw.driver):
        penalties.append('a chopper frequency below the %g kHz audible limit'
                         % (hearing.limit_hz / 1000))
    return ' and '.join(penalties)


def report_winner(hw: Hardware, ds: Dataset, args, screen: Screen, top: int,
                  winner: 'tmc.Chopper | None' = None, rounds: 'dict | None' = None) -> 'dict | None':
    """Print the ranking and recommend a config: `winner` when the caller picked one (the
    best checked combo, never a lucky combo measured once), else the rank 1. With
    `rounds` (back_to_back) the motor's own registers stay unless the winner or Klipper
    defaults beat them in every round, and a gain over Klipper defaults is claimed only
    when the recommendation vibrates less than them in every round, the penalties left
    out, and the gain is 1.01x or more at two decimals. Without rounds, no claim."""
    from .analyze import aggregate, print_selection, print_table, rank
    from .demo import gain, write_state
    ranked = rank(aggregate(ds, False, args.trim), hw.driver, tmc.Hearing.of(args),
                  tmc.Space.of(args, hw.driver))
    if not ranked:
        print('No successful measurements — nothing to recommend')
        return None
    rounds = rounds or {}
    best = next((entry for entry in ranked if entry['chopper'] == winner), ranked[0])['chopper']
    stock = tmc.stock_chopper(hw.driver, getattr(args, 'tpfd', None) is not None)
    current = current_registers(hw, stock)

    def named(combo: tmc.Chopper) -> str:
        return ('your registers ' if combo == current else 'Klipper defaults '
                if combo == stock else 'the best found, ') + combo.label()

    # the incumbent gives way only to a combo that beats it in every round
    chosen = current if current in rounds else best
    beaten = None
    by_penalties = []
    for rival in (best, stock):
        if rival not in rounds or rival in (chosen, beaten):
            continue
        beats = quieter_every_round(rounds, rival, chosen)
        if beats != quieter_every_round(rounds, rival, chosen, by='magnitude'):
            loser, other = (chosen, rival) if beats else (rival, chosen)
            by_penalties.append('In the back-to-back rounds, %s lost to %s because of the '
                                'penalties for %s, not because of vibration'
                                % (named(loser), named(other),
                                   penalties_of(hw, args, rounds, loser, other)))
        if beats:
            chosen, beaten = rival, chosen
    kept = chosen == current != best
    entry = next(entry for entry in ranked if entry['chopper'] == chosen)
    print()
    print_table(ranked, top, entry)
    if chosen != ranked[0]['chopper']:
        print_selection(ranked, entry)
        if rounds:
            print('The best rechecked candidate enters the final comparison. '
                  'Those extra moves can change the ranking.')
        else:
            print('The tuner chooses the best of the rechecked candidates.')
    finale = 'Chopper: %s%s' % ('keep ' if kept else '', chosen.label())
    # 16 LCD characters: kept registers are the motor's own, the word says enough
    short_tail = 'keep' if kept else chosen.compact()
    short = lcd_short(hw.motor, short_tail)
    if kept:
        print('\nKeep your registers %s: the best found, %s, was not quieter than them in '
              'each of %d back-to-back rounds (%.0f -> %.0f)'
              % (current.label(), best.label(), BACK_TO_BACK_ROUNDS,
                 mean_magnitude(rounds, current), mean_magnitude(rounds, best)))
    elif chosen == stock != best:
        print('\nKlipper defaults %s were quieter than %s in each of %d back-to-back rounds: '
              'they are the recommendation (%.0f -> %.0f)'
              % (stock.label(), named(beaten), BACK_TO_BACK_ROUNDS,
                 mean_magnitude(rounds, beaten), mean_magnitude(rounds, stock)))
    if by_penalties:
        print('\n' + '\n'.join(by_penalties))
    improvement = ratio = None
    if stock in rounds and chosen != stock:
        reference, measured = mean_magnitude(rounds, stock), mean_magnitude(rounds, chosen)
        # the claim is less vibration, so it leaves out the penalties for a whine and clicks
        lower = quieter_every_round(rounds, chosen, stock, by='magnitude')
        # two decimals print a gain under 0.5% as 1.00x
        shown = round(reference / measured, 2)
        if lower and shown > 1:
            ratio = reference / measured
            improvement = shown
            print('\nvs Klipper defaults %s, back to back: %s, lower in each of %d rounds '
                  '(%.0f -> %.0f)' % (stock.label(), gain(reference, measured),
                                      BACK_TO_BACK_ROUNDS, reference, measured))
            pct = round((1 - 1 / ratio) * 100)
            finale += ' — %d%% less vibration' % pct
            short = lcd_short(hw.motor, '%s -%d%%' % (short_tail, pct))
        elif lower:
            print('\nvs Klipper defaults %s, back to back: lower vibration in each of %d rounds, '
                  'but by less than 0.5%% on average, so the run claims no gain (%.0f -> %.0f)'
                  % (stock.label(), BACK_TO_BACK_ROUNDS, reference, measured))
        else:
            print('\nvs Klipper defaults %s, back to back: vibration not lower in all %d rounds, '
                  'so no gain this run can tell from noise (%.0f -> %.0f)'
                  % (stock.label(), BACK_TO_BACK_ROUNDS, reference, measured))
    # the panel's vibration column: this run's claim, or none (not an older run's)
    speeds = args.speed.values()
    custom = (hw.driver.has_tpfd and stock.tpfd is None and any(
        (getattr(drive, 'baseline', None) or {}).get('tpfd', hw.driver.default.tpfd)
        != hw.driver.default.tpfd for drive in hw.rail))
    state_key = getattr(hw, 'group_key', None) or args.axis
    write_state(state_key, shown_registers(hw, chosen), ratio,
                speeds[0] if len(speeds) == 1 else None, custom)
    # record the recommendation: save/tune must persist THIS combo, not whatever
    # unvalidated one floats to the top of a later full re-rank
    result = dict(winner=chosen.fields(), kept=kept, improvement=improvement)
    if rounds:
        from .review import report_directions
        result['final_rounds'] = report_directions(rounds, speeds, chosen, current, stock, best,
                                                  custom)
    if getattr(args, 'for_tune', False) or (
        getattr(hw, 'carriage', '') and args.validate and len(speeds) == 1
    ):
        from .review import comparison, tune_ranges
        comparison_data = comparison(rounds, chosen, current, stock)
        if rounds and result['final_rounds']['references']:
            comparison_data['repeatability'] = tune_ranges(rounds, chosen, result['final_rounds'], ds.records())
        if not comparison_data['current']:
            _, reason = block_rivals(hw, args)
            comparison_data['skipped'] = reason or 'no other registers to compare'
        result['tune_comparison'] = comparison_data
    ds.update_manifest(**result)
    if 'tune_comparison' in result and not result['tune_comparison']['current']:
        print('\nNo comparison with your registers. Keep your settings.')
        who = ('Carriage ' + hw.carriage) if getattr(hw, 'carriage', '') else ('Motor ' + hw.motor)
        screen.final('%s: your registers were not compared. Keep your settings.' % who,
                     lcd_short(hw.carriage or hw.motor, 'not compared'))
        return entry
    if hw.autotune is not None:
        # what to do about it the command says once, at its end (what_next, the tune's summary)
        print('\nBest measured (klipper_tmc_autotune manages this motor):\n')
    else:
        print('\nRecommended for printer.cfg:\n')
    rail_sections = [getattr(drive, 'tmc_section', '') for drive in hw.rail]
    print(rail_snippet(hw.driver, [drive.stepper for drive in hw.rail], chosen,
                       sections=rail_sections if any(rail_sections) else None))
    screen.final(finale, short)
    return entry


def run_grid(kl: Klippy, hw: Hardware, ds: Dataset, args, plan, travel: float, accel: float,
             done: set, motion: ForceMove, screen: Screen) -> 'tuple[int, int]':
    from .dataset import active_iteration_slots, retired_iteration_set
    ok = failed = 0
    pending = ds.pending_moves() if done else {}
    retired = retired_iteration_set(ds.manifest()) if hasattr(ds, 'manifest') else set()
    search_slots = active_iteration_slots(args.iterations, retired)
    started = time.monotonic()
    for index, (combo, speed) in enumerate(plan, 1):
        if all(measurement_id(combo, speed, i, d) in done
               for i in search_slots for d in (1, -1)):
            continue
        combo_ok, combo_failed, magnitudes, clicks = measure_combo(
            hw, ds, args, combo, [speed], args.iterations, 0, travel, accel, done, motion,
            pending, **({'iteration_slots': search_slots} if retired else {}))
        ok += combo_ok
        failed += combo_failed
        if magnitudes:
            print('[%d/%d] %s v%d: median %.1f%s'
                  % (index, len(plan), combo.label(), speed,
                     sum(magnitudes) / len(magnitudes), ' clicks %d!' % clicks if clicks else ''))
        if ok + failed:
            remaining = (len(plan) - index) * args.iterations * 2
            eta = remaining * (time.monotonic() - started) / (ok + failed)
            screen.update('Chopper %d%% %d/%d ETA %s'
                          % (100 * index // len(plan), index, len(plan), eta_text(eta)),
                          short=lcd_short(hw.motor, '%d%% ETA %s'
                                          % (100 * index // len(plan), eta_text(eta))))
    done_text = 'Chopper grid done: %d ok, %d failed' % (ok, failed)
    short = lcd_short(hw.motor, 'grid %d fail' % failed)
    if args.validate:
        screen.update(done_text, force=True, short=short)     # the validation still moves the motors
    else:
        screen.final(done_text, short)
    return ok, failed


def validate_top(hw: Hardware, ds: Dataset, args, speeds: 'list[int]', travel: float,
                 accel: float, done: set, motion: ForceMove) -> 'tuple[int, int, tmc.Chopper | None, dict]':
    """Re-measure the top candidates until they hold their place.

    Validating the top-N once and re-ranking the whole grid just floats a fresh
    set of unmeasured lucky combos to the top — the winner's curse survives. So
    keep re-ranking and validating whichever top-N combos aren't validated yet
    until a full top-N is stable (or the round budget runs out), and recommend
    only from the validated set.
    """
    from .analyze import aggregate, rank
    from .dataset import active_iteration_slots, retired_iteration_set
    space = tmc.Space.of(args, hw.driver)
    hearing = tmc.Hearing.of(args)
    val_limit = args.iterations + VALIDATE_EXTRA_ITERATIONS
    retired = retired_iteration_set(ds.manifest()) if hasattr(ds, 'manifest') else set()
    all_val_slots = active_iteration_slots(val_limit, retired)
    extra_val_slots = all_val_slots[args.iterations:]
    max_validated = MAX_VALIDATE_ROUNDS * max(args.validate, 0)
    ok = failed = 0
    # Include the search moves just taken, so only missing moves are repeated.
    done = set(done) | ds.done_ids()
    pending_moves = ds.pending_moves() if hasattr(ds, 'pending_moves') and done else {}

    def combo_complete(combo: tmc.Chopper) -> bool:
        return all(measurement_id(combo, speed, i, d) in done
                   for speed in speeds for i in extra_val_slots for d in (1, -1))

    raw_rounds = ds.manifest().get('validation_rounds') if hasattr(ds, 'manifest') else None
    has_saved_rounds = isinstance(raw_rounds, list)
    stored_rounds = []
    if has_saved_rounds:
        for entry in raw_rounds:
            if isinstance(entry, list):
                parsed = []
                for fields in entry:
                    if isinstance(fields, dict):
                        try:
                            combo = tmc.Chopper(**fields)
                        except TypeError:
                            continue
                        if (tmc.validate(combo, hw.driver) is None
                                and not space.outside(combo)
                                and not hearing.skips(combo, hw.driver)):
                            parsed.append(combo)
                if parsed:
                    stored_rounds.append(parsed)

    ranked = rank(aggregate(ds, False, args.trim, max_iterations=val_limit),
                  hw.driver, hearing, space)
    if has_saved_rounds:
        validated = {combo for r in stored_rounds for combo in r if combo_complete(combo)}
    else:
        validated = {entry['chopper'] for entry in ranked if combo_complete(entry['chopper'])}

    raw_finalist = ds.manifest().get('validation_finalist') if hasattr(ds, 'manifest') else None
    saved_finalist = None
    if isinstance(raw_finalist, dict):
        try:
            candidate = tmc.Chopper(**raw_finalist)
        except TypeError:
            candidate = None
        if (candidate is not None
                and all(type(v) is int for v in candidate.fields().values())
                and (space.tpfd is None) == (candidate.tpfd is None)
                and tmc.validate(candidate, hw.driver) is None
                and not space.outside(candidate)
                and not hearing.skips(candidate, hw.driver)
                and combo_complete(candidate)):
            saved_finalist = candidate

    def measure_round(round_combos: 'list[tmc.Chopper]') -> bool:
        nonlocal ok, failed
        remaining = [combo for combo in round_combos if not combo_complete(combo)]
        if remaining:
            print('Validating %d candidate(s) with %d extra iterations each'
                  % (len(remaining), VALIDATE_EXTRA_ITERATIONS))
        for combo in round_combos:
            if combo_complete(combo):
                validated.add(combo)
                continue
            if len(validated) >= max_validated:
                break
            combo_ok, combo_failed, _, _ = measure_combo(
                hw, ds, args, combo, speeds, val_limit, 0,
                travel, accel, done, motion, pending_moves,
                recheck_slots=set(extra_val_slots),
                **({'iteration_slots': all_val_slots} if retired else {}))
            ok += combo_ok
            failed += combo_failed
            if combo_failed:
                print('Could not finish the repeat measurements for %s' % combo.label())
                return False
            for speed in speeds:
                for i in extra_val_slots:
                    for d in (1, -1):
                        done.add(measurement_id(combo, speed, i, d))
            validated.add(combo)
        return True

    for round_combos in stored_rounds[:MAX_VALIDATE_ROUNDS]:
        if not measure_round(round_combos):
            return ok, failed, None, {}

    if saved_finalist is not None and saved_finalist in validated:
        winner = saved_finalist
    else:
        if has_saved_rounds or stored_rounds:
            rounds_used = min(len(stored_rounds), MAX_VALIDATE_ROUNDS)
        elif validated and args.validate > 0:
            rounds_used = min(MAX_VALIDATE_ROUNDS, math.ceil(len(validated) / args.validate))
        else:
            rounds_used = 0

        while rounds_used < MAX_VALIDATE_ROUNDS:
            ranked = rank(aggregate(ds, False, args.trim, max_iterations=val_limit),
                          hw.driver, hearing, space)
            budget = max(0, max_validated - len(validated))
            pending = [entry['chopper'] for entry in ranked[:args.validate]
                       if entry['chopper'] not in validated][:budget]
            if not pending:
                break
            stored_rounds.append(pending)
            if hasattr(ds, 'update_manifest'):
                ds.update_manifest(validation_rounds=[[c.fields() for c in r] for r in stored_rounds])
            rounds_used += 1
            if not measure_round(pending):
                return ok, failed, None, {}
        ranked = rank(aggregate(ds, False, args.trim, max_iterations=val_limit),
                      hw.driver, hearing, space)
        winner = next((entry['chopper'] for entry in ranked if entry['chopper'] in validated), None)
    rounds = {}
    if winner is not None:
        rivals, left_out = block_rivals(hw, args)
        stock = tmc.stock_chopper(hw.driver, getattr(args, 'tpfd', None) is not None)
        current = current_registers(hw, stock)
        if left_out and current != winner:
            print('Your registers%s are not measured back to back (%s): the winner is not '
                  'checked against them' % (' ' + current.label() if current else '', left_out))
        combos = list(dict.fromkeys([winner] + rivals))
        if len(combos) > 1:
            if hasattr(ds, 'update_manifest'):
                ds.update_manifest(validation_finalist=winner.fields())
            print('Measuring %s back to back, %d rounds: the gain is counted on these moves'
                  % (' / '.join(combo.label() for combo in combos), BACK_TO_BACK_ROUNDS))
            rounds, block_ok, block_failed = back_to_back(hw, ds, args, combos, speeds, travel,
                                                          accel, done, motion)
            ok += block_ok
            failed += block_failed
            if not rounds:
                return ok, failed, None, {}
    return ok, failed, winner, rounds


def show_candidate(screen: Screen, motor: str, count: int, score: float, estimate: 'int | None'):
    # Keep the size of the search visible on a 16-character display. Measurements
    # can take a different path, so the estimate is never a stopping condition.
    if estimate and count <= estimate:
        detail = ' (estimate %d)' % estimate
        short = lcd_short(motor, '%d est %d' % (count, estimate))
    else:
        detail = ''
        short = lcd_short(motor, '%d measured' % count)
    screen.update('Chopper %s cand %d%s: %.0f' % (motor, count, detail, score), short=short)


def resume_descent(ds: Dataset, previous: dict, run: dict, driver: tmc.Driver):
    """Reuse the first candidate of an interrupted search, even if its seed dataset moved.
    A completed search can still supply measurements for a new search in other ranges."""
    if previous.get('search') != 'descent':
        return None
    if previous.get('cleanup_complete') is not False and (
            previous.get('winner') or not previous.get('descent_start')):
        return None
    for key in ('search', 'ranges', 'max_hysteresis', 'audible_khz', 'audible_weight',
                'skip_audible', 'capture', 'trim', 'iterations', 'baseline_registers',
                'axis', 'driver', 'kinematics', 'accel_chip'):
        if previous.get(key) != run.get(key):
            raise SystemExit('Cannot resume an interrupted descent with different %s. '
                             'Start a new dataset without DATASET=.' % key)
    saved = previous.get('descent_start')
    if saved is None and not ds.moves():
        return None
    try:
        start = tmc.Chopper(**saved)
        space = tmc.Space.recorded(run)
        if (all(type(v) is int for v in start.fields().values())
                and (space.tpfd is None) == (start.tpfd is None)
                and space.nearest(start, driver) == start):
            return start
    except (TypeError, ValueError):
        pass
    raise SystemExit('No valid starting registers for the interrupted descent. '
                     'Start a new dataset without DATASET=.')


def run_descent(hw: Hardware, ds: Dataset, args, space: tmc.Space,
                speeds: 'list[int]', travel: float, accel: float, done: set,
                motion: ForceMove, screen: Screen, estimate: 'int | None' = None,
                saved_start: 'tmc.Chopper | None' = None) -> 'tuple[int, int]':
    from .dataset import active_iteration_slots, retired_iteration_set
    from .search import dataset_history, multi_start_descent, seed_start

    stats = {'ok': 0, 'failed': 0, 'candidates': 0}
    hearing = tmc.Hearing.of(args)
    stock = tmc.stock_chopper(hw.driver, space.tpfd is not None)
    retired = retired_iteration_set(ds.manifest()) if hasattr(ds, 'manifest') else set()
    search_slots = active_iteration_slots(args.iterations, retired)
    history = dataset_history(ds, hw.driver, max_iterations=args.iterations)
    pending = ds.pending_moves() if done else {}

    cache = {combo: measured.score(combo, hw.driver, hearing) for combo, measured in history.items()
             if all(measurement_id(combo, speed, i, d) in done for speed in speeds
                    for i in search_slots for d in (1, -1))}
    if cache:
        print('Resuming: %d candidates already measured' % len(cache))

    def evaluate(combo: tmc.Chopper) -> float:
        if combo in cache:
            return cache[combo]
        if hearing.skips(combo, hw.driver):
            cache[combo] = float('inf')
            return cache[combo]
        combo_ok, combo_failed, magnitudes, combo_clicks = measure_combo(
            hw, ds, args, combo, speeds, args.iterations, 0, travel, accel, done, motion,
            pending, **({'iteration_slots': search_slots} if retired else {}))
        stats['ok'] += combo_ok
        stats['failed'] += combo_failed
        measured = history[combo]
        measured.magnitudes.extend(magnitudes)
        measured.clicks += combo_clicks
        score = measured.score(combo, hw.driver, hearing)
        cache[combo] = score
        note = (' audible' if hearing.audible(combo, hw.driver) else '') \
            + (' clicks %d!' % measured.clicks if measured.clicks else '')
        print('  %s -> %s' % (combo.label(),
                              'failed' if score == float('inf') else '%.1f%s' % (score, note)))
        if magnitudes:
            stats['candidates'] += 1
            show_candidate(screen, hw.motor, stats['candidates'], score, estimate)
        return score

    # A managed driver exposes its real registers only after it has been enabled.
    managed = {drive.stepper: drive.baseline for drive in hw.rail if drive.autotune is not None}
    if saved_start is not None:
        if managed != ds.manifest().get('descent_managed', {}):
            raise SystemExit('Cannot resume with different managed registers. '
                             'Start a new dataset without DATASET=.')
        start = saved_start
        print('Resuming from the recorded start %s' % start.label())
    else:
        start = (seed_start(Dataset.open(args.seed_from), hw.driver, hearing) if args.seed_from
                 else tmc.baseline_chopper(hw.baseline, default=stock))
        # One TPFD spelling per run, after clamping the seed to the search ranges.
        start = space.nearest(replace(start, tpfd=None if stock.tpfd is None else (
            start.tpfd if start.tpfd is not None else stock.tpfd)), hw.driver)
        ds.update_manifest(descent_start=start.fields(), descent_managed=managed)
        if args.seed_from:
            print('Seeded from %s: starting at %s' % (args.seed_from, start.label()))

    best = multi_start_descent(hw.driver, space, start, evaluate)
    if cache[best] != float('inf'):
        print('Descent best %s' % best.label())
    return stats['ok'], stats['failed']


def motion_text(manifest: dict) -> str:
    steppers = measured_steppers(manifest)
    if manifest.get('motion') == 'generic_carriage':
        return '%s (carriage %s) by CHOPPER_GUARD_MOVE' % (
            ', '.join(steppers), manifest.get('carriage') or '?')
    return ('%s together by G1' % ', '.join(steppers) if manifest.get('motion') == 'rail'
            else '%s alone by FORCE_MOVE' % steppers[0])


def refuse_other_motion(stored: dict, run: dict):
    """A dataset resumes only on the exact motor or rail it measured, moved the way it moved
    them: mixing two motors into one dataset could save untested registers onto the first."""
    from . import groups

    is_generic_ds = (
        stored.get('motion') == 'generic_carriage'
        or run.get('motion') == 'generic_carriage'
        or stored.get('group_key') is not None
        or run.get('group_key') is not None
    )
    exc_cls = groups.GenericCartesianMotionBlocked if is_generic_ds else SystemExit
    if (stored.get('group_key') or run.get('group_key')) and stored.get('group_key') != run.get('group_key'):
        raise exc_cls(
            'start a new dataset (no DATASET=): dataset is for %s, this run is for %s; '
            'use SEED_FROM= to start another carriage from that dataset'
            % (stored.get('group_key') or stored.get('axis'),
               run.get('group_key') or run.get('axis'))
        )
    if (stored.get('kinematics') is not None
            and run.get('kinematics') is not None
            and stored['kinematics'] != run['kinematics']):
        raise exc_cls(
            'start a new dataset (no DATASET=): dataset used kinematics %s, this run uses %s'
            % (stored['kinematics'], run['kinematics'])
        )
    if (stored.get('accel_chip') is not None
            and run.get('accel_chip') is not None
            and stored['accel_chip'] != run['accel_chip']):
        raise exc_cls(
            'start a new dataset (no DATASET=): dataset measured with accelerometer %s, '
            'this run selected %s'
            % (stored['accel_chip'], run['accel_chip'])
        )
    if is_generic_ds:
        stored_url = groups.normalize_moonraker_url(stored.get('moonraker_url'))
        run_url = groups.normalize_moonraker_url(run.get('moonraker_url'))
        if stored_url != run_url:
            raise groups.GenericCartesianMotionBlocked(
                'start a new dataset (no DATASET=) or pass matching URL=: dataset was '
                'measured on Moonraker %s, this run uses %s'
                % (groups.redact_moonraker_url(stored_url), groups.redact_moonraker_url(run_url))
            )
        stored_sock = str(stored.get('klippy_socket') or '').strip()
        run_sock = str(run.get('klippy_socket') or '').strip()
        if stored_sock and run_sock and stored_sock != run_sock:
            raise groups.GenericCartesianMotionBlocked(
                'start a new dataset (no DATASET=) or pass matching SOCKET=: dataset was '
                'measured on Klippy socket %s, this run uses %s'
                % (stored_sock, run_sock)
            )
        if not groups.is_complete_generic_hardware_binding(stored):
            raise groups.GenericCartesianMotionBlocked(
                'start a new dataset (no DATASET=): dataset lacks a complete '
                'generic_cartesian hardware binding'
            )
        if not groups.is_complete_generic_hardware_binding(run):
            raise groups.GenericCartesianMotionBlocked(
                'start a new dataset (no DATASET=): current run lacks a complete '
                'generic_cartesian hardware binding'
            )
        for gkey in (
            'motion',
            'group_key',
            'carriage',
            'carriages',
            'peer_carriages',
            'group_kind',
            'steppers',
            'tmc_sections',
            'tmc_steppers',
            'kin_coeffs',
            'hardware_binding',
            'raw_hardware_binding',
            'vector',
            'axis_safe_range',
            'accel_chip',
            'kinematics',
        ):
            if stored.get(gkey) != run.get(gkey):
                raise groups.GenericCartesianMotionBlocked(
                    'start a new dataset (no DATASET=): dataset %s (%r) does not match '
                    'current generic_cartesian binding (%r)'
                    % (gkey, stored.get(gkey), run.get(gkey))
                )
    if 'stepper' in stored and 'stepper' in run:
        if (stored.get('motion'), measured_steppers(stored)) != (run.get('motion'), measured_steppers(run)):
            hint = ('; use SEED_FROM= to start another motor from that dataset'
                    if stored.get('stepper') != run.get('stepper') else '')
            # the action first: the display shows its first characters (failure_display)
            raise SystemExit('start a new dataset (no DATASET=): this one moved %s, this run moves %s, '
                             'and the two would mix under one combination%s'
                             % (motion_text(stored), motion_text(run), hint))
    if stored.get('axis') is not None and run.get('axis') is not None and stored['axis'] != run['axis']:
        raise SystemExit('start a new dataset (no DATASET=): dataset is for motor %s, this run is for '
                         'motor %s; use SEED_FROM= to start another motor from that dataset'
                         % (motor_label(stored['axis']), motor_label(run['axis'])))
    if stored.get('driver') is not None and run.get('driver') is not None and stored['driver'] != run['driver']:
        raise SystemExit('start a new dataset (no DATASET=): dataset measured TMC%s, this run has TMC%s'
                         % (stored['driver'], run['driver']))


def _check_tpfd_resume(stored: dict, run: dict, *, has_moves: bool = False,
                       managed_steppers: 'set[str] | None' = None):
    driver_name = run.get('driver') or stored.get('driver')
    driver = tmc.DRIVERS.get(driver_name) if isinstance(driver_name, str) else None
    if driver is None or not driver.has_tpfd:
        return
    stored_ranges = stored.get('ranges')
    run_ranges = run.get('ranges')
    if isinstance(stored_ranges, dict) and isinstance(run_ranges, dict):
        old_swept = stored_ranges.get('tpfd') is not None
        new_swept = run_ranges.get('tpfd') is not None
        if old_swept != new_swept:
            raise SystemExit('refusing to resume: dataset %s TPFD, this run %s TPFD; '
                             'start a new dataset without DATASET='
                             % ('swept' if old_swept else 'kept fixed',
                                'sweeps' if new_swept else 'keeps fixed'))
        if new_swept:
            return
    confirmed = stored.get('confirmed_rail_tpfd')
    if has_moves:
        steppers = measured_steppers(stored)
        if (not isinstance(confirmed, dict)
                or set(confirmed) != set(steppers)
                or any(type(v) is not int for v in confirmed.values())):
            raise SystemExit('refusing to resume: dataset does not confirm post-homing '
                             'fixed TPFD for %s; start a new dataset without DATASET='
                             % ', '.join(steppers))
    if len(measured_steppers(run)) > 1 or len(measured_steppers(stored)) > 1:
        if not (isinstance(stored.get('rail_tpfd'), dict) and isinstance(run.get('rail_tpfd'), dict)):
            raise SystemExit('refusing to resume: dataset does not record fixed TPFD for every '
                             'driver on the axis; start a new dataset without DATASET=')
    if (stored.get('autotune') or run.get('autotune')) and not isinstance(stored.get('rail_tpfd'), dict):
        raise SystemExit('refusing to resume: dataset does not record live fixed TPFD under '
                         'klipper_tmc_autotune; start a new dataset without DATASET=')
    managed_skip = set(managed_steppers or ())
    recorded = confirmed if isinstance(confirmed, dict) else stored.get('rail_tpfd')
    if isinstance(recorded, dict) and isinstance(run.get('rail_tpfd'), dict):
        rec_cmp = {k: v for k, v in recorded.items() if k not in managed_skip}
        run_cmp = {k: v for k, v in run['rail_tpfd'].items() if k not in managed_skip}
        if rec_cmp != run_cmp:
            raise SystemExit('refusing to resume: fixed driver TPFD changed (%s vs %s); '
                             'start a new dataset without DATASET='
                             % (recorded, run['rail_tpfd']))
        return
    if managed_skip:
        return
    old_base = stored.get('baseline_registers')
    new_base = run.get('baseline_registers')
    if isinstance(old_base, dict) and isinstance(new_base, dict):
        old_tpfd = old_base.get('tpfd', driver.default.tpfd)
        new_tpfd = new_base.get('tpfd', driver.default.tpfd)
        if old_tpfd != new_tpfd:
            raise SystemExit('refusing to resume: fixed driver TPFD was %s, now %s; '
                             'start a new dataset without DATASET=' % (old_tpfd, new_tpfd))


def check_dataset_tpfd_records(ds: Dataset, space: tmc.Space, driver: tmc.Driver):
    if not driver.has_tpfd:
        return
    want_tpfd = space.tpfd is not None
    for row in ds.moves():
        if (row.get('tpfd') is not None) != want_tpfd:
            raise SystemExit('refusing to resume: dataset records do not match current TPFD mode; '
                             'start a new dataset without DATASET=')


def resolve_resumed_validation_rounds(ds: Dataset, previous: dict, driver: tmc.Driver,
                                      space: tmc.Space, hearing: tmc.Hearing, speeds: 'list[int]',
                                      args, done: set) -> 'list[list[dict]] | None':
    from collections import defaultdict
    import statistics as _stats
    from .analyze import rank
    from .dataset import active_iteration_slots, move_combo, retired_iteration_set

    val_limit = args.iterations + VALIDATE_EXTRA_ITERATIONS
    retired = retired_iteration_set(previous)
    all_val_slots = active_iteration_slots(val_limit, retired)
    search_set = set(all_val_slots[:args.iterations])
    extra_set = set(all_val_slots[args.iterations:])

    def combo_complete(combo: tmc.Chopper) -> bool:
        return all(measurement_id(combo, speed, i, d) in done
                   for speed in speeds for i in extra_set for d in (1, -1))

    ranking_rows = [r for r in ds.ranking_moves() if r.get('iteration') not in retired]
    search_combos = {move_combo(r) for r in ranking_rows if r['iteration'] in search_set}

    if 'validation_rounds' in previous:
        raw_rounds = previous.get('validation_rounds')
        round_cap = max(args.validate, previous.get('validate') or 0)
        if (not isinstance(raw_rounds, list) or not 0 <= len(raw_rounds) <= MAX_VALIDATE_ROUNDS
                or round_cap <= 0):
            raise SystemExit('Invalid saved validation_rounds in %s. '
                             'Start a new dataset without DATASET=.' % ds.manifest_path)
        if not raw_rounds:
            return []
        seen = set()
        validated_rounds = []
        for entry in raw_rounds:
            if not isinstance(entry, list) or not 1 <= len(entry) <= round_cap:
                raise SystemExit('Invalid saved validation_rounds in %s. '
                                 'Start a new dataset without DATASET=.' % ds.manifest_path)
            parsed = []
            for fields in entry:
                if not isinstance(fields, dict) or not set(fields) <= {'tbl', 'toff', 'hstrt', 'hend', 'tpfd'}:
                    raise SystemExit('Invalid saved validation_rounds in %s. '
                                     'Start a new dataset without DATASET=.' % ds.manifest_path)
                try:
                    combo = tmc.Chopper(**fields)
                except TypeError:
                    raise SystemExit('Invalid saved validation_rounds in %s. '
                                     'Start a new dataset without DATASET=.' % ds.manifest_path) from None
                if (any(type(v) is not int for v in combo.fields().values())
                        or (space.tpfd is None) != (combo.tpfd is None)
                        or tmc.validate(combo, driver) is not None
                        or space.outside(combo) is not None
                        or hearing.skips(combo, driver)
                        or combo not in search_combos
                        or combo in seen):
                    raise SystemExit('Invalid saved validation_rounds in %s. '
                                     'Start a new dataset without DATASET=.' % ds.manifest_path)
                seen.add(combo)
                parsed.append(combo.fields())
            validated_rounds.append(parsed)
        return validated_rounds

    usable, _ = ds._usable_records()
    val_rows = [r for r in usable if r.get('kind') == 'move'
                and r.get('iteration', -1) in extra_set]
    if not val_rows:
        return None

    extra_combos = {move_combo(r) for r in val_rows}
    val_n = previous.get('validate') if type(previous.get('validate')) is int else args.validate
    if not val_n or val_n <= 0:
        raise SystemExit('Cannot reproduce the interrupted validation round in %s. '
                         'Start a new dataset without DATASET=.' % ds.root)
    max_val = MAX_VALIDATE_ROUNDS * val_n
    sim_validated = set()
    reconstructed = []
    allowed_set = search_set | extra_set

    def aggregate_visible() -> 'list[dict]':
        groups = defaultdict(list)
        clicks = defaultdict(int)
        for row in ranking_rows:
            if row.get('iteration') not in allowed_set:
                continue
            combo = move_combo(row)
            if row['iteration'] in search_set or combo in sim_validated:
                groups[combo].append(row['score']['median_magnitude'])
                clicks[combo] += row['score'].get('clicks', 0)
        return [{'chopper': combo, 'magnitude': _stats.mean(vals),
                 'spread': max(vals) - min(vals), 'n': len(vals), 'clicks': clicks[combo]}
                for combo, vals in groups.items()]

    for _ in range(MAX_VALIDATE_ROUNDS):
        ranked_k = rank(aggregate_visible(), driver, hearing, space)
        budget = max(0, max_val - len(sim_validated))
        pending_k = [e['chopper'] for e in ranked_k[:val_n] if e['chopper'] not in sim_validated][:budget]
        if not pending_k:
            break
        reconstructed.append(pending_k)
        if all(combo_complete(c) for c in pending_k):
            sim_validated.update(pending_k)
        else:
            break

    covered = {c for r in reconstructed for c in r}
    ok = bool(reconstructed) and extra_combos <= covered
    if ok and not all(combo_complete(c) for c in reconstructed[-1]):
        last_round = reconstructed[-1]
        first_inc = next(idx for idx, c in enumerate(last_round) if not combo_complete(c))
        if set(last_round[first_inc + 1:]) & extra_combos:
            ok = False
    if not ok:
        raise SystemExit('Cannot reproduce the interrupted validation round in %s. '
                         'Start a new dataset without DATASET=.' % ds.root)
    return [[c.fields() for c in r] for r in reconstructed]


def _verify_post_wake_fixed_tpfd(kl: Klippy, hw: Hardware) -> 'dict[str, int]':
    rail_tpfd = {}
    for drive in hw.rail:
        configured = (drive.baseline or {}).get('tpfd', drive.driver.default.tpfd)
        if drive.autotune is None and drive.settled:
            live = live_chopper(
                kl, drive.stepper, drive.driver, tmc_stepper=_drive_tmc_stepper(drive)
            )
            if live is None:
                raise RunStopped('Check DUMP_TMC on %s. Cannot confirm fixed TPFD after '
                                 'enabling the motor.' % drive.stepper)
            if live['tpfd'] != configured:
                raise RunStopped('Check motor %s (%s): homing or motor enable changed TPFD '
                                 'to %d (configured TPFD=%d). Update driver_TPFD in your '
                                 'config or pass TPFD= to sweep it.'
                                 % (hw.motor, drive.stepper, live['tpfd'], configured))
        rail_tpfd[drive.stepper] = configured
    return rail_tpfd


def resolve_resumed_validation_finalist(ds: Dataset, previous: dict, hw: Hardware,
                                        space: tmc.Space, hearing: tmc.Hearing,
                                        speeds: 'list[int]', args, done: set,
                                        resumed_rounds: 'list[list[dict]] | None') -> 'dict | None':
    from .analyze import aggregate, rank
    from .dataset import (_valid_coordinates, active_iteration_slots, move_combo,
                          retired_iteration_set)

    driver = hw.driver
    val_limit = args.iterations + VALIDATE_EXTRA_ITERATIONS
    retired = retired_iteration_set(previous)
    pre_final_slots = active_iteration_slots(val_limit, retired)
    pre_final_set = set(pre_final_slots)
    active_floor = (max(pre_final_slots) + 1) if pre_final_slots else val_limit

    def combo_complete(combo: tmc.Chopper) -> bool:
        return all(measurement_id(combo, speed, i, d) in done
                   for speed in speeds for i in pre_final_slots for d in (1, -1))

    if 'validation_finalist' not in previous:
        if previous.get('validation_rounds') == []:
            return None
        raw_floor = previous.get('validation_final_floor')
        floor = max(active_floor, raw_floor) if type(raw_floor) is int else active_floor
        records = ds.records()
        last_pre_final = -1
        for idx, row in enumerate(records):
            if (row.get('kind') == 'move' and type(row.get('iteration')) is int
                    and row['iteration'] in pre_final_set):
                last_pre_final = idx
        final_records = [r for r in records[last_pre_final + 1:]
                         if r.get('kind') == 'move'
                         and type(r.get('iteration')) is int
                         and r['iteration'] >= floor]
        if not final_records:
            return None
        validated_set = ({tmc.Chopper(**fields) for r in resumed_rounds for fields in r}
                         if resumed_rounds else set())
        if (not validated_set
                or not all(combo_complete(c) for c in validated_set)
                or not all(_valid_coordinates(r, previous)
                           and all(type(v) is int for v in move_combo(r).fields().values())
                           for r in final_records)):
            raise SystemExit('Cannot reproduce the interrupted final comparison in %s. '
                             'Start a new dataset without DATASET=.' % ds.root)
        pre_final = aggregate(ds, False, args.trim, max_iterations=val_limit)
        ranked_pre = rank(pre_final, driver, hearing, space)
        winner = next((e['chopper'] for e in ranked_pre if e['chopper'] in validated_set), None)
        rivals, _ = block_rivals(hw, args)
        combos = list(dict.fromkeys([winner] + rivals)) if winner is not None else []
        managed_unknown = (any(d.autotune is not None for d in hw.rail)
                           and not isinstance(previous.get('descent_managed'), dict))
        allowed = set(combos)
        observed = {move_combo(r) for r in final_records}
        extra_ok = managed_unknown and len(observed - allowed) <= 1
        if (winner is None or len(combos) <= 1
                or move_combo(final_records[0]) != winner
                or not (observed <= allowed or extra_ok)):
            raise SystemExit('Cannot reproduce the interrupted final comparison in %s. '
                             'Start a new dataset without DATASET=.' % ds.root)
        return winner.fields()

    raw = previous.get('validation_finalist')
    if not isinstance(raw, dict) or not set(raw) <= {'tbl', 'toff', 'hstrt', 'hend', 'tpfd'}:
        raise SystemExit('Invalid saved validation_finalist in %s. '
                         'Start a new dataset without DATASET=.' % ds.manifest_path)
    try:
        combo = tmc.Chopper(**raw)
    except TypeError:
        raise SystemExit('Invalid saved validation_finalist in %s. '
                         'Start a new dataset without DATASET=.' % ds.manifest_path) from None
    complete = combo_complete(combo)
    in_rounds = (not resumed_rounds
                 or combo in {tmc.Chopper(**fields) for r in resumed_rounds for fields in r})
    if (any(type(v) is not int for v in combo.fields().values())
            or (space.tpfd is None) != (combo.tpfd is None)
            or tmc.validate(combo, driver) is not None
            or space.outside(combo) is not None
            or hearing.skips(combo, driver)
            or not complete
            or not in_rounds):
        raise SystemExit('Invalid saved validation_finalist in %s. '
                         'Start a new dataset without DATASET=.' % ds.manifest_path)
    return combo.fields()


def check_resume(manifest: dict, speeds: 'list[int]', accel: float, measure_time: float,
                 autotune: 'str | None' = None, run: 'dict | None' = None, *,
                 has_moves: bool = False,
                 pending_managed_tpfd: 'set[str] | None' = None):
    """A resumed run must measure under the same physical conditions as the recorded one,
    or the aggregate would silently mix incomparable magnitudes under one combo key: the
    same drivers moved the same way (refuse_other_motion), and klipper_tmc_autotune's
    CoolStep changes the current, so its goal must match too (a manifest from before the
    tool recorded it has no key and is not compared)."""
    if manifest.get('mode') in NON_TUNING_MODES:
        raise SystemExit('refusing to resume a scan or demo as a register search. '
                         'Please start a new dataset without DATASET=')
    if run is not None:
        refuse_other_motion(manifest, run)
        _check_tpfd_resume(
            manifest, run, has_moves=has_moves, managed_steppers=pending_managed_tpfd
        )
    mismatched = [
        '%s: dataset %s vs current %s' % (key, stored, current)
        for key, stored, current in (('speeds', manifest.get('speeds'), speeds),
                                     ('accel', manifest.get('accel'), accel),
                                     ('measure_time', manifest.get('measure_time'), measure_time))
        if stored is not None and stored != current]
    stored = manifest.get('autotune', autotune)
    if stored != autotune:
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('refusing to resume: klipper_tmc_autotune was %s, now %s; start a new '
                         'dataset (no DATASET=)' % (stored or 'off', autotune or 'off'))
    if mismatched:
        raise SystemExit('refusing to resume with different measurement conditions (%s); '
                         'pass the original values or start a new dataset'
                         % '; '.join(mismatched))


def _dataset_slug(hw: Hardware, fallback_axis: str) -> str:
    if hw.carriage:
        return re.sub(r'[^A-Za-z0-9_.-]+', '_', hw.carriage)
    return fallback_axis


def run_collect(args) -> int:
    from . import groups
    from .moonraker import Moonraker
    completed = False
    kl = None
    invalidated_review = False
    generic_plan = None
    try:
        try:
            kl = Klippy(find_socket(args.socket)).connect()
            loaded_settings = kl.settings()
        except BaseException:
            if not args.dry_run:
                from .review import invalidate
                invalidate()
                invalidated_review = True
            raise
        groups.refuse_classic_generic_flags(loaded_settings, args)
        if groups.is_generic_cartesian(loaded_settings):
            groups.reject_generic_moonraker_url_secrets(getattr(args, 'url', None))
            if getattr(args, 'dataset', None) and (Path(args.dataset) / 'manifest.json').exists():
                prev_man = Dataset.open(args.dataset).manifest()
                url_why = groups.generic_moonraker_url_mismatch(
                    prev_man, getattr(args, 'url', None), action='CHOPPER_COLLECT'
                )
                if url_why:
                    raise groups.GenericCartesianMotionBlocked(url_why)
            generic_plan = groups.resolve_generic_cartesian_targets(
                kl, loaded_settings, args, command='collect', allow_multiple=False
            )
            if not args.dry_run:
                groups.verify_generic_klippy_moonraker_match(
                    kl,
                    getattr(args, 'url', None),
                    socket_arg=getattr(args, 'socket', None),
                )

            def _invalidate_generic():
                nonlocal invalidated_review
                if not args.dry_run and not invalidated_review:
                    from .review import invalidate
                    invalidate(only_url=getattr(args, 'url', None))
                    invalidated_review = True

            code, root = collect(
                kl,
                args,
                settings=loaded_settings,
                generic_plan=generic_plan,
                on_before_mutate=_invalidate_generic,
            )
        else:
            if not args.dry_run:
                from .review import invalidate
                invalidate()
                invalidated_review = True
            code, root = collect(kl, args, settings=loaded_settings)
        if root and not code:
            what_next(kl, Dataset.open(root), Moonraker(args.url))
        completed = bool(root) and code == 0
        return code
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        if kl is not None:
            kl.close()
        if not args.dry_run and invalidated_review:
            summary.refresh_safely(kl_cfg,
                                   settings_source='live' if kl_cfg else 'offline',
                                   only_if_home_exists=not completed)


def what_next(kl: Klippy, ds: Dataset, mk):
    """After a register search run on its own: what klipper_tmc_autotune means for its
    result, to the log as CHOPPER_TUNE's summary says it, or how to hear and keep it. mk:
    Moonraker, for the config files (worth_saving)."""
    settings = kl.settings()
    manifest = ds.manifest()
    if ds.moves() and autotune_manages(settings, manifest):
        steppers = measured_steppers(manifest)
        print('\n%s: %s' % (', '.join(steppers), autotune_advice(settings, manifest['driver'],
                                                                  *steppers)))
    tell_next(kl, hear_and_save(settings, ds, mk))


def unconfirmed_advice(path: Path) -> str:
    from .cli import command_line
    return ('Unconfirmed ranking. Review the measurements without changing settings: '
            + command_line('analyze', dataset_opt=str(path)))


def hear_and_save(settings: dict, ds: Dataset, mk) -> 'list[str]':
    """How to hear and keep what a run found; none when it measured nothing or has nothing
    to save (worth_saving)."""
    manifest = ds.manifest()
    if validation_incomplete(manifest) or not ds.ranking_moves() or not worth_saving(settings, [manifest], mk):
        return []
    if not manifest.get('winner'):
        return [unconfirmed_advice(ds.root)]
    from . import review
    from .cli import command_line
    if manifest.get('carriage'):
        from . import groups
        rec_url = groups.normalize_moonraker_url(manifest.get('moonraker_url'))
        url_kw = {'url': rec_url} if rec_url != groups.DEFAULT_MOONRAKER_URL else {}
        advice = [
            'To hear the registers this run found, set them live: '
            + command_line('analyze', carriage=manifest['carriage'], apply=True, **url_kw),
        ]
        if review.compared(manifest):
            line = review.result_line(
                manifest, 'Carriage ' + manifest['carriage'],
                autotune_manages(settings, manifest),
            )
            token = review.publish(
                [line], [manifest], generic=True,
                moonraker_url=manifest.get('moonraker_url'),
            )
            advice.append('To save the registers this run found: ' + save_command([manifest], token))
        else:
            advice.append(
                'Your registers were not compared in paired final rounds; '
                'inspect the measurements with '
                + command_line('analyze', carriage=manifest['carriage'], **url_kw)
            )
        return advice
    # without MOTOR= ANALYZE takes the newest run of any motor
    return ['To hear the registers this run found, set them live: '
            + command_line('analyze', axis=manifest['axis'], apply=True),
            'To save the registers this run found: ' + save_command([manifest])]


def worth_saving(settings: dict, manifests: 'list[dict]', mk) -> 'list[dict]':
    """The runs whose registers a save would write and the driver would keep: not on a motor
    klipper_tmc_autotune rewrites at start, not a winner each driver the run measured (a
    rail's every driver) runs now and gets again at Klipper's next start (analyze.stays:
    settings, then the files through mk). The motor's own registers kept count the same way:
    Klipper may run them from an old copy it read, and then a save still has to write them.
    Files Moonraker does not give leave the config Klipper loaded to judge by: the run is
    over, and its result is in the dataset."""
    from .analyze import AmbiguousConfig, ConfigParseError, configured, stays
    from .moonraker import MoonrakerError

    def stay(manifest: dict) -> bool:
        steppers = measured_steppers(manifest)
        try:
            return stays(mk, settings, manifest['driver'], steppers, manifest['winner'])
        except (MoonrakerError, AmbiguousConfig, ConfigParseError) as failure:
            print('%s. The tool checks what is left to save against the config Klipper loaded, '
                  'not against the config files Klipper reads at its next start' % failure)
            return all(configured(settings, manifest['driver'], stepper, manifest['winner'])
                       for stepper in steppers)
    return [manifest for manifest in manifests
            if not autotune_manages(settings, manifest)
            and not (manifest.get('winner') and stay(manifest))]


def run_motors(manifests: 'list[dict]') -> str:
    """The motors of these runs as MOTOR= takes them ('AB'), or CARRIAGE= list ('xc,ylc')."""
    if manifests and manifests[0].get('carriage'):
        return ','.join(str(manifest['carriage']) for manifest in manifests)
    return ''.join(motor_label(manifest['stepper'].rsplit('_', 1)[-1]) for manifest in manifests)


def save_command(manifests: 'list[dict]', review: 'str | None' = None,
                 *, url: 'str | None' = None) -> str:
    from . import groups
    from .cli import command_line
    if manifests and manifests[0].get('carriage'):
        eff_url = url
        if eff_url is None:
            urls = {groups.normalize_moonraker_url(m.get('moonraker_url')) for m in manifests}
            if len(urls) == 1:
                only_url = next(iter(urls))
                if only_url != groups.DEFAULT_MOONRAKER_URL:
                    eff_url = only_url
        kw: dict = {'carriage': run_motors(manifests), 'review': review}
        if eff_url and groups.normalize_moonraker_url(eff_url) != groups.DEFAULT_MOONRAKER_URL:
            kw['url'] = groups.normalize_moonraker_url(eff_url)
        return command_line('save', **kw)
    return command_line('save', motor=run_motors(manifests), review=review)


def planned_moves(hw: Hardware, args, candidates: int, speeds: 'list[int]') -> int:
    """Count both directions at each speed, allowing for every validation round."""
    iterations = candidates * args.iterations
    if args.validate:
        rechecks = min(candidates, MAX_VALIDATE_ROUNDS * args.validate)
        iterations += rechecks * VALIDATE_EXTRA_ITERATIONS
        rivals, _ = block_rivals(hw, args)
        finalists = min(candidates, 1 + len(rivals))
        if finalists > 1:
            iterations += finalists * BACK_TO_BACK_ROUNDS
    return iterations * len(speeds) * 2


def extra_moves_on_resume(ds: Dataset, args, plan, done: set, space: tmc.Space,
                          retired: 'set[int] | None' = None) -> int:
    """STATUS counts every move in the dataset, including those outside the new plan."""
    from .dataset import active_iteration_slots, retired_iteration_set
    old = (r for r in ds.records() if r.get('kind') == 'move')
    if args.search == 'grid' and not args.validate:
        retired_set = (retired if retired is not None
                       else (retired_iteration_set(ds.manifest()) if hasattr(ds, 'manifest') else set()))
        search_slots = active_iteration_slots(args.iterations, retired_set)
        # A fixed grid only reuses exact IDs. SKIP_AUDIBLE and ITERATIONS can change.
        reused = sum(measurement_id(combo, speed, i, d) in done
                     for combo, speed in plan for i in search_slots for d in (1, -1))
        return sum(1 for _ in old) - reused
    return sum(1 for r in old if not valid_move(r) or space.outside(
        tmc.Chopper(r['tbl'], r['toff'], r['hstrt'], r['hend'], r.get('tpfd'))))


def collect(kl: Klippy, args, popup: bool = True, *,
            settings: 'dict | None' = None,
            generic_plan=None,
            on_before_mutate=None) -> 'tuple[int, str | None]':
    from . import groups
    parameters.check_collect(args)
    args.source = 'csv' if args.csv else 'stream'
    if args.trim is None:
        args.trim = 0.25 if args.csv else 0.1

    from .rail import motion_for
    loaded = settings if settings is not None else kl.settings()
    groups.refuse_classic_generic_flags(loaded, args)
    if groups.is_generic_cartesian(loaded):
        plan_ctx = generic_plan or groups.resolve_generic_cartesian_targets(
            kl, loaded, args, command='collect', allow_multiple=False
        )
        target = plan_ctx.targets[0]
        args.axis = target.axis
        hw = detect_generic_hardware(kl, loaded, plan_ctx, target)
    else:
        refuse_multi_motor(loaded, args.axis, rails=True)
        hw = rail_of(detect_hardware(kl, args.axis))
    motion = motion_for(kl, hw, args)
    print('Driver tmc%s on %s (motor %s), accelerometer %s, kinematics %s, baseline %s'
          % (hw.driver.name, hw.stepper, hw.motor, hw.accel_chip, hw.kinematics, hw.baseline))
    settings = report_motor_settings(hw)

    if args.tpfd is not None and not hw.driver.has_tpfd:
        print('Note: tmc%s has no TPFD, skipping the TPFD sweep' % hw.driver.name)
    space = tmc.Space.of(args, hw.driver)
    if args.seed_from and args.search != 'descent':
        print('Warning: --seed-from only affects --search descent, ignoring')
    hearing = tmc.Hearing.of(args)
    refuse_nothing_to_try(hw.driver, space, hearing)

    speeds = list(args.speed.values())
    if hw.carriage and hasattr(motion, 'caps'):
        from .rail import refuse_cut
        try:
            refuse_cut(motion.caps, max(speeds), 'carriage ' + hw.carriage)
        except SystemExit as exc:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
    accel = motion.accel(args.accel, max(speeds), args.measure_time)
    limit = motion.limit
    try:
        fitted = fit_measure_time(
            speeds, accel, limit, args.measure_time, keep_limit=bool(hw.twins or hw.carriage)
        )
    except SystemExit as exc:
        if hw.carriage:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
        raise
    if fitted < args.measure_time:
        print('Cruise %.2fs does not fit the axis at %d mm/s: shrinking to %.2fs '
              '(ranking is window-length invariant down to ~0.4s, measured)'
              % (args.measure_time, max(speeds), fitted))
        args.measure_time = fitted
    travel = max(travel_for(s, accel, args.measure_time) for s in speeds)
    motion.plan([(s, travel_for(s, accel, args.measure_time)) for s in speeds])

    overhead = OVERHEAD_CSV_SEC if args.csv else OVERHEAD_STREAM_SEC
    per_move = args.measure_time + 2 * max(speeds) / accel + overhead
    plan = []
    if args.search == 'grid':
        plan = build_plan(hw.driver, space, speeds, hearing)
        candidates = len(plan) // len(speeds)
        description = '%d combinations x %d speeds' % (candidates, len(speeds))
    else:
        from .search import descent_budget
        candidates = descent_budget(hw.driver, space, hearing=hearing)
        description = 'multi-start coordinate descent, about %d candidates' % candidates
    n_moves = planned_moves(hw, args, candidates, speeds)
    seconds = n_moves * per_move
    approx = 'about ' if args.search == 'descent' or args.validate else ''
    print('Plan: %s -> %s%d moves of %.1fmm, capture %s, ETA %dm %02ds'
          % (description, approx, n_moves, travel, args.source, seconds // 60, seconds % 60))
    print('Registers the run tries: %s' % space.text())
    from .cli import is_raw_explicit
    from .dataset import (RECORD_ESTIMATE_BYTES, STATE_RESERVE_BYTES,
                          active_iteration_slots, dataset_storage_target, default_datasets_dir,
                          require_storage, retired_iteration_set, state_storage_target)
    target_path = Path(args.dataset) if args.dataset else default_datasets_dir()
    reused_moves = 0
    baseline_needed = 1
    if args.dataset and (Path(args.dataset) / 'manifest.json').exists():
        try:
            existing_ds = Dataset.open(args.dataset)
            prev_manifest = existing_ds.manifest()
            done_existing = existing_ds.done_ids()
            if (args.search == 'grid' and not args.validate
                    and prev_manifest.get('mode') not in NON_TUNING_MODES
                    and not prev_manifest.get('validate')
                    and 'final_rounds' not in prev_manifest
                    and 'validation_final_floor' not in prev_manifest):
                search_slots = active_iteration_slots(
                    args.iterations, retired_iteration_set(prev_manifest))
                reused_moves = sum(
                    measurement_id(combo, speed, i, d) in done_existing
                    for combo, speed in plan for i in search_slots for d in (1, -1)
                )
                if 'baseline' in done_existing:
                    baseline_needed = 0
        except SystemExit:
            reused_moves = 0
            baseline_needed = 1
    remaining_moves = max(1, n_moves - reused_moves) + baseline_needed
    prior_motion = bool(getattr(args, '_prior_motion', False))
    storage_targets = [
        state_storage_target(),
        dataset_storage_target(
            target_path, moves=remaining_moves, html_report=False,
            raw=bool(args.raw),
            raw_explicit=is_raw_explicit(args),
            measure_time=args.measure_time),
    ]
    if args.dataset and (Path(args.dataset) / 'manifest.json').exists():
        early_ds = Dataset.open(args.dataset)
        early_saved = early_ds.manifest()
        if early_saved.get('mode') in NON_TUNING_MODES:
            raise SystemExit('refusing to resume a scan or demo as a register search. '
                             'Please start a new dataset without DATASET=')
        early_run = {
            'klippy_socket': str(kl.path),
            'group_key': hw.group_key if hw.carriage else None,
            'axis': args.axis,
            'driver': hw.driver.name,
            'stepper': hw.stepper,
            'accel_chip': hw.accel_chip,
            'kinematics': hw.kinematics,
            'baseline_registers': hw.baseline,
            **space.manifest_fields(),
            **motion.manifest_fields(),
        }
        pending_managed = (
            {d.stepper for d in hw.rail if d.autotune is not None}
            if hw.driver.has_tpfd and space.tpfd is None else None
        )
        check_resume(
            early_saved,
            speeds,
            accel,
            args.measure_time,
            autotune_tag(hw.driver.name, hw.autotune),
            early_run,
            has_moves=bool(early_ds.moves()),
            pending_managed_tpfd=pending_managed,
        )
        check_motor_settings(early_saved, settings)
        check_dataset_tpfd_records(early_ds, space, hw.driver)
    if args.dry_run:
        require_storage(storage_targets, dry_run=True, prior_motion=prior_motion)
        return 0, None
    if not confirmed(args):
        return 1, None
    require_storage(storage_targets, prior_motion=prior_motion)

    refuse_if_printing(kl)
    refuse_live_changes(kl, hw)
    _read_managed_tpfd_before_motion(kl, hw, space)
    if args.dataset and (Path(args.dataset) / 'manifest.json').exists():
        live_ds = Dataset.open(args.dataset)
        live_saved = live_ds.manifest()
        live_run = {
            'klippy_socket': str(kl.path),
            'group_key': hw.group_key if hw.carriage else None,
            'axis': args.axis,
            'driver': hw.driver.name,
            'stepper': hw.stepper,
            'accel_chip': hw.accel_chip,
            'kinematics': hw.kinematics,
            'baseline_registers': hw.baseline,
            **space.manifest_fields(),
            **motion.manifest_fields(),
        }
        check_resume(
            live_saved,
            speeds,
            accel,
            args.measure_time,
            autotune_tag(hw.driver.name, hw.autotune),
            live_run,
            has_moves=bool(live_ds.moves()),
        )
    if callable(on_before_mutate):
        on_before_mutate()
    on_ready = getattr(args, '_on_motion_ready', None)
    if callable(on_ready):
        on_ready()
    if not args.csv:
        kl.subscribe_accel(hw.accel_chip)

    root = Path(args.dataset) if args.dataset else default_dataset_root(
        '%s_%s' % (datetime.now().strftime('%Y%m%d_%H%M%S'), _dataset_slug(hw, args.axis)))
    resuming = (Path(root) / 'manifest.json').exists()
    manifest = {
        'version': __version__,
        'created': now(),
        'klippy_socket': kl.path,
        'klipper_version': kl.info().get('software_version'),
        'capture': args.source,
        'raw': bool(args.raw),
        'axis': args.axis,
        'stepper': hw.stepper,
        'driver': hw.driver.name,
        'motor_settings': settings,
        'fclk_hz': hw.driver.fclk_hz,
        'accel_chip': hw.accel_chip,
        'kinematics': hw.kinematics,
        'baseline_registers': hw.baseline,
        'autotune': autotune_tag(hw.driver.name, hw.autotune),
        'forced_spreadcycle': any(drive.stealth for drive in hw.rail),
        **hearing.manifest_fields(),
        **space.manifest_fields(),
        'search': args.search,
        'accel': accel,
        'measure_time': args.measure_time,
        'trim': args.trim,
        'iterations': args.iterations,
        'validate': args.validate,
        'travel_distance': round(travel, 3),
        'speeds': speeds,
        'total_moves': n_moves,
        **motion.manifest_fields(),
    }
    if hasattr(args, 'tune_scan') and hw.autotune is None and (not hw.twins or hw.carriage):
        from .verify import tune_context
        manifest['verification'] = tune_context(
            kl,
            kl.settings(),
            args.axis,
            args.tune_scan,
            hw=hw if hw.carriage else None,
            raw_config=(hw.generic_plan.raw_config if hw.carriage and hw.generic_plan else None),
        )
    try:
        ds = Dataset.create(root, manifest)
        ds._mandatory_reserve_bytes = max(
            ds._mandatory_reserve_bytes,
            remaining_moves * RECORD_ESTIMATE_BYTES + STATE_RESERVE_BYTES)
        done = set()
        had_moves = False
        saved_start = None
        if resuming:
            previous = ds.manifest()
            had_moves = bool(ds.moves())
            check_resume(previous, speeds, accel, args.measure_time,
                         autotune_tag(hw.driver.name, hw.autotune), manifest,
                         has_moves=had_moves)
            check_motor_settings(previous, settings)
            check_dataset_tpfd_records(ds, space, hw.driver)
            saved_start = resume_descent(ds, previous, manifest, hw.driver)
            if previous.get('validate') and validation_incomplete(previous) and not args.validate:
                raise SystemExit('resume with VALIDATE above 0 to finish the incomplete validation, '
                                 'or start a new dataset')
            done = ds.done_ids()
            same_validation_basis = (
                validation_incomplete(previous)
                and all(previous.get(k) == manifest.get(k)
                        for k in ('ranges', 'max_hysteresis', 'audible_khz', 'audible_weight',
                                  'skip_audible', 'trim', 'iterations')))
            resumed_rounds = None
            resumed_finalist = None
            if same_validation_basis and args.validate:
                resumed_rounds = resolve_resumed_validation_rounds(
                    ds, previous, hw.driver, space, hearing, speeds, args, done)
                resumed_finalist = resolve_resumed_validation_finalist(
                    ds, previous, hw, space, hearing, speeds, args, done, resumed_rounds)
            from .dataset import active_iteration_slots, move_combo, retired_iteration_set
            already_retired = set(retired_iteration_set(previous))
            retired_iters = set(already_retired)
            prior_rows = [r for r in ds.records()
                          if r.get('kind') == 'move' and type(r.get('iteration')) is int
                          and r['iteration'] >= 0]
            prior_iters = [r['iteration'] for r in prior_rows]
            if prior_iters:
                unphased_rows = [r for r in prior_rows
                                 if r.get('phase') not in ('search', 'recheck', 'final')]
                all_phased = not unphased_rows
                recomputing_basis = (not same_validation_basis or (args.validate and resumed_rounds is None))
                prev_search_slots: 'set[int]' = set()
                prev_extra_slots: 'set[int]' = set()
                prev_ceiling = -1
                prev_iter_count = previous.get('iterations')
                if type(prev_iter_count) is int and prev_iter_count > 0:
                    prev_extra = VALIDATE_EXTRA_ITERATIONS if previous.get('validate') else 0
                    prev_slots = active_iteration_slots(prev_iter_count + prev_extra, already_retired)
                    prev_search_slots = set(prev_slots[:prev_iter_count])
                    prev_extra_slots = set(prev_slots[prev_iter_count:])
                    prev_ceiling = max(prev_slots) if prev_slots else -1

                newly_retired: 'set[int]' = set()
                if recomputing_basis:
                    marked_boundary = all_phased
                    newly_retired |= {r['iteration'] for r in prior_rows if r.get('phase') == 'final'}
                    prev_final = previous.get('final_rounds')
                    if isinstance(prev_final, dict) and type(prev_final.get('first')) is int:
                        newly_retired |= {i for i in prior_iters if i >= prev_final['first']}
                        marked_boundary = True
                    if type(previous.get('validation_final_floor')) is int:
                        newly_retired |= {i for i in prior_iters if i >= previous['validation_final_floor']}
                        marked_boundary = True
                    if type(prev_iter_count) is int and prev_iter_count > 0:
                        if not all_phased:
                            newly_retired |= {i for i in prior_iters if i > prev_ceiling}
                        marked_boundary = True
                    if not marked_boundary and max(prior_iters) >= 1:
                        raise SystemExit('Cannot separate earlier final-comparison moves from search '
                                         'repeats in %s. Start a new dataset without DATASET=.'
                                         % ds.root)
                    retired_iters |= newly_retired

                if unphased_rows and 'retired_iterations' not in previous:
                    unphased_iters = [r['iteration'] for r in unphased_rows]
                    final_boundary_slots = set(newly_retired)
                    if not recomputing_basis:
                        prev_final = previous.get('final_rounds')
                        if isinstance(prev_final, dict) and type(prev_final.get('first')) is int:
                            final_boundary_slots |= {i for i in unphased_iters if i >= prev_final['first']}
                        if type(previous.get('validation_final_floor')) is int:
                            final_boundary_slots |= {
                                i for i in unphased_iters if i >= previous['validation_final_floor']}
                        if prev_ceiling >= 0:
                            final_boundary_slots |= {i for i in unphased_iters if i > prev_ceiling}
                    seen_newly_retired = False
                    seen_extra_slot = False
                    seen_combo_iters: 'set[tuple]' = set()
                    max_iter_by_key: 'dict[tuple, int]' = {}
                    max_search_iter_by_key: 'dict[tuple, int]' = {}
                    closed_search_keys: 'set[tuple]' = set()
                    active_search_key = None
                    search_ceiling = max(prev_search_slots) if prev_search_slots else -1
                    ambiguous_history = False
                    for r in unphased_rows:
                        it = r['iteration']
                        if it in final_boundary_slots:
                            seen_newly_retired = True
                            continue
                        if it in already_retired:
                            continue
                        if seen_newly_retired:
                            ambiguous_history = True
                            break
                        key = (move_combo(r), r.get('speed'))
                        combo_iter = (*key, it)
                        first_time = combo_iter not in seen_combo_iters
                        if first_time:
                            seen_combo_iters.add(combo_iter)
                            if seen_extra_slot and it in prev_search_slots:
                                ambiguous_history = True
                                break
                            prev_max = max_iter_by_key.get(key, -1)
                            if it < prev_max:
                                ambiguous_history = True
                                break
                            max_iter_by_key[key] = it
                            if it in prev_search_slots:
                                if key in closed_search_keys:
                                    ambiguous_history = True
                                    break
                                if active_search_key is not None and active_search_key != key:
                                    if max_search_iter_by_key.get(active_search_key, -1) < search_ceiling:
                                        closed_search_keys.add(active_search_key)
                                active_search_key = key
                                if it > max_search_iter_by_key.get(key, -1):
                                    max_search_iter_by_key[key] = it
                        if it in prev_extra_slots:
                            if (active_search_key is not None
                                    and max_search_iter_by_key.get(active_search_key, -1) < search_ceiling):
                                closed_search_keys.add(active_search_key)
                            seen_extra_slot = True
                    if ambiguous_history:
                        raise SystemExit('Cannot separate earlier final-comparison moves from search '
                                         'repeats in %s. Start a new dataset without DATASET=.'
                                         % ds.root)
            if 'autotune' not in previous:
                # a dataset from before the tool recorded it: the rest is measured now
                ds.update_manifest(autotune=autotune_tag(hw.driver.name, hw.autotune))
            n_moves += extra_moves_on_resume(ds, args, plan, done, space, retired_iters)
            if not args.validate:
                ds.drop_manifest('validation_rounds', 'validation_finalist', 'validation_final_floor')
            elif not same_validation_basis or resumed_rounds is None:
                active_slots = active_iteration_slots(
                    args.iterations + VALIDATE_EXTRA_ITERATIONS, retired_iters)
                active_floor = (max(active_slots) + 1) if active_slots else (
                    args.iterations + VALIDATE_EXTRA_ITERATIONS)
                final_floor = max([active_floor] + [i + 1 for i in prior_iters])
                ds.drop_manifest('validation_finalist')
                ds.update_manifest(validation_rounds=[], validation_final_floor=final_floor)
            else:
                if 'validation_rounds' not in previous:
                    ds.update_manifest(validation_rounds=resumed_rounds)
                if resumed_finalist is None:
                    ds.drop_manifest('validation_finalist')
                elif 'validation_finalist' not in previous:
                    ds.update_manifest(validation_finalist=resumed_finalist)
            if space.tpfd is not None:
                ds.drop_manifest('confirmed_rail_tpfd')
            retired_update = (
                {'retired_iterations': sorted(retired_iters)}
                if (retired_iters or 'retired_iterations' in previous
                    or (prior_iters and not all_phased))
                else {}
            )
            raw_update = ({'raw': True}
                          if args.raw and previous.get('raw') is not True else {})
            # A stopped resume must not leave the previous winner available for saving.
            ds.update_manifest(total_moves=n_moves, winner=None, kept=False, tune_comparison=None,
                               final_rounds=None, descent_start=saved_start.fields() if saved_start else None,
                               improvement=None, validate=args.validate,
                               iterations=args.iterations, search=args.search,
                               **raw_update, **retired_update,
                               **hearing.manifest_fields(), **space.manifest_fields())
        if done:
            print('Resuming %s: %d measurements already present' % (root, len(done)))

        # Screen asks Klipper first: a Stop there must not land between a rail's prepare and
        # the way back
        screen = Screen(kl, hw.display, popup)
        # Even a grid without validation can be saved later. A killed run must
        # remain ineligible if the printer never acknowledged the restore.
        ds.update_manifest(cleanup_complete=False)
        save_json(RESULTS_HOME / 'state.json', {hw.group_key: {}}, merge=True)
        motion.prepare()
        hold = _SigtermHold()
        restored = False
        try:
            started = time.time()
            # the noise floor: one motor's are off, a rail's hold (motion.standstill)
            measure_baseline(hw, ds, args, done, *motion.standstill)
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            for drive in hw.rail:
                enter_spreadcycle(kl, drive)
            if hw.driver.has_tpfd and space.tpfd is None:
                live_rail_tpfd = _verify_post_wake_fixed_tpfd(kl, hw)
                if resuming:
                    _check_tpfd_resume(previous, dict(manifest, baseline_registers=hw.baseline,
                                                      rail_tpfd=live_rail_tpfd),
                                       has_moves=had_moves)
                ds.update_manifest(baseline_registers=hw.baseline, rail_tpfd=live_rail_tpfd,
                                   confirmed_rail_tpfd=live_rail_tpfd)
            ds.update_manifest(forced_spreadcycle=any(drive.stealth for drive in hw.rail))
            if args.search == 'descent':
                ok, failed = run_descent(hw, ds, args, space, speeds, travel, accel, done,
                                         motion, screen, estimate=None if resuming else candidates,
                                         saved_start=saved_start)
            else:
                ok, failed = run_grid(kl, hw, ds, args, plan, travel, accel, done, motion, screen)
            winner, rounds = None, {}
            if args.validate and not failed:
                extra_ok, extra_failed, winner, rounds = validate_top(
                    hw, ds, args, speeds, travel, accel, done, motion)
                ok += extra_ok
                failed += extra_failed
            hold.hold()
        except BaseException:
            hold.hold()
            raise
        finally:
            hold.hold()
            restored = motion.restore(ds.flush_raw, banner='Restoring baseline registers, homing', hold=hold)

        if restored:
            ds.finalize_raw_state(warn=True)
        if restored and not failed and (winner is not None or (not args.validate and args.search == 'descent')):
            report_winner(hw, ds, args, screen, max(10, args.validate), winner, rounds)
        if restored and not failed and (not args.validate or winner is not None):
            ds.drop_manifest('validation_rounds', 'validation_finalist', 'validation_final_floor')
        if restored:
            ds.update_manifest(cleanup_complete=True)
        print('Done in %dm: %d ok, %d failed -> %s' % ((time.time() - started) // 60, ok, failed, root))
        if validation_incomplete(ds.manifest()):
            reason = ('Motor %s validation incomplete. No registers recommended. '
                      'Check the measurements and repeat the run.' % hw.motor)
            print(reason)
            if popup:
                screen.final(reason, lcd_short(hw.motor, 'incomplete'))
            return 2, str(root)
        return (0 if failed == 0 else 2), str(root)
    except OSError as error:
        if not is_disk_write_error(error):
            raise
        from . import review
        inv_warn = review.try_invalidate()
        msg = format_disk_write_error(error, raw_hint=bool(args.raw))
        if inv_warn:
            msg = '%s (%s)' % (msg, inv_warn)
        raise RunStopped(msg) from None
