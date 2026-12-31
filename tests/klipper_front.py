"""A printer of a fetched Klipper or Kalico release, built from the release's own modules,
for the tools to run against: the G-code dispatcher, respond and display_status (the
console and the display), stepper_enable, force_move, gcode_move, the toolhead with its
lookahead, and every TMC section as its own driver class (the real FieldHelper, current
helper and commands). A tool talks to it through our own Klippy client over a socket
pair, the requests the API server takes; a save, through FrontMoonraker.

Stand-ins, where Klipper meets the hardware: the MCU and the step generation (a stepper
only records that it stepped; a toolhead move is recorded as the release queues it), the
TMC chip (it keeps what is written and answers a read with it), the kinematics (the homing
state, the range check, where the head is, the rails a move turns), G28 (each axis lands
on its endstop), a FORCE_MOVE's motion (recorded; the toolhead dwells as long as it would
run), a heater reaching its target in a second, [bed_mesh] (its profiles and commands;
a loaded mesh moves Z under every move), and an accelerometer streaming the vibration of
a modeled printer (shake()). Options no real module here reads land in the settings the
way Klipper records them, numbers as floats.
"""
import ast
import configparser
import contextlib
import importlib
import importlib.util
import json
import math
import os
import socket
import sys
import threading
import time
import types
from unittest import mock

from chopper_autotune import tmc
from chopper_autotune.klippy import ACCEL_ENDPOINTS, ACCEL_SECTIONS, Klippy
from chopper_autotune.moonraker import MoonrakerError

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.environ.get('KLIPPER_SRC_DIR') or os.path.join(os.path.dirname(__file__), '.klipper-src')
SAMPLE_HZ = 400.0
STANDSTILL_MG = 5.0
TMC_SECTIONS = ('tmc2130', 'tmc2208', 'tmc2209', 'tmc2240', 'tmc2660', 'tmc5160')
CHOPPER_FIELDS = ('tbl', 'toff', 'hstrt', 'hend', 'tpfd', 'en_spreadcycle', 'en_pwm_mode', 'chm')
STEPPER_PREFIXES = ('stepper_', 'extruder', 'manual_stepper ')
# what a release's modules import by name: klippy/*.py, its packages, Kalico's klippy
KLIPPY_NAMES = {'klippy', 'gcode', 'toolhead', 'mcu', 'chelper', 'stepper', 'mathutil',
                'queuelogger', '_klipper_real_stepper', 'extras', 'kinematics'}
# the extras built from the release's own module; any other one an object loads
# (statistics, verify_heater...) is a bare stand-in the tools never meet
REAL_EXTRAS = {'gcode_move', 'display_status', 'stepper_enable', 'force_move', 'respond',
               'heaters', 'chopper_autotune_guard', 'gcode_macro', 'homing'}
CLOCK = [0.]                # the seconds the tools slept (sleep()): Klipper's time ran on


class ConfigError(Exception):
    pass


def boolean(text: str) -> bool:
    return text.strip().lower() in ('1', 'yes', 'true', 'on')


def option_value(text: str):
    """An option no real module reads here, as Klipper records a number: a float."""
    try:
        return float(text)
    except ValueError:
        return text


class Config:
    """A section as Klipper's config reader serves it: every option read lands in the
    settings with its value, a default too (configfile's access tracking)."""
    error = ConfigError
    required = object()

    def __init__(self, front, section: str):
        self.front, self.section = front, section

    def get_printer(self):
        return self.front.printer

    def get_name(self):
        return self.section

    def has_section(self, section):
        return self.front.fileconfig.has_section(section)

    def getsection(self, section):
        return Config(self.front, section)

    def get_prefix_options(self, prefix):
        return [option for option in self.front.fileconfig.options(self.section)
                if option.startswith(prefix)]

    def get_prefix_sections(self, prefix):
        return [Config(self.front, section) for section in self.front.fileconfig.sections()
                if section.startswith(prefix)]

    def _get(self, parse, option, default, *, minval=None, maxval=None, above=None, below=None):
        key = (self.section.lower(), option.lower())
        if not self.front.fileconfig.has_option(self.section, option):
            if default is self.required:
                raise ConfigError("Option '%s' in section '%s' must be specified"
                                  % (option, self.section))
            if default is not None:
                self.front.tracking[key] = default
            return default
        value = parse(self.front.fileconfig.get(self.section, option))
        self.front.tracking[key] = value
        if minval is not None and value < minval:
            raise ConfigError("Option '%s' in section '%s' must have minimum of %s"
                              % (option, self.section, minval))
        if maxval is not None and value > maxval:
            raise ConfigError("Option '%s' in section '%s' must have maximum of %s"
                              % (option, self.section, maxval))
        if above is not None and value <= above:
            raise ConfigError("Option '%s' in section '%s' must be above %s"
                              % (option, self.section, above))
        if below is not None and value >= below:
            raise ConfigError("Option '%s' in section '%s' must be below %s"
                              % (option, self.section, below))
        return value

    def get(self, option, default=required, note_valid=True):
        return self._get(str, option, default)

    def getint(self, option, default=required, minval=None, maxval=None, note_valid=True):
        return self._get(int, option, default, minval=minval, maxval=maxval)

    def getfloat(self, option, default=required, minval=None, maxval=None, above=None,
                 below=None, note_valid=True):
        return self._get(float, option, default, minval=minval, maxval=maxval,
                         above=above, below=below)

    def getboolean(self, option, default=required, note_valid=True):
        return self._get(boolean, option, default)

    def getchoice(self, option, choices, default=required, note_valid=True):
        if not isinstance(choices, dict):
            choices = {item: item for item in choices}
        if choices and isinstance(next(iter(choices)), int):
            choice = self.getint(option, default)
        else:
            choice = self.get(option, default)
        if choice not in choices:
            raise ConfigError("Choice '%s' for option '%s' in section '%s' is not a valid choice"
                              % (choice, option, self.section))
        return choices[choice]

    def getlists(self, option, default=required, seps=(',',), count=None,
                 parser=str, note_valid=True):
        def lparser(value, pos):
            parts = [p.strip() for p in value.split(seps[pos])] if value.strip() else []
            if pos:
                return tuple(lparser(p, pos - 1) for p in parts if p)
            res = [parser(p) for p in parts]
            if count is not None and len(res) != count:
                raise ConfigError("Option '%s' in section '%s' must have %d elements"
                                  % (option, self.section, count))
            return tuple(res)
        return self._get(lambda text: lparser(text, len(seps) - 1), option, default)

    def getlist(self, option, default=required, sep=',', count=None, note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=str, note_valid=note_valid)

    def getintlist(self, option, default=required, sep=',', count=None, note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=int, note_valid=note_valid)

    def getfloatlist(self, option, default=required, sep=',', count=None, note_valid=True):
        return self.getlists(option, default, seps=(sep,), count=count,
                             parser=float, note_valid=note_valid)


def sleep(seconds: float):
    """time.sleep for the tools: the printer's time runs on, nothing waits."""
    CLOCK[0] += seconds


class Clock:
    """A tool module's `time`, its sleep() the printer's (sleep())."""
    sleep = staticmethod(sleep)

    def __getattr__(self, name):
        return getattr(time, name)


class Reactor:
    """Klipper's reactor on the printer's clock: the toolhead's print time plus what the
    tools slept. A callback runs once the script that queued it has returned or a move
    steps the motor (TMC's enable handling takes the G-code mutex); of the timers a TMC
    driver's status check runs, when it is due (once a second for an enabled driver)."""
    NOW = 0.
    NEVER = 9e15

    def __init__(self, front):
        self.front = front
        self.callbacks, self.timers = [], {}
        self.pauses = 0
        self.epoch = CLOCK[0]

    def monotonic(self):
        toolhead = getattr(self.front, 'toolhead', None)
        return (CLOCK[0] - self.epoch) + (toolhead.print_time if toolhead is not None else 0.)

    def pause(self, waketime):
        """A wait (TEMPERATURE_WAIT): the time runs on, the hotend reaches its target."""
        self.pauses += 1
        if self.pauses > 1000:
            raise RuntimeError('a wait that never ends')
        CLOCK[0] += max(0., waketime - self.monotonic())
        self.front.heat(waketime)
        return waketime

    def register_timer(self, callback, waketime=NEVER):
        self.timers[callback] = waketime
        return callback

    def update_timer(self, timer, waketime):
        self.timers[timer] = waketime

    def unregister_timer(self, timer):
        self.timers.pop(timer, None)

    def poll_drivers(self):
        now = self.monotonic()
        for timer, waketime in list(self.timers.items()):
            if waketime <= now and type(getattr(timer, '__self__', None)).__name__ == 'TMCErrorCheck':
                self.timers[timer] = timer(now)

    def register_callback(self, callback, waketime=NOW):
        self.callbacks.append(callback)

    def run_callbacks(self):
        while self.callbacks:
            self.callbacks.pop(0)(self.monotonic())

    def mutex(self):
        return threading.RLock()

    def assert_no_pause(self):
        return contextlib.nullcontext()


class Mcu:
    """The MCU, writing to a file: the toolhead never waits for it."""
    non_critical_disconnected = False                  # Kalico

    def is_fileoutput(self):
        return True

    def estimated_print_time(self, eventtime):
        return 0.

    def get_status(self, eventtime):
        # Stepper.get_pulse_duration() reports single-edge steps on this MCU.
        return {'mcu_constants': {'STEPPER_OPTIMIZED_UNSTEP': '1'}}

    def __getattr__(self, name):
        return mock.MagicMock(name='mcu.' + name)


class MotionQueuing:
    """Klipper master's step-generation queue (toolhead.py and force_move.py ask it)."""

    def allocate_trapq(self):
        return mock.MagicMock(name='trapq')

    def lookup_trapq_append(self):
        return lambda *args: None

    def calc_step_gen_restart(self, est_print_time):
        return 0.

    def __getattr__(self, name):
        return mock.MagicMock(name='motion_queuing.' + name)


class Endstop:
    """An MCU or virtual probe endstop attached to a GenericPrinterRail."""

    def __init__(self, mcu, virtual_z: bool = False):
        self.mcu = mcu
        self.steppers = []
        if virtual_z:
            self.get_position_endstop = lambda: 0.

    def add_stepper(self, stepper):
        if stepper not in self.steppers:
            self.steppers.append(stepper)

    def get_steppers(self):
        return list(self.steppers)

    def get_mcu(self):
        return self.mcu


class QueryEndstops:
    """query_endstops extra as GenericPrinterRail registers rail endstops with it."""

    def __init__(self):
        self.endstops = []

    def register_endstop(self, mcu_endstop, name):
        self.endstops.append((mcu_endstop, name))


class Pins:
    """printer.lookup_object('pins'): a stepper's enable line (a pin named twice is one
    shared line), a heater's output, a TMC's virtual endstop chip."""
    error = ConfigError

    def __init__(self, mcu):
        self.mcu = mcu
        self.params = {}

    def parse_pin(self, pin_desc, can_invert=False, can_pullup=False):
        raw = pin_desc.strip()
        invert = False
        pullup = 0
        while raw[:1] in ('!', '^', '~'):
            ch, raw = raw[0], raw[1:].strip()
            if ch == '!':
                invert = True
            elif ch == '^':
                pullup = 1
            elif ch == '~':
                pullup = -1
        if ':' in raw:
            chip_name, pin_name = (part.strip() for part in raw.split(':', 1))
        else:
            chip_name, pin_name = 'mcu', raw
        return {'chip': self.mcu, 'chip_name': chip_name, 'pin': pin_name,
                'invert': invert, 'pullup': pullup}

    def lookup_pin(self, pin, can_invert=False, can_pullup=False, share_type=None):
        name = pin.strip().lstrip('!^~').strip()
        if name not in self.params:
            line = types.SimpleNamespace(setup_max_duration=lambda duration: None,
                                         set_digital=lambda print_time, value: None)
            self.params[name] = {'chip': types.SimpleNamespace(setup_pin=lambda kind, params: line),
                                 'pin': name, 'invert': pin.startswith('!'), 'pullup': 0,
                                 'share_type': share_type}
        return self.params[name]

    def register_chip(self, name, chip):
        pass

    def setup_pin(self, pin_type, pin):
        """An endstop or a heater's PWM output."""
        if pin_type == 'endstop':
            return Endstop(self.mcu, virtual_z=('z_virtual_endstop' in pin))
        return types.SimpleNamespace(setup_cycle_time=lambda *args, **kwargs: None,
                                     setup_max_duration=lambda duration: None,
                                     set_pwm=lambda print_time, value, *args: None,
                                     get_mcu=lambda: self.mcu)


class Thermistor:
    """A heater's temperature sensor: Front.heat() reports to it."""

    def __init__(self, config):
        self.callback = None
        config.front.sensors.append(self)

    def setup_minmax(self, min_temp, max_temp):
        pass

    def setup_callback(self, callback):
        self.callback = callback

    def get_report_time_delta(self):
        return .300


class Stepper:
    """An MCU stepper: its name, and the callbacks Klipper runs at its next step (the
    enable line of stepper_enable)."""

    def __init__(self, name: str, mcu=None, step_dist: float = 0.00125):
        self.name = name
        self._mcu = mcu
        self._step_dist = step_dist
        self._stepper_kinematics = None
        self._trapq = None
        self.active_callbacks = []
        self.commanded = self.mcu = 0.

    def get_mcu(self):
        return self._mcu

    def get_step_dist(self):
        return self._step_dist

    def get_name(self, short=False):
        if short and self.name.startswith('stepper'):
            return self.name[8:]
        return self.name

    def setup_itersolve(self, alloc_func, *params):
        self._stepper_kinematics = (alloc_func, params)

    def get_stepper_kinematics(self):
        return self._stepper_kinematics

    def set_stepper_kinematics(self, sk):
        old, self._stepper_kinematics = self._stepper_kinematics, sk
        return old

    def set_trapq(self, tq):
        old, self._trapq = self._trapq, tq
        return old

    def set_position(self, coord):
        self.commanded = coord[0] if coord else 0.

    def calc_position_from_coord(self, coord):
        return coord[0] if coord else 0.

    def add_active_callback(self, callback):
        self.active_callbacks.append(callback)

    def step(self, print_time: float):
        callbacks, self.active_callbacks = self.active_callbacks, []
        for callback in callbacks:
            callback(print_time)

    def get_dir_inverted(self):
        return False, 0

    def get_mcu_position(self, *args):
        return round(self.mcu)

    def get_commanded_position(self):
        return self.commanded

    def mcu_to_commanded_position(self, position):
        return 0.

    def setup_default_pulse_duration(self, *args):
        pass

    def get_pulse_duration(self):
        return .000000100, False

    def set_tmc_current_helper(self, helper):         # Kalico
        self.tmc_current_helper = helper


class Chip:
    """The TMC chip behind its UART or SPI: it keeps each register as written and answers
    a read with it; a status register reads as a quiet driver at work, plus the flags a
    test sets in `reads`."""

    def __init__(self, config, name_to_reg, fields, *rest):
        self.front = config.front
        self.section = config.get_name()
        self.name_to_reg, self.fields = name_to_reg, fields
        self.tmc_frequency = rest[-1] if rest else None
        self.registers, self.reads, self.writes = {}, {}, []
        if 'ADC_TEMP' in name_to_reg:               # a TMC2240's die at the room's 25 C
            self.reads['ADC_TEMP'] = 2038 + int(25 * 7.7)
        self.mcu = self.front.printer.objects['mcu']
        self.front.chips[self.section] = self

    def get_fields(self):
        return self.fields

    def get_register(self, reg_name):
        if reg_name in self.registers:
            return self.registers[reg_name]
        return self.reads.get(reg_name, 0) | self.running(reg_name)

    def running(self, reg_name: str) -> int:
        """A status register of a driver at work: its actual current scale is the run
        current's (0 reads as a driver reset on a TMC2130 or TMC2660)."""
        for field, current in (('cs_actual', 'irun'), ('se', 'cs')):
            mask = self.fields.all_fields.get(reg_name, {}).get(field)
            if mask and self.fields.lookup_register(current) is not None:
                shift = (mask & -mask).bit_length() - 1
                return (max(1, self.fields.get_field(current)) << shift) & mask
        return 0

    def set_register(self, reg_name, val, print_time=None):
        self.registers[reg_name] = val
        self.writes.append((reg_name, val))

    def get_tmc_frequency(self):
        return self.tmc_frequency

    def get_mcu(self):
        return self.mcu

    def field(self, name: str):
        """The value of a field in the register as the chip holds it."""
        register = self.fields.lookup_register(name)
        return self.fields.get_field(name, self.registers.get(register, 0), register)

    def chopper(self) -> dict:
        """The chopper fields and the mode bit the chip holds now."""
        return {name: self.field(name) for name in CHOPPER_FIELDS
                if self.fields.lookup_register(name) is not None}


class BulkHelper:
    """bulk_sensor.BatchBulkHelper: the stallguard dump endpoint, never asked here."""

    def __init__(self, *args, **kwargs):
        pass

    def add_mux_endpoint(self, *args, **kwargs):
        pass


class DangerOptions:
    """Kalico's danger_options at their defaults: times zero, switches off."""
    _DEFAULTS = {
        'homing_start_delay': 0.001,
        'endstop_sample_time': 0.000015,
        'endstop_sample_count': 4,
    }

    def __getattr__(self, name):
        if name in self._DEFAULTS:
            return self._DEFAULTS[name]
        return 0. if name.endswith('time') else False


def parse_step_distance(config, units_in_radians=None, note_valid=False):
    """stepper.parse_step_distance: (rotation_distance, steps per rotation)."""
    microsteps = config.getint('microsteps')
    full_steps = config.getint('full_steps_per_rotation', 200)
    return config.getfloat('rotation_distance'), full_steps * microsteps


class Kinematics:
    """What a tool meets of the kinematics: the homing state, the range check of
    cartesian.py and corexy.py (an unhomed axis must not move), and the rails a move
    turns (Front.belts())."""
    supports_dual_carriage = True                   # Kalico's toolhead asks, with [dual_carriage]

    def __init__(self, front, toolhead, config):
        self.front = front
        self.homed = ''
        self.head = [0., 0., 0.]                    # where the head is, whatever Klipper counts
        fileconfig = front.fileconfig
        self.limits = {axis: (fileconfig.getfloat('stepper_' + axis, 'position_min', fallback=0.),
                              fileconfig.getfloat('stepper_' + axis, 'position_max'))
                       for axis in 'xyz' if fileconfig.has_section('stepper_' + axis)}

    def check_move(self, move):
        mesh = self.front.printer.lookup_object('bed_mesh', None)
        mesh_st = mesh.get_status(0.) if mesh is not None and hasattr(mesh, 'get_status') else {}
        mesh_on = bool(mesh_st.get('profile_name')
                       or any(bool(row) for row in (mesh_st.get('mesh_matrix') or ())))
        if mesh_on and 'z' not in self.homed and any(move.axes_d[:2]):
            # bed_mesh splits the move and lifts each piece by the mesh: a Z move
            raise move.move_error('Must home axis first')
        for index, axis in enumerate('xyz'):
            if not move.axes_d[index]:
                continue
            if axis not in self.homed:
                raise move.move_error('Must home axis first')
            low, high = self.limits[axis]
            if not low <= move.end_pos[index] <= high:
                raise move.move_error()
        for index in range(3):
            self.head[index] += move.axes_d[index]
        self.count_steps(move.axes_d[:3], move.end_pos)
        self.front.step(self.front.turned(move.axes_d[:3]))

    def get_steppers(self):
        return [self.front.steppers[name] for axis in 'xyz' for name in self.front.rail(axis)]

    def calc_position(self, positions):
        x, y, z = (positions.get('stepper_' + axis, 0.) for axis in 'xyz')
        return [(x + y) / 2, (x - y) / 2, z] if self.front.coupled else [x, y, z]

    def count_steps(self, delta, newpos):
        # MCU steps count commanded motion through homing, independently of position resets.
        for axis, distance, target in zip('xyz', self.front.signed_belts(delta),
                                          self.front.signed_belts(newpos[:3])):
            for name in self.front.rail(axis):
                stepper = self.front.steppers[name]
                stepper.mcu += distance / self.front.microstep(axis)
                stepper.commanded = target

    def set_position(self, newpos, homing_axes=''):
        """A homing puts the head where Klipper counts it; SET_KINEMATIC_POSITION only
        changes the count."""
        axes = ''.join('xyz'[axis] if isinstance(axis, int) else axis for axis in homing_axes)
        delta = [0., 0., 0.]
        if self.front.homing:
            target_head = getattr(self.front, '_homing_physical_target', None)
            if target_head is not None:
                for index in range(3):
                    delta[index] = target_head[index] - self.head[index]
                    self.head[index] = target_head[index]
            else:
                for axis in axes:
                    index = 'xyz'.index(axis)
                    delta[index] = newpos[index] - self.head[index]
                    self.head[index] = newpos[index]
        self.count_steps(delta, newpos)
        self.homed += ''.join(axis for axis in axes if axis not in self.homed)

    def clear_homing_state(self, axes):
        self.homed = ''.join(axis for axis in self.homed if axis not in axes)

    def get_status(self, eventtime):
        return {'homed_axes': ''.join(axis for axis in 'xyz' if axis in self.homed),
                'axis_minimum': [self.limits.get(axis, (0, 0))[0] for axis in 'xyz'] + [0],
                'axis_maximum': [self.limits.get(axis, (0, 0))[1] for axis in 'xyz'] + [0]}


def load(name: str, path: str):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@contextlib.contextmanager
def release_modules(source: str, front):
    """Klipper imports its modules by top-level name (gcode, toolhead, extras.tmc2209),
    Kalico as the klippy package: while a printer is built, sys.modules serves the
    release's own, with stubs where the MCU would be. Yields import(name) for a module
    as Klipper names it ('gcode', 'extras.tmc2209', 'kinematics.extruder')."""
    root = os.path.join(SRC, source)
    kalico = source.startswith('kalico')
    prefix = 'klippy.' if kalico else ''
    stepper = types.ModuleType(prefix + 'stepper')
    stepper.parse_step_distance = parse_step_distance
    chelper = types.ModuleType(prefix + 'chelper')
    chelper.get_ffi = lambda: (mock.MagicMock(name='ffi_main'), mock.MagicMock(name='ffi_lib'))
    kinematics_stub = types.ModuleType(prefix + 'kinematics.stub')
    kinematics_stub.load_kinematics = lambda toolhead, config: Kinematics(front, toolhead, config)
    tmc_uart = types.ModuleType(prefix + 'extras.tmc_uart')
    tmc_uart.MCU_TMC_uart = Chip
    bulk_sensor = types.ModuleType(prefix + 'extras.bulk_sensor')
    bulk_sensor.BatchBulkHelper = BulkHelper
    probe_stub = types.ModuleType(prefix + 'extras.probe')
    probe_stub.ProbePointsHelper = lambda *args, **kwargs: mock.MagicMock(name='probe_helper')
    stubs = {'stepper': stepper, 'chelper': chelper, 'mcu': types.ModuleType(prefix + 'mcu'),
             'queuelogger': types.ModuleType(prefix + 'queuelogger'),
             'extras.bus': types.ModuleType(prefix + 'extras.bus'), 'extras.tmc_uart': tmc_uart,
             'extras.bulk_sensor': bulk_sensor, 'extras.probe': probe_stub}
    guard_path = os.path.join(REPO_ROOT, 'chopper_autotune_guard.py')
    if os.path.isfile(guard_path):
        spec = importlib.util.spec_from_file_location(prefix + 'extras.chopper_autotune_guard',
                                                      guard_path)
        guard_mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(guard_mod)
        stubs['extras.chopper_autotune_guard'] = guard_mod
    for kinematics in ('cartesian', 'corexy', 'hbot', 'corexz', 'limited_corexy',
                       'limited_cartesian', 'hybrid_corexy', 'hybrid_corexz'):
        stubs['kinematics.' + kinematics] = kinematics_stub
    packages = ['extras', 'kinematics']
    if kalico:
        mathutil = types.ModuleType('klippy.mathutil')
        mathutil.safe_float = float
        danger = types.ModuleType('klippy.extras.danger_options')
        danger.get_danger_options = DangerOptions
        control_mpc = types.ModuleType('klippy.extras.control_mpc')
        control_mpc.ControlMPC = None
        control_mpc.FILAMENT_TEMP_SRC_AMBIENT = 'ambient'
        control_mpc.FILAMENT_TEMP_SRC_FIXED = 'fixed'
        control_mpc.FILAMENT_TEMP_SRC_SENSOR = 'sensor'
        stubs.update({'mathutil': mathutil, 'extras.danger_options': danger,
                      'extras.control_mpc': control_mpc})
        packages.insert(0, '')
    installed = {}
    for name in packages:
        package = types.ModuleType((prefix + name).rstrip('.'))
        package.__path__ = [root]
        installed[package.__name__] = package
    for name, module in stubs.items():
        installed[prefix + name] = module
    for name, module in installed.items():
        parent, _, child = name.rpartition('.')
        if parent in installed:
            setattr(installed[parent], child, module)
    saved = dict(sys.modules)

    def import_module(name):
        full = prefix + name
        if full not in sys.modules:
            if '.' in name or kalico:
                importlib.import_module(full)
            else:                               # Klipper's top-level klippy/<name>.py
                load(full, os.path.join(root, name + '.py'))
        return sys.modules[full]
    try:
        sys.modules.update(installed)
        if not kalico:
            real_stepper_path = os.path.join(root, 'stepper.py')
            if os.path.isfile(real_stepper_path):
                real_stepper = load('_klipper_real_stepper', real_stepper_path)
                sys.modules.pop('_klipper_real_stepper', None)
                if hasattr(real_stepper, 'GenericPrinterRail'):
                    stepper.GenericPrinterRail = real_stepper.GenericPrinterRail
                    stepper.parse_step_distance = real_stepper.parse_step_distance
                    stepper.parse_gear_ratio = real_stepper.parse_gear_ratio
                    stepper.PrinterStepper = lambda cfg, units_in_radians=False: (
                        front.make_printer_stepper(cfg, real_stepper.parse_step_distance, units_in_radians)
                    )
            mathutil_path = os.path.join(root, 'mathutil.py')
            if os.path.isfile(mathutil_path):
                load('mathutil', mathutil_path)
        yield import_module
    finally:
        # every module the release imported goes, its own imports too: the next release
        # must not find them
        for name in list(sys.modules):
            if saved.get(name) is not sys.modules[name]:
                if name in saved:
                    sys.modules[name] = saved[name]
                elif name.split('.')[0] in KLIPPY_NAMES:
                    del sys.modules[name]


class _FallbackPrinterHoming:
    """Fallback matching klippy/extras/homing.py PrinterHoming.cmd_G28 when an offline
    cache directory does not have homing.py for that older/alternate pin."""

    def __init__(self, printer):
        self.printer = printer
        printer.lookup_object('gcode').register_command('G28', self.cmd_G28)

    def cmd_G28(self, gcmd):
        axes = [pos for pos, axis in enumerate('XYZ') if gcmd.get(axis, None) is not None]
        if not axes:
            axes = [0, 1, 2]
        homing_state = types.SimpleNamespace(get_axes=lambda: list(axes))
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        try:
            kin.home(homing_state)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error('Homing failed due to printer shutdown')
            self.printer.lookup_object('stepper_enable').motor_off()
            raise


class Printer:
    """klippy's Printer as the modules use it: objects, events, the shutdown state."""

    def __init__(self, front, command_error):
        self.front = front
        self.reactor = Reactor(front)
        mcu = Mcu()
        self.objects = {'mcu': mcu, 'pins': Pins(mcu)}
        self.handlers = {}
        self.shutdowns = []
        self.command_error = command_error
        self.config_error = ConfigError
        self.loaders = {'motion_queuing': MotionQueuing, 'query_endstops': QueryEndstops}

    def get_start_args(self):
        return {}

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)

    def send_event(self, event, *args):
        return [callback(*args) for callback in self.handlers.get(event, [])]

    def is_shutdown(self):
        return bool(self.shutdowns)

    def wait_while(self, condition, error_on_cancel=True):     # Kalico
        eventtime = self.reactor.monotonic()
        while condition(eventtime):
            eventtime = self.reactor.pause(eventtime + 1.)

    def invoke_shutdown(self, message, *args):
        if not self.shutdowns:
            self.shutdowns.append(message)
            self.send_event('klippy:shutdown')

    def get_state_message(self):
        if self.shutdowns:
            return self.shutdowns[0] + '\nOnce the underlying issue is corrected, use the ' \
                '"FIRMWARE_RESTART" command to reset the firmware', 'shutdown'
        return 'Printer is ready', 'ready'

    def set_rollover_info(self, *args, **kwargs):
        pass

    def add_object(self, name, obj):
        if name in self.objects:
            raise self.config_error("Printer object '%s' already created" % (name,))
        self.objects[name] = obj

    def lookup_object(self, name, default=ConfigError):
        if name in self.objects:
            return self.objects[name]
        if default is ConfigError:
            raise ConfigError("Unknown config object '%s'" % name)
        return default

    def lookup_objects(self, module=None):
        return [(name, obj) for name, obj in self.objects.items()
                if module is None or name == module or name.startswith(module + ' ')]

    def load_object(self, config, section, default=ConfigError):
        """The object of a section, made on first ask as klippy does: the extras module's
        load_config (REAL_EXTRAS), or a stand-in."""
        if section not in self.objects:
            if section in self.loaders:
                self.objects[section] = self.loaders[section]()
            elif section in REAL_EXTRAS:
                module = self.front.import_module('extras.' + section)
                self.objects[section] = module.load_config(Config(self.front, section))
            else:
                self.objects[section] = types.SimpleNamespace()
        return self.objects[section]


class BedMesh:
    """[bed_mesh] as the tools meet it (extras/bed_mesh.py; test_klipper_contract.py holds
    the names to its source): the profiles the config saves ([bed_mesh <name>]), the one
    loaded, BED_MESH_CLEAR and BED_MESH_PROFILE LOAD=. A loaded mesh moves Z under every
    X/Y move (Kinematics.check_move)."""

    def __init__(self, front):
        self.profiles = {section.split(' ', 1)[1]: {} for section in front.fileconfig.sections()
                         if section.startswith('bed_mesh ')}
        self.loaded = ''
        self.mesh_matrix = None
        front.gcode.register_command('BED_MESH_CLEAR', self.cmd_BED_MESH_CLEAR)
        front.gcode.register_command('BED_MESH_PROFILE', self.cmd_BED_MESH_PROFILE)

    def cmd_BED_MESH_CLEAR(self, gcmd):
        self.loaded = ''
        self.mesh_matrix = None

    def cmd_BED_MESH_PROFILE(self, gcmd):
        name = gcmd.get('LOAD')
        if name not in self.profiles:
            raise gcmd.error('bed_mesh: Unknown profile [%s]' % name)
        self.loaded = name

    def get_status(self, eventtime):
        matrix = (self.mesh_matrix if self.mesh_matrix is not None
                  else ([[0.0]] if self.loaded else [[]]))
        return {'profile_name': self.loaded, 'profiles': self.profiles, 'mesh_matrix': matrix}


class Configfile:
    """The configfile status: the config as written, the settings as read."""

    def __init__(self, front):
        self.front = front

    def get_status(self, eventtime):
        fileconfig = self.front.fileconfig
        settings = {}
        for section in fileconfig.sections():
            settings[section.lower()] = {option: option_value(fileconfig.get(section, option))
                                         for option in fileconfig.options(section)}
        for (section, option), value in self.front.tracking.items():
            settings.setdefault(section, {})[option] = value
        return {'config': {section: dict(fileconfig.items(section))
                           for section in fileconfig.sections()},
                'settings': settings, 'warnings': [], 'save_config_pending': False}


class Front:
    """The printer of `source` (a directory in tests/.klipper-src) with `printer_cfg`.
    scripts: every script run; console: every line Klipper printed; moves: each
    FORCE_MOVE and what the chips held while it ran; head_moves: each move the toolhead
    queued (G0/G1), the same way; homings: each G28, its axes, its accel and what the
    chips held then; chips: the TMC chip of each section; crashes: what failed in this
    stand-in itself. A section with no module here (an accelerometer, [resonance_tester])
    is config only."""

    @staticmethod
    def shake(speed: float, chopper: dict) -> float:
        """How hard a motor shakes the head, in mg, with its belt at `speed`: a resonance
        at 60 mm/s, and of the chopper toff 4, hend 3 the quietest."""
        return ((40. + 600. * math.exp(-((speed - 60.) / 10.) ** 2))
                * (1. + .1 * abs(chopper.get('toff', 4) - 4) + .05 * abs(chopper.get('hend', 3) - 3)))

    @staticmethod
    def chopper(move: dict, stepper: str) -> dict:
        """What the driver of `stepper` held during a move ({} without one)."""
        return move['chips'].get(next((section for section in move['chips']
                                       if section.endswith(' ' + stepper)), ''), {})

    def vibration(self, move: dict) -> float:
        """How hard the head shakes, in mg, during a FORCE_MOVE: its motor alone."""
        if self.is_generic_cartesian and move.get('stepper') != 'extruder':
            raise NotImplementedError(
                'FORCE_MOVE accelerometer vibration synthesis is not modeled for generic_cartesian')
        return self.shake(move['speed'], self.chopper(move, move['stepper']))

    def _canonical_sensor(self, chip_section: 'str | None') -> 'str | None':
        if chip_section is None:
            return next(iter(self._sensor_endpoints.values()), None)
        clean = chip_section.strip()
        if clean in self._configured_sensors:
            return clean
        low = clean.lower()
        for sec in self._configured_sensors:
            if sec.lower() == low or sec.split()[-1] == clean or sec.split()[-1].lower() == low:
                return sec
        return clean

    def _default_generic_sensor_carriages(self) -> 'set[str]':
        kin = self.toolhead.get_kinematics()
        return {c.get_name() for c in getattr(kin, 'primary_carriages', ())
                if c.get_axis() in (0, 1)}

    def mount_sensor(self, chip_section: str, carriages, *, crosstalk: float = 0.0):
        """Bind an accelerometer section to the carriage short names that physically carry it."""
        canon = self._canonical_sensor(chip_section)
        self._sensor_mounts[canon] = ({str(c) for c in carriages}, float(crosstalk))

    def inject_sensor_fault(self, chip_section: str, *, overflows: int = 0,
                            flatline: bool = False, non_finite: bool = False,
                            drop: bool = False):
        """Configure deterministic stream faults for one accelerometer section."""
        canon = self._canonical_sensor(chip_section)
        self._sensor_faults[canon] = {
            'overflows': int(overflows),
            'flatline': bool(flatline),
            'non_finite': bool(non_finite),
            'drop': bool(drop),
        }

    def head_vibration(self, move: dict, sensor: 'str | None' = None) -> float:
        """How hard the head shakes, in mg, during a toolhead move: each X/Y rail whose
        belt runs, as its motors do on the average (a twin left on other registers
        shows); standstill noise when neither runs."""
        if self.is_generic_cartesian:
            canon = self._canonical_sensor(sensor)
            mounted, crosstalk = self._sensor_mounts.get(
                canon, (self._default_generic_sensor_carriages(), 0.0))
            stepper_speeds = move.get('stepper_speeds') or {}
            mount_map = move.get('stepper_mount_carriages') or {}
            kin_coeffs = move.get('kin_coeffs') or {}
            mounted_shakes = []
            other_shakes = []
            for st_name, spd in stepper_speeds.items():
                if spd <= 0.:
                    continue
                coeffs = kin_coeffs.get(st_name, (0., 0., 0.))
                if not (coeffs[0] or coeffs[1]):
                    continue
                shk = self.shake(spd, self.chopper(move, st_name))
                if set(mount_map.get(st_name, ())) & mounted:
                    mounted_shakes.append(shk)
                else:
                    other_shakes.append(shk)
            direct_mg = (sum(mounted_shakes) / len(mounted_shakes)) if mounted_shakes else 0.0
            other_mg = (sum(other_shakes) / len(other_shakes)) if other_shakes else 0.0
            total = direct_mg + crosstalk * other_mg
            return total if total > STANDSTILL_MG else STANDSTILL_MG
        mg = 0.
        for axis in 'xy':
            motors = self.rail(axis)
            if move['belts'][axis] and motors:
                mg += sum(self.shake(move['belts'][axis], self.chopper(move, motor))
                          for motor in motors) / len(motors)
        return mg or STANDSTILL_MG

    def samples(self, start: float, end: float, sensor: 'str | None' = None) -> list:
        """The accelerometer's samples over [start, end): standstill noise, a move shaking
        the head as hard as vibration() or head_vibration() says."""
        canon = self._canonical_sensor(sensor)
        fault = self._sensor_faults.get(canon) or {}
        if fault.get('drop'):
            return []
        count = int((end - start) * SAMPLE_HZ)
        if fault.get('flatline'):
            return [[start + i / SAMPLE_HZ, 0., 0., 980.] for i in range(count)]
        if fault.get('non_finite'):
            return [[start + i / SAMPLE_HZ, float('nan') if i % 16 == 0 else 0., 0., 980.]
                    for i in range(count)]
        out = []
        moves = [(move['window'], self.vibration(move)) for move in self.moves
                 if move['window'][1] > start and move['window'][0] < end]
        use_sensor_arg = bool(self.is_generic_cartesian or self._sensor_mounts)
        moves += [
            (
                move['window'],
                self.head_vibration(move, sensor=canon)
                if use_sensor_arg else self.head_vibration(move),
            )
            for move in self.head_moves
            if move['window'][1] > start and move['window'][0] < end
        ]
        for i in range(count):
            t = start + i / SAMPLE_HZ
            mg = next((mg for (low, high), mg in moves if low <= t <= high), STANDSTILL_MG)
            out.append([t, mg * math.sin(i * 0.7), mg * math.cos(i * 1.3), 980.])
        return out

    @staticmethod
    def sources() -> 'list[str | None]':
        """The fetched releases the printer is built from."""
        found = sorted(name for name in os.listdir(SRC) if os.path.isfile(
            os.path.join(SRC, name, 'stepper_enable.py'))) if os.path.isdir(SRC) else []
        return found or [None]

    def _index_configured_sensors(self):
        self._configured_sensors = []
        self._sensor_endpoints = {}
        for section in self.fileconfig.sections():
            parts = section.split()
            if not parts:
                continue
            head = parts[0].lower()
            if head in ACCEL_SECTIONS:
                endpoint = ACCEL_ENDPOINTS.get(head, '%s/dump_%s' % (head, head))
                sensor_param = parts[-1]
                self._configured_sensors.append(section)
                self._sensor_endpoints[(endpoint, sensor_param)] = section
            elif head == 'beacon' and (len(parts) == 1 or (len(parts) == 3 and parts[1].lower() == 'sensor')):
                sensor_param = None if len(parts) == 1 else parts[-1]
                self._configured_sensors.append(section)
                self._sensor_endpoints[('beacon/dump_accel', sensor_param)] = section

    def __init__(self, source: str, printer_cfg: str):
        self.source = source
        self.fileconfig = configparser.RawConfigParser(strict=False,
                                                       inline_comment_prefixes=(';', '#'))
        self.fileconfig.read_string(printer_cfg)
        self.tracking = {}
        self.homing = False
        self._homing_physical_target = None
        self.homing_overshoot = {}
        self.endstop_trigger_offset = {}
        self.console, self.moves, self.head_moves, self.chips = [], [], [], {}
        self.homings = []
        self.steppers, self.sensors = {}, []
        self.crashes, self.scripts, self.listeners = [], [], []
        self._sensor_mounts = {}
        self._sensor_faults = {}
        self._sensor_overflow_totals = {}
        self._stream_lock = threading.Lock()
        self._stream_sinks = {}
        self._index_configured_sensors()
        with release_modules(source, self) as import_module:
            self.import_module = import_module
            gcode = import_module('gcode')
            self.printer = printer = Printer(self, gcode.CommandError)
            self.gcode = gcode.GCodeDispatch(printer)
            printer.objects['gcode'] = self.gcode
            self.gcode.register_output_handler(self.console.append)
            self.gcode.register_output_handler(
                lambda line: [listener(line) for listener in list(self.listeners)])
            printer.objects['configfile'] = Configfile(self)
            printer.objects['idle_timeout'] = types.SimpleNamespace(get_status=lambda t: {'state': 'Ready'})
            toolhead = import_module('toolhead')
            self.toolhead = toolhead.ToolHead(Config(self, 'printer'))
            printer.objects['toolhead'] = self.toolhead
            if hasattr(toolhead, 'ToolHeadCommandHelper'):      # master: the commands live there
                toolhead.ToolHeadCommandHelper(Config(self, 'printer'))
            # as the release builds them from printer.cfg: display_status for [display_status]
            # or [display], respond for [respond] (Kalico: always)
            has = self.fileconfig.has_section
            self.toolhead.get_kinematics().home = self._home_kinematics
            has_real_homing = os.path.isfile(os.path.join(SRC, source, 'homing.py'))
            for name in ('gcode_move', 'stepper_enable', 'force_move') + (
                    ('homing',) if has_real_homing else ()) + (
                    ('display_status',) if has('display_status') or has('display') else ()) + (
                    ('respond',) if has('respond') or source.startswith('kalico') else ()) + (
                    ('chopper_autotune_guard',) if has('chopper_autotune_guard') else ()):
                printer.load_object(Config(self, name), name)
            if not has_real_homing:
                printer.objects['homing'] = _FallbackPrinterHoming(printer)
            printer.objects['force_move'].manual_move = self.manual_move
            self.calc_move_time = import_module('extras.force_move').calc_move_time
            for section in self.fileconfig.sections():
                if section.split()[0] == 'gcode_macro' and ' ' in section:
                    macro_mod = import_module('extras.gcode_macro')
                    printer.objects[section] = macro_mod.load_config_prefix(Config(self, section))
            if self.fileconfig.has_section('bed_mesh'):
                printer.objects['bed_mesh'] = BedMesh(self)
            for section in self.fileconfig.sections():
                if ((section == 'dual_carriage' or section.startswith(STEPPER_PREFIXES))
                        and section not in self.steppers):
                    self.add_stepper(section)
            heaters = printer.load_object(Config(self, 'heaters'), 'heaters')
            heaters.have_load_sensors = True            # temperature_sensors.cfg: not here
            heaters.add_sensor_factory('thermistor', Thermistor)
            for section in self.fileconfig.sections():
                if self.fileconfig.has_option(section, 'heater_pin'):
                    # an extruder's heater: PrinterExtruder sets it up under its name
                    heater = heaters.setup_heater(Config(self, section), 'T0')
                    printer.objects.setdefault(section, heater)
            # the SPI transports the drivers share (tmc5160 and tmc2240 take tmc2130's)
            import_module('extras.tmc2130').MCU_TMC_SPI = Chip
            import_module('extras.tmc2660').MCU_TMC2660_SPI = Chip
            for section in self.fileconfig.sections():
                kind = section.split()[0]
                if kind in TMC_SECTIONS:
                    module = import_module('extras.' + kind)
                    printer.objects[section] = module.load_config_prefix(Config(self, section))
            printer.send_event('klippy:mcu_identify')
            printer.send_event('klippy:connect')
            printer.send_event('klippy:ready')
            printer.reactor.run_callbacks()
        del self.import_module
        self.toolhead.trapq_append = self.trapq_append

    def heat(self, eventtime: float):
        """A second passes: each heater is at its target (off: the room's 25 C)."""
        for sensor in self.sensors:
            heater = sensor.callback.__self__
            sensor.callback(eventtime, heater.target_temp or 25.)

    def add_stepper(self, section: str):
        """What stepper.PrinterStepper registers a stepper with: stepper_enable, force_move."""
        stepper = self.steppers[section] = Stepper(section, mcu=self.printer.objects['mcu'])
        config = Config(self, section)
        config.get('step_pin')
        config.get('dir_pin')
        for name in ('stepper_enable', 'force_move'):
            self.printer.load_object(config, name).register_stepper(config, stepper)

    def make_printer_stepper(self, config: Config, step_dist_fn, units_in_radians: bool = False):
        """Real stepper.PrinterStepper hook used by generic_cartesian / kinematic_stepper."""
        ppins = self.printer.lookup_object('pins')
        ppins.lookup_pin(config.get('step_pin'), can_invert=True)
        ppins.lookup_pin(config.get('dir_pin'), can_invert=True)
        rot_dist, steps_per_rot = step_dist_fn(config, units_in_radians, True)
        config.getfloat('step_pulse_duration', None, minval=0., maxval=.001)
        section = config.get_name()
        stepper = self.steppers[section] = Stepper(
            section, mcu=self.printer.objects['mcu'], step_dist=rot_dist / steps_per_rot)
        for name in ('stepper_enable', 'force_move'):
            self.printer.load_object(config, name).register_stepper(config, stepper)
        return stepper

    @property
    def is_generic_cartesian(self) -> bool:
        return self.fileconfig.get('printer', 'kinematics', fallback='').strip() == 'generic_cartesian'

    def rail(self, axis: str) -> 'list[str]':
        """The steppers of an axis's rail: stepper_x and its twins (stepper_x1...), or
        steppers with non-zero post-IDEX kinematic coefficient on generic_cartesian."""
        if self.is_generic_cartesian:
            kin = self.toolhead.get_kinematics()
            idx = 'xyz'.index(axis)
            matr, _ = kin._get_kinematics_coeffs()
            return [ks.get_name() for ks, row in zip(kin.kin_steppers, matr) if row[idx]]
        return [name for name in self.steppers
                if name.startswith('stepper_') and name[8:9] == axis]

    def belts(self, head) -> dict:
        """How far (or how fast) each rail's belt runs for the head's x, y, z: CoreXY's X
        rail runs x+y, its Y rail x-y (corexy.py)."""
        return {axis: abs(belt) for axis, belt in zip('xyz', self.signed_belts(head))}

    @property
    def coupled(self):
        return self.fileconfig.get('printer', 'kinematics').endswith(('corexy', 'hbot'))

    def signed_belts(self, head):
        x, y, z = head
        return (x + y, x - y, z) if self.coupled else (x, y, z)

    def microstep(self, axis: str) -> float:
        """How far the belt of an axis's rail runs on one microstep."""
        section = 'stepper_' + axis
        if not self.fileconfig.has_section(section):
            names = self.rail(axis)
            return self.steppers[names[0]].get_step_dist() if names else 0.00125
        return self.fileconfig.getfloat(section, 'rotation_distance') / (
            self.fileconfig.getint(section, 'full_steps_per_rotation', fallback=200)
            * self.fileconfig.getint(section, 'microsteps'))

    def turned(self, head) -> 'list[str]':
        """The rails a head move of x, y, z turns: a belt that runs less than a microstep
        stands (a G-code coordinate rounded to 0.001 mm leaves a CoreXY diagonal that much
        off on the other belt)."""
        return [axis for axis, run in self.belts(head).items()
                if run and run >= self.microstep(axis)]

    def step(self, rails):
        """The motors of each rail step; an enable that caused has rewritten the driver by
        the time the move runs."""
        for name in sorted(name for axis in rails for name in self.rail(axis)):
            self.steppers[name].step(self.toolhead.print_time)
        self.printer.reactor.run_callbacks()

    def trapq_append(self, trapq, print_time, accel_t, cruise_t, decel_t, start_x, start_y,
                     start_z, axes_r_x, axes_r_y, axes_r_z, start_v, cruise_v, accel):
        """The toolhead queues a move as the release planned it: its window and cruise,
        where it starts and ends, the head's speed and accel, each rail's belt speed, the
        toolhead's minimum_cruise_ratio, and what the chips held while it ran."""
        start, direction = (start_x, start_y, start_z), (axes_r_x, axes_r_y, axes_r_z)
        end_v = cruise_v - accel * decel_t
        distance = ((start_v + cruise_v) * accel_t / 2 + cruise_v * cruise_t
                    + (cruise_v + end_v) * decel_t / 2)
        disp_vec = [r * distance for r in direction]
        vel_vec = [r * cruise_v for r in direction]
        turned = self.turned(disp_vec)
        record = {
            'start': start, 'end': tuple(s + d for s, d in zip(start, disp_vec)),
            'speed': cruise_v, 'accel': accel,
            'belts': {axis: speed if axis in turned else 0.
                      for axis, speed in self.belts(vel_vec).items()},
            'window': (print_time, print_time + accel_t + cruise_t + decel_t),
            'cruise': (print_time + accel_t, print_time + accel_t + cruise_t),
            'cruise_ratio': self.toolhead.get_status(0.)['minimum_cruise_ratio'],
            'chips': {section: chip.chopper() for section, chip in self.chips.items()},
        }
        if self.is_generic_cartesian:
            kin = self.toolhead.get_kinematics()
            matr, _ = kin._get_kinematics_coeffs()
            root_rails_set = set(kin.carriages.values())
            kin_coeffs = {}
            stepper_carriages = {}
            stepper_mount_carriages = {}
            stepper_speeds = {}
            stepped_any = False
            for ks, row in zip(kin.kin_steppers, matr):
                st_name = ks.get_name()
                f_row = tuple(float(c) for c in row)
                kin_coeffs[st_name] = f_row
                raw_cs = tuple(c.get_name() for c in ks.get_carriages())
                stepper_carriages[st_name] = raw_cs
                mount_cs = set(raw_cs)
                for c_obj in ks.get_carriages():
                    if c_obj not in root_rails_set and hasattr(c_obj, 'primary_carriage'):
                        mount_cs.add(c_obj.primary_carriage.get_name())
                stepper_mount_carriages[st_name] = tuple(sorted(mount_cs))
                step_dist = ks.get_stepper().get_step_dist()
                travel_mm = abs(sum(c * d for c, d in zip(f_row, disp_vec)))
                if travel_mm >= step_dist:
                    stepper_speeds[st_name] = abs(sum(c * v for c, v in zip(f_row, vel_vec)))
                    ks.get_stepper().step(print_time)
                    stepped_any = True
                else:
                    stepper_speeds[st_name] = 0.0
            if stepped_any:
                self.printer.reactor.run_callbacks()
            # Re-snapshot chips after any step-enable callback ran.
            record['chips'] = {section: chip.chopper() for section, chip in self.chips.items()}
            record['kin_coeffs'] = kin_coeffs
            record['stepper_carriages'] = stepper_carriages
            record['stepper_mount_carriages'] = stepper_mount_carriages
            record['stepper_speeds'] = stepper_speeds
        self.head_moves.append(record)

    def manual_move(self, stepper, dist, speed, accel=0.):
        """force_move's own manual_move stepped the motor through the step generation;
        each move keeps what the chips held while it ran."""
        _, accel_t, cruise_t, _ = self.calc_move_time(dist, speed, accel)
        start = self.toolhead.get_last_move_time()
        stepper.step(start)
        # the motor starts a buffer time later: an enable it caused has rewritten the
        # driver by then (on a stepper without its own enable pin toff comes back)
        self.printer.reactor.run_callbacks()
        self.moves.append({'stepper': stepper.get_name(), 'distance': dist, 'speed': speed,
                           'accel': accel, 'window': (start, start + 2 * accel_t + cruise_t),
                           'chips': {section: chip.chopper() for section, chip in self.chips.items()}})
        self.toolhead.dwell(2 * accel_t + cruise_t)

    def _home_kinematics(self, homing_state):
        """Homing as PrinterHoming.cmd_G28 calls kin.home(homing_state): each requested
        axis on its position_endstop, its steppers stepped, homed."""
        axes = ['XYZ'[idx] for idx in homing_state.get_axes()] or list('XYZ')
        homing_entry = {
            'axes': ''.join(axes).lower(),
            'accel': self.toolhead.get_status(0.)['max_accel'],
            'cruise_ratio': self.toolhead.get_status(0.)['minimum_cruise_ratio'],
            'chips': {section: chip.chopper() for section, chip in self.chips.items()},
        }
        self.homings.append(homing_entry)
        if self.is_generic_cartesian:
            kin = self.toolhead.get_kinematics()
            kin._check_kinematics(self.printer.command_error)
            dc_mod = getattr(kin, 'dc_module', None)
            homed_rails = {}
            for axis in axes:
                idx = 'XYZ'.index(axis)
                ax_low = axis.lower()
                if dc_mod is not None and idx in dc_mod.get_axes():
                    homing_rails = [r for r in dc_mod.primary_rails if r.axis == idx]
                    order_names = []
                    for dc_rail in homing_rails:
                        dcs = [dc for dc in dc_mod.dc_rails.values()
                               if dc_rail.rail in (dc.rail, dc.dual_rail)]
                        if (len(dcs) > 1
                                and (dc_mod.get_dc_order(dcs[0], dcs[1]) > 0)
                                != dcs[0].rail.get_homing_info().positive_dir):
                            dcs.reverse()
                        for dc in dcs:
                            order_names.append(dc.rail.get_name(short=True))
                            dc_mod.toggle_active_dc_rail(dc)
                            for st in dc.rail.get_steppers():
                                st.step(self.toolhead.print_time)
                            pos = self.toolhead.get_position()
                            pos[idx] = dc.rail.get_homing_info().position_endstop
                            self.homing = True
                            try:
                                self.toolhead.set_position(pos, homing_axes=ax_low)
                            finally:
                                self.homing = False
                            self.printer.send_event(
                                'homing:home_rails_end',
                                types.SimpleNamespace(get_axes=lambda ax=idx: [ax]),
                                [dc.rail],
                            )
                    dc_mod.activate_dc_mode(homing_rails[0], 'PRIMARY')
                    homed_rails[ax_low] = order_names
                else:
                    primary_c = next(c for c in kin.primary_carriages if c.get_axis() == idx)
                    for st in primary_c.get_rail().get_steppers():
                        st.step(self.toolhead.print_time)
                    pos = self.toolhead.get_position()
                    pos[idx] = primary_c.get_rail().get_homing_info().position_endstop
                    self.homing = True
                    try:
                        self.toolhead.set_position(pos, homing_axes=ax_low)
                    finally:
                        self.homing = False
                    self.printer.send_event(
                        'homing:home_rails_end',
                        types.SimpleNamespace(get_axes=lambda ax=idx: [ax]),
                        [primary_c.get_rail()],
                    )
                    homed_rails[ax_low] = [primary_c.get_name()]
            self.printer.reactor.run_callbacks()
            homing_entry['rails'] = homed_rails
            homing_entry['chips'] = {section: chip.chopper()
                                     for section, chip in self.chips.items()}
            return
        self.step({rail for axis in axes
                   for rail in self.turned([float(axis == name) for name in 'XYZ'])})
        kin = self.toolhead.get_kinematics()
        for axis in axes:
            idx = 'XYZ'.index(axis)
            ax_low = axis.lower()
            section = 'stepper_' + ax_low
            endstop = self.fileconfig.getfloat(
                section, 'position_endstop',
                fallback=self.fileconfig.getfloat(section, 'position_min', fallback=0.))
            low, high = kin.limits[ax_low]
            toward_max = self.fileconfig.getboolean(section, 'homing_positive_dir', fallback=None)
            if toward_max is None:
                toward_max = endstop > (low + high) / 2
            sign = 1.0 if toward_max else -1.0
            trig_spec = self.endstop_trigger_offset.get(ax_low, 0.0)
            trig_off = float(trig_spec(list(kin.head)) if callable(trig_spec) else trig_spec)
            over_spec = self.homing_overshoot.get(ax_low, 0.0)
            if callable(over_spec):
                over_spec = over_spec(list(kin.head))
            over_vec = [0.0, 0.0, 0.0]
            if isinstance(over_spec, tuple):
                da = over_spec[0] * self.microstep('x')
                db = over_spec[1] * self.microstep('y')
                over_vec = [(da + db) / 2.0, (da - db) / 2.0, 0.0]
            elif over_spec:
                signed_mm = sign * float(over_spec)
                if self.coupled and ax_low in ('x', 'y'):
                    da = round(signed_mm / self.microstep('x')) * self.microstep('x')
                    b_in = signed_mm if ax_low == 'x' else -signed_mm
                    db = round(b_in / self.microstep('y')) * self.microstep('y')
                    over_vec = [(da + db) / 2.0, (da - db) / 2.0, 0.0]
                else:
                    over_vec[idx] = round(signed_mm / self.microstep(ax_low)) * self.microstep(ax_low)
            position = self.toolhead.get_position()
            position[idx] = endstop
            target_head = list(kin.head)
            target_head[idx] = endstop + trig_off
            for k in range(3):
                position[k] += over_vec[k]
                target_head[k] += over_vec[k]
            self.homing = True
            self._homing_physical_target = target_head
            try:
                self.toolhead.set_position(position, homing_axes=ax_low)
            finally:
                self._homing_physical_target = None
                self.homing = False

    def endstops(self) -> dict:
        """query_endstops/status: each X/Y/Z endstop, named as the release's stepper.py
        names it (the short 'x' where the rail registers stepper.get_name(short=True)),
        triggered with the head at or past it."""
        if self.is_generic_cartesian:
            qe = self.printer.lookup_object('query_endstops', None)
            return {name: 'open' for _, name in getattr(qe, 'endstops', ())}
        with open(os.path.join(SRC, self.source, 'stepper.py')) as module:
            tree = ast.parse(module.read())
        short = any(isinstance(node, ast.FunctionDef) and 'register_endstop' in ast.dump(node)
                    and 'short' in ast.dump(node) for node in ast.walk(tree))
        kinematics = self.toolhead.get_kinematics()
        out = {}
        for index, axis in enumerate('xyz'):
            section = 'stepper_' + axis
            if not self.fileconfig.has_option(section, 'endstop_pin'):
                continue
            endstop = self.fileconfig.getfloat(section, 'position_endstop')
            low, high = kinematics.limits[axis]
            at_max = endstop > (low + high) / 2
            head = kinematics.head[index]
            hit = head >= endstop - 1e-6 if at_max else head <= endstop + 1e-6
            out[axis if short else section] = 'TRIGGERED' if hit else 'open'
        return out

    def run(self, script: str) -> 'str | None':
        """A gcode/script request: None, or the error the API server answers."""
        self.scripts.append(script)
        try:
            self.gcode.run_script(script)
            if script.startswith('SET_HEATER_TEMPERATURE HEATER=extruder TARGET=') and (
                    self.printer.objects['extruder'].target_temp > 0):
                self.printer.reactor.pause(self.printer.reactor.monotonic() + 1.)
            return None
        except self.printer.command_error as why:
            return str(why)
        finally:
            self.printer.reactor.run_callbacks()
            self.printer.reactor.poll_drivers()

    def status(self, objects: dict) -> dict:
        """objects/query: the fields asked for of each object there is."""
        out = {}
        for name, fields in objects.items():
            obj = self.printer.lookup_object(name, None)
            if obj is None or not hasattr(obj, 'get_status'):
                continue
            status = obj.get_status(0.)
            if name == 'extruder':
                # PrinterExtruder adds this field to its heater's status.
                status['can_extrude'] = obj.can_extrude
            out[name] = {field: value for field, value in status.items()
                         if fields is None or field in fields}
        return out

    def connect(self, path: str = '<front>') -> Klippy:
        """Our Klippy client on a socket pair, this printer serving the API requests."""
        client, server = socket.socketpair()
        threading.Thread(target=self.serve, args=(server,), daemon=True).start()
        return Klippy(path, timeout=10.0).connect(sock=client)

    def _flush_all_streams(self):
        now_t = self.toolhead.print_time
        dt = 1.0 / SAMPLE_HZ
        with self._stream_lock:
            sinks = list(self._stream_sinks.items())
            sink_plan = []
            emitting_sensors = []
            for _sink_key, sink in sinks:
                sensor = sink['sensor']
                fault = self._sensor_faults.get(sensor) or {}
                if fault.get('drop'):
                    sink_plan.append((sink, sensor, 'drop', None))
                    continue
                if self.is_generic_cartesian:
                    if sink.get('last_sample_t', -1.0) >= now_t:
                        continue
                    start_t = sink['sampled']
                    if now_t <= start_t:
                        count = 1
                    else:
                        count = int((now_t - start_t) * SAMPLE_HZ) + 1
                        while start_t + (count - 1) / SAMPLE_HZ < now_t:
                            count += 1
                    sink_plan.append((sink, sensor, 'generic', count))
                else:
                    sink_plan.append((sink, sensor, 'classic', None))
                if sensor not in emitting_sensors:
                    emitting_sensors.append(sensor)
            batch_overflows = {}
            for sensor in emitting_sensors:
                fault = self._sensor_faults.get(sensor) or {}
                inc = max(0, int(fault.get('overflows') or 0))
                total = self._sensor_overflow_totals.get(sensor, 0) + inc
                self._sensor_overflow_totals[sensor] = total
                batch_overflows[sensor] = total
        for sink, sensor, mode, count in sink_plan:
            if mode == 'drop':
                if now_t > sink['sampled']:
                    skip = max(1, math.ceil((now_t - sink['sampled']) * SAMPLE_HZ - 1e-9))
                    sink['sampled'] += skip * dt
                continue
            if mode == 'generic':
                start_t = sink['sampled']
                data = self.samples(start_t, start_t + (count + 0.5) * dt, sensor=sensor)[:count]
            else:
                data = self.samples(sink['sampled'], now_t + 0.1, sensor=sensor)
            if data:
                sink['last_sample_t'] = data[-1][0]
                sink['sampled'] = data[-1][0] + dt
                sink['send'](dict(sink['template'],
                                  params={'data': data, 'errors': 0,
                                          'overflows': batch_overflows[sensor]}))

    def serve(self, sock):
        lock = threading.Lock()
        conn_id = object()
        output, subscriptions = [], {}

        def send(message):
            with lock:
                try:
                    sock.sendall(json.dumps(message).encode() + b'\x03')
                except OSError:                     # a client gone: Klipper drops it too
                    pass

        def listener(line):
            for template in output:
                send(dict(template, params={'response': line}))
        self.listeners.append(listener)
        try:
            with sock:
                self.serve_requests(sock, conn_id, send, output, subscriptions)
        finally:
            self.listeners.remove(listener)
            with self._stream_lock:
                removed_sensors = set()
                for key in [k for k in self._stream_sinks if k[0] is conn_id]:
                    removed_sensors.add(self._stream_sinks[key]['sensor'])
                    del self._stream_sinks[key]
                still_active = {s['sensor'] for s in self._stream_sinks.values()}
                for sensor in removed_sensors - still_active:
                    self._sensor_overflow_totals[sensor] = 0

    def serve_requests(self, sock, conn_id, send, output, subscriptions):
        buffer = b''
        while True:
            try:
                chunk = sock.recv(65536)
            except OSError:
                return
            if not chunk:
                return
            buffer += chunk
            while b'\x03' in buffer:
                raw, buffer = buffer.split(b'\x03', 1)
                request = json.loads(raw)
                try:
                    result, error = self.answer(request, conn_id, send, output, subscriptions)
                except Exception as why:            # a bug of this stand-in, not Klipper's answer
                    self.crashes.append(why)
                    result, error = {}, 'stand-in failed: %r' % why
                if error is None:
                    send({'id': request['id'], 'result': result})
                else:
                    send({'id': request['id'], 'error': {'error': 'WebRequestError', 'message': error}})

    def answer(self, request, conn_id, send, output, subscriptions):
        """(result, error) of one API request."""
        method, params = request['method'], request.get('params', {})
        result, error = {}, None
        self.printer.reactor.poll_drivers()         # what Klipper polled while the tool waited
        if method == 'gcode/script':
            error = self.run(params['script'])
            for template in subscriptions.values():
                send(dict(template, params={'eventtime': 0., 'status': self.status(
                    template['objects'])}))
            self._flush_all_streams()
        elif method == 'gcode/subscribe_output':
            output.append(params['response_template'])
        elif method in ('objects/query', 'objects/subscribe'):
            result = {'eventtime': 0., 'status': self.status(params['objects'])}
            if method == 'objects/subscribe':
                subscriptions[request['id']] = dict(params['response_template'],
                                                    objects=params['objects'])
        elif method == 'query_endstops/status':
            result = self.endstops()
        elif method == 'objects/list':
            result = {'objects': list(self.printer.objects)}
        elif method == 'info':
            message, state = self.printer.get_state_message()
            result = {'state': state, 'state_message': message,
                      'klipper_path': os.path.join(SRC, self.source),
                      'process_id': os.getpid(), 'software_version': self.source}
        elif '/dump_' in method:                    # an accelerometer's stream
            sensor_param = params.get('sensor')
            if self.is_generic_cartesian or self._sensor_endpoints:
                canon = self._sensor_endpoints.get((method, sensor_param))
                if canon is None:
                    return {}, "Unknown sensor '%s' for %s" % (sensor_param, method)
            else:
                canon = sensor_param
            with self._stream_lock:
                if not any(s['sensor'] == canon for s in self._stream_sinks.values()):
                    self._sensor_overflow_totals[canon] = 0
                self._stream_sinks[(conn_id, method, sensor_param)] = {
                    'template': dict(params['response_template']),
                    'sampled': self.toolhead.print_time,
                    'last_sample_t': -1.0,
                    'sensor': canon,
                    'send': send,
                }
            result = {'header': ['time', 'x_acceleration', 'y_acceleration',
                                 'z_acceleration']}
        else:
            error = 'No registered endpoint %s' % method
        return result, error


class FrontMoonraker:
    """Moonraker in front of a Front: the files API on its printer.cfg (and any included
    config files) and the tool's files beside it, G-code to the printer, and a RESTART that
    builds the printer again from the active config files uploaded."""

    def __init__(self, source: str, printer_cfg: str,
                 extra_files: 'dict[str, str] | None' = None):
        self.source = source
        self.files = {'printer.cfg': printer_cfg}
        if extra_files:
            self.files.update(extra_files)
        self.front = Front(source, self._combined_cfg())
        self.uploads, self.restarts = [], 0

    def _combined_cfg(self) -> str:
        from chopper_autotune import analyze
        non_backup = [n for n in self.files if not analyze.is_backup(n)
                      and n != analyze.LAST_SAVE
                      and not n.startswith('chopper-autotune/originals/')]
        if non_backup == ['printer.cfg'] and '[include ' not in self.files['printer.cfg']:
            return self.files['printer.cfg']
        chunks = analyze.resolve_config_chunks(list(self.files), self.files.__getitem__)
        return '\n'.join(text for _name, text in chunks if text)

    def settings(self) -> dict:
        return self.front.status({'configfile': ['settings']})['configfile']['settings']

    def config_and_settings(self) -> 'tuple[dict, dict]':
        cf = self.front.status({'configfile': ['config', 'settings']})['configfile']
        return cf['config'], cf['settings']

    def dual_carriage_status(self) -> 'dict | None':
        return self.front.status({'dual_carriage': None}).get('dual_carriage')

    def guard_status(self) -> 'dict | None':
        return self.front.status({'chopper_autotune_guard': None}).get('chopper_autotune_guard')

    def accepted_commands(self) -> 'set[str]':
        return set(self.front.status({'gcode': ['commands']})['gcode']['commands'])

    def is_printing(self) -> bool:
        return False

    def list_config_files(self) -> 'list[str]':
        return list(self.files)

    def download_config(self, name: str, missing_ok: bool = False) -> 'str | None':
        return self.files.get(name) if missing_ok else self.files[name]

    def upload_config(self, name: str, content: str):
        self.uploads.append(name)
        self.files[name] = content

    def delete_config(self, name: str):
        del self.files[name]

    def gcode(self, script: str):
        if script.strip() == 'RESTART':
            self.restarts += 1
            self.front = Front(self.source, self._combined_cfg())
            return
        error = self.front.run(script)
        if error is not None:
            raise MoonrakerError(error)

    def set_tmc_fields(self, stepper: str, fields: dict):
        self.gcode(tmc.set_fields_script(stepper, fields))
