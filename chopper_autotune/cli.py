"""Command line: `collect` gathers a dataset on the printer host, `analyze` works offline."""
from __future__ import annotations

import argparse
import os
import re
import signal
import sys
import weakref

from . import jobs, parameters, tmc
from .jobs import printer_lock
from .tmc import Range                  # not from collect: parse before numpy loads


TRUE_VALUES = ('1', 'true', 'yes', 'on', 'y')      # analyze.sh matches the same


def _chopper(text: str) -> tmc.Chopper:
    parts = [int(v) for v in text.replace('/', ',').split(',')]
    if len(parts) != 4:
        raise argparse.ArgumentTypeError('expected tbl,toff,hstrt,hend, e.g. 2,3,5,0')
    chopper = tmc.Chopper(*parts)
    problem = tmc.validate(chopper)
    if problem is not None:
        # SET_TMC_FIELD masks a value without an error: toff=16 lands as 0, the driver off
        raise argparse.ArgumentTypeError(problem)
    return chopper


def add_motor(parser: argparse.ArgumentParser, both: bool, help_text: str,
              optional: bool = False):
    """MOTOR of a command that runs motor A or B, or, with `both`, both of them by default;
    `optional`: none by default (None). The command gets the stepper axis (a=stepper_x,
    b=stepper_y), an error names the motors. x/y/xy are accepted too, so old scripts keep
    working."""
    axes = {'a': 'x', 'b': 'y', 'x': 'x', 'y': 'y'}
    if both:
        axes.update(ab='xy', xy='xy')
    expected = ('expected MOTOR=A, MOTOR=B or MOTOR=AB for both; got %r' if both
                else 'expected MOTOR=A or MOTOR=B, one motor per run; got %r')

    def motor(value: str) -> str:
        if value.lower() not in axes:
            raise argparse.ArgumentTypeError(expected % value)
        return axes[value.lower()]
    parser.add_argument('--motor', '--axis', dest='axis', metavar='MOTOR', type=motor,
                        default=None if optional else 'xy' if both else 'x', help=help_text)


def _save_motors(text: str) -> str:
    """MOTOR of CHOPPER_SAVE: A, B and E (the extruder) in any combination, as 'AB'."""
    letters = set(text.upper())
    if not letters or not letters <= set('ABE'):
        raise argparse.ArgumentTypeError('expected motors A, B, E or several of them, e.g. AB')
    return ''.join(motor for motor in 'ABE' if motor in letters)


def _carriage_token(item: str, raw: str) -> str:
    clean = item.strip()
    if not clean or any(ch.isspace() for ch in clean):
        raise argparse.ArgumentTypeError(
            'expected carriage name without spaces, e.g. CARRIAGE=xc, got %r' % raw
        )
    return clean


def _carriage_one(text: str) -> str:
    parts = text.split(',')
    if len(parts) != 1:
        raise argparse.ArgumentTypeError(
            'expected one carriage per run, e.g. CARRIAGE=xc, got %r' % text
        )
    return _carriage_token(parts[0], text)


def _carriage_list(text: str) -> str:
    parts = [_carriage_token(part, text) for part in text.split(',')]
    if not parts:
        raise argparse.ArgumentTypeError('expected CARRIAGE=<name>, e.g. CARRIAGE=xc')
    seen: 'set[str]' = set()
    for name in parts:
        if name in seen:
            raise argparse.ArgumentTypeError(
                'duplicate carriage %r in CARRIAGE=%r' % (name, text)
            )
        seen.add(name)
    return ','.join(parts)


def _chip_name(text: str) -> str:
    clean = text.strip()
    if not clean or any(ch in clean for ch in '\r\n\x00'):
        raise argparse.ArgumentTypeError(
            'expected accelerometer section name, e.g. CHIP=adxl345, got %r' % text
        )
    return clean


def _speed(text: str) -> int:
    """One speed or speed increment in whole mm/s."""
    try:
        value = int(text)
    except ValueError:
        value = 0
    if value <= 0:
        raise argparse.ArgumentTypeError('expected one speed as a whole number of mm/s above 0, '
                                         'e.g. 40, got %r' % text)
    return value


def _tpfd(text: str) -> Range:
    """A TPFD range: SET_TMC_FIELD keeps only the register's bits of a larger value, so
    TPFD 16 would run as 0."""
    try:
        span = Range.parse(text)
    except ValueError:
        raise argparse.ArgumentTypeError('expected one value or a lo:hi range, e.g. 0:15, '
                                         'got %r' % text)
    if span.lo < tmc.TPFD_VALUES.lo or span.hi > tmc.TPFD_VALUES.hi:
        raise argparse.ArgumentTypeError('expected values from %d to %d, got %r'
                                         % (tmc.TPFD_VALUES.lo, tmc.TPFD_VALUES.hi, text))
    return span


def _max_hysteresis(text: str) -> int:
    try:
        value = int(text)
    except ValueError:
        raise argparse.ArgumentTypeError('expected a whole number, %d at most, got %r'
                                         % (tmc.HYST_CAP, text))
    if value > tmc.HYST_CAP:
        raise argparse.ArgumentTypeError('expected %d at most, the datasheet maximum'
                                         % tmc.HYST_CAP)
    return value


def _count(text: str) -> int:
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError('expected a whole number of at least 1')
    return value


def _positive(text: str) -> float:
    value = float(text)
    if not 0 < value < float('inf'):
        raise argparse.ArgumentTypeError('expected a finite value above zero')
    return value


def _trim(text: str) -> float:
    value = float(text)
    if not 0 <= value < 0.5:
        raise argparse.ArgumentTypeError('expected a fraction from 0 up to but excluding 0.5')
    return value


def _khz(text: str) -> float:
    value = float(text)
    if not 0 < value < float('inf'):
        raise argparse.ArgumentTypeError('expected a chopper frequency in kHz, e.g. 30')
    return value


def _weight(text: str) -> float:
    # a negative weight would reward the whine, a NaN one breaks the sort
    value = float(text)
    if not 0 <= value < float('inf'):
        raise argparse.ArgumentTypeError('expected a penalty of 0 or more, e.g. 0.25')
    return value


def add_hearing(parser: argparse.ArgumentParser, recorded: bool = False):
    """The same hearing options on every command that ranks registers. A command that
    reads a dataset (`recorded`) hears by default as the dataset's run did."""
    default = 'default: as the dataset was collected, else %s' if recorded else 'default %s'
    limit = '%g' % (tmc.AUDIBLE_LIMIT_HZ / 1000)
    parser.add_argument('--audible-khz', type=_khz, default=None,
                        help='estimated chopper frequency in kHz below which a combo counts as '
                             'audible (%s); the estimate runs above the real frequency, so raise '
                             'it if you still hear a whine' % (default % limit))
    parser.add_argument('--audible-weight', type=_weight, default=None,
                        help='score penalty for an audible combo (%s)' % (default % tmc.AUDIBLE_WEIGHT))
    parser.add_argument('--skip-audible', action=argparse.BooleanOptionalAction, default=None,
                        help='never try or recommend an audible combo, instead of just penalizing it '
                             '(%s)' % (default % 'off'))


_EXPLICIT_RAW: 'dict[int, weakref.ReferenceType[argparse.Namespace]]' = {}
_EXPLICIT_MOTOR: 'dict[int, weakref.ReferenceType[argparse.Namespace]]' = {}


def is_raw_explicit(args: argparse.Namespace) -> bool:
    if not getattr(args, 'raw', False):
        return False
    ref = _EXPLICIT_RAW.get(id(args))
    return getattr(args, 'command', None) != 'collect' or (ref is not None and ref() is args)


def is_motor_explicit(args: argparse.Namespace) -> bool:
    ref = _EXPLICIT_MOTOR.get(id(args))
    return ref is not None and ref() is args


def add_raw(parser: argparse.ArgumentParser, default: bool, help_text: 'str | None' = None):
    texts = {
        True: 'keep raw samples for analyze --recompute (default: on)',
        False: 'keep raw accelerometer samples from the scan (default: off)',
    }
    parser.add_argument('--raw', action=argparse.BooleanOptionalAction, default=default,
                        help=help_text or texts[default])


def add_ranges(parser: argparse.ArgumentParser):
    """The register ranges and the hysteresis cap on every command that searches registers,
    their defaults tmc.SEARCH_SPACE."""
    space = tmc.SEARCH_SPACE
    for name, register in (('tbl', 'blank time'), ('toff', 'slow decay'),
                           ('hstrt', 'hysteresis start'), ('hend', 'hysteresis end')):
        parser.add_argument('--' + name, type=Range.parse, default=getattr(space, name),
                            help='%s range, default %s' % (register, getattr(space, name).text()))
    parser.add_argument('--max-hysteresis', type=_max_hysteresis, default=space.max_hysteresis,
                        help='the highest effective hysteresis, (HSTRT+1)+(HEND-3), to try, '
                             'default %d; %d is the datasheet maximum'
                        % (space.max_hysteresis, tmc.HYST_CAP))


class _BooleanFlags(frozenset):
    """All boolean option strings, plus per-subcommand lookup so SAVE=0 on `save` fails."""
    by_command: 'dict[str, frozenset[str]]'


def _gcode_args(argv: 'list[str]', boolean_flags: 'frozenset[str]') -> 'list[str]':
    """Translate Klipper-style KEY=VALUE params (as passed by RUN_SHELL_COMMAND) into CLI flags."""
    by_command = getattr(boolean_flags, 'by_command', None)
    active = (by_command[argv[0]] if argv and by_command and argv[0] in by_command
              else boolean_flags)
    out = []
    for arg in argv:
        match = re.fullmatch(r'([A-Za-z][A-Za-z0-9_]*)=(.*)', arg)
        if match is None:
            out.append(arg)
            continue
        flag = '--' + match.group(1).lower().replace('_', '-')
        if flag in active:
            value = match.group(2).lower()
            if value in TRUE_VALUES:
                out.append(flag)
            elif value in ('0', 'false', 'no', 'off', 'n', ''):
                # NO_RAW=0 opts a speed scan in, SKIP_AUDIBLE=0 overrides a dataset.
                if flag == '--no-raw':
                    out.append('--raw')
                elif '--no-' + flag[2:] in active:
                    out.append('--no-' + flag[2:])
            else:
                # silently treating e.g. DRY_RUN=2 as "off" would move the printer; the
                # action first: the display shows its first characters (failure_display)
                raise SystemExit('fix %s=: expected 1 or 0, got %r'
                                 % (match.group(1), match.group(2)))
        elif match.group(2).startswith('-'):
            out.append('%s=%s' % (flag, match.group(2)))
        else:
            out.extend((flag, match.group(2)))
    return out


def boolean_flags(parser: argparse.ArgumentParser) -> 'frozenset[str]':
    """All on/off option strings across subcommands, so KEY=1 macro params map to flags."""
    flags = set()
    by_command = {}
    subactions = [action for action in parser._actions
                  if isinstance(action, argparse._SubParsersAction)]
    for name, subparser in subactions[0].choices.items():
        own = set()
        for action in subparser._actions:
            if isinstance(action, (argparse._StoreTrueAction, argparse.BooleanOptionalAction)):
                own.update(action.option_strings)
        by_command[name] = frozenset(own)
        flags.update(own)
    result = _BooleanFlags(flags)
    result.by_command = by_command
    return result


def macro_name(command: str) -> str:
    """The macro of a CLI command: find-speed is CHOPPER_FIND_SPEED."""
    return 'CHOPPER_' + command.upper().replace('-', '_')


def macro_key(option: str) -> str:
    """The macro parameter of a CLI option: --measure-time is MEASURE_TIME."""
    return option[2:].replace('-', '_').upper()


def macro_reason(message: str, command: str) -> str:
    """argparse's error in the words of the macro: its parameter KEY=, not the CLI option,
    and the action first, which the display shows (failure_display)."""
    if message == 'the following arguments are required: --speed':
        return 'set SPEED= for ' + macro_name(command)
    option = re.fullmatch(r'argument (--[\w-]+)[^:]*: (.*)', message, re.S)
    if option:
        key = macro_key(option.group(1))
        detail = option.group(2)
        if detail.startswith('invalid parse value:'):
            example = '60:80' if key == 'SPEED' else '1:3'
            detail = 'use a number or a range such as %s=%s' % (key, example)
        return 'fix %s=: %s' % (key, detail)
    extra = re.fullmatch(r'unrecognized arguments: (.*)', message, re.S)
    if not extra:
        return message
    params = []
    for word in extra.group(1).split(' '):
        if word.startswith('--'):
            params.append(macro_key(word) + '=')
        elif params and params[-1].endswith('='):
            params[-1] += word
        else:
            params.append(word)
    return 'drop %s: %s has no such parameter%s' % (' '.join(params), macro_name(command),
                                                    's' if len(params) > 1 else '')


def command_line(command: str, args=None, **changes) -> str:
    """The console line of a run of `command`: the parameters of `args` that differ from
    their defaults, with `changes` (by dest) applied, so it can be pasted as is."""
    values = dict(vars(args) if args else {}, **changes)
    has_carriage = bool(values.get('carriage'))
    subparsers = next(action for action in build_parser()._actions
                      if isinstance(action, argparse._SubParsersAction))
    params = []
    for action in subparsers.choices[command]._actions:
        value = values.get(action.dest, action.default)
        # a macro runs without a terminal and never asks to proceed
        if not action.option_strings or action.dest == 'yes' or value == action.default:
            continue
        if has_carriage and action.dest == 'axis':
            continue
        if action.dest == 'raw':
            params.append('NO_RAW=%d' % (not value))
            continue
        if isinstance(value, bool):
            value = int(value)
        elif isinstance(value, Range):
            value = value.text()
        elif isinstance(value, tmc.Chopper):
            value = ','.join(str(field) for field in (value.tbl, value.toff, value.hstrt, value.hend))
        elif action.dest == 'axis':
            value = ''.join(parameters.motor_label(axis) for axis in value)
        elif isinstance(value, str) and any(ch.isspace() for ch in value):
            value = '"%s"' % value.replace('"', "'")
        params.append('%s=%s' % (macro_key(action.option_strings[0]),
                                 '%g' % value if isinstance(value, float) else value))
    return ' '.join([macro_name(command)] + params)


def install_sigterm_handler():
    """gcode_shell_command timeouts and service restarts send SIGTERM: turn it into
    SystemExit so the finally blocks restore registers, spreadCycle and homing."""
    def _handle_sigterm(signum, frame):
        jobs.mark_stopped()
        sys.exit(143)

    try:
        signal.signal(signal.SIGTERM, _handle_sigterm)
    except ValueError:
        pass


class BadParameter(SystemExit):
    """argparse's refusal of the command line: its exit status 2, and the reason."""

    def __init__(self, reason: str):
        super().__init__(2)
        self.reason = reason


class Parser(argparse.ArgumentParser):
    """argparse's parser, its subcommands' too. An error raises BadParameter, so main can
    announce it like any other refusal."""

    def parse_args(self, args=None, namespace=None):
        seq = list(sys.argv[1:] if args is None else args)
        parsed = super().parse_args(seq, namespace)
        key = id(parsed)
        if getattr(parsed, 'raw', False) and '--raw' in seq:
            _EXPLICIT_RAW[key] = weakref.ref(
                parsed, lambda _ref, k=key: _EXPLICIT_RAW.pop(k, None))
        if any(tok in ('--motor', '--axis') or tok.startswith(('--motor=', '--axis='))
               for tok in seq):
            _EXPLICIT_MOTOR[key] = weakref.ref(
                parsed, lambda _ref, k=key: _EXPLICIT_MOTOR.pop(k, None))
        return parsed

    def error(self, message: str):
        try:
            super().error(message)          # the usage and the error on stderr, as argparse prints them
        except SystemExit:
            raise BadParameter(message) from None


def build_parser() -> argparse.ArgumentParser:
    parser = Parser(prog='chopper-autotune',
                    description='Measurement-driven tuning of TMC chopper registers for Klipper')
    sub = parser.add_subparsers(dest='command', required=True)

    u = sub.add_parser('tune', help='the whole pipeline in one command: resonance speed + descent per motor')
    add_motor(u, True, 'motor a/b/ab (a=stepper_x, b=stepper_y); default ab: both motors, '
                       'the second seeded with the first winner (x/y/xy also accepted)')
    u.add_argument('--carriage', type=_carriage_list, default=None,
                   help='generic_cartesian X/Y carriage(s), e.g. xc or xc,ylc (at most one per axis)')
    u.add_argument('--chip', type=_chip_name, default=None,
                   help='generic_cartesian accelerometer section mounted on the selected carriage(s), '
                        'required on multi-carriage axes')
    u.add_argument('--speed', type=_speed, default=None,
                   help='skip the resonance scan and tune at this speed (mm/s); needs --motor a or b')
    u.add_argument('--save', action='store_true',
                   help='save and restart Klipper only with a clear gain, lower vibration in both '
                        'directions in every final round and no other peaks to check')
    u.add_argument('--allow-autotune', action='store_true',
                   help='measure a motor managed by klipper_tmc_autotune without saving '
                        '(for inspection only)')
    u.add_argument('--iterations', type=int, default=1)
    add_ranges(u)
    u.add_argument('--tpfd', type=_tpfd, default=tmc.SEARCH_SPACE.tpfd,
                   help='TPFD range (TMC2240/5160 only), default %s' % tmc.SEARCH_SPACE.tpfd.text())
    add_hearing(u)
    u.add_argument('--accel', type=_positive, default=None,
                   help='acceleration of the speed scan and the register search, '
                        'default printer max_accel / 10 (can be higher on a two-motor axis, '
                        'see docs/AWD.md)')
    add_raw(u, default=False,
            help_text='keep raw accelerometer samples on both stages for analyze --recompute '
                      '(default: off; NO_RAW=0 enables)')
    u.add_argument('--csv', action='store_true')
    u.add_argument('--socket', default=None)
    u.add_argument('--url', default='http://127.0.0.1:7125')
    u.add_argument('--dry-run', action='store_true')

    c = sub.add_parser('collect', help='run measurements on the printer, write a dataset')
    c.add_argument('--socket', default=None,
                   help='klippy unix socket path, default: auto-detect (printer_data/comms, /tmp/klippy_uds)')
    c.add_argument('--url', default='http://127.0.0.1:7125')
    c.add_argument('--csv', action='store_true',
                   help='fallback capture via ACCELEROMETER_MEASURE and its CSV instead of streaming')
    add_motor(c, False, 'motor a or b, one per run (a=stepper_x, b=stepper_y); x/y also accepted')
    c.add_argument('--carriage', type=_carriage_one, default=None,
                   help='generic_cartesian X/Y carriage, one per run, e.g. xc')
    c.add_argument('--chip', type=_chip_name, default=None,
                   help='generic_cartesian accelerometer section mounted on CARRIAGE=')
    c.add_argument('--speed', type=Range.parse, required=True,
                   help='speed or range in mm/s, e.g. 55 or 40:70 (resonance speed of the axis)')
    add_ranges(c)
    c.add_argument('--tpfd', type=_tpfd, default=None,
                   help='TPFD range (TMC2240/5160 only), default: TPFD stays as it is')
    c.add_argument('--search', choices=('grid', 'descent'), default='grid',
                   help='grid tests every eligible combination, descent searches from several starting points')
    add_hearing(c)
    c.add_argument('--seed-from', default=None,
                   help='start the descent from the best config of a previous dataset '
                        '(fast second axis: every candidate is still measured on this one)')
    c.add_argument('--iterations', type=int, default=1, help='repeats per combination, default 1')
    c.add_argument('--validate', type=int, default=3,
                   help='re-measure top N candidates with extra runs before recommending (0 = off)')
    c.add_argument('--measure-time', type=_positive, default=1.25, help='cruise time per move in seconds')
    c.add_argument('--accel', type=_positive, default=None, help='acceleration, default printer max_accel / 10 (can be higher on a two-motor axis, see docs/AWD.md)')
    c.add_argument('--trim', type=_trim, default=None,
                   help='guard fraction of the cruise window (stream, default 0.1); '
                        'with --csv: fraction of the whole capture (default 0.25)')
    c.add_argument('--dataset', default=None, help='dataset directory; pass an existing one to resume')
    add_raw(c, default=True)
    c.add_argument('--dry-run', action='store_true', help='print the plan and ETA, do not move anything')
    c.add_argument('-y', '--yes', action='store_true', help='skip the confirmation prompt')

    f = sub.add_parser('find-speed', help='sweep speeds on Klipper\'s stock registers to find the '
                                          'resonance speed to tune at')
    f.add_argument('--socket', default=None,
                   help='klippy unix socket path, default: auto-detect')
    f.add_argument('--url', default='http://127.0.0.1:7125')
    f.add_argument('--csv', action='store_true',
                   help='fallback capture via ACCELEROMETER_MEASURE and its CSV instead of streaming')
    add_motor(f, False, 'motor a or b, one per run (a=stepper_x, b=stepper_y); x/y also accepted')
    f.add_argument('--carriage', type=_carriage_one, default=None,
                   help='generic_cartesian X/Y carriage, one per run, e.g. xc')
    f.add_argument('--chip', type=_chip_name, default=None,
                   help='generic_cartesian accelerometer section mounted on CARRIAGE=')
    f.add_argument('--min-speed', type=int, default=20)
    f.add_argument('--max-speed', type=int, default=120)
    f.add_argument('--step', type=int, default=2, help='speed increment in mm/s, default 2')
    f.add_argument('--iterations', type=int, default=1)
    f.add_argument('--measure-time', type=_positive, default=1.0,
                   help='target cruise time per move; shrinks at high speeds to fit the axis')
    f.add_argument('--accel', type=_positive, default=None, help='acceleration, default printer max_accel / 10 (can be higher on a two-motor axis, see docs/AWD.md)')
    f.add_argument('--trim', type=_trim, default=None)
    f.add_argument('--dataset', default=None, help='dataset directory; pass an existing one to resume')
    add_raw(f, default=False)
    f.add_argument('--dry-run', action='store_true')
    f.add_argument('-y', '--yes', action='store_true')

    mp = sub.add_parser('map', help='resonance map: vibration vs speed on the current registers '
                                    '(which speeds ring vs stay quiet)')
    mp.add_argument('--socket', default=None, help='klippy unix socket path, default: auto-detect')
    mp.add_argument('--csv', action='store_true',
                    help='fallback capture via ACCELEROMETER_MEASURE and its CSV instead of streaming')
    add_motor(mp, False, 'motor a or b, one per run (a=stepper_x, b=stepper_y); x/y also accepted')
    mp.add_argument('--min-speed', type=int, default=20)
    mp.add_argument('--max-speed', type=int, default=250)
    mp.add_argument('--step', type=int, default=10, help='speed increment in mm/s, default 10')
    mp.add_argument('--print-speed', type=_speed, default=None,
                    help='straight X or Y move in mm/s. Compare the nearest sampled speed on this motor')
    mp.add_argument('--iterations', type=int, default=1)
    mp.add_argument('--measure-time', type=_positive, default=1.0,
                    help='target cruise time per move; shrinks at high speeds to fit the axis')
    mp.add_argument('--accel', type=_positive, default=None,
                    help='acceleration, default printer max_accel / 4 (reaches print speeds)')
    mp.add_argument('--trim', type=_trim, default=None)
    mp.add_argument('--dataset', default=None, help='dataset directory; pass an existing one to resume')
    add_raw(mp, default=False)
    mp.add_argument('--dry-run', action='store_true')
    mp.add_argument('-y', '--yes', action='store_true')

    b = sub.add_parser('belts', help='compare repeatable belt pluck frequencies on CoreXY/H-bot')
    b.add_argument('--min-freq', type=float, default=30.0, help='sweep start in Hz, default 30')
    b.add_argument('--max-freq', type=float, default=200.0, help='sweep end in Hz, default 200')
    b.add_argument('--hz-per-sec', type=float, default=2.0,
                   help='sweep rate in Hz/s, default 2 (Klipper maximum)')
    b.add_argument('--tolerance', type=float, default=5.0,
                   help='frequency gap as a percentage of the mean, default 5')
    b.add_argument('--show', type=str.lower, choices=('a', 'b'), default=None,
                   help='skip the measurement and just jog belt A or B so you can see it '
                        '(for re-checking which belt while you tighten)')
    b.add_argument('--sweep', action='store_true',
                   help='the diagonal swept-sine response comparison instead of the pluck '
                        'test — a structural-change diagnostic, NOT a tension gauge')
    b.add_argument('--span', type=float, default=None,
                   help='pluck: span length in cm for conditional tension estimates')
    b.add_argument('--mu', type=float, default=7.7,
                   help='pluck: belt linear density in g/m, default 7.7 (GT2 6 mm)')
    b.add_argument('--plucks', type=int, default=6,
                   help='pluck: capture windows per belt, default 6 (stops after 2 agree)')
    b.add_argument('--socket', default=None)
    b.add_argument('--dry-run', action='store_true')
    b.add_argument('-y', '--yes', action='store_true')

    d = sub.add_parser('demo', help='play the driver defaults against the tuned registers so you can hear the gain')
    add_motor(d, True, 'motor a/b/ab (a=stepper_x, b=stepper_y); default ab = both; x/y/xy also accepted')
    d.add_argument('--carriage', type=_carriage_list, default=None,
                   help='generic_cartesian X/Y carriage(s), e.g. xc or xc,ylc (at most one per axis)')
    d.add_argument('--chip', type=_chip_name, default=None,
                   help='generic_cartesian accelerometer section mounted on the selected carriage(s)')
    d.add_argument('--speed', type=_speed, default=None,
                   help='play at this speed (mm/s); needs --motor a or b, since each motor has its '
                        'own resonance speed; default: each motor at the speed of its last tune')
    d.add_argument('--default', type=_chopper, default=None,
                   help='the "before" config as tbl,toff,hstrt,hend (default: the driver\'s Klipper stock registers)')
    d.add_argument('--report', action='store_true',
                   help='measured numbers (defaults vs tuned, Nx quieter) instead of the audible showcase')
    d.add_argument('--iterations', type=_count, default=4,
                   help='--report: rounds, default 4. Each round measures the defaults and the '
                        'tuned registers. Use an even count. If the vibration rises during the '
                        'run, an odd count makes the tuned registers look worse than they are '
                        '(see docs/COMMANDS.md, CHOPPER_DEMO)')
    d.add_argument('--rounds', type=_count, default=4,
                   help='showcase: rounds, default 4; each round plays the defaults and the '
                        'tuned registers. Use an even count. With an odd count, vibration that '
                        'rises during the run makes the tuned registers look worse than they '
                        'are (see docs/COMMANDS.md, CHOPPER_DEMO)')
    d.add_argument('--repeats', type=_count, default=4, help='showcase: moves per config per round, default 4')
    d.add_argument('--measure-time', type=_positive, default=1.0,
                   help='target cruise time per move in seconds, default 1.0; shrinks at high '
                        'speeds to fit the axis. Used with --motor a or b, or with --report. In the '
                        'show of both motors on a two-motor axis, a longer --measure-time can also '
                        'raise the default acceleration (see docs/AWD.md)')
    d.add_argument('--accel', type=_positive, default=None,
                   help='acceleration, default printer max_accel / 10 (can be higher on a '
                        'two-motor axis, see docs/AWD.md)')
    d.add_argument('--trim', type=_trim, default=None)
    d.add_argument('--socket', default=None)
    d.add_argument('--dry-run', action='store_true')

    v = sub.add_parser('verify', allow_abbrev=False,
                       help='preview or run a comparison of an unsaved Tune result at several speeds')
    add_motor(v, False, 'one motor, a or b', optional=True)
    v.add_argument('--carriage', type=_carriage_one, default=None,
                   help='generic_cartesian X/Y carriage, e.g. xc')
    v.add_argument('--chip', type=_chip_name, default=None,
                   help='generic_cartesian accelerometer section mounted on CARRIAGE=')
    v.add_argument('--speeds', help='additional motor speeds in whole mm/s, e.g. 25,50')
    v.add_argument('--review', help='run the exact plan shown by the preview, once')
    v.add_argument('--socket')
    v.add_argument('--url', default='http://127.0.0.1:7125')
    v.add_argument('--dry-run', action='store_true', help='show the plan without a confirmation code')

    repeat = sub.add_parser('repeatability',
                            help='check the spread of repeated measurements with unchanged registers')
    add_motor(repeat, False, 'one motor, a or b, required', optional=True)
    repeat.add_argument('--speed', type=_speed, required=True, help='one motor speed in whole mm/s')
    repeat.add_argument('--review', help='run the exact plan shown by the preview, once')
    repeat.add_argument('--socket')
    repeat.add_argument('--dry-run', action='store_true', help='show the plan without a confirmation code')

    s = sub.add_parser('simulate', help='replay the descent strategy against a recorded grid dataset')
    s.add_argument('dataset')
    add_hearing(s, recorded=True)

    t = sub.add_parser('status', help='printer readiness and progress of the most recent (or given) dataset')
    t.add_argument('dataset', nargs='?', default=None)
    t.add_argument('--dataset', dest='dataset_opt', default=None,
                   help='same as the positional argument, for DATASET= macro params')
    t.add_argument('--url', default='http://127.0.0.1:7125')

    cl = sub.add_parser('clean', help='preview or delete old raw sample archives in datasets/')
    cl.add_argument('--review', metavar='CODE', default=None,
                    help='confirm deleting the exact raw sample files shown by the preview')
    cl.add_argument('--dry-run', action='store_true',
                    help='preview reclaimable raw sample archives without storing a code')

    m = sub.add_parser('compare', help='agreement between two datasets: winners, rank correlation, top overlap')
    m.add_argument('dataset_a')
    m.add_argument('dataset_b')
    m.add_argument('--top', type=_count, default=10)
    add_hearing(m, recorded=True)

    a = sub.add_parser('analyze', help='rank configurations from a dataset, report, optionally apply')
    a.add_argument('dataset', nargs='?', default=None,
                   help='dataset directory, default: the latest collected one')
    a.add_argument('--dataset', dest='dataset_opt', default=None,
                   help='same as the positional argument, for DATASET= macro params')
    add_motor(a, False, 'motor a or b: take the newest run of this motor, not the newest run of '
                        'any motor; x/y also accepted', optional=True)
    a.add_argument('--carriage', type=_carriage_one, default=None,
                   help='generic_cartesian X/Y carriage: take the newest run of this carriage')
    a.add_argument('--top', type=_count, default=15, help='rows in the console table')
    add_hearing(a, recorded=True)
    a.add_argument('--trim', type=_trim, help='recompute with a new trim fraction on each side')
    a.add_argument('--recompute', action='store_true', help='recompute metrics from raw csv')
    a.add_argument('--html', default=None, help='report path, default <dataset>/report.html')
    a.add_argument('--no-html', action='store_true')
    a.add_argument('--apply', action='store_true',
                   help='set the winner live via SET_TMC_FIELD until Klipper restarts. On an '
                        'unmanaged motor, tune, collect, find-speed and demo stop before motion '
                        'if the registers differ from the loaded settings')
    a.add_argument('--save', action='store_true',
                   help='write the best config of this dataset only into the Klipper config and '
                        'restart Klipper. Use save --motor to write the latest run of selected motors')
    a.add_argument('--url', default='http://127.0.0.1:7125')

    sv = sub.add_parser('save', help='preview registers or save the selected motors')
    sv.add_argument('--motor', type=_save_motors,
                    help='write a, b, e (extruder) or several, e.g. ab or abe. '
                         'Omit to preview all three. Required with --review')
    sv.add_argument('--carriage', type=_carriage_list, default=None,
                    help='generic_cartesian X/Y carriage(s) to save manually with --review')
    sv.add_argument('--review', help='confirm the reviewed result. Use the new code if Verify '
                                     'found higher vibration')
    add_hearing(sv, recorded=True)
    sv.add_argument('--url', default='http://127.0.0.1:7125')
    sv.add_argument('--dry-run', action='store_true',
                    help='print what would be saved, write nothing and do not restart Klipper')

    rs = sub.add_parser('restore', help="roll back the tool's config changes")
    rs.add_argument('--defaults', action='store_true',
                    help='write each driver\'s stock (Klipper default) chopper registers into every '
                         'tuned TMC section; run_current stays as saved')
    rs.add_argument('--motor', type=_save_motors, default=None,
                    help='with --defaults: the motors to reset, a, b, e (the extruder) or several, '
                         'e.g. ab; default all three. On an axis with two or more motors, a or b '
                         'resets every driver of the axis')
    rs.add_argument('--carriage', type=_carriage_list, default=None,
                    help='with --defaults on generic_cartesian: X/Y carriage(s) to reset, '
                         'e.g. xc or xc,ylc')
    rs.add_argument('--backup', action='store_true',
                    help='undo the last recorded changes to driver_* and run_current. If the '
                         'record is missing, preview whole-file recovery without writing')
    rs.add_argument('--whole-files', metavar='CODE',
                    help='with --backup and no record, use the code from the preview to replace '
                         'entire files. This discards later edits, including SAVE_CONFIG')
    rs.add_argument('--current', action='store_true',
                    help='preview undoing the latest run_current save in the open series while '
                         'keeping later driver_* registers')
    rs.add_argument('--all', action='store_true',
                    help='preview undoing the recorded series of saves, including run currents')
    rs.add_argument('--review', metavar='CODE',
                    help='with --all, --current or --backup, confirm the changes shown in the preview')
    rs.add_argument('--url', default='http://127.0.0.1:7125')

    cur = sub.add_parser('current', help='estimate run current per motor from free-air stress '
                                         '(belt speeds 100–200 mm/s, endstop referee)')
    add_motor(cur, True, 'motor a/b/ab (a=stepper_x, b=stepper_y); default ab')
    cur.add_argument('--margin', type=float, default=2.0,
                     help='recommended current = free-air skip threshold x this factor, '
                          'at least 1, default 2.0. Verify in prints')
    cur.add_argument('--per-motor', action='store_true',
                     help='keep the measured per-motor recommendations; by default coupled-XY '
                          'motors both get the max of the two (same part, drag drifts)')
    cur.add_argument('--min-current', type=float, default=0.3,
                     help='positive search floor in amps up to the lowest selected run_current, default 0.3')
    cur.add_argument('--resolution', type=float, default=0.05,
                     help='threshold resolution in amps, at least 0.001, default 0.05')
    cur.add_argument('--accel', type=_positive, default=None,
                     help='stress acceleration, default the printer\'s own: max_accel, on Kalico\'s '
                          'limited_* what the per-axis limits give the stroke')
    cur.add_argument('--save', action='store_true',
                     help='show the reviewed save command for run_current (no automatic write)')
    cur.add_argument('--socket', default=None)
    cur.add_argument('--url', default='http://127.0.0.1:7125')
    cur.add_argument('--dry-run', action='store_true')
    cur.add_argument('-y', '--yes', action='store_true')

    e = sub.add_parser('extruder', help='tune the extruder chopper (HEATS the hotend; '
                                        'filament stays loaded)')
    e.add_argument('--temp', type=float, default=200.0,
                   help='hotend temperature in C, default 200. Choose a temperature suitable '
                        'for the loaded filament and hotend')
    e.add_argument('--speed', type=float, default=None,
                   help='skip the resonance scan and descend at this filament speed (mm/s)')
    e.add_argument('--min-speed', type=int, default=1, help='scan start, filament mm/s')
    e.add_argument('--max-speed', type=int, default=12, help='scan end, filament mm/s')
    add_ranges(e)
    add_hearing(e)
    e.add_argument('--save', action='store_true',
                   help='write the winner into [tmcXXXX extruder] (backup first) and restart')
    e.add_argument('--save-last', action='store_true',
                   help='save the previously tuned winner without re-tuning, as save --motor e does')
    e.add_argument('--demo', action='store_true',
                   help='audible before/after: Klipper defaults and the saved registers in '
                        'turn, at --speed mm/s of filament, default 5 (heats the hotend)')
    e.add_argument('--allow-autotune', action='store_true',
                   help='measure an extruder managed by klipper_tmc_autotune without saving '
                        '(for inspection only)')
    e.add_argument('--socket', default=None)
    e.add_argument('--url', default='http://127.0.0.1:7125')
    e.add_argument('--dry-run', action='store_true')
    e.add_argument('-y', '--yes', action='store_true')

    env = sub.add_parser('envelope', help='motor torque ceiling: top speed and acceleration '
                                          'before skipped steps, at the configured run current')
    add_motor(env, True, 'motor a/b/ab (a=stepper_x, b=stepper_y); default ab')
    env.add_argument('--min-speed', type=_speed, default=150, help='speed ladder start in mm/s, default 150')
    env.add_argument('--max-speed', type=_speed, default=350, help='speed ladder end in mm/s, default 350')
    env.add_argument('--step', type=_speed, default=50, help='speed ladder increment in mm/s, default 50')
    env.add_argument('--accel-probe-speed', type=_speed, default=150,
                     help='fixed speed for the acceleration sweep in mm/s, default 150')
    env.add_argument('--accel', type=_positive, default=None,
                     help='speed-sweep acceleration and accel-ladder base, default the printer\'s '
                          'own: max_accel, on Kalico\'s limited_* what the per-axis limits give '
                          'the stroke')
    env.add_argument('--socket', default=None)
    env.add_argument('--dry-run', action='store_true')
    env.add_argument('-y', '--yes', action='store_true')
    for command in sub.choices.values():
        # APP=1 would pass for --apply here, while analyze.sh detaches on APPLY only
        command.allow_abbrev = False
    return parser


def _is_readonly_cli(args, argv=()) -> bool:
    """True when the command only reads data or prints a dry-run preview and must never
    send M118/M117 failure G-code or invalidate pending Save confirmations."""
    if args is not None:
        cmd = getattr(args, 'command', None)
        if getattr(args, 'dry_run', False):
            return True
        if cmd in ('status', 'compare', 'simulate'):
            return True
        if cmd == 'repeatability' and getattr(args, 'review', None) is None:
            return True
        return False
    cmd = argv[0] if argv else ''
    if cmd in ('status', 'compare', 'simulate', 'repeatability'):
        return True
    for token in argv[1:]:
        if token == '--dry-run':
            return True
        match = re.fullmatch(r'([A-Za-z][A-Za-z0-9_]*)=(.*)', token)
        if match and match.group(1).lower() == 'dry_run' and match.group(2).lower() in TRUE_VALUES:
            return True
    return False


def announce_failure(args, message: str):
    """Best-effort last words on the printer display: the tools run detached, so a
    failure that only lands in the log looks like 'nothing starts' at the machine
    (field: a missing accelerometer died silently). Never masks the real error.
    Not in a foreground run (run.sh --sync): RUN_SHELL_COMMAND holds Klipper's gcode
    queue until the tool exits, so the M117 would wait out the macro timeout, and the
    error reaches the console directly anyway."""
    if os.environ.get('CHOPPER_SYNC'):
        return
    if args is not None and _is_readonly_cli(args):
        return
    try:
        from .klippy import Klippy, find_socket
        from .collect import accepted_commands, console_safe, failure_display
        kl = Klippy(find_socket(getattr(args, 'socket', None))).connect()
        try:
            safe = message.replace('"', "'").replace('\n', ' ')
            # one by one, the console first: Klipper in shutdown still takes M118, not M117;
            # the display gets failure_display, the console the whole line. Only the
            # commands Klipper takes now: a refused M117 reprints the whole state message
            commands = accepted_commands(kl)
            for command, text in (('M118', console_safe(safe)), ('M117', failure_display(safe))):
                if commands is not None and command not in commands:
                    continue
                try:
                    kl.gcode('%s %s' % (command, text))
                except Exception:
                    pass
        finally:
            kl.close()
    except Exception:
        pass


def _safe_stderr(text: str):
    try:
        print(text, file=sys.stderr)
    except OSError:
        pass


def main(argv=None) -> int:
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(line_buffering=True)
    jobs.clear_stop()
    install_sigterm_handler()

    stage = os.environ.pop('CHOPPER_STAGE', None)
    parser = build_parser()
    argv = sys.argv[1:] if argv is None else argv
    try:
        args = parser.parse_args(_gcode_args(argv, boolean_flags(parser)))
    except SystemExit as failure:
        command = argv[0] if argv else parser.prog
        reason = macro_reason(failure.reason, command) if isinstance(failure, BadParameter) \
            else failure.code
        if isinstance(reason, str):
            if stage or os.environ.get('CHOPPER_SYNC') or _is_readonly_cli(None, argv):
                _safe_stderr(reason)
            else:
                announce_failure(None, '%s FAILED: %s' % (command, reason))
        raise
    if getattr(args, 'dataset_opt', None):
        args.dataset = args.dataset_opt

    try:
        parameters.check_launch(args)
        if getattr(args, 'raw', False) is not False and not args.dry_run:
            from .dataset import raw_storage
            raw_storage()
        with printer_lock(args):
            if stage:
                from .dataset import RESULTS_HOME
                # Moving the open file releases run.sh. A rejected launch never
                # replaces a live log or waits for the macro's G-code queue.
                if not os.path.samefile(stage, sys.stdout.fileno()):
                    raise SystemExit('Cannot confirm the launch log. Nothing started.')
                os.replace(stage, RESULTS_HOME / (args.command + '.log'))
                stage = None
            return dispatch(args)
    except SystemExit as failure:
        from .groups import GenericCartesianMotionBlocked
        if (not stage and isinstance(failure.code, str)
                and not isinstance(failure, GenericCartesianMotionBlocked)):
            announce_failure(args, '%s FAILED: %s' % (args.command, failure.code))
        raise
    except OSError as failure:
        from . import review, summary
        from .dataset import format_disk_write_error, is_disk_write_error
        if is_disk_write_error(failure):
            inv_warn = ''
            if (not _is_readonly_cli(args)
                    and args.command in ('tune', 'collect', 'current', 'extruder', 'save', 'restore')):
                inv_warn = review.try_invalidate()
                summary.invalidate_safely()
            reason = format_disk_write_error(
                failure, raw_hint=bool(getattr(args, 'raw', False)))
            if inv_warn:
                reason = '%s (%s)' % (reason, inv_warn)
            if not stage:
                announce_failure(args, '%s FAILED: %s' % (args.command, reason))
            raise SystemExit(reason) from None
        if not stage:
            announce_failure(args, '%s FAILED: %s' % (args.command, failure))
        raise
    except Exception as failure:
        if not stage:
            announce_failure(args, '%s FAILED: %s' % (args.command, failure))
        raise


def dispatch(args) -> int:
    if args.command == 'save':
        from .analyze import run_save_latest
        return run_save_latest(args)
    if args.command == 'restore':
        from .analyze import run_restore_config
        return run_restore_config(args)
    if args.command == 'current':
        from .current import run_current_tune
        return run_current_tune(args)
    if args.command == 'envelope':
        from .envelope import run_envelope
        return run_envelope(args)
    if args.command == 'extruder':
        from .extruder import run_extruder
        return run_extruder(args)
    if args.command == 'tune':
        from .tune import run_tune
        return run_tune(args)
    if args.command == 'collect':
        from .collect import run_collect
        return run_collect(args)
    if args.command == 'find-speed':
        from .find_speed import run_find_speed
        return run_find_speed(args)
    if args.command == 'map':
        from .resonance_map import run_resonance_map
        return run_resonance_map(args)
    if args.command == 'belts':
        from .belts import run_belts
        return run_belts(args)
    if args.command == 'demo':
        from .demo import run_demo
        return run_demo(args)
    if args.command == 'verify':
        from .verify import run_verify
        return run_verify(args)
    if args.command == 'repeatability':
        from .repeatability import run_repeatability
        return run_repeatability(args)
    if args.command == 'simulate':
        from .search import run_simulate
        return run_simulate(args)
    if args.command == 'compare':
        from .analyze import run_compare
        return run_compare(args)
    if args.command == 'status':
        from .analyze import run_status
        return run_status(args)
    if args.command == 'clean':
        from .clean import run_clean
        return run_clean(args)
    from .analyze import run_analyze
    return run_analyze(args)
