"""Checks that need only the request. Keep them independent of printer I/O and NumPy."""
from __future__ import annotations

import math
import re

from . import tmc


MIN_MEASURE_TIME = 0.4      # ranking is window-length invariant down to here (measured)
MIN_STEADY_SAMPLES = 32


def travel_for(speed: float, accel: float, measure_time: float) -> float:
    return speed * speed / accel + speed * measure_time


def motor_label(axis: str) -> str:
    """On all kinematics, A means stepper_x and B means stepper_y."""
    return {'x': 'A', 'y': 'B'}.get(axis.lower(), axis.upper())


def motors_text(motors: str) -> str:
    """'motor B', 'motors A and E', 'motors A, B and E'."""
    if len(motors) == 1:
        return 'motor ' + motors
    return 'motors %s and %s' % (', '.join(motors[:-1]), motors[-1])


def check_launch(args):
    """Reject mistakes before run.sh publishes a log or a new attempt cancels Save.
    Direct calls and stages inside Tune also check the values they actually use.
    """
    if getattr(args, 'url', None) is not None:
        from . import groups
        groups.reject_moonraker_url_secrets(args.url)
    if getattr(args, 'carriage', None):
        from .cli import is_motor_explicit
        if is_motor_explicit(args) or getattr(args, 'motor', None):
            raise SystemExit(
                'use either CARRIAGE= (generic_cartesian) or MOTOR= (classic A/B), not both'
            )
    if args.command == 'tune':
        check_tune(args)
    elif args.command == 'collect':
        check_collect(args)
    elif args.command == 'current':
        check_current(args)
    elif args.command == 'extruder':
        check_extruder_flags(args)
        if args.save_last:
            return
        extruder_speed(args)
        if args.demo:
            return
    elif args.command in ('find-speed', 'map'):
        check_scan(args)
    elif args.command == 'envelope':
        check_bounds(args)
    elif args.command == 'belts' and not args.show:
        check_belts(args)
    elif args.command == 'demo' and args.speed is not None and not args.dry_run:
        if getattr(args, 'carriage', None):
            carriages = args.carriage.split(',')
            if len(carriages) > 1:
                raise SystemExit(
                    'Choose one carriage (e.g. CARRIAGE=%s), or leave SPEED out. '
                    'Each carriage has its own resonance speed.'
                    % carriages[0]
                )
        elif args.axis == 'xy':
            # A dry run can still suggest a specific motor using its last measured speed.
            raise SystemExit('Add MOTOR=A or B, or leave SPEED out. Each motor has its own resonance speed. '
                             'Use DRY_RUN=1 to check the settings for both motors.')
    elif args.command == 'verify':
        check_verify(args)
    elif args.command == 'repeatability':
        check_repeatability(args)
    elif args.command == 'restore':
        check_restore(args)
    elif args.command == 'save':
        check_save(args.motor or getattr(args, 'carriage', None), args.review)
    elif args.command == 'clean':
        check_clean(args)

    if args.command in ('tune', 'collect', 'extruder'):
        space = tmc.Space.of(args)
        if next(space.eligible(None), None) is None:
            raise SystemExit('widen ranges or check MAX_HYSTERESIS. No driver can use %s.' % space.text())


def check_toff(toff):
    if toff == tmc.Range(0, 0):
        raise SystemExit('drop TOFF=0 to use the default range. Zero disables the driver.')


def check_iterations(iterations: int):
    # On a resume, negative iterations could cancel the extra validation moves.
    if iterations < 1:
        raise SystemExit('ITERATIONS must be at least 1')


def check_tune(args):
    check_iterations(args.iterations)
    check_toff(args.toff)
    if getattr(args, 'allow_autotune', False) and args.save:
        raise SystemExit('drop SAVE=1 or ALLOW_AUTOTUNE=1: results measured under '
                         'klipper_tmc_autotune cannot be saved')
    if getattr(args, 'carriage', None):
        carriages = args.carriage.split(',')
        if args.speed is not None and len(carriages) > 1:
            from .cli import command_line
            raise SystemExit(
                'choose one carriage when setting SPEED=: each carriage has its own resonance '
                'speed. For example: %s'
                % command_line('tune', args, carriage=carriages[0])
            )
    elif args.speed is not None and args.axis == 'xy':
        from .cli import command_line
        raise SystemExit('add MOTOR=A or B: each motor has its own resonance speed. For example: %s'
                         % command_line('tune', args, axis='x'))


def check_extruder_flags(args):
    if getattr(args, 'allow_autotune', False):
        if args.save or args.save_last:
            raise SystemExit('drop SAVE=1/SAVE_LAST=1 or ALLOW_AUTOTUNE=1: results measured under '
                             'klipper_tmc_autotune cannot be saved')
        if args.demo:
            raise SystemExit('drop ALLOW_AUTOTUNE=1: DEMO=1 already plays on an extruder managed '
                             'by klipper_tmc_autotune')


def check_collect(args):
    check_iterations(args.iterations)
    check_toff(args.toff)
    if args.validate < 0:
        raise SystemExit('VALIDATE must be 0 or more')
    if args.speed.lo <= 0:
        raise SystemExit('SPEED must be positive, got %s' % args.speed.lo)


def check_current(args):
    if not math.isfinite(args.margin) or args.margin < 1:
        raise SystemExit('Use MARGIN=1 or higher to cover the measured threshold. Nothing moved.')
    if not math.isfinite(args.resolution) or args.resolution < 0.001:
        raise SystemExit('Use RESOLUTION=0.001 or higher. Nothing moved.')
    if not math.isfinite(args.min_current) or args.min_current <= 0:
        raise SystemExit('Use a positive MIN_CURRENT in amps. Nothing moved.')


STROKE_ACCEL = 800         # mm/s² of filament
AMP_CAP = 3.0               # max half-stroke, mm of filament (a retraction-scale swing)
DEMO_SPEED = 5.0            # mm/s of filament without SPEED=: the reference rig's E resonance


def extruder_speed(args):
    if not args.demo:
        check_toff(args.toff)
    if not math.isfinite(args.temp) or args.temp <= 0:
        raise SystemExit('TEMP must be above zero and finite to heat the hotend.')
    speed = round(args.speed, 2) if args.speed is not None else None
    if speed is not None and (not math.isfinite(speed) or speed <= 0):
        raise SystemExit('SPEED must be positive in mm/s at two decimal places.')
    if args.min_speed <= 0 or args.min_speed > args.max_speed:
        raise SystemExit('Use 0 < MIN_SPEED <= MAX_SPEED in mm/s.')
    # Accelerating and braking consume v²/a millimetres of every stroke.
    if speed is None and args.demo:
        speed = DEMO_SPEED
    maximum = math.sqrt(STROKE_ACCEL * AMP_CAP)
    if (speed if speed is not None else args.max_speed) >= maximum:
        raise SystemExit('SPEED or MAX_SPEED must be below %.2f mm/s for a %g mm stroke.'
                         % (maximum, AMP_CAP))
    return speed


def check_scan(args):
    if min(args.min_speed, args.step, args.iterations) < 1:
        raise SystemExit('MIN_SPEED, STEP and ITERATIONS must be positive. Nothing moved.')
    check_bounds(args)


def check_bounds(args):
    if args.min_speed > args.max_speed:
        raise SystemExit('MIN_SPEED must not exceed MAX_SPEED. Nothing moved.')


def check_belts(args):
    if not math.isfinite(args.tolerance) or args.tolerance <= 0:
        raise SystemExit('TOLERANCE must be a positive percentage.')
    if args.sweep:
        if (not math.isfinite(args.min_freq) or not math.isfinite(args.max_freq)
                or args.min_freq <= 0 or args.min_freq >= args.max_freq):
            raise SystemExit('Use 0 < MIN_FREQ < MAX_FREQ in Hz for SWEEP=1.')
        if not math.isfinite(args.hz_per_sec) or args.hz_per_sec <= 0:
            raise SystemExit('HZ_PER_SEC must be positive for SWEEP=1.')
    else:
        if args.plucks < 2:
            raise SystemExit('PLUCKS must allow at least two attempts per belt.')
        if args.span is not None and (not math.isfinite(args.span) or args.span <= 0
                                      or not math.isfinite(args.mu) or args.mu <= 0):
            raise SystemExit('Use a positive SPAN in cm and MU in g/m.')


def check_verify(args):
    if not args.axis and not getattr(args, 'carriage', None):
        raise SystemExit('Choose one motor with MOTOR=A or MOTOR=B.')
    if args.speeds is not None and not re.fullmatch(r'[1-9][0-9]{0,3}(,[1-9][0-9]{0,3})*', args.speeds):
        raise SystemExit('Use whole motor speeds in mm/s, for example SPEEDS=25,50')


def check_repeatability(args):
    if args.axis not in ('x', 'y'):
        raise SystemExit('Choose one motor with MOTOR=A or MOTOR=B.')
    if not 1 <= args.speed <= 9999:
        raise SystemExit('Use one whole motor SPEED from 1 to 9999 mm/s within the printer limits.')


def check_restore(args):
    undo_all = getattr(args, 'all', False)
    undo_current = getattr(args, 'current', False)
    token = getattr(args, 'review', None)
    carriage = getattr(args, 'carriage', None)
    if sum((args.defaults, args.backup, undo_all, undo_current)) != 1:
        raise SystemExit('pick one: DEFAULTS=1 (stock chopper registers), BACKUP=1 (last save), '
                         'CURRENT=1 (latest run_current save) or ALL=1 (preview the series)')
    if token is not None and not (undo_all or undo_current or args.backup):
        raise SystemExit('REVIEW requires ALL=1, CURRENT=1 or BACKUP=1')
    if undo_all and (args.motor or carriage):
        flag = 'CARRIAGE' if carriage else 'MOTOR'
        raise SystemExit('leave %s out: ALL=1 covers every motor in the series' % flag)
    if undo_current and (args.motor or carriage):
        flag = 'CARRIAGE' if carriage else 'MOTOR'
        raise SystemExit('leave %s out: CURRENT=1 restores every motor from the latest '
                         'run_current save' % flag)
    if args.backup and carriage:
        raise SystemExit('leave CARRIAGE out: BACKUP=1 puts back the whole last save. '
                         'To reset only CARRIAGE=%s to Klipper\'s default registers: '
                         'CHOPPER_RESTORE DEFAULTS=1 CARRIAGE=%s' % (carriage, carriage))
    if carriage and args.motor:
        raise SystemExit(
            'use either CARRIAGE= (generic_cartesian X/Y) or MOTOR= (classic A/B/E, or E on '
            'generic_cartesian), not both'
        )
    if args.backup and args.motor:
        raise SystemExit('leave MOTOR out: BACKUP=1 puts back the whole last save, every motor '
                         'in it. To set only %s to Klipper\'s default registers: CHOPPER_RESTORE '
                         'DEFAULTS=1 MOTOR=%s' % (motors_text(args.motor), args.motor))
    if args.whole_files is not None:
        if not args.backup:
            raise SystemExit('WHOLE_FILES requires BACKUP=1')
        if token is not None:
            raise SystemExit('Use only one confirmation code, REVIEW or WHOLE_FILES.')


def check_save(motors, token):
    if token is not None and not motors:
        raise SystemExit('Copy the complete CHOPPER_SAVE command with MOTOR and REVIEW.')


def check_clean(args):
    token = getattr(args, 'review', None)
    if getattr(args, 'dry_run', False) and token is not None:
        raise SystemExit('drop DRY_RUN=1 or REVIEW=: DRY_RUN=1 previews without deleting files')
    if token is not None and not token.strip():
        raise SystemExit('Copy the complete CHOPPER_CLEAN REVIEW=... command from the preview.')
