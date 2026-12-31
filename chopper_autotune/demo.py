"""Demo: measure the driver defaults against the tuned registers, side by side.

Plays the two sets in rounds, the same moves at the same speed on each, then reports how
much less the tuned one vibrates (measured at the toolhead, not perceived loudness — see
the README caveat). Each round plays one set, then the other, and every other round the
tuned set goes first (round_order): over an even number of rounds each set plays first in
half of them, so a drift of the vibration that grows at a steady rate (heat) adds the same
to both.
"""
from __future__ import annotations

import math
import statistics
from dataclasses import replace
from datetime import datetime

from . import __version__, tmc
from .collect import (MOVE_MARGIN, DriverTooHot, Hardware, PrinterBusy, RunStopped, Screen,
                      ThermalGuard, _SigtermHold, _dataset_slug, capture_stream,
                      chopper_before_motion, coupled_xy, current_registers, default_dataset_root,
                      detect_generic_hardware, detect_hardware, enter_spreadcycle,
                      fit_measure_time, home_xy, lcd_short, measure_baseline, motion_started,
                      motor_label, now, rail_of, rail_twins, refuse_after_shutdown,
                      refuse_blind_z_hop, refuse_if_printing, refuse_multi_motor, refused,
                      release_gantry, release_gantry_if_idle, report_motor_settings,
                      restore_drivers, round_order, run_measurement, run_restore, set_rail_fields,
                      tell_next, travel_for, untouched_autotune)
from .current import (accel_along, axis_limits, check_xy_path, free_strokes, live_limits,
                      motion_restores, velocity_caps)
from .dataset import Dataset, format_disk_write_error, is_disk_write_error, valid_move
from .klippy import Klippy, KlippyError, find_socket
from .metrics import vibration_score
from .rail import RailMove, motion_for, rails_first, refuse_cut, refuse_rail_run

BAR_WIDTH = 40


def bar(value: float, scale: float) -> str:
    return '#' * max(1, round(BAR_WIDTH * value / scale))


def _factor(default: float, tuned: float) -> float:
    return max(default, tuned) / min(default, tuned)


def gain(default: float, tuned: float, short: bool = False) -> str:
    """How many times less the tuned registers vibrate than the defaults, '1.04x less
    vibration', or more where they vibrate more, '1.02x more vibration'. Two decimals: one
    would print a gain under 5% as 1.0x, as if tuning gave nothing. short: for the display,
    '1.04x less vib', three significant digits, so that 'A 12.4x less vib' fits its 16
    characters."""
    factor = _factor(default, tuned)
    if round(factor, 2) == 1:
        return 'same vib' if short else 'same vibration at this precision'
    return '%sx %s %s' % ('%#.3g' % factor if short else '%.2f' % factor,
                          'more' if tuned > default else 'less', 'vib' if short else 'vibration')


def round_result(played: str, default: float, tuned: float) -> str:
    """A round's mean vibration on each set and the gain: 'motor A, defaults 1040 -> tuned
    1000: 1.04x less vibration'."""
    return '%s, defaults %.0f -> tuned %.0f: %s' % (played, default, tuned, gain(default, tuned))


def _missing(samples, expected):
    """A missing return stroke changes the weight of each direction. Even equal
    counts can hide losses in opposite directions, so require every planned move."""
    for name, values in samples.items():
        valid = sum(math.isfinite(value) and value > 0 for value in values)
        if not valid or valid != expected:
            return '%s has %d/%d valid measurements' % (name, valid, expected)


def _overall(samples, expected, state_key=None, tuned=None, *, label: 'str | None' = None):
    missing = _missing(samples, expected)
    if missing:
        # A joint show cannot replace either motor's individual result.
        if state_key is not None:
            write_state(state_key, tuned, None)
        prefix = (
            '%s: ' % label if label
            else ('motor %s: ' % motor_label(state_key) if state_key else '')
        )
        raise RunStopped('%sincomplete demo: %s. Check the capture and repeat the demo '
                         'for a comparison' % (prefix, missing))
    return statistics.mean(samples['default']), statistics.mean(samples['tuned'])


def _show_round(screen, samples, repeats, motor=''):
    missing = _missing(samples, 2 * repeats)
    if missing:
        summary, short = 'incomplete round: ' + missing, 'incomplete round'
    else:
        d, t = statistics.mean(samples['default']), statistics.mean(samples['tuned'])
        summary = round_result('motor ' + motor if motor else 'both motors', d, t)
        short = (
            lcd_short(motor, gain(d, t, short=True))
            if motor else gain(d, t, short=True)
        )
    screen.update(summary, force=True, short=short)
    print('   => %s' % summary)


def run_demo(args) -> int:
    from argparse import Namespace
    from . import groups
    blocked_kinematics = False
    is_generic = False
    generic_mutated = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        settings = kl.settings()
        groups.refuse_classic_generic_flags(settings, args)
        if groups.is_generic_cartesian(settings):
            is_generic = True
            plan_ctx = groups.resolve_generic_cartesian_targets(
                kl, settings, args, command='demo', allow_multiple=True
            )
            refuse_rail_run(kl, False, args.dry_run)
            if not args.dry_run:
                refuse_if_printing(kl)
                refuse_set_live(
                    kl,
                    [
                        detect_generic_hardware(
                            kl, settings, replace(plan_ctx, targets=(t,)), t, accel=False
                        )
                        for t in plan_ctx.targets
                    ],
                )
            if args.speed is not None and len(plan_ctx.targets) > 1:
                from .cli import command_line
                first_c = plan_ctx.targets[0].carriage
                raise groups.GenericCartesianMotionBlocked(
                    'choose one carriage (e.g. CARRIAGE=%s) or leave SPEED out: each carriage '
                    'has its own resonance speed. To play only carriage %s at this speed: %s'
                    % (first_c, first_c, command_line('demo', args, carriage=first_c))
                )
            worst = 0
            skipped = []
            for target in plan_ctx.targets:
                sub_plan = replace(plan_ctx, targets=(target,))
                per_carr = Namespace(**vars(args))
                per_carr.carriage = target.carriage
                per_carr.axis = target.axis
                try:
                    worst = max(worst, demo(kl, per_carr, generic_plan=sub_plan))
                except SystemExit as skip:
                    if len(plan_ctx.targets) == 1 or not refused(skip):
                        raise
                    print('carriage %s skipped: %s' % (target.carriage, skip))
                    skipped.append(skip)
                    worst = max(worst, 2)
                finally:
                    if getattr(per_carr, '_demo_mutated', False):
                        generic_mutated = True
            if len(skipped) == len(plan_ctx.targets):
                raise skipped[0]
            return worst
        # before the per-motor loop: a refusal there reads as 'motor A/B skipped', after
        # motor A played, and only in the log
        refuse_multi_motor(settings, args.axis, rails=True)
        if any(rail_twins(settings, axis) for axis in args.axis):
            refuse_rail_run(kl, False, args.dry_run)    # DEMO has no CSV
        axes = ['x', 'y'] if args.axis == 'xy' else [args.axis]
        if not args.dry_run:
            refuse_if_printing(kl)              # first: the refusal below says to restart Klipper
            refuse_set_live(kl, [rail_of(detect_hardware(kl, axis, accel=False)) for axis in axes])
        if args.speed is not None and args.axis == 'xy':
            refuse_one_speed(kl, args)
        if args.axis == 'xy' and not args.report:
            return showcase_together(kl, args)          # both motors together, like printing
        axes = rails_first(kl, settings, axes, 'demo')
        worst = 0
        skipped = []
        for axis in axes:
            per_motor = Namespace(**vars(args))
            per_motor.axis = axis
            try:
                worst = max(worst, demo(kl, per_motor))
            except SystemExit as skip:
                if len(axes) == 1 or not refused(skip):
                    raise
                print('motor %s skipped: %s' % (motor_label(axis), skip))
                skipped.append(skip)
                worst = max(worst, 2)
        if len(skipped) == len(axes):
            raise skipped[0]
        return worst
    except (groups.GenericCartesianMotionBlocked, groups.ClassicGenericFlagsRefused):
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and not blocked_kinematics and (not is_generic or generic_mutated):
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=True)


MOTORS = ('x', 'y')


def before_registers(args, driver: tmc.Driver) -> tmc.Chopper:
    """The DEFAULTS set: the driver's stock registers, or DEFAULT= checked for this
    driver (TMC2660 caps hstrt + hend), with the stock tpfd where it has one: a Chopper
    without tpfd leaves the tuned value in the chip."""
    if args.default is None:
        return driver.default
    problem = tmc.validate(args.default, driver)
    if problem is not None:
        raise RunStopped('DEFAULT=%s: %s' % (args.default.label(), problem))
    return replace(args.default, tpfd=driver.default.tpfd) if driver.has_tpfd else args.default


def rail_registers(hw: Hardware) -> tmc.Chopper:
    """The tuned registers the demo plays on the motor: the ones its drivers run, one set
    for every driver of a rail, played against the defaults."""
    tuned = current_registers(hw, hw.driver.default)
    if tuned is not None:
        return tuned
    if untouched_autotune(hw):          # autotune's are read live, after the first homing
        return tmc.baseline_chopper(hw.baseline, hw.baseline.get('tpfd'), hw.driver.default)
    sets = [(drive.stepper, tmc.baseline_chopper(drive.baseline, default=hw.driver.default).label())
            for drive in hw.rail]
    # the action first: the display shows its first characters (failure_display)
    if hw.autotune is not None:
        raise SystemExit('make %s run the same registers under klipper_tmc_autotune, then retry: '
                         '%s. The demo plays one set against the defaults'
                         % (' and '.join(stepper for stepper, _ in sets),
                            ', '.join('%s runs %s' % pair for pair in sets)))
    raise SystemExit('give every driver of motor %s the same registers, then retry: the config '
                     'Klipper loaded gives %s. The demo plays one set against the defaults. '
                     'Check the driver_* lines for each driver and restart Klipper after edits. '
                     'Nothing was moved' % (hw.motor, ', '.join('%s %s' % pair for pair in sets)))


def plays_same(hw: Hardware, default: tmc.Chopper) -> bool:
    """Whether the config Klipper loaded gives the motor, every driver of its rail, the
    registers of its DEFAULTS set, so DEFAULTS and TUNED play the same (rail_registers).
    klipper_tmc_autotune's motor runs its own registers, not its config lines: judged once
    read live."""
    return hw.autotune is None and rail_registers(hw) == default


def refuse_one_speed(kl: Klippy, args):
    """Refuse SPEED= on both motors, each with its own resonance speed, naming the demo of the
    motor SPEED= is for: one with something to play, without a speed from its last tune
    (known_speed) where there is one. The show of both refuses such a motor, the report
    scans it. A rail whose drivers run registers apart has nothing to play: its refusal
    (rail_registers) comes only where no motor plays."""
    from .cli import command_line
    hw = {axis: rail_of(detect_hardware(kl, axis, accel=False)) for axis in MOTORS}
    default = {axis: before_registers(args, hw[axis].driver) for axis in MOTORS}
    playing, apart = [], []
    for axis in MOTORS:
        try:
            if not plays_same(hw[axis], default[axis]):
                playing.append(axis)
        except SystemExit as refusal:
            apart.append(refusal)
    if not playing:
        if apart:
            raise apart[0]
        refuse_on_defaults([(hw[axis], default[axis]) for axis in MOTORS])
    axis = next((axis for axis in playing if known_speed(axis) is None), playing[0])
    raise SystemExit('add MOTOR=A or B, or leave SPEED out: each motor has its own resonance '
                     'speed. Without SPEED, each motor plays at the speed of its last tune. '
                     'To play only motor %s at this speed: %s'
                     % (motor_label(axis), command_line('demo', args, axis=axis)))


def on_defaults(hw: Hardware, default: tmc.Chopper) -> str:
    """'the Klipper defaults tbl2_… to stepper_y and stepper_y1': what the config Klipper loaded
    gives the drivers of a motor whose demo plays the same registers in DEFAULTS and TUNED."""
    steppers = ' and '.join(drive.stepper for drive in hw.rail)
    if default == hw.driver.default:
        return 'the Klipper defaults %s to %s' % (default.label(), steppers)
    return 'the DEFAULT= registers %s to %s' % (default.label(), steppers)


def refuse_on_defaults(motors: 'list[tuple[Hardware, tmc.Chopper]]'):
    """The refusal of a demo where the config gives each motor (hw, the registers of its
    DEFAULTS set) those very registers, once its drivers are known to run them
    (refuse_set_live): tune and save, or, where DEFAULT= is the saved set, pass another."""
    gives = ', and '.join(on_defaults(hw, default) for hw, default in motors)
    # the action first: the display shows its first characters (failure_display)
    if any(default != hw.driver.default for hw, default in motors):
        raise SystemExit('pass another DEFAULT= or drop it, then retry: the config that Klipper '
                         "loaded gives %s. So the demo's defaults and tuned registers would be "
                         'the same. Nothing was moved' % gives)
    raise SystemExit('tune and save motor%s %s first: the config that Klipper loaded gives %s. '
                     "So the demo's defaults and tuned registers would be the same. If you "
                     'edited the config after Klipper started, restart Klipper (RESTART). '
                     'Nothing was moved'
                     % ('s' if len(motors) > 1 else '', ' and '.join(hw.motor for hw, _ in motors),
                        gives))


def refuse_set_live(kl: Klippy, hws: 'list[Hardware]'):
    """Refuse a demo whose drivers run other registers than the config Klipper loaded gives
    them, set live (CHOPPER_ANALYZE APPLY=1, SET_TMC_FIELD). The demo plays the config's
    registers and puts them back at its end, which would undo the live ones. A driver Klipper
    switched off with toff 0 gets the config's toff back when it goes on, so its toff is not
    compared; klipper_tmc_autotune's motors are read live anyway."""
    apart, motors, unreadable = {}, set(), []
    for hw in hws:
        if hw.autotune is not None:
            continue
        for drive in hw.rail:
            config = tmc.baseline_chopper(drive.baseline, default=drive.driver.default)
            tmc_st = getattr(drive, 'tmc_stepper', '')
            try:
                live = (
                    chopper_before_motion(kl, drive.stepper, config, tmc_stepper=tmc_st)
                    if tmc_st and tmc_st != drive.stepper
                    else chopper_before_motion(kl, drive.stepper, config)
                )
            except (KlippyError, OSError) as error:
                refuse_after_shutdown(error)
                unreadable.append('%s (%s)' % (drive.stepper, error))
                continue
            if live is None:
                unreadable.append(drive.stepper)
                continue
            if live == config.fields():
                continue
            apart.setdefault((tmc.Chopper(**live).label(), config.label()),
                             []).append(drive.stepper)
            motors.add(hw.motor)
    if unreadable:
        reason = ('check CHOPCONF with DUMP_TMC for %s. The demo could overwrite live '
                  'registers it could not read. Nothing was moved' % ', '.join(unreadable))
        if not apart:
            raise RunStopped(reason)
        print(reason)
    if not apart:
        return
    runs = '; '.join('%s %s %s, but the config that Klipper loaded gives %s %s'
                     % (' and '.join(steppers), 'run' if len(steppers) > 1 else 'runs', live,
                        'them' if len(steppers) > 1 else 'it', config)
                     for (live, config), steppers in apart.items())
    has_generic = any(getattr(hw, 'carriage', '') for hw in hws)
    if has_generic:
        c_only = next(iter(motors))
        review_step = (
            'run CHOPPER_ANALYZE with CARRIAGE= for each carriage and save manually with '
            'CHOPPER_SAVE CARRIAGE=... REVIEW=...'
            if len(motors) > 1 else
            'run CHOPPER_ANALYZE CARRIAGE=%s and save manually with CHOPPER_SAVE CARRIAGE=%s REVIEW=...'
            % (c_only, c_only)
        )
        raise SystemExit(
            'save or drop the registers set live, then retry: %s. The demo plays the '
            'registers of that config. At its end it puts them back, which would undo '
            'the ones set live. To keep them, %s. Or write them into the config and '
            'restart Klipper (RESTART). To drop them, restart Klipper. Nothing was moved'
            % (runs, review_step)
        )
    # without MOTOR= that CHOPPER_ANALYZE takes the newest run of any motor
    analyze = ('repeat for each motor the CHOPPER_ANALYZE that set its registers, with MOTOR=A or '
               'MOTOR=B added' if len(motors) > 1 else
               'repeat the CHOPPER_ANALYZE that set them, with MOTOR=%s added' % motors.pop())
    # the action first: the display shows its first characters (failure_display)
    raise SystemExit('save or drop the registers set live, then retry: %s. The demo plays the '
                     'registers of that config. At its end it puts them back, which would undo '
                     'the ones set live. To keep them, %s and SAVE=1 in place of APPLY=1. Or '
                     'write them into the config and restart Klipper (RESTART). To drop them, '
                     'restart Klipper. Nothing was moved' % (runs, analyze))


def showcase_together(kl, args) -> int:
    """Live show for the whole printer: put default vs tuned on BOTH motors and do the same
    coordinated back-and-forth that runs each motor at its own resonance speed at once (a
    diagonal on CoreXY, so the head moves in X and Y and the gantry moves too, like printing),
    so a listener hears the whole machine change, not one motor at a time. Reports the combined
    drop in vibration."""
    from .cli import command_line
    hw = {axis: rail_of(detect_hardware(kl, axis)) for axis in MOTORS}
    for motor in hw.values():
        report_motor_settings(motor)
    tuned = {axis: rail_registers(hw[axis]) for axis in MOTORS}
    default = {axis: before_registers(args, hw[axis].driver) for axis in MOTORS}
    alike = [axis for axis in MOTORS if plays_same(hw[axis], default[axis])]
    if len(alike) == len(MOTORS):
        refuse_on_defaults([(hw[axis], default[axis]) for axis in MOTORS])

    speed = {}
    for axis in MOTORS:
        speed[axis] = known_speed(axis)
        if speed[axis] is None:
            # a silent fallback speed would play the show off resonance and prove nothing.
            # Alone, a motor whose registers equal the defaults has nothing to demo (demo)
            if axis in alike:
                raise SystemExit('no tuned speed recorded for motor %s. Its registers equal the '
                                 'defaults, so it has nothing to show. To tune it: %s'
                                 % (motor_label(axis), command_line('tune', axis=axis)))
            raise SystemExit('no tuned speed recorded for motor %s. The command that plays only '
                             'motor %s scans for its resonance speed first: %s'
                             % (motor_label(axis), motor_label(axis),
                                command_line('demo', args, axis=axis)))
    print('Show on both motors together — diagonal move running motor A at %d and motor B at %d '
          'mm/s at once (both at resonance; head moves in X and Y): defaults vs tuned %s / %s'
          % (speed['x'], speed['y'], tuned['x'].label(), tuned['y'].label()))
    same_rounds = []
    for axis in alike:
        motor = hw[axis].motor
        hear = ('Tune and save motor %s to hear it change too' % motor
                if default[axis] == hw[axis].driver.default else
                'Pass another DEFAULT= or drop it to hear motor %s change too' % motor)
        same_rounds.append('Motor %s plays the same registers in DEFAULTS and TUNED. The config '
                           'that Klipper loaded gives %s. %s'
                           % (motor, on_defaults(hw[axis], default[axis]), hear))
        print(same_rounds[-1])
    if any(hw[axis].twins for axis in MOTORS):
        return _show_rails(kl, hw, args, speed, tuned, default, same_rounds)
    board = hw['x']
    accel = args.accel or board.max_accel / 10
    span = min(hw['x'].axis_span, hw['y'].axis_span)
    if args.dry_run:
        return 0

    refuse_if_printing(kl)
    kl.subscribe_accel(board.accel_chip)
    screen = Screen(kl, board.display)
    guard = ThermalGuard(kl, kl.settings())
    # outside the try: after its release the finally would write toff into the switched-off
    # drivers, which re-energizes a hot one on a stepper without an enable pin
    refuse_blind_z_hop(kl, kl.settings())
    guard.preflight()
    try:
        refuse_if_printing(kl)
        limits = live_limits(kl)
        settings = kl.settings()
        check_xy_path(kl, settings, limits)
        vx, vy = head_velocity(board.kinematics, speed['x'], speed['y'])
        feed = math.hypot(vx, vy)
        unit = vx / feed, vy / feed
        per_axis = axis_limits(kl, board.kinematics)
        if board.kinematics == 'limited_corexy':
            refuse_cut(velocity_caps(board.kinematics, unit, limits['max_velocity']),
                       max(speed.values()), 'the faster belt')
        else:
            refuse_cut(velocity_caps(board.kinematics, unit, limits['max_velocity']), feed, 'the head')
            if per_axis:
                for axis, cap in zip(MOTORS, per_axis['velocities']):
                    refuse_cut({'max_%s_velocity' % axis: (cap, cap)}, speed[axis], hw[axis].motor)
        actual = accel_along(board.kinematics, unit, accel, per_axis)
        peak = math.sqrt(actual * span * MOVE_MARGIN)
        if peak < feed:
            print('Short stroke. Belt speeds peak at A %.1f and B %.1f mm/s, below the recorded speeds.'
                  % (speed['x'] * peak / feed, speed['y'] * peak / feed))
        restores = motion_restores(kl, limits)
        for line in same_rounds:
            screen.tell(line)
    except (DriverTooHot, PrinterBusy):
        raise
    except BaseException:
        run_restore(getattr(guard, 'undo_preflight', lambda: release_gantry_if_idle(kl)))
        raise
    homed = False
    hold = _SigtermHold()
    try:
        # home and hold at center with the motors ENABLED (park disables them) for G1 moves
        home_xy(kl, 'G28 X Y\nG90\nM204 S%.0f\nG1 X%.1f Y%.1f F6000\nM400' % (accel, *board.center))
        homed = True
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
        free_strokes(kl, settings, limits, restores)
        results = _play(kl, hw, args, tuned, default, screen,
                        lambda: _sweep(board, speed, actual, span, args, guard.check))
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        if not (homed or motion_started(kl)):
            run_restore(getattr(guard, 'undo_preflight', lambda: release_gantry_if_idle(kl)),
                        hold=hold)
        else:
            restore_drivers(kl, [hw[axis] for axis in MOTORS], *restores, hold=hold, guard=guard)
    return _verdict(kl, args, results, screen, tuned, default)


def _show_rails(kl, hw, args, speed, tuned, default, same_rounds: 'list[str]') -> int:
    """The show where an axis has two motors: one G1 of the head through the bed center
    runs each belt at its own speed (head_velocity), every rail moved as the runs on a rail
    move it (RailMove), along the head's course in head mm. It sweeps the whole zone
    between the kept edges, as the show on one motor per axis does. same_rounds: the lines
    on the motors that play the same registers in DEFAULTS and TUNED, for the console
    before the first."""
    board = hw['x']
    vx, vy = head_velocity(board.kinematics, speed['x'], speed['y'])
    feed = math.hypot(vx, vy)
    args.csv = False                       # RailMove asks; the show always streams
    motion = RailMove(kl, board, args, also=(hw['y'],), vec=(vx / feed, vy / feed))
    accel = motion.accel(args.accel, feed, args.measure_time)
    fit_measure_time([feed], accel, motion.limit, args.measure_time, keep_limit=True)  # refuses
    stroke = math.floor(motion.limit)      # %.3f ends must not round past the kept edges
    for axis in MOTORS:
        refuse_cut(motion.belt_caps(axis), speed[axis], 'motor ' + hw[axis].motor)
    # the belts catch Kalico's limited_corexy and max_x/y_velocity, the head the rest
    refuse_cut(velocity_caps(board.kinematics, motion.vec, motion.limits['max_velocity']), feed,
               'the head')
    print('  head: F%.0f, M204 S%.0f%s' % (feed * 60, motion.asked, motion.per_axis_cut()))
    motion.conditions(feed, stroke)
    if args.dry_run:
        return 0

    refuse_if_printing(kl)
    kl.subscribe_accel(board.accel_chip)
    # Screen asks Klipper first: a Stop there must not land between prepare and the way back
    screen = Screen(kl, board.display)
    for line in same_rounds:
        screen.tell(line)
    motion.prepare()
    hold = _SigtermHold()
    try:
        results = _play(kl, hw, args, tuned, default, screen,
                        lambda: _rail_sweep(board, motion, feed, accel, stroke, args))
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        motion.restore(hold=hold)
    return _verdict(kl, args, results, screen, tuned, default)


def _play(kl, hw, args, tuned, default, screen, sweep) -> dict:
    """Every driver in spreadCycle, then each round the defaults and the tuned registers on
    both motors, a sweep on each, in round_order: the vibration each set played."""
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    for axis in MOTORS:
        for drive in hw[axis].rail:
            enter_spreadcycle(kl, drive)
        # on autotune's motor the registers it runs, read live: 'tuned' plays and
        # puts back what the motor runs, not config lines autotune overrides
        tuned[axis] = rail_registers(hw[axis])
    if all(tuned[axis] == default[axis] for axis in MOTORS):
        raise SystemExit('the drivers run the defaults on both motors — nothing to show')
    configs = [('default', default), ('tuned', tuned)]
    playing = {'default': '>> DEFAULTS', 'tuned': '>> TUNED'}
    results = {name: [] for name, _ in configs}
    for r in range(1, args.rounds + 1):
        samples = {}
        for name, regs in round_order(configs, r - 1):
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            for axis in MOTORS:
                set_rail_fields(kl, hw[axis], regs[axis].fields())
            screen.update('%d/%d  %s' % (r, args.rounds, playing[name]), force=True,
                          short='%d/%d %s' % (r, args.rounds, name.upper()))
            print('\n>> round %d/%d  %s — listen (both motors)' % (r, args.rounds, playing[name]))
            samples[name] = sweep()
            results[name].extend(samples[name])
        _show_round(screen, samples, args.repeats)
    return results


def _verdict(kl, args, results, screen, tuned, default) -> int:
    """The show's end: how much less both motors vibrate together on the tuned registers,
    on the console and the display, and for each motor the demo that plays only that motor
    and measures its own gain. The panel shows a motor's own gain, so the show leaves it as
    it was."""
    from .cli import command_line
    d, t = _overall(results, 2 * args.rounds * args.repeats)
    # a motor that played the same registers in DEFAULTS and TUNED: its own demo has nothing
    # to play (demo)
    same = [axis for axis in MOTORS if tuned[axis] == default[axis]]
    note = ''.join('; motor %s played the same registers in DEFAULTS and TUNED'
                   % motor_label(axis) for axis in same)
    print('\nboth motors together: %s overall%s' % (gain(d, t), note))
    screen.final('Chopper: both motors together %s%s' % (gain(d, t), note), gain(d, t, short=True))
    tell_next(kl, ['To see the gain of motor %s, play only that motor: %s'
                   % (motor_label(axis), command_line('demo', args, axis=axis))
                   for axis in MOTORS if axis not in same])
    return 0


def head_velocity(kinematics, motor_a, motor_b):
    """Head (X, Y) velocity that runs stepper_x at motor_a and stepper_y at motor_b at once.
    On CoreXY/H-Bot stepper_x = X+Y and stepper_y = X-Y, so a diagonal is needed to give the
    two motors different speeds. On CoreXZ the coupled pair is X/Z, which an X/Y move leaves
    alone (stepper_x follows X, stepper_y is plain Y) — identity, same as Cartesian."""
    if coupled_xy(kinematics):
        return (motor_a + motor_b) / 2.0, (motor_a - motor_b) / 2.0
    return float(motor_a), float(motor_b)


def _measure_stroke(board, move, duration, magnitudes, trim):
    overflows = board.kl.overflows
    _, data = capture_stream(board, move, duration)
    if board.kl.overflows != overflows:
        print('  sweep failed: lost accelerometer samples')
        return
    magnitudes.append(vibration_score(data, 0.25 if trim is None else trim)['median_magnitude'])


def _sweep(board, speed, accel, span, args, check=lambda: None):
    """One pass per config: a back-and-forth that runs each motor at its own resonance speed at
    the same time. On CoreXY that means a diagonal (stepper_x at speed['x'], stepper_y at
    speed['y']), so the head moves in both X and Y — the gantry moves too, like a print move.
    Identical stroke and speed for defaults and tuned, so it's a clean before/after."""
    vx, vy = head_velocity(board.kinematics, speed['x'], speed['y'])
    feed = math.hypot(vx, vy)
    cx, cy = board.center
    # sweep the whole allowed zone (not just a measure_time cruise): a longer diagonal runs each
    # motor through more electrical cycles per pass, so the before/after is longer and clearer
    stroke = span * MOVE_MARGIN
    dx, dy = stroke * vx / feed, stroke * vy / feed
    feed = min(feed, math.sqrt(stroke * accel))
    check()
    board.kl.gcode('G1 X%.2f Y%.2f F%.0f\nM400' % (cx - dx / 2, cy - dy / 2, feed * 60))
    mags = []
    for _ in range(args.repeats):
        for hx, hy in ((cx + dx / 2, cy + dy / 2), (cx - dx / 2, cy - dy / 2)):
            check()
            move = 'G1 X%.2f Y%.2f F%.0f' % (hx, hy, feed * 60)
            try:
                _measure_stroke(board, move, stroke / feed + feed / accel, mags, args.trim)
            except (KlippyError, ValueError, TimeoutError, OSError) as failure:
                refuse_after_shutdown(failure)
                print('  sweep failed: %s' % failure)
    check()
    return mags


def _rail_sweep(board, motion, feed, accel, stroke, args):
    """_sweep moved by the rails' motion, the move to the start of each stroke included: a
    failed one (the motors off, M84) reaches motion.failed, which stops the show and hands
    the gantry over, where the closing G28 would home motors that may sit apart."""
    mags = []
    check_thermal = getattr(motion.guard, 'check_thermal', None)
    for _ in range(args.repeats):
        for direction in (1, -1):
            try:
                motion(direction, stroke)
                move = motion.script(direction * stroke, feed, accel)
                _measure_stroke(board, move, stroke / feed + feed / accel, mags, args.trim)
            except (KlippyError, ValueError, TimeoutError, OSError) as failure:
                refuse_after_shutdown(failure)
                motion.failed(failure)
                print('  sweep failed: %s' % failure)
            if check_thermal is not None:
                check_thermal()
    return mags


def demo(kl: Klippy, args, *, generic_plan=None) -> int:
    from . import groups
    from .cli import command_line
    args.source = 'stream'
    args.csv = False
    args.raw = False

    loaded = kl.settings()
    if generic_plan is not None or groups.is_generic_cartesian(loaded):
        plan_ctx = generic_plan or groups.resolve_generic_cartesian_targets(
            kl, loaded, args, command='demo', allow_multiple=False
        )
        target = plan_ctx.targets[0]
        args.axis = target.axis
        hw = detect_generic_hardware(kl, loaded, plan_ctx, target)
    else:
        plan_ctx = None
        hw = rail_of(detect_hardware(kl, args.axis))
    settings = report_motor_settings(hw)
    motion = motion_for(kl, hw, args)
    tuned = rail_registers(hw)
    default = before_registers(args, hw.driver)
    if plays_same(hw, default):
        refuse_on_defaults([(hw, default)])

    carr = getattr(hw, 'carriage', '')
    state_key = getattr(hw, 'group_key', None) or args.axis
    if args.speed is not None:
        speed = args.speed
    else:
        speed = (
            known_speed(args.axis, group_key=state_key, klippy_socket=str(kl.path))
            if carr else known_speed(args.axis)
        )
        if speed is not None:
            sel_flag = ('CARRIAGE=%s' % carr) if carr else ('MOTOR=%s' % hw.motor)
            print('Using resonance speed %d mm/s from the last motor %s run (pass SPEED= with '
                  '%s to override)' % (speed, hw.motor, sel_flag))
        elif args.dry_run:
            print('Demo on motor %s (dry run): no recorded speed, a resonance scan would run first'
                  % hw.motor)
            return 0
        else:
            print('No previous run to reuse a speed from; scanning for resonance first')
            from .find_speed import scan
            args._demo_mutated = True
            code, speed, loudest = (
                scan(
                    kl,
                    _scan_args(args, carriage=carr),
                    popup=False,
                    generic_plan=plan_ctx,
                )
                if plan_ctx is not None or carr
                else scan(kl, _scan_args(args), popup=False)
            )
            if code:
                raise RunStopped('motor %s: incomplete speed scan. Check the log and repeat the demo.'
                                 % hw.motor)
            if speed is None:
                raise SystemExit('no clear resonance speed found. To play motor %s at the speed it '
                                 'vibrates most: %s'
                                 % (hw.motor, command_line('demo', args, speed=loudest)))
    # after the hints above: a TRIM= the person never gave stays out of the commands they name
    if args.trim is None:
        args.trim = 0.1

    accel = motion.accel(args.accel, speed, args.measure_time)
    if carr and hasattr(motion, 'caps'):
        try:
            refuse_cut(motion.caps, speed, 'carriage ' + carr)
        except SystemExit as exc:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
    # a high resonance speed can push the default cruise past the axis (measured: the
    # re-tensioned rig moved motor B's resonance to ~100 mm/s and the demo refused) —
    # shrink the cruise like collect does instead of skipping the motor
    try:
        cruise = fit_measure_time([int(speed)], accel, motion.limit, args.measure_time,
                                  keep_limit=bool(hw.twins or carr))
    except SystemExit as exc:
        if carr:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
        raise
    if cruise < args.measure_time:
        print('Cruise %.2fs does not fit the axis at %d mm/s: shrinking to %.2fs'
              % (args.measure_time, speed, cruise))
        args.measure_time = cruise               # run_measurement slices by this window
    travel = travel_for(speed, accel, cruise)
    motion.plan([(speed, travel)])

    live = not args.report
    rounds = args.rounds if live else args.iterations
    repeats = args.repeats if live else 1
    mode = 'live showcase, %d rounds' % rounds if live else 'measure %d each' % rounds
    tuned_label = tuned.label() if hw.autotune is None else None
    print('Demo on motor %s at %d mm/s (%s): defaults %s vs tuned %s'
          % (hw.motor, speed, mode, default.label(), tuned_label or '(read after homing)'))
    if args.dry_run:
        return 0

    refuse_if_printing(kl)
    args._demo_mutated = True
    kl.subscribe_accel(hw.accel_chip)
    root = default_dataset_root(
        '%s_demo_%s' % (datetime.now().strftime('%Y%m%d_%H%M%S'), _dataset_slug(hw, args.axis))
    )
    try:
        ds = Dataset.create(root, {'version': __version__, 'created': now(), 'mode': 'demo',
                                   'axis': args.axis, 'stepper': hw.stepper, 'driver': hw.driver.name,
                                   'kinematics': hw.kinematics,
                                   'motor_settings': settings,
                                   'speed': speed, 'default': default.label(), 'tuned': tuned_label,
                                   'report': args.report, 'rounds': rounds, 'repeats': repeats,
                                   **motion.manifest_fields()})
        # Screen asks Klipper first: a Stop there must not land between a rail's prepare and
        # the way back
        screen = Screen(kl, hw.display)
        motion.prepare()
        hold = _SigtermHold()
        try:
            # the noise floor: one motor's are off, a rail's hold (motion.standstill)
            measure_baseline(hw, ds, args, set(), *motion.standstill)
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            for drive in hw.rail:
                enter_spreadcycle(kl, drive)
            # as in showcase_together: on autotune's motor, what it runs, read live
            if hw.autotune is not None:
                tuned = rail_registers(hw)
                ds.update_manifest(tuned=tuned.label())
            if tuned == default:
                raise SystemExit('klipper_tmc_autotune runs the driver defaults on motor %s — nothing '
                                 'to demo' % hw.motor)
            configs = [('default', default), ('tuned', tuned)]
            if live:
                results = _showcase(kl, hw, args, ds, configs, speed, travel, accel,
                                    motion, screen)
            else:
                results = {name: [] for name, _ in configs}
                for iteration in range(rounds):
                    for name, combo in round_order(configs, iteration):
                        check = getattr(getattr(motion, 'guard', None), 'check', None)
                        if check is not None:
                            check()
                        if hasattr(kl, 'is_printing'):
                            refuse_if_printing(kl)
                        set_rail_fields(kl, hw, combo.fields())
                        for direction in (1, -1):
                            record = run_measurement(hw, ds, args, combo, speed, iteration, direction,
                                                     travel, accel, motion)
                            if valid_move(record):
                                results[name].append(record['score']['median_magnitude'])
                        screen.update('Chopper demo %s %d/%d' % (name, iteration + 1, args.iterations),
                                      short=lcd_short(hw.motor, '%s %d/%d'
                                                      % (name, iteration + 1, args.iterations)))
            hold.hold()
        except BaseException:
            hold.hold()
            raise
        finally:
            hold.hold()
            motion.restore(ds.flush_raw, hold=hold)

        d, t = _overall(
            results,
            2 * rounds * repeats,
            state_key,
            tuned,
            label=('carriage ' + carr if carr else None),
        )
        records = ds.records()
        noise = records[0]['score']['median_magnitude'] if records and valid_move(records[0]) else 0.0
    except OSError as error:
        if not is_disk_write_error(error):
            raise
        raise RunStopped(format_disk_write_error(error, raw_hint=False)) from None
    scale = max(d, t)
    print('\nmotor %s at %d mm/s (mean vibration, lower is better):\n' % (hw.motor, speed))
    print('  defaults %-10s %6.0f  %s' % (default.label(), d, bar(d, scale)))
    print('  tuned    %-10s %6.0f  %s' % (tuned.label(), t, bar(t, scale)))
    print('\n  %s overall' % gain(d, t))
    # a rail's floor is measured with every motor holding: their noise at standstill, which
    # the moves have not, would make the gain above it too high. Subtracting the
    # floor can also amplify a difference too small to show in the overall result.
    if not motion.standstill and 0 < noise < min(d, t) and round(_factor(d, t), 2) > 1:
        print('  %s above the %.0f noise floor' % (gain(d - noise, t - noise), noise))
    screen.final('Chopper demo: motor %s, %s' % (hw.motor, gain(d, t)),
                 lcd_short(hw.motor, gain(d, t, short=True)))
    write_state(state_key, tuned, d / t, speed, default != hw.driver.default)
    return 0


def write_state(axis: str, tuned: tmc.Chopper, quieter: 'float | None',
                speed: 'int | None' = None, custom: bool = False):
    """The panel matches an individual result to its registers. A custom DEMO
    reference cannot supply the panel's comparison against Klipper defaults."""
    from .dataset import RESULTS_HOME, load_json, save_json
    # Keep the ratio until the panel converts it to a percentage. Rounding
    # 1173/3428 to 0.34 first turns a 192% increase into 194% (#180).
    entry = {'regs': '/'.join(str(v) for v in tuned.fields().values()), 'own': True,
             'quieter': quieter if quieter and round(quieter, 2) != 1 else None}
    if speed is not None:
        entry['speed'] = speed
    if custom:
        entry['custom'] = True
    path = RESULTS_HOME / 'state.json'
    previous = load_json(path).get(axis)
    if isinstance(previous, dict) and previous.get('tune'):
        entry['tune'] = previous['tune']
    save_json(path, {axis: entry}, merge=True)


def _showcase(kl, hw, args, ds, configs, speed, travel, accel, motion, screen):
    """Each round plays the defaults and the tuned registers, REPEATS back-and-forths each,
    in round_order. The display and the console name each set as it starts and, after the
    round, the vibration of each and the gain, so a listener hears and sees the change."""
    playing = {'default': '>> DEFAULTS', 'tuned': '>> TUNED'}
    results = {name: [] for name, _ in configs}
    it = 0
    for r in range(1, args.rounds + 1):
        samples = {}
        for name, combo in round_order(configs, r - 1):
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            set_rail_fields(kl, hw, combo.fields())
            screen.update('%d/%d  %s' % (r, args.rounds, playing[name]), force=True,
                          short='%d/%d %s' % (r, args.rounds, name.upper()))
            print('\n>> round %d/%d  %s  (%s) — listen' % (r, args.rounds, playing[name],
                                                           combo.label()))
            mags = []
            for _ in range(args.repeats):
                for direction in (1, -1):
                    record = run_measurement(hw, ds, args, combo, speed, it, direction,
                                             travel, accel, motion)
                    it += 1
                    if valid_move(record):
                        mags.append(record['score']['median_magnitude'])
            samples[name] = mags
            results[name].extend(mags)
        _show_round(screen, samples, args.repeats, hw.motor)
    return results


def known_speed(axis: str, *, group_key: 'str | None' = None,
                klippy_socket: 'str | None' = None) -> 'int | None':
    """Resonance speed the axis (or generic_cartesian DriveGroup) was tuned at, from the
    most recent collect/descent run, so the show starts immediately instead of re-scanning
    for ~2.5 minutes. Only tuning datasets (a 'search' mode, single speed) are trusted."""
    from .analyze import dataset_dirs
    want = group_key or axis
    for path in reversed(dataset_dirs()):
        manifest = Dataset(path).search_manifest()
        if not manifest:
            continue
        recorded_key = manifest.get('group_key') or manifest['axis']
        if recorded_key != want:
            continue
        if (group_key and klippy_socket
                and manifest.get('klippy_socket')
                and str(manifest['klippy_socket']) != str(klippy_socket)):
            continue
        speeds = manifest.get('speeds') or []
        if len(speeds) == 1:
            return int(speeds[0])
    return None


def _scan_args(args, *, carriage: 'str | None' = None):
    """Through the real find-speed parser (as tune does), so scan defaults live in one place;
    demo() has already set args.csv and args.raw, and dry_run never reaches here (early return)."""
    from .tune import scan_args
    sub = scan_args(args, args.axis, carriage=carriage)
    sub._for_demo = True
    return sub
