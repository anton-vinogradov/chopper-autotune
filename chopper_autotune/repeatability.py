"""Measure eight consecutive forward and return pairs on one unchanged motor."""
from __future__ import annotations

import math
import os
import sys
import time

from . import __version__, collect, current, dataset, repeats, review, step_edges, tmc, verify
from .cli import build_parser, command_line
from .klippy import Klippy, KlippyError, find_socket
from .parameters import check_repeatability
from .repeatability_report import KINEMATICS, PAIRS, TRIM, previous_runs, summarize

STALE = 'Repeat CHOPPER_REPEATABILITY without REVIEW to see the current plan. Nothing moved.'


def _driver(hw, settings):
    if hw.autotune is not None or not hw.driver.spreadcycle_switch:
        raise SystemExit('Repeatability needs readable X/Y drivers without klipper_tmc_autotune '
                         'or TMC2660. Nothing moved.')
    registers = tmc.baseline_chopper(hw.baseline, default=hw.driver.default)
    current = verify._current(hw.kl, settings, hw.stepper[-1])
    if not current or tmc.validate(registers, hw.driver):
        raise SystemExit('Check the current and chopper settings on %s. Nothing moved.' % hw.stepper)
    return dict(driver=hw.driver.name, motor=hw.motor, registers=registers.fields(),
                setup=verify._setup(settings, hw.stepper[-1]), live_run_current=current,
                motor_settings=collect.report_motor_settings(hw)[hw.stepper])


def _fits(limits, speed, accel):
    # FORCE_MOVE bypasses SET_VELOCITY_LIMIT and M204.
    return speed <= limits['max_velocity'] < math.inf and accel <= limits['max_accel'] < math.inf


def _plan(kl, args):
    from . import groups
    settings = kl.settings()
    groups.refuse_generic_cartesian_xy(settings, 'repeatability')
    # Both motors take part in homing, including when the test drives only one.
    collect.refuse_multi_motor(settings)
    hw = collect.detect_hardware(kl, args.axis)
    other = collect.detect_hardware(kl, 'y' if args.axis == 'x' else 'x', accel=False)
    # FORCE_MOVE cannot enforce the separate X/Y caps of Kalico's limited_* kinematics.
    if 'dual_carriage' in settings or hw.kinematics not in KINEMATICS:
        raise SystemExit('Repeatability requires cartesian, corexy or hbot with one carriage. '
                         'Unsupported kinematics: %s.' % hw.kinematics)
    if settings.get('force_move', {}).get('enable_force_move') is not True:
        raise SystemExit('Repeatability requires FORCE_MOVE. Check the installation.')
    if hw.stealth:
        raise SystemExit('Repeatability needs spreadCycle already active. No mode change or motion.')
    limits = current.live_limits(kl)
    current.check_xy_path(kl, settings, limits)
    motion = collect.ForceMove(kl, hw)
    capture = build_parser().parse_args(['collect', '--axis', args.axis, '--speed', str(args.speed),
                                         '--no-raw'])
    capture.source = 'stream'
    capture.trim = TRIM
    limit = min(motion.limit, hw.axis_span / 2 - 10.0)
    max_speed = float(settings['printer']['max_velocity'])
    accel = round(motion.default_accel) if math.isfinite(motion.default_accel) else 0
    if (accel <= 0 or not args.speed <= max_speed < math.inf
            or not math.isfinite(limit) or not all(map(math.isfinite, hw.center))):
        raise SystemExit('Check the speed, acceleration and printer limits. Nothing moved.')
    if not _fits(limits, args.speed, accel):
        raise SystemExit('The planned stroke exceeds the current motion limits. Nothing moved.')
    if 2 * PAIRS > collect.PARK_INTERVAL_MOVES:
        raise SystemExit('Repeatability would require extra homing between pairs. Nothing moved.')
    if collect.travel_for(args.speed, accel, collect.MIN_MEASURE_TIME) > limit:
        raise SystemExit('The minimum cruise does not fit the axis. Lower SPEED. Nothing moved.')
    capture.measure_time = collect.fit_measure_time([args.speed], accel, limit, capture.measure_time,
                                                    keep_limit=True)
    travel = round(collect.travel_for(args.speed, accel, capture.measure_time), 3)
    if travel > limit:
        raise SystemExit('Repeatability needs a shorter stroke to avoid extra homing. Lower SPEED.')
    plan = dict(mode='repeatability', version=__version__, **_driver(hw, settings),
                other=_driver(other, settings), speed=args.speed, iterations=PAIRS, moves=2 * PAIRS,
                accel=accel, travel=travel, capture=capture.source, trim=capture.trim,
                measure_time=capture.measure_time, kinematics=hw.kinematics, sensor=hw.accel_chip,
                edges=step_edges.expected(kl, settings), center=list(hw.center), limit=limit,
                socket=str(kl.path), klipper_pid=kl.info()['process_id'])
    return plan, motion, other, capture


def _show(plan):
    print('Repeatability on motor %(motor)s in spreadCycle at %(speed)d mm/s, sensor %(sensor)s. '
          'Current reported by Klipper: %(live_run_current).3f A.' % plan)
    print('%(moves)d measurement moves of %(travel).3f mm (%(iterations)d pairs), '
          'acceleration %(accel)d mm/s^2, cruise %(measure_time).2f s. '
          'Also homes X/Y, parks at the center and homes X/Y again.' % plan)
    print('No tuning, config writes or restart. '
          'Clear the bed and check the sensor mount. Stop with CHOPPER_STOP.')


def _store(path, data):
    dataset.save_json(path, data)
    if dataset.load_json(path) != data:
        raise SystemExit('Could not store %s. Check disk space and permissions.' % path.name)


def _require_idle(kl):
    collect.refuse_if_printing(kl, 'repeatability interrupted. Stop the job and rehome X/Y before moving')


def _capture(motion, capture, run, check, screen):
    hw = motion.hw
    records = run['records']
    start = time.monotonic()
    try:
        collect.measure_baseline(hw, records, capture, set())
    except (KlippyError, OSError, ValueError) as failure:
        collect.refuse_after_shutdown(failure)
        print('Baseline failed: %s' % failure)
        records.append(dict(kind='baseline', id='baseline', status='failed'))
        return
    if repeats.noise_floor(records[0]) is None:
        return
    _require_idle(hw.kl)
    collect.wake_stepper(hw.kl, hw.stepper)
    registers = tmc.Chopper(**run['registers'])
    for i in range(PAIRS):
        for direction in (1, -1):
            check(measuring=True)
            _require_idle(hw.kl)
            elapsed = time.monotonic() - start
            row = collect.run_measurement(hw, records, capture, registers, run['speed'], i, direction,
                                          run['travel'], run['accel'], motion, attempts=1)
            row['elapsed_s'] = elapsed
            if not dataset.valid_move(row):
                return
        screen.update('Repeatability %s, pair %d/%d' % (hw.motor, i + 1, PAIRS),
                      short='Repeat %s %d/%d' % (hw.motor, i + 1, PAIRS))


def _measure(plan, motion, other, capture, run, path, screen):
    kl, hw = motion.kl, motion.hw
    query = {'objects': {section: ['run_current'] for section in plan['edges']}}
    query['objects']['toolhead'] = ['position', 'max_velocity', 'max_accel']

    def check(measuring=False, parked=False):
        try:
            status = kl.request('objects/query', query)['status']
            if not _fits(status['toolhead'], run['speed'], run['accel']):
                raise collect.RunStopped('The stroke exceeds the current motion limits.')
            # FORCE_MOVE leaves Klipper's reported position at the parking point.
            if measuring or parked:
                xy = status['toolhead']['position'][:2]
                if xy != [round(value, 1) for value in hw.center]:
                    raise collect.GantryUnhomed('Head away from center. Check offsets and the homing macro.')
            for drive, profile in ((hw, plan), (other, plan['other'])):
                section = 'tmc%s %s' % (drive.driver.name, drive.stepper)
                if (status.get(section) or {}).get('run_current') != profile['live_run_current']:
                    raise collect.RunStopped('Check live run_current on ' + drive.stepper)
                verify.check_slope_control(drive, profile['setup'])
                verify._check_driver(drive, run, tmc.Chopper(**profile['registers']),
                                     bool(drive.stealth), before=drive is other or not measuring)
        except (collect.RunStopped, KlippyError, OSError, KeyError, ValueError, TypeError) as failure:
            # A second successful read cannot tell what changed between strokes.
            raise collect.GantryUnhomed('Check DUMP_TMC before moving. %s' % failure) from failure

    check()
    kl.subscribe_accel(hw.accel_chip)
    collect.refuse_if_printing(kl)
    motion.preflight()
    try:
        collect.refuse_if_printing(kl)
        check()
        # Leave an incomplete record if Stop or a crash interrupts the run.
        _store(path, run)
        collect.refuse_if_printing(kl)
        motion.park()
    except collect.PrinterBusy:
        raise
    except BaseException:
        collect.run_restore((lambda: collect.release_gantry_if_idle(kl))
                            if collect.motion_started(kl) else motion.undo_preflight)
        raise

    hold = collect._SigtermHold()
    try:
        check(parked=True)
        _capture(motion, capture, run, check, screen)
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        # Do not home or release motors underneath a print that started during the test.
        if not isinstance(sys.exc_info()[1], collect.PrinterBusy):
            if not collect.run_restore(check, motion.guard.check, home=kl, before_home=_require_idle,
                                       hold=hold):
                screen.final('Repeatability interrupted. Check X/Y drivers before moving.', 'Check DUMP_TMC')
        else:
            hold.release(False, sys.exc_info()[1])
    check()
    run['cleanup_complete'] = True


def run_repeatability(args):
    from . import groups
    check_repeatability(args)
    if args.review is not None and (args.dry_run or os.environ.get('CHOPPER_SYNC')):
        raise SystemExit(STALE)
    blocked_kinematics = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        plan, motion, other, capture = _plan(kl, args)
        _show(plan)
        if args.dry_run:
            return 0
        path = dataset.RESULTS_HOME / 'repeatability-plan.json'
        if args.review is None:
            preview = dict(plan=plan, created=time.time_ns())
            preview['id'] = review.review_id([preview['created']], [plan])
            _store(path, preview)
            print('To start, run ' + command_line('repeatability', args, review=preview['id']))
            return 0
        preview = dataset.load_json(path)
        if (preview.get('plan') != plan or args.review != preview.get('id')
                or args.review != review.review_id([preview.get('created')], [plan])):
            raise SystemExit(STALE)
        collect.refuse_if_printing(kl)
        review.consume_record(preview, STALE, path)
        report = dataset.RESULTS_HOME / 'repeatability.json'
        run = {key: value for key, value in plan.items() if key not in ('socket', 'klipper_pid', 'other')}
        run.update(history=previous_runs(report), id=args.review, created=collect.now(),
                   records=[], cleanup_complete=False, complete=False)
        screen = collect.Screen(kl, motion.hw.display)
        try:
            _measure(plan, motion, other, capture, run, report, screen)
        except BaseException:
            if run['records']:
                dataset.save_json(report, run)
            raise
        result = summarize(run)
        _store(report, dict(run, **result))
        for line in result['lines']:
            print(line)
            screen.tell(line)
        print('Report saved to %s' % report)
        state = 'done' if result['complete'] else 'failed'
        screen.final('Repeatability %s %s. See repeatability.log.' % (plan['motor'], state),
                     'Repeat %s %s' % (plan['motor'], state))
        return 0 if result['complete'] else 2
    except groups.GenericCartesianMotionBlocked:
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and args.review is not None and not blocked_kinematics:
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=True)
