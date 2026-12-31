"""Map one motor's vibration by belt speed, using its live chopper registers.

Print moves can engage different belts at different speeds. The sweep measures
neither print quality nor a safe speed limit for the head or hotend.
"""
from __future__ import annotations

import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

from . import __version__
from .collect import (DriverTooHot, OVERHEAD_CSV_SEC, OVERHEAD_STREAM_SEC, ForceMove,
                      GantryUnhomed, RegistersStuck, PrinterBusy, RunStopped, Screen, _SigtermHold, check_motor_settings,
                      confirm_home_registers, confirmed, coupled_xy, default_dataset_root,
                      detect_hardware, exit_spreadcycle, fit_row, live_chopper,
                      live_stealth, measure_baseline, motion_started, now, refuse_if_printing,
                      refuse_multi_motor, release_gantry, release_gantry_if_idle,
                      report_motor_settings, resume_after_park, run_restore)
from .dataset import (Dataset, HTML_REPORT_BYTES, STATE_RESERVE_BYTES,
                      dataset_storage_target, default_datasets_dir, format_disk_write_error,
                      is_disk_write_error, load_json, require_storage, save_json, scan_id,
                      state_storage_target, valid_move)
from .find_speed import (build_curve, build_speed_plan, find_peaks, find_valleys, planned_ids,
                         refuse_a_failed_scan, run_sweep, write_report)
from .klippy import Klippy, KlippyError, find_socket

BAR_WIDTH = 32
NEAR_WINDOW = 40            # mm/s around a target speed to look for a quieter alternative
QUIETER_MARGIN = 0.05       # an alternative must be at least this much quieter to bother suggesting
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/map.json')
MAP_METHOD = 'unsmoothed_median'


def save_state(motor: str, peaks: 'list[int]', dips: 'list[int]', advice: 'str | None'):
    """A and B may have been measured by different versions of Map."""
    entry = dict(complete=True, method=MAP_METHOD, peaks=peaks, dips=dips, advice=advice)
    save_json(STATE, {motor: entry}, merge=True)


def clear_state(motor: str):
    """A stopped or failed scan must not leave the previous result on the panel."""
    state = load_json(STATE)
    if motor in state:
        del state[motor]
        save_json(STATE, state)
        if motor in load_json(STATE):
            raise SystemExit('cannot clear the previous map for motor %s. Check write access '
                             'to map.json before repeating the map' % motor)


def complete_map(ds: Dataset, planned: 'set[str]') -> bool:
    """A resume can fill a failed stroke. Check the successful rows used in the curve."""
    seen = set()
    for move in ds.records():
        if move.get('kind') != 'speed':
            continue
        if move['id'] in seen:
            print('Repeated move after a successful %s. Start a new dataset without DATASET=.'
                  % move['id'])
            return False
        if move['status'] == 'failed' and move['id'] in planned:
            continue
        if not valid_move(move):
            print('Invalid reading or sensor overflow for %s. Start a new dataset without DATASET=.'
                  % move['id'])
            return False
        if (any(type(move.get(key)) is not int for key in ('speed', 'iteration', 'direction'))
                or move['direction'] not in (1, -1)
                or move['id'] != scan_id(move['speed'], move['iteration'], move['direction'])):
            print('Incorrect move ID %s. Start a new dataset without DATASET=.' % move['id'])
            return False
        seen.add(move['id'])
    if seen - planned:
        print('The recorded moves do not match the map plan. Start a new dataset without DATASET=.')
        return False
    if planned - seen:
        print('Missing map moves. Check the sensor and resume with the same DATASET= '
              'if the registers and settings are unchanged.')
        return False
    return True


def render_map(curve: 'list[tuple[int, float]]', peaks: 'list[int]',
               valleys: 'list[int]') -> 'list[str]':
    """A speed/vibration table with bars; resonance peaks flagged (VFA risk), quiet dips flagged."""
    ceiling = max(magnitude for _, magnitude in curve)
    peak_speeds = {curve[i][0] for i in peaks}
    valley_speeds = {curve[i][0] for i in valleys}
    lines = ['  speed   vibration']
    for speed, magnitude in curve:
        bar = '#' * max(1, round(magnitude / ceiling * BAR_WIDTH))
        tag = ''
        if speed in peak_speeds:
            tag = '  <- resonance (VFA risk — avoid cruising)'
        elif speed in valley_speeds:
            tag = '  <- quiet dip'
        lines.append('  %4d   %-*s %5.0f%s' % (speed, BAR_WIDTH, bar, magnitude, tag))
    return lines


def quieter_alternatives(curve: 'list[tuple[int, float]]', target: int,
                         window: int = NEAR_WINDOW, margin: float = QUIETER_MARGIN):
    """For a target print speed, return (at, below, above): the nearest sampled point and the
    quietest speed within `window` on each side that runs at least `margin` quieter. Each is a
    (speed, magnitude) pair or None. Answers "is my print speed on a bump, and what's quieter?"."""
    at = min(curve, key=lambda point: abs(point[0] - target))
    limit = at[1] * (1 - margin)
    below = [p for p in curve if at[0] - window <= p[0] < at[0] and p[1] <= limit]
    above = [p for p in curve if at[0] < p[0] <= at[0] + window and p[1] <= limit]
    best = lambda points: min(points, key=lambda p: p[1]) if points else None
    return at, best(below), best(above)


def speed_advice(hw, curve: list, target: int) -> tuple[str, str]:
    """Report the nearest measured speed. Never extrapolate past the measured range."""
    at, below, above = quieter_alternatives(curve, target)
    low, high = curve[0][0], curve[-1][0]
    print('Motor %s only. Speeds are in mm/s.' % hw.motor)
    if coupled_xy(hw.kinematics):
        print('A straight X or Y move at %d mm/s drives both belts at %d mm/s. '
              'At 45 degrees one belt runs at %.1f mm/s and the other stops. '
              'The active belt depends on which diagonal you print.'
              % (target, target, target * math.sqrt(2)))
    if not low <= target <= high:
        text = '%d outside %d-%d' % (target, low, high)
        print('%s. The nearest measurement is %d mm/s. Extend the map to check this speed.'
              % (text, at[0]))
        return text, '%s out of range' % hw.motor
    text = ('%d requested, ' % target if target != at[0] else '') + '%d measured' % at[0]
    print('%s. Vibration at %d mm/s was %.0f.' % (text, at[0], at[1]))
    options = [alt for alt in (below, above) if alt]
    if options:
        print('Quieter than %d mm/s on this motor: %s'
              % (at[0], ', '.join('%d mm/s (%.0f, %+.0f%%)' % (s, m, (m / at[1] - 1) * 100)
                                 for s, m in options)))
        speeds = '/'.join(str(s) for s, _ in options)
        text += ', quieter ' + speeds
    else:
        print('No nearby sample had at least %.0f%% lower vibration.' % (100 * QUIETER_MARGIN))
    if target != at[0]:
        short = '%s req%d at%d' % (hw.motor, target, at[0])
    elif options:
        short = '%s %d>%s' % (hw.motor, target, speeds)
    else:
        short = '%s %d measured' % (hw.motor, target)
    return text, short


def run_resonance_map(args) -> int:
    from . import groups
    completed = False
    blocked_kinematics = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        code = resonance_map(kl, args)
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


def read_map_settings(kl, hw, previous):
    """Use one live chopper for the entire sweep, even across a G28 or a resume."""
    try:
        live = live_chopper(kl, hw.stepper, hw.driver)
        stealth = live_stealth(kl, hw.stepper, hw.driver) if hw.driver.spreadcycle_switch else False
    except (KlippyError, OSError, ValueError) as failure:
        raise RunStopped('Check DUMP_TMC on %s. Cannot read the map settings (%s). Nothing moved.'
                         % (hw.stepper, failure)) from failure
    if live is None or stealth is None:
        raise RunStopped('Check DUMP_TMC on %s. Cannot confirm the map registers and mode. '
                         'Nothing moved.' % hw.stepper)
    if previous is not None and live != previous:
        raise RunStopped('Start a new dataset without DATASET=. Cannot confirm the same '
                         'live registers for this map. Nothing moved.')
    hw.baseline = live
    hw.stealth = hw.driver.spreadcycle_switch if stealth else None


def prepare_map(motion: ForceMove, previous: dict | None):
    kl, hw = motion.kl, motion.hw
    motion.preflight()
    try:
        refuse_if_printing(kl)
        # Thermal preflight enables the motors. This also lets us read the settings
        # klipper_tmc_autotune applies when a driver wakes up.
        read_map_settings(kl, hw, previous)
        motion.park()
    except PrinterBusy:
        raise  # A print that started during the temperature poll owns the motors.
    except BaseException:
        run_restore((lambda: release_gantry_if_idle(kl)) if motion_started(kl) else motion.undo_preflight)
        raise


def resonance_map(kl: Klippy, args) -> int:
    from . import groups
    args.source = 'csv' if args.csv else 'stream'
    if args.trim is None:
        args.trim = 0.25 if args.csv else 0.1

    loaded_settings = kl.settings()
    groups.refuse_generic_cartesian_xy(loaded_settings, 'map')
    refuse_multi_motor(loaded_settings, args.axis)
    hw = detect_hardware(kl, args.axis)
    motion = ForceMove(kl, hw)
    print('Driver tmc%s on %s (motor %s), accelerometer %s, kinematics %s, configured registers %s'
          % (hw.driver.name, hw.stepper, hw.motor, hw.accel_chip, hw.kinematics, hw.baseline))
    settings = report_motor_settings(hw)

    accel = args.accel or hw.max_accel / 4          # higher than find-speed: reach print speeds
    limit = motion.limit
    plan = build_speed_plan(args, accel, limit)

    n_moves = len(plan) * args.iterations * 2
    overhead = OVERHEAD_CSV_SEC if args.csv else OVERHEAD_STREAM_SEC
    eta = sum(2 * (cruise + 2 * speed / accel + overhead) * args.iterations for speed, cruise in plan)
    print('Resonance map on motor %s in spreadCycle at live registers, '
          'accel %.0f' % (hw.motor, accel))
    print('Plan: %d speeds (%d..%d step %d) -> %d moves, capture %s, ETA %dm %02ds'
          % (len(plan), plan[0][0], plan[-1][0], args.step, n_moves, args.source, eta // 60, eta % 60))
    target_path = Path(args.dataset) if args.dataset else default_datasets_dir()
    reused_moves = 0
    baseline_needed = 1
    if args.dataset and (Path(args.dataset) / 'manifest.json').exists():
        try:
            done_existing = Dataset.open(args.dataset).done_ids()
            reused_moves = len(done_existing & planned_ids(plan, args.iterations))
            if 'baseline' in done_existing:
                baseline_needed = 0
        except SystemExit:
            reused_moves = 0
    remaining_moves = max(1, n_moves - reused_moves) + baseline_needed
    storage_targets = [
        state_storage_target(),
        dataset_storage_target(target_path, moves=remaining_moves, html_report=True,
                               raw=bool(args.raw), raw_explicit=bool(args.raw),
                               measure_time=args.measure_time),
    ]
    if args.dry_run:
        require_storage(storage_targets, dry_run=True)
        return 0
    if not confirmed(args):
        return 1
    require_storage(storage_targets)

    refuse_if_printing(kl)
    if not args.csv:
        kl.subscribe_accel(hw.accel_chip)

    root = Path(args.dataset) if args.dataset else default_dataset_root(
        '%s_map_%s' % (datetime.now().strftime('%Y%m%d_%H%M%S'), args.axis))
    manifest = {
        'version': __version__,
        'created': now(),
        'mode': 'resonance-map',
        'klippy_socket': kl.path,
        'capture': args.source,
        'raw': bool(args.raw),
        'axis': args.axis,
        'stepper': hw.stepper,
        'driver': hw.driver.name,
        'motor_settings': settings,
        'accel_chip': hw.accel_chip,
        'kinematics': hw.kinematics,
        'registers': hw.baseline,
        'accel': accel,
        'measure_time': args.measure_time,
        'trim': args.trim,
        'iterations': args.iterations,
        'speeds': [speed for speed, _ in plan],
    }
    try:
        ds = Dataset.create(root, manifest)
        ds._mandatory_reserve_bytes = max(ds._mandatory_reserve_bytes,
                                          HTML_REPORT_BYTES + STATE_RESERVE_BYTES)
        stored = ds.manifest()
        check_motor_settings(stored, settings)
        # A stock-register speed scan uses the same move IDs, as does the other motor.
        for key in ('mode', 'axis', 'stepper', 'driver', 'registers', 'accel_chip', 'kinematics',
                    'accel', 'measure_time', 'trim', 'capture', 'iterations', 'speeds'):
            if (key == 'mode' or key in stored) and stored.get(key) != manifest[key]:
                raise SystemExit('start a new dataset (no DATASET=): different %s for this map' % key)
        for row in ds.records():
            if row.get('kind') == 'speed' and row.get('status') == 'ok' and not valid_move(row):
                raise SystemExit('start a new dataset without DATASET=. Invalid map reading for '
                                 + row['id'])
        done = ds.done_ids()
        planned = planned_ids(plan, args.iterations)
        resume = bool(done & planned)
        if stored.get('cleanup_complete') is False:
            raise SystemExit('Start a new dataset without DATASET=. The previous map could not '
                             'confirm the driver settings. Check DUMP_TMC before moving.')
        if resume:
            if not stored.get('scan_registers'):
                raise SystemExit('start a new dataset without DATASET=: this map did not record '
                                 'the live registers')
            print('Resuming %s: %d measurements already present' % (root, len(done)))

        started = time.time()
        screen = Screen(kl, hw.display)
        clear_state(hw.motor)
        prepare_map(motion, stored['scan_registers'] if resume else None)
        live = hw.baseline
        started_sweep = False
        hold = _SigtermHold()
        try:
            measure_baseline(hw, ds, args, done)         # the noise floor: motors still off
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            hw.settled = True
            if hw.stealth:
                print('stealthChop is active: forcing spreadCycle for the test')
            try:
                resume_after_park(kl, hw)
            except (KlippyError, OSError, ValueError) as failure:
                raise GantryUnhomed('Cannot confirm the map settings (%s). Check DUMP_TMC.'
                                    % failure) from failure
            ds.update_manifest(scan_registers=live, cleanup_complete=False)
            started_sweep = True
            print('Map registers: %s' % live)
            failed = run_sweep(hw, ds, args, plan, accel, screen, motion, done)
            hold.hold()
        except RegistersStuck as failure:
            hold.hold()
            # Map has no candidate to undo. A later successful read cannot prove
            # which registers were active during the sweep.
            raise GantryUnhomed(str(failure)) from failure
        except BaseException:
            hold.hold()
            raise
        finally:
            hold.hold()
            orig_flying = sys.exc_info()[1]
            flying = orig_flying
            detected_hot = None
            check_thermal = getattr(motion.guard, 'check_thermal', None)
            if not isinstance(flying, DriverTooHot) and check_thermal is not None:
                try:
                    check_thermal()
                except DriverTooHot as hot_now:
                    detected_hot = hot_now
                    flying = hot_now
                except BaseException:
                    pass
            pre_home = (lambda _kl: check_thermal()) if check_thermal is not None else None
            unsafe = isinstance(flying, GantryUnhomed)
            checks = []
            if hw.settled or not isinstance(orig_flying, PrinterBusy):
                checks.append(lambda: exit_spreadcycle(kl, hw))
            if hw.settled:
                checks.append(lambda: confirm_home_registers(kl, hw))
            restored = run_restore(*checks, home=kl, after=(ds.flush_raw,),
                                   before_home=pre_home,
                                   banner='Checking driver settings before homing', hold=hold,
                                   flying_override=detected_hot,
                                   orig_busy=isinstance(orig_flying, PrinterBusy))
            if detected_hot is not None:
                raise detected_hot from orig_flying
            if started_sweep and restored and not unsafe:
                if flying is None:
                    ds.update_manifest(cleanup_complete=True)
                else:
                    try:
                        ds.update_manifest(cleanup_complete=True)
                    except OSError:
                        pass

        ds.finalize_raw_state(warn=True)
        refuse_a_failed_scan(ds, hw.motor, planned)
        curve = build_curve(ds)
        if not curve:
            raise SystemExit('no successful measurements')

        path = str(root / 'report.html')
        title = 'resonance map: motor %s (%s), current registers %s' % (hw.motor, hw.stepper, live)
        if not complete_map(ds, planned) or failed:
            write_report(curve, [], 'incomplete ' + title, path, incomplete=True)
            print('Report for incomplete map: %s' % path)
            screen.final('Motor %s: incomplete resonance map. Check the log and repeat the map.'
                         % hw.motor, '%s map failed' % hw.motor)
            return 2

        # Three-point smoothing can invert alternating high and low speeds. Use the
        # same per-speed medians for the markers, the bars and the alternatives.
        magnitudes = [magnitude for _, magnitude in curve]
        peaks = find_peaks(magnitudes)
        valleys = find_valleys(magnitudes)
        write_report(curve, peaks, title, path)
    except OSError as error:
        if not is_disk_write_error(error):
            raise
        try:
            clear_state(hw.motor)
        except BaseException:
            pass
        raise RunStopped(format_disk_write_error(error, raw_hint=bool(args.raw))) from None

    print('\n=== Resonance map: motor %s @ current registers ===' % hw.motor)
    print('\n'.join(render_map(curve, peaks, valleys)))
    if peaks:
        print('\nMotor vibration peaks (possible VFA risk): %s'
              % ', '.join('%d mm/s' % curve[i][0] for i in peaks))
    if valleys:
        print('Quiet cruise speeds (dips between resonances): %s'
              % ', '.join('%d mm/s' % curve[i][0] for i in valleys))
    advice = None
    if args.print_speed:
        advice, short = speed_advice(hw, curve, args.print_speed)
    peak_speeds = [curve[i][0] for i in peaks]
    dip_speeds = [curve[i][0] for i in valleys]
    save_state(hw.motor, peak_speeds, dip_speeds, advice)   # the panel's Results shows these
    screen.final('Map %s: peaks %s · dips %s%s' % (
        hw.motor,
        ','.join(str(s) for s in peak_speeds) or '—',
        ','.join(str(s) for s in dip_speeds) or '—',
        ' · %s' % advice if advice else ''),
        # PRINT_SPEED asked a question: its answer first
        short if advice
        else fit_row('%s pk' % hw.motor, [str(s) for s in peak_speeds] or ['-']))
    print('This map shows motor vibration. Print quality also depends on the other motors, '
          'input shaping and hotend flow. Check the suggested speeds on a print.')
    print('Report: %s (done in %dm)' % (path, (time.time() - started) // 60))
    return 0
