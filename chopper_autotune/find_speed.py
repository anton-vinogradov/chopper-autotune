"""Resonance speed scan: sweep speeds with stock registers, locate vibration peaks."""
from __future__ import annotations

import statistics
import time
from collections import defaultdict
from datetime import datetime
from pathlib import Path

from . import __version__, check_results, parameters
from .collect import (OVERHEAD_CSV_SEC, OVERHEAD_STREAM_SEC, ForceMove, RunStopped, Screen,
                      _SigtermHold, _dataset_slug, check_motor_settings, confirmed,
                      default_dataset_root, detect_generic_hardware, detect_hardware,
                      enter_spreadcycle, lcd_short, measure_baseline, measure_move, motor_label,
                      now, rail_of, refuse_if_printing, refuse_live_changes, refuse_multi_motor,
                      refuse_other_motion, report_motor_settings, set_rail_fields, tell_next,
                      travel_for)
from .dataset import (Dataset, HTML_REPORT_BYTES, STATE_RESERVE_BYTES,
                      dataset_storage_target, default_datasets_dir, format_disk_write_error,
                      is_disk_write_error, require_storage, scan_id, state_storage_target,
                      valid_move)
from .klippy import Klippy, find_socket
from .peaks import find_peaks, find_valleys, recommend, smooth
from .rail import motion_for

MIN_CRUISE_SEC = 0.25


def cruise_for(speed: float, accel: float, travel_limit: float, requested: float) -> float:
    """Cruise time that keeps the whole move within the travel limit."""
    if speed <= 0:
        return 0.0
    available = (travel_limit - speed * speed / accel) / speed
    return min(requested, available)


def rising_at_edge(curve: 'list[tuple[int, float]]', max_speed: int, step: int) -> bool:
    """Only two consecutive rises into a new maximum justify extra moves."""
    return (len(curve) >= 3 and curve[-1][0] > max_speed - step
            and curve[-3][1] < curve[-2][1] < curve[-1][1]
            and curve[-1][1] > max(magnitude for _, magnitude in curve[:-1]))


def fit_max_speed(accel: float, limit: float, measure_time: float, step: int) -> int:
    """The highest scannable speed: the whole move (ramps + a MIN_CRUISE_SEC cruise) must
    still fit the travel limit."""
    speed = step
    while cruise_for(speed + step, accel, limit, measure_time) >= MIN_CRUISE_SEC:
        speed += step
    return speed


def build_speed_plan(args, accel: float, limit: float) -> 'list[tuple[int, float]]':
    """(speed, cruise) pairs whose whole move fits the travel limit, over the requested range."""
    plan = []
    for speed in range(args.min_speed, args.max_speed + 1, args.step):
        cruise = cruise_for(speed, accel, limit, args.measure_time)
        if cruise >= MIN_CRUISE_SEC:
            plan.append((speed, cruise))
    if not plan:
        raise SystemExit('no speeds fit into %.0fmm travel; lower --min-speed or raise --accel' % limit)
    if plan[-1][0] < args.max_speed:
        print('Warning: speeds above %d mm/s skipped, cruise would drop below %.2fs within %.0fmm'
              % (plan[-1][0], MIN_CRUISE_SEC, limit))
    return plan


# a curve with more holes than this is no verdict: a move a driver or the accelerometer
# failed reads as a dip, and its neighbours as a peak (#133: 95 of 102 failed)
MAX_FAILED_SHARE = 0.25


def planned_ids(plan: 'list[tuple[int, float]]', iterations: int) -> 'set[str]':
    return {scan_id(speed, iteration, direction) for speed, _ in plan
            for iteration in range(iterations) for direction in (1, -1)}


def planned_scan_moves(args, accel: float, limit: float, speed_cap: 'int | float') -> int:
    """Total moves (including rising-curve extension budget and baseline) for a fresh scan."""
    speeds = [speed for speed in range(args.min_speed, args.max_speed + 1, args.step)
              if cruise_for(speed, accel, limit, args.measure_time) >= MIN_CRUISE_SEC]
    if not speeds:
        return 2
    ceiling = min(fit_max_speed(accel, limit, args.measure_time, args.step), speed_cap)
    last = speeds[-1]
    extra = 0
    if len(speeds) >= 3 and last >= args.max_speed:
        extra = max(0, int((ceiling - last) // args.step))
    return max(1, (len(speeds) + extra) * args.iterations * 2) + 1


def refuse_a_failed_scan(ds: Dataset, motor: str, planned: 'set[str]'):
    """Name the first error of a scan whose moves failed on a large share, before any
    verdict on peaks; a few failures only reach the log. Only this run's moves count:
    a resumed dataset may hold failures of a wider range it does not measure again."""
    last = {}
    for record in ds.records():
        if record.get('kind') == 'speed' and record['id'] in planned:
            last[record['id']] = record                 # a resumed move: its latest try
    failures = [record for record in last.values() if not valid_move(record)]
    if not failures:
        return
    first = 'the first error: %s' % failures[0].get(
        'error', 'invalid reading on %s. Check sensor data and overflows' % failures[0]['id'])
    if len(failures) > MAX_FAILED_SHARE * len(last):
        raise RunStopped('motor %s: the speed scan failed on %d of %d moves; %s'
                         % (motor, len(failures), len(last), first))
    print('%d of %d scan moves failed; %s' % (len(failures), len(last), first))


def run_sweep(hw, ds: Dataset, args, plan: 'list[tuple[int, float]]', accel: float,
              screen: Screen, motion: ForceMove, done: set) -> int:
    """Measure vibration at every planned speed, both directions, into ds; return the failed
    count. Whatever chopper registers the caller left in effect are what gets measured."""
    failed = 0
    previous = scan_magnitudes(ds) if done else {}
    for index, (speed, cruise) in enumerate(plan, 1):
        travel = travel_for(speed, accel, cruise)
        magnitudes = []
        for iteration in range(args.iterations):
            for direction in (1, -1):
                mid = scan_id(speed, iteration, direction)
                if mid in done:
                    continue
                record = {'id': mid, 'kind': 'speed', 'source': args.source, 'speed': speed,
                          'cruise': round(cruise, 3), 'direction': direction,
                          'iteration': iteration, 'ts': now()}
                measure_move(hw, ds, args, record, speed, cruise, travel, direction, accel,
                             motion)
                if valid_move(record):
                    magnitudes.append(record['score']['median_magnitude'])
                else:
                    failed += 1
        if magnitudes:
            median = statistics.median(previous.get(speed, []) + magnitudes)
            print('[%d/%d] %d mm/s: median %.1f' % (index, len(plan), speed, median))
        screen.update('Chopper speed scan %d/%d' % (index, len(plan)),
                      short=lcd_short(hw.motor, 'speed %d/%d' % (index, len(plan))))
    return failed


def scan_magnitudes(ds: Dataset) -> dict:
    by_speed = defaultdict(list)
    for record in ds.records():
        if record.get('kind') == 'speed' and valid_move(record):
            by_speed[record['speed']].append(record['score']['median_magnitude'])
    return by_speed


def build_curve(ds: Dataset) -> 'list[tuple[int, float]]':
    return [(speed, statistics.median(values)) for speed, values in sorted(scan_magnitudes(ds).items())]


def write_report(curve: 'list[tuple[int, float]]', peaks: 'list[int]', title: str, path: str,
                 *, incomplete=False, scan=None, primary=None):
    import plotly.graph_objects as go
    from .html_report import write_page

    speeds = [speed for speed, _ in curve]
    magnitudes = [magnitude for _, magnitude in curve]
    lines = []
    extra = []
    if incomplete or (scan and scan.get('incomplete')):
        peaks = []
        heading = 'Incomplete measurements' if incomplete else 'Could not verify the scan'
        lines.append('Check the log and repeat the run before choosing a speed.')
    elif scan is None:
        heading = 'Current registers'
        lines.append('Peaks at %s mm/s.' % ', '.join(str(speeds[i]) for i in peaks)
                     if peaks else 'No clear resonance peak.')
    else:
        if primary is None:
            heading = 'No clear resonance peak'
            lines.append('Vibration was highest at %d mm/s on Klipper defaults.'
                         % speeds[magnitudes.index(max(magnitudes))])
        else:
            heading = 'Tuning speed · %d mm/s' % primary
            lines.append('This scan used Klipper defaults. Check other peaks before saving a Tune result.')
        for point in scan['checkpoints']:
            lines.append('%d mm/s · %s%s' % (point['speed'], point['reason'],
                                             ' (uncertain)' if point['uncertain'] else ''))
        checks = {point['speed'] for point in scan['checkpoints']} - {speeds[i] for i in peaks}
        extra = [i for i, speed in enumerate(speeds) if speed in checks]
    fig = go.Figure()
    fig.add_trace(go.Scatter(x=speeds, y=magnitudes, mode='lines+markers',
                             line_color='#087d77', name='median magnitude'))
    for indices, name, color in [(peaks, 'resonance peaks', '#bd422a'),
                                 (extra, 'additional checks', '#524bb0')]:
        if indices:
            fig.add_trace(go.Scatter(x=[speeds[i] for i in indices], y=[magnitudes[i] for i in indices],
                                     mode='markers', marker=dict(size=12, color=color), name=name))
    fig.update_layout(xaxis_title='Motor speed, mm/s', xaxis_nticks=7, yaxis_title='Median magnitude',
                      legend=dict(orientation='h', yanchor='top', y=-0.30), height=380)
    note = 'Points show the median of the available readings.'
    if not incomplete:
        note += ' Map peaks use these medians.' if scan is None else ' Peaks use the smoothed curve.'
    write_page(path, title, heading, lines, [('Vibration by speed', note, fig)])


def run_find_speed(args) -> int:
    from . import groups
    completed = False
    blocked_kinematics = False
    args._scan_mutated = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        code, peak, loudest = scan(kl, args)
        if getattr(args, 'carriage', None):
            carr = args.carriage
            if peak is not None:
                tell_next(kl, ['To tune carriage %s at its resonance speed: %s'
                               % (carr, tune_at(args.axis, peak, args, carriage=carr))])
            elif loudest is not None:
                tell_next(kl, [no_peak(carr, tune_at(args.axis, loudest, args, carriage=carr))])
        else:
            motor = motor_label(args.axis)
            if peak is not None:
                tell_next(kl, ['To tune motor %s at its resonance speed: %s'
                               % (motor, tune_at(args.axis, peak))])
            elif loudest is not None:
                tell_next(kl, [no_peak(motor, tune_at(args.axis, loudest))])
        completed = code == 0
        return code
    except (groups.GenericCartesianMotionBlocked, groups.ClassicGenericFlagsRefused):
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and not blocked_kinematics and (
                completed or getattr(args, '_scan_mutated', False)):
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=not completed)


def tune_at(axis: str, speed: int, args=None, *, carriage: 'str | None' = None) -> str:
    """CHOPPER_TUNE of the motor on `axis` (or `carriage`) at `speed`, with the other
    parameters of `args`, a CHOPPER_TUNE run, kept."""
    from .cli import command_line
    carr = carriage or getattr(args, 'carriage', None)
    if carr:
        return command_line('tune', args, carriage=carr, speed=speed)
    return command_line('tune', args, axis=axis, speed=speed)


def no_peak(motor: str, tune: str, first: str = '') -> str:
    """The motor first: a 16-character LCD row shows 'FAIL A: no clear' (failure_display).
    first: a sentence on what to do before the tune."""
    return '%s: no clear resonance peak. %sTune where motor %s vibrates most: %s' % (
        motor, first and first + ' ', motor, tune)


def _scan_issues(ds: Dataset):
    try:
        return check_results.summarize(ds.root)['issues']
    except ValueError as error:
        raise SystemExit('Cannot check the scan (%s). Start a new dataset without DATASET=.' % error)


def _resume_plan(ds: Dataset, manifest: dict, plan: list, ceiling: int):
    """Complete every speed already committed to the manifest before another extension."""
    try:
        saved = check_results.read_manifest(ds.root)
    except ValueError as error:
        raise SystemExit('Cannot resume the scan (%s). Start a new dataset without DATASET=.' % error)
    if saved.get('mode') == 'resonance-map':
        raise SystemExit('start a new dataset without DATASET=: CHOPPER_FIND_SPEED uses stock '
                         'registers. Only CHOPPER_MAP can resume this map')
    refuse_other_motion(saved, manifest)
    check_motor_settings(saved, manifest['motor_settings'])
    for key in ('mode', 'axis', 'group_key', 'carriage', 'driver', 'iterations', 'autotune_goals',
                'stepper', 'scan_registers', 'accel_chip', 'kinematics', 'accel', 'measure_time',
                'trim', 'capture', 'initial_speeds', 'scan_step', 'travel_limit', 'head_accel',
                'vector'):
        if (key not in saved
                and key not in ('mode', 'axis', 'group_key', 'carriage', 'driver', 'iterations',
                                'autotune_goals')):
            continue  # Older scans did not record every setting.
        if saved.get(key) != manifest.get(key):
            raise SystemExit('start a new dataset without DATASET=: different %s for this scan' % key)
    speeds = saved.get('speeds')
    initial = manifest['initial_speeds']
    step = manifest['scan_step']
    if (not isinstance(speeds, list) or speeds[:len(initial)] != initial
            or any(type(v) is not int or v != initial[0] + i * step
                   for i, v in enumerate(speeds))
            or (len(speeds) > len(initial)
                and ('initial_speeds' not in saved or speeds[-1] > ceiling))):
        raise SystemExit('start a new dataset without DATASET=: the saved speeds do not fit '
                         'this scan or its motion limits')
    if ds.records_path.exists():
        problems = set(_scan_issues(ds)) - {'missing', 'failed', 'overflow_flags'}
        if problems:
            raise SystemExit('start a new dataset without DATASET=: invalid scan (%s)'
                             % ', '.join(sorted(problems)))
    plan.extend((v, cruise_for(v, manifest['accel'], manifest['travel_limit'], manifest['measure_time']))
                for v in speeds[len(initial):])


def _scan_complete(ds: Dataset) -> bool:
    issues = _scan_issues(ds)
    if issues:
        print('Incomplete scan (%s). No speed recommended.' % ', '.join(issues))
    return not issues


def scan(kl: Klippy, args, popup: bool = True, *,
         generic_plan=None) -> 'tuple[int, int | None, int | None]':
    """(exit code, the resonance speed to tune at, the speed that vibrates most): None
    for a speed not found, both None for a dry run, an abort or an incomplete scan."""
    from . import groups
    parameters.check_scan(args)
    args.source = 'csv' if args.csv else 'stream'
    if args.trim is None:
        args.trim = 0.25 if args.csv else 0.1

    loaded_settings = kl.settings()
    groups.refuse_classic_generic_flags(loaded_settings, args)
    if groups.is_generic_cartesian(loaded_settings):
        groups.reject_generic_moonraker_url_secrets(getattr(args, 'url', None))
        if getattr(args, 'dataset', None) and (Path(args.dataset) / 'manifest.json').exists():
            try:
                prev_man = check_results.read_manifest(Path(args.dataset))
            except ValueError:
                prev_man = {}
            url_why = groups.generic_moonraker_url_mismatch(
                prev_man, getattr(args, 'url', None), action='CHOPPER_FIND_SPEED'
            )
            if url_why:
                raise groups.GenericCartesianMotionBlocked(url_why)
        plan_ctx = generic_plan or groups.resolve_generic_cartesian_targets(
            kl, loaded_settings, args, command='find-speed', allow_multiple=False
        )
        if not args.dry_run and not getattr(args, '_for_demo', False):
            groups.verify_generic_klippy_moonraker_match(
                kl,
                getattr(args, 'url', None),
                socket_arg=getattr(args, 'socket', None),
            )
        target = plan_ctx.targets[0]
        args.axis = target.axis
        hw = detect_generic_hardware(kl, loaded_settings, plan_ctx, target)
    else:
        refuse_multi_motor(loaded_settings, args.axis, rails=True)
        hw = rail_of(detect_hardware(kl, args.axis))
    motion = motion_for(kl, hw, args)
    print('Driver tmc%s on %s (motor %s), accelerometer %s, kinematics %s, registers %s'
          % (hw.driver.name, hw.stepper, hw.motor, hw.accel_chip, hw.kinematics, hw.baseline))
    settings = report_motor_settings(hw)

    accel = motion.accel(args.accel, args.max_speed, args.measure_time)
    limit = motion.limit
    try:
        plan = build_speed_plan(args, accel, limit)
    except SystemExit as exc:
        if hw.carriage:
            raise groups.GenericCartesianMotionBlocked(exc.code) from None
        raise
    # how far a curve still rising at the top may extend the scan: as far as the travel
    # allows, and on a rail no faster than G1 runs (max_velocity cuts a move silently)
    ceiling = min(fit_max_speed(accel, limit, args.measure_time, args.step), motion.speed_cap)
    initial_speeds = [speed for speed, _ in plan]
    manifest = {
        'version': __version__,
        'created': now(),
        'klippy_socket': str(kl.path),
        'mode': 'find-speed',
        'capture': args.source,
        'raw': bool(args.raw),
        'axis': args.axis,
        'stepper': hw.stepper,
        'driver': hw.driver.name,
        'motor_settings': settings,
        'accel_chip': hw.accel_chip,
        'kinematics': hw.kinematics,
        'registers': hw.baseline,
        'scan_registers': hw.driver.default.fields(),
        'accel': accel,
        'measure_time': args.measure_time,
        'trim': args.trim,
        'iterations': args.iterations,
        'initial_speeds': initial_speeds,
        'scan_step': args.step,
        'travel_limit': limit,
        'speeds': initial_speeds,
        **motion.manifest_fields(),
    }
    if any(drive.autotune is not None for drive in hw.rail):
        manifest['autotune_goals'] = {drive.stepper: drive.autotune for drive in hw.rail}
    if args.dataset and (Path(args.dataset) / 'manifest.json').exists():
        _resume_plan(Dataset.open(args.dataset), manifest, plan, ceiling)
    last = plan[-1][0]
    extra = 0
    if len(plan) >= 3 and last >= args.max_speed:
        extra = max(0, (ceiling - last) // args.step)
    ceiling = last + extra * args.step
    motion.plan([(speed, travel_for(speed, accel, cruise)) for speed, cruise in plan],
                ceiling if extra else None)

    n_moves = len(plan) * args.iterations * 2
    overhead = OVERHEAD_CSV_SEC if args.csv else OVERHEAD_STREAM_SEC
    eta = sum(2 * (cruise + 2 * speed / accel + overhead) * args.iterations for speed, cruise in plan)
    print('Plan: %d speeds (%d..%d step %d) -> %d moves, capture %s, ETA %dm %02ds'
          % (len(plan), plan[0][0], plan[-1][0], args.step, n_moves, args.source,
             eta // 60, eta % 60))
    if extra:
        print('A rising curve without a peak may add up to %d additional moves through %d mm/s.'
              % (extra * args.iterations * 2, ceiling))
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
    remaining_moves = max(1, n_moves + extra * args.iterations * 2 - reused_moves) + baseline_needed
    prior_motion = bool(getattr(args, '_prior_motion', False))
    storage_targets = [
        state_storage_target(),
        dataset_storage_target(target_path, moves=remaining_moves, html_report=True,
                               raw=bool(args.raw), raw_explicit=bool(args.raw),
                               measure_time=args.measure_time),
    ]
    if args.dry_run:
        require_storage(storage_targets, dry_run=True, prior_motion=prior_motion)
        return 0, None, None
    if not confirmed(args):
        return 1, None, None
    require_storage(storage_targets, prior_motion=prior_motion)

    refuse_if_printing(kl)
    refuse_live_changes(kl, hw)
    on_ready = getattr(args, '_on_motion_ready', None)
    if callable(on_ready):
        on_ready()
    if not args.csv:
        kl.subscribe_accel(hw.accel_chip)

    root = Path(args.dataset) if args.dataset else default_dataset_root(
        '%s_speed_%s' % (datetime.now().strftime('%Y%m%d_%H%M%S'), _dataset_slug(hw, args.axis)))
    if not args.dataset and (root / 'manifest.json').exists():
        raise SystemExit('a scan already exists here. Retry in a new dataset')
    try:
        args._scan_mutated = True
        ds = Dataset.create(root, dict(manifest, klippy_socket=kl.path))
        ds._mandatory_reserve_bytes = max(ds._mandatory_reserve_bytes,
                                          HTML_REPORT_BYTES + STATE_RESERVE_BYTES)
        done = ds.done_ids()
        if done:
            print('Resuming %s: %d measurements already present' % (root, len(done)))

        # Screen asks Klipper first: a Stop there must not land between a rail's prepare and
        # the way back
        screen = Screen(kl, hw.display, popup)
        planned = planned_ids(plan, args.iterations)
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
            # scan with the stock chopper: a well-tuned config suppresses the very resonance
            # peaks the scan is looking for (measured: 897 vs 2676 at the same speed)
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            set_rail_fields(kl, hw, hw.driver.default.fields())
            print('Scanning with Klipper default registers %s — the current tuning would mask the peaks'
                  % hw.driver.default.label())
            failed = run_sweep(hw, ds, args, plan, accel, screen, motion, done)
            curve = build_curve(ds)
            peaks = find_peaks(smooth([magnitude for _, magnitude in curve])) if curve else []
            # a curve still rising at the range edge means the peak is clipped, not absent
            # (measured: after a belt re-tension the resonance moved past the default 120) —
            # extend the scan upward as far as the axis allows instead of aborting the tune
            while not failed:
                if not _scan_complete(ds):
                    failed = 1
                    break
                if peaks or last >= ceiling or not rising_at_edge(curve, last, args.step):
                    break
                new_max = min(ceiling, last + args.step * max(4, 40 // args.step))
                print('The curve is still rising at %d mm/s — extending the scan to %d'
                      % (last, new_max))
                extension = [(v, cruise_for(v, accel, limit, args.measure_time))
                             for v in range(last + args.step, new_max + 1, args.step)]
                planned |= planned_ids(extension, args.iterations)
                plan.extend(extension)
                ds.update_manifest(initial_speeds=initial_speeds, scan_step=args.step, travel_limit=limit,
                                   speeds=[v for v, _ in plan])
                last = new_max
                failed += run_sweep(hw, ds, args, extension, accel, screen, motion, done)
                curve = build_curve(ds)
                peaks = find_peaks(smooth([magnitude for _, magnitude in curve]))
            hold.hold()
        except BaseException:
            hold.hold()
            raise
        finally:
            hold.hold()
            restored = motion.restore(ds.flush_raw, banner='Restoring registers, homing', hold=hold)

        if not restored:
            return 2, None, None
        ds.finalize_raw_state(warn=True)
        refuse_a_failed_scan(ds, hw.motor, planned)
        if not curve:
            raise SystemExit('no successful measurements')

        path = str(root / 'report.html')
        title = 'resonance scan: motor %s (%s), %s' % (hw.motor, hw.stepper, args.source)
        context = None
        recommended = None
        if not failed:
            from .verify import scan_context
            args.completed_scan = root
            recommended = recommend(curve, peaks)
            context = scan_context(
                args.axis, args, recommended,
                group_key=hw.group_key if hw.carriage else None,
            )
        write_report(curve, peaks, ('incomplete ' if failed else '') + title, path,
                     incomplete=failed, scan=context, primary=recommended)
        print('Done in %dm: report %s' % ((time.time() - started) // 60, path))
    except OSError as error:
        if not is_disk_write_error(error):
            raise
        args.completed_scan = None
        raise RunStopped(format_disk_write_error(error, raw_hint=bool(args.raw))) from None
    if failed:
        # TUNE and DEMO announce their own failure when this scan was a stage.
        if popup:
            screen.final('Motor %s: incomplete speed scan. Check the log and repeat the scan.'
                         % hw.motor, lcd_short(hw.motor, 'scan failed'))
        return 2, None, None

    top = max(curve, key=lambda point: point[1])
    if recommended is not None:
        print('Resonance peaks: %s'
              % ', '.join('%d mm/s (magnitude %.0f)' % curve[i] for i in peaks))
        screen.final('Chopper: resonance %d mm/s' % recommended,
                     lcd_short(hw.motor, 'peak %d mm/s' % recommended))
    else:
        if peaks:
            print('The peaks inside the scan are too weak compared with the edge. No speed recommended.')
        print('Highest magnitude %.0f at %d mm/s' % (top[1], top[0]))
    return 0, recommended, top[0]
