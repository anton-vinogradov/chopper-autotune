"""One-command pipeline: resonance speed scan + register descent per motor, optional save.

The first motor's winner seeds the second search. Automatic saving requires
a clear gain in both directions and no other peaks left to check.
"""
from __future__ import annotations

from dataclasses import fields, replace
import os
from pathlib import Path

from . import jobs, parameters, review, tmc, verify
from .cli import command_line
from .collect import (BACK_TO_BACK_ROUNDS, MAX_VALIDATE_ROUNDS, VALIDATE_EXTRA_ITERATIONS,
                      Screen, _log_restore, autotune_advice, autotune_carry_over_block,
                      autotune_goal, autotune_manages, autotune_start_refusal, collect,
                      detect_generic_hardware, detect_hardware, driver_of, fit_row, lcd_short,
                      motor_label, planned_moves, rail_of, rail_snippet, rail_steppers, rail_twins,
                      refuse_autotune_save, refuse_if_printing, refuse_live_changes,
                      refuse_multi_motor, refuse_nothing_to_try, run_motors, save_command,
                      tell_next, worth_saving)
from .dataset import (Dataset, dataset_storage_target, default_datasets_dir, measured_steppers,
                      require_storage, state_storage_target, validation_incomplete)
from .find_speed import no_peak, planned_scan_moves, scan, tune_at
from .klippy import Klippy, find_socket
from .moonraker import Moonraker
from .rail import motion_for, rails_first, refuse_rail_run, resync_first

DRY_RUN_SPEED = 60


def sub_args(args, argv: 'list[str]'):
    """Build sub-command args through the real parser, so defaults live in one place."""
    from .cli import build_parser
    # a stage never asks to proceed, even at a terminal: TUNE and DEMO, which run the
    # stages, ask nothing themselves
    argv.append('--yes')
    if getattr(args, 'chip', None) is not None:
        argv += ['--chip', args.chip]
    if getattr(args, 'socket', None) is not None:
        argv += ['--socket', args.socket]
    if getattr(args, 'url', None) is not None:
        argv += ['--url', args.url]
    if args.accel is not None:
        argv += ['--accel', str(args.accel)]
    if args.raw is not None:
        argv.append('--raw' if args.raw else '--no-raw')
    for flag, enabled in (('--csv', args.csv), ('--dry-run', args.dry_run)):
        if enabled:
            argv.append(flag)
    return build_parser().parse_args(argv)


def scan_args(args, axis: str, *, carriage: 'str | None' = None):
    if carriage:
        return sub_args(args, ['find-speed', '--carriage', carriage])
    return sub_args(args, ['find-speed', '--axis', axis])


def collect_args(args, axis: str, speed: int, seed_from: 'str | None',
                 *, carriage: 'str | None' = None):
    target_flags = ['--carriage', carriage] if carriage else ['--axis', axis]
    argv = ['collect', *target_flags, '--speed', str(speed), '--search', 'descent',
            '--iterations', str(args.iterations)]
    for flag, value in (('--audible-khz', args.audible_khz), ('--audible-weight', args.audible_weight)):
        if value is not None:
            argv += [flag, repr(value)]
    if args.skip_audible:
        argv.append('--skip-audible')
    if seed_from:
        argv += ['--seed-from', seed_from]
    search = sub_args(args, argv)
    search.for_tune = True
    if getattr(args, 'url', None):
        search.url = args.url
    for field in fields(tmc.Space):
        setattr(search, field.name, getattr(args, field.name))
    return search


def winner_of(root: str, args=None) -> 'tuple[dict, tmc.Chopper]':
    """The motor's result in a dataset: the winner its run recorded, unless the hearing
    (the command line's, then the run's) skips it; else a re-rank with that hearing and
    the run's ranges."""
    from .analyze import aggregate, rank, require_winner_data, validation_advice
    ds = Dataset.open(root)
    manifest = ds.manifest()
    if validation_incomplete(manifest):
        raise SystemExit(validation_advice(ds.root, manifest))
    saved = manifest.get('winner')
    driver = tmc.DRIVERS[manifest['driver']]
    hearing = tmc.Hearing.of(args, manifest)
    if saved:
        # the validated recommendation recorded by the run; a full re-rank could
        # instead surface an unvalidated lucky combo (winner's curse)
        winner = tmc.Chopper(saved['tbl'], saved['toff'], saved['hstrt'], saved['hend'],
                             saved.get('tpfd'))
        if tmc.validate(winner, driver) is None:
            require_winner_data(ds, manifest)
            if not hearing.skips(winner, driver):
                return manifest, winner
            print('The winner recorded in %s, %s, runs below %g kHz (SKIP_AUDIBLE): '
                  'taking the best inaudible combo instead'
                  % (ds.root.name, winner.label(), hearing.limit_hz / 1000))
    aggregates = aggregate(ds, False, manifest.get('trim') or 0.1)
    ranked = rank(aggregates, driver, hearing, tmc.Space.recorded(manifest))
    if not ranked and aggregates and hearing.skip:
        # the action first: the display shows its first characters (failure_display)
        raise SystemExit('re-run CHOPPER_TUNE with AUDIBLE_KHZ=%g: SKIP_AUDIBLE skips all of %s'
                         % (hearing.limit_hz / 1000, ds.root.name))
    if not ranked:
        raise SystemExit('no successful measurements in %s' % root)
    return manifest, ranked[0]['chopper']


def autosave_review(changed: list[dict], scans: dict) -> tuple[str, list[str]]:
    """Return one decision for the batch and separate preview commands for eligible motors."""
    reasons, previews = [], []
    for run in changed:
        axis = run['axis']
        motor = motor_label(axis)
        reason = review.autosave_reason(run['tune_comparison'])
        if reason:
            reasons.append('Motor %s — %s.' % (motor, reason))
        scan = scans[axis]
        if scan.get('incomplete'):
            reasons.append('Motor %s — could not confirm the scan results. Repeat Tune.' % motor)
            continue
        if any(point['speed'] == run['speeds'][0] and point.get('uncertain')
               for point in scan['checkpoints']):
            reasons.append('Motor %s — the peak at %d mm/s is uncertain.' % (motor, run['speeds'][0]))
        extra = [str(point['speed']) for point in scan['checkpoints']
                 if point['speed'] != run['speeds'][0]]
        if extra:
            reasons.append('Motor %s — Tune found other peaks at %s mm/s.' % (motor, ', '.join(extra)))
            if run.get('verification') and verify.supports_xy_drivers(run['verification']['edges']):
                previews.append('Preview before saving: ' + command_line('verify', axis=axis))
    if not reasons:
        return '', []
    warning = 'No motors saved. ' + ' '.join(reasons) + ' Keep your settings or review the result.'
    return warning, previews


def _tunable_free_axis(settings: dict, axis: str, managed: 'list[str]') -> bool:
    if managed:
        return False
    drivers = [driver_of(settings, s) for s in rail_steppers(settings, axis)]
    return bool(drivers) and all(drivers) and len(set(drivers)) == 1


def _check_tune_storage(kl: Klippy, args, settings: dict, axes: 'list[str]'):
    from .search import descent_budget
    base = default_datasets_dir()
    targets = [state_storage_target()]
    raw_on = bool(args.raw)
    has_printer_geometry = (
        isinstance(settings.get('printer'), dict)
        and 'max_accel' in settings['printer']
        and all(isinstance(settings.get('stepper_' + ax), dict)
                and settings['stepper_' + ax].get('position_max') is not None
                for ax in ('x', 'y'))
    )
    for axis in axes:
        name = driver_of(settings, 'stepper_' + axis)
        hw = None
        motion = None
        if name in tmc.DRIVERS and has_printer_geometry:
            hw = rail_of(detect_hardware(kl, axis, accel=False))
            motion = motion_for(kl, hw, args)
            driver = hw.driver
        else:
            driver = tmc.DRIVERS[name] if name in tmc.DRIVERS else tmc.DRIVERS['2209']
        if args.speed is None:
            sweep = scan_args(args, axis)
            if motion is not None:
                scan_accel = motion.accel(sweep.accel, sweep.max_speed, sweep.measure_time)
                scan_moves = planned_scan_moves(sweep, scan_accel, motion.limit, motion.speed_cap)
            else:
                n_speeds = max(1, (sweep.max_speed - sweep.min_speed) // max(1, sweep.step) + 1)
                scan_moves = n_speeds * sweep.iterations * 2 + 1
            targets.append(dataset_storage_target(
                base, moves=scan_moves, html_report=True,
                raw=raw_on, raw_explicit=raw_on, measure_time=sweep.measure_time))
        est_speed = args.speed or DRY_RUN_SPEED
        search = collect_args(args, axis, est_speed, None)
        space = tmc.Space.of(search, driver)
        hearing = tmc.Hearing.of(search)
        candidates = max(1, descent_budget(driver, space, hearing=hearing))
        if hw is not None:
            search_moves = planned_moves(hw, search, candidates, [est_speed]) + 1
        else:
            iterations = candidates * search.iterations
            if search.validate:
                iterations += (min(candidates, MAX_VALIDATE_ROUNDS * search.validate)
                               * VALIDATE_EXTRA_ITERATIONS)
                iterations += min(candidates, 3) * BACK_TO_BACK_ROUNDS
            search_moves = iterations * 2 + 1
        targets.append(dataset_storage_target(
            base, moves=search_moves, html_report=False,
            raw=raw_on, raw_explicit=raw_on, measure_time=search.measure_time))
    require_storage(targets, dry_run=args.dry_run)


def check_second_motor(kl, axis):
    # Scan and Collect check their own motor. Check the second one too before
    # the first motor homes the gantry or changes any registers.
    refuse_if_printing(kl)
    refuse_live_changes(kl, rail_of(detect_hardware(kl, axis)))


def _check_generic_tune_storage(kl: Klippy, args, settings: dict, plan_ctx):
    from .search import descent_budget
    base = default_datasets_dir()
    targets = [state_storage_target()]
    raw_on = bool(args.raw)
    for target in plan_ctx.targets:
        sub_plan = replace(plan_ctx, targets=(target,))
        hw = detect_generic_hardware(kl, settings, sub_plan, target, accel=False)
        motion = motion_for(kl, hw, args)
        driver = hw.driver
        if args.speed is None:
            sweep = scan_args(args, target.axis, carriage=target.carriage)
            scan_accel = motion.accel(sweep.accel, sweep.max_speed, sweep.measure_time)
            scan_moves = planned_scan_moves(sweep, scan_accel, motion.limit, motion.speed_cap)
            targets.append(dataset_storage_target(
                base, moves=scan_moves, html_report=True,
                raw=raw_on, raw_explicit=raw_on, measure_time=sweep.measure_time))
        est_speed = args.speed or DRY_RUN_SPEED
        search = collect_args(args, target.axis, est_speed, None, carriage=target.carriage)
        space = tmc.Space.of(search, driver)
        hearing = tmc.Hearing.of(search)
        candidates = max(1, descent_budget(driver, space, hearing=hearing))
        search_moves = planned_moves(hw, search, candidates, [est_speed]) + 1
        targets.append(dataset_storage_target(
            base, moves=search_moves, html_report=False,
            raw=raw_on, raw_explicit=raw_on, measure_time=search.measure_time))
    require_storage(targets, dry_run=args.dry_run)


def record_completed_tune(runs, settings):
    """Only mark motors whose comparison completed, including an unchanged winner."""
    from . import dataset
    path = dataset.RESULTS_HOME / 'state.json'
    state = dataset.load_json(path)
    updates = {}
    for run in runs:
        key = run.get('group_key') or run['axis']
        entry = state.get(key)
        measured = dataset.recorded_motor_settings(run)
        if isinstance(entry, dict) and entry.get('regs') and measured:
            profiles = {name: dict(values, autotune=autotune_goal(settings, name))
                        for name, values in measured.items()}
            updates[key] = dict(entry, tune=dict(driver=run['driver'], settings=profiles))
    if updates:
        dataset.save_json(path, updates, merge=True)


def _read_generic_cartesian_context(kl: Klippy) -> 'tuple[dict, dict]':
    """Best-effort read-only query of raw configfile.config and live dual_carriage status."""
    if not hasattr(kl, 'request'):
        return {}, {}
    try:
        result = kl.request('objects/query', {
            'objects': {'configfile': ['config'], 'dual_carriage': None},
        })
    except Exception:
        return {}, {}
    status = result.get('status') if isinstance(result, dict) else None
    if not isinstance(status, dict):
        return {}, {}
    cf = status.get('configfile')
    raw = cf.get('config') if isinstance(cf, dict) else None
    dc = status.get('dual_carriage')
    live = {'dual_carriage': dc} if isinstance(dc, dict) else {}
    return (raw if isinstance(raw, dict) else {}), live


def _run_generic_tune_targets(
        kl: Klippy, args, settings: dict, plan_ctx, *, on_before_mutate=None
) -> 'tuple[int, list, list[str], str, list[str]]':
    """Execute dry-run or live Tune sequentially across resolved generic_cartesian targets."""
    refuse_rail_run(kl, args.csv, args.dry_run)
    hws = []
    for target in plan_ctx.targets:
        sub_plan = replace(plan_ctx, targets=(target,))
        hw = detect_generic_hardware(kl, settings, sub_plan, target)
        hws.append((target, sub_plan, hw))
        search = collect_args(args, target.axis, 1, None, carriage=target.carriage)
        refuse_nothing_to_try(hw.driver, tmc.Space.of(search, hw.driver), tmc.Hearing.of(search))

    if not getattr(args, 'allow_autotune', False):
        allow_preview = command_line('tune', args, allow_autotune=True, dry_run=True)
        allow_cmd = command_line('tune', args, allow_autotune=True, dry_run=False)
        motion_warn = 'Tune homes and moves immediately; clear the bed and stay with the printer'
        for target, _sub_plan, hw in hws:
            managed = [d.stepper for d in hw.rail if d.autotune is not None]
            if not managed:
                continue
            if args.dry_run:
                print('Note (carriage %s): %s' % (
                    target.carriage, autotune_advice(settings, hw.driver.name, *managed)))
                block = autotune_carry_over_block(settings, hw.driver.name, *managed)
                if block:
                    print(block)
                print('Preview unsaved measurement: %s' % allow_preview)
                print('To measure without saving (%s): %s' % (motion_warn, allow_cmd))
            else:
                raise SystemExit(autotune_start_refusal(
                    hw.driver.name, *managed, settings=settings,
                    allow_preview=allow_preview, allow_command=allow_cmd,
                    action_warning=motion_warn))
    elif args.dry_run:
        live_cmd = command_line('tune', args, dry_run=False)
        print('Note: ALLOW_AUTOTUNE=1 measures without saving. Running without DRY_RUN=1 '
              'homes and moves immediately (clear the bed and stay with the printer): %s'
              % live_cmd)

    from . import groups
    from .collect import fit_measure_time
    from .find_speed import build_speed_plan
    from .rail import refuse_cut

    for target, _sub_plan, hw in hws:
        if args.speed is not None:
            preview_search = collect_args(
                args, target.axis, args.speed, None, carriage=target.carriage
            )
            preview_motion = motion_for(kl, hw, preview_search)
            preview_accel = preview_motion.accel(
                preview_search.accel, args.speed, preview_search.measure_time
            )
            try:
                refuse_cut(preview_motion.caps, args.speed, 'carriage ' + target.carriage)
                fit_measure_time(
                    [args.speed],
                    preview_accel,
                    preview_motion.limit,
                    preview_search.measure_time,
                    keep_limit=True,
                )
            except SystemExit as exc:
                raise groups.GenericCartesianMotionBlocked(exc.code) from None
        else:
            preview_sweep = scan_args(args, target.axis, carriage=target.carriage)
            preview_motion = motion_for(kl, hw, preview_sweep)
            preview_accel = preview_motion.accel(
                preview_sweep.accel, preview_sweep.max_speed, preview_sweep.measure_time
            )
            try:
                preview_plan = build_speed_plan(
                    preview_sweep, preview_accel, preview_motion.limit
                )
                refuse_cut(
                    preview_motion.caps,
                    max(s for s, _ in preview_plan),
                    'carriage ' + target.carriage,
                )
            except SystemExit as exc:
                raise groups.GenericCartesianMotionBlocked(exc.code) from None

    _check_generic_tune_storage(kl, args, settings, plan_ctx)
    if not args.dry_run:
        refuse_if_printing(kl)
        for _target, _sub_plan, hw in hws:
            refuse_live_changes(kl, hw)
    if not args.dry_run and callable(on_before_mutate):
        on_before_mutate()
    raw_notice = (
        'Raw sample storage: on (NO_RAW=0) for both the speed scan and register search.'
        if args.raw else
        'Raw sample storage: off by default (NO_RAW=1); RECOMPUTE=1 will be unavailable '
        'for this run. Add NO_RAW=0 to record raw.sqlite3 on both stages.'
    )
    print(raw_notice)
    screen = Screen(kl, True)
    notice_sent = False

    def announce_raw_before_motion():
        nonlocal notice_sent
        if not notice_sent and not args.dry_run and not os.environ.get('CHOPPER_SYNC'):
            notice_sent = True
            screen.tell(raw_notice)

    def incomplete(carriage: str, stage: str):
        text = ('Tune incomplete on carriage %s during %s. No settings saved. '
                'Check tune.log and repeat the run.' % (carriage, stage))
        _log_restore(text)
        screen.final(text, lcd_short(carriage, 'incomplete'))

    winners = []
    unpeaked = []
    scans = {}
    seed_root = None
    seed_driver = None
    prior_motion = False

    for target, sub_plan, hw in hws:
        jobs.raise_if_stopped()
        print('=== Carriage %s (%s) ===' % (target.carriage, target.group.group_key))
        speed = args.speed
        sweep = None
        if speed is None:
            sweep = scan_args(args, target.axis, carriage=target.carriage)
            sweep._prior_motion = prior_motion
            sweep._on_motion_ready = announce_raw_before_motion
            code, recommended, loudest = scan(kl, sweep, popup=False, generic_plan=sub_plan)
            if not args.dry_run:
                prior_motion = True
            jobs.raise_if_stopped()
            if code:
                incomplete(target.carriage, 'the speed scan')
                return code, [], unpeaked, '', []
            if args.dry_run:
                print('(descent plan below assumes SPEED=%d until the scan runs)' % DRY_RUN_SPEED)
                recommended = DRY_RUN_SPEED
            elif recommended is None:
                unpeaked.append(no_peak(
                    target.carriage,
                    tune_at(target.axis, loudest, args, carriage=target.carriage),
                ))
                continue
            speed = recommended
        eff_seed = seed_root if seed_driver == hw.driver.name else None
        search = collect_args(args, target.axis, speed, eff_seed, carriage=target.carriage)
        search._prior_motion = prior_motion
        search._on_motion_ready = announce_raw_before_motion
        if not args.dry_run:
            scans[target.group.group_key] = verify.scan_context(
                target.axis, sweep, speed, group_key=target.group.group_key
            )
            search.tune_scan = scans[target.group.group_key]
        code, root = collect(
            kl, search, popup=False, settings=settings, generic_plan=sub_plan
        )
        if not args.dry_run:
            prior_motion = True
        jobs.raise_if_stopped()
        if code:
            incomplete(target.carriage, 'the register search')
            return code, [], unpeaked, '', []
        if root:
            winners.append(winner_of(root, args))
            seed_root = root
            seed_driver = hw.driver.name

    jobs.raise_if_stopped()
    if unpeaked and not winners:
        raise SystemExit(unpeaked.pop())
    if args.dry_run or not winners:
        return 0, winners, unpeaked, '', []

    runs = [manifest for manifest, _ in winners]
    checked = [run for run in runs if review.compared(run)]
    changed = worth_saving(settings, checked, Moonraker(args.url))
    lines = [
        review.result_line(run, 'Carriage ' + run['carriage'], autotune_manages(settings, run))
        for run in runs
    ]
    unchanged = {
        run['group_key']: run['winner']
        for run in checked
        if run['winner'] == run['tune_comparison']['current']
    }
    pending = [run for run in changed if run['group_key'] in unchanged]
    if pending:
        reason = ('Check config edits pending restart for %s before tuning again'
                  % run_motors(pending))
        lines.append(reason)
        print(reason)
        changed = checked = []
        unchanged = {}

    target_by_key = {t.group.group_key: t for t, _sub, _hw in hws}
    previews = []
    for run in changed:
        sc = scans.get(run['group_key']) or {}
        extra = [str(p['speed']) for p in sc.get('checkpoints', ()) if p['speed'] != run['speeds'][0]]
        if extra:
            verify_kw = {'carriage': run['carriage']}
            tgt = target_by_key.get(run['group_key'])
            need_chip = bool(
                getattr(args, 'chip', None)
                or run.get('peer_carriages')
                or (
                    tgt is not None
                    and (
                        tgt.group.sensor.status != 'config_only'
                        or tgt.group.sensor.case_unconfirmed
                    )
                )
            )
            if need_chip and run.get('accel_chip'):
                verify_kw['chip'] = run['accel_chip']
            raw_sock = getattr(args, 'socket', None) or run.get('explicit_socket')
            if isinstance(raw_sock, str) and raw_sock.strip():
                verify_kw['socket'] = raw_sock.strip()
            norm_url = groups.normalize_moonraker_url(getattr(args, 'url', None))
            if norm_url != groups.DEFAULT_MOONRAKER_URL:
                verify_kw['url'] = norm_url
            previews.append('Other peaks on carriage %s (%s mm/s) — preview check before saving: %s'
                            % (run['carriage'], ', '.join(extra),
                               command_line('verify', **verify_kw)))
    token = review.publish(
        lines, changed, unchanged, generic=True,
        moonraker_url=getattr(args, 'url', None),
    )
    instruction = ''
    tail = 'your registers stay'
    if changed:
        instruction = 'save: ' + save_command(changed, token)
        tail = 'to ' + instruction
    record_completed_tune(checked, settings)
    screen.final('Tune done: %s — %s' % (' · '.join(lines), tail),
                 fit_row('Done', [str(r['carriage']) for r in runs]))
    tell_next(kl, previews)
    return 0, winners, unpeaked, instruction, lines


def run_tune(args) -> int:
    from . import groups
    parameters.check_tune(args)
    axes = ['x', 'y'] if args.axis == 'xy' else [args.axis]
    kl = None
    unpeaked = []
    winners, roots = [], []
    scans = {}
    settings = None
    finished_try = False
    invalidated_review = False
    warning = ''
    instruction = ''
    autosave = False
    checked = []
    lines = []

    try:
        try:
            kl = Klippy(find_socket(args.socket)).connect()
            settings = kl.settings()
        except BaseException:
            if not args.dry_run:
                review.invalidate()
                invalidated_review = True
            raise
        groups.refuse_classic_generic_flags(settings, args)
        if groups.is_generic_cartesian(settings):
            groups.reject_generic_moonraker_url_secrets(getattr(args, 'url', None))
            if args.dry_run and not getattr(args, 'carriage', None):
                from .cli import is_motor_explicit
                raw_config, live_status = _read_generic_cartesian_context(kl)
                layout = groups.inspect_kinematics(settings, raw_config, live_status=live_status)
                for line in groups.format_generic_cartesian_dry_run_lines(
                        layout, settings, raw_config,
                        requested_axis=args.axis,
                        motor_explicit=is_motor_explicit(args),
                        save_requested=bool(args.save),
                        chip_requested=getattr(args, 'chip', None)):
                    print(line)
                finished_try = True
                return 0
            plan_ctx = groups.resolve_generic_cartesian_targets(
                kl, settings, args, command='tune', allow_multiple=True
            )
            if not args.dry_run:
                groups.verify_generic_klippy_moonraker_match(
                    kl,
                    getattr(args, 'url', None),
                    socket_arg=getattr(args, 'socket', None),
                    caller_mk_cls=Moonraker,
                )

            def _invalidate_generic():
                nonlocal invalidated_review
                if not args.dry_run and not invalidated_review:
                    review.invalidate(only_url=getattr(args, 'url', None))
                    invalidated_review = True

            exit_code, winners, unpeaked, instruction, lines = _run_generic_tune_targets(
                kl, args, settings, plan_ctx, on_before_mutate=_invalidate_generic
            )
            if exit_code:
                return exit_code
            changed = bool(instruction)
            finished_try = True
            from . import summary as summary_report
            if args.dry_run or not winners:
                if not args.dry_run:
                    summary_report.refresh_safely(settings, settings_source='live',
                                                  only_if_home_exists=True)
                return 0
            from .demo import gain
            print('\n=== Summary ===')
            for (manifest, combo), line in zip(winners, lines):
                print(line)
                steppers = measured_steppers(manifest)
                if autotune_manages(settings, manifest):
                    print('%s: %s\n' % (', '.join(steppers),
                                        autotune_advice(settings, manifest['driver'], *steppers)))
                    continue
                if not review.compared(manifest):
                    continue
                print(rail_snippet(tmc.DRIVERS[manifest['driver']], steppers, combo,
                                   sections=manifest.get('tmc_sections')))
                if manifest.get('kept'):
                    print('# your registers, kept: no combo was quieter in each back-to-back round')
                if manifest.get('improvement'):
                    print('# %s than Klipper defaults\n' % gain(manifest['improvement'], 1.0))
                print()
            summary_report.refresh_safely(settings, settings_source='live')
            if changed:
                print('To ' + instruction)
            return 0
        if not args.dry_run:
            review.invalidate()
            invalidated_review = True
        refuse_multi_motor(settings, args.axis, rails=True)
        if any(rail_twins(settings, axis) for axis in axes):
            # say it now, not after the other motor's tune
            refuse_rail_run(kl, args.csv, args.dry_run)
        axes = rails_first(kl, settings, axes, 'tune')
        for axis in axes:
            # say it now, not after the speed scan
            name = driver_of(settings, 'stepper_' + axis)
            if name:
                search, driver = collect_args(args, axis, 1, None), tmc.DRIVERS[name]
                refuse_nothing_to_try(driver, tmc.Space.of(search, driver), tmc.Hearing.of(search))
        if args.save:
            # say it now, not after twenty minutes of tuning
            for axis in axes:
                rail = rail_steppers(settings, axis)
                refuse_autotune_save(settings, driver_of(settings, rail[0]) or 'XXXX', *rail)
            if not args.dry_run:
                from .analyze import active_config_files
                from .moonraker import MoonrakerError
                try:
                    active_config_files(Moonraker(args.url))
                except MoonrakerError:
                    pass
        elif not getattr(args, 'allow_autotune', False):
            managed_by_axis = {
                axis: [s for s in rail_steppers(settings, axis)
                       if autotune_goal(settings, s) is not None]
                for axis in axes
            }
            free_axes = [axis for axis in axes
                         if _tunable_free_axis(settings, axis, managed_by_axis[axis])]
            single_axis = free_axes[0] if len(axes) == 2 and len(free_axes) == 1 else ''
            single_preview = (command_line('tune', args, axis=single_axis, dry_run=True)
                              if single_axis else '')
            single_cmd = (command_line('tune', args, axis=single_axis, dry_run=False)
                          if single_axis else '')
            single_label = motor_label(single_axis) if single_axis else ''
            allow_preview = command_line('tune', args, allow_autotune=True, dry_run=True)
            allow_cmd = command_line('tune', args, allow_autotune=True, dry_run=False)
            motion_warn = 'Tune homes and moves immediately; clear the bed and stay with the printer'
            for axis in axes:
                managed = managed_by_axis[axis]
                if not managed:
                    continue
                drv_name = driver_of(settings, rail_steppers(settings, axis)[0]) or 'XXXX'
                if args.dry_run:
                    print('Note (motor %s): %s' % (motor_label(axis),
                                                   autotune_advice(settings, drv_name, *managed)))
                    block = autotune_carry_over_block(settings, drv_name, *managed)
                    if block:
                        print(block)
                    if single_cmd:
                        print('Preview only motor %s: %s' % (single_label, single_preview))
                        print('To tune only motor %s (%s): %s'
                              % (single_label, motion_warn, single_cmd))
                    print('Preview unsaved measurement: %s' % allow_preview)
                    print('To measure without saving (%s): %s' % (motion_warn, allow_cmd))
                else:
                    raise SystemExit(autotune_start_refusal(
                        drv_name, *managed, settings=settings,
                        allow_preview=allow_preview, allow_command=allow_cmd,
                        action_warning=motion_warn,
                        single_preview=single_preview, single_motor_command=single_cmd,
                        single_motor=single_label))
        elif args.dry_run:
            live_cmd = command_line('tune', args, dry_run=False)
            print('Note: ALLOW_AUTOTUNE=1 measures without saving. Running without DRY_RUN=1 '
                  'homes and moves immediately (clear the bed and stay with the printer): %s'
                  % live_cmd)

        screen = Screen(kl, True)

        def incomplete(axis: str, stage: str):
            motor = motor_label(axis)
            text = ('Tune incomplete on motor %s during %s. No motors saved. '
                    'Check tune.log and repeat the run.' % (motor, stage))
            _log_restore(text)
            screen.final(text, '%s incomplete' % motor)

        if len(axes) == 2 and not args.dry_run:
            check_second_motor(kl, axes[1])
        _check_tune_storage(kl, args, settings, axes)
        raw_notice = (
            'Raw sample storage: on (NO_RAW=0) for both the speed scan and register search.'
            if args.raw else
            'Raw sample storage: off by default (NO_RAW=1); RECOMPUTE=1 will be unavailable '
            'for this run. Add NO_RAW=0 to record raw.sqlite3 on both stages.'
        )
        print(raw_notice)
        notice_sent = False

        def announce_raw_before_motion():
            nonlocal notice_sent
            if not notice_sent and not args.dry_run and not os.environ.get('CHOPPER_SYNC'):
                notice_sent = True
                screen.tell(raw_notice)

        seed_root = None
        prior_motion = False
        for axis in axes:
            jobs.raise_if_stopped()
            print('=== Motor %s ===' % motor_label(axis))
            speed = args.speed
            sweep = None
            if speed is None:
                sweep = scan_args(args, axis)
                sweep._prior_motion = prior_motion
                sweep._on_motion_ready = announce_raw_before_motion
                code, recommended, loudest = scan(kl, sweep, popup=False)
                if not args.dry_run:
                    prior_motion = True
                jobs.raise_if_stopped()
                if code:
                    incomplete(axis, 'the speed scan')
                    return code
                if args.dry_run:
                    print('(descent plan below assumes SPEED=%d until the scan runs)'
                          % DRY_RUN_SPEED)
                    recommended = DRY_RUN_SPEED
                elif recommended is None:
                    unpeaked.append(no_peak(motor_label(axis), tune_at(axis, loudest, args),
                                            resync_first(settings, axes, axis)))
                    continue
                speed = recommended
            search = collect_args(args, axis, speed, seed_root)
            search._prior_motion = prior_motion
            search._on_motion_ready = announce_raw_before_motion
            if not args.dry_run:
                # The scan also matters on rails, where Verify cannot move one motor alone.
                scans[axis] = verify.scan_context(axis, sweep, speed)
                search.tune_scan = scans[axis]
            code, root = collect(kl, search, popup=False)
            if not args.dry_run:
                prior_motion = True
            jobs.raise_if_stopped()
            if code:
                incomplete(axis, 'the register search')
                return code
            if root:
                winners.append(winner_of(root, args))
                roots.append(Path(root))
                seed_root = root
        jobs.raise_if_stopped()
        if unpeaked and not winners:
            raise SystemExit(unpeaked.pop())
        winners.sort(key=lambda winner: winner[0]['stepper'])      # A, B: the order shown
        runs = [manifest for manifest, _ in winners]
        checked = [run for run in runs if review.compared(run)]
        changed = worth_saving(settings, checked, Moonraker(args.url))

        if not args.dry_run and winners:
            lines = [review.result_line(run, motor_label(run['axis']), autotune_manages(settings, run))
                     for run in runs]
            unchanged = {run['stepper']: run['winner'] for run in checked
                         if run['winner'] == run['tune_comparison']['current']}
            # A winning baseline that would need a write means the files and
            # loaded registers differ. Restarting could undo someone's edits.
            pending = [run for run in changed if run['stepper'] in unchanged]
            if pending:
                reason = 'Check config edits pending restart for %s before tuning again' % run_motors(pending)
                lines.append(reason)
                print(reason)
                changed = checked = []
                unchanged = {}
            warning, previews = autosave_review(changed, scans) if args.save else ('', [])
            autosave = args.save and not warning
            summary = [warning, *lines] if warning else lines
            tail = 'your registers stay'
            if not autosave:
                token = review.publish(summary, changed, unchanged)
                if changed:
                    instruction = ('save anyway: ' if warning else 'save: ') + save_command(changed, token)
                    tail = 'to ' + instruction
            elif changed:
                tail = 'saving ' + run_motors(changed)
            record_completed_tune(checked, settings)
            # The detached log is not the console. Show the same comparisons there and
            # in Results, before a requested restart clears the display.
            screen.final('Tune done: %s — %s' % (' · '.join(summary), tail),
                         'No motors saved' if warning else 'Done ' + run_motors(runs))
            tell_next(kl, previews)
        finished_try = True
    finally:
        from . import summary as summary_report
        if kl is not None:
            tell_next(kl, unpeaked)
        kl_cfg = settings if isinstance(settings, dict) else summary_report.kl_settings(kl)
        if kl is not None:
            kl.close()
        if not finished_try and not args.dry_run and invalidated_review:
            summary_report.refresh_safely(kl_cfg,
                                          settings_source='live' if kl_cfg else 'offline',
                                          only_if_home_exists=True)

    if args.dry_run or not winners:
        if not args.dry_run:
            summary_report.refresh_safely(settings, settings_source='live',
                                          only_if_home_exists=True)
        return 0

    from .demo import gain
    print('\n=== Summary ===')
    for (manifest, combo), line in zip(winners, lines):
        print(line)
        steppers = measured_steppers(manifest)
        if autotune_manages(settings, manifest):
            # no snippet: pasting it would change nothing, autotune writes its own at start
            print('%s: %s\n' % (', '.join(steppers),
                                autotune_advice(settings, manifest['driver'], *steppers)))
            continue
        if not review.compared(manifest):
            continue
        print(rail_snippet(tmc.DRIVERS[manifest['driver']], steppers, combo))
        if manifest.get('kept'):
            print('# your registers, kept: no combo was quieter in each back-to-back round')
        if manifest.get('improvement'):
            print('# %s than Klipper defaults\n' % gain(manifest['improvement'], 1.0))
        print()
    if warning:
        print(warning)
    summary_report.refresh_safely(settings, settings_source='live')
    if autosave and checked:
        jobs.raise_if_stopped()
        from .analyze import run_save_latest
        run_save_latest(args, run_motors(checked), roots, expected=changed)
    elif changed:
        print('To ' + instruction)
    return 0
