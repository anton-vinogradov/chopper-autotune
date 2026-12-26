"""One-command pipeline: resonance speed scan + register descent per motor, optional save.

The first motor's winner seeds the second search. Automatic saving requires
a clear gain in both directions and no other peaks left to check.
"""
from __future__ import annotations

from dataclasses import fields
from pathlib import Path

from . import jobs, parameters, review, tmc, verify
from .cli import command_line
from .collect import (Screen, _log_restore, autotune_advice, autotune_goal, autotune_manages,
                      collect, detect_hardware, driver_of, motor_label, rail_of, rail_snippet,
                      rail_steppers, rail_twins, refuse_autotune_save, refuse_if_printing,
                      refuse_live_changes, refuse_multi_motor, refuse_nothing_to_try,
                      run_motors, save_command, tell_next, worth_saving)
from .dataset import Dataset, measured_steppers, validation_incomplete
from .find_speed import no_peak, scan, tune_at
from .klippy import Klippy, find_socket
from .moonraker import Moonraker
from .rail import rails_first, refuse_rail_run, resync_first

DRY_RUN_SPEED = 60


def sub_args(args, argv: 'list[str]'):
    """Build sub-command args through the real parser, so defaults live in one place."""
    from .cli import build_parser
    # a stage never asks to proceed, even at a terminal: TUNE and DEMO, which run the
    # stages, ask nothing themselves
    argv.append('--yes')
    if args.accel is not None:
        argv += ['--accel', str(args.accel)]
    if args.raw is not None:
        argv.append('--raw' if args.raw else '--no-raw')
    for flag, enabled in (('--csv', args.csv), ('--dry-run', args.dry_run)):
        if enabled:
            argv.append(flag)
    return build_parser().parse_args(argv)


def scan_args(args, axis: str):
    return sub_args(args, ['find-speed', '--axis', axis])


def collect_args(args, axis: str, speed: int, seed_from: 'str | None'):
    argv = ['collect', '--axis', axis, '--speed', str(speed), '--search', 'descent',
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


def check_second_motor(kl, axis):
    # Scan and Collect check their own motor. Check the second one too before
    # the first motor homes the gantry or changes any registers.
    refuse_if_printing(kl)
    refuse_live_changes(kl, rail_of(detect_hardware(kl, axis)))


def record_completed_tune(runs, settings):
    """Only mark motors whose comparison completed, including an unchanged winner."""
    from . import dataset
    path = dataset.RESULTS_HOME / 'state.json'
    state = dataset.load_json(path)
    updates = {}
    for run in runs:
        axis = run['axis']
        entry = state.get(axis)
        measured = dataset.recorded_motor_settings(run)
        if isinstance(entry, dict) and entry.get('regs') and measured:
            profiles = {name: dict(values, autotune=autotune_goal(settings, name))
                        for name, values in measured.items()}
            updates[axis] = dict(entry, tune=dict(driver=run['driver'], settings=profiles))
    if updates:
        dataset.save_json(path, updates, merge=True)


def run_tune(args) -> int:
    parameters.check_tune(args)
    if not args.dry_run:
        review.invalidate()
    axes = ['x', 'y'] if args.axis == 'xy' else [args.axis]
    kl = Klippy(find_socket(args.socket)).connect()
    settings = kl.settings()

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
    screen = Screen(kl, True)
    winners, roots = [], []
    scans = {}
    # the commands that tune the motors without a clear peak: the next motor may have one.
    # The console gets them however the run ends, after its verdict or before its failure
    unpeaked = []

    def incomplete(axis: str, stage: str):
        motor = motor_label(axis)
        text = ('Tune incomplete on motor %s during %s. No motors saved. '
                'Check tune.log and repeat the run.' % (motor, stage))
        _log_restore(text)
        screen.final(text, '%s incomplete' % motor)

    try:
        if len(axes) == 2 and not args.dry_run:
            check_second_motor(kl, axes[1])
        seed_root = None
        for axis in axes:
            jobs.raise_if_stopped()
            print('=== Motor %s ===' % motor_label(axis))
            speed = args.speed
            sweep = None
            if speed is None:
                sweep = scan_args(args, axis)
                code, recommended, loudest = scan(kl, sweep, popup=False)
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
            if not args.dry_run:
                # The scan also matters on rails, where Verify cannot move one motor alone.
                scans[axis] = verify.scan_context(axis, sweep, speed)
                search.tune_scan = scans[axis]
            code, root = collect(kl, search, popup=False)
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
    finally:
        tell_next(kl, unpeaked)
        kl.close()

    if args.dry_run or not winners:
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
    if autosave and checked:
        jobs.raise_if_stopped()
        from .analyze import run_save_latest
        run_save_latest(args, run_motors(checked), roots, expected=changed)
    elif changed:
        print('To ' + instruction)
    return 0
