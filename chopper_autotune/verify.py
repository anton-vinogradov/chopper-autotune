"""Preview and run a paired check of one unsaved Tune result."""
from __future__ import annotations

import math
import os
import sys
import time
from types import SimpleNamespace

from . import analyze, check_results, collect, dataset, peaks, review, tmc, verification_report, verify_save
from .cli import command_line
from .klippy import Klippy, KlippyError, find_socket
from .parameters import check_verify

STALE = 'Repeat CHOPPER_VERIFY without REVIEW to see the current plan. Nothing moved.'
NO_TUNE = ('No pending result for this motor. Verify needs an unsaved CHOPPER_TUNE result '
           'that differs from your settings.')


def _stepper_setup(settings: dict, stepper: str, driver: str, tmc_section: str = '') -> dict:
    st_sec = settings.get(stepper) if stepper in settings else settings.get(stepper.lower(), {})
    if not isinstance(st_sec, dict):
        st_sec = {}
    tmc_key = tmc_section or ('tmc%s %s' % (driver, stepper))
    section = settings.get(tmc_key) if tmc_key in settings else settings.get(tmc_key.lower(), {})
    if not isinstance(section, dict):
        section = {}
    setup = {key: st_sec.get(key)
             for key in ('rotation_distance', 'gear_ratio', 'full_steps_per_rotation')}
    setup['stealthchop_threshold'] = section.get('stealthchop_threshold')
    if driver == '2240':
        setup['slope_control'] = section.get('driver_slope_control', tmc.KLIPPER_DEFAULT_SLOPE_CONTROL)
    return setup


def _setup(settings, axis):
    """Changes that can move a peak even with identical chopper registers and current."""
    stepper = 'stepper_' + axis
    driver = collect.driver_of(settings, stepper)
    return _stepper_setup(settings, stepper, driver or '')


def _section_current(kl, section: str) -> 'float | None':
    for key in dict.fromkeys((section, section.lower())):
        try:
            reply = kl.request('objects/query', {'objects': {key: ['run_current']}})
            current = reply['status'][key]['run_current']
        except (KlippyError, OSError, KeyError, TypeError):
            continue
        if type(current) in (float, int) and 0 < current < math.inf:
            return current
    return None


def _current(kl, settings, axis):
    """Klipper rounds run_current to driver steps. Compare like with like."""
    stepper = 'stepper_' + axis
    driver = collect.driver_of(settings, stepper)
    if not driver:
        return None
    return _section_current(kl, 'tmc%s %s' % (driver, stepper))


def supports_xy_drivers(sections):
    # Verify reads GCONF on both axes before homing. The TMC2660 has no GCONF.
    return not any(section.lower().startswith('tmc2660 ') for section in sections)


def tune_context(kl, settings, axis, scan, *, hw=None, raw_config=None):
    """Keep the original driver settings and scan together for a later Verify."""
    if hw is not None and getattr(hw, 'carriage', ''):
        setup = {
            drive.stepper: _stepper_setup(settings, drive.stepper, drive.driver.name, drive.tmc_section)
            for drive in hw.rail
        }
        run_currents = {
            drive.tmc_section: _section_current(kl, drive.tmc_section)
            for drive in hw.rail
        }
        source = dict(
            setup=setup,
            run_current=run_currents.get(hw.tmc_section),
            run_currents=run_currents,
            group_key=hw.group_key,
            carriage=hw.carriage,
            **scan,
        )
        xy_sections = collect.xy_driver_sections(settings, raw_config)
    else:
        source = dict(setup=_setup(settings, axis), run_current=_current(kl, settings, axis),
                      **scan)
        xy_sections = collect.xy_driver_sections(settings)
    # Klipper sets DEDGE from MCU capabilities. The config alone cannot tell
    # us how many pulses a step takes, including on the other motor during G28.
    edges = {}
    for section in xy_sections:
        mux_stepper = section.split()[-1]
        try:
            lines = kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=CHOPCONF' % mux_stepper)
        except (KlippyError, OSError) as exc:
            collect.refuse_after_shutdown(exc)
            lines = []
        edges[section] = tmc.parse_dump_field(lines, 'CHOPCONF', 'dedge')
    source['edges'] = edges
    return source


def scan_context(axis, sweep, speed, *, group_key: 'str | None' = None):
    """Use the same peaks for automatic saving and the optional Verify plan."""
    source = dict(scan=None, checkpoints=[])
    if sweep is None:
        return source
    root = getattr(sweep, 'completed_scan', None)
    if root is not None:
        try:
            scan = check_results.summarize(root)
            manifest = check_results.read_manifest(root) if group_key else {}
            group_ok = (not group_key) or manifest.get('group_key') == group_key
            if (group_ok and scan.get('recommended_speed') == speed and not scan['issues']
                    and scan['motor'] == collect.motor_label(axis)):
                curve = scan['curve']
                return dict(scan=root.name, checkpoints=scan['checkpoints'],
                            bounds=[curve[0][0], curve[-1][0]])
        except ValueError:
            pass
    # A missing scan must not look like a tune at an explicit speed.
    return dict(source, incomplete=True)


def _pending(hw, settings):
    record = dataset.load_json(review.path())
    if not isinstance(record, dict) or not record.get('id') or record.get('kind'):
        raise SystemExit(NO_TUNE)
    motors = record.get('motors')
    if motors not in ('', 'A', 'B', 'AB'):
        raise SystemExit(NO_TUNE)
    original = tmc.baseline_chopper(hw.baseline, default=hw.driver.default)
    if hw.motor not in motors:
        unchanged = record.get('unchanged')
        if isinstance(unchanged, dict) and unchanged.get(hw.stepper) == original.fields():
            raise SystemExit('Tune kept your registers for motor %s. There is nothing to compare.'
                             % hw.motor)
        raise SystemExit(NO_TUNE)
    items = []
    for motor in motors:
        path, run = next(analyze.motor_runs(analyze.MOTOR_AXES[motor]), (None, None))
        if (not run or run.get('cleanup_complete') is not True or not run.get('winner')
                or analyze.last_restore(motor) > dataset.written(path)):
            raise SystemExit(NO_TUNE)
        try:
            combo = check_results._registers(run['winner'], tmc.DRIVERS[run['driver']])
        except (KeyError, ValueError, TypeError):
            raise SystemExit(NO_TUNE) from None
        analyze.require_winner_data(dataset.Dataset.open(path), run)
        items.append((run, combo))
    review.confirm(record['id'], motors, items)
    run, candidate = items[motors.index(hw.motor)]
    source = run.get('verification')
    if not source or source.get('incomplete'):
        raise SystemExit('Missing or incomplete Tune scan. Repeat CHOPPER_TUNE without SAVE.')
    if (set(source['edges']) != set(collect.xy_driver_sections(settings))
            or None in source['edges'].values()):
        raise SystemExit('Cannot confirm the X/Y step settings. Check the drivers and repeat Tune.')
    if not source.get('run_current') or source['run_current'] != _current(hw.kl, settings, run['axis']):
        raise SystemExit('Cannot confirm the same live run_current as Tune. Check the motor current.')
    if (run['stepper'] != hw.stepper or run['driver'] != hw.driver.name
            or run['klippy_socket'] != str(hw.kl.path)
            or run['accel_chip'] != hw.accel_chip or run['kinematics'] != hw.kinematics
            or source['setup'] != _setup(settings, run['axis'])):
        raise SystemExit('Motor or sensor settings changed since Tune. Repeat CHOPPER_TUNE.')
    review.check_config(run, settings)
    if (original.fields() != run['tune_comparison']['current'] or original == candidate
            or hw.driver.has_tpfd != (candidate.tpfd is not None)
            or tmc.validate(original, hw.driver)):
        raise SystemExit(NO_TUNE)
    return record['id'], run, original, candidate


def _plan(hw, settings, args):
    token, run, original, candidate = _pending(hw, settings)
    source = run['verification']
    primary, = run['speeds']
    extra = []
    if args.speeds is not None:
        extra = sorted(set(map(int, args.speeds.split(','))))
        if source['scan']:
            low, high = source['bounds']
            if min(extra) < low or max(extra) > high:
                raise SystemExit('Keep SPEEDS within the scan (%d to %d mm/s)' % (low, high))
    points = peaks.add_speeds(source['checkpoints'], primary, extra)
    speeds = [p['speed'] for p in points]
    moves = len(speeds) * 4 * verification_report.ROUNDS
    if moves > collect.PARK_INTERVAL_MOVES:
        raise SystemExit('Plan needs %d moves. To avoid mid-run homing on test registers, '
                         'keep the comparison within %d moves. Speeds in mm/s: %s'
                         % (moves, collect.PARK_INTERVAL_MOVES, ', '.join(map(str, speeds))))
    if len(speeds) < 2:
        raise SystemExit('Only the Tune speed (%d mm/s) is available. Add a speed you care about '
                         'with SPEEDS= in CHOPPER_VERIFY.' % primary)
    motion = collect.ForceMove(hw.kl, hw)
    accel = round(run['accel'])
    if (not 0 < accel <= hw.max_accel or not max(speeds) <= float(settings['printer']['max_velocity'])
            or not math.isfinite(run['measure_time']) or run['measure_time'] < collect.MIN_MEASURE_TIME):
        raise SystemExit('Check the speeds, acceleration and printer limits before verification.')
    # Keep even the longest single-motor move inside the parker's headroom.
    limit = min(motion.limit, hw.axis_span / 2 - 10.0)
    cruise = collect.fit_measure_time(speeds, accel, limit, run['measure_time'], keep_limit=True)
    plan = dict(tune=token, run=verify_save.run_id(run),
                motor=hw.motor, driver=hw.driver.name, sensor=hw.accel_chip,
                motor_settings=run['motor_settings'][hw.stepper], setup=source['setup'],
                live_run_current=source['run_current'], edges=source['edges'],
                original=original.fields(), candidate=candidate.fields(), primary=primary,
                scan=source['scan'], points=points, speeds=speeds, accel=accel, measure_time=cruise,
                rounds=verification_report.ROUNDS, moves=moves,
                audible=tmc.Hearing.of(recorded=run).audible(candidate, hw.driver),
                center=list(hw.center), limit=limit, socket=str(hw.kl.path),
                klipper_pid=hw.kl.info().get('process_id'))
    return plan, original, candidate, motion


def _show(plan, original, candidate):
    print('Motor %s, TMC%s. Yours %s vs Tune %s in spreadCycle.'
          % (plan['motor'], plan['driver'], original.label(), candidate.label()))
    motor = plan['motor_settings']
    print('Configured current %s A, live %.3f A, microsteps %s, interpolate %s'
          % (motor['run_current'], plan['live_run_current'], motor['microsteps'], motor['interpolate']))
    if 'slope_control' in plan['setup']:
        print('Configured slope control %s' % plan['setup']['slope_control'])
    if plan['audible']:
        print('The candidate may produce an audible whine.')
    if not plan['scan']:
        print('Tune used a fixed speed. There was no scan to find other peaks.')
    for point in plan['points']:
        print('  %d mm/s  %s%s' % (point['speed'], point['reason'],
                                     ' (uncertain)' if point['uncertain'] else ''))
    print('%d measurement moves (%d rounds, both directions), plus XY homing and parking. '
          'Temporary registers only. No config write or restart.' % (plan['moves'], plan['rounds']))
    print('If vibration rises, Save will require a new confirmation. Preview Save with DRY_RUN=1.')
    print('Check the %s mounting and clear the bed. Stop with CHOPPER_STOP.' % plan['sensor'])
    print('If a speed matters to you, make sure it is listed. Add it with SPEEDS= before starting.')


def _step_settings(kl, section, edge, microsteps, interpolate):
    name, stepper = section.split()
    lines = kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=CHOPCONF\n'
                            'DUMP_TMC STEPPER=%s REGISTER=GCONF' % (stepper, stepper))
    mres = tmc.parse_dump_field(lines, 'CHOPCONF', 'mres')
    if (mres is None or not 0 <= mres <= 8 or 256 >> mres != microsteps
            or tmc.parse_dump_field(lines, 'CHOPCONF', 'intpol') != interpolate
            or tmc.parse_dump_field(lines, 'CHOPCONF', 'dedge') != edge
            or tmc.parse_dump_field(lines, 'GCONF', 'shaft') != 0
            or (name in ('tmc2208', 'tmc2209')
                and tmc.parse_dump_field(lines, 'GCONF', 'mstep_reg_select') != 1)):
        raise collect.RunStopped('Check live step settings and direction on ' + stepper)
    return lines


def _check_driver(hw, plan, expected, stealth, before=False):
    section = 'tmc%s %s' % (hw.driver.name, hw.stepper)
    lines = _step_settings(hw.kl, section, plan['edges'][section], hw.microsteps, hw.interpolate)
    live = {k: tmc.parse_dump_field(lines, 'CHOPCONF', k) for k in expected.fields()}
    if (before and live['toff'] == 0 and analyze.shares_enable(hw.kl.settings(), hw.stepper)
            and hw.kl.stepper_states().get(hw.stepper) is False):
        # Without its own enable pin Klipper turns the driver off with TOFF=0.
        live['toff'] = expected.toff
    field, force, restore = hw.driver.spreadcycle_switch
    if (live != expected.fields() or tmc.parse_dump_field(lines, 'CHOPCONF', 'chm') != 0
            or tmc.parse_dump_field(lines, 'GCONF', field) != (restore if stealth else force)):
        raise collect.RunStopped('Check DUMP_TMC on %s. Expected %s in %s, could not confirm '
                                 'the live registers and mode.' % (
                                     hw.stepper, expected.label(),
                                     'stealthChop' if stealth else 'spreadCycle'))


def _check_setup(hw, plan):
    kl = hw.kl
    settings = kl.settings()
    for section, edge in plan['edges'].items():
        stepper = section.split()[1]
        if stepper != hw.stepper:
            _step_settings(kl, section, edge, settings[stepper]['microsteps'],
                           settings[section]['interpolate'])
    if _current(kl, settings, hw.stepper[-1]) != plan['live_run_current']:
        raise collect.RunStopped('Check live run_current on ' + hw.stepper)
    check_slope_control(hw, plan['setup'])


def check_slope_control(hw, setup):
    if 'slope_control' in setup:
        lines = hw.kl.gcode_output('DUMP_TMC STEPPER=%s REGISTER=DRV_CONF' % hw.stepper)
        if tmc.parse_dump_field(lines, 'DRV_CONF', 'slope_control') != setup['slope_control']:
            raise collect.RunStopped('Check live slope_control on ' + hw.stepper)


def _preflight(hw, plan, original, motion):
    _check_setup(hw, plan)
    _check_driver(hw, plan, original, bool(hw.stealth), before=True)
    hw.kl.subscribe_accel(hw.accel_chip)
    collect.refuse_if_printing(hw.kl)
    motion.preflight()


def _measure(hw, plan, motion, original, candidate, screen):
    kl = hw.kl
    stealth = bool(hw.stealth)
    args = SimpleNamespace(source='stream', csv=False, raw=False, trim=0.1,
                           measure_time=plan['measure_time'])
    records = []
    accel = plan['accel']
    # Custom homing macros may change the driver current or step settings.
    # No test registers have been written yet.
    _check_setup(hw, plan)
    _check_driver(hw, plan, original, stealth, before=True)
    hold = collect._SigtermHold()
    try:
        collect.measure_baseline(hw, records, args, set())
        if hasattr(kl, 'is_printing'):
            collect.refuse_if_printing(kl)
        if records[0]['score'].get('overflows'):
            hold.hold()
            return records
        collect.enter_spreadcycle(kl, hw)
        # Reverse speeds on alternate rounds. Each set goes first twice,
        # at symmetric times, so heating has less influence on the comparison.
        pair = [original, candidate]
        for i, candidate_first in enumerate(verification_report.CANDIDATE_FIRST):
            order = pair[::-1] if candidate_first else pair
            for speed in collect.round_order(plan['speeds'], i):
                travel = collect.travel_for(speed, accel, args.measure_time)
                for combo in order:
                    if hasattr(kl, 'is_printing'):
                        collect.refuse_if_printing(kl)
                    collect.set_rail_fields(kl, hw, combo.fields())
                    _check_driver(hw, plan, combo, False)
                    for direction in (1, -1):
                        row = collect.run_measurement(hw, records, args, combo, speed, i, direction,
                                                      travel, accel, motion, attempts=1)
                        if not dataset.valid_move(row):
                            hold.hold()
                            return records
                    screen.update('Verify %s at %d mm/s, round %d/%d'
                                  % (hw.motor, speed, i + 1, plan['rounds']),
                                  short='Verify %s %d/%d' % (hw.motor, i + 1, plan['rounds']))
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        # A failed readback must stop the final home as well as the verdict.
        flying = sys.exc_info()[1]
        dirty = any(getattr(drive, '_dirty', False) for drive in hw.rail)
        checks = ((lambda: _check_driver(hw, plan, original, stealth),
                   lambda: _check_setup(hw, plan))
                  if dirty or not isinstance(flying, collect.PrinterBusy) else ())
        restored = False
        try:
            restored = collect.restore_drivers(kl, hw.rail, *checks, hold=hold, guard=motion.guard)
        finally:
            if not restored and (dirty or not isinstance(flying, collect.PrinterBusy)):
                screen.final('Verify: restore unconfirmed. Check DUMP_TMC and verify.log before moving.',
                             'Check DUMP_TMC')
    _check_driver(hw, plan, original, stealth)
    _check_setup(hw, plan)
    return records


def run_verify(args):
    from . import groups
    check_verify(args)
    if args.review is not None and (args.dry_run or os.environ.get('CHOPPER_SYNC')):
        raise SystemExit(STALE)
    blocked_kinematics = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        settings = kl.settings()
        groups.refuse_classic_generic_flags(settings, args)
        groups.refuse_generic_cartesian_xy(settings, 'verify')
        collect.refuse_multi_motor(settings, args.axis)
        hw = collect.detect_hardware(kl, args.axis)
        if not supports_xy_drivers(collect.xy_driver_sections(settings)):
            raise SystemExit('Verify cannot check the step settings with a TMC2660 on X or Y.')
        if hw.autotune is not None:
            raise SystemExit('Verify needs readable CHOPCONF and a driver without klipper_tmc_autotune.')
        plan, original, candidate, motion = _plan(hw, settings, args)
        _show(plan, original, candidate)
        if args.dry_run:
            return 0
        path = dataset.RESULTS_HOME / 'verify-plan.json'
        if args.review is None:
            preview = dict(plan=plan, created=time.time_ns())
            preview['id'] = review.review_id([preview['created']], [plan])
            dataset.save_json(path, preview)
            if dataset.load_json(path) != preview:
                raise SystemExit('Could not store the plan. Check disk space and permissions.')
            print('To start, run ' + command_line('verify', args, review=preview['id']))
            return 0
        preview = dataset.load_json(path)
        if (not isinstance(preview, dict) or preview.get('plan') != plan
                or args.review != preview.get('id')
                or args.review != review.review_id([preview.get('created')], [plan])):
            raise SystemExit(STALE)
        collect.refuse_if_printing(kl)
        review.consume_record(preview, STALE, path)
        report = dataset.RESULTS_HOME / 'verification.json'
        screen = collect.Screen(kl, hw.display)
        _preflight(hw, plan, original, motion)
        try:
            collect.refuse_if_printing(kl)
            # Even a stop during the first G28 must block Save.
            previous = verify_save.begin(plan, args.review)
            report.unlink(missing_ok=True)
            motion.park()
        except collect.PrinterBusy:
            raise  # A print that started during the temperature poll owns the motors.
        except BaseException:
            collect.run_restore((lambda: collect.release_gantry_if_idle(kl))
                                if collect.motion_started(kl) else motion.undo_preflight)
            raise
        records = _measure(hw, plan, motion, original, candidate, screen)
        result = verification_report.summarize(records, plan['speeds'], original, candidate)
        for line in result['lines']:
            print(line)
            screen.tell(line)
        print(result['verdict'])
        public = {key: value for key, value in plan.items() if key not in ('socket', 'klipper_pid')}
        dataset.save_json(report, dict(public, mode='verify', **result, records=records,
                                       created=collect.now(), id=args.review))
        print('Report saved to %s' % report if report.exists() else 'Could not save verification.json')
        advice = verify_save.finish(plan, result, previous)
        screen.final('Verify %s. %s' % (hw.motor, result['verdict']),
                     'Verify %s done' % hw.motor)
        for line in advice:
            print(line)
            screen.tell(line)
        return 0 if 'incomplete' not in result['issues'] else 2
    except (groups.GenericCartesianMotionBlocked, groups.ClassicGenericFlagsRefused):
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and args.review is not None and not blocked_kinematics:
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=True)
