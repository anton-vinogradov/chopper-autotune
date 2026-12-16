"""Extruder chopper tuning. The extruder is the motor closest to the accelerometer on a
direct-drive head, and its chopper matters exactly where the A/B motors' does: at the
mid-band resonance (measured: filament 5 mm/s = 286 full-steps/s rang 3x above the
neighbours and separated register configs by 27%, while off-resonance stays flat).

The filament stays loaded. The tool heats the hotend before moving the filament
back and forth and requests heater shutdown on every exit path after heating starts.
"""
from __future__ import annotations

import math
import os
import re
import statistics

from . import review, tmc
from .collect import (RunStopped, Screen, autotune_advice, autotune_goal, autotune_stealth, autotune_tag,
                      capture_stream, confirmed, detect_hardware, live_stealth, managed_registers,
                      refuse_autotune_save, refuse_if_printing, refuse_nothing_to_try, round_order,
                      run_restore, show_candidate, unexpected_stealth, wake_stepper)
from .dataset import load_json, save_json
from .klippy import Klippy, KlippyError, find_socket
from .metrics import transients, vibration_score
from .search import DESCENT_ROUNDS, descent_budget, multi_start_descent, penalized_score

AMP_CAP = 3.0               # max half-stroke, mm of filament (a retraction-scale swing)
CRUISE_SEC = 2.4            # oscillation time per measurement
VALIDATE_TOP = 3            # re-measure the best candidates before recommending
DEMO_SPEED = 5.0            # mm/s of filament without SPEED=: the reference rig's E resonance
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/extruder.json')


def save_winner_state(driver_name: str, winner: tmc.Chopper, autotune: 'str | None' = None,
                      hearing: tmc.Hearing = tmc.Hearing()) -> dict:
    """The extruder has no dataset like the axes do; remember the winner so SAVE_LAST=1
    can persist it later without re-running the whole heated tune. autotune: the
    klipper_tmc_autotune goal it was measured under (its CoolStep changes the current);
    the hearing it was picked with, read back like a dataset's."""
    state = {'driver': driver_name, 'fields': winner.fields(), **hearing.manifest_fields()}
    if autotune:
        state['autotune'] = autotune
    save_json(STATE, state)
    return state


def load_winner_state() -> 'dict | None':
    return load_json(STATE) or None


def extruder_context(settings) -> 'tuple[tmc.Driver, str, dict, tuple | None, float]':
    """The extruder's TMC driver, its section name, current registers, the stealthChop
    switch (if configured) and min_extrude_temp."""
    for name in tmc.DRIVERS:
        section = settings.get('tmc%s extruder' % name)
        if section is not None:
            driver = tmc.DRIVERS[name]
            regs = {f: int(section['driver_%s' % f])
                    for f in ('tbl', 'toff', 'hstrt', 'hend') + (('tpfd',) if driver.has_tpfd else ())
                    if section.get('driver_%s' % f) is not None}
            stealth = None
            if driver.spreadcycle_switch and float(section.get('stealthchop_threshold') or 0) > 0:
                stealth = driver.spreadcycle_switch
            min_temp = float(settings.get('extruder', {}).get('min_extrude_temp', 170))
            return driver, name, regs, stealth, min_temp
    raise SystemExit('no supported TMC driver section found for the extruder')


def resolve_extruder_stealth(kl: Klippy, driver: tmc.Driver, configured: 'tuple | None'):
    """Live driver mode for the extruder (see collect.resolve_stealth): runs after the
    guards and the heat-up, right before the mode is forced."""
    if not driver.spreadcycle_switch:
        return configured
    live = live_stealth(kl, 'extruder', driver)
    settings = kl.settings()
    if autotune_goal(settings, 'extruder') is not None and live is not None:
        # autotune sets the mode at every start: the live read is what to put back
        return driver.spreadcycle_switch if live else None
    by_autotune = autotune_stealth(settings, 'extruder') if live is None else None
    if by_autotune is not None:
        print('extruder: klipper_tmc_autotune runs it in %s'
              % ('stealthChop' if by_autotune else 'spreadCycle'))
        return driver.spreadcycle_switch if by_autotune else None
    if live is None:
        print('trusting the config for the extruder driver mode')
    elif live and not configured:
        print(unexpected_stealth('the extruder'))
        return driver.spreadcycle_switch
    return configured


def autotune_extruder_baseline(kl: Klippy, driver: tmc.Driver, configured: dict) -> dict:
    """The registers the run puts back (see collect.resolve_autotune_baseline): on an
    extruder klipper_tmc_autotune manages, its own, read live after the enable."""
    if autotune_goal(kl.settings(), 'extruder') is None:
        return configured
    return managed_registers(kl, 'extruder', driver)


def heat_script(temp: float) -> str:
    """The heater of [extruder], the one the run waits on and moves: M104 without T heats
    the ACTIVE extruder, another hotend on an IDEX or a toolchanger."""
    return 'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=%.0f' % temp


def oscillation(speed: float, amp: float, cycles: int) -> str:
    lines = []
    for _ in range(cycles):
        lines.append('FORCE_MOVE STEPPER=extruder DISTANCE=%.2f VELOCITY=%.2f ACCEL=800'
                     % (amp, speed))
        lines.append('FORCE_MOVE STEPPER=extruder DISTANCE=-%.2f VELOCITY=%.2f ACCEL=800'
                     % (amp, speed))
    return '\n'.join(lines)


def resonant_speed(curve: 'list[tuple[float, float]]') -> float:
    """The filament speed with the strongest vibration — the regime where register
    differences are measurable at all (off-resonance the field is flat, measured)."""
    return max(curve, key=lambda point: point[1])[0]


def require_hot_extruder(kl: Klippy, min_temp: float):
    """FORCE_MOVE bypasses Klipper's check. Kalico can allow cold extrusion even below
    the configured minimum, so require both the reading and the firmware's permission."""
    try:
        result = kl.request('objects/query', {'objects': {'extruder': ['temperature', 'can_extrude']}})
        status = result['status']['extruder']
        temp, ready = status['temperature'], status['can_extrude']
    except (KlippyError, OSError, KeyError, TypeError) as error:
        raise RunStopped('Cannot check the extruder (%s). Check Klipper and the hotend before retrying.'
                         % error) from error
    if (type(temp) not in (int, float) or not math.isfinite(temp)
            or temp < min_temp or ready is not True):
        raise RunStopped('Extruder stopped. Klipper reports temperature=%s, can_extrude=%s. '
                         'Check the hotend and min_extrude_temp (%g C) before retrying.'
                         % (temp, ready, min_temp))

    # The status can keep the last hot reading after sensor updates stop.
    # M105 calls the heater's get_temp(), which reports zero for stale data.
    try:
        lines = kl.gcode_output('M105')
    except (KlippyError, OSError) as error:
        raise RunStopped('M105 failed (%s). Check Klipper and the hotend before retrying.'
                         % error) from error
    fields = [word for line in lines for word in line.split() if word.startswith('T0:')]
    if len(fields) != 1 or not re.fullmatch(r'T0:[0-9]+(?:\.[0-9]+)?', fields[0]):
        raise RunStopped('M105 must report one T0 temperature. Check the [extruder] sensor and M105.')
    current = float(fields[0][3:])
    # M105 rounds to tenths. Keep the more precise threshold check above.
    if not math.isfinite(current) or current <= 0 or current < round(min_temp, 1):
        raise RunStopped('Extruder stopped. M105 reports %s. Check the [extruder] sensor and '
                         'min_extrude_temp (%g C) before retrying.' % (fields[0], min_temp))


def measure(hw, speed: float, min_temp: float) -> 'tuple[float, int]':
    amp = min(AMP_CAP, max(0.8, speed * 0.5))
    cycles = max(2, int(CRUISE_SEC / (2 * amp / speed)))
    duration = min(2.0, cycles * 2 * amp / speed - 0.2)
    _, samples = capture_stream(hw, oscillation(speed, amp, cycles), duration,
                                check=lambda: require_hot_extruder(hw.kl, min_temp))
    return vibration_score(samples, 0.0)['median_magnitude'], transients(samples)['clicks']


def descent(hw, kl, driver, speed: float, min_temp: float, hearing: tmc.Hearing, screen: Screen,
            space: tmc.Space, rounds: int = DESCENT_ROUNDS,
            budget: 'int | None' = None) -> 'tuple[tmc.Chopper, dict]':
    """Multi-start coordinate descent (search.py — the same engine as the axis tune:
    joint tbl+toff phase and spanning hend seeds, closing the measured toff x hend
    blind spot a per-field single-start walk re-created), evaluating each candidate
    live on the extruder; the cache makes converging starts nearly free."""
    cache = {}
    measured = 0

    def evaluate(combo):
        nonlocal measured
        if combo not in cache and hearing.skips(combo, driver):
            cache[combo] = float('inf')
        if combo not in cache:
            kl.gcode(tmc.set_fields_script('extruder', combo.fields()))
            magnitude, clicks = measure(hw, speed, min_temp)
            cache[combo] = penalized_score(combo, [magnitude], driver, hearing,
                                           clicks_per_move=float(clicks))
            measured += 1
            show_candidate(screen, 'E', measured, cache[combo], budget)
        return cache[combo]

    # the E descent never sweeps tpfd, so its stock is spelled without it — a carried
    # constant would reach the winner unmeasured and overwrite the config's TPFD line
    winner = multi_start_descent(driver, space,
                                 space.nearest(tmc.stock_chopper(driver, False), driver),
                                 evaluate, rounds)
    return winner, cache


def restore_extruder(kl: Klippy, driver: tmc.Driver, baseline: dict, stealth, untouched: bool):
    # A stop during heating can leave the driver disabled. Enable it before a
    # register write so Klipper can switch it off again even without an enable pin.
    def registers():
        if not untouched:
            wake_stepper(kl, 'extruder')
            fields = tmc.baseline_chopper(baseline, default=driver.default).fields()
            kl.gcode(tmc.set_fields_script('extruder', fields))

    def mode():
        if not untouched and stealth:
            kl.gcode(tmc.set_fields_script('extruder', {stealth[0]: stealth[2]}))

    run_restore(registers, mode, lambda: kl.gcode(heat_script(0)),
                lambda: kl.gcode('SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0'))


def extruder_show(kl: Klippy, speed: float, driver: tmc.Driver, baseline_regs: dict,
                  stealth: 'tuple | None', temp: float, min_temp: float) -> int:
    """Audible before/after for the E motor, the E analogue of CHOPPER_DEMO: 2 rounds, each
    measuring once on Klipper defaults and once on the extruder's registers (its config's,
    or those klipper_tmc_autotune runs, read live), in round_order, at `speed` mm/s of
    filament. Refuses an extruder whose config gives Klipper defaults; heats like the tune
    does."""
    if not baseline_regs or \
            tmc.baseline_chopper(baseline_regs, default=driver.default) == driver.default:
        raise SystemExit('the extruder is untuned (registers are Klipper defaults) — '
                         'run CHOPPER_EXTRUDER first, there is nothing to compare')
    hw = detect_hardware(kl, 'x')
    kl.subscribe_accel(hw.accel_chip)
    screen = Screen(kl, hw.display)
    magnitudes = {'defaults': [], 'tuned': []}
    # see collect.untouched_autotune: nothing is put back on autotune's extruder before
    # its registers are read
    untouched = autotune_goal(kl.settings(), 'extruder') is not None
    try:
        # the heater goes on INSIDE the try — a SIGTERM during the long heat-up must
        # still reach the heater off in the finally
        screen.update('Chopper E show: heating to %.0fC' % temp, force=True,
                      short='E heat %.0fC' % temp)
        kl.gcode(heat_script(temp))
        kl.gcode('TEMPERATURE_WAIT SENSOR=extruder MINIMUM=%.0f' % (temp - 3))
        wake_stepper(kl, 'extruder')
        stealth = resolve_extruder_stealth(kl, driver, stealth)
        baseline_regs = autotune_extruder_baseline(kl, driver, baseline_regs)
        untouched = False
        if stealth:
            # chopper registers only act in spreadCycle: without the force, both phases
            # would measure stealthChop vs stealthChop and report a fake 1.0x
            kl.gcode(tmc.set_fields_script('extruder', {stealth[0]: stealth[1]}))
        sets = [('defaults', tmc.stock_chopper(driver, False).fields()), ('tuned', baseline_regs)]
        for round_no in (1, 2):
            for label, fields in round_order(sets, round_no - 1):
                kl.gcode(tmc.set_fields_script('extruder', fields))
                screen.update('E %d/2: %s' % (round_no, label.upper()), force=True,
                              short='E %d/2 %s' % (round_no, label.upper()))
                print(' round %d: %s (%s)' % (round_no, label, fields))
                magnitude, _ = measure(hw, speed, min_temp)
                magnitudes[label].append(magnitude)
                print('   magnitude %.0f' % magnitude)
    finally:
        restore_extruder(kl, driver, baseline_regs, stealth, untouched)

    d = sum(magnitudes['defaults']) / len(magnitudes['defaults'])
    t = sum(magnitudes['tuned']) / len(magnitudes['tuned'])
    from .demo import gain, round_result, write_state
    write_state('extruder', tmc.baseline_chopper(baseline_regs, default=driver.default), d / t)
    screen.final(round_result('Extruder', d, t), 'E %s' % gain(d, t, short=True))
    return 0


def run_extruder(args) -> int:
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        return extruder_tune(kl, args)
    finally:
        kl.close()


def extruder_tune(kl: Klippy, args) -> int:
    if args.save_last:                              # persist the stored winner, no re-tune
        from .analyze import run_save_latest
        return run_save_latest(args, 'E')

    if not args.dry_run and not args.demo:
        review.invalidate()
    settings = kl.settings()
    driver, driver_name, baseline_regs, stealth, min_temp = extruder_context(settings)
    if args.save:
        refuse_autotune_save(settings, driver_name, 'extruder')    # before the heat-up
    temp = float(args.temp)
    if not math.isfinite(temp) or not math.isfinite(min_temp):
        raise SystemExit('TEMP and min_extrude_temp must be finite temperatures')
    if temp < min_temp:
        raise SystemExit('TEMP=%g is below min_extrude_temp (%g C). '
                         'Check the temperature required for your filament.' % (temp, min_temp))
    if args.demo:
        speed = args.speed or DEMO_SPEED
        # the demo heats and force-moves exactly like the tune: same guards apply
        print('Extruder demo: Klipper defaults vs the saved registers at %g mm/s of filament. '
              'The hotend will HEAT to %.0fC (filament stays in)' % (speed, temp))
        if args.dry_run:
            return 0
        if not confirmed(args):
            return 1
        refuse_if_printing(kl)
        return extruder_show(kl, speed, driver, baseline_regs, stealth, temp, min_temp)
    speeds = [float(v) for v in range(args.min_speed, args.max_speed + 1)]
    hearing = tmc.Hearing.of(args)
    space = tmc.Space.of(args)
    refuse_nothing_to_try(driver, space, hearing)   # before the heat-up

    budget = descent_budget(driver, space, hearing=hearing)
    print('Extruder chopper tune: tmc%s, current registers %s' % (
        driver_name, baseline_regs or tmc.stock_chopper(driver, False).fields()))
    print('Registers the run tries: %s' % space.text())
    print('  hotend will HEAT to %.0fC (filament stays in); scan %s mm/s on stock '
          'registers%s; then a multi-start register descent at the resonance '
          '(about %d candidates at %.0fs each, before rechecks)'
          % (temp, '%g..%g' % (speeds[0], speeds[-1]) if args.speed is None else args.speed,
             '' if args.speed is None else ' (skipped, SPEED given)', budget, CRUISE_SEC + 0.6))
    if args.dry_run:
        return 0
    if not confirmed(args):
        return 1

    refuse_if_printing(kl)
    hw = detect_hardware(kl, 'x')                   # the toolhead accel chip + capture stack
    kl.subscribe_accel(hw.accel_chip)
    screen = Screen(kl, hw.display)

    untouched = autotune_goal(settings, 'extruder') is not None   # as in extruder_show
    try:
        # the heater goes on INSIDE the try: heating is the longest wait of the whole
        # run, and a SIGTERM/Ctrl-C there must still reach the heater off in the finally
        screen.update('Chopper E: heating to %.0fC' % temp, force=True, short='E heat %.0fC' % temp)
        print('Heating hotend to %.0fC...' % temp)
        kl.gcode(heat_script(temp))
        kl.gcode('TEMPERATURE_WAIT SENSOR=extruder MINIMUM=%.0f' % (temp - 3))

        wake_stepper(kl, 'extruder')
        stealth = resolve_extruder_stealth(kl, driver, stealth)
        baseline_regs = autotune_extruder_baseline(kl, driver, baseline_regs)
        untouched = False
        if stealth:
            field, force, _ = stealth
            print('stealthChop is active on the extruder: forcing spreadCycle')
            kl.gcode(tmc.set_fields_script('extruder', {field: force}))

        speed = args.speed
        if speed is None:
            # scan on stock registers — a tuned chopper would mask the very peak we need
            kl.gcode(tmc.set_fields_script('extruder', tmc.stock_chopper(driver, False).fields()))
            print('Scanning filament speeds on Klipper-default registers...')
            curve = []
            for v in speeds:
                magnitude, _ = measure(hw, v, min_temp)
                curve.append((v, magnitude))
                print('  %4.1f mm/s: %.0f' % (v, magnitude))
                screen.update('Chopper E scan %.0f mm/s' % v, short='E scan %.0f mm/s' % v)
            speed = resonant_speed(curve)
            top = max(m for _, m in curve)
            flat = top < 1.5 * statistics.median(m for _, m in curve)
            print('Resonant filament speed: %.1f mm/s%s'
                  % (speed, '  (weak peak — the field may be flat here)' if flat else ''))

        print('Register descent at %.1f mm/s...' % speed)
        winner, cache = descent(hw, kl, driver, speed, min_temp, hearing, screen, space, budget=budget)

        # winner's curse guard: re-measure the descent's top few before recommending
        top = sorted((c for c in cache if cache[c] != float('inf')), key=cache.get)[:VALIDATE_TOP]
        rescored = {}
        for combo in top:
            kl.gcode(tmc.set_fields_script('extruder', combo.fields()))
            scores = []
            for _ in range(2):
                magnitude, clicks = measure(hw, speed, min_temp)
                scores.append(penalized_score(combo, [magnitude], driver, hearing, float(clicks)))
            rescored[combo] = statistics.mean(scores)
            print('  validate %s: %.0f' % (combo.label(), rescored[combo]))
    finally:
        restore_extruder(kl, driver, baseline_regs, stealth, untouched)

    winner = min(rescored, key=rescored.get)
    goal = autotune_goal(settings, 'extruder')
    state = save_winner_state(driver_name, winner, autotune_tag(driver_name, goal), hearing)
    print('\n=== Extruder winner ===')
    print('%s  score %.0f  (f_chop %.1f kHz, h_eff %d)'
          % (winner.label(), rescored[winner],
             tmc.chopper_freq_hz(winner, driver) / 1000.0,
             tmc.effective_hysteresis(winner)))
    print('[tmc%s extruder]' % driver_name)
    for key, value in winner.fields().items():
        print('driver_%s: %d' % (key, value))
    command = ''
    text = 'Chopper E: %s score %.0f' % (winner.label(), rescored[winner])
    if not args.save and state:
        old = tmc.baseline_chopper(baseline_regs, default=driver.default).fields()
        new = dict(old, **winner.fields())
        names = '/'.join(old).upper()
        text = 'E %s at %g mm/s: %s -> %s' % (
            names, speed, '/'.join(map(str, old.values())), '/'.join(map(str, new.values())))
        if goal:
            text += '. Managed by klipper_tmc_autotune'
        changed = 'E' if not goal and old != new else ''
        command = review.publish_measurement('extruder', settings, changed, state, [text])
    screen.final(text + (' — to save: ' + command if command else ''), 'E %s' % winner.compact())
    if args.save:
        from .analyze import _persist, register_options, save_refusal
        from .moonraker import Moonraker
        why = save_refusal(settings, driver_name, 'extruder', fields=winner.fields())
        if why:
            raise SystemExit(why)
        _persist(Moonraker(args.url),
                 [('tmc%s extruder' % driver_name, register_options(winner.fields()))],
                 'the extruder registers')
    elif goal:
        print(autotune_advice(settings, driver_name, 'extruder'))
    elif command:
        print('To save: ' + command)
    else:
        print('Nothing to save. Your registers stay.')
    return 0
