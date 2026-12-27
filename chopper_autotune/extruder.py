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
import time
from dataclasses import dataclass, replace
from pathlib import Path

from . import collect, parameters, review, tmc
from .collect import (HeaterStuck, RunStopped, Screen, _SigtermHold, _motors_free_to_touch,
                      autotune_advice, autotune_carry_over_block, autotune_goal,
                      autotune_start_refusal, autotune_stealth, autotune_tag, capture_stream,
                      confirmed, live_stealth, managed_registers, refuse_autotune_save,
                      refuse_if_printing, refuse_nothing_to_try, round_order, run_restore,
                      show_candidate, unexpected_stealth, wake_stepper)
from .current import check_reported_currents, expected_current
from .dataset import load_json, save_json, valid_magnitude
from .klippy import Klippy, KlippyError, find_socket
from .metrics import transients, vibration_score
from .parameters import AMP_CAP, DEMO_SPEED, STROKE_ACCEL
from .search import DESCENT_ROUNDS, descent_budget, heard_score, multi_start_descent, penalized_score

CRUISE_SEC = 2.4            # oscillation time per measurement
VALIDATE_TOP = 3            # re-measure the best candidates before recommending
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/extruder.json')


def save_winner_state(driver_name: str, winner: tmc.Chopper, autotune: 'str | None',
                      hearing: tmc.Hearing, settings: dict, speed: float, comparison: list,
                      *, compared: 'dict | None' = None) -> dict:
    """Bind the settings at measurement time to the final rounds and the selection."""
    state = {'driver': driver_name, 'fields': winner.fields(), **hearing.manifest_fields(),
             'before': review.measurement_settings(settings, 'E'), 'speed': speed,
             'comparison': comparison}
    if compared is not None and compared != state['before']['registers']:
        state['compared'] = compared
    if autotune:
        state['autotune'] = autotune
    state['id'] = review.review_id([], [state])
    save_json(STATE, state)
    if load_winner_state() != state:
        raise SystemExit('Cannot verify extruder.json. Check disk space and permissions. Nothing saved.')
    return state


def load_winner_state() -> 'dict | None':
    return load_json(STATE) or None


def extruder_context(settings) -> 'tuple[tmc.Driver, str, dict, tuple | None, float]':
    """The extruder's TMC driver, its section name, current registers, the stealthChop
    switch (if configured) and min_extrude_temp."""
    drive = collect.driver_config(settings, 'extruder')
    min_temp = float(settings.get('extruder', {}).get('min_extrude_temp', 170))
    return drive['driver'], drive['driver'].name, drive['baseline'], drive['stealth'], min_temp


@dataclass
class ExtruderHardware:
    kl: Klippy
    target: float
    accel_chip: str
    display: bool


def extruder_hardware(kl: Klippy, target: float) -> ExtruderHardware:
    collect.require_current_klipper(kl)
    chip = collect.resolve_accel_chip(kl.settings(), 'x', lambda: kl.config_sections())
    return ExtruderHardware(kl, target, chip, 'display_status' in kl.object_list())


def check_live(kl: Klippy, driver: tmc.Driver, baseline: dict, restored_stealth: 'bool | None' = None):
    """Check the current even when klipper_tmc_autotune supplies the chopper registers.
    On exit compare with the baseline captured after enabling the motor."""
    settings = kl.settings()
    section = 'tmc%s extruder' % driver.name
    check_reported_currents(kl, {section: expected_current(driver.name, settings[section])})
    original = tmc.baseline_chopper(baseline, default=driver.default)
    if restored_stealth is not None:
        if collect.live_chopper(kl, 'extruder', driver) != original.fields():
            raise RunStopped('Cannot confirm the original extruder registers. Check DUMP_TMC STEPPER=extruder.')
        if driver.spreadcycle_switch and live_stealth(kl, 'extruder', driver) != restored_stealth:
            raise RunStopped('Cannot confirm the original extruder mode. Check DUMP_TMC STEPPER=extruder.')
        return
    if autotune_goal(settings, 'extruder') is not None:
        return
    live = collect.chopper_before_motion(kl, 'extruder', original)
    if live is None:
        raise RunStopped('Cannot read CHOPCONF. Check DUMP_TMC STEPPER=extruder before tuning.')
    for field, value in original.fields().items():
        if live[field] != value:
            raise RunStopped('Temporary extruder %s=%d differs from loaded %d. Check DUMP_TMC '
                             'STEPPER=extruder before tuning. No filament moved.'
                             % (field.upper(), live[field], value))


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
    return 'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=%s' % (int(temp) if temp == int(temp) else temp)


def oscillation(speed: float, amp: float, cycles: int) -> str:
    lines = []
    for _ in range(cycles):
        lines.append('FORCE_MOVE STEPPER=extruder DISTANCE=%.2f VELOCITY=%.2f ACCEL=%d'
                     % (amp, speed, STROKE_ACCEL))
        lines.append('FORCE_MOVE STEPPER=extruder DISTANCE=-%.2f VELOCITY=%.2f ACCEL=%d'
                     % (amp, speed, STROKE_ACCEL))
    return '\n'.join(lines)


def resonant_speed(curve: 'list[tuple[float, float]]') -> float:
    """The filament speed with the strongest vibration — the regime where register
    differences are measurable at all (off-resonance the field is flat, measured)."""
    return max(curve, key=lambda point: point[1])[0]


# Allow the same 3 C undershoot as the initial heat-up, and bound overshoot too.
TEMP_WINDOW = 3.
HEAT_TIMEOUT = 300.     # bound the wait for a cold hotend or a slow cooldown


def hotend_ready(kl: Klippy, min_temp: float, target: float, *, waiting=False) -> bool:
    """FORCE_MOVE bypasses Klipper's check. Kalico can allow cold extrusion even below
    the configured minimum, so require both the reading and the firmware's permission."""
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    try:
        fields = ['temperature', 'can_extrude', 'target']
        result = kl.request('objects/query', {'objects': {'extruder': fields}})
        status = result['status']['extruder']
        temp, ready = status['temperature'], status['can_extrude']
    except (KlippyError, OSError, KeyError, TypeError) as error:
        raise RunStopped('Cannot check the extruder (%s). Check Klipper and the hotend before retrying.'
                         % error) from error
    if type(temp) not in (int, float) or not math.isfinite(temp) or type(ready) is not bool:
        raise RunStopped('Extruder stopped. Invalid temperature=%s, can_extrude=%s.' % (temp, ready))
    if type(status.get('target')) not in (float, int) or status['target'] != target:
        raise RunStopped('Extruder stopped. Expected target %g C, Klipper reports %s. '
                         'Check temperature controls.' % (target, status.get('target')))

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
    # M105 rounds to tenths. Check the precise Klipper reading as well.
    if not math.isfinite(current) or current <= 0:
        raise RunStopped('Extruder stopped. M105 reports %s. Check the hotend sensor.' % fields[0])
    low, high = max(min_temp, target - TEMP_WINDOW), target + TEMP_WINDOW
    if ready and low <= temp <= high and round(low, 1) <= current <= round(high, 1):
        return True
    if waiting:
        return False
    raise RunStopped('Extruder stopped. Temperature=%g C, M105 %s, can_extrude=%s. '
                     'Check TEMP=%g and min_extrude_temp (%g C).' % (
                         temp, fields[0], ready, target, min_temp))


def wait_for_heat(kl: Klippy, min_temp: float, target: float):
    # A long TEMPERATURE_WAIT holds the G-code queue that CHOPPER_STOP needs.
    deadline = time.monotonic() + HEAT_TIMEOUT
    while not hotend_ready(kl, min_temp, target, waiting=True):
        if time.monotonic() >= deadline:
            raise RunStopped('Extruder timed out waiting for %g C. Check the heater, sensor '
                             'and min_extrude_temp (%g C).' % (target, min_temp))
        time.sleep(1)


def heater_off(kl: Klippy):
    try:
        kl.gcode(heat_script(0))
        reply = kl.request('objects/query', {'objects': {'extruder': ['target']}})
        target = reply['status']['extruder']['target']
    except (KlippyError, OSError, TypeError, KeyError) as error:
        raise HeaterStuck('Cannot confirm heater shutdown (%s). Check the hotend target now.'
                          % error) from error
    if type(target) not in (int, float) or target != 0:
        raise HeaterStuck('Cannot confirm heater shutdown. Check the hotend target now.')


def measure(hw, speed: float, min_temp: float) -> 'tuple[float, int]':
    amp = min(AMP_CAP, max(0.8, speed * 0.5))
    cycles = max(2, int(CRUISE_SEC / (2 * amp / speed)))
    duration = min(2.0, cycles * 2 * amp / speed - 0.2)
    before = hw.kl.overflows
    _, samples = capture_stream(hw, oscillation(speed, amp, cycles), duration,
                                check=lambda: hotend_ready(hw.kl, min_temp, hw.target))
    if hw.kl.overflows != before:
        raise RunStopped('Accelerometer overflow during extruder measurement. Check the sensor connection.')
    magnitude = vibration_score(samples, 0.0)['median_magnitude']
    if not valid_magnitude(magnitude):
        raise RunStopped('Invalid extruder vibration. Check the accelerometer.')
    return magnitude, transients(samples)['clicks']


def descent(hw, kl, driver, speed: float, min_temp: float, hearing: tmc.Hearing, screen: Screen,
            space: tmc.Space, rounds: int = DESCENT_ROUNDS,
            budget: 'int | None' = None, start: 'tmc.Chopper | None' = None) -> 'tuple[tmc.Chopper, dict]':
    """Multi-start coordinate descent (search.py — the same engine as the axis tune:
    joint tbl+toff phase and spanning hend seeds, closing the measured toff x hend
    blind spot a per-field single-start walk re-created), evaluating each candidate
    live on the extruder; the cache makes converging starts nearly free."""
    cache = {}
    measured = 0

    def evaluate(combo):
        nonlocal measured
        if combo not in cache and (tmc.validate(combo, driver) is not None
                                   or hearing.skips(combo, driver)):
            cache[combo] = float('inf')
        if combo not in cache:
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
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
                                 space.nearest(start or tmc.stock_chopper(driver, False), driver),
                                 evaluate, rounds)
    return winner, cache


def compare(hw, kl, driver, speed, min_temp, hearing, current, cache, extra=()):
    """Alternate the owner's registers, defaults and finalists at one filament speed."""
    stock = tmc.stock_chopper(driver, False)
    top = sorted((c for c in cache if math.isfinite(cache[c])), key=cache.get)[:VALIDATE_TOP]
    ordered = [current, *extra, stock, *top]
    for combo in ordered:
        problem = tmc.validate(combo, driver)
        if problem is not None:
            raise RunStopped('Refusing to test invalid extruder registers %s (%s).'
                             % (combo.label(), problem))
    trials = {combo: dict(fields=combo.fields(), candidate=combo in top, magnitudes=[], clicks=[])
              for combo in ordered if not hearing.skips(combo, driver)}
    for index in range(collect.BACK_TO_BACK_ROUNDS):
        for combo in round_order(list(trials), index):
            if hasattr(kl, 'is_printing'):
                refuse_if_printing(kl)
            kl.gcode(tmc.set_fields_script('extruder', combo.fields()))
            magnitude, clicks = measure(hw, speed, min_temp)
            trials[combo]['magnitudes'].append(magnitude)
            trials[combo]['clicks'].append(clicks)
    for combo, trial in trials.items():
        print('  %s%s: mean vibration %.1f, %d clicks, search edge penalty %.1f%%'
              % (combo.label(), ' (yours)' if combo == current else ' (defaults)' if combo == stock else '',
                 statistics.mean(trial['magnitudes']), sum(trial['clicks']),
                 100 * tmc.edge_penalty(combo, driver, hearing)))
    return list(trials.values())


def select_winner(comparison: list, current: tmc.Chopper, driver: tmc.Driver,
                  hearing: tmc.Hearing) -> tmc.Chopper:
    """Only a consistent improvement over the owner's actual settings justifies a change."""
    rounds = collect.BACK_TO_BACK_ROUNDS
    trials = {}
    candidates = set()
    for trial in comparison:
        combo = tmc.Chopper(**trial['fields'])
        if tmc.validate(combo, driver) is not None:
            return current
        if trial['candidate'] is True:
            candidates.add(combo)
        values, clicks = trial['magnitudes'], trial['clicks']
        if (len(values) != rounds or len(clicks) != rounds or not all(map(valid_magnitude, values))
                or any(type(n) is not int or n < 0 for n in clicks)
                or combo in trials or hearing.skips(combo, driver)):
            return current
        scores = [heard_score(combo, [v], driver, hearing, c) for v, c in zip(values, clicks)]
        trials[combo] = (values, clicks, scores)
    stock = tmc.stock_chopper(driver, False)
    if current not in trials or (stock not in trials and not hearing.skips(stock, driver)):
        return current
    original, old_clicks, old_scores = trials[current]
    eligible = {}
    for combo, (values, clicks, scores) in trials.items():
        if (combo in candidates and all(a < b for a, b in zip(values, original))
                and all(a <= b for a, b in zip(clicks, old_clicks))
                and all(a < b for a, b in zip(scores, old_scores))
                and review.vibration_ratio(values, original) > 1):
            eligible[combo] = statistics.mean(scores)
    return min(eligible, key=lambda c: (eligible[c], c.sort_key())) if eligible else current


def comparison_refusal(state: dict, settings: dict) -> str:
    """Also applies to SAVE_LAST and batches without a panel review code."""
    invalid = 'Missing or invalid extruder comparison. Run CHOPPER_EXTRUDER again before saving E.'
    if not isinstance(state, dict):
        return invalid
    data = state.copy()
    recorded_id = data.pop('id', None)
    if recorded_id != review.review_id([], [data]):
        return invalid
    try:
        driver = tmc.DRIVERS[state['driver']]
        before = state['before']
        compared = state.get('compared', before['registers'])
        current = replace(tmc.Chopper(**compared), tpfd=None)
        if tmc.validate(current, driver) is not None:
            return invalid
        hearing = tmc.Hearing.of(recorded=state)
        winner = select_winner(state['comparison'], current, driver, hearing)
        if winner == current or winner.fields() != state['fields']:
            return invalid
        now = review.measurement_settings(settings, 'E')
        for key, value in now.items():
            if (key == 'autotune' and driver.name == '2208' and value is None
                    and isinstance(before.get(key), str)):
                continue
            if before.get(key) != value:
                return 'Extruder comparison expired. Check %s and repeat CHOPPER_EXTRUDER.' % key
        loaded = replace(tmc.Chopper(**now['registers']), tpfd=None)
        if loaded != current:
            measured = {tmc.Chopper(**row['fields']) for row in state['comparison']
                        if isinstance(row, dict) and isinstance(row.get('fields'), dict)}
            if loaded not in measured:
                return ('Loaded extruder registers %s were not compared. '
                        'Run CHOPPER_EXTRUDER again before saving E.' % loaded.label())
            if winner == loaded or select_winner(state['comparison'], loaded, driver, hearing) != winner:
                return ('Extruder candidate %s is not quieter than loaded registers %s. '
                        'Keep your settings or run CHOPPER_EXTRUDER again.'
                        % (winner.label(), loaded.label()))
    except (KeyError, TypeError, ValueError, SystemExit, AttributeError):
        return invalid
    return ''


def restore_extruder(kl: Klippy, driver: tmc.Driver, baseline: dict, stealth, untouched: bool,
                     hold: '_SigtermHold | None' = None):
    # Enable before writing so Klipper can switch the driver off again even without an enable pin.
    def registers():
        if not untouched:
            wake_stepper(kl, 'extruder')
            fields = tmc.baseline_chopper(baseline, default=driver.default).fields()
            kl.gcode(tmc.set_fields_script('extruder', fields))

    def mode():
        if not untouched and stealth:
            kl.gcode(tmc.set_fields_script('extruder', {stealth[0]: stealth[2]}))

    def verify():
        if not untouched:
            check_live(kl, driver, baseline, bool(stealth))

    def disable_motor():
        if _motors_free_to_touch(kl):
            kl.gcode('SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0')

    run_restore(lambda: heater_off(kl), registers, mode, verify, disable_motor, hold=hold)


def extruder_show(kl: Klippy, speed: float, driver: tmc.Driver, baseline_regs: dict,
                  stealth: 'tuple | None', temp: float, min_temp: float) -> int:
    """Audible before/after for the E motor, the E analogue of CHOPPER_DEMO: 2 rounds, each
    measuring once on Klipper defaults and once on the extruder's registers (its config's,
    or those klipper_tmc_autotune runs, read live), in round_order, at `speed` mm/s of
    filament. Refuses an extruder whose config gives Klipper defaults; heats like the tune
    does."""
    stock = tmc.stock_chopper(driver, False)
    configured = replace(tmc.baseline_chopper(baseline_regs, default=driver.default), tpfd=None)
    if autotune_goal(kl.settings(), 'extruder') is None:
        problem = tmc.validate(configured, driver)
        if problem is not None:
            raise SystemExit('Current extruder registers %s are invalid (%s).'
                             % (configured.label(), problem))
        if configured == stock:
            raise SystemExit('the extruder is untuned (registers are Klipper defaults) — '
                             'run CHOPPER_EXTRUDER first, there is nothing to compare')
    hw = extruder_hardware(kl, temp)
    check_live(kl, driver, baseline_regs)
    kl.subscribe_accel(hw.accel_chip)
    screen = Screen(kl, hw.display)
    magnitudes = {'defaults': [], 'tuned': []}
    untouched = True
    hold = _SigtermHold()
    try:
        # the heater goes on INSIDE the try — a SIGTERM during the long heat-up must
        # still reach the heater off in the finally
        screen.update('Chopper E show: heating to %.0fC' % temp, force=True,
                      short='E heat %.0fC' % temp)
        kl.gcode(heat_script(temp))
        wait_for_heat(kl, min_temp, temp)
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
        wake_stepper(kl, 'extruder')
        check_live(kl, driver, baseline_regs)
        stealth = resolve_extruder_stealth(kl, driver, stealth)
        baseline_regs = autotune_extruder_baseline(kl, driver, baseline_regs)
        tuned = replace(tmc.baseline_chopper(baseline_regs, default=driver.default), tpfd=None)
        problem = tmc.validate(tuned, driver)
        if problem is not None:
            raise RunStopped('Live extruder registers %s are invalid (%s). '
                             'Check DUMP_TMC STEPPER=extruder.' % (tuned.label(), problem))
        if tuned == stock:
            raise RunStopped('The extruder runs the default registers. Nothing to compare.')
        untouched = False
        if stealth:
            # chopper registers only act in spreadCycle: without the force, both phases
            # would measure stealthChop vs stealthChop and report a fake 1.0x
            kl.gcode(tmc.set_fields_script('extruder', {stealth[0]: stealth[1]}))
        sets = [('defaults', stock.fields()), ('tuned', tuned.fields())]
        for round_no in (1, 2):
            for label, fields in round_order(sets, round_no - 1):
                if hasattr(kl, 'is_printing'):
                    refuse_if_printing(kl)
                kl.gcode(tmc.set_fields_script('extruder', fields))
                screen.update('E %d/2: %s' % (round_no, label.upper()), force=True,
                              short='E %d/2 %s' % (round_no, label.upper()))
                print(' round %d: %s (%s)' % (round_no, label, fields))
                magnitude, _ = measure(hw, speed, min_temp)
                magnitudes[label].append(magnitude)
                print('   magnitude %.0f' % magnitude)
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        restore_extruder(kl, driver, baseline_regs, stealth, untouched, hold=hold)

    d = sum(magnitudes['defaults']) / len(magnitudes['defaults'])
    t = sum(magnitudes['tuned']) / len(magnitudes['tuned'])
    from .demo import gain, round_result, write_state
    write_state('extruder', tmc.baseline_chopper(baseline_regs, default=driver.default), d / t)
    screen.final(round_result('Extruder', d, t), 'E %s' % gain(d, t, short=True))
    return 0


def run_extruder(args) -> int:
    if args.save_last:
        from .analyze import run_save_latest
        return run_save_latest(args, 'E')
    completed = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        code = extruder_tune(kl, args)
        completed = code == 0
        return code
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and not getattr(args, '_summary_persisted', False):
            summary.refresh_safely(kl_cfg,
                                   settings_source='live' if kl_cfg else 'offline',
                                   only_if_home_exists=not completed)


def extruder_tune(kl: Klippy, args) -> int:
    parameters.check_extruder_flags(args)
    if args.save_last:                              # persist the stored winner, no re-tune
        from .analyze import run_save_latest
        return run_save_latest(args, 'E')

    speed = parameters.extruder_speed(args)
    if not args.dry_run and not args.demo:
        review.invalidate()
    settings = kl.settings()
    driver, driver_name, baseline_regs, stealth, min_temp = extruder_context(settings)
    if args.save:
        refuse_autotune_save(settings, driver_name, 'extruder')    # before the heat-up
    temp = float(args.temp)
    if not math.isfinite(min_temp):
        raise SystemExit('TEMP and min_extrude_temp must be finite temperatures')
    if temp < min_temp:
        raise SystemExit('TEMP=%g is below min_extrude_temp (%g C). '
                         'Check the temperature required for your filament.' % (temp, min_temp))
    heat_warn = ('Extruder heats the hotend to %.0fC and moves loaded filament immediately; '
                 'check filament suitability and stay until the heater turns off' % temp)
    if (not args.save and not args.demo and not args.dry_run
            and not getattr(args, 'allow_autotune', False)
            and autotune_goal(settings, 'extruder') is not None):
        from .cli import command_line
        raise SystemExit(autotune_start_refusal(
            driver_name, 'extruder', settings=settings,
            allow_preview=command_line('extruder', args, allow_autotune=True, dry_run=True),
            allow_command=command_line('extruder', args, allow_autotune=True, dry_run=False),
            action_warning=heat_warn))
    if args.demo:
        # the demo heats and force-moves exactly like the tune: same guards apply
        print('Extruder demo: Klipper defaults vs the saved registers at %g mm/s of filament. '
              'The hotend will HEAT to %.0fC (filament stays in)' % (speed, temp))
        if args.dry_run:
            return 0
        if not confirmed(args):
            return 1
        refuse_if_printing(kl)
        return extruder_show(kl, speed, driver, baseline_regs, stealth, temp, min_temp)
    speeds = range(args.min_speed, args.max_speed + 1)
    hearing = tmc.Hearing.of(args)
    space = tmc.Space.of(args)
    refuse_nothing_to_try(driver, space, hearing)   # before the heat-up

    stock = tmc.stock_chopper(driver, False)
    if speed is None and hearing.skips(stock, driver):
        raise SystemExit('SKIP_AUDIBLE excludes the default registers used for the scan. Set SPEED.')
    goal = autotune_goal(settings, 'extruder')
    configured = replace(tmc.baseline_chopper(baseline_regs, default=driver.default), tpfd=None)
    configured_problem = tmc.validate(configured, driver)
    if goal is None:
        if configured_problem is not None:
            raise SystemExit('Current extruder registers %s are invalid (%s).'
                             % (configured.label(), configured_problem))
        if hearing.skips(configured, driver):
            raise SystemExit('SKIP_AUDIBLE excludes the current extruder settings. Cannot compare them.')
        extra_configured = ()
    elif driver_name == '2208' and configured != stock:
        if configured_problem is not None or hearing.skips(configured, driver):
            why = configured_problem or 'excluded by SKIP_AUDIBLE'
            print('Note: configured extruder registers %s are not compared (%s); re-run '
                  'CHOPPER_EXTRUDER after removing [autotune_tmc extruder] before saving.'
                  % (configured.label(), why))
            extra_configured = ()
        else:
            extra_configured = (configured,)
    else:
        extra_configured = ()
    max_compared = 2 + VALIDATE_TOP + len(extra_configured)
    compared_words = {5: 'five', 6: 'six'}
    budget = descent_budget(driver, space, hearing=hearing)
    print('Extruder chopper tune: tmc%s, current registers %s' % (
        driver_name, baseline_regs or stock.fields()))
    print('Registers the run tries: %s' % space.text())
    print('  hotend will HEAT to %.0fC (filament stays in); scan %s mm/s on stock '
          'registers%s; then a multi-start register descent at the resonance '
          '(about %d candidates at %.0fs each, then four rounds with up to %s settings)'
          % (temp, '%g..%g' % (speeds[0], speeds[-1]) if speed is None else speed,
             '' if speed is None else ' (skipped, SPEED given)', budget, CRUISE_SEC + 0.6,
             compared_words.get(max_compared, str(max_compared))))
    if args.dry_run:
        from .cli import command_line
        if goal is not None and not getattr(args, 'allow_autotune', False):
            print('Note: %s' % autotune_advice(settings, driver_name, 'extruder'))
            block = autotune_carry_over_block(settings, driver_name, 'extruder')
            if block:
                print(block)
            print('Preview unsaved measurement: %s'
                  % command_line('extruder', args, allow_autotune=True, dry_run=True))
            print('To measure without saving (%s): %s'
                  % (heat_warn,
                     command_line('extruder', args, allow_autotune=True, dry_run=False)))
        elif getattr(args, 'allow_autotune', False):
            print('Note: ALLOW_AUTOTUNE=1 measures without saving. Running without DRY_RUN=1 '
                  '(%s): %s' % (heat_warn, command_line('extruder', args, dry_run=False)))
        return 0
    if not confirmed(args):
        return 1

    refuse_if_printing(kl)
    Path(STATE).unlink(missing_ok=True)
    hw = extruder_hardware(kl, temp)
    check_live(kl, driver, baseline_regs)
    kl.subscribe_accel(hw.accel_chip)
    screen = Screen(kl, hw.display)

    untouched = True
    hold = _SigtermHold()
    try:
        # the heater goes on INSIDE the try: heating is the longest wait of the whole
        # run, and a SIGTERM/Ctrl-C there must still reach the heater off in the finally
        screen.update('Chopper E: heating to %.0fC' % temp, force=True, short='E heat %.0fC' % temp)
        print('Heating hotend to %.0fC...' % temp)
        kl.gcode(heat_script(temp))
        wait_for_heat(kl, min_temp, temp)
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)

        wake_stepper(kl, 'extruder')
        check_live(kl, driver, baseline_regs)
        stealth = resolve_extruder_stealth(kl, driver, stealth)
        baseline_regs = autotune_extruder_baseline(kl, driver, baseline_regs)
        old = tmc.baseline_chopper(baseline_regs, default=driver.default)
        current = replace(old, tpfd=None)
        live_problem = tmc.validate(current, driver)
        if live_problem is not None:
            raise RunStopped('Live extruder registers %s are invalid (%s). '
                             'Check DUMP_TMC STEPPER=extruder.' % (current.label(), live_problem))
        if hearing.skips(current, driver):
            raise RunStopped('SKIP_AUDIBLE excludes the current extruder settings. Cannot compare them.')
        untouched = False
        if stealth:
            field, force, _ = stealth
            print('stealthChop is active on the extruder: forcing spreadCycle')
            kl.gcode(tmc.set_fields_script('extruder', {field: force}))
        if speed is None:
            # scan on stock registers — a tuned chopper would mask the very peak we need
            kl.gcode(tmc.set_fields_script('extruder', stock.fields()))
            print('Scanning filament speeds on Klipper-default registers...')
            curve = []
            for v in speeds:
                magnitude, _ = measure(hw, float(v), min_temp)
                curve.append((v, magnitude))
                print('  %4.1f mm/s: %.0f' % (v, magnitude))
                screen.update('Chopper E scan %.0f mm/s' % v, short='E scan %.0f mm/s' % v)
            speed = resonant_speed(curve)
            top = max(m for _, m in curve)
            flat = top < 1.5 * statistics.median(m for _, m in curve)
            print('Resonant filament speed: %.1f mm/s%s'
                  % (speed, '  (weak peak — the field may be flat here)' if flat else ''))

        print('Register descent at %.1f mm/s...' % speed)
        _, cache = descent(hw, kl, driver, speed, min_temp, hearing, screen, space,
                           budget=budget, start=current)
        extra = tuple(c for c in extra_configured if c != current)
        comparison = compare(hw, kl, driver, speed, min_temp, hearing, current, cache, extra=extra)
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        restore_extruder(kl, driver, baseline_regs, stealth, untouched, hold=hold)

    winner = select_winner(comparison, current, driver, hearing)
    goal = autotune_goal(settings, 'extruder')
    state = save_winner_state(driver_name, winner, autotune_tag(driver_name, goal), hearing,
                              settings, speed, comparison, compared=current.fields())
    if winner == current:
        text = 'E at %g mm/s: no clear improvement over your settings. Keeping %s.' % (speed, current.compact())
        if not args.save:
            review.publish_measurement('extruder', settings, '', state, [text])
        print(text)
        screen.final(text, 'E kept yours')
        return 0
    print('\n=== Extruder winner ===')
    print('%s (f_chop %.1f kHz, h_eff %d)'
          % (winner.label(), tmc.chopper_freq_hz(winner, driver) / 1000.0,
             tmc.effective_hysteresis(winner)))
    print('[tmc%s extruder]' % driver_name)
    for key, value in winner.fields().items():
        print('driver_%s: %d' % (key, value))
    command = ''
    by_combo = {tmc.Chopper(**t['fields']): t['magnitudes'] for t in comparison}
    delta = review.vibration(by_combo[winner], by_combo[current])
    text = 'Chopper E: %s vibration %s' % (winner.label(), delta)
    if not args.save:
        old = old.fields()
        new = dict(old, **winner.fields())
        names = '/'.join(old).upper()
        text = 'E %s at %g mm/s: %s -> %s' % (
            names, speed, '/'.join(map(str, old.values())), '/'.join(map(str, new.values())))
        text += '. Vibration ' + delta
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
        mk = Moonraker(args.url)
        checked = review.ExtruderSave(state)
        checked.check(mk.settings())
        from . import summary
        summary.refresh_safely(settings, settings_source='live')
        args._summary_persisted = True
        _persist(mk, [('tmc%s extruder' % driver_name, register_options(winner.fields()))],
                 'the extruder registers', (), checked)
    elif goal:
        print(autotune_advice(settings, driver_name, 'extruder'))
    elif command:
        print('To save: ' + command)
    else:
        print('Nothing to save. Your registers stay.')
    return 0
