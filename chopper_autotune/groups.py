"""Klipper drive-group, driver-address, travel-bound, and accelerometer-binding discovery.

Models both classic stepper_x/stepper_y (+ AWD stepper_x1..N) kinematics and Klipper's
generic_cartesian ([carriage ...], [dual_carriage ...], [extra_carriage ...], [stepper ...])
purely from Klipper configuration relationships — without brand or motor-name heuristics
and without importing NumPy or sending G-code.
"""
from __future__ import annotations

from dataclasses import dataclass
import itertools
import math
import re
from typing import Any, Mapping, Sequence

from . import tmc
from .klippy import ACCEL_SECTIONS, accel_command_chip
from .parameters import motor_label

SUPPORTED_KINEMATICS = ('cartesian', 'limited_cartesian', 'corexy', 'limited_corexy')
KINEMATICS = SUPPORTED_KINEMATICS
VALID_AXES = ('x', 'y', 'z')
STEP_OPTIONS = ('rotation_distance', 'gear_ratio', 'full_steps_per_rotation', 'microsteps')
RUNNING_OPTIONS = (
    'run_current', 'hold_current', 'stealthchop_threshold', 'coolstep_threshold',
    'driver_semin', 'driver_semax', 'driver_seup', 'driver_sedn', 'driver_seimin',
    'driver_sfilt', 'high_velocity_threshold', 'driver_vhighfs', 'driver_vhighchm',
    'interpolate',
)
_CARRIAGE_TERM_SPLIT_RE = re.compile(r'[+-]')
_TMC_SECTION_RE = re.compile(r'^tmc([0-9a-z_]+)\s+(.+)$')


def gear_factor(ratio) -> float:
    """[stepper] gear_ratio as Klipper keeps it in settings ([[80, 16]]) or text ('80:16, 2:1')."""
    if not ratio:
        return 1.0
    pairs = [pair.split(':') for pair in ratio.split(',')] if isinstance(ratio, str) else ratio
    factor = 1.0
    for a, b in pairs:
        factor *= float(a) / float(b)
    return factor


def step_option(settings: dict, stepper: str, option: str) -> 'float | None':
    """How the stepper's section sets this part of its step distance, as one number."""
    section = settings.get(stepper)
    if not isinstance(section, dict):
        section = {}
    if option == 'gear_ratio':
        try:
            return gear_factor(section.get('gear_ratio'))
        except (TypeError, ValueError, ZeroDivisionError):
            return None
    default = 200 if option == 'full_steps_per_rotation' else None
    value = section.get(option, default)
    if value is None:
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def supported_driver_of(settings: dict, stepper: str) -> 'str | None':
    """The supported TMC model ('2209', '5160', ...) of [tmcXXXX <stepper>], or None."""
    key = stepper.lower()
    return next((name for name in tmc.DRIVERS if ('tmc%s %s' % (name, key)) in settings), None)


def classic_rail_twins(settings: dict, axis: str, *, include_driver_only: bool = False) -> 'list[str]':
    """Extra steppers on a classic rail (stepper_x1..N up to the first gap)."""
    twins = []
    for index in range(1, 99):
        name = 'stepper_%s%d' % (axis, index)
        present = name in settings
        if not present and include_driver_only:
            present = (
                supported_driver_of(settings, name) is not None
                or tmc.autotune_goal(settings, name) is not None
            )
        if not present:
            break
        twins.append(name)
    return twins


def classic_rail_steppers(settings: dict, axis: str, *, include_driver_only: bool = False) -> 'list[str]':
    """Every stepper of a classic axis rail: stepper_x followed by stepper_x1..N."""
    return ['stepper_' + axis] + classic_rail_twins(
        settings, axis, include_driver_only=include_driver_only)


@dataclass(frozen=True)
class DriverBinding:
    stepper_section: str
    stepper_key: str
    tmc_section: 'str | None'
    driver_model: 'str | None'
    supported_driver: bool
    tmc_command_stepper: 'str | None'
    autotune_section: 'str | None'
    autotune_goal: 'str | None'
    kin_coeffs: 'tuple[tuple[str, float], ...]'
    issues: 'tuple[str, ...]'


@dataclass(frozen=True)
class TravelBounds:
    rail_section: 'str | None'
    position_min: 'float | None'
    position_max: 'float | None'
    position_endstop: 'float | None'
    safe_distance: 'float | None'
    derived_safe_distance: 'float | None'
    complete: bool
    span: 'float | None'
    issues: 'tuple[str, ...]'


@dataclass(frozen=True)
class SensorBinding:
    status: str  # 'config_only' | 'unverified_carriage' | 'ambiguous' | 'missing'
    chip_section: 'str | None'
    candidate_sections: 'tuple[str, ...]'
    command_chips: 'tuple[str, ...]'
    case_unconfirmed: bool
    reason: str


@dataclass(frozen=True)
class DriveGroup:
    group_key: str
    label: 'str | None'
    axes: 'tuple[str, ...]'
    kind: str  # 'single' | 'coupled_rail' | 'idex_primary' | 'idex_dual' | 'mixed_kinematics' | 'z_axis' | 'unresolved'
    carriages: 'tuple[str, ...]'
    root_carriage: 'str | None'
    peer_carriages: 'tuple[str, ...]'
    drivers: 'tuple[DriverBinding, ...]'
    travel: TravelBounds
    sensor: SensorBinding
    live_carriage_mode: 'str | None'
    live_peer_modes: 'tuple[tuple[str, str], ...]'
    config_issues: 'tuple[str, ...]'
    warnings: 'tuple[str, ...]'
    missing_runtime_data: 'tuple[str, ...]'
    motion_supported: bool
    motion_blockers: 'tuple[str, ...]'

    @property
    def coupled_motors(self) -> bool:
        return len(self.drivers) > 1


@dataclass(frozen=True)
class KinematicsLayout:
    kinematics: str
    supported_xy_motion: bool
    xy_groups: 'tuple[DriveGroup, ...]'
    z_groups: 'tuple[DriveGroup, ...]'
    extruder: 'DriverBinding | None'
    extra_extruders: 'tuple[DriverBinding, ...]'
    config_errors: 'tuple[str, ...]'
    exact_case_known: bool


def _finite_float(value) -> 'float | None':
    if value is None or isinstance(value, bool):
        return None
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _build_case_map(config_sections: 'Sequence[str] | Mapping[str, Any]') -> 'dict[str, str]':
    names = list(config_sections.keys()) if isinstance(config_sections, Mapping) else list(config_sections or ())
    case_map: 'dict[str, str]' = {}
    ambiguous: 'set[str]' = set()
    for raw in names:
        if not isinstance(raw, str) or not raw.strip():
            continue
        clean = raw.strip()
        low = clean.lower()
        if low in ambiguous:
            continue
        if low in case_map and case_map[low] != clean:
            del case_map[low]
            ambiguous.add(low)
        else:
            case_map[low] = clean
    return case_map


def _scan_tmc_index(settings: dict, case_map: 'dict[str, str]', exact_case: bool):
    """Index all [tmc* <target>] sections and detect duplicates or STEPPER= mux collisions."""
    by_target: 'dict[str, list[tuple[str, str, str]]]' = {}
    by_mux: 'dict[str, list[str]]' = {}
    orphan_errors: 'list[str]' = []

    for sec_low in sorted(settings):
        if not isinstance(sec_low, str):
            continue
        match = _TMC_SECTION_RE.match(sec_low)
        if not match:
            continue
        sec_disp = case_map.get(sec_low, sec_low)
        parts = sec_disp.split()
        if len(parts) < 2:
            continue
        model = parts[0][3:].lower()
        target_disp = ' '.join(parts[1:])
        target_low = target_disp.lower()
        mux_name = parts[-1]
        mux_key = mux_name if exact_case else mux_name.lower()
        by_target.setdefault(target_low, []).append((sec_disp, model, mux_name))
        by_mux.setdefault(mux_key, []).append(sec_disp)
        if target_low not in settings:
            orphan_errors.append(
                '[%s] targets missing stepper section [%s]' % (sec_disp, target_disp))

    collisions: 'dict[str, tuple[str, ...]]' = {
        mux_key: tuple(secs) for mux_key, secs in by_mux.items() if len(secs) > 1
    }
    return by_target, collisions, orphan_errors


def _bind_driver(settings: dict, stepper_low: str, case_map: 'dict[str, str]',
                 exact_case: bool, tmc_by_target: dict, tmc_collisions: dict,
                 kin_coeffs: 'tuple[tuple[str, float], ...]' = ()) -> DriverBinding:
    stepper_disp = case_map.get(stepper_low, stepper_low)
    issues: 'list[str]' = []
    entries = tmc_by_target.get(stepper_low, ())
    tmc_sec: 'str | None' = None
    model: 'str | None' = None
    mux_name: 'str | None' = None
    supported = False

    if not entries:
        issues.append('[%s] has no TMC driver section' % stepper_disp)
    elif len(entries) > 1:
        tmc_sec, model, mux_name = entries[0]
        issues.append('[%s] has multiple TMC driver sections (%s)'
                      % (stepper_disp, ', '.join('[%s]' % e[0] for e in entries)))
    else:
        tmc_sec, model, mux_name = entries[0]
        if model in tmc.DRIVERS:
            supported = True
        else:
            issues.append('[%s] uses unsupported TMC driver model tmc%s' % (tmc_sec, model))

    if mux_name is not None:
        mux_key = mux_name if exact_case else mux_name.lower()
        colliding = tmc_collisions.get(mux_key)
        if colliding:
            supported = False
            issues.append(
                'TMC G-code STEPPER=%s collides across %s'
                % (mux_name, ', '.join('[%s]' % s for s in colliding)))

    auto_low = 'autotune_tmc ' + stepper_low
    auto_sec: 'str | None' = None
    auto_goal = tmc.autotune_goal(settings, stepper_low)
    if auto_goal is not None:
        auto_sec = case_map.get(auto_low, auto_low)
    elif ' ' in stepper_low:
        short_low = stepper_low.split()[-1]
        short_auto = 'autotune_tmc ' + short_low
        if short_auto in settings:
            short_disp = case_map.get(short_auto, short_auto)
            issues.append(
                '[%s] uses short stepper name; check full section name [autotune_tmc %s]'
                % (short_disp, stepper_disp))

    return DriverBinding(
        stepper_section=stepper_disp,
        stepper_key=stepper_low,
        tmc_section=tmc_sec,
        driver_model=model,
        supported_driver=supported,
        tmc_command_stepper=mux_name,
        autotune_section=auto_sec,
        autotune_goal=auto_goal,
        kin_coeffs=kin_coeffs,
        issues=tuple(issues),
    )


def _read_rail_bounds(settings: dict, rail_low: 'str | None', rail_disp: 'str | None',
                      *, is_dual: bool = False,
                      require_endstop: bool = True,
                      primary_bounds: 'TravelBounds | None' = None,
                      printer_limits_ok: bool = True,
                      printer_limit_issues: 'Sequence[str]' = ()) -> TravelBounds:
    if rail_low is None or rail_low not in settings or not isinstance(settings.get(rail_low), dict):
        return TravelBounds(
            rail_section=rail_disp, position_min=None, position_max=None,
            position_endstop=None, safe_distance=None, derived_safe_distance=None,
            complete=False, span=None,
            issues=('missing carriage/stepper bounds section',) + tuple(printer_limit_issues),
        )
    opts = settings[rail_low]
    issues: 'list[str]' = []
    if require_endstop and not str(opts.get('endstop_pin') or '').strip():
        issues.append('[%s] is missing endstop_pin' % rail_disp)

    raw_min = opts.get('position_min', 0.0)
    pos_min = _finite_float(raw_min)
    if pos_min is None:
        issues.append('[%s] has invalid position_min=%r' % (rail_disp, raw_min))

    if 'position_max' not in opts or opts.get('position_max') is None:
        pos_max = None
        issues.append('[%s] is missing position_max' % rail_disp)
    else:
        pos_max = _finite_float(opts.get('position_max'))
        if pos_max is None:
            issues.append('[%s] has invalid position_max=%r' % (rail_disp, opts.get('position_max')))

    pos_endstop = None
    if 'position_endstop' in opts and opts.get('position_endstop') is not None:
        pos_endstop = _finite_float(opts.get('position_endstop'))
        if pos_endstop is None:
            issues.append('[%s] has invalid position_endstop=%r'
                          % (rail_disp, opts.get('position_endstop')))
    elif require_endstop and 'z_virtual_endstop' not in str(opts.get('endstop_pin') or '').lower():
        issues.append('[%s] is missing position_endstop' % rail_disp)

    if pos_min is not None and pos_max is not None and pos_max <= pos_min:
        issues.append('[%s] position_max (%g) must exceed position_min (%g)'
                      % (rail_disp, pos_max, pos_min))
    if (pos_endstop is not None and pos_min is not None and pos_max is not None
            and pos_max > pos_min and not (pos_min <= pos_endstop <= pos_max)):
        issues.append('[%s] position_endstop (%g) is outside [%g, %g]'
                      % (rail_disp, pos_endstop, pos_min, pos_max))

    safe_dist = None
    derived_safe = None
    if is_dual:
        if 'safe_distance' in opts and opts.get('safe_distance') is not None:
            safe_dist = _finite_float(opts.get('safe_distance'))
            if safe_dist is None or safe_dist < 0.0:
                issues.append('[%s] has invalid safe_distance=%r'
                              % (rail_disp, opts.get('safe_distance')))
                safe_dist = None
        elif (primary_bounds is not None
              and primary_bounds.position_min is not None
              and primary_bounds.position_max is not None
              and pos_min is not None and pos_max is not None):
            derived_safe = min(abs(primary_bounds.position_min - pos_min),
                               abs(primary_bounds.position_max - pos_max))

    issues.extend(printer_limit_issues)
    complete = (
        pos_min is not None
        and pos_max is not None
        and pos_max > pos_min
        and printer_limits_ok
        and not any('position_endstop' in item or 'endstop_pin' in item or 'safe_distance' in item
                    for item in issues)
    )
    span = (pos_max - pos_min) if (pos_min is not None and pos_max is not None and pos_max > pos_min) else None
    return TravelBounds(
        rail_section=rail_disp,
        position_min=pos_min,
        position_max=pos_max,
        position_endstop=pos_endstop,
        safe_distance=safe_dist,
        derived_safe_distance=derived_safe,
        complete=complete,
        span=span,
        issues=tuple(issues),
    )


def _is_sensor_section(sec_low: str) -> bool:
    head = sec_low.split()[:1]
    return bool(head) and (head[0] in ACCEL_SECTIONS or head[0] == 'beacon')


def _resolve_sensor_for_axis(settings: dict, case_map: 'dict[str, str]', exact_case: bool,
                             axis: 'str | None', *, multi_carriage_axis: bool = False,
                             allow_x_fallback_on_y: bool = False) -> SensorBinding:
    raw_res = settings.get('resonance_tester')
    resonance = raw_res if isinstance(raw_res, dict) else {}

    def opt(key: str) -> str:
        val = resonance.get(key)
        return val.strip() if isinstance(val, str) else ''

    sensors_low = sorted(
        name for name in settings
        if isinstance(name, str) and _is_sensor_section(name)
    )
    candidates_disp = tuple(case_map.get(s, s) for s in sensors_low)
    chips = [c.strip() for c in opt('accel_chips').split(',') if c.strip()]
    chip_x, chip_y, chip = opt('accel_chip_x'), opt('accel_chip_y'), opt('accel_chip')

    def cmd_for(sec_name: str) -> str:
        return accel_command_chip(settings, sec_name)

    if multi_carriage_axis:
        listed: 'list[str]' = []
        for entry in (
            ([chip_x] if axis == 'x' and chip_x else [])
            + ([chip_y] if axis == 'y' and chip_y else [])
            + chips
            + ([chip] if chip else [])
            + list(candidates_disp)
        ):
            if entry and entry not in listed:
                listed.append(entry)
        if not listed:
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False,
                reason='no accelerometer configured in [resonance_tester] or sensor sections',
            )
        cmds = tuple(dict.fromkeys(cmd_for(s) for s in listed))
        return SensorBinding(
            status='unverified_carriage',
            chip_section=None,
            candidate_sections=tuple(listed),
            command_chips=cmds,
            case_unconfirmed=(not exact_case and any(' ' in s for s in listed)),
            reason=('multiple independent carriages share axis %s; Klipper config does not bind '
                    'an accelerometer to a specific carriage' % (axis or '?').upper()),
        )

    if axis not in ('x', 'y'):
        cmds = tuple(dict.fromkeys(cmd_for(s) for s in candidates_disp))
        if not candidates_disp and not (chips or chip_x or chip_y or chip):
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False,
                reason='no accelerometer configured',
            )
        return SensorBinding(
            status='ambiguous', chip_section=None, candidate_sections=candidates_disp,
            command_chips=cmds,
            case_unconfirmed=(not exact_case and any(' ' in s for s in candidates_disp)),
            reason='cannot select a single axis accelerometer for this group',
        )

    selected: 'str | None' = None
    case_unconfirmed = False
    from_resonance_tester = False
    if len(chips) == 1:
        selected = chips[0]
        from_resonance_tester = True
    elif len(chips) > 1:
        per_axis = chip_x if axis == 'x' else (chip_y or (chip_x if allow_x_fallback_on_y else ''))
        if not per_axis:
            cmds = tuple(dict.fromkeys(cmd_for(s) for s in chips))
            return SensorBinding(
                status='ambiguous', chip_section=None, candidate_sections=tuple(chips),
                command_chips=cmds, case_unconfirmed=False,
                reason='[resonance_tester] accel_chips lists several sensors without accel_chip_%s' % axis,
            )
        selected = per_axis
        from_resonance_tester = True
    else:
        if chip_x and axis == 'y' and not chip_y and not allow_x_fallback_on_y:
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=candidates_disp,
                command_chips=tuple(dict.fromkeys(cmd_for(s) for s in candidates_disp)),
                case_unconfirmed=False,
                reason='[resonance_tester] sets accel_chip_x without accel_chip_y',
            )
        per_axis = (chip_x if axis == 'x' else (chip_y or (chip_x if allow_x_fallback_on_y else ''))) or chip
        if per_axis:
            selected = per_axis
            from_resonance_tester = True
        elif len(sensors_low) == 1:
            selected = case_map.get(sensors_low[0], sensors_low[0])
            if not exact_case and len(sensors_low[0].split()) > 1:
                case_unconfirmed = True
        elif len(sensors_low) > 1:
            cmds = tuple(dict.fromkeys(cmd_for(s) for s in candidates_disp))
            return SensorBinding(
                status='ambiguous', chip_section=None, candidate_sections=candidates_disp,
                command_chips=cmds,
                case_unconfirmed=(not exact_case and any(' ' in s for s in candidates_disp)),
                reason='several accelerometer sections configured; set [resonance_tester] accel_chip',
            )
        else:
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False,
                reason='no accelerometer section or [resonance_tester] accel_chip in config',
            )

    sel_low = selected.lower()
    if from_resonance_tester and (sel_low not in settings or not _is_sensor_section(sel_low)):
        return SensorBinding(
            status='missing',
            chip_section=None,
            candidate_sections=candidates_disp,
            command_chips=(),
            case_unconfirmed=False,
            reason='[resonance_tester] names %r, which is not a configured accelerometer section' % selected,
        )
    if sel_low in case_map:
        selected = case_map[sel_low]
    cmd = cmd_for(selected)
    return SensorBinding(
        status='config_only',
        chip_section=selected,
        candidate_sections=(selected,),
        command_chips=(cmd,),
        case_unconfirmed=case_unconfirmed,
        reason='configured as %s (live readings not queried)' % selected,
    )


def _check_coupled_drivers(settings: dict, drivers: 'Sequence[DriverBinding]',
                           axis_coeffs: 'dict[str, float] | None' = None) -> 'tuple[list[str], list[str]]':
    """Return (config_issues, warnings) for a single- or multi-motor rail."""
    issues: 'list[str]' = []
    warnings: 'list[str]' = []
    for drv in drivers:
        for item in drv.issues:
            if item not in issues:
                issues.append(item)

    if len(drivers) <= 1:
        return issues, warnings

    models = {drv.stepper_section: drv.driver_model for drv in drivers if drv.driver_model is not None}
    if len(set(models.values())) > 1:
        issues.append(
            'coupled motors use different TMC driver models (%s)'
            % ', '.join('%s TMC%s' % (s, m.upper()) for s, m in models.items()))

    managed = [drv.stepper_section for drv in drivers if drv.autotune_goal is not None]
    if managed and len(managed) < len(drivers):
        issues.append(
            'klipper_tmc_autotune manages only part of the coupled group (%s of %s)'
            % (', '.join(managed), ', '.join(d.stepper_section for d in drivers)))

    for opt in STEP_OPTIONS:
        vals = {drv.stepper_section: step_option(settings, drv.stepper_key, opt) for drv in drivers}
        if len(set(vals.values())) > 1:
            issues.append(
                'coupled motors differ in %s (%s)'
                % (opt, ', '.join(
                    '%s=%s' % (s, 'unset' if v is None else '%g' % v) for s, v in vals.items())))

    if axis_coeffs and len(axis_coeffs) > 1:
        distinct = {round(val, 9) for val in axis_coeffs.values()}
        if len(distinct) > 1:
            issues.append(
                'coupled motors have different kinematic coefficients in carriages (%s)'
                % ', '.join('%s=%g' % (s, v) for s, v in axis_coeffs.items()))

    tmc_secs = {
        drv.stepper_section: settings.get((drv.tmc_section or '').lower())
        for drv in drivers
        if drv.supported_driver and drv.tmc_section
    }
    if len(tmc_secs) == len(drivers):
        for opt in RUNNING_OPTIONS:
            vals = {s: (sec or {}).get(opt) for s, sec in tmc_secs.items()}
            if len(set(map(str, vals.values()))) > 1:
                warnings.append(
                    'coupled drivers differ in %s (%s)'
                    % (opt, ', '.join('%s=%s' % (s, v) for s, v in vals.items())))

    return issues, warnings


def parse_klipper_carriages_expr(expr: Any, carriages_lookup: 'Mapping[str, dict]',
                                 *, exact_case: bool) -> 'tuple[list[tuple[str, float]], list[str]]':
    """Parse a [stepper ...] carriages expression using Klipper's kinematic_stepper.py rules."""
    if not isinstance(expr, str) or not expr.strip():
        return [], ['missing or empty carriages option']
    carriages_str = expr.strip()
    nxt = 0
    coeffs_by_axis: 'dict[str, float]' = {}
    parsed: 'list[tuple[str, float]]' = []
    errors: 'list[str]' = []

    while nxt < len(carriages_str):
        match = _CARRIAGE_TERM_SPLIT_RE.search(carriages_str, nxt + 1)
        end = len(carriages_str) if match is None else match.start()
        term = carriages_str[nxt:end].strip()
        nxt = end
        if not term:
            errors.append('empty term in carriages=%r' % carriages_str)
            continue
        term_lst = term.split('*')
        if len(term_lst) not in (1, 2):
            errors.append('invalid term %r in carriages=%r' % (term, carriages_str))
            continue
        if len(term_lst) == 2:
            coeff = _finite_float(term_lst[0])
            if coeff is None:
                errors.append('invalid coefficient %r in carriages=%r' % (term_lst[0], carriages_str))
                continue
            raw_name = term_lst[1]
            if raw_name != raw_name.strip():
                errors.append(
                    'whitespace around * in %r (carriages=%r) is rejected by Klipper'
                    % (term, carriages_str))
                continue
        else:
            token = term_lst[0]
            coeff = -1.0 if token.startswith('-') else 1.0
            raw_name = token[1:] if token[:1] in ('+', '-') else token
            if raw_name != raw_name.strip():
                errors.append(
                    'whitespace after sign in %r (carriages=%r) is rejected by Klipper; '
                    'remove spaces after +/-'
                    % (term, carriages_str))
                continue

        lookup_key = raw_name if exact_case else raw_name.lower()
        c_info = carriages_lookup.get(lookup_key)
        if c_info is None:
            if exact_case:
                ci_matches = [k for k in carriages_lookup if k.lower() == raw_name.lower()]
                if ci_matches:
                    errors.append(
                        'carriage %r in carriages=%r does not match case of %r'
                        % (raw_name, carriages_str, ci_matches[0]))
                    continue
            errors.append('unknown carriage %r referenced in carriages=%r' % (raw_name, carriages_str))
            continue

        c_axis = c_info.get('axis')
        if c_axis in coeffs_by_axis:
            errors.append(
                'axis %r referenced multiple times in carriages=%r' % (c_axis, carriages_str))
            continue
        if c_axis:
            coeffs_by_axis[c_axis] = coeff
        parsed.append((c_info['name'], coeff))

    if not errors and (not parsed or not any(coeff != 0.0 for _, coeff in parsed)):
        errors.append('carriages=%r has zero net kinematic coefficients' % carriages_str)
    return parsed, errors


def _det3(m: 'list[list[float]]') -> float:
    return (
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    )


def _check_independent_axes_rank(root_rails: 'dict[str, dict]',
                                 stepper_entries: 'Sequence[dict]') -> 'list[str]':
    """Mirror GenericCartesianKinematics._check_kinematics across active IDEX combinations."""
    rails_by_axis: 'dict[str, list[str]]' = {'x': [], 'y': [], 'z': []}
    for r_key, r_info in root_rails.items():
        ax = r_info.get('axis')
        if ax in rails_by_axis:
            rails_by_axis[ax].append(r_key)
    if any(not rails_by_axis[ax] for ax in VALID_AXES) or not stepper_entries:
        return []

    choices_per_axis = [rails_by_axis[ax] for ax in VALID_AXES]
    errors: 'list[str]' = []
    for active_x, active_y, active_z in itertools.product(*choices_per_axis):
        active_set = {active_x, active_y, active_z}
        rows: 'list[list[float]]' = []
        for st in stepper_entries:
            vec = [0.0, 0.0, 0.0]
            for r_key, axis, coeff in st['root_terms']:
                if axis in VALID_AXES:
                    scale = 1.0 if r_key in active_set else 0.0
                    vec[VALID_AXES.index(axis)] += coeff * scale
            rows.append(vec)
        mtm = [[0.0, 0.0, 0.0] for _ in range(3)]
        for row in rows:
            for i in range(3):
                for j in range(3):
                    mtm[i][j] += row[i] * row[j]
        if abs(_det3(mtm)) <= 1e-9:
            combo = ', '.join(root_rails[k]['name'] for k in (active_x, active_y, active_z))
            errors.append(
                'stepper carriages do not allow independent X/Y/Z motion when (%s) are active'
                % combo)
    return errors


def _printer_limit_issues(settings: dict) -> 'tuple[bool, list[str]]':
    printer = settings.get('printer')
    if not isinstance(printer, dict):
        return False, ['missing [printer] section']
    issues = []
    for key in ('max_velocity', 'max_accel'):
        val = _finite_float(printer.get(key))
        if val is None or val <= 0.0:
            issues.append('[printer] is missing a positive %s' % key)
    return not issues, issues


def _extruder_bindings(settings: dict, case_map: 'dict[str, str]', exact_case: bool,
                       tmc_by_target: dict, tmc_collisions: dict):
    primary = None
    if 'extruder' in settings or 'extruder' in tmc_by_target:
        primary = _bind_driver(settings, 'extruder', case_map, exact_case,
                               tmc_by_target, tmc_collisions)
    extras = []
    all_keys = sorted(
        {s for s in settings if isinstance(s, str)}
        | {t for t in tmc_by_target if isinstance(t, str)}
    )
    for sec_low in all_keys:
        if re.fullmatch(r'extruder[1-9][0-9]*', sec_low) or sec_low.startswith('extruder_stepper '):
            extras.append(_bind_driver(settings, sec_low, case_map, exact_case,
                                       tmc_by_target, tmc_collisions))
    return primary, tuple(extras)


def _live_dc_modes(live_status: 'dict | None') -> 'dict[str, str]':
    if not isinstance(live_status, dict):
        return {}
    dc = live_status.get('dual_carriage')
    if not isinstance(dc, dict):
        return {}
    carriages = dc.get('carriages')
    if not isinstance(carriages, dict):
        return {}
    return {
        str(k): str(v).strip().upper()
        for k, v in carriages.items()
        if isinstance(k, str) and isinstance(v, str) and v.strip()
    }


def _lookup_live_mode(live_modes: 'dict[str, str]', rail_disp: str, short_name: str) -> 'str | None':
    if not live_modes:
        return None
    for candidate in (rail_disp, short_name):
        if candidate in live_modes:
            return live_modes[candidate]
    low_targets = {rail_disp.lower(), short_name.lower()}
    for k, mode in live_modes.items():
        if k.lower() in low_targets:
            return mode
    return None


def _inspect_generic_cartesian(settings: dict, case_map: 'dict[str, str]', exact_case: bool,
                               tmc_by_target: dict, tmc_collisions: dict,
                               orphan_tmc_errors: 'list[str]',
                               live_status: 'dict | None') -> KinematicsLayout:
    config_errors: 'list[str]' = list(orphan_tmc_errors)
    limits_ok, limit_issues = _printer_limit_issues(settings)
    config_errors.extend(limit_issues)

    # 1. Primary carriages: [carriage <name>]
    primary_rails: 'dict[str, dict]' = {}
    carriages_lookup: 'dict[str, dict]' = {}
    primary_by_axis: 'dict[str, list[str]]' = {'x': [], 'y': [], 'z': []}

    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('carriage '):
            continue
        sec_disp = case_map.get(sec_low, sec_low)
        tokens = sec_disp.split()
        if len(tokens) != 2:
            config_errors.append('[%s] must be named [carriage <name>] without spaces in <name>' % sec_disp)
            if len(tokens) < 2:
                continue
        short = tokens[-1]
        key = short if exact_case else short.lower()
        opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
        raw_axis = opts.get('axis')
        axis: 'str | None' = None
        if raw_axis is None:
            check_name = short if exact_case else short.lower()
            if check_name in VALID_AXES:
                axis = check_name
            else:
                config_errors.append('[%s] is missing required option axis (x, y or z)' % sec_disp)
        else:
            ax_text = str(raw_axis).strip()
            ax_norm = ax_text if exact_case else ax_text.lower()
            if ax_norm in VALID_AXES:
                axis = ax_norm
            else:
                config_errors.append('[%s] has invalid axis=%r (expected x, y or z)' % (sec_disp, raw_axis))

        if key in carriages_lookup:
            config_errors.append('redefinition of carriage %r in [%s]' % (short, sec_disp))
            continue
        bounds = _read_rail_bounds(
            settings, sec_low, sec_disp,
            is_dual=False, require_endstop=True,
            printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
        )
        info = {
            'key': key,
            'name': short,
            'kind': 'carriage',
            'section_low': sec_low,
            'section_disp': sec_disp,
            'axis': axis,
            'root_key': key,
            'primary_key': None,
            'bounds': bounds,
            'extra_names': [],
        }
        primary_rails[key] = info
        carriages_lookup[key] = info
        if axis in primary_by_axis:
            primary_by_axis[axis].append(short)

    for ax in VALID_AXES:
        found = primary_by_axis[ax]
        if len(found) > 1:
            config_errors.append('axis %r is set for multiple primary carriages (%s)'
                                 % (ax, ', '.join(found)))
        elif not found:
            config_errors.append('no primary [carriage ...] defined for axis %r' % ax)

    # 2. Dual carriages: [dual_carriage <name>]
    dual_rails: 'dict[str, dict]' = {}
    dual_raw_entries: 'list[tuple[str, str, str, str, dict]]' = []
    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('dual_carriage '):
            continue
        sec_disp = case_map.get(sec_low, sec_low)
        tokens = sec_disp.split()
        if len(tokens) != 2:
            config_errors.append('[%s] must be named [dual_carriage <name>] without spaces in <name>'
                                 % sec_disp)
            if len(tokens) < 2:
                continue
        short = tokens[-1]
        key = short if exact_case else short.lower()
        if key in carriages_lookup:
            config_errors.append('redefinition of carriage %r in [%s]' % (short, sec_disp))
            continue
        opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
        info = {
            'key': key,
            'name': short,
            'kind': 'dual_carriage',
            'section_low': sec_low,
            'section_disp': sec_disp,
            'axis': None,
            'root_key': key,
            'primary_key': None,
            'bounds': None,
            'extra_names': [],
        }
        dual_rails[key] = info
        carriages_lookup[key] = info
        dual_raw_entries.append((key, short, sec_low, sec_disp, opts))

    dual_count_by_primary: 'dict[str, list[str]]' = {}
    for key, short, sec_low, sec_disp, opts in dual_raw_entries:
        raw_primary = opts.get('primary_carriage')
        raw_axis = opts.get('axis')
        primary_key: 'str | None' = None
        primary_info: 'dict | None' = None
        axis: 'str | None' = None

        if raw_primary is not None and str(raw_primary).strip():
            p_text = str(raw_primary).strip()
            p_lookup = p_text if exact_case else p_text.lower()
            p_info = carriages_lookup.get(p_lookup) if p_lookup != key else None
            if p_info is None:
                config_errors.append(
                    '[%s] primary_carriage=%r does not reference a defined carriage'
                    % (sec_disp, raw_primary))
            elif p_info['kind'] == 'dual_carriage' and opts.get('primary_carriage') and (
                (settings.get(p_info['section_low']) or {}).get('primary_carriage')
            ):
                config_errors.append(
                    '[%s] primary_carriage=%r already references another primary carriage'
                    % (sec_disp, p_info['name']))
            else:
                primary_key = p_lookup
                primary_info = p_info
                p_axis = p_info['axis']
                if p_axis is None and p_info['kind'] == 'dual_carriage':
                    p_raw_ax = (settings.get(p_info['section_low']) or {}).get('axis')
                    if p_raw_ax is not None:
                        cand_ax = str(p_raw_ax).strip()
                        cand_ax = cand_ax if exact_case else cand_ax.lower()
                        if cand_ax in VALID_AXES:
                            p_axis = cand_ax
                dual_count_by_primary.setdefault(primary_key, []).append(short)
                if raw_axis is not None and str(raw_axis).strip():
                    ax_text = str(raw_axis).strip()
                    ax_norm = ax_text if exact_case else ax_text.lower()
                    if p_axis and ax_norm != p_axis:
                        config_errors.append(
                            '[%s] axis=%r mismatches primary_carriage %r (axis=%s)'
                            % (sec_disp, raw_axis, p_info['name'], p_axis))
                    axis = ax_norm if ax_norm in VALID_AXES else p_axis
                else:
                    axis = p_axis
        else:
            if raw_axis is None or not str(raw_axis).strip():
                config_errors.append('[%s] requires primary_carriage or axis' % sec_disp)
            else:
                ax_text = str(raw_axis).strip()
                ax_norm = ax_text if exact_case else ax_text.lower()
                if ax_norm in VALID_AXES:
                    axis = ax_norm
                else:
                    config_errors.append('[%s] has invalid axis=%r' % (sec_disp, raw_axis))

        if axis == 'z':
            config_errors.append('[%s] invalid axis \'z\' for dual_carriage (only x or y supported)'
                                 % sec_disp)
        dual_rails[key]['axis'] = axis
        dual_rails[key]['primary_key'] = primary_key
        dual_rails[key]['_primary_info'] = primary_info

    for key, _short, sec_low, sec_disp, _opts in dual_raw_entries:
        p_info = dual_rails[key].pop('_primary_info', None)
        p_bounds = p_info.get('bounds') if isinstance(p_info, dict) else None
        if p_bounds is None and isinstance(p_info, dict):
            p_bounds = _read_rail_bounds(
                settings, p_info['section_low'], p_info['section_disp'],
                is_dual=(p_info['kind'] == 'dual_carriage'), require_endstop=True,
                printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
            )
        dual_rails[key]['bounds'] = _read_rail_bounds(
            settings, sec_low, sec_disp,
            is_dual=True, require_endstop=True,
            primary_bounds=p_bounds,
            printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
        )

    for p_key, d_names in dual_count_by_primary.items():
        if len(d_names) > 1:
            config_errors.append(
                'multiple dual_carriage sections (%s) reference primary_carriage %r'
                % (', '.join(d_names), carriages_lookup[p_key]['name']))

    root_rails: 'dict[str, dict]' = {**primary_rails, **dual_rails}

    # 3. Extra carriages: [extra_carriage <name>] (must target a primary or dual carriage, never extra_carriage)
    extra_entries: 'list[tuple[str, str, str, dict]]' = []
    extra_keys: 'set[str]' = set()
    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('extra_carriage '):
            continue
        sec_disp = case_map.get(sec_low, sec_low)
        tokens = sec_disp.split()
        if len(tokens) != 2:
            config_errors.append('[%s] must be named [extra_carriage <name>] without spaces in <name>'
                                 % sec_disp)
            if len(tokens) < 2:
                continue
        short = tokens[-1]
        key = short if exact_case else short.lower()
        opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
        extra_entries.append((key, short, sec_disp, opts))
        extra_keys.add(key)

    for key, short, sec_disp, opts in extra_entries:
        if key in carriages_lookup:
            config_errors.append('redefinition of carriage %r in [%s]' % (short, sec_disp))
            continue
        if not str(opts.get('endstop_pin') or '').strip():
            config_errors.append('[%s] is missing endstop_pin' % sec_disp)
        raw_primary = opts.get('primary_carriage')
        if raw_primary is None or not str(raw_primary).strip():
            config_errors.append('[%s] is missing required primary_carriage' % sec_disp)
            continue
        p_text = str(raw_primary).strip()
        p_lookup = p_text if exact_case else p_text.lower()
        target_root = root_rails.get(p_lookup)
        if target_root is None:
            if p_lookup in extra_keys:
                config_errors.append(
                    '[%s] primary_carriage=%r references another extra_carriage '
                    '(must reference a carriage or dual_carriage)' % (sec_disp, raw_primary))
            else:
                config_errors.append(
                    '[%s] primary_carriage=%r is not a defined carriage or dual_carriage'
                    % (sec_disp, raw_primary))
            continue
        target_root['extra_names'].append(short)
        carriages_lookup[key] = {
            'key': key,
            'name': short,
            'kind': 'extra_carriage',
            'section_low': sec_disp.lower(),
            'section_disp': sec_disp,
            'axis': target_root['axis'],
            'root_key': target_root['key'],
            'primary_key': target_root['key'],
            'bounds': target_root['bounds'],
        }

    # 4. Steppers: [stepper <name>] (including orphaned [tmc* stepper <name>] targets)
    referenced_carriages: 'set[str]' = set()
    stepper_entries: 'list[dict]' = []
    unresolved_groups: 'list[DriveGroup]' = []
    all_stepper_keys = sorted(
        {s for s in settings if isinstance(s, str) and s.startswith('stepper ')}
        | {t for t in tmc_by_target if t.startswith('stepper ')}
    )

    for sec_low in all_stepper_keys:
        if sec_low in case_map:
            sec_disp = case_map[sec_low]
        elif sec_low in tmc_by_target:
            sec_disp = ' '.join(tmc_by_target[sec_low][0][0].split()[1:])
        else:
            sec_disp = sec_low
        if sec_low not in settings:
            parsed_terms, expr_errors = [], ['missing [%s] stepper section (carriages linkage unknown)' % sec_disp]
        else:
            opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
            parsed_terms, expr_errors = parse_klipper_carriages_expr(
                opts.get('carriages'), carriages_lookup, exact_case=exact_case)
            for err in expr_errors:
                config_errors.append('[%s] %s' % (sec_disp, err))

        binding = _bind_driver(
            settings, sec_low, case_map, exact_case,
            tmc_by_target, tmc_collisions,
            kin_coeffs=tuple(parsed_terms),
        )
        for c_name, _ in parsed_terms:
            c_key = c_name if exact_case else c_name.lower()
            referenced_carriages.add(c_key)

        if not parsed_terms or expr_errors:
            issues = tuple(['[%s] %s' % (sec_disp, e) for e in expr_errors] + list(binding.issues))
            unresolved_groups.append(DriveGroup(
                group_key='unresolved:' + sec_disp,
                label=None,
                axes=(),
                kind='unresolved',
                carriages=tuple(name for name, _ in parsed_terms),
                root_carriage=None,
                peer_carriages=(),
                drivers=(binding,),
                travel=_read_rail_bounds(settings, None, None,
                                         printer_limits_ok=limits_ok,
                                         printer_limit_issues=limit_issues),
                sensor=_resolve_sensor_for_axis(settings, case_map, exact_case, None),
                live_carriage_mode=None,
                live_peer_modes=(),
                config_issues=issues,
                warnings=(),
                missing_runtime_data=('valid carriages binding required before axis/sensor resolution',),
                motion_supported=False,
                motion_blockers=('generic_cartesian X/Y motion is disabled', *issues),
            ))
            continue

        root_terms = []
        for c_name, coeff in parsed_terms:
            c_key = c_name if exact_case else c_name.lower()
            c_meta = carriages_lookup[c_key]
            root_terms.append((c_meta['root_key'], c_meta['axis'], coeff))
        stepper_entries.append({
            'binding': binding,
            'parsed_terms': parsed_terms,
            'root_terms': root_terms,
            'root_keys': tuple(dict.fromkeys(r_key for r_key, _, _ in root_terms)),
        })

    unreferenced = [
        c_info['name'] for c_key, c_info in carriages_lookup.items()
        if c_key not in referenced_carriages
    ]
    if unreferenced:
        config_errors.append(
            'carriage(s) %s must be referenced by at least one [stepper ...] section'
            % ', '.join(unreferenced))

    if not config_errors:
        config_errors.extend(_check_independent_axes_rank(root_rails, stepper_entries))

    # Warn if legacy [stepper_x] / [stepper_y] exist alongside generic_cartesian.
    legacy_xy = sorted(
        case_map.get(s, s) for s in settings
        if isinstance(s, str) and re.fullmatch(r'stepper_[xy](?:[1-9][0-9]?)?', s)
    )
    if legacy_xy:
        config_errors.append(
            'legacy section(s) %s are ignored by generic_cartesian (use [stepper <name>] with carriages)'
            % ', '.join('[%s]' % s for s in legacy_xy))

    # 5. Connected components on bipartite graph (root_rails <-> steppers).
    rail_to_steppers: 'dict[str, list[int]]' = {r_key: [] for r_key in root_rails}
    for idx, st in enumerate(stepper_entries):
        for r_key in st['root_keys']:
            rail_to_steppers.setdefault(r_key, []).append(idx)

    roots_by_axis: 'dict[str, list[str]]' = {'x': [], 'y': [], 'z': []}
    for r_key, r_info in root_rails.items():
        if r_info['axis'] in roots_by_axis:
            roots_by_axis[r_info['axis']].append(r_key)

    live_modes = _live_dc_modes(live_status)
    visited_rails: 'set[str]' = set()
    visited_steppers: 'set[int]' = set()
    xy_groups: 'list[DriveGroup]' = []
    z_groups: 'list[DriveGroup]' = []

    def rail_sort_key(r_key: str):
        info = root_rails[r_key]
        ax_ord = VALID_AXES.index(info['axis']) if info['axis'] in VALID_AXES else 9
        kind_ord = 0 if info['kind'] == 'carriage' else 1
        return (ax_ord, kind_ord, info['name'].lower(), info['name'])

    for start_rail in sorted(root_rails, key=rail_sort_key):
        if start_rail in visited_rails or not rail_to_steppers.get(start_rail):
            continue
        comp_rails: 'list[str]' = []
        comp_steppers: 'list[int]' = []
        queue_rails = [start_rail]
        visited_rails.add(start_rail)
        while queue_rails:
            rk = queue_rails.pop(0)
            comp_rails.append(rk)
            for s_idx in rail_to_steppers.get(rk, ()):
                if s_idx not in visited_steppers:
                    visited_steppers.add(s_idx)
                    comp_steppers.append(s_idx)
                    for other_rk in stepper_entries[s_idx]['root_keys']:
                        if other_rk not in visited_rails:
                            visited_rails.add(other_rk)
                            queue_rails.append(other_rk)

        comp_rails.sort(key=rail_sort_key)
        comp_steppers.sort(key=lambda i: (
            stepper_entries[i]['binding'].stepper_section.lower(),
            stepper_entries[i]['binding'].stepper_section,
        ))
        drivers = tuple(stepper_entries[i]['binding'] for i in comp_steppers)
        axes = tuple(dict.fromkeys(
            root_rails[rk]['axis'] for rk in comp_rails if root_rails[rk]['axis'] is not None
        ))

        if len(comp_rails) == 1:
            r_info = root_rails[comp_rails[0]]
            axis = r_info['axis']
            group_key = '%s:%s' % (r_info['kind'], r_info['name'])
            used_carriage_names: 'list[str]' = [r_info['name']]
            for extra_name in r_info['extra_names']:
                ex_key = extra_name if exact_case else extra_name.lower()
                if ex_key in referenced_carriages and extra_name not in used_carriage_names:
                    used_carriage_names.append(extra_name)
            carriages_tuple = tuple(used_carriage_names)
            peers = tuple(
                root_rails[pk]['name']
                for pk in sorted(roots_by_axis.get(axis or '', ()), key=rail_sort_key)
                if pk != r_info['key']
            )
            multi_carriage_axis = len(peers) > 0
            if axis == 'z':
                kind = 'z_axis'
            elif r_info['kind'] == 'dual_carriage':
                kind = 'idex_dual'
            elif multi_carriage_axis:
                kind = 'idex_primary'
            elif len(drivers) > 1:
                kind = 'coupled_rail'
            else:
                kind = 'single'

            travel = r_info['bounds']
            axis_coeffs = {
                stepper_entries[i]['binding'].stepper_section: next(
                    coeff for rk, _, coeff in stepper_entries[i]['root_terms'] if rk == r_info['key']
                )
                for i in comp_steppers
            }
            drv_issues, warnings = _check_coupled_drivers(settings, drivers, axis_coeffs=axis_coeffs)
            group_issues = list(travel.issues) + [x for x in drv_issues if x not in travel.issues]

            live_own = _lookup_live_mode(live_modes, r_info['section_disp'], r_info['name'])
            live_peers = []
            for pk in sorted(roots_by_axis.get(axis or '', ()), key=rail_sort_key):
                if pk == r_info['key']:
                    continue
                p_info = root_rails[pk]
                p_mode = _lookup_live_mode(live_modes, p_info['section_disp'], p_info['name'])
                if p_mode is not None:
                    live_peers.append((p_info['name'], p_mode))

            if axis == 'z':
                sensor = SensorBinding(
                    status='missing', chip_section=None, candidate_sections=(),
                    command_chips=(), case_unconfirmed=False,
                    reason='Z axis tuning is not supported (#138)',
                )
                missing_runtime = ('Z axis motion and tuning are out of scope (#138)',)
                blockers = ('Z axis tuning is not supported (#138)',)
            else:
                sensor = _resolve_sensor_for_axis(
                    settings, case_map, exact_case, axis,
                    multi_carriage_axis=multi_carriage_axis,
                )
                missing_list: 'list[str]' = []
                blocker_list: 'list[str]' = [
                    'X/Y motion on generic_cartesian is disabled in this release (read-only preview only)',
                ]
                if multi_carriage_axis:
                    missing_list.append(
                        'active IDEX carriage selection and mode (PRIMARY vs INACTIVE/COPY/MIRROR)')
                    missing_list.append(
                        'parked position of peer carriage (%s) and collision-free travel clearance'
                        % ', '.join(peers))
                    missing_list.append(
                        'physical accelerometer mounting per carriage (%s)'
                        % ', '.join((r_info['name'], *peers)))
                else:
                    if sensor.status == 'config_only':
                        missing_list.append(
                            'live accelerometer stream check (%s)'
                            % (' and '.join('ACCELEROMETER_QUERY CHIP=' + c
                                            for c in sensor.command_chips)))
                    elif sensor.status in ('missing', 'ambiguous'):
                        blocker_list.append('accelerometer: ' + sensor.reason)
                if len(drivers) > 1:
                    missing_list.append(
                        'synchronized G1 rail motion and abort recovery for %s '
                        '(single-motor FORCE_MOVE would rack the coupled rail)'
                        % ', '.join(d.stepper_section for d in drivers))
                missing_list.append(
                    'live carriage coefficients (SET_STEPPER_CARRIAGES can change coefficients at runtime)')
                if live_own in ('COPY', 'MIRROR'):
                    blocker_list.append(
                        'live dual_carriage mode on %s is %s (couples carriages on G1 moves)'
                        % (r_info['name'], live_own))
                for p_name, p_mode in live_peers:
                    if p_mode in ('COPY', 'MIRROR'):
                        blocker_list.append(
                            'peer carriage %s is in %s mode (couples carriages on G1 moves)'
                            % (p_name, p_mode))
                blocker_list.extend(group_issues)
                missing_runtime = tuple(missing_list)
                blockers = tuple(dict.fromkeys(blocker_list))

            group = DriveGroup(
                group_key=group_key,
                label=None,
                axes=(axis,) if axis else (),
                kind=kind,
                carriages=carriages_tuple,
                root_carriage=r_info['name'],
                peer_carriages=peers,
                drivers=drivers,
                travel=travel,
                sensor=sensor,
                live_carriage_mode=live_own,
                live_peer_modes=tuple(live_peers),
                config_issues=tuple(group_issues),
                warnings=tuple(warnings),
                missing_runtime_data=missing_runtime,
                motion_supported=False,
                motion_blockers=blockers,
            )
            if axis == 'z':
                z_groups.append(group)
            else:
                xy_groups.append(group)
        else:
            # Multi-rail / multi-axis coupled component (e.g. CoreXY-like xc-yc inside generic_cartesian).
            r_names = tuple(root_rails[rk]['name'] for rk in comp_rails)
            group_key = 'mixed:' + '+'.join(r_names)
            drv_issues, warnings = _check_coupled_drivers(settings, drivers)
            rail_bound_issues: 'list[str]' = []
            for rk in comp_rails:
                for b_issue in root_rails[rk]['bounds'].issues:
                    if b_issue not in rail_bound_issues:
                        rail_bound_issues.append(b_issue)
            mixed_issue = (
                'mixed multi-carriage linkage across (%s) couples axes (%s)'
                % (', '.join(r_names), ', '.join(axes) or 'unknown')
            )
            all_issues = (mixed_issue, *rail_bound_issues, *drv_issues)
            sensor = _resolve_sensor_for_axis(settings, case_map, exact_case, None)
            xy_groups.append(DriveGroup(
                group_key=group_key,
                label=None,
                axes=axes,
                kind='mixed_kinematics',
                carriages=r_names,
                root_carriage=None,
                peer_carriages=(),
                drivers=drivers,
                travel=TravelBounds(
                    rail_section=', '.join(root_rails[rk]['section_disp'] for rk in comp_rails),
                    position_min=None, position_max=None, position_endstop=None,
                    safe_distance=None, derived_safe_distance=None,
                    complete=False, span=None, issues=tuple(rail_bound_issues),
                ),
                sensor=sensor,
                live_carriage_mode=None,
                live_peer_modes=(),
                config_issues=all_issues,
                warnings=tuple(warnings),
                missing_runtime_data=(
                    'coupled multi-carriage stress vectors and safe stroke bounds are unknown',
                    'physical accelerometer binding across coupled carriages is unknown',
                ),
                motion_supported=False,
                motion_blockers=(
                    'X/Y motion on generic_cartesian is disabled in this release (read-only preview only)',
                    *all_issues,
                ),
            ))

    xy_groups.extend(unresolved_groups)
    extruder, extra_extruders = _extruder_bindings(
        settings, case_map, exact_case, tmc_by_target, tmc_collisions)
    return KinematicsLayout(
        kinematics='generic_cartesian',
        supported_xy_motion=False,
        xy_groups=tuple(xy_groups),
        z_groups=tuple(z_groups),
        extruder=extruder,
        extra_extruders=extra_extruders,
        config_errors=tuple(dict.fromkeys(config_errors)),
        exact_case_known=exact_case,
    )


def _inspect_classic(kinematics: str, settings: dict, case_map: 'dict[str, str]',
                     exact_case: bool, tmc_by_target: dict, tmc_collisions: dict,
                     orphan_tmc_errors: 'list[str]',
                     live_status: 'dict | None') -> KinematicsLayout:
    limits_ok, limit_issues = _printer_limit_issues(settings)
    config_errors: 'list[str]' = list(orphan_tmc_errors) + list(limit_issues)
    kin_supported = kinematics in SUPPORTED_KINEMATICS
    has_legacy_dc = 'dual_carriage' in settings
    live_modes = _live_dc_modes(live_status)

    xy_groups: 'list[DriveGroup]' = []
    for axis in ('x', 'y'):
        steppers = classic_rail_steppers(settings, axis, include_driver_only=True)
        present = [
            s for s in steppers
            if s in settings or s in tmc_by_target or tmc.autotune_goal(settings, s) is not None
        ]
        if not present:
            continue
        drivers = tuple(
            _bind_driver(settings, s, case_map, exact_case, tmc_by_target, tmc_collisions,
                         kin_coeffs=((axis, 1.0),))
            for s in present
        )
        rail_disp = case_map.get('stepper_' + axis, 'stepper_' + axis)
        travel = _read_rail_bounds(
            settings, 'stepper_' + axis, rail_disp,
            is_dual=False, require_endstop=False,
            printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
        )
        drv_issues, warnings = _check_coupled_drivers(settings, drivers)
        group_issues = list(travel.issues) + [x for x in drv_issues if x not in travel.issues]
        blockers: 'list[str]' = []
        if not kin_supported:
            if kinematics.endswith('corexz'):
                blockers.append('%s is not supported for X/Y tuning (X motors move Z too)' % kinematics)
            else:
                blockers.append('kinematics %r is not supported for X/Y tuning' % kinematics)
        if has_legacy_dc and len(drivers) > 1:
            blockers.append('[dual_carriage] with a multi-motor axis is not supported')
        blockers.extend(group_issues)

        sensor = _resolve_sensor_for_axis(
            settings, case_map, exact_case, axis,
            multi_carriage_axis=(has_legacy_dc and axis == 'x'),
            allow_x_fallback_on_y=True,
        )
        if sensor.status in ('missing', 'ambiguous'):
            blockers.append('accelerometer: ' + sensor.reason)

        kind = 'coupled_rail' if len(drivers) > 1 else 'single'
        motion_ok = (
            kin_supported
            and not (has_legacy_dc and len(drivers) > 1)
            and not group_issues
            and sensor.status == 'config_only'
        )
        xy_groups.append(DriveGroup(
            group_key=axis,
            label=motor_label(axis),
            axes=(axis,),
            kind=kind,
            carriages=(rail_disp,),
            root_carriage=rail_disp,
            peer_carriages=('dual_carriage',) if (has_legacy_dc and axis == 'x') else (),
            drivers=drivers,
            travel=travel,
            sensor=sensor,
            live_carriage_mode=live_modes.get('carriage_0') if (has_legacy_dc and axis == 'x') else None,
            live_peer_modes=(
                (('dual_carriage', live_modes['carriage_1']),)
                if (has_legacy_dc and axis == 'x' and 'carriage_1' in live_modes)
                else ()
            ),
            config_issues=tuple(group_issues),
            warnings=tuple(warnings),
            missing_runtime_data=(),
            motion_supported=motion_ok,
            motion_blockers=tuple(dict.fromkeys(blockers)),
        ))

    z_steppers = [
        s for s in ['stepper_z', *[f'stepper_z{i}' for i in range(1, 17)]]
        if s in settings or s in tmc_by_target
    ]
    z_groups: 'list[DriveGroup]' = []
    if z_steppers:
        z_drivers = tuple(
            _bind_driver(settings, s, case_map, exact_case, tmc_by_target, tmc_collisions,
                         kin_coeffs=(('z', 1.0),))
            for s in z_steppers
        )
        z_disp = case_map.get('stepper_z', 'stepper_z')
        z_issues = tuple(dict.fromkeys(issue for drv in z_drivers for issue in drv.issues))
        z_groups.append(DriveGroup(
            group_key='z',
            label=None,
            axes=('z',),
            kind='z_axis',
            carriages=(z_disp,),
            root_carriage=z_disp,
            peer_carriages=(),
            drivers=z_drivers,
            travel=_read_rail_bounds(
                settings, 'stepper_z', z_disp, require_endstop=False,
                printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
            ),
            sensor=SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False,
                reason='Z axis tuning is not supported (#138)',
            ),
            live_carriage_mode=None,
            live_peer_modes=(),
            config_issues=z_issues,
            warnings=(),
            missing_runtime_data=('Z axis tuning is out of scope (#138)',),
            motion_supported=False,
            motion_blockers=('Z axis tuning is not supported (#138)',),
        ))

    extruder, extra_extruders = _extruder_bindings(
        settings, case_map, exact_case, tmc_by_target, tmc_collisions)
    return KinematicsLayout(
        kinematics=kinematics,
        supported_xy_motion=kin_supported,
        xy_groups=tuple(xy_groups),
        z_groups=tuple(z_groups),
        extruder=extruder,
        extra_extruders=extra_extruders,
        config_errors=tuple(dict.fromkeys(config_errors)),
        exact_case_known=exact_case,
    )


def inspect_kinematics(settings: dict,
                       config_sections: 'Sequence[str] | Mapping[str, Any]' = (),
                       *,
                       live_status: 'dict | None' = None) -> KinematicsLayout:
    """Inspect a Klipper configuration dict without moving or mutating printer state."""
    norm_settings = settings if isinstance(settings, dict) else {}
    case_map = _build_case_map(config_sections)
    exact_case = bool(case_map)
    tmc_by_target, tmc_collisions, orphan_tmc_errors = _scan_tmc_index(
        norm_settings, case_map, exact_case)
    printer = norm_settings.get('printer') if isinstance(norm_settings.get('printer'), dict) else {}
    kinematics = str(printer.get('kinematics') or 'unknown').strip()

    if kinematics == 'generic_cartesian':
        return _inspect_generic_cartesian(
            norm_settings, case_map, exact_case,
            tmc_by_target, tmc_collisions, orphan_tmc_errors, live_status,
        )
    return _inspect_classic(
        kinematics, norm_settings, case_map, exact_case,
        tmc_by_target, tmc_collisions, orphan_tmc_errors, live_status,
    )
