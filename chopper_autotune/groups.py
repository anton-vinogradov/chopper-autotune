"""Klipper drive-group, driver-address, travel-bound, and accelerometer-binding discovery.

Models Klipper's generic_cartesian ([carriage ...], [dual_carriage ...], [extra_carriage ...],
[stepper ...]) purely from Klipper configuration relationships — without brand or motor-name
heuristics, without importing NumPy, and without sending G-code — and shares classic A/B rail
helpers with rail.py, collect.py, and analyze.py.
"""
from __future__ import annotations

from dataclasses import dataclass
import hashlib
import math
import re
from typing import Any, Mapping, Sequence
import urllib.parse
import uuid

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
_PREVIEW_BLOCKER = (
    'static config preview only: pass CARRIAGE=<name> (plus CHIP=<sensor> on multi-carriage '
    'axes) with chopper_autotune_guard active'
)
GUARD_COMMANDS = (
    'CHOPPER_GUARD_CHECK',
    'CHOPPER_GUARD_HOME',
    'CHOPPER_GUARD_ACTIVATE_CARRIAGE',
    'CHOPPER_GUARD_MOVE',
    'CHOPPER_GUARD_CLEAR_XY_HOMING',
)
DEFAULT_MOONRAKER_URL = 'http://127.0.0.1:7125'


def normalize_moonraker_url(url: Any) -> str:
    """Canonicalize a Moonraker base URL (defaulting None/empty to http://127.0.0.1:7125)."""
    if not isinstance(url, str) or not url.strip():
        return DEFAULT_MOONRAKER_URL
    raw = url.strip().rstrip('/')
    if not raw:
        return DEFAULT_MOONRAKER_URL
    try:
        parts = urllib.parse.urlsplit(raw)
    except ValueError:
        return raw
    if not parts.scheme or not parts.hostname:
        return raw
    scheme = parts.scheme.lower()
    host = parts.hostname.lower()
    if ':' in host and not host.startswith('['):
        host = '[%s]' % host
    try:
        port = parts.port
    except ValueError:
        return raw
    if (scheme == 'http' and port == 80) or (scheme == 'https' and port == 443):
        port = None
    userinfo = ''
    if parts.username is not None:
        userinfo = urllib.parse.quote(urllib.parse.unquote(parts.username), safe='')
        if parts.password is not None:
            userinfo += ':' + urllib.parse.quote(urllib.parse.unquote(parts.password), safe='')
        userinfo += '@'
    netloc = '%s%s%s' % (userinfo, host, (':%d' % port) if port is not None else '')
    path = parts.path.rstrip('/')
    return urllib.parse.urlunsplit((scheme, netloc, path, parts.query, ''))


def redact_moonraker_url(url: Any) -> str:
    """Format a Moonraker URL without credentials or query tokens for diagnostics."""
    norm = normalize_moonraker_url(url)
    try:
        parts = urllib.parse.urlsplit(norm)
    except ValueError:
        return '<custom-moonraker-url>'
    if not parts.scheme or not parts.hostname:
        return norm
    host = parts.hostname.lower()
    if ':' in host and not host.startswith('['):
        host = '[%s]' % host
    try:
        port = parts.port
    except ValueError:
        port = None
    netloc = '%s%s' % (host, (':%d' % port) if port is not None else '')
    return urllib.parse.urlunsplit((parts.scheme.lower(), netloc, parts.path.rstrip('/'), '', ''))


def reject_moonraker_url_secrets(url: Any) -> None:
    """Refuse userinfo credentials, query tokens, or fragments in URL= so console
    hints, previews, logs, and errors never expose secrets."""
    if not isinstance(url, str) or not url.strip():
        return
    raw = url.strip()
    try:
        parts = urllib.parse.urlsplit(raw)
    except ValueError:
        raise GenericCartesianMotionBlocked(
            'invalid URL=; pass a plain base address such as http://127.0.0.1:7125'
        ) from None
    if (parts.username is not None
            or parts.password is not None
            or '@' in (parts.netloc or '')
            or parts.query
            or parts.fragment
            or '?' in raw
            or '#' in raw):
        raise GenericCartesianMotionBlocked(
            'drop credentials or query tokens from URL=: '
            'pass a plain base address such as http://127.0.0.1:7125 so commands, '
            'previews, and logs never expose secrets'
        )


reject_generic_moonraker_url_secrets = reject_moonraker_url_secrets


def moonraker_target_tag(url: Any) -> str:
    """Opaque 16-hex identifier for a normalized Moonraker target URL."""
    norm = normalize_moonraker_url(url)
    return hashlib.sha256(norm.encode('utf-8')).hexdigest()[:16]


def open_generic_moonraker(url: Any, *, caller_cls=None):
    """Instantiate Moonraker for `url`, honoring test stand-ins on caller_cls / analyze / moonraker."""
    from . import analyze as _analyze_mod
    from . import moonraker as _moonraker_mod
    norm = normalize_moonraker_url(url)
    default_cls = _moonraker_mod.Moonraker
    if caller_cls is not None and caller_cls is not default_cls:
        return caller_cls(norm)
    if getattr(_analyze_mod, 'Moonraker', default_cls) is not default_cls:
        return _analyze_mod.Moonraker(norm)
    return default_cls(norm)


def open_generic_klippy(socket_path: str):
    """Connect to Klippy at `socket_path`, honoring test stand-ins on klippy / collect / tune / verify."""
    from . import collect as _collect_mod
    from . import klippy as _klippy_mod
    from . import tune as _tune_mod
    from . import verify as _verify_mod
    orig_cls = getattr(_klippy_mod, '_ORIG_KLIPPY', _klippy_mod.Klippy)
    for mod in (_klippy_mod, _collect_mod, _tune_mod, _verify_mod):
        cls = getattr(mod, 'Klippy', None)
        if cls is not None and cls is not orig_cls:
            return cls(socket_path).connect()
    return _klippy_mod.Klippy(socket_path).connect()


def verify_generic_klippy_moonraker_match(
        kl,
        selected_url: Any,
        *,
        socket_arg: Any = None,
        mk=None,
        caller_mk_cls=None) -> None:
    """Prove over live chopper_autotune_guard status (with zero G-code) that `kl`
    (Klippy socket) and `selected_url` (Moonraker HTTP) talk to the exact same
    running Klipper instance before moving or writing."""
    reject_moonraker_url_secrets(selected_url)
    norm_url = normalize_moonraker_url(selected_url)
    disp_url = redact_moonraker_url(norm_url)
    sock_disp = (
        str(socket_arg).strip()
        if isinstance(socket_arg, str) and socket_arg.strip()
        else str(getattr(kl, 'path', None) or '<auto>')
    )
    try:
        kl_res = kl.request('objects/query', {'objects': {'chopper_autotune_guard': None}})
        kl_guard = ((kl_res or {}).get('status') or {}).get('chopper_autotune_guard')
    except Exception as exc:
        raise GenericCartesianMotionBlocked(
            'cannot query [chopper_autotune_guard] on Klippy socket %s (%s); '
            'check Klipper and pass matching SOCKET= and URL=. Nothing moved.'
            % (sock_disp, exc)
        ) from None
    if not isinstance(kl_guard, dict):
        raise GenericCartesianMotionBlocked(
            'Klippy socket %s does not expose [chopper_autotune_guard]; '
            'run install.sh and restart Klipper before moving. Nothing moved.'
            % sock_disp
        )
    probe_mk = mk if mk is not None else open_generic_moonraker(norm_url, caller_cls=caller_mk_cls)
    try:
        mk_guard = probe_mk.guard_status() if hasattr(probe_mk, 'guard_status') else None
    except Exception as exc:
        raise GenericCartesianMotionBlocked(
            'cannot confirm that Klippy socket %s and Moonraker %s point to the same '
            'Klipper instance (Moonraker error: %s); pass matching SOCKET= and URL=. '
            'Nothing moved.'
            % (sock_disp, disp_url, exc)
        ) from None
    if not isinstance(mk_guard, dict):
        raise GenericCartesianMotionBlocked(
            'cannot confirm that Klippy socket %s and Moonraker %s point to the same '
            'Klipper instance (Moonraker %s is unreachable or missing [chopper_autotune_guard]); '
            'pass matching SOCKET= and URL=. Nothing moved.'
            % (sock_disp, disp_url, disp_url)
        )
    kl_id = kl_guard.get('instance_id')
    mk_id = mk_guard.get('instance_id')
    if not (isinstance(kl_id, str) and kl_id and isinstance(mk_id, str) and mk_id):
        raise GenericCartesianMotionBlocked(
            'cannot confirm live instance_id from [chopper_autotune_guard] across '
            'Klippy socket %s and Moonraker %s; run install.sh and restart Klipper '
            'so the updated guard module loads. Nothing moved.'
            % (sock_disp, disp_url)
        )
    if kl_id != mk_id:
        raise GenericCartesianMotionBlocked(
            'Klippy socket %s and Moonraker %s point to different running Klipper '
            'instances; pass matching SOCKET= and URL= for the target printer. '
            'Nothing moved.'
            % (sock_disp, disp_url)
        )


def verify_generic_manifest_socket_matches_moonraker(
        manifest: 'Mapping[str, Any]',
        mk,
        selected_url: Any) -> None:
    """Confirm with zero G-code that the Klippy socket recorded when `manifest` was
    measured and the selected Moonraker `mk` currently point to the same live Klipper."""
    reject_moonraker_url_secrets(selected_url)
    rec_sock = manifest.get('klippy_socket') or manifest.get('explicit_socket')
    if not isinstance(rec_sock, str) or not rec_sock.strip():
        raise GenericCartesianMotionBlocked(
            'dataset lacks a recorded klippy_socket binding; repeat CHOPPER_TUNE '
            'before applying or saving'
        )
    sock_path = rec_sock.strip()
    norm_url = normalize_moonraker_url(selected_url)
    disp_url = redact_moonraker_url(norm_url)
    try:
        kl = open_generic_klippy(sock_path)
    except Exception as exc:
        raise GenericCartesianMotionBlocked(
            'cannot connect to measured Klippy socket %s to confirm correspondence '
            'with Moonraker %s (%s); check Klipper and pass matching SOCKET= and URL=.'
            % (sock_path, disp_url, exc)
        ) from None
    try:
        verify_generic_klippy_moonraker_match(
            kl, norm_url, socket_arg=sock_path, mk=mk
        )
    finally:
        try:
            kl.close()
        except Exception:
            pass


def generic_moonraker_url_mismatch(
        manifest: 'Mapping[str, Any]',
        selected_url: Any,
        *,
        action: str) -> 'str | None':
    """Verify caller-selected Moonraker URL matches the Moonraker URL of a generic_cartesian
    dataset before touching any printer."""
    if not isinstance(manifest, Mapping):
        return None
    if not (
        manifest.get('kinematics') == 'generic_cartesian'
        or manifest.get('motion') == 'generic_carriage'
        or manifest.get('carriage')
    ):
        return None
    rec_norm = normalize_moonraker_url(manifest.get('moonraker_url'))
    sel_norm = normalize_moonraker_url(selected_url)
    if rec_norm == sel_norm:
        return None
    carriage = str(manifest.get('carriage') or manifest.get('group_key') or '<name>')
    rec_disp = redact_moonraker_url(rec_norm)
    sel_disp = redact_moonraker_url(sel_norm)
    if rec_norm != DEFAULT_MOONRAKER_URL:
        hint = 'pass URL=%s to %s' % (rec_disp, action)
    else:
        hint = 'omit URL= (default %s) for %s' % (DEFAULT_MOONRAKER_URL, action)
    return (
        'dataset for carriage %s was measured on Moonraker %s, not %s; %s '
        'or repeat CHOPPER_TUNE on %s'
        % (carriage, rec_disp, sel_disp, hint, sel_disp)
    )


def is_complete_generic_hardware_binding(manifest: 'Mapping[str, Any]') -> bool:
    """True when a generic_cartesian manifest carries full hardware_binding and
    raw_hardware_binding dictionaries for all of its recorded carriages and steppers."""
    if not isinstance(manifest, Mapping):
        return False
    rec_steppers = manifest.get('steppers')
    rec_carriages = manifest.get('carriages')
    hb = manifest.get('hardware_binding')
    raw_hb = manifest.get('raw_hardware_binding')
    if (not isinstance(rec_steppers, list) or not rec_steppers
            or not all(isinstance(s, str) and s.strip() for s in rec_steppers)
            or not isinstance(rec_carriages, list) or not rec_carriages
            or not all(isinstance(c, str) and c.strip() for c in rec_carriages)
            or not isinstance(hb, dict)
            or not isinstance(raw_hb, dict)):
        return False
    carriages_map = hb.get('carriages')
    drivers_map = hb.get('drivers')
    if (not isinstance(carriages_map, dict) or not isinstance(drivers_map, dict)
            or set(carriages_map) != set(rec_carriages)):
        return False
    want_driver_keys = {' '.join(s.strip().lower().split()) for s in rec_steppers}
    if set(drivers_map) != want_driver_keys or set(raw_hb) != want_driver_keys:
        return False
    for c_entry in carriages_map.values():
        if not isinstance(c_entry, dict) or not c_entry.get('kind'):
            return False
    for d_key in want_driver_keys:
        d_entry = drivers_map.get(d_key)
        if (not isinstance(d_entry, dict)
                or not isinstance(d_entry.get('stepper'), dict)
                or not d_entry['stepper']
                or not isinstance(d_entry.get('tmc'), dict)
                or not isinstance(raw_hb.get(d_key), dict)):
            return False
    return True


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
    """How the stepper's section sets this part of its step distance, as one number.

    Raises ValueError/TypeError/ZeroDivisionError on malformed values so two invalid
    entries are never treated as matching None == None.
    """
    section = settings.get(stepper)
    if not isinstance(section, dict):
        section = {}
    if option == 'gear_ratio':
        return gear_factor(section.get('gear_ratio'))
    default = 200 if option == 'full_steps_per_rotation' else None
    value = section.get(option, default)
    if value is None:
        return None
    if isinstance(value, bool):
        raise ValueError('invalid boolean %s=%r on %s' % (option, value, stepper))
    parsed = float(value)
    if not math.isfinite(parsed):
        raise ValueError('non-finite %s=%r on %s' % (option, value, stepper))
    return parsed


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
    motion_supported: 'bool | None'
    motion_blockers: 'tuple[str, ...]'
    live_modes: 'tuple[tuple[str, str], ...]' = ()
    primary_carriage: 'str | None' = None

    @property
    def coupled_motors(self) -> bool:
        return len(self.drivers) > 1


@dataclass(frozen=True)
class KinematicsLayout:
    kinematics: str
    supported_xy_motion: 'bool | None'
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


def _raw_section_names(config_sections: 'Sequence[str] | Mapping[str, Any]') -> 'list[str]':
    items = config_sections.keys() if isinstance(config_sections, Mapping) else (config_sections or ())
    return [raw.strip() for raw in items if isinstance(raw, str) and raw.strip()]


def _build_case_map(config_sections: 'Sequence[str] | Mapping[str, Any]'):
    """Return (case_map, case_conflicts, has_config, exact_case_known)."""
    names = _raw_section_names(config_sections)
    variants: 'dict[str, set[str]]' = {}
    for clean in names:
        variants.setdefault(clean.lower(), set()).add(clean)
    case_map: 'dict[str, str]' = {}
    case_conflicts: 'dict[str, tuple[str, ...]]' = {}
    for low in sorted(variants):
        distinct = tuple(sorted(variants[low]))
        if len(distinct) == 1:
            case_map[low] = distinct[0]
        else:
            case_conflicts[low] = distinct
    has_config = bool(names)
    return case_map, case_conflicts, has_config, (has_config and not case_conflicts)


def _scan_tmc_index(settings: dict, raw_names: 'Sequence[str]',
                    case_map: 'dict[str, str]',
                    case_conflicts: 'dict[str, tuple[str, ...]]',
                    has_config: bool):
    """Index [tmc* <target>] sections across settings and raw config; flag collisions."""
    by_target: 'dict[str, list[tuple[str, str, str]]]' = {}
    by_mux: 'dict[str, list[str]]' = {}
    orphan_errors: 'list[str]' = []

    seen_headers: 'set[str]' = set()
    headers: 'list[str]' = []
    for raw in sorted(set(raw_names)):
        if _TMC_SECTION_RE.match(raw.lower()):
            headers.append(raw)
            seen_headers.add(raw.lower())
    for sec_low in sorted(settings):
        if isinstance(sec_low, str) and sec_low not in seen_headers and _TMC_SECTION_RE.match(sec_low):
            headers.append(case_map.get(sec_low, sec_low))

    for sec_disp in headers:
        parts = sec_disp.split()
        if len(parts) < 2:
            continue
        model = parts[0][3:].lower()
        target_disp = ' '.join(parts[1:])
        target_low = target_disp.lower()
        mux_name = parts[-1]
        mux_key = mux_name if (has_config and not case_conflicts) else mux_name.lower()
        by_target.setdefault(target_low, []).append((sec_disp, model, mux_name))
        by_mux.setdefault(mux_key, []).append(sec_disp)
        if target_low not in settings:
            orphan_errors.append(
                '[%s] targets missing stepper section [%s]' % (sec_disp, target_disp))

    collisions = {
        mux_key: tuple(secs) for mux_key, secs in by_mux.items() if len(secs) > 1
    }
    return by_target, collisions, orphan_errors


def _bind_driver(settings: dict, stepper_low: str,
                 case_map: 'dict[str, str]',
                 case_conflicts: 'dict[str, tuple[str, ...]]',
                 has_config: bool,
                 tmc_by_target: dict, tmc_collisions: dict,
                 kin_coeffs: 'tuple[tuple[str, float], ...]' = ()) -> DriverBinding:
    stepper_conflict = case_conflicts.get(stepper_low)
    stepper_disp = stepper_low if stepper_conflict else case_map.get(stepper_low, stepper_low)
    issues: 'list[str]' = []
    if stepper_conflict:
        issues.append(
            'ambiguous stepper section case (%s): settings collapse multiple sections, '
            'so group composition and driver address are not established'
            % ', '.join('[%s]' % s for s in stepper_conflict))

    entries = tmc_by_target.get(stepper_low, ())
    tmc_sec: 'str | None' = None
    model: 'str | None' = None
    mux_name: 'str | None' = None
    supported = False

    if not entries:
        issues.append('[%s] has no TMC driver section' % stepper_disp)
    elif len(entries) > 1:
        distinct_lows = {e[0].lower() for e in entries}
        if len(distinct_lows) == 1 and next(iter(distinct_lows)) in case_conflicts:
            issues.append(
                'ambiguous TMC section case (%s): settings collapse multiple sections, '
                'so exact STEPPER= address is not established'
                % ', '.join('[%s]' % e[0] for e in entries))
        else:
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
        mux_key = mux_name if (has_config and not case_conflicts) else mux_name.lower()
        colliding = tmc_collisions.get(mux_key)
        if colliding:
            supported = False
            mux_name = None
            issues.append(
                'TMC G-code STEPPER=%s collides across %s'
                % (entries[0][2], ', '.join('[%s]' % s for s in colliding)))

    if stepper_conflict:
        supported = False
        mux_name = None

    auto_low = 'autotune_tmc ' + stepper_low
    auto_sec: 'str | None' = None
    auto_goal = tmc.autotune_goal(settings, stepper_low)
    if auto_low in case_conflicts:
        issues.append(
            'ambiguous autotune section case (%s)'
            % ', '.join('[%s]' % s for s in case_conflicts[auto_low]))
    if auto_goal is not None:
        auto_sec = case_map.get(auto_low, auto_low)
    elif ' ' in stepper_low:
        short_auto = 'autotune_tmc ' + stepper_low.split()[-1]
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


def _is_implicit_accel_section(sec_low: str) -> bool:
    """Only dedicated accelerometer sections count implicitly; [beacon] requires explicit binding."""
    parts = sec_low.split()
    return bool(parts) and parts[0] in ACCEL_SECTIONS


def _is_explicit_accel_target(settings: dict, name: str) -> bool:
    """Validate an explicit [resonance_tester] chip name (excluding [beacon model ...])."""
    low = name.strip().lower()
    parts = low.split()
    if not parts or low not in settings:
        return False
    if parts[0] in ACCEL_SECTIONS:
        return True
    if parts[0] == 'beacon':
        return low == 'beacon' or (len(parts) == 3 and parts[1] == 'sensor')
    return False


def _resolve_sensor_for_axis(settings: dict, case_map: 'dict[str, str]',
                             case_conflicts: 'dict[str, tuple[str, ...]]',
                             has_config: bool,
                             axis: 'str | None', *,
                             multi_carriage_axis: bool = False,
                             allow_x_fallback_on_y: bool = False) -> SensorBinding:
    raw_res = settings.get('resonance_tester')
    resonance = raw_res if isinstance(raw_res, dict) else {}

    def opt(key: str) -> str:
        val = resonance.get(key)
        return val.strip() if isinstance(val, str) else ''

    sensors_low = sorted(
        name for name in settings
        if isinstance(name, str) and _is_implicit_accel_section(name)
    )
    candidates_disp = tuple(case_map.get(s, s) for s in sensors_low)
    chips = [c.strip() for c in opt('accel_chips').split(',') if c.strip()]
    chip_x, chip_y, chip = opt('accel_chip_x'), opt('accel_chip_y'), opt('accel_chip')

    def cmd_for(sec_name: str) -> str:
        return accel_command_chip(settings, sec_name)

    if multi_carriage_axis:
        explicit_entries = (
            ([chip_x] if axis == 'x' and chip_x else [])
            + ([chip_y] if axis == 'y' and chip_y else [])
            + chips
            + ([chip] if chip else [])
        )
        valid_explicit = [
            case_map.get(e.lower(), e)
            for e in explicit_entries
            if _is_explicit_accel_target(settings, e)
        ]
        listed: 'list[str]' = []
        for entry in (valid_explicit + list(candidates_disp)):
            if entry and entry not in listed:
                listed.append(entry)
        if not listed:
            bad = next((e for e in explicit_entries if e), None)
            reason = (
                '[resonance_tester] names %r, which is not a configured accelerometer section' % bad
                if bad else 'no accelerometer configured in [resonance_tester] or sensor sections'
            )
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False, reason=reason,
            )
        cmds = tuple(dict.fromkeys(cmd_for(s) for s in listed))
        unconfirmed = (not has_config and any(' ' in s for s in listed)) or any(
            s.lower() in case_conflicts for s in listed
        )
        return SensorBinding(
            status='unverified_carriage',
            chip_section=None,
            candidate_sections=tuple(listed),
            command_chips=cmds,
            case_unconfirmed=unconfirmed,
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
            case_unconfirmed=(not has_config and any(' ' in s for s in candidates_disp)),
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
            if not has_config and len(sensors_low[0].split()) > 1:
                case_unconfirmed = True
        elif len(sensors_low) > 1:
            cmds = tuple(dict.fromkeys(cmd_for(s) for s in candidates_disp))
            return SensorBinding(
                status='ambiguous', chip_section=None, candidate_sections=candidates_disp,
                command_chips=cmds,
                case_unconfirmed=(not has_config and any(' ' in s for s in candidates_disp)),
                reason='several accelerometer sections configured; set [resonance_tester] accel_chip',
            )
        else:
            return SensorBinding(
                status='missing', chip_section=None, candidate_sections=(),
                command_chips=(), case_unconfirmed=False,
                reason='no accelerometer section or [resonance_tester] accel_chip in config',
            )

    sel_low = selected.lower()
    if from_resonance_tester and not _is_explicit_accel_target(settings, selected):
        return SensorBinding(
            status='missing',
            chip_section=None,
            candidate_sections=candidates_disp,
            command_chips=(),
            case_unconfirmed=False,
            reason='[resonance_tester] names %r, which is not a configured accelerometer section' % selected,
        )
    if sel_low in case_conflicts:
        return SensorBinding(
            status='ambiguous',
            chip_section=None,
            candidate_sections=case_conflicts[sel_low],
            command_chips=(),
            case_unconfirmed=True,
            reason='conflicting sensor section case (%s)'
            % ', '.join('[%s]' % s for s in case_conflicts[sel_low]),
        )
    if sel_low in case_map:
        selected = case_map[sel_low]
    return SensorBinding(
        status='config_only',
        chip_section=selected,
        candidate_sections=(selected,),
        command_chips=(cmd_for(selected),),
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

    for opt in STEP_OPTIONS:
        vals: 'dict[str, float | None]' = {}
        opt_failed = False
        for drv in drivers:
            try:
                vals[drv.stepper_section] = step_option(settings, drv.stepper_key, opt)
            except (TypeError, ValueError, ZeroDivisionError):
                raw_val = (settings.get(drv.stepper_key) or {}).get(opt)
                issues.append('[%s] has invalid %s=%r' % (drv.stepper_section, opt, raw_val))
                opt_failed = True
        if len(drivers) > 1 and not opt_failed and len(set(vals.values())) > 1:
            issues.append(
                'coupled motors differ in %s (%s)'
                % (opt, ', '.join(
                    '%s=%s' % (s, 'unset' if v is None else '%g' % v) for s, v in vals.items())))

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
            r_vals = {s: (sec or {}).get(opt) for s, sec in tmc_secs.items()}
            if len(set(map(str, r_vals.values()))) > 1:
                warnings.append(
                    'coupled drivers differ in %s (%s)'
                    % (opt, ', '.join('%s=%s' % (s, v) for s, v in r_vals.items())))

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


def _extruder_bindings(settings: dict, case_map: 'dict[str, str]',
                       case_conflicts: 'dict[str, tuple[str, ...]]',
                       has_config: bool,
                       tmc_by_target: dict, tmc_collisions: dict):
    primary = None
    if 'extruder' in settings or 'extruder' in tmc_by_target:
        primary = _bind_driver(settings, 'extruder', case_map, case_conflicts,
                               has_config, tmc_by_target, tmc_collisions)
    extras = []
    all_keys = sorted(
        {s for s in settings if isinstance(s, str)}
        | {t for t in tmc_by_target if isinstance(t, str)}
    )
    for sec_low in all_keys:
        if re.fullmatch(r'extruder[1-9][0-9]*', sec_low) or sec_low.startswith('extruder_stepper '):
            extras.append(_bind_driver(settings, sec_low, case_map, case_conflicts,
                                       has_config, tmc_by_target, tmc_collisions))
    return primary, tuple(extras)


def _extract_live_dc(live_status: 'dict | None') -> 'tuple[dict[str, str], tuple[str | None, str | None]]':
    """Read both dual_carriage['carriages'] and top-level carriage_0 / carriage_1 keys."""
    if not isinstance(live_status, dict):
        return {}, (None, None)
    dc = live_status.get('dual_carriage')
    if not isinstance(dc, dict):
        return {}, (None, None)
    carriages = dc.get('carriages')
    named = (
        {
            str(k): str(v).strip().upper()
            for k, v in carriages.items()
            if isinstance(k, str) and isinstance(v, str) and v.strip()
        }
        if isinstance(carriages, dict) else {}
    )
    c0 = dc.get('carriage_0')
    c1 = dc.get('carriage_1')
    idx0 = c0.strip().upper() if isinstance(c0, str) and c0.strip() else None
    idx1 = c1.strip().upper() if isinstance(c1, str) and c1.strip() else None
    return named, (idx0, idx1)


def _lookup_live_mode(named_modes: 'dict[str, str]', rail_disp: str, short_name: str,
                      fallback_mode: 'str | None' = None) -> 'str | None':
    for candidate in (rail_disp, short_name):
        if candidate in named_modes:
            return named_modes[candidate]
    low_targets = {rail_disp.lower(), short_name.lower()}
    for k, mode in named_modes.items():
        if k.lower() in low_targets:
            return mode
    return fallback_mode


def _rail_sort_key(root_rails: 'Mapping[str, dict]', r_key: str):
    info = root_rails[r_key]
    ax_ord = VALID_AXES.index(info['axis']) if info['axis'] in VALID_AXES else 9
    kind_ord = 0 if info['kind'] == 'carriage' else 1
    return (ax_ord, kind_ord, info['name'].lower(), info['name'])


def _parse_generic_carriages(settings: dict,
                             case_map: 'dict[str, str]',
                             case_conflicts: 'dict[str, tuple[str, ...]]',
                             exact_case: bool,
                             limits_ok: bool,
                             limit_issues: 'Sequence[str]'):
    """Parse [carriage ...], [dual_carriage ...], and [extra_carriage ...] definitions."""
    config_errors: 'list[str]' = []
    primary_rails: 'dict[str, dict]' = {}
    carriages_lookup: 'dict[str, dict]' = {}
    primary_by_axis: 'dict[str, list[str]]' = {'x': [], 'y': [], 'z': []}

    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('carriage '):
            continue
        sec_disp = sec_low if sec_low in case_conflicts else case_map.get(sec_low, sec_low)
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
            cand = short if exact_case else short.lower()
            if cand in VALID_AXES:
                axis = cand
            else:
                config_errors.append('[%s] is missing required option axis (x, y or z)' % sec_disp)
        else:
            cand = str(raw_axis).strip()
            cand = cand if exact_case else cand.lower()
            if cand in VALID_AXES:
                axis = cand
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
        sec_issues = (
            ('ambiguous carriage section case (%s)'
             % ', '.join('[%s]' % s for s in case_conflicts[sec_low]),)
            if sec_low in case_conflicts else ()
        )
        info = {
            'key': key, 'name': short, 'kind': 'carriage',
            'section_low': sec_low, 'section_disp': sec_disp,
            'axis': axis, 'root_key': key, 'primary_key': None,
            'bounds': bounds, 'extra_names': [], 'section_issues': list(sec_issues),
        }
        primary_rails[key] = info
        carriages_lookup[key] = info
        if sec_low in case_conflicts:
            for variant in case_conflicts[sec_low]:
                v_parts = variant.split()
                if len(v_parts) == 2:
                    carriages_lookup.setdefault(v_parts[-1] if exact_case else v_parts[-1].lower(), info)
        if axis in primary_by_axis:
            primary_by_axis[axis].append(short)

    for ax in VALID_AXES:
        found = primary_by_axis[ax]
        if len(found) > 1:
            config_errors.append('axis %r is set for multiple primary carriages (%s)'
                                 % (ax, ', '.join(found)))
        elif not found:
            config_errors.append('no primary [carriage ...] defined for axis %r' % ax)

    dual_rails: 'dict[str, dict]' = {}
    dual_raw_entries: 'list[tuple[str, str, str, str, dict]]' = []
    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('dual_carriage '):
            continue
        sec_disp = sec_low if sec_low in case_conflicts else case_map.get(sec_low, sec_low)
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
        sec_issues = (
            ['ambiguous carriage section case (%s)'
             % ', '.join('[%s]' % s for s in case_conflicts[sec_low])]
            if sec_low in case_conflicts else []
        )
        info = {
            'key': key, 'name': short, 'kind': 'dual_carriage',
            'section_low': sec_low, 'section_disp': sec_disp,
            'axis': None, 'root_key': key, 'primary_key': None,
            'bounds': None, 'extra_names': [], 'section_issues': sec_issues,
        }
        dual_rails[key] = info
        carriages_lookup[key] = info
        if sec_low in case_conflicts:
            for variant in case_conflicts[sec_low]:
                v_parts = variant.split()
                if len(v_parts) == 2:
                    carriages_lookup.setdefault(v_parts[-1] if exact_case else v_parts[-1].lower(), info)
        dual_raw_entries.append((key, short, sec_low, sec_disp, opts))

    dual_count_by_primary: 'dict[str, list[str]]' = {}
    for key, short, _sec_low, sec_disp, opts in dual_raw_entries:
        raw_primary = opts.get('primary_carriage')
        raw_axis = opts.get('axis')
        primary_key: 'str | None' = None
        primary_info: 'dict | None' = None
        axis = None

        if raw_primary is not None and str(raw_primary).strip():
            p_text = str(raw_primary).strip()
            p_lookup = p_text if exact_case else p_text.lower()
            p_info = carriages_lookup.get(p_lookup) if p_lookup != key else None
            if p_info is None:
                config_errors.append(
                    '[%s] primary_carriage=%r does not reference a defined carriage'
                    % (sec_disp, raw_primary))
            elif p_info['kind'] == 'dual_carriage' and (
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
                    ax_norm = str(raw_axis).strip()
                    ax_norm = ax_norm if exact_case else ax_norm.lower()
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
                ax_norm = str(raw_axis).strip()
                ax_norm = ax_norm if exact_case else ax_norm.lower()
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

    extra_entries: 'list[tuple[str, str, str, str, dict]]' = []
    extra_keys: 'set[str]' = set()
    for sec_low in sorted(settings):
        if not isinstance(sec_low, str) or not sec_low.startswith('extra_carriage '):
            continue
        sec_disp = sec_low if sec_low in case_conflicts else case_map.get(sec_low, sec_low)
        tokens = sec_disp.split()
        if len(tokens) != 2:
            config_errors.append('[%s] must be named [extra_carriage <name>] without spaces in <name>'
                                 % sec_disp)
            if len(tokens) < 2:
                continue
        short = tokens[-1]
        key = short if exact_case else short.lower()
        opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
        extra_entries.append((key, short, sec_low, sec_disp, opts))
        extra_keys.add(key)

    for key, short, sec_low, sec_disp, opts in extra_entries:
        if key in carriages_lookup:
            config_errors.append('redefinition of carriage %r in [%s]' % (short, sec_disp))
            continue
        if not str(opts.get('endstop_pin') or '').strip():
            config_errors.append('[%s] is missing endstop_pin' % sec_disp)
        raw_primary = opts.get('primary_carriage')
        if raw_primary is None or not str(raw_primary).strip():
            config_errors.append('[%s] is missing required primary_carriage' % sec_disp)
            continue
        p_lookup = str(raw_primary).strip()
        p_lookup = p_lookup if exact_case else p_lookup.lower()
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
        if sec_low in case_conflicts:
            target_root['section_issues'].append(
                'ambiguous extra_carriage section case (%s)'
                % ', '.join('[%s]' % s for s in case_conflicts[sec_low]))
        target_root['extra_names'].append(short)
        carriages_lookup[key] = {
            'key': key, 'name': short, 'kind': 'extra_carriage',
            'section_low': sec_low, 'section_disp': sec_disp,
            'axis': target_root['axis'], 'root_key': target_root['key'],
            'primary_key': target_root['key'], 'bounds': target_root['bounds'],
        }
        if sec_low in case_conflicts:
            for variant in case_conflicts[sec_low]:
                v_parts = variant.split()
                if len(v_parts) == 2:
                    carriages_lookup.setdefault(
                        v_parts[-1] if exact_case else v_parts[-1].lower(),
                        carriages_lookup[key],
                    )

    return primary_rails, dual_rails, root_rails, carriages_lookup, config_errors


def _parse_generic_steppers(settings: dict,
                            raw_config: 'Mapping[str, Any] | None',
                            root_rails: 'Mapping[str, dict]',
                            carriages_lookup: 'Mapping[str, dict]',
                            case_map: 'dict[str, str]',
                            case_conflicts: 'dict[str, tuple[str, ...]]',
                            has_config: bool,
                            exact_case: bool,
                            tmc_by_target: dict,
                            tmc_collisions: dict,
                            limits_ok: bool,
                            limit_issues: 'Sequence[str]'):
    """Bind all [stepper ...] and orphaned [tmc* stepper ...] entries to carriages."""
    referenced_carriages: 'set[str]' = set()
    stepper_entries: 'list[dict]' = []
    unresolved_groups: 'list[DriveGroup]' = []
    config_errors: 'list[str]' = []

    all_stepper_keys = sorted(
        {s for s in settings if isinstance(s, str) and s.startswith('stepper ')}
        | {t for t in tmc_by_target if t.startswith('stepper ')}
    )
    empty_sensor = _resolve_sensor_for_axis(
        settings, case_map, case_conflicts, has_config, None)
    empty_bounds = _read_rail_bounds(
        settings, None, None, printer_limits_ok=limits_ok, printer_limit_issues=limit_issues)

    for sec_low in all_stepper_keys:
        if sec_low in case_conflicts:
            sec_disp = sec_low
        elif sec_low in case_map:
            sec_disp = case_map[sec_low]
        elif sec_low in tmc_by_target:
            sec_disp = ' '.join(tmc_by_target[sec_low][0][0].split()[1:])
        else:
            sec_disp = sec_low

        variant_exprs: 'list[tuple[str, Any]]' = []
        if sec_low in case_conflicts and isinstance(raw_config, Mapping):
            for v_name in case_conflicts[sec_low]:
                v_sec = raw_config.get(v_name)
                if isinstance(v_sec, Mapping):
                    v_expr = next((v_sec[k] for k in v_sec if str(k).lower() == 'carriages'), None)
                    variant_exprs.append((v_name, v_expr))

        if sec_low not in settings:
            parsed_terms, expr_errors = [], [
                'missing [%s] stepper section (carriages linkage unknown)' % sec_disp,
            ]
        elif len(variant_exprs) > 1:
            parsed_by_variant = []
            expr_errors = []
            for v_name, v_expr in variant_exprs:
                v_terms, v_errs = parse_klipper_carriages_expr(
                    v_expr, carriages_lookup, exact_case=exact_case)
                for err in v_errs:
                    config_errors.append('[%s] %s' % (v_name, err))
                    expr_errors.append(err)
                for c_name, _ in v_terms:
                    referenced_carriages.add(c_name if exact_case else c_name.lower())
                parsed_by_variant.append((v_name, v_terms))
            distinct_targets = {
                tuple((c_name, round(c_val, 9)) for c_name, c_val in v_terms)
                for _, v_terms in parsed_by_variant
            }
            if len(distinct_targets) > 1:
                conflict_msg = (
                    'conflicting carriages across case-colliding sections (%s)'
                    % ', '.join('[%s]' % v_name for v_name, _ in parsed_by_variant)
                )
                expr_errors.append(conflict_msg)
                config_errors.append(conflict_msg)
                for _, v_terms in parsed_by_variant:
                    for c_name, _ in v_terms:
                        c_meta = carriages_lookup[c_name if exact_case else c_name.lower()]
                        r_target = root_rails.get(c_meta['root_key'])
                        if r_target is not None and conflict_msg not in r_target['section_issues']:
                            r_target['section_issues'].append(conflict_msg)
                parsed_terms = []
            else:
                parsed_terms = parsed_by_variant[0][1]
        else:
            opts = settings.get(sec_low) if isinstance(settings.get(sec_low), dict) else {}
            parsed_terms, expr_errors = parse_klipper_carriages_expr(
                opts.get('carriages'), carriages_lookup, exact_case=exact_case)
            for err in expr_errors:
                config_errors.append('[%s] %s' % (sec_disp, err))

        binding = _bind_driver(
            settings, sec_low, case_map, case_conflicts, has_config,
            tmc_by_target, tmc_collisions, kin_coeffs=tuple(parsed_terms),
        )
        for c_name, _ in parsed_terms:
            referenced_carriages.add(c_name if exact_case else c_name.lower())

        if not parsed_terms or expr_errors:
            issues = tuple(dict.fromkeys(
                ['[%s] %s' % (sec_disp, e) for e in expr_errors] + list(binding.issues)
            ))
            unresolved_groups.append(DriveGroup(
                group_key='unresolved:' + sec_disp,
                label=None,
                axes=(),
                kind='unresolved',
                carriages=tuple(name for name, _ in parsed_terms),
                root_carriage=None,
                peer_carriages=(),
                drivers=(binding,),
                travel=empty_bounds,
                sensor=empty_sensor,
                live_carriage_mode=None,
                live_peer_modes=(),
                config_issues=issues,
                warnings=(),
                missing_runtime_data=('valid carriages binding required before axis/sensor resolution',),
                motion_supported=False,
                motion_blockers=(_PREVIEW_BLOCKER, *issues),
                live_modes=(),
            ))
            continue

        root_terms = []
        for c_name, coeff in parsed_terms:
            c_meta = carriages_lookup[c_name if exact_case else c_name.lower()]
            root_terms.append((c_meta['root_key'], c_meta['axis'], coeff))
        stepper_entries.append({
            'binding': binding,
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

    return stepper_entries, referenced_carriages, unresolved_groups, config_errors


def _connected_rail_components(root_rails: 'Mapping[str, dict]',
                               stepper_entries: 'Sequence[dict]'):
    """Find connected (rails, steppers) components in deterministic axis/name order."""
    rail_to_steppers: 'dict[str, list[int]]' = {r_key: [] for r_key in root_rails}
    for idx, st in enumerate(stepper_entries):
        for r_key in st['root_keys']:
            rail_to_steppers.setdefault(r_key, []).append(idx)

    visited_rails: 'set[str]' = set()
    visited_steppers: 'set[int]' = set()
    components: 'list[tuple[list[str], list[int]]]' = []
    sort_key = lambda rk: _rail_sort_key(root_rails, rk)

    for start_rail in sorted(root_rails, key=sort_key):
        if start_rail in visited_rails or not rail_to_steppers.get(start_rail):
            continue
        comp_rails: 'list[str]' = []
        comp_steppers: 'list[int]' = []
        queue = [start_rail]
        visited_rails.add(start_rail)
        while queue:
            rk = queue.pop(0)
            comp_rails.append(rk)
            for s_idx in rail_to_steppers.get(rk, ()):
                if s_idx not in visited_steppers:
                    visited_steppers.add(s_idx)
                    comp_steppers.append(s_idx)
                    for other_rk in stepper_entries[s_idx]['root_keys']:
                        if other_rk not in visited_rails:
                            visited_rails.add(other_rk)
                            queue.append(other_rk)
        comp_rails.sort(key=sort_key)
        comp_steppers.sort(key=lambda i: (
            stepper_entries[i]['binding'].stepper_section.lower(),
            stepper_entries[i]['binding'].stepper_section,
        ))
        components.append((comp_rails, comp_steppers))
    return components


def _collect_component_live_modes(comp_rails: 'Sequence[str]',
                                  axes: 'Sequence[str]',
                                  root_rails: 'Mapping[str, dict]',
                                  roots_by_axis: 'Mapping[str, Sequence[str]]',
                                  named_modes: 'dict[str, str]',
                                  fallback_by_key: 'Mapping[str, str | None]'):
    """Collect named live dual_carriage modes and COPY/MIRROR warnings for any group."""
    sort_key = lambda rk: _rail_sort_key(root_rails, rk)
    own_modes: 'list[tuple[str, str]]' = []
    for rk in comp_rails:
        r_info = root_rails[rk]
        mode = _lookup_live_mode(
            named_modes, r_info['section_disp'], r_info['name'], fallback_by_key.get(rk))
        if mode is not None:
            own_modes.append((r_info['name'], mode))

    comp_set = set(comp_rails)
    peer_modes: 'list[tuple[str, str]]' = []
    for ax in axes:
        for pk in sorted(roots_by_axis.get(ax, ()), key=sort_key):
            if pk in comp_set:
                continue
            p_info = root_rails[pk]
            p_mode = _lookup_live_mode(
                named_modes, p_info['section_disp'], p_info['name'], fallback_by_key.get(pk))
            if p_mode is not None:
                peer_modes.append((p_info['name'], p_mode))

    all_modes = tuple(own_modes + peer_modes)
    copy_mirror_notes = [
        'dual_carriage %s is in %s mode (couples carriages on G1 moves)' % (c_name, c_mode)
        for c_name, c_mode in all_modes
        if c_mode in ('COPY', 'MIRROR')
    ]
    return own_modes, peer_modes, all_modes, copy_mirror_notes


def _build_single_rail_group(settings: dict,
                             r_info: dict,
                             comp_steppers: 'Sequence[int]',
                             stepper_entries: 'Sequence[dict]',
                             referenced_carriages: 'set[str]',
                             root_rails: 'Mapping[str, dict]',
                             roots_by_axis: 'Mapping[str, Sequence[str]]',
                             case_map: 'dict[str, str]',
                             case_conflicts: 'dict[str, tuple[str, ...]]',
                             has_config: bool,
                             exact_case: bool,
                             named_modes: 'dict[str, str]',
                             fallback_by_key: 'Mapping[str, str | None]') -> DriveGroup:
    axis = r_info['axis']
    drivers = tuple(stepper_entries[i]['binding'] for i in comp_steppers)
    used_carriages = [r_info['name']]
    for extra_name in r_info['extra_names']:
        ex_key = extra_name if exact_case else extra_name.lower()
        if ex_key in referenced_carriages and extra_name not in used_carriages:
            used_carriages.append(extra_name)

    sort_key = lambda rk: _rail_sort_key(root_rails, rk)
    peers = tuple(
        root_rails[pk]['name']
        for pk in sorted(roots_by_axis.get(axis or '', ()), key=sort_key)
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
    group_issues = list(dict.fromkeys([
        *r_info.get('section_issues', ()),
        *travel.issues,
        *drv_issues,
    ]))

    own_modes, peer_modes, all_modes, copy_mirror_notes = _collect_component_live_modes(
        (r_info['key'],), (axis,) if axis else (), root_rails, roots_by_axis,
        named_modes, fallback_by_key,
    )
    live_own = own_modes[0][1] if own_modes else None
    for note in copy_mirror_notes:
        if note not in warnings:
            warnings.append(note)

    if axis == 'z':
        sensor = SensorBinding(
            status='missing', chip_section=None, candidate_sections=(),
            command_chips=(), case_unconfirmed=False,
            reason='Z axis tuning is not supported (#138)',
        )
        missing_runtime = ('Z axis motion and tuning are out of scope (#138)',)
        blockers = ('Z axis tuning is not supported (#138)', *group_issues)
    else:
        sensor = _resolve_sensor_for_axis(
            settings, case_map, case_conflicts, has_config, axis,
            multi_carriage_axis=multi_carriage_axis,
        )
        missing_list: 'list[str]' = []
        blocker_list: 'list[str]' = [_PREVIEW_BLOCKER]
        if multi_carriage_axis:
            if all_modes:
                missing_list.append(
                    'locked carriage mode during motion '
                    '(current snapshot can change via SET_DUAL_CARRIAGE before a run)')
            else:
                missing_list.append(
                    'live dual_carriage mode (PRIMARY vs INACTIVE/COPY/MIRROR) '
                    'and locked selection during motion')
            missing_list.extend([
                'parked position of peer carriage (%s) and collision-free travel clearance'
                % ', '.join(peers),
                'physical accelerometer mounting per carriage (%s)'
                % ', '.join((r_info['name'], *peers)),
            ])
        elif sensor.status == 'config_only':
            missing_list.append(
                'live accelerometer stream check (%s)'
                % (' and '.join('ACCELEROMETER_QUERY CHIP=' + c for c in sensor.command_chips)))
        elif sensor.status in ('missing', 'ambiguous'):
            blocker_list.append('accelerometer: ' + sensor.reason)

        if len(drivers) > 1:
            missing_list.append(
                'synchronized G1 rail motion and abort recovery for %s '
                '(single-motor FORCE_MOVE would rack the coupled rail)'
                % ', '.join(d.stepper_section for d in drivers))
        missing_list.append(
            'live carriage coefficients (SET_STEPPER_CARRIAGES can change coefficients at runtime)')
        blocker_list.extend(copy_mirror_notes)
        blocker_list.extend(group_issues)
        missing_runtime = tuple(missing_list)
        blockers = tuple(dict.fromkeys(blocker_list))

    primary_key = r_info.get('primary_key')
    primary_name = root_rails[primary_key]['name'] if primary_key in root_rails else None

    return DriveGroup(
        group_key='%s:%s' % (r_info['kind'], r_info['name']),
        label=None,
        axes=(axis,) if axis else (),
        kind=kind,
        carriages=tuple(used_carriages),
        root_carriage=r_info['name'],
        peer_carriages=peers,
        drivers=drivers,
        travel=travel,
        sensor=sensor,
        live_carriage_mode=live_own,
        live_peer_modes=tuple(peer_modes),
        config_issues=tuple(group_issues),
        warnings=tuple(warnings),
        missing_runtime_data=missing_runtime,
        motion_supported=False,
        motion_blockers=tuple(dict.fromkeys(blockers)),
        live_modes=all_modes,
        primary_carriage=primary_name,
    )


def _build_mixed_rail_group(settings: dict,
                            comp_rails: 'Sequence[str]',
                            comp_steppers: 'Sequence[int]',
                            stepper_entries: 'Sequence[dict]',
                            root_rails: 'Mapping[str, dict]',
                            roots_by_axis: 'Mapping[str, Sequence[str]]',
                            case_map: 'dict[str, str]',
                            case_conflicts: 'dict[str, tuple[str, ...]]',
                            has_config: bool,
                            named_modes: 'dict[str, str]',
                            fallback_by_key: 'Mapping[str, str | None]') -> DriveGroup:
    drivers = tuple(stepper_entries[i]['binding'] for i in comp_steppers)
    axes = tuple(dict.fromkeys(
        root_rails[rk]['axis'] for rk in comp_rails if root_rails[rk]['axis'] is not None
    ))
    r_names = tuple(root_rails[rk]['name'] for rk in comp_rails)
    drv_issues, warnings = _check_coupled_drivers(settings, drivers)
    rail_issues: 'list[str]' = []
    for rk in comp_rails:
        for item in (*root_rails[rk].get('section_issues', ()), *root_rails[rk]['bounds'].issues):
            if item not in rail_issues:
                rail_issues.append(item)
    mixed_issue = (
        'mixed multi-carriage linkage across (%s) couples axes (%s)'
        % (', '.join(r_names), ', '.join(axes) or 'unknown')
    )
    all_issues = tuple(dict.fromkeys([mixed_issue, *rail_issues, *drv_issues]))

    _own, _peers, all_modes, copy_mirror_notes = _collect_component_live_modes(
        comp_rails, axes, root_rails, roots_by_axis, named_modes, fallback_by_key,
    )
    for note in copy_mirror_notes:
        if note not in warnings:
            warnings.append(note)

    sensor = _resolve_sensor_for_axis(settings, case_map, case_conflicts, has_config, None)
    return DriveGroup(
        group_key='mixed:' + '+'.join(r_names),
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
            complete=False, span=None, issues=tuple(rail_issues),
        ),
        sensor=sensor,
        live_carriage_mode=None,
        live_peer_modes=all_modes,
        config_issues=all_issues,
        warnings=tuple(warnings),
        missing_runtime_data=(
            'coupled multi-carriage stress vectors and safe stroke bounds are unknown',
            'physical accelerometer binding across coupled carriages is unknown',
        ),
        motion_supported=False,
        motion_blockers=tuple(dict.fromkeys([_PREVIEW_BLOCKER, *copy_mirror_notes, *all_issues])),
        live_modes=all_modes,
    )


def _inspect_generic_cartesian(settings: dict,
                               raw_config: 'Mapping[str, Any] | None',
                               case_map: 'dict[str, str]',
                               case_conflicts: 'dict[str, tuple[str, ...]]',
                               has_config: bool,
                               exact_case_known: bool,
                               tmc_by_target: dict,
                               tmc_collisions: dict,
                               base_errors: 'Sequence[str]',
                               live_status: 'dict | None') -> KinematicsLayout:
    config_errors = list(base_errors)
    limits_ok, limit_issues = _printer_limit_issues(settings)
    config_errors.extend(limit_issues)

    primary_rails, dual_rails, root_rails, carriages_lookup, carriage_errors = _parse_generic_carriages(
        settings, case_map, case_conflicts, has_config, limits_ok, limit_issues)
    config_errors.extend(carriage_errors)

    stepper_entries, referenced_carriages, unresolved_groups, stepper_errors = _parse_generic_steppers(
        settings, raw_config, root_rails, carriages_lookup, case_map, case_conflicts,
        has_config, has_config, tmc_by_target, tmc_collisions, limits_ok, limit_issues)
    config_errors.extend(stepper_errors)

    legacy_xy = sorted(
        case_map.get(s, s) for s in settings
        if isinstance(s, str) and re.fullmatch(r'stepper_[xy](?:[1-9][0-9]?)?', s)
    )
    if legacy_xy:
        config_errors.append(
            'legacy section(s) %s are ignored by generic_cartesian (use [stepper <name>] with carriages)'
            % ', '.join('[%s]' % s for s in legacy_xy))

    roots_by_axis: 'dict[str, list[str]]' = {'x': [], 'y': [], 'z': []}
    for r_key, r_info in root_rails.items():
        if r_info['axis'] in roots_by_axis:
            roots_by_axis[r_info['axis']].append(r_key)

    named_modes, indexed_modes = _extract_live_dc(live_status)
    fallback_by_key: 'dict[str, str | None]' = {}
    if not named_modes and dual_rails and any(indexed_modes):
        dc_axes = {d['axis'] for d in dual_rails.values() if d['axis'] in ('x', 'y')}
        idex_order = (
            [p['key'] for p in primary_rails.values() if p['axis'] in dc_axes]
            + [d['key'] for d in dual_rails.values()]
        )
        if len(idex_order) == 2:
            fallback_by_key[idex_order[0]] = indexed_modes[0]
            fallback_by_key[idex_order[1]] = indexed_modes[1]

    xy_groups: 'list[DriveGroup]' = []
    z_groups: 'list[DriveGroup]' = []
    for comp_rails, comp_steppers in _connected_rail_components(root_rails, stepper_entries):
        if len(comp_rails) == 1:
            group = _build_single_rail_group(
                settings, root_rails[comp_rails[0]], comp_steppers, stepper_entries,
                referenced_carriages, root_rails, roots_by_axis, case_map, case_conflicts,
                has_config, has_config, named_modes, fallback_by_key,
            )
            if group.axes == ('z',):
                z_groups.append(group)
            else:
                xy_groups.append(group)
        else:
            xy_groups.append(_build_mixed_rail_group(
                settings, comp_rails, comp_steppers, stepper_entries,
                root_rails, roots_by_axis, case_map, case_conflicts,
                has_config, named_modes, fallback_by_key,
            ))

    xy_groups.extend(unresolved_groups)
    extruder, extra_extruders = _extruder_bindings(
        settings, case_map, case_conflicts, has_config, tmc_by_target, tmc_collisions)
    return KinematicsLayout(
        kinematics='generic_cartesian',
        supported_xy_motion=False,
        xy_groups=tuple(xy_groups),
        z_groups=tuple(z_groups),
        extruder=extruder,
        extra_extruders=extra_extruders,
        config_errors=tuple(dict.fromkeys(config_errors)),
        exact_case_known=exact_case_known,
    )


def _inspect_classic(kinematics: str, settings: dict,
                     case_map: 'dict[str, str]',
                     case_conflicts: 'dict[str, tuple[str, ...]]',
                     has_config: bool,
                     exact_case_known: bool,
                     tmc_by_target: dict, tmc_collisions: dict,
                     base_errors: 'Sequence[str]',
                     live_status: 'dict | None') -> KinematicsLayout:
    """Structural A/B (+ legacy [dual_carriage]) grouping without static motion admission."""
    limits_ok, limit_issues = _printer_limit_issues(settings)
    config_errors = list(base_errors) + list(limit_issues)
    kin_supported = kinematics in SUPPORTED_KINEMATICS
    named_modes, indexed_modes = _extract_live_dc(live_status)

    has_legacy_dc = 'dual_carriage' in settings or 'dual_carriage' in tmc_by_target
    dc_axis: 'str | None' = None
    dc_axes: 'set[str]' = set()
    if has_legacy_dc:
        dc_opts = settings.get('dual_carriage') if isinstance(settings.get('dual_carriage'), dict) else {}
        raw_dc_ax = dc_opts.get('axis')
        cand_ax = str(raw_dc_ax).strip().lower() if raw_dc_ax is not None else ''
        if cand_ax in ('x', 'y'):
            dc_axis = cand_ax
            dc_axes = {cand_ax}
        else:
            dc_axes = {'x', 'y'}
            config_errors.append(
                '[dual_carriage] has invalid or missing axis=%r (expected x or y)' % (raw_dc_ax,))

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
            _bind_driver(settings, s, case_map, case_conflicts, has_config,
                         tmc_by_target, tmc_collisions, kin_coeffs=((axis, 1.0),))
            for s in present
        )
        rail_disp = case_map.get('stepper_' + axis, 'stepper_' + axis)
        travel = _read_rail_bounds(
            settings, 'stepper_' + axis, rail_disp,
            is_dual=False, require_endstop=False,
            printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
        )
        drv_issues, warnings = _check_coupled_drivers(settings, drivers)
        group_issues = list(dict.fromkeys([*travel.issues, *drv_issues]))
        shares_dc = axis in dc_axes
        sensor = _resolve_sensor_for_axis(
            settings, case_map, case_conflicts, has_config, axis,
            multi_carriage_axis=shares_dc, allow_x_fallback_on_y=True,
        )

        blockers: 'list[str]' = []
        if not kin_supported:
            blockers.append(
                '%s is not supported for X/Y tuning (X motors move Z too)' % kinematics
                if kinematics.endswith('corexz')
                else 'kinematics %r is not supported for X/Y tuning' % kinematics
            )
        if shares_dc:
            blockers.append(
                '[dual_carriage] shares axis %s; carriage selection, clearance, '
                'and sensor mounting are not established from static config' % axis.upper())
        if sensor.status in ('missing', 'ambiguous'):
            blockers.append('accelerometer: ' + sensor.reason)
        blockers.extend(group_issues)

        dc_disp = case_map.get('dual_carriage', 'dual_carriage')
        live_own = None
        live_peers: 'tuple[tuple[str, str], ...]' = ()
        all_modes: 'tuple[tuple[str, str], ...]' = ()
        if shares_dc and dc_axis == axis:
            live_own = _lookup_live_mode(named_modes, rail_disp, rail_disp, indexed_modes[0])
            peer_mode = _lookup_live_mode(named_modes, dc_disp, dc_disp, indexed_modes[1])
            if peer_mode is not None:
                live_peers = ((dc_disp, peer_mode),)
            all_modes = tuple(
                item for item in ((rail_disp, live_own), (dc_disp, peer_mode)) if item[1] is not None
            )
            for c_name, c_mode in all_modes:
                if c_mode in ('COPY', 'MIRROR'):
                    note = 'dual_carriage %s is in %s mode (couples carriages on G1 moves)' % (c_name, c_mode)
                    warnings.append(note)
                    blockers.append(note)

        kind = 'idex_primary' if (shares_dc and dc_axis == axis) else (
            'coupled_rail' if len(drivers) > 1 else 'single'
        )
        dedup_blockers = tuple(dict.fromkeys(blockers))
        xy_groups.append(DriveGroup(
            group_key=axis,
            label=motor_label(axis),
            axes=(axis,),
            kind=kind,
            carriages=(rail_disp,),
            root_carriage=rail_disp,
            peer_carriages=(dc_disp,) if (shares_dc and dc_axis == axis) else (),
            drivers=drivers,
            travel=travel,
            sensor=sensor,
            live_carriage_mode=live_own,
            live_peer_modes=live_peers,
            config_issues=tuple(group_issues),
            warnings=tuple(dict.fromkeys(warnings)),
            missing_runtime_data=(),
            motion_supported=False if dedup_blockers else None,
            motion_blockers=dedup_blockers,
            live_modes=all_modes,
        ))

        if shares_dc and dc_axis == axis:
            dc_drv = _bind_driver(
                settings, 'dual_carriage', case_map, case_conflicts, has_config,
                tmc_by_target, tmc_collisions, kin_coeffs=((axis, 1.0),))
            dc_travel = _read_rail_bounds(
                settings, 'dual_carriage', dc_disp,
                is_dual=True, require_endstop=False, primary_bounds=travel,
                printer_limits_ok=limits_ok, printer_limit_issues=limit_issues,
            )
            dc_issues, dc_warnings = _check_coupled_drivers(settings, (dc_drv,))
            dc_group_issues = list(dict.fromkeys([*dc_travel.issues, *dc_issues]))
            dc_own = _lookup_live_mode(named_modes, dc_disp, dc_disp, indexed_modes[1])
            pri_mode = _lookup_live_mode(named_modes, rail_disp, rail_disp, indexed_modes[0])
            dc_peers = ((rail_disp, pri_mode),) if pri_mode is not None else ()
            dc_all_modes = tuple(
                item for item in ((dc_disp, dc_own), (rail_disp, pri_mode)) if item[1] is not None
            )
            dc_blockers = [
                '[dual_carriage] tuning is not supported without verified carriage selection, '
                'clearance, and accelerometer mounting',
                *dc_group_issues,
            ]
            for c_name, c_mode in dc_all_modes:
                if c_mode in ('COPY', 'MIRROR'):
                    note = 'dual_carriage %s is in %s mode (couples carriages on G1 moves)' % (c_name, c_mode)
                    dc_warnings.append(note)
                    dc_blockers.append(note)
            xy_groups.append(DriveGroup(
                group_key='dual_carriage',
                label=None,
                axes=(axis,),
                kind='idex_dual',
                carriages=(dc_disp,),
                root_carriage=dc_disp,
                peer_carriages=(rail_disp,),
                drivers=(dc_drv,),
                travel=dc_travel,
                sensor=sensor,
                live_carriage_mode=dc_own,
                live_peer_modes=dc_peers,
                config_issues=tuple(dc_group_issues),
                warnings=tuple(dict.fromkeys(dc_warnings)),
                missing_runtime_data=(),
                motion_supported=False,
                motion_blockers=tuple(dict.fromkeys(dc_blockers)),
                live_modes=dc_all_modes,
                primary_carriage=rail_disp,
            ))

    z_steppers = [
        s for s in ['stepper_z', *[f'stepper_z{i}' for i in range(1, 17)]]
        if s in settings or s in tmc_by_target
    ]
    z_groups: 'list[DriveGroup]' = []
    if z_steppers:
        z_drivers = tuple(
            _bind_driver(settings, s, case_map, case_conflicts, has_config,
                         tmc_by_target, tmc_collisions, kin_coeffs=(('z', 1.0),))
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
            motion_blockers=('Z axis tuning is not supported (#138)', *z_issues),
        ))

    extruder, extra_extruders = _extruder_bindings(
        settings, case_map, case_conflicts, has_config, tmc_by_target, tmc_collisions)
    return KinematicsLayout(
        kinematics=kinematics,
        supported_xy_motion=False if not kin_supported else None,
        xy_groups=tuple(xy_groups),
        z_groups=tuple(z_groups),
        extruder=extruder,
        extra_extruders=extra_extruders,
        config_errors=tuple(dict.fromkeys(config_errors)),
        exact_case_known=exact_case_known,
    )


def inspect_kinematics(settings: dict,
                       config_sections: 'Sequence[str] | Mapping[str, Any]' = (),
                       *,
                       live_status: 'dict | None' = None) -> KinematicsLayout:
    """Inspect a Klipper configuration dict without moving or mutating printer state."""
    norm_settings = settings if isinstance(settings, dict) else {}
    raw_names = _raw_section_names(config_sections)
    case_map, case_conflicts, has_config, exact_case_known = _build_case_map(config_sections)
    conflict_errors = [
        'conflicting section names differ only in case (%s); Klipper settings collapse them into one entry'
        % ', '.join('[%s]' % s for s in variants)
        for _low, variants in sorted(case_conflicts.items())
    ]
    tmc_by_target, tmc_collisions, orphan_tmc_errors = _scan_tmc_index(
        norm_settings, raw_names, case_map, case_conflicts, has_config)
    base_errors = [*conflict_errors, *orphan_tmc_errors]

    printer = norm_settings.get('printer') if isinstance(norm_settings.get('printer'), dict) else {}
    kinematics = str(printer.get('kinematics') or 'unknown').strip()

    raw_mapping = config_sections if isinstance(config_sections, Mapping) else None
    if kinematics == 'generic_cartesian':
        return _inspect_generic_cartesian(
            norm_settings, raw_mapping, case_map, case_conflicts, has_config, exact_case_known,
            tmc_by_target, tmc_collisions, base_errors, live_status,
        )
    return _inspect_classic(
        kinematics, norm_settings, case_map, case_conflicts, has_config, exact_case_known,
        tmc_by_target, tmc_collisions, base_errors, live_status,
    )


class GenericCartesianMotionBlocked(SystemExit):
    """Raised when an X/Y motion command refuses generic_cartesian before touching state."""


@dataclass(frozen=True)
class GenericMotionTarget:
    group: DriveGroup
    carriage: str
    axis: str
    accel_chip: str
    axis_range: 'tuple[float, float]'
    peer_carriage: 'str | None'
    peer_endstop: 'float | None'
    other_axis_endstop: float
    kin_scale: float


@dataclass(frozen=True)
class GenericMotionPlan:
    layout: KinematicsLayout
    raw_config: dict
    live_status: dict
    expected_xy_spec: 'dict[str, dict]'
    expected_xy_hex: str
    targets: 'tuple[GenericMotionTarget, ...]'


def is_generic_cartesian(settings: 'dict | None') -> bool:
    if not isinstance(settings, dict):
        return False
    printer = settings.get('printer')
    return isinstance(printer, dict) and str(printer.get('kinematics') or '').strip() == 'generic_cartesian'


class ClassicGenericFlagsRefused(SystemExit):
    """CARRIAGE=/CHIP= was passed on classic kinematics before any work started."""


def refuse_classic_generic_flags(settings: 'dict | None', args) -> None:
    """Reject generic_cartesian-only CARRIAGE= and CHIP= flags on classic kinematics."""
    if is_generic_cartesian(settings):
        return
    printer = (settings or {}).get('printer') if isinstance(settings, dict) else None
    kin = str((printer or {}).get('kinematics') or 'classic').strip()
    if getattr(args, 'carriage', None):
        raise ClassicGenericFlagsRefused(
            'drop CARRIAGE=: %s kinematics uses MOTOR=A or MOTOR=B '
            '(CARRIAGE= is for generic_cartesian only)'
            % kin
        )
    if getattr(args, 'chip', None):
        raise ClassicGenericFlagsRefused(
            'drop CHIP=: %s kinematics selects the accelerometer from [resonance_tester] '
            'or config (CHIP= is for generic_cartesian only)'
            % kin
        )


def generic_cartesian_xy_refusal(command: str = 'tune') -> str:
    macro = 'CHOPPER_' + command.upper().replace('-', '_')
    if command in ('tune', 'collect', 'find-speed', 'demo', 'verify'):
        return (
            '%s on generic_cartesian requires explicit CARRIAGE=<name> '
            '(plus CHIP=<sensor> on multi-carriage axes). '
            'Preview groups without moving: CHOPPER_TUNE DRY_RUN=1 or CHOPPER_STATUS.'
            % macro
        )
    return (
        '%s is not supported on generic_cartesian X/Y carriages. '
        'Use CHOPPER_TUNE CARRIAGE=<name> (or preview groups without moving: '
        'CHOPPER_TUNE DRY_RUN=1 or CHOPPER_STATUS).'
        % macro
    )


def refuse_generic_cartesian_xy(settings: 'dict | None', command: str = 'tune') -> None:
    if is_generic_cartesian(settings):
        raise GenericCartesianMotionBlocked(generic_cartesian_xy_refusal(command))


def query_generic_runtime_context(kl) -> 'tuple[dict, dict]':
    """Read raw configfile.config and live guard/IDEX/coordinate state without sending G-code."""
    if not hasattr(kl, 'request'):
        return {}, {}
    try:
        result = kl.request('objects/query', {
            'objects': {
                'configfile': ['config'],
                'dual_carriage': None,
                'chopper_autotune_guard': None,
                'toolhead': [
                    'homed_axes',
                    'position',
                    'max_velocity',
                    'max_accel',
                    'minimum_cruise_ratio',
                ],
                'gcode_move': [
                    'homing_origin',
                    'position',
                    'gcode_position',
                    'speed_factor',
                    'absolute_coordinates',
                ],
                'bed_tilt': None,
                'skew_correction': None,
                'gcode': ['commands'],
            },
        })
    except Exception:
        return {}, {}
    status = result.get('status') if isinstance(result, dict) else None
    if not isinstance(status, dict):
        return {}, {}
    cf = status.get('configfile')
    raw = cf.get('config') if isinstance(cf, dict) else None
    live = {
        key: val for key, val in status.items()
        if key != 'configfile' and isinstance(val, dict)
    }
    return (raw if isinstance(raw, dict) else {}), live


def expected_xy_steppers_spec(layout: KinematicsLayout) -> 'dict[str, dict]':
    """Build the expected live generic_cartesian stepper mapping across all X and Y groups."""
    import json as _json  # local keep-light import

    _ = _json
    spec: 'dict[str, dict]' = {}
    for group in layout.xy_groups:
        if group.kind not in ('single', 'coupled_rail', 'idex_primary', 'idex_dual'):
            raise GenericCartesianMotionBlocked(
                'cannot run generic_cartesian X/Y motion while group %s (%s) is present: %s'
                % (
                    group.group_key,
                    group.kind,
                    '; '.join(group.config_issues) or 'unsupported carriage linkage',
                )
            )
        if len(group.axes) != 1 or group.axes[0] not in ('x', 'y'):
            raise GenericCartesianMotionBlocked(
                'group %s on generic_cartesian does not map cleanly to X or Y' % group.group_key
            )
        ax_idx = 'xyz'.index(group.axes[0])
        for drv in group.drivers:
            if not drv.kin_coeffs:
                raise GenericCartesianMotionBlocked(
                    '[%s] on generic_cartesian has no valid carriages expression'
                    % drv.stepper_section
                )
            carriages = [c_name for c_name, _ in drv.kin_coeffs]
            coeffs = [0.0, 0.0, 0.0]
            coeffs[ax_idx] = sum(float(c_val) for _, c_val in drv.kin_coeffs)
            spec[drv.stepper_section] = {'carriages': carriages, 'coeffs': coeffs}
    if not spec:
        raise GenericCartesianMotionBlocked(
            'no X/Y [stepper ...] groups found in generic_cartesian configuration'
        )
    return spec


def encode_expected_xy_steppers(spec: 'Mapping[str, Any]') -> str:
    import json
    return json.dumps(dict(spec), sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


def encode_tmc_expect_payload(spec: 'Mapping[str, Any]') -> str:
    import json
    return json.dumps(dict(spec), sort_keys=True, separators=(',', ':')).encode('utf-8').hex()


_STEPPER_TRUE_PIN_OPTIONS = ('step_pin', 'dir_pin', 'enable_pin', 'endstop_pin')
_TMC_TRUE_PIN_OPTIONS = (
    'cs_pin',
    'uart_pin',
    'tx_pin',
    'diag_pin',
    'diag0_pin',
    'diag1_pin',
    'spi_software_sclk_pin',
    'spi_software_mosi_pin',
    'spi_software_miso_pin',
)
_TMC_RAW_EXPLICIT_OPTIONS = ('sense_resistor', 'rref', 'spi_speed')


def _norm_binding_str(val: Any) -> 'str | None':
    if val is None or isinstance(val, bool):
        return None
    if isinstance(val, (list, tuple)):
        if not val:
            return None
        parts = []
        for item in val:
            if isinstance(item, (list, tuple)):
                parts.append(':'.join(str(x).strip() for x in item))
            else:
                parts.append(str(item).strip())
        cleaned = ', '.join(p for p in parts if p)
        return cleaned or None
    text = ' '.join(str(val).strip().split())
    return text or None


def _norm_gear_ratio(val: Any) -> 'list[list[float]] | str | None':
    """Normalize [stepper] gear_ratio across live Klipper (((50.0, 10.0),)) and raw config
    text ('50:10, 2:1') into JSON-round-trippable [[50.0, 10.0], ...] lists."""
    if val is None or isinstance(val, bool):
        return None
    if isinstance(val, str):
        raw = val.strip()
        if not raw:
            return None
        raw_pairs = [part.strip() for part in raw.split(',') if part.strip()]
        if not raw_pairs:
            return None
        stages: 'list[list[float]]' = []
        for item in raw_pairs:
            pieces = item.split(':')
            if len(pieces) != 2:
                return 'invalid:' + ' '.join(raw.split())
            a_num = _finite_float(pieces[0])
            b_num = _finite_float(pieces[1])
            if a_num is None or b_num is None or a_num <= 0.0 or b_num <= 0.0:
                return 'invalid:' + ' '.join(raw.split())
            stages.append([round(float(a_num), 6), round(float(b_num), 6)])
        return stages
    if isinstance(val, (list, tuple)):
        if not val:
            return None
        stages = []
        for pair in val:
            if not isinstance(pair, (list, tuple)) or len(pair) != 2:
                return 'invalid:' + repr(val)
            a_num = _finite_float(pair[0])
            b_num = _finite_float(pair[1])
            if a_num is None or b_num is None or a_num <= 0.0 or b_num <= 0.0:
                return 'invalid:' + repr(val)
            stages.append([round(float(a_num), 6), round(float(b_num), 6)])
        return stages
    return 'invalid:' + repr(val)


def _iter_alias_pairs(raw_val: Any) -> 'list[tuple[str, str]]':
    pairs: 'list[tuple[str, str]]' = []
    if raw_val is None or isinstance(raw_val, bool):
        return pairs
    if isinstance(raw_val, (list, tuple)):
        for item in raw_val:
            if isinstance(item, (list, tuple)) and len(item) == 2:
                a_name = str(item[0]).strip()
                p_name = str(item[1]).strip()
                if a_name and p_name:
                    pairs.append((a_name, p_name))
            elif isinstance(item, str) and '=' in item:
                a_name, p_name = item.split('=', 1)
                if a_name.strip() and p_name.strip():
                    pairs.append((a_name.strip(), p_name.strip()))
        return pairs
    for chunk in re.split(r'[,\r\n]+', str(raw_val)):
        entry = chunk.strip()
        if not entry or '=' not in entry:
            continue
        a_name, p_name = entry.split('=', 1)
        a_name, p_name = a_name.strip(), p_name.strip()
        if a_name and p_name:
            pairs.append((a_name, p_name))
    return pairs


def _extract_board_pin_aliases(
        settings: 'Mapping[str, Any]',
        raw_config: 'Sequence[str] | Mapping[str, Any]' = ()) -> 'dict[str, dict[str, str]]':
    """Extract per-MCU [board_pins ...] alias tables from loaded settings and/or raw config."""
    by_mcu: 'dict[str, dict[str, str]]' = {}
    sources: 'list[Mapping[str, Any]]' = []
    if isinstance(settings, Mapping) and settings:
        sources.append(settings)
    if isinstance(raw_config, Mapping) and raw_config:
        sources.append(raw_config)
    for src in sources:
        for sec_name in (k for k in src if isinstance(k, str)):
            sec_low = ' '.join(sec_name.strip().lower().split())
            if sec_low != 'board_pins' and not sec_low.startswith('board_pins '):
                continue
            sec_cfg = src.get(sec_name)
            if not isinstance(sec_cfg, Mapping):
                continue
            raw_mcu = next(
                (v for k, v in sec_cfg.items() if isinstance(k, str) and k.strip().lower() == 'mcu'),
                None,
            )
            if isinstance(raw_mcu, (list, tuple)):
                mcus = [str(m).strip() for m in raw_mcu if str(m).strip()]
            elif isinstance(raw_mcu, str) and raw_mcu.strip():
                mcus = [m.strip() for m in re.split(r'[,\r\n]+', raw_mcu) if m.strip()]
            else:
                mcus = ['mcu']
            if not mcus:
                mcus = ['mcu']
            alias_keys = [
                k for k in sec_cfg
                if isinstance(k, str)
                and (k.strip().lower() == 'aliases' or k.strip().lower().startswith('aliases_'))
            ]
            for opt_key in alias_keys:
                for alias_name, target_pin in _iter_alias_pairs(sec_cfg.get(opt_key)):
                    if target_pin.startswith('<') and target_pin.endswith('>'):
                        continue
                    for mcu_name in mcus:
                        by_mcu.setdefault(mcu_name, {})[alias_name] = target_pin
    return by_mcu


def _strip_pin_modifiers(text: str) -> 'tuple[bool, str, str]':
    invert = False
    pullup = ''
    rest = text.strip()
    while rest[:1] in ('!', '^', '~'):
        mod = rest[0]
        rest = rest[1:].strip()
        if mod == '!':
            invert = not invert
        elif mod in ('^', '~'):
            pullup = mod
    return invert, pullup, rest


def _resolve_pin_binding(
        val: Any,
        board_aliases: 'Mapping[str, Mapping[str, str]] | None' = None) -> 'str | None':
    """Normalize a Klipper pin descriptor and expand any [board_pins] alias on its MCU."""
    if val is None or isinstance(val, bool):
        return None
    raw = ' '.join(str(val).strip().split())
    if not raw:
        return None
    inv1, pull1, rest = _strip_pin_modifiers(raw)
    if ':' in rest:
        chip_raw, pin_raw = rest.split(':', 1)
        chip_name = chip_raw.strip() or 'mcu'
        inv2, pull2, pin_name = _strip_pin_modifiers(pin_raw)
    else:
        chip_name = 'mcu'
        inv2, pull2, pin_name = False, '', rest.strip()
    invert = inv1 ^ inv2
    pullup = pull2 or pull1
    if board_aliases and pin_name:
        mcu_map = board_aliases.get(chip_name)
        if mcu_map is None:
            mcu_map = next(
                (tbl for k, tbl in board_aliases.items() if k.lower() == chip_name.lower()),
                None,
            )
        if mcu_map:
            seen: 'set[str]' = set()
            while pin_name in mcu_map and pin_name not in seen and len(seen) < 4:
                seen.add(pin_name)
                inv_a, pull_a, target_pin = _strip_pin_modifiers(mcu_map[pin_name])
                if not target_pin:
                    break
                invert = invert ^ inv_a
                if not pullup and pull_a:
                    pullup = pull_a
                pin_name = target_pin
    prefix = pullup + ('!' if invert else '')
    if chip_name == 'mcu':
        return '%s%s' % (prefix, pin_name)
    return '%s%s:%s' % (prefix, chip_name, pin_name)


def _norm_binding_int(val: Any, *, default: 'int | None' = None) -> 'int | None':
    if val is None or isinstance(val, bool):
        return None
    try:
        parsed = int(float(str(val).strip()))
    except (TypeError, ValueError):
        return None
    if default is not None and parsed == default:
        return None
    return parsed


def _lookup_ci_section(mapping: 'Mapping[str, Any]', section: str) -> dict:
    if not isinstance(mapping, Mapping) or not section:
        return {}
    if section in mapping and isinstance(mapping[section], Mapping):
        return dict(mapping[section])
    low = section.lower()
    if low in mapping and isinstance(mapping[low], Mapping):
        return dict(mapping[low])
    for key, val in mapping.items():
        if isinstance(key, str) and key.lower() == low and isinstance(val, Mapping):
            return dict(val)
    return {}


def _extract_single_driver_hardware(
        settings: 'Mapping[str, Any]',
        stepper_section: str,
        tmc_section: 'str | None',
        *,
        board_aliases: 'Mapping[str, Mapping[str, str]] | None' = None) -> dict:
    st_cfg = _lookup_ci_section(settings, stepper_section)
    st_out: 'dict[str, Any]' = {}
    for opt in _STEPPER_TRUE_PIN_OPTIONS:
        norm = _resolve_pin_binding(st_cfg.get(opt), board_aliases)
        if norm is not None:
            st_out[opt] = norm
    carriages_norm = _norm_binding_str(st_cfg.get('carriages'))
    if carriages_norm is not None:
        st_out['carriages'] = carriages_norm
    gr_norm = _norm_gear_ratio(st_cfg.get('gear_ratio'))
    if gr_norm is not None:
        st_out['gear_ratio'] = gr_norm
    rot = _finite_float(st_cfg.get('rotation_distance'))
    if rot is not None:
        st_out['rotation_distance'] = round(float(rot), 6)
    fspr = _norm_binding_int(st_cfg.get('full_steps_per_rotation'), default=200)
    if fspr is not None:
        st_out['full_steps_per_rotation'] = fspr

    tmc_out: 'dict[str, Any]' = {}
    if tmc_section:
        tmc_cfg = _lookup_ci_section(settings, tmc_section)
        for opt in _TMC_TRUE_PIN_OPTIONS:
            norm = _resolve_pin_binding(tmc_cfg.get(opt), board_aliases)
            if norm is not None:
                tmc_out[opt] = norm
        spi_bus_norm = _norm_binding_str(tmc_cfg.get('spi_bus'))
        if spi_bus_norm is not None:
            tmc_out['spi_bus'] = spi_bus_norm
        uaddr = _norm_binding_int(tmc_cfg.get('uart_address'), default=0)
        if uaddr is not None:
            tmc_out['uart_address'] = uaddr
        for opt in ('mux_address', 'chain_position', 'chain_length'):
            ival = _norm_binding_int(tmc_cfg.get(opt), default=0 if opt.startswith('chain_') else None)
            if ival is not None:
                tmc_out[opt] = ival
    return {'stepper': st_out, 'tmc': tmc_out}


def extract_group_hardware_binding(
        settings: 'Mapping[str, Any]',
        group: DriveGroup,
        raw_config: 'Sequence[str] | Mapping[str, Any]' = (),
        *,
        board_aliases: 'Mapping[str, Mapping[str, str]] | None' = None) -> dict:
    """Normalized physical pin (with [board_pins] aliases expanded), bus/select address,
    gear_ratio, and carriage endstop fingerprint for every carriage and driver in `group`."""
    if board_aliases is None:
        board_aliases = _extract_board_pin_aliases(settings, raw_config)
    carriages_out: 'dict[str, dict[str, Any]]' = {}
    for cname in group.carriages:
        for prefix in ('carriage ', 'dual_carriage ', 'extra_carriage '):
            sec_name = prefix + cname
            cfg = _lookup_ci_section(settings, sec_name)
            if cfg:
                c_entry: 'dict[str, Any]' = {'kind': prefix.strip()}
                axis_norm = _norm_binding_str(cfg.get('axis'))
                if axis_norm is None and prefix == 'carriage ' and cname in VALID_AXES:
                    axis_norm = cname
                if axis_norm is not None:
                    c_entry['axis'] = axis_norm
                prim_norm = _norm_binding_str(cfg.get('primary_carriage'))
                if prim_norm is not None:
                    c_entry['primary_carriage'] = prim_norm
                end_norm = _resolve_pin_binding(cfg.get('endstop_pin'), board_aliases)
                if end_norm is not None:
                    c_entry['endstop_pin'] = end_norm
                carriages_out[cname] = c_entry
                break
    drivers_out: 'dict[str, dict[str, Any]]' = {}
    for drv in group.drivers:
        drivers_out[drv.stepper_key] = _extract_single_driver_hardware(
            settings, drv.stepper_section, drv.tmc_section, board_aliases=board_aliases
        )
    return {'carriages': carriages_out, 'drivers': drivers_out}


def raw_group_explicit_options(
        raw_config: 'Sequence[str] | Mapping[str, Any]',
        group: DriveGroup) -> dict:
    """Explicitly configured electrical/SPI options (`sense_resistor`, `rref`, `spi_speed`)
    from raw INI config sections (`configfile.config` or `raw_config_of_files`)."""
    if not isinstance(raw_config, Mapping) or not raw_config:
        return {}
    out: 'dict[str, dict[str, Any]]' = {}
    for drv in group.drivers:
        if not drv.tmc_section:
            continue
        tmc_cfg = _lookup_ci_section(raw_config, drv.tmc_section)
        entry: 'dict[str, Any]' = {}
        for opt in _TMC_RAW_EXPLICIT_OPTIONS:
            raw_val = tmc_cfg.get(opt)
            if raw_val is None:
                raw_val = next(
                    (v for k, v in tmc_cfg.items() if isinstance(k, str) and k.lower() == opt),
                    None,
                )
            num = _finite_float(raw_val)
            if num is not None:
                entry[opt] = round(float(num), 6)
            else:
                norm = _norm_binding_str(raw_val)
                if norm is not None:
                    entry[opt] = norm
        out[drv.stepper_key] = entry
    return out


def config_bindings_snapshot(
        settings: 'Mapping[str, Any]',
        raw_config: 'Sequence[str] | Mapping[str, Any]' = ()) -> dict:
    """Full kinematic and physical pin/bus snapshot of a generic_cartesian config for
    journal verification in CHOPPER_RESTORE BACKUP=1 / ALL=1 / CURRENT=1."""
    if not is_generic_cartesian(dict(settings)):
        return {}
    board_aliases = _extract_board_pin_aliases(settings, raw_config)
    layout = inspect_kinematics(dict(settings), raw_config)
    xy_out = {}
    for grp in layout.xy_groups:
        xy_out[grp.group_key] = {
            'kind': grp.kind,
            'axes': list(grp.axes),
            'carriages': list(grp.carriages),
            'steppers': [d.stepper_key for d in grp.drivers],
            'tmc_sections': [(d.tmc_section or '').lower() for d in grp.drivers],
            'hardware': extract_group_hardware_binding(
                settings, grp, raw_config, board_aliases=board_aliases
            ),
            'raw_hardware': raw_group_explicit_options(raw_config, grp),
        }
    z_out = {}
    for grp in layout.z_groups:
        z_out[grp.group_key] = {
            'carriages': list(grp.carriages),
            'steppers': [d.stepper_key for d in grp.drivers],
            'tmc_sections': [(d.tmc_section or '').lower() for d in grp.drivers],
            'hardware': extract_group_hardware_binding(
                settings, grp, raw_config, board_aliases=board_aliases
            ),
            'raw_hardware': raw_group_explicit_options(raw_config, grp),
        }
    ext_out = None
    if layout.extruder is not None:
        ext = layout.extruder
        ext_out = {
            'tmc_section': (ext.tmc_section or '').lower(),
            'hardware': _extract_single_driver_hardware(
                settings, ext.stepper_section, ext.tmc_section, board_aliases=board_aliases
            ),
        }
    return {'xy_groups': xy_out, 'z_groups': z_out, 'extruder': ext_out}


def generic_manifest_topology_mismatch(
        manifest: dict,
        settings: dict,
        raw_config: 'Sequence[str] | Mapping[str, Any]' = (),
        *,
        live_guard: 'dict | None' = None,
        require_live_guard: bool = False
) -> 'tuple[str | None, KinematicsLayout | None, DriveGroup | None]':
    """Verify the full DriveGroup topology and physical pin/bus fingerprint of a
    generic_cartesian dataset against a config view and optional live guard state."""
    carriage = str(manifest.get('carriage') or '<name>')
    group_key = manifest.get('group_key')
    retry = 'repeat CHOPPER_TUNE CARRIAGE=%s' % carriage
    if not is_generic_cartesian(settings):
        kin = str(((settings or {}).get('printer') or {}).get('kinematics') or 'classic')
        return (
            'cannot use generic_cartesian dataset for %s on %s kinematics'
            % (group_key or carriage, kin),
            None,
            None,
        )
    rec_steppers = manifest.get('steppers')
    rec_tmc_secs = manifest.get('tmc_sections')
    rec_tmc_cmds = manifest.get('tmc_steppers')
    rec_carriages = manifest.get('carriages')
    rec_peers = manifest.get('peer_carriages')
    rec_kind = manifest.get('group_kind')
    rec_axis = manifest.get('axis')
    rec_driver = manifest.get('driver')
    rec_coeffs = manifest.get('kin_coeffs')
    rec_hw = manifest.get('hardware_binding')
    rec_raw_hw = manifest.get('raw_hardware_binding')
    if (not isinstance(group_key, str) or not group_key
            or not isinstance(manifest.get('carriage'), str) or not manifest['carriage']
            or manifest.get('motion') != 'generic_carriage'
            or rec_axis not in ('x', 'y')
            or rec_kind not in ('single', 'coupled_rail', 'idex_primary', 'idex_dual')
            or not isinstance(rec_driver, str) or rec_driver not in tmc.DRIVERS
            or not isinstance(rec_steppers, list) or not rec_steppers
            or not isinstance(rec_tmc_secs, list) or len(rec_tmc_secs) != len(rec_steppers)
            or not isinstance(rec_tmc_cmds, list) or len(rec_tmc_cmds) != len(rec_steppers)
            or not isinstance(rec_carriages, list) or not rec_carriages
            or not isinstance(rec_peers, list)
            or not isinstance(rec_coeffs, dict)
            or not is_complete_generic_hardware_binding(manifest)):
        return (
            'incomplete generic_cartesian topology fingerprint in dataset for %s; %s'
            % (group_key or carriage, retry),
            None,
            None,
        )
    for st_item, sec_item in zip(rec_steppers, rec_tmc_secs):
        if (not isinstance(st_item, str) or not isinstance(sec_item, str)
                or ' '.join(sec_item.strip().lower().split())
                != ('tmc%s %s' % (rec_driver.lower(), ' '.join(st_item.strip().lower().split())))):
            return (
                'mismatched TMC section %r for stepper %r in dataset for %s; %s'
                % (sec_item, st_item, group_key, retry),
                None,
                None,
            )

    has_raw = bool(_raw_section_names(raw_config))
    layout = inspect_kinematics(settings, raw_config)
    if has_raw and not layout.exact_case_known:
        return (
            'cannot confirm exact section-name case for %s; %s' % (group_key, retry),
            layout,
            None,
        )
    if layout.config_errors:
        return (
            'generic_cartesian configuration errors prevent using %s (%s); %s'
            % (group_key, '; '.join(layout.config_errors), retry),
            layout,
            None,
        )
    grp = next((g for g in layout.xy_groups if g.group_key == group_key), None)
    if grp is None:
        return (
            'carriage group %s is missing from X/Y generic_cartesian config; %s'
            % (group_key, retry),
            layout,
            None,
        )
    if grp.config_issues:
        return (
            'carriage group %s has configuration issues (%s); %s'
            % (group_key, '; '.join(grp.config_issues), retry),
            layout,
            grp,
        )
    if (grp.root_carriage != manifest['carriage']
            or list(grp.carriages) != rec_carriages
            or list(grp.peer_carriages) != rec_peers
            or grp.kind != rec_kind
            or list(grp.axes) != [rec_axis]):
        return (
            'carriage topology changed for %s (carriages/peers/axis mismatch); %s'
            % (group_key, retry),
            layout,
            grp,
        )

    cur_steppers = [d.stepper_section for d in grp.drivers]
    cur_tmc_secs = [d.tmc_section or '' for d in grp.drivers]
    cur_tmc_cmds = [d.tmc_command_stepper or '' for d in grp.drivers]
    if has_raw:
        steppers_ok = cur_steppers == rec_steppers
        tmc_secs_ok = cur_tmc_secs == rec_tmc_secs
        tmc_cmds_ok = cur_tmc_cmds == rec_tmc_cmds
    else:
        steppers_ok = [s.lower() for s in cur_steppers] == [str(s).lower() for s in rec_steppers]
        tmc_secs_ok = [s.lower() for s in cur_tmc_secs] == [str(s).lower() for s in rec_tmc_secs]
        tmc_cmds_ok = [s.lower() for s in cur_tmc_cmds] == [str(s).lower() for s in rec_tmc_cmds]
    if not steppers_ok:
        return (
            'stepper binding changed for %s (dataset measured %s, config now has %s); %s'
            % (group_key, ', '.join(map(str, rec_steppers)), ', '.join(cur_steppers), retry),
            layout,
            grp,
        )
    if (not tmc_secs_ok or not tmc_cmds_ok
            or any(not d.supported_driver or d.driver_model != rec_driver for d in grp.drivers)):
        return (
            'TMC driver sections changed for %s; %s' % (group_key, retry),
            layout,
            grp,
        )
    if (isinstance(rec_hw, dict)
            and extract_group_hardware_binding(settings, grp, raw_config) != rec_hw):
        return (
            'physical pin or driver bus binding changed for %s; %s'
            % (group_key, retry),
            layout,
            grp,
        )
    if (isinstance(rec_raw_hw, dict)
            and isinstance(raw_config, Mapping) and raw_config
            and raw_group_explicit_options(raw_config, grp) != rec_raw_hw):
        return (
            'TMC driver electrical/SPI options changed for %s; %s'
            % (group_key, retry),
            layout,
            grp,
        )

    rec_coeffs_low = {str(k).lower(): v for k, v in rec_coeffs.items()}
    for drv in grp.drivers:
        want_terms = (
            rec_coeffs.get(drv.stepper_section)
            if has_raw else rec_coeffs_low.get(drv.stepper_key)
        )
        if not isinstance(want_terms, list) or len(want_terms) != len(drv.kin_coeffs):
            return (
                'kinematic coefficients changed on [%s] for %s; %s'
                % (drv.stepper_section, group_key, retry),
                layout,
                grp,
            )
        for (cur_c, cur_v), pair in zip(drv.kin_coeffs, want_terms):
            if (not isinstance(pair, (list, tuple)) or len(pair) != 2
                    or (cur_c != pair[0] if has_raw else cur_c.lower() != str(pair[0]).lower())
                    or _finite_float(pair[1]) is None
                    or abs(float(cur_v) - float(pair[1])) > 1e-9):
                return (
                    'kinematic coefficients changed on [%s] for %s; %s'
                    % (drv.stepper_section, group_key, retry),
                    layout,
                    grp,
                )

    own_step_low = {str(s).lower() for s in rec_steppers}
    own_tmc_low = {str(s).lower() for s in rec_tmc_secs}
    for other in (*layout.xy_groups, *layout.z_groups):
        if other.group_key == group_key:
            continue
        for odrv in other.drivers:
            if (odrv.stepper_key in own_step_low
                    or (odrv.tmc_section and odrv.tmc_section.lower() in own_tmc_low)):
                return (
                    'stepper [%s] from %s is also attached to %s; %s'
                    % (odrv.stepper_section, group_key, other.group_key, retry),
                    layout,
                    grp,
                )

    if require_live_guard or live_guard is not None:
        if (not isinstance(live_guard, dict)
                or live_guard.get('version') != 1
                or not live_guard.get('generic_cartesian')):
            return (
                'chopper_autotune_guard is not loaded in Klipper on generic_cartesian; '
                'run ~/chopper-autotune/install.sh and restart the klipper service',
                layout,
                grp,
            )
        if not live_guard.get('commands_intact') or live_guard.get('hijacked_commands'):
            return (
                'CHOPPER_GUARD commands are overridden or missing on generic_cartesian (%s)'
                % ', '.join(live_guard.get('hijacked_commands') or ('check macro conflicts',)),
                layout,
                grp,
            )
        if live_guard.get('tmc_intact') is False:
            return (
                'refusing generic_cartesian driver operation because TMC/stepper command is '
                'overridden: %s'
                % (live_guard.get('tmc_reason') or 'SET_TMC_FIELD/DUMP_TMC/SET_STEPPER_ENABLE overridden'),
                layout,
                grp,
            )
        if live_guard.get('modal_intact') is False:
            return (
                'refusing generic_cartesian operation because a modal/limit command is '
                'overridden: %s'
                % (live_guard.get('modal_reason') or 'modal/limit command overridden'),
                layout,
                grp,
            )
        if live_guard.get('dc_intact') is False:
            return (
                'refusing generic_cartesian operation because SET_DUAL_CARRIAGE is overridden: %s'
                % (live_guard.get('dc_reason') or 'SET_DUAL_CARRIAGE overridden'),
                layout,
                grp,
            )
        if live_guard.get('non_finite'):
            return (
                'non-finite runtime kinematics values reported on generic_cartesian: %s'
                % ', '.join(str(x) for x in live_guard['non_finite']),
                layout,
                grp,
            )
        try:
            exp_spec = expected_xy_steppers_spec(layout)
        except GenericCartesianMotionBlocked as exc:
            return str(exc), layout, grp
        live_kin = live_guard.get('kin_steppers')
        if not isinstance(live_kin, dict):
            return 'chopper_autotune_guard did not report live kin_steppers', layout, grp
        for st_name, exp in sorted(exp_spec.items()):
            live_entry = live_kin.get(st_name)
            if not isinstance(live_entry, dict):
                return (
                    "expected stepper '%s' is missing from live generic_cartesian kinematics"
                    % st_name,
                    layout,
                    grp,
                )
            if live_entry.get('carriages') != exp['carriages']:
                return (
                    "live stepper '%s' controls carriages %r != config %r on generic_cartesian "
                    '(SET_STEPPER_CARRIAGES modified runtime kinematics; restart Klipper)'
                    % (st_name, live_entry.get('carriages'), exp['carriages']),
                    layout,
                    grp,
                )
            live_coeffs = live_entry.get('coeffs')
            if (not isinstance(live_coeffs, list) or len(live_coeffs) != 3
                    or not all(
                        _finite_float(a) is not None and abs(float(a) - float(b)) <= 1e-9
                        for a, b in zip(live_coeffs, exp['coeffs'])
                    )):
                return (
                    "live stepper '%s' has coefficients %r != config %r on generic_cartesian "
                    '(SET_STEPPER_CARRIAGES modified runtime kinematics; restart Klipper)'
                    % (st_name, live_coeffs, exp['coeffs']),
                    layout,
                    grp,
                )
        for st_name, live_entry in sorted(live_kin.items()):
            if st_name in exp_spec or not isinstance(live_entry, dict):
                continue
            coeffs = live_entry.get('coeffs') or ()
            for ax_idx, ax_name in ((0, 'X'), (1, 'Y')):
                if ax_idx < len(coeffs):
                    c_val = _finite_float(coeffs[ax_idx])
                    if c_val is None or abs(c_val) > 1e-9:
                        return (
                            "unexpected stepper '%s' has non-zero %s coefficient %r on "
                            'generic_cartesian (SET_STEPPER_CARRIAGES coupled it into X/Y)'
                            % (st_name, ax_name, coeffs[ax_idx]),
                            layout,
                            grp,
                        )
    return None, layout, grp


def _rail_positive_dir(settings: dict, bounds: TravelBounds) -> bool:
    rail_low = (bounds.rail_section or '').lower()
    sec = settings.get(rail_low) if isinstance(settings.get(rail_low), dict) else {}
    explicit = sec.get('homing_positive_dir')
    if isinstance(explicit, bool):
        return explicit
    pmin = float(bounds.position_min or 0.0)
    pmax = float(bounds.position_max or 0.0)
    pend = float(bounds.position_endstop if bounds.position_endstop is not None else pmin)
    span = pmax - pmin
    return not (span and (pend - pmin) <= span / 2.0)


def _compute_safe_group_range(
        settings: dict,
        layout: KinematicsLayout,
        group: DriveGroup) -> 'tuple[tuple[float, float], str | None, float | None]':
    if (not group.travel.complete
            or group.travel.position_min is None
            or group.travel.position_max is None
            or group.travel.position_endstop is None):
        raise GenericCartesianMotionBlocked(
            'CARRIAGE=%s on generic_cartesian has incomplete travel bounds: %s'
            % (
                group.root_carriage or group.group_key,
                '; '.join(group.travel.issues) or 'missing position_min/max/endstop',
            )
        )
    lo = float(group.travel.position_min)
    hi = float(group.travel.position_max)
    if not group.peer_carriages:
        return (lo, hi), None, None
    if len(group.peer_carriages) != 1:
        raise GenericCartesianMotionBlocked(
            'CARRIAGE=%s shares axis %s with multiple peers (%s) on generic_cartesian; '
            'only paired 2-carriage IDEX axes have confirmed clearance'
            % (group.root_carriage, group.axes[0].upper(), ', '.join(group.peer_carriages))
        )
    peer_name = group.peer_carriages[0]
    peer_group = next(
        (g for g in layout.xy_groups if g.root_carriage == peer_name and g.axes == group.axes),
        None,
    )
    if (peer_group is None
            or not peer_group.travel.complete
            or peer_group.travel.position_endstop is None):
        raise GenericCartesianMotionBlocked(
            'peer carriage %s on axis %s has incomplete bounds on generic_cartesian'
            % (peer_name, group.axes[0].upper())
        )
    explicit_safe = [
        v for v in (group.travel.safe_distance, peer_group.travel.safe_distance)
        if v is not None
    ]
    if any((not math.isfinite(v)) or v <= 0.0 for v in explicit_safe):
        raise GenericCartesianMotionBlocked(
            'CARRIAGE=%s on multi-carriage axis %s requires positive safe_distance > 0 '
            'on generic_cartesian'
            % (group.root_carriage, group.axes[0].upper())
        )
    candidates = [
        v for v in (
            group.travel.safe_distance,
            group.travel.derived_safe_distance,
            peer_group.travel.safe_distance,
            peer_group.travel.derived_safe_distance,
        )
        if v is not None and math.isfinite(v)
    ]
    safe_dist = max(candidates) if candidates else None
    if safe_dist is None or not (safe_dist > 0.0):
        raise GenericCartesianMotionBlocked(
            'CARRIAGE=%s on multi-carriage axis %s requires positive safe_distance > 0 '
            'on generic_cartesian'
            % (group.root_carriage, group.axes[0].upper())
        )
    own_pos_dir = _rail_positive_dir(settings, group.travel)
    peer_pos_dir = _rail_positive_dir(settings, peer_group.travel)
    own_end = float(group.travel.position_endstop)
    peer_end = float(peer_group.travel.position_endstop)
    if own_pos_dir != peer_pos_dir:
        order = 1 if own_pos_dir else -1
    else:
        order = 1 if own_end > peer_end else -1
    if order < 0:
        hi = min(hi, peer_end - safe_dist)
    else:
        lo = max(lo, peer_end + safe_dist)
    if not (hi > lo):
        raise GenericCartesianMotionBlocked(
            'empty post-homing safe IDEX range [%g, %g] for CARRIAGE=%s on axis %s '
            '(endstops %g vs %g, safe_distance %g) on generic_cartesian'
            % (lo, hi, group.root_carriage, group.axes[0].upper(), own_end, peer_end, safe_dist)
        )
    return (lo, hi), peer_name, peer_end


def verify_guard_pre_motion(settings: dict, layout: KinematicsLayout,
                            live_status: dict,
                            expected_spec: 'Mapping[str, Any]') -> None:
    """Verify chopper_autotune_guard, intact G28, live kin_coeffs, IDEX safety, and
    absence of coordinate transforms before any G-code or state invalidation."""
    guard = live_status.get('chopper_autotune_guard')
    if not isinstance(guard, dict) or guard.get('version') != 1 or not guard.get('generic_cartesian'):
        raise GenericCartesianMotionBlocked(
            'chopper_autotune_guard is not loaded in Klipper on generic_cartesian; '
            'run ~/chopper-autotune/install.sh and restart the klipper service'
        )
    if not guard.get('commands_intact') or guard.get('hijacked_commands'):
        raise GenericCartesianMotionBlocked(
            'CHOPPER_GUARD commands are overridden or missing on generic_cartesian (%s)'
            % ', '.join(guard.get('hijacked_commands') or ('check macro conflicts',))
        )
    gcode_info = live_status.get('gcode')
    if isinstance(gcode_info, dict) and isinstance(gcode_info.get('commands'), dict):
        known_cmds = set(gcode_info['commands'])
        missing_cmds = [cmd for cmd in GUARD_COMMANDS if cmd not in known_cmds]
        if missing_cmds:
            raise GenericCartesianMotionBlocked(
                'required guard commands missing in Klipper on generic_cartesian: %s'
                % ', '.join(missing_cmds)
            )
    if not guard.get('g28_intact'):
        raise GenericCartesianMotionBlocked(
            'refusing generic_cartesian motion because G28 is not Klipper native homing: %s'
            % (guard.get('g28_reason') or 'G28 overridden')
        )
    if guard.get('dc_intact') is False:
        raise GenericCartesianMotionBlocked(
            'refusing generic_cartesian motion because SET_DUAL_CARRIAGE is overridden: %s'
            % (guard.get('dc_reason') or 'SET_DUAL_CARRIAGE overridden')
        )
    if guard.get('tmc_intact') is False:
        raise GenericCartesianMotionBlocked(
            'refusing generic_cartesian motion because TMC/stepper command is overridden: %s'
            % (guard.get('tmc_reason') or 'SET_TMC_FIELD/DUMP_TMC/SET_STEPPER_ENABLE overridden')
        )
    if guard.get('modal_intact') is False:
        raise GenericCartesianMotionBlocked(
            'refusing generic_cartesian motion because a modal/limit/motion command is '
            'overridden: %s'
            % (guard.get('modal_reason') or 'modal/limit command overridden')
        )
    th_live = live_status.get('toolhead')
    p_cfg = settings.get('printer') if isinstance(settings.get('printer'), dict) else {}
    if isinstance(th_live, dict):
        cfg_max_v = _finite_float(p_cfg.get('max_velocity'))
        cfg_max_a = _finite_float(p_cfg.get('max_accel'))
        if 'max_velocity' in th_live:
            live_max_v = _finite_float(th_live.get('max_velocity'))
            if live_max_v is None or not (live_max_v > 0.0) or (
                cfg_max_v is not None and live_max_v > cfg_max_v * (1.0 + 1e-6)
            ):
                raise GenericCartesianMotionBlocked(
                    'live toolhead max_velocity %r exceeds configured [printer] max_velocity %r '
                    '(reset SET_VELOCITY_LIMIT before generic_cartesian motion)'
                    % (th_live.get('max_velocity'), cfg_max_v)
                )
        if 'max_accel' in th_live:
            live_max_a = _finite_float(th_live.get('max_accel'))
            if live_max_a is None or not (live_max_a > 0.0) or (
                cfg_max_a is not None and live_max_a > cfg_max_a * (1.0 + 1e-6)
            ):
                raise GenericCartesianMotionBlocked(
                    'live toolhead max_accel %r exceeds configured [printer] max_accel %r '
                    '(reset SET_VELOCITY_LIMIT ACCEL before generic_cartesian motion)'
                    % (th_live.get('max_accel'), cfg_max_a)
                )
    if guard.get('active_transforms'):
        raise GenericCartesianMotionBlocked(
            'clear active coordinate transform (%s) before generic_cartesian motion'
            % ', '.join(str(t) for t in guard['active_transforms'])
        )
    if guard.get('non_finite'):
        raise GenericCartesianMotionBlocked(
            'non-finite runtime kinematics values reported on generic_cartesian: %s'
            % ', '.join(str(x) for x in guard['non_finite'])
        )

    live_kin = guard.get('kin_steppers')
    if not isinstance(live_kin, dict):
        raise GenericCartesianMotionBlocked(
            'chopper_autotune_guard did not report live kin_steppers on generic_cartesian'
        )
    for st_name in sorted(expected_spec):
        exp = expected_spec[st_name]
        live_entry = live_kin.get(st_name)
        if not isinstance(live_entry, dict):
            raise GenericCartesianMotionBlocked(
                "expected stepper '%s' is missing from live generic_cartesian kinematics"
                % st_name
            )
        live_carriages = live_entry.get('carriages')
        live_coeffs = live_entry.get('coeffs')
        if live_carriages != exp['carriages']:
            raise GenericCartesianMotionBlocked(
                "live stepper '%s' controls carriages %r != config %r on generic_cartesian "
                '(SET_STEPPER_CARRIAGES modified runtime kinematics; restart Klipper)'
                % (st_name, live_carriages, exp['carriages'])
            )
        if (not isinstance(live_coeffs, list)
                or len(live_coeffs) != 3
                or not all(
                    _finite_float(a) is not None and abs(float(a) - float(b)) <= 1e-9
                    for a, b in zip(live_coeffs, exp['coeffs'])
                )):
            raise GenericCartesianMotionBlocked(
                "live stepper '%s' has coefficients %r != config %r on generic_cartesian "
                '(SET_STEPPER_CARRIAGES modified runtime kinematics; restart Klipper)'
                % (st_name, live_coeffs, exp['coeffs'])
            )
    for st_name, live_entry in sorted(live_kin.items()):
        if st_name in expected_spec or not isinstance(live_entry, dict):
            continue
        coeffs = live_entry.get('coeffs') or ()
        for ax_idx, ax_name in ((0, 'X'), (1, 'Y')):
            if ax_idx < len(coeffs):
                c_val = _finite_float(coeffs[ax_idx])
                if c_val is None or abs(c_val) > 1e-9:
                    raise GenericCartesianMotionBlocked(
                        "unexpected stepper '%s' has non-zero %s coefficient %r on "
                        'generic_cartesian (SET_STEPPER_CARRIAGES coupled it into X/Y)'
                        % (st_name, ax_name, coeffs[ax_idx])
                    )

    dc_live = guard.get('dual_carriage')
    if isinstance(dc_live, dict) and dc_live:
        by_ax: 'dict[int, list[tuple[str, dict]]]' = {}
        for short_name, info in dc_live.items():
            if not isinstance(info, dict):
                continue
            ax = info.get('axis')
            if ax in (0, 1):
                by_ax.setdefault(int(ax), []).append((short_name, info))
                if info.get('mode') in ('COPY', 'MIRROR'):
                    raise GenericCartesianMotionBlocked(
                        "dual_carriage '%s' is in %s mode on generic_cartesian; "
                        'switch out of COPY/MIRROR before running Chopper'
                        % (short_name, info.get('mode'))
                    )
        for ax_idx, entries in sorted(by_ax.items()):
            if len(entries) > 1:
                for short_name, info in entries:
                    sdist = _finite_float(info.get('safe_dist'))
                    if not info.get('has_peer') or sdist is None or not (sdist > 0.0):
                        raise GenericCartesianMotionBlocked(
                            "carriage '%s' on multi-carriage axis %s lacks confirmed peer link "
                            'or positive safe_distance > 0 on generic_cartesian'
                            % (short_name, 'XY'[ax_idx])
                        )

    tilt_cfg = settings.get('bed_tilt') if isinstance(settings.get('bed_tilt'), dict) else {}
    if any(abs(float(tilt_cfg.get(opt) or 0.0)) > 1e-12 for opt in ('x_adjust', 'y_adjust', 'z_adjust')):
        raise GenericCartesianMotionBlocked(
            '[bed_tilt] couples Z into X/Y moves and is not supported on generic_cartesian'
        )

    gm = live_status.get('gcode_move')
    if isinstance(gm, dict):
        sf = _finite_float(gm.get('speed_factor'))
        if sf is None or abs(sf - 1.0) > 1e-6:
            pct = (sf * 100.0) if sf is not None else 0.0
            raise GenericCartesianMotionBlocked(
                'reset speed factor to 100%% (M220 S100) before generic_cartesian motion '
                '(now %.4g%%; Chopper does not overwrite your M220)'
                % pct
            )
        origin = gm.get('homing_origin')
        pos = gm.get('position')
        gpos = gm.get('gcode_position')
        if (isinstance(origin, (list, tuple)) and len(origin) >= 2
                and any(abs(float(v or 0.0)) > 1e-6 for v in origin[:2])):
            raise GenericCartesianMotionBlocked(
                'clear X/Y SET_GCODE_OFFSET before generic_cartesian motion'
            )
        if (isinstance(pos, (list, tuple)) and isinstance(gpos, (list, tuple))
                and len(pos) >= 2 and len(gpos) >= 2
                and any(abs(float(a) - float(b)) > 1e-4 for a, b in zip(pos[:2], gpos[:2]))):
            raise GenericCartesianMotionBlocked(
                'clear X/Y G92 coordinate offset before generic_cartesian motion'
            )


def resolve_generic_sensor(settings: dict, raw_config: 'Mapping[str, Any]',
                           group: DriveGroup,
                           explicit_chip: 'str | None') -> str:
    """Resolve and validate the exact-case accelerometer section for `group`."""
    case_map, case_conflicts, has_config, _exact = _build_case_map(raw_config)
    configured_disp = [
        case_map.get(sec, sec)
        for sec in sorted(settings)
        if isinstance(sec, str) and _is_explicit_accel_target(settings, sec)
    ]
    if explicit_chip is not None:
        normalized = ' '.join(explicit_chip.strip().split())
        low = normalized.lower()
        if low in case_conflicts:
            raise GenericCartesianMotionBlocked(
                'CHIP=%r matches conflicting case sections (%s) on generic_cartesian'
                % (explicit_chip, ', '.join('[%s]' % s for s in case_conflicts[low]))
            )
        if not _is_explicit_accel_target(settings, normalized):
            avail = ', '.join('CHIP="%s"' % s if ' ' in s else 'CHIP=%s' % s
                              for s in configured_disp) or 'none configured'
            raise GenericCartesianMotionBlocked(
                'CHIP=%r is not a configured accelerometer section on generic_cartesian '
                '(available: %s)'
                % (explicit_chip, avail)
            )
        exact = case_map.get(low, normalized)
        if has_config and exact != normalized:
            suggestion = ('CHIP="%s"' % exact) if ' ' in exact else ('CHIP=' + exact)
            raise GenericCartesianMotionBlocked(
                'CHIP=%r does not match exact section case [%s] in printer.cfg on '
                'generic_cartesian; pass %s'
                % (explicit_chip, exact, suggestion)
            )
        return exact

    if group.peer_carriages:
        avail = ', '.join('CHIP="%s"' % s if ' ' in s else 'CHIP=%s' % s
                          for s in (group.sensor.candidate_sections or configured_disp)) or 'none'
        raise GenericCartesianMotionBlocked(
            'pass CHIP=<sensor_section> with CARRIAGE=%s on generic_cartesian: multiple '
            'carriages (%s) share axis %s, so Klipper config cannot prove which carriage '
            'carries the accelerometer (configured sensors: %s)'
            % (
                group.root_carriage,
                ', '.join((group.root_carriage or '', *group.peer_carriages)),
                group.axes[0].upper(),
                avail,
            )
        )

    if (group.sensor.status == 'config_only'
            and group.sensor.chip_section
            and not group.sensor.case_unconfirmed):
        return group.sensor.chip_section
    raise GenericCartesianMotionBlocked(
        'pass CHIP=<sensor_section> with CARRIAGE=%s on generic_cartesian: %s'
        % (group.root_carriage, group.sensor.reason)
    )


def resolve_generic_cartesian_targets(
        kl,
        settings: dict,
        args,
        *,
        command: str,
        allow_multiple: bool) -> GenericMotionPlan:
    """Validate CARRIAGE=, CHIP=, static layout, and live chopper_autotune_guard before
    sending any G-code or invalidating pending review state."""
    from .cli import is_motor_explicit, macro_name

    if getattr(args, 'csv', False):
        raise GenericCartesianMotionBlocked(
            'drop CSV=1 on generic_cartesian: X/Y carriage motion requires live '
            'accelerometer streaming'
        )
    if command == 'tune' and getattr(args, 'save', False):
        raise GenericCartesianMotionBlocked(
            'drop SAVE=1 on generic_cartesian: automatic saving is disabled; run CHOPPER_TUNE '
            'without SAVE=1, review the result (and run CHOPPER_VERIFY), then save manually '
            'with CHOPPER_SAVE CARRIAGE=<name> REVIEW=<code>'
        )
    if is_motor_explicit(args):
        raise GenericCartesianMotionBlocked(
            'drop MOTOR= on generic_cartesian: even a single-carriage axis requires explicit '
            'CARRIAGE=<name> (not MOTOR=A or MOTOR=B); preview groups with '
            'CHOPPER_TUNE DRY_RUN=1 or CHOPPER_STATUS'
        )

    raw_config, live_status = query_generic_runtime_context(kl)
    layout = inspect_kinematics(settings, raw_config, live_status=live_status)
    valid_groups = {
        g.root_carriage: g
        for g in layout.xy_groups
        if g.root_carriage and g.kind in ('single', 'coupled_rail', 'idex_primary', 'idex_dual')
    }
    raw_carriage = getattr(args, 'carriage', None)
    if not raw_carriage:
        examples = list(valid_groups)
        hint = (' (available X/Y carriages: %s)' % ', '.join(examples)) if examples else ''
        raise GenericCartesianMotionBlocked(
            '%s on generic_cartesian requires explicit CARRIAGE=<name>%s. '
            'Preview groups without moving: CHOPPER_TUNE DRY_RUN=1 or CHOPPER_STATUS.'
            % (macro_name(command), hint)
        )

    if not layout.exact_case_known:
        raise GenericCartesianMotionBlocked(
            'cannot confirm exact section-name case from configfile.config on generic_cartesian'
        )
    if layout.config_errors:
        raise GenericCartesianMotionBlocked(
            'fix generic_cartesian configuration issues before running %s: %s'
            % (macro_name(command), '; '.join(layout.config_errors))
        )

    requested = [part.strip() for part in raw_carriage.split(',') if part.strip()]
    if not allow_multiple and len(requested) > 1:
        raise GenericCartesianMotionBlocked(
            '%s accepts one CARRIAGE= per run on generic_cartesian (got %r)'
            % (macro_name(command), raw_carriage)
        )

    selected_groups: 'list[DriveGroup]' = []
    seen_axes: 'dict[str, str]' = {}
    for name in requested:
        if name in valid_groups:
            grp = valid_groups[name]
        else:
            z_match = next((g for g in layout.z_groups if name in g.carriages), None)
            if z_match is not None:
                raise GenericCartesianMotionBlocked(
                    'CARRIAGE=%s is on the Z axis on generic_cartesian; '
                    'Z axis tuning is not supported (#138)'
                    % name
                )
            extra_match = next(
                (
                    g for g in layout.xy_groups
                    if g.root_carriage and name in g.carriages and name != g.root_carriage
                ),
                None,
            )
            if extra_match is not None:
                raise GenericCartesianMotionBlocked(
                    'CARRIAGE=%s is an [extra_carriage] coupled to %s on generic_cartesian; '
                    'pass CARRIAGE=%s to run the coupled rail (%s) together'
                    % (
                        name,
                        extra_match.root_carriage,
                        extra_match.root_carriage,
                        ', '.join(d.stepper_section for d in extra_match.drivers),
                    )
                )
            mixed_match = next(
                (g for g in layout.xy_groups if g.kind == 'mixed_kinematics' and name in g.carriages),
                None,
            )
            if mixed_match is not None:
                raise GenericCartesianMotionBlocked(
                    'CARRIAGE=%s belongs to mixed multi-axis generic_cartesian group %s (%s), '
                    'which is not supported'
                    % (name, mixed_match.group_key, '; '.join(mixed_match.config_issues))
                )
            ci_match = next((k for k in valid_groups if k.lower() == name.lower()), None)
            if ci_match is not None:
                raise GenericCartesianMotionBlocked(
                    'CARRIAGE=%s does not match exact carriage case %r in printer.cfg on '
                    'generic_cartesian; pass CARRIAGE=%s'
                    % (name, ci_match, ci_match)
                )
            avail = ', '.join(valid_groups) or 'none'
            raise GenericCartesianMotionBlocked(
                'unknown CARRIAGE=%r on generic_cartesian (available X/Y carriages: %s)'
                % (name, avail)
            )

        if grp.config_issues:
            raise GenericCartesianMotionBlocked(
                'cannot run CARRIAGE=%s on generic_cartesian: %s'
                % (name, '; '.join(grp.config_issues))
            )
        if not grp.drivers or any(
            not d.supported_driver or not d.tmc_command_stepper or not d.tmc_section
            for d in grp.drivers
        ):
            raise GenericCartesianMotionBlocked(
                'CARRIAGE=%s on generic_cartesian lacks a supported TMC driver binding'
                % name
            )
        ax = grp.axes[0]
        if ax in seen_axes:
            raise GenericCartesianMotionBlocked(
                'cannot run two carriages on axis %s (%s and %s) in one generic_cartesian '
                'command: measure one carriage per axis at a time with its mounted CHIP='
                % (ax.upper(), seen_axes[ax], name)
            )
        seen_axes[ax] = name
        selected_groups.append(grp)

    expected_spec = expected_xy_steppers_spec(layout)
    verify_guard_pre_motion(settings, layout, live_status, expected_spec)

    primary_endstop_by_axis: 'dict[str, float]' = {}
    for g in layout.xy_groups:
        if len(g.axes) == 1 and g.axes[0] in ('x', 'y') and g.travel.position_endstop is not None:
            ax = g.axes[0]
            if ax not in primary_endstop_by_axis or g.kind in ('single', 'coupled_rail', 'idex_primary'):
                primary_endstop_by_axis[ax] = float(g.travel.position_endstop)

    explicit_chip = getattr(args, 'chip', None)
    targets: 'list[GenericMotionTarget]' = []
    for grp in selected_groups:
        ax = grp.axes[0]
        other_ax = 'y' if ax == 'x' else 'x'
        if other_ax not in primary_endstop_by_axis:
            raise GenericCartesianMotionBlocked(
                'axis %s has no configured endstop position on generic_cartesian'
                % other_ax.upper()
            )
        axis_range, peer_name, peer_end = _compute_safe_group_range(settings, layout, grp)
        chip_sec = resolve_generic_sensor(settings, raw_config, grp, explicit_chip)
        driver_scales = [
            abs(sum(float(val) for _, val in d.kin_coeffs))
            for d in grp.drivers
        ]
        kin_scale = driver_scales[0]
        if not (math.isfinite(kin_scale) and kin_scale > 0.0):
            raise GenericCartesianMotionBlocked(
                'CARRIAGE=%s has invalid kinematic scale %r on generic_cartesian'
                % (grp.root_carriage, kin_scale)
            )
        if any(not math.isfinite(s) or abs(s - kin_scale) > 1e-9 for s in driver_scales[1:]):
            raise GenericCartesianMotionBlocked(
                'CARRIAGE=%s has mismatched kinematic scales %r across coupled drivers on '
                'generic_cartesian'
                % (grp.root_carriage, driver_scales)
            )
        targets.append(GenericMotionTarget(
            group=grp,
            carriage=grp.root_carriage or grp.group_key,
            axis=ax,
            accel_chip=chip_sec,
            axis_range=axis_range,
            peer_carriage=peer_name,
            peer_endstop=peer_end,
            other_axis_endstop=primary_endstop_by_axis[other_ax],
            kin_scale=kin_scale,
        ))

    return GenericMotionPlan(
        layout=layout,
        raw_config=raw_config,
        live_status=live_status,
        expected_xy_spec=expected_spec,
        expected_xy_hex=encode_expected_xy_steppers(expected_spec),
        targets=tuple(targets),
    )


def _fmt_num(val: 'float | None') -> str:
    return '?' if val is None else ('%g' % val)


def _format_bounds_short(travel: TravelBounds) -> str:
    if travel.position_min is None or travel.position_max is None:
        return 'bounds incomplete'
    extras: 'list[str]' = []
    if travel.position_endstop is not None:
        extras.append('endstop %s' % _fmt_num(travel.position_endstop))
    if travel.safe_distance is not None:
        extras.append('safe_distance %s mm' % _fmt_num(travel.safe_distance))
    elif travel.derived_safe_distance is not None:
        extras.append('derived safe_distance %s mm' % _fmt_num(travel.derived_safe_distance))
    suffix = (' (%s)' % ', '.join(extras)) if extras else ''
    return 'bounds %s..%s mm%s' % (_fmt_num(travel.position_min), _fmt_num(travel.position_max), suffix)


def _format_group_role(group: DriveGroup) -> str:
    if group.kind == 'idex_primary':
        return ('main carriage, peer: %s' % ', '.join(group.peer_carriages)
                if group.peer_carriages else 'main carriage')
    if group.kind == 'idex_dual':
        if group.primary_carriage:
            other_peers = [p for p in group.peer_carriages if p != group.primary_carriage]
            extra = (', peer: ' + ', '.join(other_peers)) if other_peers else ''
            return 'dual carriage, primary_carriage: %s%s' % (group.primary_carriage, extra)
        return ('dual carriage, peer: %s' % ', '.join(group.peer_carriages)
                if group.peer_carriages else 'dual carriage')
    if group.kind == 'coupled_rail':
        return 'coupled rail, %d motors' % len(group.drivers)
    if group.kind == 'single':
        return 'single carriage'
    if group.kind == 'mixed_kinematics':
        return 'mixed carriage linkage'
    if group.kind == 'z_axis':
        return 'reference only, #138'
    return 'unresolved carriage reference'


def _format_carriage_headers(settings: dict, carriages: 'Sequence[str]',
                             case_map: 'Mapping[str, str]') -> str:
    parts: 'list[str]' = []
    for name in carriages:
        low = name.lower()
        found = None
        for prefix in ('carriage ', 'dual_carriage ', 'extra_carriage '):
            key = prefix + low
            if key in settings:
                found = '[%s]' % case_map.get(key, prefix + name)
                break
        if found is None and low == 'dual_carriage' and 'dual_carriage' in settings:
            found = '[%s]' % case_map.get('dual_carriage', 'dual_carriage')
        parts.append(found or ('[carriage? %s]' % name))
    return ' + '.join(parts) if parts else '[unassigned]'


def _format_driver_short(drv: DriverBinding, *, with_coeffs: bool = False) -> str:
    stepper = '[%s]' % drv.stepper_section
    if with_coeffs and drv.kin_coeffs:
        terms = ', '.join('%s:%+g' % (c, k) for c, k in drv.kin_coeffs)
        stepper = '%s (%s)' % (stepper, terms)
    if drv.tmc_section:
        tag = ' [autotune_tmc]' if drv.autotune_section else ''
        tmc_part = '[%s]%s' % (drv.tmc_section, tag)
    elif drv.driver_model:
        tmc_part = 'tmc%s (ambiguous section case)' % drv.driver_model
    else:
        tmc_part = 'no TMC driver section'
    return '%s -> %s' % (stepper, tmc_part)


def _format_driver_config_details(settings: dict, drv: DriverBinding) -> str:
    items: 'list[str]' = []
    tmc_key = (drv.tmc_section.lower() if drv.tmc_section
               else ('tmc%s %s' % (drv.driver_model, drv.stepper_key) if drv.driver_model else ''))
    tmc_sec = settings.get(tmc_key) if isinstance(settings.get(tmc_key), dict) else {}

    rc = _finite_float(tmc_sec.get('run_current'))
    if rc is not None:
        items.append('run_current %g A' % rc)
    try:
        ms = step_option(settings, drv.stepper_key, 'microsteps')
    except (TypeError, ValueError, ZeroDivisionError):
        ms = None
    if ms is not None:
        items.append('%g microsteps' % ms)
    interp = tmc_sec.get('interpolate')
    if isinstance(interp, bool):
        items.append('interpolate %s' % interp)
    if drv.autotune_section:
        goal = (' (goal: %s)' % drv.autotune_goal) if drv.autotune_goal else ''
        items.append('managed by [%s]%s' % (drv.autotune_section, goal))
    return (' (%s)' % ', '.join(items)) if items else ''


def _extruder_preview_command(ext: DriverBinding) -> 'str | None':
    if not (ext.supported_driver and ext.tmc_section and not ext.issues):
        return None
    if ext.autotune_section:
        return 'CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1'
    return 'CHOPPER_EXTRUDER DRY_RUN=1'


def _extruder_unavailable_reason(ext: DriverBinding) -> str:
    if ext.issues:
        return '; '.join(ext.issues)
    return 'no supported TMC driver section configured'


def _format_live_mode_summary(group: DriveGroup) -> 'str | None':
    if group.live_carriage_mode is not None:
        own = group.root_carriage or (group.carriages[0] if group.carriages else group.group_key)
        peers = ', '.join('%s=%s' % (p, m) for p, m in group.live_peer_modes)
        return '%s=%s%s' % (own, group.live_carriage_mode, (' (peer %s)' % peers) if peers else '')
    if group.live_modes:
        return ', '.join('%s=%s' % (c, m) for c, m in group.live_modes)
    return None


def _has_generic_cartesian_structure(layout: KinematicsLayout, settings: dict) -> bool:
    if layout.xy_groups or layout.z_groups:
        return True
    return any(
        isinstance(sec, str) and sec.startswith(('carriage ', 'dual_carriage', 'extra_carriage ', 'stepper '))
        for sec in settings
    )


def format_generic_cartesian_status_lines(
        layout: KinematicsLayout,
        settings: dict,
        config_sections: 'Sequence[str] | Mapping[str, Any]' = ()) -> 'list[str]':
    """Format concise read-only generic_cartesian group diagnostics for CHOPPER_STATUS."""
    case_map, _conflicts, _has_cfg, _exact = _build_case_map(config_sections)
    lines: 'list[str]' = []
    if not layout.exact_case_known and any(k != 'printer' for k in settings):
        lines.append('  Note: exact section-name case was not confirmed by configfile.config; '
                     'match names to printer.cfg.')
    if not _has_generic_cartesian_structure(layout, settings):
        return lines

    lines.append('Drive groups (from Klipper config, no motion):')
    for group in (*layout.xy_groups, *layout.z_groups):
        axis_text = '/'.join(a.upper() for a in group.axes) or '?'
        carriages_text = _format_carriage_headers(settings, group.carriages, case_map)
        role_text = _format_group_role(group)
        drivers_text = (', '.join(_format_driver_short(d) for d in group.drivers)
                        or 'no stepper assigned')
        tails = [_format_bounds_short(group.travel)]
        live_text = _format_live_mode_summary(group)
        if live_text is not None:
            tails.append('current mode: ' + live_text)
        if group.kind != 'z_axis':
            if group.sensor.status == 'config_only':
                tails.append('sensor: %s (config only)' % group.sensor.chip_section)
            elif group.sensor.status == 'unverified_carriage':
                sensor_name = (group.sensor.chip_section
                               or ', '.join(group.sensor.candidate_sections)
                               or 'configured')
                tails.append('sensor: %s (carriage mounting unverified)' % sensor_name)
            elif group.sensor.status == 'ambiguous':
                tails.append('sensor: ambiguous (%s)' % group.sensor.reason)
            else:
                tails.append('sensor: not configured')
        lines.append('  %s %s (%s): %s; %s'
                     % (axis_text, carriages_text, role_text, drivers_text, '; '.join(tails)))
        for warn in group.warnings:
            lines.append('    Warning: ' + warn)
        for issue in group.config_issues:
            if issue not in group.warnings:
                lines.append('    Issue: ' + issue)

    if layout.extruder is not None:
        ext = layout.extruder
        preview_cmd = _extruder_preview_command(ext)
        if preview_cmd is not None:
            ext_tmc = '[%s]%s' % (ext.tmc_section, ' [autotune_tmc]' if ext.autotune_section else '')
            lines.append('  E [%s] (preview: %s): %s' % (ext.stepper_section, preview_cmd, ext_tmc))
        else:
            lines.append('  E [%s] (extruder tuning unavailable): %s'
                         % (ext.stepper_section, _extruder_unavailable_reason(ext)))

    for err in layout.config_errors:
        lines.append('  Config issue: ' + err)
    return lines


def format_generic_cartesian_dry_run_lines(
        layout: KinematicsLayout,
        settings: dict,
        config_sections: 'Sequence[str] | Mapping[str, Any]' = (),
        *,
        requested_axis: str = 'xy',
        motor_explicit: bool = False,
        save_requested: bool = False,
        chip_requested: 'str | None' = None) -> 'list[str]':
    """Format the full read-only CHOPPER_TUNE DRY_RUN=1 diagnostic plan on generic_cartesian."""
    case_map, _conflicts, has_cfg, _exact = _build_case_map(config_sections)
    lines = [
        '=== generic_cartesian preview (read-only: no motion, no G-code) ===',
        'Select a carriage explicitly with CARRIAGE=<name> (plus CHIP=<sensor> on '
        'multi-carriage axes) to preview or run X/Y motion; MOTOR=A and MOTOR=B are not '
        'used on generic_cartesian, even on a single-carriage Y axis.',
    ]
    if requested_axis in ('x', 'y'):
        lines.append(
            'Note: MOTOR=%s is ignored in this overview: MOTOR=%s addresses classic '
            'stepper_%s, whereas generic_cartesian always requires explicit CARRIAGE=<name> '
            '(even for an unambiguous single-group axis). Showing all groups below.'
            % (motor_label(requested_axis), motor_label(requested_axis), requested_axis)
        )
    elif motor_explicit:
        lines.append(
            'Note: MOTOR=AB is ignored in this overview: MOTOR= addresses classic '
            'stepper_x/stepper_y, whereas generic_cartesian always requires explicit '
            'CARRIAGE=<name>. Showing all groups below.'
        )
    if chip_requested is not None:
        norm_chip = ' '.join(chip_requested.strip().split())
        shown_chip = ('"%s"' % chip_requested) if ' ' in chip_requested else chip_requested
        if not _is_explicit_accel_target(settings, norm_chip):
            lines.append(
                'Note: CHIP=%s is ignored without CARRIAGE=<name> (and [%s] is not a '
                'configured accelerometer section). Pass CARRIAGE=<name> with a valid CHIP= '
                'to preview one carriage. Showing all groups below.'
                % (shown_chip, norm_chip)
            )
        elif has_cfg and case_map.get(norm_chip.lower(), norm_chip) != norm_chip:
            exact_chip = case_map[norm_chip.lower()]
            lines.append(
                'Note: CHIP=%s is ignored without CARRIAGE=<name> (and its exact section '
                'case in printer.cfg is [%s]). Pass CARRIAGE=<name> alongside CHIP= to '
                'preview that carriage. Showing all groups below.'
                % (shown_chip, exact_chip)
            )
        else:
            lines.append(
                'Note: CHIP=%s is ignored in this overview because no CARRIAGE=<name> was '
                'given; pass CARRIAGE=<name> alongside CHIP=%s to preview that carriage. '
                'Showing all groups below.'
                % (shown_chip, shown_chip)
            )
    if save_requested:
        lines.append(
            'Note: SAVE=1 is ignored: automatic SAVE=1 is disabled on generic_cartesian; '
            'review and confirm saves manually with CHOPPER_SAVE CARRIAGE=<name> REVIEW=<code>.'
        )
    if not layout.exact_case_known:
        lines.append(
            'Note: exact section-name case was not confirmed by configfile.config; '
            'match section names to printer.cfg.'
        )
    if layout.config_errors:
        lines.append('Configuration issues:')
        for err in layout.config_errors:
            lines.append('  - ' + err)

    for group in layout.xy_groups:
        axis_text = '/'.join(a.upper() for a in group.axes) or '?'
        lines.append('')
        lines.append('[%s · %s] %s' % (axis_text, group.group_key, _format_group_role(group)))
        lines.append('  Established from config:')
        lines.append('    Carriages: %s; %s'
                     % (_format_carriage_headers(settings, group.carriages, case_map),
                        _format_bounds_short(group.travel)))
        if group.drivers:
            for drv in group.drivers:
                lines.append('    Motor & driver: %s%s'
                             % (_format_driver_short(drv, with_coeffs=True),
                                _format_driver_config_details(settings, drv)))
        else:
            lines.append('    Motor & driver: no [stepper ...] references this carriage')
        if group.sensor.status == 'config_only' and group.sensor.chip_section:
            cmds = ' and '.join('ACCELEROMETER_QUERY CHIP=' + c for c in group.sensor.command_chips)
            lines.append('    Sensor: [%s] in config (verify live readings with %s)'
                         % (group.sensor.chip_section, cmds))
        elif group.sensor.status == 'unverified_carriage':
            sensor_name = (group.sensor.chip_section
                           or ', '.join(group.sensor.candidate_sections)
                           or 'configured')
            lines.append('    Sensor in config: [%s] (carriage mounting unverified in static config)'
                         % sensor_name)
        elif group.sensor.status == 'ambiguous':
            lines.append('    Sensor in config: ambiguous — ' + group.sensor.reason)
        else:
            lines.append('    Sensor in config: none configured')
        live_text = _format_live_mode_summary(group)
        if live_text is not None:
            lines.append('  Current runtime snapshot (point-in-time; can change before motion):')
            lines.append('    dual_carriage mode: ' + live_text)

        lines.append('  Missing runtime / physical data:')
        for item in group.missing_runtime_data:
            text = (item[0].upper() + item[1:]) if item else item
            lines.append('    - ' + text)
        lines.append('    - Live driver CHOPCONF/DRV_STATUS readback (skipped in read-only mode)')

        lines.append('  Why motion is blocked:')
        for blocker in group.motion_blockers:
            lines.append('    - ' + blocker)

    if layout.z_groups or layout.extruder is not None or layout.extra_extruders:
        lines.append('')
        lines.append('Other axes:')
        for zg in layout.z_groups:
            z_drivers = ', '.join(_format_driver_short(d) for d in zg.drivers) or 'no stepper assigned'
            lines.append('  Z [%s]: %s; %s; Z axis tuning is out of scope (#138)'
                         % (zg.group_key, z_drivers, _format_bounds_short(zg.travel)))
        if layout.extruder is not None:
            ext = layout.extruder
            preview_cmd = _extruder_preview_command(ext)
            if preview_cmd is not None:
                if ext.autotune_section:
                    lines.append(
                        '  E [%s]: [%s] managed by [%s] — preview without heating or moving: %s'
                        % (ext.stepper_section, ext.tmc_section, ext.autotune_section, preview_cmd)
                    )
                else:
                    lines.append(
                        '  E [%s]: [%s] — preview without heating or moving: %s'
                        % (ext.stepper_section, ext.tmc_section, preview_cmd)
                    )
            else:
                lines.append(
                    '  E [%s]: %s (extruder tuning unavailable)'
                    % (ext.stepper_section, _extruder_unavailable_reason(ext))
                )
        for extra_ext in layout.extra_extruders:
            extra_tmc = '[%s]' % extra_ext.tmc_section if extra_ext.tmc_section else 'no TMC driver section'
            lines.append('  Extra extruder [%s]: %s (extruder tuning targets [extruder] only)'
                         % (extra_ext.stepper_section, extra_tmc))
    return lines
