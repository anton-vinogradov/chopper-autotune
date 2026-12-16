"""Read a small, shareable set of host and Klipper settings on explicit request."""
import http.client
import json
import os
import re
from urllib.parse import quote, urlencode

from . import tmc
from .klippy import ACCEL_SECTIONS

UNKNOWN = 'unknown'
MAX_RESPONSE = 1024 * 1024
DISTROS = ('debian', 'raspbian', 'ubuntu', 'armbian', 'arch', 'alpine', 'fedora',
           'buildroot', 'openwrt', 'nixos', 'linuxmint', 'centos', 'rhel')
ARCHES = ('aarch64', 'arm64', 'armv6l', 'armv7l', 'armv8l', 'x86_64', 'i686', 'riscv64')
KINEMATICS = ('cartesian', 'corexy', 'corexz', 'hbot', 'hybrid_corexy', 'hybrid_corexz',
              'limited_cartesian', 'limited_corexy', 'generic_cartesian', 'delta',
              'polar', 'winch', 'deltesian')


def _mapping(value):
    return value if isinstance(value, dict) else {}


def _version(value):
    # Klipper builds may append the build host's name. Keep only the git version.
    if isinstance(value, str):
        match = re.match(r'v?[0-9]{1,4}(?:\.[0-9]{1,3}){1,2}'
                         r'(?:-[0-9]{1,6}-g[0-9a-f]{7,12})?(?:-dirty)?(?=$|[-+])', value)
        if match:
            return match.group()
    return UNKNOWN


def _os_info():
    info = dict.fromkeys(('id', 'version', 'arch'), UNKNOWN)
    try:
        host = os.uname()
        if host.sysname != 'Linux':
            return info
        if host.machine in ARCHES:
            info['arch'] = host.machine
        with open('/etc/os-release', encoding='utf-8') as release:
            fields = dict(re.findall(r'^(ID|VERSION_ID)="?([a-z0-9.]+)"?$',
                                     release.read(16384), re.M))
        if fields.get('ID') in DISTROS:
            info['id'] = fields['ID']
            if re.fullmatch(r'[0-9]{1,4}(?:\.[0-9]{1,3}){0,2}', fields.get('VERSION_ID', '')):
                info['version'] = fields['VERSION_ID']
    except (AttributeError, OSError, UnicodeError):
        pass
    return info


def _get(path):
    """Local only. HTTPConnection ignores proxies and does not follow redirects."""
    conn = http.client.HTTPConnection('127.0.0.1', 7125, timeout=1)
    try:
        conn.request('GET', path)
        response = conn.getresponse()
        if response.status == 200:
            body = response.read(MAX_RESPONSE + 1)
            if len(body) <= MAX_RESPONSE:
                return _mapping(_mapping(json.loads(body)).get('result'))
    except (OSError, http.client.HTTPException, ValueError, RecursionError, OverflowError):
        pass
    finally:
        conn.close()
    return {}


def _current(value):
    return round(value, 3) if type(value) in (float, int) and 0 <= value <= 100 else UNKNOWN


def motor_values(steps, interpolate, run_current):
    """Keep the same three typed fields in live and historical reports."""
    return {
        'microsteps': steps if type(steps) is int and steps in (1, 2, 4, 8, 16, 32, 64, 128, 256)
                      else UNKNOWN,
        'interpolate': interpolate if type(interpolate) is bool else UNKNOWN,
        'run_current': _current(run_current),
    }


def _motor(stepper, driver, settings, config, status):
    section = driver + ' ' + stepper
    loaded = _mapping(settings.get(section))
    steps = _mapping(settings.get(stepper)).get('microsteps')
    interpolate = loaded.get('interpolate')
    values = motor_values(steps, interpolate, loaded.get('run_current'))
    # Required fields like run_current have no default.
    defaults = tmc.driver_default(driver).fields() if driver != UNKNOWN else {}
    if driver == 'tmc2240':
        defaults['slope_control'] = tmc.KLIPPER_DEFAULT_SLOPE_CONTROL
    differences = {}
    if interpolate is False:
        differences['interpolate'] = True
    limits = {'tbl': 3, 'hstrt': 7, 'slope_control': tmc.SLOPE_CONTROL_MAX}
    for field, default in defaults.items():
        value = loaded.get('driver_' + field)
        if type(value) is int and 0 <= value <= limits.get(field, 15):
            values[field] = value
            if value != default:
                differences[field] = default
        else:
            values[field] = UNKNOWN
    explicit = UNKNOWN
    if isinstance(config.get(stepper), dict) and isinstance(config.get(section), dict):
        explicit = ['microsteps'] if 'microsteps' in config[stepper] else []
        explicit.extend(key for key in ('interpolate', 'run_current') if key in config[section])
        explicit.extend(field for field in defaults if 'driver_' + field in config[section])
    comparable = type(interpolate) is bool or any(values[field] != UNKNOWN for field in defaults)
    return {
        'stepper': stepper, 'driver': driver, 'settings': values, 'explicit': explicit,
        'autotune_tmc': 'autotune_tmc ' + stepper in settings,
        'different_from_tuner_defaults': differences if comparable else UNKNOWN,
        'status_run_current': _current(_mapping(status.get(section)).get('run_current')),
    }


def snapshot() -> dict:
    """Return only allowlisted fields, even if a local service returns unexpected data."""
    moonraker = _version(_get('/server/info').get('moonraker_version'))
    firmware = _version(_get('/printer/info').get('software_version'))
    result = _get('/printer/objects/query?configfile=config,settings&mcu=mcu_version')
    status = _mapping(result.get('status'))
    configfile = _mapping(status.get('configfile'))
    settings = _mapping(configfile.get('settings'))
    config = _mapping(configfile.get('config'))
    kinematics = _mapping(settings.get('printer')).get('kinematics')
    accel = UNKNOWN
    models = sorted({name.partition(' ')[0] for name in settings
                     if name.partition(' ')[0] in ACCEL_SECTIONS})
    if isinstance(settings.get('printer'), dict):
        resonance = _mapping(settings.get('resonance_tester'))
        accel = bool(models) or any(
            isinstance(resonance.get(key), str) and resonance[key].strip()
            for key in ('accel_chip', 'accel_chip_x', 'accel_chip_y', 'accel_chips'))

    motors = {}
    query = {}
    for stepper in sorted(settings):
        if not re.fullmatch(r'stepper_[xy](?:[1-9][0-9]?)?', stepper):
            continue
        driver = next(('tmc' + model for model in tmc.DRIVERS
                       if 'tmc' + model + ' ' + stepper in settings), UNKNOWN)
        motors[stepper] = driver
        if driver != UNKNOWN:
            query[driver + ' ' + stepper] = 'run_current'
    mcus = [name for name in settings if re.fullmatch(r'mcu [a-zA-Z0-9_-]{1,32}', name)][:16]
    query.update(dict.fromkeys(mcus, 'mcu_version'))
    if query:
        path = '/printer/objects/query?' + urlencode(query, quote_via=quote)
        status.update(_mapping(_get(path).get('status')))
    versions = [_version(_mapping(status.get(name)).get('mcu_version')) for name in ['mcu', *mcus]]
    return {
        'os': _os_info(), 'moonraker': moonraker, 'firmware': firmware,
        'mcu_versions': versions,
        'kinematics': kinematics if kinematics in KINEMATICS else UNKNOWN,
        'accelerometer_configured': accel,
        'accelerometer_models': models,
        'motors': [_motor(stepper, driver, settings, config, status)
                   for stepper, driver in motors.items()] or UNKNOWN,
    }
