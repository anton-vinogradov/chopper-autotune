"""Read a small, shareable set of host and Klipper settings on explicit request."""
import http.client
import json
import os
import re
from urllib.parse import quote, urlencode

from . import groups, tmc
from .klippy import ACCEL_SECTIONS

UNKNOWN = 'unknown'
MAX_RESPONSE = 1024 * 1024
DISTROS = ('debian', 'raspbian', 'ubuntu', 'armbian', 'arch', 'alpine', 'fedora',
           'buildroot', 'openwrt', 'nixos', 'linuxmint', 'centos', 'rhel')
ARCHES = ('aarch64', 'arm64', 'armv6l', 'armv7l', 'armv8l', 'x86_64', 'i686', 'riscv64')
KINEMATICS = ('cartesian', 'corexy', 'corexz', 'hbot', 'hybrid_corexy', 'hybrid_corexz',
              'limited_cartesian', 'limited_corexy', 'limited_corexz', 'generic_cartesian', 'delta',
              'polar', 'winch', 'deltesian')


def _mapping(value):
    return value if isinstance(value, dict) else {}


def _version(value):
    # Klipper builds may append the build host's name. Keep only the git version.
    if isinstance(value, str):
        # Require the v prefix on four-part versions so an IPv4 address cannot match.
        match = re.match(r'(?:v[0-9]{1,4}(?:\.[0-9]{1,3}){1,3}|[0-9]{1,4}(?:\.[0-9]{1,3}){1,2})'
                         r'(?:-[0-9]{1,6}-g[0-9a-f]{7,40})?(?:-dirty)?(?=$|[-+])', value)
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


def _motor(stepper, driver, settings, config, status, *, public_name=None):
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
    autotune = 'autotune_tmc ' + stepper in settings
    entry = {
        'stepper': public_name or stepper, 'driver': driver, 'settings': values, 'explicit': explicit,
        'autotune_tmc': autotune,
        'different_from_tuner_defaults': differences if comparable else UNKNOWN,
        'status_run_current': _current(_mapping(status.get(section)).get('run_current')),
    }
    if autotune and driver != UNKNOWN:
        entry['autotune_carry_over'] = tmc.autotune_carry_over(settings, driver[3:], stepper)
    return entry


def _config_sections(config):
    """Klipper normalizes settings keys but config can retain the original case."""
    sections = {}
    for name, options in config.items():
        key = name.lower()
        if key in sections or not isinstance(options, dict):
            sections[key] = None  # An ambiguous match cannot identify explicit options.
        else:
            sections[key] = {option.lower(): True for option in options}
    return sections


def _accelerometers(settings, report, *, kinematics=None):
    sensors = [name for name in settings if name.partition(' ')[0] in ACCEL_SECTIONS]
    models = {name.partition(' ')[0] for name in sensors}
    if not isinstance(settings.get('printer'), dict):
        return UNKNOWN, sorted(models)
    tester = _mapping(settings.get('resonance_tester'))

    def option(key):
        value = tester.get(key)
        return value.strip() if isinstance(value, str) else ''

    chips = [chip.strip() for chip in option('accel_chips').split(',') if chip.strip()]
    # With several Kalico sensors, a leftover accel_chip does not select one.
    # generic_cartesian selects each carriage's sensor explicitly with CHIP=<sensor>.
    if kinematics != 'generic_cartesian' and not option('accel_chip_x') and (
            len(chips) > 1 or not chips and not option('accel_chip') and len(sensors) > 1):
        report('ambiguous_accelerometer',
               'Several accelerometers. Select the sensor for each motor with '
               'accel_chip_x and accel_chip_y in [resonance_tester].')
    selected = (chips or [option('accel_chip')]) + [option('accel_chip_x'), option('accel_chip_y')]
    if any(name.lower().split()[:1] == ['beacon'] for name in selected):
        models.add('beacon')
    return bool(models) or any(selected), sorted(models)


def snapshot(warn=None) -> dict:
    """Return only allowlisted fields, even if a local service returns unexpected data."""
    warnings = []

    def report(code, message):
        warnings.append(code)
        if warn:
            warn(message)

    moonraker = _version(_get('/server/info').get('moonraker_version'))
    firmware = _version(_get('/printer/info').get('software_version'))
    result = _get('/printer/objects/query?configfile=config,settings&mcu=mcu_version')
    status = _mapping(result.get('status'))
    configfile = _mapping(status.get('configfile'))
    settings = _mapping(configfile.get('settings'))
    config = _config_sections(_mapping(configfile.get('config')))
    kinematics = _mapping(settings.get('printer')).get('kinematics')
    accel, models = _accelerometers(settings, report, kinematics=kinematics)

    motors = []
    query = {}
    if kinematics == 'generic_cartesian':
        layout = groups.inspect_kinematics(settings)
        axis_counts = {'x': 0, 'y': 0}
        seen_steppers = set()
        for grp in layout.xy_groups:
            ax = grp.axes[0] if len(grp.axes) == 1 and grp.axes[0] in ('x', 'y') else None
            if ax is None:
                continue
            for drv in grp.drivers:
                stepper = drv.stepper_key
                if stepper in seen_steppers or not re.fullmatch(r'stepper [a-zA-Z0-9_.-]{1,48}', stepper):
                    continue
                seen_steppers.add(stepper)
                axis_counts[ax] += 1
                pub = 'generic_%s_stepper_%d' % (ax, axis_counts[ax])
                driver = ('tmc' + drv.driver_model) if (drv.supported_driver and drv.driver_model) else UNKNOWN
                motors.append((stepper, driver, pub, grp.kind))
                if driver != UNKNOWN:
                    query[driver + ' ' + stepper] = 'run_current'
                if len(motors) >= 16:
                    break
            if len(motors) >= 16:
                break
    else:
        for stepper in sorted(settings):
            if not re.fullmatch(r'stepper_[xy](?:[1-9][0-9]?)?', stepper):
                continue
            driver = next(('tmc' + model for model in tmc.DRIVERS
                           if 'tmc' + model + ' ' + stepper in settings), UNKNOWN)
            motors.append((stepper, driver, None, None))
            if driver != UNKNOWN:
                query[driver + ' ' + stepper] = 'run_current'
    mcus = [name for name in sorted(settings) if re.fullmatch(r'mcu [a-zA-Z0-9_-]{1,32}', name)][:16]
    query.update(dict.fromkeys(mcus, 'mcu_version'))
    if query:
        path = '/printer/objects/query?' + urlencode(query, quote_via=quote)
        status.update(_mapping(_get(path).get('status')))
    versions = [_version(_mapping(status.get(name)).get('mcu_version')) for name in ['mcu', *mcus]]
    if kinematics in KINEMATICS and kinematics.endswith('corexz'):
        report('unsupported_corexz', '%s is not supported. The X motors also move Z.' % kinematics)
    motor_entries = []
    for stepper, driver, pub, g_kind in motors:
        entry = _motor(stepper, driver, settings, config, status, public_name=pub)
        if g_kind in ('single', 'coupled_rail', 'idex_primary', 'idex_dual'):
            entry['group_kind'] = g_kind
        motor_entries.append(entry)
    return {
        'os': _os_info(), 'moonraker': moonraker, 'firmware': firmware,
        'mcu_versions': versions,
        'kinematics': kinematics if kinematics in KINEMATICS else UNKNOWN,
        'accelerometer_configured': accel,
        'accelerometer_models': models,
        'warnings': warnings,
        'motors': motor_entries or UNKNOWN,
    }
