import http.client
import io
import json
from types import SimpleNamespace

import pytest

from chopper_autotune import check_host


@pytest.fixture
def api(monkeypatch):
    """Run every snapshot against a loopback stand-in, including error cases."""
    host = SimpleNamespace(sysname='Linux', machine='aarch64')
    monkeypatch.setattr(check_host, 'os', SimpleNamespace(uname=lambda: host))
    release = 'ID=debian\nVERSION_ID="12"\nPRETTY_NAME="secret build"\n'

    def os_release(path, encoding):
        assert path == '/etc/os-release'
        return io.StringIO(release)

    monkeypatch.setattr(check_host, 'open', os_release, raising=False)
    requests = []
    responses = []

    class Connection:
        def __init__(self, address, port, timeout):
            assert (address, port) == ('127.0.0.1', 7125)
            assert 0 < timeout <= 2

        def request(self, method, path):
            assert method == 'GET'
            requests.append(path)
            self.result = responses.pop(0)
            if isinstance(self.result, Exception):
                raise self.result

        def getresponse(self):
            self.status = self.result if type(self.result) is int else 200
            return self

        def read(self, size):
            assert self.status == 200 and size == check_host.MAX_RESPONSE + 1
            if isinstance(self.result, bytes):
                return self.result[:size]
            return json.dumps({'result': self.result}).encode()[:size]

        def close(self):
            pass

    monkeypatch.setattr(http.client, 'HTTPConnection', Connection)
    return SimpleNamespace(requests=requests, responses=responses, host=host)


def test_snapshot_separates_explicit_loaded_and_status(api, capsys):
    settings = {
        'printer': {'kinematics': 'corexy'},
        'stepper_x': {'microsteps': 32, 'step_pin': 'secret'},
        'tmc5160 stepper_x': {'run_current': 1.2, 'interpolate': True, 'driver_tbl': 2,
                              'driver_hend': 2, 'driver_toff': 3, 'driver_tpfd': 7},
        'stepper_y1': {'microsteps': 16},
        'tmc2209 stepper_y1': {'driver_hend': 0, 'driver_toff': 4, 'interpolate': False},
        'autotune_tmc stepper_y1': {'motor': 'secret'},
        'adxl345 secret': {}, 'mcu secret': {'serial': '/dev/secret'},
        'stepper_x1secret': {}, 'tmc2209 extruder': {},
    }
    config = {'stepper_x': {'microsteps': '32'},
              'tmc5160 stepper_x': {'run_current': '1.2', 'driver_tpfd': '7', 'driver_tbl': '2'},
              'gcode_macro secret': {'gcode': 'secret'}}
    api.responses.extend([
        {'moonraker_version': 'v0.9.3-33-gabc1234', 'hostname': 'secret'},
        {'software_version': 'v0.13.0-320-gabcdef123-dirty-secret', 'klipper_path': '/secret'},
        {'status': {'configfile': {'config': config, 'settings': settings},
                    'mcu': {'mcu_version': 'v0.12.0-secret'}}},
        {'status': {'tmc5160 stepper_x': {'run_current': 0.87, 'name': 'secret'},
                    'mcu secret': {'mcu_version': 'v0.13.0'}}},
    ])
    result = check_host.snapshot()
    assert api.requests == [
        '/server/info', '/printer/info',
        '/printer/objects/query?configfile=config,settings&mcu=mcu_version',
        '/printer/objects/query?tmc5160%20stepper_x=run_current&tmc2209%20stepper_y1=run_current'
        '&mcu%20secret=mcu_version']
    assert result['os'] == {'id': 'debian', 'version': '12', 'arch': 'aarch64'}
    assert result['moonraker'] == 'v0.9.3-33-gabc1234'
    assert result['firmware'] == 'v0.13.0-320-gabcdef123-dirty'
    assert result['mcu_versions'] == ['v0.12.0', 'v0.13.0']
    assert result['kinematics'] == 'corexy'
    assert result['accelerometer_configured'] is True
    assert result['accelerometer_models'] == ['adxl345']
    x, y = result['motors']
    assert x == {
        'stepper': 'stepper_x', 'driver': 'tmc5160', 'autotune_tmc': False,
        'settings': {'microsteps': 32, 'run_current': 1.2, 'interpolate': True,
                     'tbl': 2, 'toff': 3, 'hend': 2, 'hstrt': 'unknown', 'tpfd': 7},
        'explicit': ['microsteps', 'run_current', 'tbl', 'tpfd'],
        'different_from_tuner_defaults': {'tpfd': 4}, 'status_run_current': 0.87}
    assert y['autotune_tmc'] is True
    assert y['different_from_tuner_defaults'] == {'toff': 3, 'interpolate': True}
    assert 'tpfd' not in y['settings']
    assert y['settings']['run_current'] == y['explicit'] == y['status_run_current'] == 'unknown'
    assert 'secret' not in json.dumps(result)
    assert capsys.readouterr() == ('', '')


@pytest.mark.parametrize('bad', [
    302, 401, 503, TimeoutError('secret'), http.client.BadStatusLine('secret'),
    b'{secret', b'[]', b'{"result":{}}' + b' ' * check_host.MAX_RESPONSE,
    {'status': {'configfile': {'settings': ['secret']}}}
])
def test_unavailable_data_does_not_stop_other_checks(api, bad):
    api.responses.extend([bad, {'software_version': 'v0.13.0'}, bad])
    result = check_host.snapshot()
    assert result['firmware'] == 'v0.13.0'
    assert result['moonraker'] == result['motors'] == result['accelerometer_configured'] == 'unknown'
    assert result['warnings'] == []
    assert 'secret' not in json.dumps(result)


@pytest.mark.parametrize('kinematics, expected', [
    ('corexy', []),
    ('limited_corexz', ['unsupported_corexz']),
    ('hybrid_corexz', ['unsupported_corexz']),
    ('secret_corexz', []),
])
def test_corexz_warning_without_console_output_uses_only_known_kinematics(api, kinematics, expected):
    settings = {'printer': {'kinematics': kinematics}}
    api.responses.extend([{}, {}, {'status': {'configfile': {'settings': settings}}}])
    result = check_host.snapshot()
    assert result['warnings'] == expected
    assert 'secret' not in json.dumps(result)


def test_kalico_sensor_list_overrides_a_single_chip_without_sharing_names(api):
    settings = {'printer': {'kinematics': 'corexy'},
                'resonance_tester': {'accel_chips': 'adxl345 secret, adxl345 second',
                                     'accel_chip': 'adxl345 secret'}}
    api.responses.extend([{}, {}, {'status': {'configfile': {'settings': settings}}}])
    result = check_host.snapshot()
    assert result['warnings'] == ['ambiguous_accelerometer']
    assert 'secret' not in json.dumps(result)


def test_rejects_unexpected_types_and_identifiers(api, monkeypatch):
    api.host.machine = 'secret'
    monkeypatch.setattr(check_host, 'open', lambda *a, **k: io.StringIO('ID=secret\nVERSION_ID=12'))
    settings = {'printer': {'kinematics': ['secret']}, 'mcu secret&token=value': {},
                'stepper_y': {'microsteps': True}, 'tmc2209 stepper_y': {
                    'interpolate': 'secret', 'run_current': float('nan'), 'driver_tbl': 77,
                    'driver_hstrt': ['secret'], 'driver_hend': False, 'driver_toff': {'secret': 1}}}
    api.responses.extend([{'moonraker_version': '/secret'}, {'software_version': ['secret']},
                          {'status': {'configfile': {'settings': settings, 'config': False}}},
                          {'status': {'tmc2209 stepper_y': {'run_current': 'secret'}}}])
    result = check_host.snapshot()
    assert result['os'] == dict.fromkeys(('id', 'arch', 'version'), 'unknown')
    assert result['kinematics'] == result['moonraker'] == result['firmware'] == 'unknown'
    assert result['accelerometer_configured'] is False
    motor, = result['motors']
    assert set(motor['settings'].values()) == {'unknown'}
    assert motor['explicit'] == motor['status_run_current'] == 'unknown'
    assert motor['different_from_tuner_defaults'] == 'unknown'
    assert 'secret' not in json.dumps(result, allow_nan=False)
    assert 'secret' not in str(api.requests)


def test_missing_status_keeps_loaded_values(api, monkeypatch):
    def inaccessible(*args, **kwargs):
        raise PermissionError('/secret')

    monkeypatch.setattr(check_host, 'open', inaccessible)
    settings = {'printer': {'kinematics': 'hbot'}, 'resonance_tester': {'accel_chip_x': 'secret'},
                'stepper_x': {'microsteps': 32}, 'tmc2209 stepper_x': {'run_current': 0.9},
                'stepper_y': {'microsteps': 16}}
    api.responses.extend([401, 401, {'status': {'configfile': {'settings': settings}}}, 401])
    result = check_host.snapshot()
    assert result['os'] == {'arch': 'aarch64', 'version': 'unknown', 'id': 'unknown'}
    assert result['kinematics'] == 'hbot'
    assert result['accelerometer_configured'] is True
    x, y = result['motors']
    assert x['settings']['run_current'] == 0.9
    assert x['status_run_current'] == y['driver'] == 'unknown'
    assert y['settings']['microsteps'] == 16
    assert 'secret' not in json.dumps(result)


@pytest.mark.parametrize('collision', [False, True])
def test_explicit_config_matches_section_names_only_when_unique(api, collision):
    loaded = {'stepper_x': {'microsteps': 16}, 'tmc2209 stepper_x': {'driver_toff': 7}}
    config = {'Stepper_X': {'microsteps': '16'}, 'TMC2209 stepper_x': {'driver_TOFF': '7'}}
    if collision:
        config['tmc2209 stepper_x'] = {'driver_hend': '2'}
    api.responses.extend([{}, {}, {'status': {'configfile': {'settings': loaded, 'config': config}}}, {}])
    motor, = check_host.snapshot()['motors']
    assert motor['explicit'] == ('unknown' if collision else ['microsteps', 'toff'])


@pytest.mark.parametrize('selection,models', [
    ({}, []),
    ({'accel_chip': 'beacon'}, ['beacon']),
    ({'accel_chip_x': 'beacon sensor secret'}, ['beacon']),
    ({'accel_chips': 'beacon sensor secret'}, ['beacon']),
    ({'accel_chip': 'beacon_extra secret'}, []),
    ({'accel_chip': ['beacon']}, []),
])
def test_beacon_is_an_accelerometer_only_when_selected(api, selection, models):
    settings = {'printer': {}, 'beacon': {}, 'resonance_tester': selection}
    api.responses.extend([{}, {}, {'status': {'configfile': {'settings': settings}}}])
    snapshot = check_host.snapshot()
    assert snapshot['accelerometer_models'] == models
    assert 'secret' not in json.dumps(snapshot)


@pytest.mark.parametrize('raw,version', [
    ('v0.12.0.1-private', 'v0.12.0.1'),
    ('v0.13.0-9-g' + 'a' * 40 + '-private', 'v0.13.0-9-g' + 'a' * 40),
    ('v0.13.0-9-g1234567/private', 'v0.13.0'),
    ('192.168.1.1', 'unknown'), ('/path/to/v0.13.0', 'unknown'), ('private', 'unknown'),
])
def test_versions_exclude_hostnames_addresses_and_paths(raw, version):
    assert check_host._version(raw) == version
