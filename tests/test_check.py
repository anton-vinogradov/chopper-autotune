import json
import os
import runpy
import shutil
import stat
import subprocess
import sys
from pathlib import Path
from urllib.parse import parse_qs

import pytest

from chopper_autotune import check_host, dataset
from test_klipper_front import SOURCES, klipper_front, printer_cfg, require


SCRIPT = Path(__file__).resolve().parents[1] / 'check.py'


@pytest.fixture
def check(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    return runpy.run_path(str(SCRIPT))['main']


def test_fresh_clone_needs_no_dependencies_and_writes_nothing(tmp_path):
    clone = tmp_path / 'chopper-autotune'
    shutil.copytree(SCRIPT.parent / 'chopper_autotune', clone / 'chopper_autotune',
                    ignore=shutil.ignore_patterns('__pycache__'))
    shutil.copy(SCRIPT, clone)
    files = set(tmp_path.rglob('*'))
    result = subprocess.run([sys.executable, '-S', str(clone / 'check.py'), '--offline'],
                            env={'HOME': str(tmp_path)}, cwd=tmp_path, check=True,
                            capture_output=True, text=True)
    assert 'No saved runs found' in result.stdout
    assert set(tmp_path.rglob('*')) == files


@pytest.mark.parametrize('source', SOURCES)
def test_report_distinguishes_explicit_defaults_without_sending_commands(
        check, source, tmp_path, monkeypatch, capsys):
    require(source)
    cfg = printer_cfg(driver='2240').replace('[tmc2240 stepper_x]\n', '''[tmc2240 stepper_x]
driver_TBL: 2
driver_TOFF: 5
interpolate: False
''')
    printer = klipper_front.FrontMoonraker(source, cfg)
    front = printer.front
    before = list(front.scripts)

    def get(path):
        if '?' not in path:
            return {}
        query = parse_qs(path.partition('?')[2])
        return {'status': front.status({k: fields[0].split(',') for k, fields in query.items()
                                        if k != 'mcu'})}

    monkeypatch.setattr(check_host, '_get', get)
    assert check(['--report', '--printer', '2']) == 0
    assert printer.files == {'printer.cfg': cfg}
    assert not printer.uploads and not printer.restarts
    assert front.scripts == before and not front.moves
    path, = tmp_path.glob('chopper-check-2-*.json')
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    report = json.loads(path.read_text())
    assert report['printer'] == 2
    x, y = report['host']['motors']
    assert {'tbl', 'toff', 'interpolate'} <= set(x['explicit'])
    assert x['settings']['toff'] == 5
    assert x['different_from_tuner_defaults'] == {'toff': 3, 'interpolate': True}
    assert 'toff' not in y['explicit']
    assert 'toff=5*' in capsys.readouterr().out


def scan(directory, axis):
    ds = dataset.Dataset.create(directory, dict(axis=axis, driver='2209', mode='find-speed',
                                               speeds=[52], iterations=1, klippy_socket='secret'))
    for direction in (1, -1):
        ds.append(dict(kind='speed', status='ok', speed=52, direction=direction, iteration=0,
                       score={'median_magnitude': 42}))


def test_a_resumed_scan_uses_the_same_write_time_as_save(check, tmp_path):
    base = dataset.RESULTS_HOME / 'datasets'
    resumed = base / '20261211_123456_speed_x'
    newer_name = base / '20261215_123456_speed_x'
    scan(resumed, 'x')
    scan(newer_name, 'x')
    os.utime(newer_name / 'measurements.jsonl', (1, 1))
    dataset.Dataset(resumed).append({'kind': 'speed', 'status': 'failed'})
    assert check(['--offline', '--report']) == 0
    path, = tmp_path.glob('chopper-check-*.json')
    run, = json.loads(path.read_text())['runs']
    assert run['quality']['failed'] == 1


def test_unavailable_moonraker_and_damaged_latest_run_do_not_hide_other_motor(
        check, monkeypatch, tmp_path, capsys):
    monkeypatch.setattr(check_host, '_get', lambda path: {})
    base = dataset.RESULTS_HOME / 'datasets'
    scan(base / '20261215_123456_speed_x', 'x')
    scan(base / '20261215_123457_speed_y', 'y')
    (base / '20261215_123458_speed_x').mkdir()
    (base / 'private').mkdir()
    assert check(['--report']) == 1
    out = capsys.readouterr().out
    assert 'No X/Y settings available' in out and 'Cannot check run' in out
    assert '123456' not in out
    path, = tmp_path.glob('chopper-check-*.json')
    b, error = json.loads(path.read_text())['runs']
    assert b['motor'] == 'B' and b['replay'] == 'complete'
    assert error == {'error': 'unreadable_dataset'}


def test_copied_dataset_excludes_local_host_paths_and_config(check, tmp_path, monkeypatch):
    monkeypatch.setattr(check_host, 'snapshot', lambda: pytest.fail('must stay offline'))
    directory = tmp_path / 'secret'
    scan(directory, 'x')
    for printer in (1, 2):
        assert check(['--dataset', str(directory), '--printer', str(printer), '--report']) == 0
    first, second = sorted(tmp_path.glob('chopper-check-*.json'))
    for number, path in enumerate([first, second], 1):
        content = path.read_text()
        assert 'secret' not in content and str(tmp_path) not in content
        report = json.loads(content)
        assert report['printer'] == number and 'host' not in report
        assert report['runs'][0]['motor'] == 'A'
