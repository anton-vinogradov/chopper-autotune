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

from chopper_autotune import __version__, check_host, dataset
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
    (clone / 'sqlite3.py').write_text("raise ImportError('no SQLite on this host')")
    files = set(tmp_path.rglob('*'))
    result = subprocess.run([sys.executable, '-S', str(clone / 'check.py'), '--offline'],
                            env={'HOME': str(tmp_path)}, cwd=tmp_path, check=True,
                            capture_output=True, text=True)
    assert 'No saved runs found' in result.stdout
    assert set(tmp_path.rglob('*')) == files


@pytest.mark.parametrize('command', [['tune', 'NO_RAW=0'], ['collect', 'SPEED=60'], ['map', 'RAW=1'],
                                      ['find-speed', 'RAW=1']])
def test_raw_storage_is_checked_before_measurements_start(monkeypatch, command):
    from chopper_autotune import cli
    monkeypatch.setitem(sys.modules, 'sqlite3', None)
    monkeypatch.setattr(cli, 'dispatch', lambda args: pytest.fail('started a raw measurement'))
    monkeypatch.setattr(cli, 'announce_failure', lambda *args: None)
    with pytest.raises(SystemExit, match='sqlite3'):
        cli.main(command)


@pytest.mark.parametrize('source', SOURCES)
def test_report_distinguishes_explicit_defaults_without_sending_commands(
        check, source, tmp_path, monkeypatch, capsys):
    require(source)
    cfg = printer_cfg(driver='2240').replace('[tmc2240 stepper_x]\n', '''[tmc2240 stepper_x]
driver_TBL: 2
driver_TOFF: 5
driver_SLOPE_CONTROL: 2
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
    assert {'tbl', 'toff', 'interpolate', 'slope_control'} <= set(x['explicit'])
    assert x['settings']['toff'] == 5
    assert x['settings']['slope_control'] == 2
    assert x['different_from_tuner_defaults'] == {'toff': 3, 'interpolate': True, 'slope_control': 0}
    assert y['settings']['slope_control'] == 0 and 'slope_control' not in y['explicit']
    assert 'toff' not in y['explicit']
    output = capsys.readouterr().out
    assert 'toff=5*' in output and 'slope_control=2*' in output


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


def save_speed_scan(directory, forward, reverse):
    speeds = list(range(20, 20 + len(forward)))
    ds = dataset.Dataset.create(directory, dict(axis='y', driver='2240', mode='find-speed',
                                                speeds=speeds, iterations=1))
    for speed, fwd, rev in zip(speeds, forward, reverse):
        for direction, value in ((1, fwd), (-1, rev)):
            ds.append(dict(kind='speed', status='ok', speed=speed, direction=direction,
                           iteration=0, score={'median_magnitude': value}))


def test_offline_scan_explains_the_extra_speed_in_the_console_and_report(check, tmp_path, capsys):
    forward = [100, 100, 100, 100, 100, 100, 1400, 3200, 1400, 100]
    reverse = [100, 240, 420, 240, 100, 100, 1400, 3200, 1400, 100]
    save_speed_scan(tmp_path, forward, reverse)
    assert check(['--dataset', str(tmp_path), '--report']) == 0
    path, = tmp_path.glob('chopper-check-*.json')
    run, = json.loads(path.read_text())['runs']
    low, high = run['checkpoints']
    assert low['speed'] == 22 and high['speed'] == run['recommended_speed'] == 27
    output = capsys.readouterr().out
    assert low['reason'] in output and 'reverse only' in output and 'uncertain' in output


def test_offline_check_warns_when_the_scan_only_yields_one_speed(check, tmp_path, capsys):
    values = [100, 200, 300, 200, 100]
    save_speed_scan(tmp_path, values, values)
    assert check(['--dataset', str(tmp_path)]) == 0
    assert 'One speed cannot show' in capsys.readouterr().out


def test_offline_check_shows_the_slope_recorded_during_the_scan(check, tmp_path, capsys):
    values = [100, 200, 300, 200, 100]
    save_speed_scan(tmp_path, values, values)
    ds = dataset.Dataset.open(tmp_path)
    ds.update_manifest(motor_settings={'stepper_y': {'slope_control': 2}})
    assert check(['--dataset', str(tmp_path), '--report']) == 0
    path, = tmp_path.glob('chopper-check-*.json')
    run, = json.loads(path.read_text())['runs']
    assert run['recorded']['motor_settings']['stepper_y']['slope_control'] == 2
    assert 'slope_control=2' in capsys.readouterr().out


def test_offline_report_replays_a_real_collect_final_by_speed(
        check, stub_printer, monkeypatch, tmp_path, capsys):
    from chopper_autotune import collect
    from chopper_autotune.cli import build_parser

    def signal(hw, ds, args, combo, speed, iteration, direction, *rest):
        if speed == 60:
            value = 5000 if combo.toff == 3 else 3000
        else:
            value = 1000 if combo.toff == 3 else 2000
        row = dict(id=collect.measurement_id(combo, speed, iteration, direction), kind='move',
                   status='ok', **combo.fields(), speed=speed, iteration=iteration,
                   direction=direction, score={'median_magnitude': value})
        ds.append(row)
        return row

    monkeypatch.setattr(collect, 'run_measurement', signal)
    args = build_parser().parse_args([
        'collect', '--axis', 'x', '--speed', '60:61', '--search', 'grid', '--iterations', '1',
        '--validate', '3', '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0', '--yes'])
    status, root = collect.collect(stub_printer.kl(), args)
    assert status == 0
    assert dataset.Dataset.open(root).manifest()['improvement'] == 1.2
    capsys.readouterr()
    assert check(['--dataset', str(root), '--report']) == 0
    output = capsys.readouterr().out
    assert 'Recorded winner: TBL=2 TOFF=4 HSTRT=5 HEND=0' in output
    assert '60 mm/s forward vs defaults: -40.0% mean (4 pairs)' in output
    assert '61 mm/s reverse vs defaults: +100.0% mean (4 pairs)' in output
    path, = tmp_path.glob('chopper-check-*.json')
    run, = json.loads(path.read_text())['runs']
    assert run['final_sets']['defaults']['toff'] == 3
    assert 'yours' not in run['final_sets']
    assert run['final_comparisons'][-1]['round_pct'] == [100] * 4


@pytest.mark.parametrize('explicit', [True, False])
def test_read_only_check_recalculates_verification_from_moves(check, tmp_path, capsys, explicit):
    from test_verification_report import CANDIDATE, ORIGINAL, measurements
    path = dataset.RESULTS_HOME / 'verification.json'
    dataset.save_json(path, dict(mode='verify', motor='B', driver='2240', rounds=4, moves=32,
                                 speeds=[25, 98], records=measurements(25, 98),
                                 original=ORIGINAL.fields(), candidate=CANDIDATE.fields(),
                                 motor_settings=dict(microsteps=16, interpolate=True, run_current=1.5),
                                 setup=dict(slope_control=2), live_run_current=1.49,
                                 outcome='keep', verdict='private text', sensor='private text'))
    args = ['--dataset', str(path)] if explicit else ['--offline']
    assert check(args + ['--report']) == 0
    output = capsys.readouterr().out
    assert 'Slope control: 2' in output and '25 mm/s reverse' in output
    content = next(tmp_path.glob('chopper-check-*.json')).read_text()
    assert 'private text' not in content + output
    data = json.loads(content)
    assert 'host' not in data
    report, = data['runs']
    assert report['outcome'] == 'lower' and report['motor'] == 'B'
    assert len(report['comparisons']) == 4 and 'records' not in report
    assert 'Range vs original 0.00% vs 0.00%' in output
    assert report['comparisons'][0]['repeatability']['selected']['count'] == 4


@pytest.mark.parametrize('resonance, ambiguous', [
    ({}, True), ({'accel_chip': 'adxl345 secret'}, False),
    ({'accel_chips': 'adxl345 secret, adxl345 second'}, True),
    ({'accel_chip_x': 'adxl345 secret', 'accel_chip_y': 'adxl345 second'}, False)
])
def test_check_warns_about_unsupported_motion_and_ambiguous_sensors(
        check, tmp_path, monkeypatch, capsys, resonance, ambiguous):
    settings = {'printer': {'kinematics': 'corexz'}, 'adxl345 secret': {}, 'adxl345 second': {},
                'resonance_tester': resonance}
    monkeypatch.setattr(check_host, '_get', lambda path: {'status': {'configfile': {'settings': settings}}})
    assert check(['--report']) == 0
    output = capsys.readouterr().out
    assert 'corexz' in output and 'not supported' in output
    assert ('Several accelerometers' in output) == ambiguous
    path, = tmp_path.glob('chopper-check-*.json')
    assert 'secret' not in output and 'secret' not in path.read_text()
    warnings = json.loads(path.read_text())['host']['warnings']
    expected = ['unsupported_corexz']
    if ambiguous:
        expected.append('ambiguous_accelerometer')
    assert sorted(warnings) == sorted(expected)


@pytest.mark.parametrize('toff, label', [(3, 'Klipper defaults'), (4, 'custom Demo baseline')])
def test_check_distinguishes_custom_demo_baselines(check, tmp_path, capsys, toff, label):
    from chopper_autotune import tmc
    from test_check_results import TUNED, write_run
    baseline = tmc.Chopper(2, toff, 5, 2, 4)
    rows = [dict(kind='move', status='ok', speed=60, **combo.fields(), direction=direction,
                 iteration=0, score=dict(median_magnitude=100))
            for combo in (baseline, TUNED) for direction in (1, -1)]
    write_run(tmp_path, dict(mode='demo', default=baseline.label(), tuned=TUNED.label(),
                             speed=60, rounds=1, repeats=1, report=True), rows)
    assert check(['--dataset', str(tmp_path)]) == 0
    assert '60 mm/s forward vs ' + label in capsys.readouterr().out


def test_host_only_stops_before_reading_any_runs(check, tmp_path, monkeypatch, capsys):
    def no_runs(*args):
        pytest.fail('installer tried to read saved runs')

    monkeypatch.setitem(check.__globals__, 'latest_runs', no_runs)
    monkeypatch.setattr(check_host, 'snapshot', lambda warn: {
        'os': dict(id='debian', version='13', arch='aarch64'), 'moonraker': 'test',
        'firmware': 'Klipper', 'mcu_versions': [], 'motors': check_host.UNKNOWN})
    assert check(['--host-only']) == 0
    assert 'Host: debian 13 (aarch64)' in capsys.readouterr().out
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('other', [['--report'], ['--offline'], ['--dataset', 'x'],
                                   ['--printer', '2'], ['--repeatability-history']])
def test_host_only_cannot_be_combined_with_report_options(check, other):
    with pytest.raises(SystemExit) as error:
        check(['--host-only', *other])
    assert error.value.code == 2


def test_tool_version_reports_git_revision_beyond_current_release_tag(tmp_path):
    tool_version = runpy.run_path(str(SCRIPT))['tool_version']
    repo = tmp_path / 'repo'
    repo.mkdir()
    subprocess.run(['git', 'init', '-q', str(repo)], check=True)
    subprocess.run(['git', '-C', str(repo), 'config', 'user.email', 'test@example.com'], check=True)
    subprocess.run(['git', '-C', str(repo), 'config', 'user.name', 'Test'], check=True)
    tracked = repo / 'tracked.txt'
    tracked.write_text('release\n')
    subprocess.run(['git', '-C', str(repo), 'add', 'tracked.txt'], check=True)
    subprocess.run(['git', '-C', str(repo), 'commit', '-q', '-m', 'release'], check=True)
    subprocess.run(['git', '-C', str(repo), 'tag', 'v' + __version__], check=True)
    tracked.write_text('post-release\n')
    subprocess.run(['git', '-C', str(repo), 'commit', '-q', '-am', 'next'], check=True)
    short = subprocess.check_output(['git', '-C', str(repo), 'rev-parse', '--short=7', 'HEAD'],
                                    text=True).strip()
    assert tool_version(repo) == f'v{__version__}-1-g{short}'
    tracked.write_text('dirty\n')
    assert tool_version(repo) == f'v{__version__}-1-g{short}-dirty'


def test_tool_version_ignores_parent_git_repository_when_unpacked_without_git(tmp_path):
    tool_version = runpy.run_path(str(SCRIPT))['tool_version']
    subprocess.run(['git', 'init', '-q', str(tmp_path)], check=True)
    subprocess.run(['git', '-C', str(tmp_path), 'config', 'user.email', 'test@example.com'], check=True)
    subprocess.run(['git', '-C', str(tmp_path), 'config', 'user.name', 'Test'], check=True)
    (tmp_path / 'parent.txt').write_text('parent\n')
    subprocess.run(['git', '-C', str(tmp_path), 'add', 'parent.txt'], check=True)
    subprocess.run(['git', '-C', str(tmp_path), 'commit', '-q', '-m', 'parent'], check=True)
    subprocess.run(['git', '-C', str(tmp_path), 'tag', 'v' + __version__], check=True)
    (tmp_path / 'parent.txt').write_text('dirty\n')
    unpacked = tmp_path / 'chopper-autotune'
    unpacked.mkdir()
    assert tool_version(unpacked) == __version__
