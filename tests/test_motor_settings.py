"""Motor settings come from Klipper's loaded config, including each driver on a rail."""

import pytest

import klipper_front
from chopper_autotune import collect, demo
from chopper_autotune.dataset import Dataset
from test_klipper_front import SOURCES, assert_clean, awd_cfg, printer_cfg, require, run_tool
from test_single_motor_scripts import RUNS


@pytest.fixture(params=SOURCES)
def source(request, monkeypatch):
    require(request.param)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    return request.param


@pytest.mark.parametrize('case', ['collect', 'find-speed', 'demo'])
def test_each_driver_has_its_own_settings(source, tmp_path, monkeypatch, capsys, case):
    cfg = awd_cfg('voron-2209').replace('uart_pin:', 'driver_TOFF: 4\nuart_pin:')
    first, twin = cfg.split('[tmc2209 stepper_x1]')
    cfg = first + '[tmc2209 stepper_x1]' + twin.replace(
        'run_current: 0.8', 'run_current: 0.7\ninterpolate: False', 1)
    front = klipper_front.Front(source, cfg)
    tool, argv = RUNS[case]
    monkeypatch.setattr(demo, 'default_dataset_root', lambda stamp: tmp_path)
    run_tool(front, tool, argv if case == 'demo' else argv + ['--dataset', str(tmp_path)])
    assert_clean(front)
    assert Dataset.open(tmp_path).manifest()['motor_settings'] == {
        'stepper_x': {'run_current': 0.8, 'microsteps': 16, 'interpolate': True},
        'stepper_x1': {'run_current': 0.7, 'microsteps': 16, 'interpolate': False}}
    log = capsys.readouterr().out
    assert 'stepper_x1: run_current=0.7, microsteps=16, interpolate=False' in log
    assert 'Klipper settings for stepper_y' not in log


@pytest.mark.parametrize('case, stepper, key, old', [
    ('collect', 'stepper_x1', 'run_current', 0.6),
    ('find-speed', 'stepper_x', 'microsteps', 32),
    ('map', 'stepper_x', 'interpolate', False)])
def test_resume_refuses_changed_settings_before_homing(source, tmp_path, case, stepper, key, old):
    cfg = awd_cfg('voron-2209') if case == 'collect' else printer_cfg()
    front = klipper_front.Front(source, cfg)
    tool, argv = RUNS[case]
    argv = argv + ['--dataset', str(tmp_path)]
    run_tool(front, tool, argv)
    assert_clean(front)
    ds = Dataset.open(tmp_path)
    settings = ds.manifest()['motor_settings']
    settings[stepper][key] = old
    ds.update_manifest(motor_settings=settings)
    before = ds.manifest()
    other = klipper_front.Front(source, cfg)
    with pytest.raises(SystemExit, match=stepper + ' ' + key):
        run_tool(other, tool, argv)
    assert not (other.homings or other.moves or other.head_moves)
    assert ds.manifest() == before


@pytest.mark.parametrize('case', ['collect', 'find-speed', 'map'])
def test_slope_change_stops_resume_before_homing(source, tmp_path, capsys, case):
    cfg = printer_cfg(driver='2240').replace(
        'uart_pin: P30', 'uart_pin: P30\ndriver_SLOPE_CONTROL: 2')
    tool, argv = RUNS[case]
    argv = argv + ['--dataset', str(tmp_path)]
    front = klipper_front.Front(source, cfg)
    run_tool(front, tool, argv)
    assert_clean(front)
    ds = Dataset.open(tmp_path)
    before = ds.manifest()
    assert before['motor_settings']['stepper_x']['slope_control'] == 2
    assert 'slope_control=2' in capsys.readouterr().out
    changed = cfg.replace('driver_SLOPE_CONTROL: 2', 'driver_SLOPE_CONTROL: 3')
    other = klipper_front.Front(source, changed)
    with pytest.raises(SystemExit, match='stepper_x slope_control was 2, now 3'):
        run_tool(other, tool, argv)
    assert not (other.homings or other.moves or other.head_moves)
    assert ds.manifest() == before


@pytest.mark.parametrize('case', ['collect', 'find-speed', 'map'])
def test_a_resume_does_not_assign_current_settings_to_old_measurements(source, tmp_path, case):
    tool, argv = RUNS[case]
    mode = {'find-speed': 'find-speed', 'map': 'resonance-map'}.get(case)
    manifest = {'mode': mode, 'stepper': 'stepper_x', 'axis': 'x'}
    if case == 'find-speed':
        manifest.update(driver='2209', iterations=1, speeds=list(range(30, 91, 10)))
    ds = Dataset.create(tmp_path, manifest)
    front = klipper_front.Front(source, printer_cfg())
    run_tool(front, tool, argv + ['--dataset', str(tmp_path)])
    assert_clean(front)
    assert front.moves and 'motor_settings' not in ds.manifest()


def test_missing_slope_is_not_replaced_by_the_default_on_resume(capsys):
    old = {'motor_settings': {'stepper_x': {'microsteps': 16}}}
    collect.check_motor_settings(old, {'stepper_x': {'slope_control': 0}})
    assert 'slope_control' in capsys.readouterr().out
    assert 'slope_control' not in old['motor_settings']['stepper_x']


def test_a_driver_without_slope_control_cannot_resume_a_tmc2240_run():
    old = {'motor_settings': {'stepper_x': {'slope_control': 2}}}
    with pytest.raises(SystemExit, match='Cannot confirm slope_control for stepper_x'):
        collect.check_motor_settings(old, {'stepper_x': {'microsteps': 16}})


def test_slope_is_recorded_separately_for_each_driver_on_a_rail(source, tmp_path):
    cfg = awd_cfg('voron-2209').replace('tmc2209', 'tmc2240').replace(
        'sense_resistor: 0.110', 'rref: 12000')
    cfg = cfg.replace('[tmc2240 stepper_x1]', '[tmc2240 stepper_x1]\ndriver_SLOPE_CONTROL: 3')
    tool, argv = RUNS['find-speed']
    front = klipper_front.Front(source, cfg)
    run_tool(front, tool, argv + ['--dataset', str(tmp_path)])
    assert_clean(front)
    recorded = Dataset.open(tmp_path).manifest()['motor_settings']
    assert recorded['stepper_x']['slope_control'] == 0
    assert recorded['stepper_x1']['slope_control'] == 3
