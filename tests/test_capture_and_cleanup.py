"""Single-guarantee regression tests for capture retries, cleanup safety, and launcher edge cases."""
import argparse
import gzip
import hashlib
import importlib.util
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
from types import SimpleNamespace

import numpy as np
import pytest

from chopper_autotune import cli, collect, demo as demo_mod, host_setup, resonance_map as map_mod, tmc
from chopper_autotune.dataset import Dataset, valid_move
from conftest import parked_query


def _stream_samples(duration=1.0, rate=3200):
    t = np.linspace(0.0, duration, int(duration * rate))
    x = np.sin(2 * np.pi * 60.0 * t) * 500.0
    return t[-1], np.column_stack([t, x, np.zeros_like(t), np.zeros_like(t)])


def _fake_hw():
    kl = SimpleNamespace(
        overflows=0,
        buffer_sec=30.0,
        gcode=lambda script: None,
        request=parked_query,
        settings=lambda: {'force_move': {'enable_force_move': 'True'}},
    )
    return collect.Hardware(
        kl=kl, stepper='stepper_x', driver=tmc.DRIVERS['2209'],
        accel_chip='adxl345', kinematics='corexy', axis_span=200.0,
        center=(100.0, 100.0), max_accel=10000.0,
        baseline={'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0},
    )


def test_measure_move_retries_transient_overflow_and_succeeds(tmp_path, monkeypatch):
    hw = _fake_hw()
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'search', 'driver': '2209', 'axis': 'x'})
    calls = []

    def flaky_stream(hw_, script, duration, check=None):
        calls.append(script)
        if len(calls) == 1:
            hw_.kl.overflows += 1
        return _stream_samples(duration)

    monkeypatch.setattr(collect, 'capture_stream', flaky_stream)
    motion = collect.ForceMove(hw.kl, hw)
    motion.parker = lambda direction, travel: None
    args = SimpleNamespace(csv=False, trim=0.1, raw=False)
    record = {'id': 'm1', 'kind': 'move'}
    result = collect.measure_move(hw, ds, args, record, 60.0, 0.5, 40.0, 1, 1000.0, motion, attempts=2)
    assert len(calls) == 2
    assert valid_move(result)
    assert 'overflows' not in result['score']


def test_measure_move_records_overflow_when_final_attempt_overflows(tmp_path, monkeypatch):
    hw = _fake_hw()
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'search', 'driver': '2209', 'axis': 'x'})
    calls = []

    def always_overflows(hw_, script, duration, check=None):
        calls.append(script)
        hw_.kl.overflows += 1
        return _stream_samples(duration)

    monkeypatch.setattr(collect, 'capture_stream', always_overflows)
    motion = collect.ForceMove(hw.kl, hw)
    motion.parker = lambda direction, travel: None
    args = SimpleNamespace(csv=False, trim=0.1, raw=False)
    record = {'id': 'm1', 'kind': 'move'}
    result = collect.measure_move(hw, ds, args, record, 60.0, 0.5, 40.0, 1, 1000.0, motion, attempts=2)
    assert len(calls) == 2
    assert result['status'] == 'ok'
    assert result['score']['overflows'] == 1


def test_run_restore_defers_sigterm_until_cleanup_finishes(monkeypatch):
    previous = signal.getsignal(signal.SIGTERM)
    cli.install_sigterm_handler()
    executed = []
    monkeypatch.setattr(collect, 'rehome_unless_hot', lambda home: executed.append('rehomed'))

    def step1():
        collect.run_restore(lambda: os.kill(os.getpid(), signal.SIGTERM))
        executed.append('step1_finished')

    try:
        with pytest.raises(SystemExit) as exc:
            collect.run_restore(
                step1,
                lambda: executed.append('step2'),
                home=SimpleNamespace(),
                after=(lambda: executed.append('after'),),
            )
        assert exc.value.code == 143
        assert executed == ['step1_finished', 'step2', 'rehomed', 'after']
    finally:
        signal.signal(signal.SIGTERM, previous)


def test_forcemove_limit_respects_rail_margin_on_compact_bed():
    hw = _fake_hw()
    hw.axis_span = 80.0
    hw.center = (40.0, 40.0)
    rehomes = []
    parker = collect.make_parker(
        hw.kl, hw,
        guard=SimpleNamespace(check=lambda: None),
        rehome=lambda kl, hw_: rehomes.append(True),
    )
    motion = collect.ForceMove(hw.kl, hw)
    assert motion.limit == 30.0
    parker(1, motion.limit)
    assert rehomes == []


def test_capture_stream_rejects_window_exceeding_ring_buffer():
    scripts = []
    hw = _fake_hw()
    hw.kl.gcode = scripts.append
    with pytest.raises(ValueError, match='stream buffer'):
        collect.capture_stream(hw, 'G1 X100 F600', 31.0)
    assert scripts == []


def test_dataset_records_skips_invalid_utf8_and_non_object_json_lines(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'search'})
    first = {'id': 'a', 'kind': 'move', 'status': 'ok'}
    second = {'id': 'b', 'kind': 'move', 'status': 'ok'}
    ds.append(first)
    with ds.records_path.open('ab') as f:
        f.write(b'\xff\xfeinvalid_utf8\n123\n["list"]\n')
    ds.append(second)
    assert ds.records() == [first, second]


def test_dataset_open_raw_rejects_path_traversal_outside_dataset_root(tmp_path):
    outside = tmp_path / 'secret.csv.gz'
    with gzip.open(outside, 'wt') as out:
        out.write('#time,accel_x,accel_y,accel_z\n0,1,2,3\n')
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'search'})
    with pytest.raises(SystemExit, match='cannot read'):
        ds.open_raw({'id': 'm1', 'raw': '../secret.csv.gz'})


def test_resonance_map_abort_during_baseline_skips_confirm_home_registers_on_off_stepper(
        stub_printer, monkeypatch):
    monkeypatch.setattr(map_mod, 'measure_baseline',
                        lambda *args, **kwargs: (_ for _ in ()).throw(KeyboardInterrupt()))
    monkeypatch.setattr(map_mod, 'confirm_home_registers',
                        lambda *args: pytest.fail('confirmed registers before waking stepper'))
    args = cli.build_parser().parse_args(['map', '--yes', '--min-speed', '50', '--max-speed', '70'])
    with pytest.raises(KeyboardInterrupt):
        map_mod.resonance_map(stub_printer.kl(), args)


def test_showcase_together_releases_gantry_when_velocity_check_refuses_after_thermal_preflight(
        monkeypatch):
    released = []
    hw_x = _fake_hw()
    hw_y = _fake_hw()
    hw_y.stepper = 'stepper_y'
    tuned = {'tbl': 1, 'toff': 4, 'hstrt': 5, 'hend': 0}
    hw_x.baseline = dict(tuned)
    hw_y.baseline = dict(tuned)

    kl = SimpleNamespace(
        subscribe_accel=lambda chip: None,
        settings=lambda: {},
        gcode=lambda script: None,
    )
    monkeypatch.setattr(demo_mod, 'detect_hardware', lambda kl_, axis: hw_x if axis == 'x' else hw_y)
    monkeypatch.setattr(demo_mod, 'rail_of', lambda hw: hw)
    monkeypatch.setattr(demo_mod, 'report_motor_settings', lambda hw: {})
    monkeypatch.setattr(demo_mod, 'known_speed', lambda axis: 80)
    monkeypatch.setattr(demo_mod, 'refuse_if_printing', lambda kl_: None)
    monkeypatch.setattr(demo_mod, 'refuse_blind_z_hop', lambda kl_, settings: None)
    monkeypatch.setattr(demo_mod, 'Screen', lambda kl_, display: SimpleNamespace(tell=lambda line: None))
    monkeypatch.setattr(demo_mod, 'ThermalGuard',
                        lambda kl_, settings: SimpleNamespace(preflight=lambda: released.append('enabled')))
    monkeypatch.setattr(demo_mod, 'live_limits', lambda kl_: {'max_velocity': 300.0, 'max_accel': 5000.0})
    monkeypatch.setattr(demo_mod, 'check_xy_path',
                        lambda *args: (_ for _ in ()).throw(SystemExit('velocity limit too low')))
    monkeypatch.setattr(demo_mod, 'release_gantry', lambda kl_, cycle=False: released.append('released'),
                        raising=False)
    monkeypatch.setattr(collect, 'release_gantry', lambda kl_, cycle=False: released.append('released'))

    args = SimpleNamespace(default=None, accel=None, dry_run=False)
    with pytest.raises(SystemExit, match='velocity limit too low'):
        demo_mod.showcase_together(kl, args)
    assert released == ['enabled', 'released']


def test_run_demo_report_raises_refusal_when_all_motors_are_untuned(monkeypatch):
    kl = SimpleNamespace(
        connect=lambda: kl,
        close=lambda: None,
        settings=lambda: {},
    )
    monkeypatch.setattr(demo_mod, 'find_socket', lambda socket: 'sock')
    monkeypatch.setattr(demo_mod, 'Klippy', lambda path: kl)
    monkeypatch.setattr(demo_mod, 'refuse_multi_motor', lambda *args, **kwargs: None)
    monkeypatch.setattr(demo_mod, 'rail_twins', lambda *args: [])
    monkeypatch.setattr(demo_mod, 'rails_first', lambda kl_, settings, axes, mode: axes)
    monkeypatch.setattr(demo_mod, 'demo',
                        lambda kl_, args: (_ for _ in ()).throw(SystemExit('tune and save motor first')))
    args = argparse.Namespace(axis='xy', report=True, socket=None, speed=None, dry_run=True)
    with pytest.raises(SystemExit, match='tune and save motor first'):
        demo_mod.run_demo(args)


def test_run_sh_kills_hung_process_on_startup_timeout(tmp_path):
    repo = Path(__file__).resolve().parents[1]
    root = tmp_path / 'chopper-autotune'
    root.mkdir()
    run_sh = (repo / 'run.sh').read_text().replace('deadline=$((SECONDS + 15))', 'deadline=$((SECONDS + 2))')
    (root / 'run.sh').write_text(run_sh)
    (root / 'run.sh').chmod(0o755)
    shutil.copy(repo / 'tune.sh', root / 'tune.sh')

    pid_file = tmp_path / 'child.pid'
    binary = root / '.venv/bin/chopper-autotune'
    binary.parent.mkdir(parents=True)
    binary.write_text('#!/bin/bash\necho $$ > "%s"\nexec sleep 30\n' % pid_file)
    binary.chmod(0o755)

    env = dict(os.environ)
    env['HOME'] = str(tmp_path)
    if not shutil.which('setsid'):
        shim = tmp_path / 'setsid'
        shim.write_text('#!/bin/bash\nshift\nexec "$@"\n')
        shim.chmod(0o755)
        env['PATH'] = str(tmp_path) + os.pathsep + env['PATH']

    done = subprocess.run(['bash', str(root / 'tune.sh')], env=env,
                          capture_output=True, text=True, timeout=10)
    assert done.returncode == 1
    assert 'did not start in time' in done.stdout
    child_pid = int(pid_file.read_text().strip())
    deadline = time.monotonic() + 2.0
    alive = True
    while time.monotonic() < deadline:
        try:
            os.kill(child_pid, 0)
            time.sleep(0.05)
        except ProcessLookupError:
            alive = False
            break
    if alive:
        os.kill(child_pid, signal.SIGKILL)
    assert not alive


def test_gcode_shell_command_turns_unclosed_quote_into_gcode_error():
    repo = Path(__file__).resolve().parents[1]
    spec = importlib.util.spec_from_file_location('gcode_shell_command', repo / 'gcode_shell_command.py')
    gcode_shell_command = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gcode_shell_command)

    class FakeGCodeError(Exception):
        pass

    gcode = SimpleNamespace(
        register_mux_command=lambda *args, **kwargs: None,
        error=FakeGCodeError,
    )
    printer = SimpleNamespace(
        lookup_object=lambda name: gcode,
        get_reactor=lambda: None,
    )
    config = SimpleNamespace(
        get_name=lambda: 'gcode_shell_command chopper_tune',
        get_printer=lambda: printer,
        get=lambda key: '/bin/true',
        getfloat=lambda key, default, above=0.0: default,
        getboolean=lambda key, default: default,
    )
    cmd = gcode_shell_command.ShellCommand(config)
    with pytest.raises(FakeGCodeError, match='Error parsing parameters'):
        cmd.cmd_RUN_SHELL_COMMAND({'PARAMS': "DATASET='unclosed"})


def test_host_setup_recognizes_previous_v1_0_0_gcode_shell_command_hash():
    repo = Path(__file__).resolve().parents[1]
    assert '863505cd6c96319d69c8631e268edf2f53808917cf92e0921af81c8f6ef3a0c7' in host_setup.OLD_SHELLS
    current = hashlib.sha256((repo / 'gcode_shell_command.py').read_bytes()).hexdigest()
    assert current not in host_setup.OLD_SHELLS
