"""Stage 4 integration tests: read-only CHOPPER_STATUS and CHOPPER_TUNE DRY_RUN=1 on generic_cartesian."""
from __future__ import annotations

import errno
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import pytest

from chopper_autotune import (
    analyze,
    belts,
    cli,
    collect,
    current,
    dataset,
    demo,
    envelope,
    extruder,
    find_speed,
    klippy,
    moonraker,
    repeatability,
    resonance_map,
    review,
    summary,
    tune,
    verify,
)
import klipper_front
from test_generic_cartesian_sim import MASTER_PIN, VOSTOK9_CFG, _require_master_source
from test_klipper_front import SOURCES, printer_cfg, require
from test_rail import awd_cfg

REPO = Path(__file__).resolve().parents[1]
VOSTOK9_DISPLAY_CFG = VOSTOK9_CFG + '\n[respond]\n\n[display_status]\n'


def _bind_results_home(monkeypatch, home: Path) -> None:
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (home / 'datasets',))


def _bind_front(monkeypatch, mk: klipper_front.FrontMoonraker) -> None:
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout=600.0: mk)
    monkeypatch.setattr(moonraker, 'Moonraker', lambda url, timeout=600.0: mk)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', lambda path, *a, **kw: SimpleNamespace(
                connect=mk.front.connect))
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: '<front>')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', lambda url, timeout=600.0: mk)


def _snapshot_tree(root: Path) -> dict[str, tuple[bytes, int]]:
    if not root.exists():
        return {}
    out: dict[str, tuple[bytes, int]] = {}
    for path in sorted(root.rglob('*')):
        rel = str(path.relative_to(root))
        if path.is_file():
            out[rel] = (path.read_bytes(), path.stat().st_mtime_ns)
        elif path.is_dir():
            out[rel + '/'] = (b'', 0)
    return out


def _seed_results_home(home: Path) -> dict[str, tuple[bytes, int]]:
    home.mkdir(parents=True, exist_ok=True)
    (home / 'review.json').write_text(json.dumps({
        'id': '0123456789abcdef',
        'kind': 'extruder',
        'motors': 'E',
        'lines': ['E tuned at 6.0 mm/s'],
    }), encoding='utf-8')
    (home / 'state.json').write_text(json.dumps({'e': {'regs': {'toff': 4}}}), encoding='utf-8')
    (home / 'summary.html').write_text('<html>extruder summary</html>\n', encoding='utf-8')
    (home / 'tune.log').write_text('previous tune log\n', encoding='utf-8')
    ds_dir = home / 'datasets' / '20261229_120000_extruder'
    ds_dir.mkdir(parents=True, exist_ok=True)
    (ds_dir / 'manifest.json').write_text(json.dumps({
        'mode': 'extruder',
        'stepper': 'extruder',
        'driver': '2209',
        'cleanup_complete': True,
    }), encoding='utf-8')
    return _snapshot_tree(home)


def test_status_on_vostok9_shows_two_x_carriages_coupled_y_z_and_extruder(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk)

    assert cli.main(['status']) == 0
    out = capsys.readouterr().out

    assert 'Kinematics: generic_cartesian' in out
    assert 'X/Y tuning on generic_cartesian uses CARRIAGE=<name>' in out
    assert ('Drivers: [tmc5160 stepper motor_w]; [tmc5160 stepper motor_x]; '
            '[tmc5160 stepper motor_yl]; [tmc5160 stepper motor_yr]; '
            '[tmc5160 stepper motor_z]; E tmc2209 (extruder) [autotune_tmc]') in out
    # Two distinct X carriages, one coupled Y pair, plus Z and E.
    assert '[carriage xc]' in out and '[stepper motor_x]' in out
    assert '[dual_carriage wc]' in out and '[stepper motor_w]' in out and 'safe_distance 52' in out
    assert '[carriage ylc]' in out and '[extra_carriage yrc]' in out
    assert '[stepper motor_yl]' in out and '[stepper motor_yr]' in out
    assert '[carriage zc]' in out and '[stepper motor_z]' in out and '#138' in out
    assert 'PRIMARY' in out and 'INACTIVE' in out
    assert 'unverified' in out
    assert 'Motor E (extruder):' in out
    assert 'Saved runs: none yet. Preview without moving: CHOPPER_TUNE DRY_RUN=1' in out


def test_status_on_vostok9_executes_zero_gcode_and_leaves_results_home_untouched(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk)

    # 1. Absent RESULTS_HOME is not created.
    absent_home = tmp_path / 'absent-home'
    _bind_results_home(monkeypatch, absent_home)
    assert cli.main(['status']) == 0
    assert not absent_home.exists()

    # 2. Pre-populated RESULTS_HOME (review.json, state.json, summary.html, tune.log, dataset)
    #    is untouched byte-for-byte, 0 G-code runs, and all motors stay disabled.
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    assert cli.main(['status']) == 0
    capsys.readouterr()

    assert mk.front.scripts == []
    enable_state = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert all(enabled is False for enabled in enable_state.values())
    assert _snapshot_tree(seeded_home) == before


def test_status_surfaces_copy_mode_and_unconfirmed_section_case(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    assert mk.front.run('G28 X Y Z') is None
    assert mk.front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=COPY') is None
    mk.front.scripts.clear()

    # Simulate settings-only Moonraker (no configfile.config) while live dual_carriage is COPY.
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout=600.0: SimpleNamespace(
        settings=mk.settings,
        dual_carriage_status=mk.dual_carriage_status,
    ))
    assert cli.main(['status']) == 0
    out = capsys.readouterr().out

    assert mk.front.scripts == []
    assert 'COPY' in out
    assert 'configfile.config' in out


def test_tune_dry_run_on_vostok9_prints_established_missing_and_blocker_sections(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk)

    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    out = capsys.readouterr().out

    assert 'carriage:xc' in out
    assert 'dual_carriage:wc' in out
    assert 'carriage:ylc' in out
    assert out.index('carriage:xc') != out.index('dual_carriage:wc')
    assert 'Established from config:' in out
    assert 'Missing runtime / physical data:' in out
    assert 'Why motion is blocked:' in out
    assert '[stepper motor_x]' in out and '[tmc5160 stepper motor_x]' in out
    assert '[stepper motor_w]' in out and '[tmc5160 stepper motor_w]' in out
    assert '[stepper motor_yl]' in out and '[stepper motor_yr]' in out
    assert '-52..302 mm' in out and '-2..352 mm' in out and '0..300 mm' in out
    assert 'safe_distance 52' in out
    assert 'Current runtime snapshot' in out
    assert 'xc=PRIMARY' in out and 'wc=INACTIVE' in out
    assert 'registers 2/3/5/2' not in out
    assert '# In existing [tmc2209 extruder]' not in out
    assert 'stepper motor_z' in out and '#138' in out
    assert 'CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1' in out


def test_tune_dry_run_executes_zero_gcode_enables_zero_motors_and_touches_zero_files(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk)

    absent_home = tmp_path / 'absent-home'
    _bind_results_home(monkeypatch, absent_home)
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    assert not absent_home.exists()

    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    capsys.readouterr()

    assert mk.front.scripts == []
    enable_state = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert all(enabled is False for enabled in enable_state.values())
    assert _snapshot_tree(seeded_home) == before


def test_tune_dry_run_reports_copy_mirror_mixed_linkage_mismatch_and_explicit_motor_flag(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # 1. COPY mode + explicit MOTOR=A warning on Vostok-9.
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    assert mk.front.run('G28 X Y Z') is None
    assert mk.front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=MIRROR') is None
    mk.front.scripts.clear()
    _bind_front(monkeypatch, mk)

    assert cli.main(['tune', 'MOTOR=A', 'DRY_RUN=1']) == 0
    out_mirror = capsys.readouterr().out
    assert mk.front.scripts == []
    assert 'MOTOR=A' in out_mirror and 'stepper_x' in out_mirror
    assert 'MIRROR' in out_mirror

    # 2. Mixed CoreXY-style [stepper ...] carriages (xc+ylc, xc-ylc) with a microsteps mismatch.
    mixed_cfg = (
        VOSTOK9_CFG
        .replace('carriages: xc\n', 'carriages: xc+ylc\n', 1)
        .replace('carriages: ylc\n', 'carriages: xc-ylc\n', 1)
        .replace('[stepper motor_yl]\ncarriages: xc-ylc\nstep_pin: PF11\ndir_pin: PG3\n'
                 'enable_pin: !PG5\nmicrosteps: 16\n',
                 '[stepper motor_yl]\ncarriages: xc-ylc\nstep_pin: PF11\ndir_pin: PG3\n'
                 'enable_pin: !PG5\nmicrosteps: 32\n', 1)
    )
    mk_mixed = klipper_front.FrontMoonraker(source, mixed_cfg)
    _bind_front(monkeypatch, mk_mixed)
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    out_mixed = capsys.readouterr().out
    assert mk_mixed.front.scripts == []
    assert 'mixed:xc+ylc' in out_mixed
    assert 'coupled motors differ in microsteps' in out_mixed


def test_readonly_status_and_tune_dry_run_failures_never_send_gcode_or_invalidate_review(
        tmp_path, monkeypatch):
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)

    # Any attempt by announce_failure to open Klippy socket to send M118/M117 fails the test.
    monkeypatch.setattr(klippy, 'find_socket',
                        lambda explicit=None: pytest.fail('must not connect for failure G-code'))

    # 1. Invalid argument on status and tune DRY_RUN=1 without CHOPPER_SYNC.
    with pytest.raises(SystemExit):
        cli.main(['status', 'FOO=1'])
    with pytest.raises(SystemExit):
        cli.main(['tune', 'DRY_RUN=1', 'MOTOR=motor_x'])

    # 2. Both untagged OSError and tagged disk-write OSError during tune DRY_RUN=1 send 0 G-code
    #    and leave review.json and summary.html byte-for-byte untouched.
    monkeypatch.setattr(tune, 'run_tune',
                        lambda args: (_ for _ in ()).throw(
                            OSError(errno.ECONNRESET, 'socket read failed')))
    with pytest.raises(OSError):
        cli.main(['tune', 'DRY_RUN=1'])

    disk_err = OSError(errno.ENOSPC, 'No space left on device')
    disk_err._chopper_disk_write = str(seeded_home / 'state.json')
    monkeypatch.setattr(tune, 'run_tune', lambda args: (_ for _ in ()).throw(disk_err))
    with pytest.raises(SystemExit, match='Disk full'):
        cli.main(['tune', 'DRY_RUN=1'])

    assert _snapshot_tree(seeded_home) == before


@pytest.mark.parametrize('argv', [
    ['tune'],
    ['collect', 'SPEED=60'],
    ['find-speed'],
    ['map'],
    ['demo'],
    ['current'],
    ['envelope'],
    ['belts'],
    ['verify', 'MOTOR=A'],
    ['verify', 'MOTOR=A', 'REVIEW=0123456789abcdef'],
    ['repeatability', 'MOTOR=A', 'SPEED=60'],
    ['repeatability', 'MOTOR=A', 'SPEED=60', 'REVIEW=0123456789abcdef'],
])
def test_live_xy_commands_on_generic_cartesian_refuse_without_gcode_motion_or_wiping_review(
        argv, tmp_path, monkeypatch):
    source = _require_master_source()
    seeded_home = tmp_path / 'seeded-home'
    before = _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    # Detached mode (no CHOPPER_SYNC) with [respond] (M118) and [display_status] (M117) enabled.
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    mk = klipper_front.FrontMoonraker(source, VOSTOK9_DISPLAY_CFG)
    mk.front.console.clear()
    _bind_front(monkeypatch, mk)

    with pytest.raises(SystemExit, match='generic_cartesian') as exc:
        cli.main(argv)

    assert 'CHOPPER_EXTRUDER' not in str(exc.value)
    assert mk.front.scripts == []
    assert mk.front.console == []
    enable_state = mk.front.status({'stepper_enable': ['steppers']})['stepper_enable']['steppers']
    assert all(enabled is False for enabled in enable_state.values())
    assert _snapshot_tree(seeded_home) == before


def test_supported_corexy_tune_attempt_still_invalidates_review_and_announces_detached_failure(
        tmp_path, monkeypatch):
    require(SOURCES[-1])
    seeded_home = tmp_path / 'seeded-home'
    _seed_results_home(seeded_home)
    _bind_results_home(monkeypatch, seeded_home)
    mk = klipper_front.FrontMoonraker(SOURCES[-1], printer_cfg())
    _bind_front(monkeypatch, mk)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    monkeypatch.setattr(tune, 'scan',
                        lambda *a, **kw: (_ for _ in ()).throw(SystemExit('no accelerometer')))

    with pytest.raises(SystemExit, match='no accelerometer'):
        cli.main(['tune'])
    assert not (seeded_home / 'review.json').exists()
    assert any(script.startswith('M118 ') for script in mk.front.scripts)


def test_launcher_scripts_handle_vostok9_status_dry_run_and_refused_live_tune(tmp_path):
    _require_master_source()
    from chopper_autotune import jobs
    import time

    root = tmp_path / 'install'
    root.mkdir()
    for name in ('run.sh', 'status.sh', 'tune.sh'):
        shutil.copy(REPO / name, root / name)

    trace_dir = tmp_path / 'traces'
    trace_dir.mkdir()

    # Hermetic wrapper: blocks any real host AF_UNIX / TCP socket and binds every Klippy /
    # Moonraker entrypoint to FrontMoonraker(VOSTOK9_DISPLAY_CFG).
    driver_script = tmp_path / 'run_with_front.py'
    driver_script.write_text(
        'import json, os, socket, sys\n'
        'from pathlib import Path\n'
        'from types import SimpleNamespace\n'
        'def _forbid_host_sockets(self, address):\n'
        '    raise AssertionError(f"attempted host socket connection to {address!r}")\n'
        'socket.socket.connect = _forbid_host_sockets\n'
        f'sys.path[:0] = [{str(REPO)!r}, {str(REPO / "tests")!r}]\n'
        'import klipper_front\n'
        'from chopper_autotune import klippy, moonraker\n'
        f'from test_generic_cartesian_sim import MASTER_PIN, VOSTOK9_CFG\n'
        'cfg = VOSTOK9_CFG + "\\n[respond]\\n\\n[display_status]\\n"\n'
        'mk = klipper_front.FrontMoonraker(MASTER_PIN, cfg)\n'
        'klippy.SOCKET_CANDIDATES = ()\n'
        'klippy.find_socket = lambda explicit=None: "<front>"\n'
        'klippy.Klippy = lambda path, *a, **kw: SimpleNamespace(connect=mk.front.connect)\n'
        'moonraker.Moonraker = lambda url, timeout=600.0: mk\n'
        'from chopper_autotune import analyze, cli, tune\n'
        'analyze.Moonraker = moonraker.Moonraker\n'
        'tune.Klippy = klippy.Klippy\n'
        'tune.find_socket = klippy.find_socket\n'
        f'trace_file = Path({str(trace_dir)!r}) / f"run_{{os.getpid()}}.json"\n'
        'code = 0\n'
        'try:\n'
        '    code = cli.main()\n'
        'except SystemExit as exc:\n'
        '    if isinstance(exc.code, str):\n'
        '        print(exc.code, file=sys.stderr, flush=True)\n'
        '        code = 1\n'
        '    else:\n'
        '        code = 0 if exc.code is None else int(exc.code)\n'
        'finally:\n'
        '    trace_tmp = trace_file.with_suffix(".tmp")\n'
        '    with trace_tmp.open("w", encoding="utf-8") as fh:\n'
        '        if os.environ.get("CHOPPER_TRACE_WRITE_DELAY"):\n'
        '            import time as _t; _t.sleep(float(os.environ["CHOPPER_TRACE_WRITE_DELAY"]))\n'
        '        fh.write(json.dumps({"argv": sys.argv[1:], "scripts": mk.front.scripts}))\n'
        '    os.replace(trace_tmp, trace_file)\n'
        'raise SystemExit(code)\n',
        encoding='utf-8',
    )
    venv_bin = root / '.venv' / 'bin' / 'chopper-autotune'
    venv_bin.parent.mkdir(parents=True)
    venv_bin.write_text(f'#!/bin/bash\nexec "{sys.executable}" "{driver_script}" "$@"\n',
                        encoding='utf-8')
    venv_bin.chmod(0o755)
    if not shutil.which('setsid'):
        shim = tmp_path / 'setsid'
        shim.write_text('#!/bin/bash\nshift\nexec "$@"\n', encoding='utf-8')
        shim.chmod(0o755)
        path_env = str(tmp_path) + os.pathsep + os.environ['PATH']
    else:
        path_env = os.environ['PATH']
    env = dict(os.environ, HOME=str(tmp_path), PATH=path_env)

    status_res = subprocess.run(['bash', str(root / 'status.sh')], env=env,
                                capture_output=True, text=True, timeout=30)
    assert status_res.returncode == 0, status_res.stderr
    assert '[carriage xc]' in status_res.stdout and '[dual_carriage wc]' in status_res.stdout

    dry_res = subprocess.run(['bash', str(root / 'tune.sh'), 'DRY_RUN=1'], env=env,
                             capture_output=True, text=True, timeout=30)
    assert dry_res.returncode == 0, dry_res.stderr
    assert 'carriage:xc' in dry_res.stdout and 'dual_carriage:wc' in dry_res.stdout
    assert not (tmp_path / 'printer_data').exists()

    # Pre-seed an extruder review in ~/printer_data/config/chopper-autotune before live tune.sh.
    home = tmp_path / 'printer_data' / 'config' / 'chopper-autotune'
    seeded = _seed_results_home(home)
    delayed_env = dict(env, CHOPPER_TRACE_WRITE_DELAY='0.3')
    live_res = subprocess.run(['bash', str(root / 'tune.sh')], env=delayed_env,
                              capture_output=True, text=True, timeout=30)
    # Wait until the detached child finishes and atomically publishes run_<pid>.json.
    deadline = time.monotonic() + 10.0
    while (len(list(trace_dir.glob('run_*.json'))) < 3
           or jobs.active_job(home) is not None) and time.monotonic() < deadline:
        time.sleep(0.02)

    traces = [json.loads(p.read_text(encoding='utf-8')) for p in sorted(trace_dir.glob('run_*.json'))]
    assert len(traces) == 3
    assert all(t['scripts'] == [] for t in traces), traces
    assert (home / 'review.json').read_bytes() == seeded['review.json'][0]
    assert (home / 'summary.html').read_bytes() == seeded['summary.html'][0]
    log_text = (home / 'tune.log').read_text(encoding='utf-8')
    assert 'generic_cartesian' in log_text and 'CHOPPER_TUNE DRY_RUN=1' in log_text
    assert ('Log: ' + str(home / 'tune.log') in live_res.stdout
            or 'CHOPPER_TUNE DRY_RUN=1' in live_res.stdout)


def test_extruder_hints_check_supported_driver_and_never_suggest_bare_heating_command(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # 1. Supported [tmc2209 extruder] without autotune: only CHOPPER_EXTRUDER DRY_RUN=1 is suggested.
    no_auto_cfg = VOSTOK9_CFG.replace(
        '[autotune_tmc extruder]\nmotor: ldo-36sth20-1004ahg\nsg4_thrs: 10\n', '',
    )
    mk_no_auto = klipper_front.FrontMoonraker(source, no_auto_cfg)
    _bind_front(monkeypatch, mk_no_auto)
    assert cli.main(['status']) == 0
    st_no_auto = capsys.readouterr().out
    assert 'CHOPPER_EXTRUDER DRY_RUN=1' in st_no_auto
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    td_no_auto = capsys.readouterr().out
    assert 'CHOPPER_EXTRUDER DRY_RUN=1' in td_no_auto
    assert 'via CHOPPER_EXTRUDER ' not in td_no_auto

    # 2. [extruder] without any [tmcXXXX extruder]: never promise extruder tuning availability.
    no_tmc_e_cfg = (
        no_auto_cfg
        .replace('[tmc2209 extruder]\nuart_pin: PC5\nrun_current: 0.6\ninterpolate: True\n\n', '')
        .replace('[tmc2209 extruder]\nuart_pin: PC5\nrun_current: 0.6\ninterpolate: True\n', '')
    )
    mk_no_tmc_e = klipper_front.FrontMoonraker(source, no_tmc_e_cfg)
    _bind_front(monkeypatch, mk_no_tmc_e)
    assert cli.main(['status']) == 0
    st_no_tmc = capsys.readouterr().out
    assert 'supported via CHOPPER_EXTRUDER' not in st_no_tmc
    assert 'CHOPPER_EXTRUDER' not in st_no_tmc
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    td_no_tmc = capsys.readouterr().out
    assert 'extruder tuning is available' not in td_no_tmc
    assert 'CHOPPER_EXTRUDER' not in td_no_tmc
    assert 'has no TMC driver section' in td_no_tmc

    # 3. Case-colliding [tmc2209 extruder] + [tmc2209 Extruder]: never promise extruder tuning.
    raw_cfg, norm_settings = mk_no_auto.config_and_settings()
    colliding_raw = dict(raw_cfg)
    colliding_raw['tmc2209 Extruder'] = dict(raw_cfg['tmc2209 extruder'])
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout=600.0: SimpleNamespace(
        config_and_settings=lambda: (colliding_raw, norm_settings),
    ))
    assert cli.main(['status']) == 0
    st_collide = capsys.readouterr().out
    assert 'supported via CHOPPER_EXTRUDER' not in st_collide
    assert 'CHOPPER_EXTRUDER' not in st_collide


def test_idex_axis_only_dual_carriage_separates_config_role_from_live_snapshot(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    axis_only_dc_cfg = (
        VOSTOK9_CFG
        .replace('primary_carriage: xc\n', 'axis: x\n', 1)
        .replace('safe_distance: 52\n', '', 1)
    )
    mk = klipper_front.FrontMoonraker(source, axis_only_dc_cfg)
    kin = mk.front.toolhead.get_kinematics()
    assert kin.dc_carriages[0].get_primary_carriage() is None
    assert mk.front.run('G28 X Y Z') is None
    assert mk.front.run('SET_DUAL_CARRIAGE CARRIAGE=wc MODE=PRIMARY') is None
    mk.front.scripts.clear()
    _bind_front(monkeypatch, mk)

    assert cli.main(['status']) == 0
    st_out = capsys.readouterr().out
    assert mk.front.scripts == []
    assert 'primary: xc' not in st_out and 'primary_carriage: xc' not in st_out
    assert 'peer: xc' in st_out
    assert 'wc=PRIMARY' in st_out

    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    td_out = capsys.readouterr().out
    assert mk.front.scripts == []
    assert 'primary: xc' not in td_out and 'primary_carriage: xc' not in td_out
    assert 'peer: xc' in td_out
    # Live mode is in Current runtime snapshot, not inside Established from config.
    established_block = td_out.split('Established from config:', 1)[1].split('Missing runtime', 1)[0]
    assert 'Live dual_carriage status' not in established_block
    assert 'Current runtime snapshot' in td_out and 'wc=PRIMARY' in td_out
    assert 'registers 2/3/5/2' not in td_out


def test_extruder_dry_run_on_vostok9_and_classic_printers_remain_compatible(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # 1. CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1 still previews cleanly on Vostok-9.
    mk_vostok = klipper_front.FrontMoonraker(source, VOSTOK9_CFG)
    _bind_front(monkeypatch, mk_vostok)
    assert cli.main(['extruder', 'ALLOW_AUTOTUNE=1', 'DRY_RUN=1']) == 0
    ext_out = capsys.readouterr().out
    assert 'extruder' in ext_out.lower()
    assert mk_vostok.front.scripts == []

    # 2. Classic CoreXY and AWD printers keep A/B status and tune DRY_RUN=1 behavior.
    for cfg in (printer_cfg(), awd_cfg('voron-2209')):
        mk_classic = klipper_front.FrontMoonraker(source, cfg)
        _bind_front(monkeypatch, mk_classic)
        assert cli.main(['status']) == 0
        st_out = capsys.readouterr().out
        assert 'Drivers: A ' in st_out and 'B ' in st_out
        assert cli.main(['tune', 'DRY_RUN=1']) == 0
        td_out = capsys.readouterr().out
        assert '=== Motor A ===' in td_out and '=== Motor B ===' in td_out
        assert mk_classic.front.scripts == []
