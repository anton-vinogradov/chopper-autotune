"""Stage 5 end-to-end trial verification for Issue #246 (Vostok-9 generic_cartesian IDEX):
host_setup guard installation, full owner console workflow (Status -> DRY_RUN -> Extruder E ->
xc,ylc -> Verify -> manual Save across [include] -> wc -> Verify -> Save -> Analyze RECOMPUTE/APPLY ->
Demo -> Clean -> summary.html & privacy-preserving check.py --report -> Restore BACKUP & ALL
preserving Z), and out-of-scope command refusal."""
from __future__ import annotations

import configparser
import io
import json
import os
from pathlib import Path
import re
import runpy
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace
from urllib.parse import parse_qs

import pytest

from chopper_autotune import (
    analyze,
    check_host,
    cli,
    collect,
    dataset,
    host_setup,
    tmc,
)
import klipper_front
import test_klipper_contract
from test_generic_cartesian_persistence_ui import CHECK_SCRIPT, _two_peak_shake
from test_generic_cartesian_preview import _bind_front, _bind_results_home
from test_generic_cartesian_sim import VOSTOK9_CFG, _edit_cfg, _require_master_source


def _vostok9_multifile_trial_files() -> dict[str, str]:
    """Split a realistic two-sensor Vostok-9 IDEX config across printer.cfg, drivers_xy.cfg,
    and z_axis.cfg with pre-existing Z registers (driver_TOFF: 5, driver_HSTRT: 6),
    [force_move], [respond], [display_status], and [chopper_autotune_guard]."""
    base = _edit_cfg(
        VOSTOK9_CFG,
        renames={'adxl345': 'adxl345 Tool0'},
        updates={
            'adxl345 Tool1': {'cs_pin': 'PB12'},
            'resonance_tester': {
                'accel_chip': 'adxl345 Tool0',
            },
            'force_move': {'enable_force_move': 'True'},
            'chopper_autotune_guard': {},
            'respond': {},
            'display_status': {},
        },
    )
    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(base)
    assert parser.remove_section('autotune_tmc extruder')
    assert parser.remove_section('stepper motor_yr')
    assert parser.remove_section('tmc5160 stepper motor_yr')
    assert parser.remove_section('carriage zc')
    assert parser.remove_section('stepper motor_z')
    assert parser.remove_section('tmc5160 stepper motor_z')
    buf = io.StringIO()
    parser.write(buf)
    printer_cfg = (
        buf.getvalue().rstrip()
        + '\n\n[include drivers_xy.cfg]\n[include z_axis.cfg]\n'
    )
    drivers_xy_cfg = (
        '# Coupled right Y stepper in included file\n'
        '[stepper motor_yr]\n'
        'carriages: yrc\n'
        'step_pin: PG4\n'
        'dir_pin: PG15\n'
        'enable_pin: !PA0\n'
        'microsteps: 16\n'
        'rotation_distance: 40\n\n'
        '[tmc5160 stepper motor_yr]\n'
        'cs_pin: PC4\n'
        'run_current: 1.5\n'
        'interpolate: True\n'
    )
    z_axis_cfg = (
        '# Dedicated Z axis file that Chopper must never alter\n'
        '[carriage zc]\n'
        'axis: z\n'
        'endstop_pin: PG12\n'
        'position_min: -2\n'
        'position_endstop: 0\n'
        'position_max: 290\n\n'
        '[stepper motor_z]\n'
        'carriages: zc\n'
        'step_pin: PF9\n'
        'dir_pin: PF10\n'
        'enable_pin: !PG2\n'
        'microsteps: 16\n'
        'rotation_distance: 8\n\n'
        '[tmc5160 stepper motor_z]\n'
        'cs_pin: PC6\n'
        'run_current: 1.2\n'
        'interpolate: True\n'
        'driver_TOFF: 5\n'
        'driver_HSTRT: 6\n'
    )
    return {
        'printer.cfg': printer_cfg,
        'drivers_xy.cfg': drivers_xy_cfg,
        'z_axis.cfg': z_axis_cfg,
    }


def test_vostok9_host_install_links_guard_without_touching_user_includes_and_loads_live_instance_id(
        tmp_path, monkeypatch):
    source = _require_master_source()
    fake_home = tmp_path / 'host_home'
    monkeypatch.setenv('HOME', str(fake_home))
    monkeypatch.delenv('KLIPPY_DIR', raising=False)

    repo = fake_home / 'source'
    for folder in ('chopper_autotune', 'klipperscreen', '.venv'):
        (repo / folder).mkdir(parents=True)
    for name in (
        'chopper_autotune/host_setup.py',
        'klipperscreen/chopper.py',
        host_setup.MACROS,
        'gcode_shell_command.py',
        'chopper_autotune_guard.py',
    ):
        shutil.copyfile(host_setup.REPO / name, repo / name)
    (fake_home / 'chopper-autotune').symlink_to(repo)
    (fake_home / 'klipper/klippy/extras').mkdir(parents=True)
    (fake_home / 'KlipperScreen/panels').mkdir(parents=True)

    cfg_dir = fake_home / 'printer_data/config'
    cfg_dir.mkdir(parents=True)
    files = _vostok9_multifile_trial_files()
    # Start without explicit [chopper_autotune_guard] in printer.cfg: host_setup creates
    # chopper-autotune/chopper_autotune_guard.cfg and includes chopper_autotune.cfg.
    raw_printer = files['printer.cfg'].replace('[chopper_autotune_guard]\n\n', '').replace(
        '[chopper_autotune_guard]\n', ''
    )
    (cfg_dir / 'printer.cfg').write_text(raw_printer, encoding='utf-8')
    (cfg_dir / 'drivers_xy.cfg').write_text(files['drivers_xy.cfg'], encoding='utf-8')
    (cfg_dir / 'z_axis.cfg').write_text(files['z_axis.cfg'], encoding='utf-8')
    (cfg_dir / 'moonraker.conf').write_text('[server]\n', encoding='utf-8')

    done = subprocess.run(
        [sys.executable, str(repo / 'chopper_autotune/host_setup.py'), 'install'],
        env=dict(os.environ, HOME=str(fake_home)),
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert done.returncode == 0, (done.stdout, done.stderr)
    assert (fake_home / 'klipper/klippy/extras/chopper_autotune_guard.py').is_file()
    guard_cfg_path = cfg_dir / 'chopper-autotune/chopper_autotune_guard.cfg'
    assert guard_cfg_path.is_file()
    assert '[chopper_autotune_guard]' in guard_cfg_path.read_text(encoding='utf-8')
    assert (cfg_dir / 'drivers_xy.cfg').read_text(encoding='utf-8') == files['drivers_xy.cfg']
    assert (cfg_dir / 'z_axis.cfg').read_text(encoding='utf-8') == files['z_axis.cfg']

    # Boot FrontMoonraker with the generated guard include and verify live guard instance_id.
    boot_printer = (
        '[include chopper-autotune/chopper_autotune_guard.cfg]\n' + raw_printer
    )
    mk = klipper_front.FrontMoonraker(
        source,
        boot_printer,
        extra_files={
            'drivers_xy.cfg': files['drivers_xy.cfg'],
            'z_axis.cfg': files['z_axis.cfg'],
            'chopper-autotune/chopper_autotune_guard.cfg': guard_cfg_path.read_text(encoding='utf-8'),
        },
    )
    guard_st = mk.guard_status()
    assert isinstance(guard_st, dict)
    assert isinstance(guard_st.get('instance_id'), str) and len(guard_st['instance_id']) >= 16
    assert guard_st.get('generic_cartesian') is True
    assert guard_st.get('commands_intact') is True

    # Verify the exact [resonance_tester] and accelerometer sections from _vostok9_multifile_trial_files()
    # against pinned Klipper ce7002b's real extras/resonance_tester.py via test_klipper_contract.clean_capture.
    parsed_e2e = configparser.RawConfigParser(strict=False)
    parsed_e2e.optionxform = str
    parsed_e2e.read_string(files['printer.cfg'])
    tester_opts = {
        k: v for k, v in parsed_e2e.items('resonance_tester')
        if k != 'probe_points'
    }
    sensor_sections = [
        sec for sec in parsed_e2e.sections()
        if sec.split()[0].lower() in collect.ACCEL_SECTIONS
    ]
    assert sensor_sections == ['adxl345 Tool0', 'adxl345 Tool1']
    assert test_klipper_contract.clean_capture(
        source, tester_opts, sensor_sections, 'adxl345 Tool0', None, monkeypatch
    )
    sweep_cfg = test_klipper_contract.sweep_settings(tester_opts, sensor_sections)
    named_tool1 = test_klipper_contract.sweep_chip(
        SimpleNamespace(config_sections=lambda: list(sensor_sections)),
        sweep_cfg,
        'adxl345 Tool1',
    )
    assert test_klipper_contract.clean_capture(
        source,
        tester_opts,
        sensor_sections,
        'adxl345 Tool1',
        named_tool1,
        monkeypatch,
    )


def test_vostok9_full_owner_lifecycle_e_to_xy_idex_verify_save_demo_clean_report_and_restore_all(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    fake_user_home = tmp_path / 'owner_home'
    fake_user_home.mkdir()
    monkeypatch.setenv('HOME', str(fake_user_home))
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)
    from chopper_autotune import extruder as extruder_mod
    monkeypatch.setattr(extruder_mod, 'STATE', str(home / 'extruder.json'))

    init_files = _vostok9_multifile_trial_files()
    mk = klipper_front.FrontMoonraker(
        source,
        init_files['printer.cfg'],
        extra_files={
            'drivers_xy.cfg': init_files['drivers_xy.cfg'],
            'z_axis.cfg': init_files['z_axis.cfg'],
        },
    )

    def mount_and_configure_printer():
        mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
        mk.front.mount_sensor('adxl345 Tool1', ('wc',))
        _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    mount_and_configure_printer()
    _bind_front(monkeypatch, mk)

    orig_printer_cfg = mk.files['printer.cfg']
    orig_drivers_xy_cfg = mk.files['drivers_xy.cfg']
    orig_z_axis_cfg = mk.files['z_axis.cfg']

    def assert_z_untouched():
        assert mk.files['z_axis.cfg'] == orig_z_axis_cfg
        z_chop = mk.front.chips['tmc5160 stepper motor_z'].chopper()
        assert z_chop['toff'] == 5
        assert z_chop['hstrt'] == 6

    # Phase 0: CHOPPER_STATUS and CHOPPER_TUNE DRY_RUN=1 inspect groups with zero motion.
    assert cli.main(['status']) == 0
    status_out = capsys.readouterr().out
    assert 'Kinematics: generic_cartesian' in status_out
    assert '[carriage xc]' in status_out and '[dual_carriage wc]' in status_out
    assert '[carriage ylc]' in status_out and '[extra_carriage yrc]' in status_out
    assert '[carriage zc]' in status_out and '#138' in status_out

    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    dry_out = capsys.readouterr().out
    assert 'generic_cartesian preview (read-only: no motion, no G-code)' in dry_out
    assert '[carriage xc]' in dry_out and '[dual_carriage wc]' in dry_out and '[carriage ylc]' in dry_out
    assert mk.front.head_moves == [] and mk.front.moves == []

    # Phase 1: Real CHOPPER_EXTRUDER -> CHOPPER_SAVE MOTOR=E (Series Step 1).
    assert cli.main([
        'extruder', 'SPEED=5', 'TEMP=205',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'YES=1',
    ]) == 0
    ext_out = capsys.readouterr().out
    assert 'CHOPPER_SAVE MOTOR=E REVIEW=' in ext_out
    assert mk.front.printer.objects['extruder'].target_temp == 0.0
    assert mk.front.status({'stepper_enable': None})['stepper_enable']['steppers']['extruder'] is False
    e_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']

    assert cli.main(['save', 'MOTOR=E', f'REVIEW={e_tok}']) == 0
    capsys.readouterr()
    mount_and_configure_printer()
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4
    assert_z_untouched()

    # Home Z before X/Y tuning so we also verify Z stays homed and holding across X/Y runs.
    assert mk.front.run('G28 Z\nG90\nG1 Z15 F600') is None
    assert 'z' in mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']

    # Phase 2: Tune xc,ylc with raw storage enabled (NO_RAW=0) -> Verify xc & ylc -> manual Save (Series Step 2).
    assert cli.main([
        'tune', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=0',
    ]) == 0
    xy_tune_out = capsys.readouterr().out
    assert 'To save: CHOPPER_SAVE CARRIAGE=xc,ylc REVIEW=' in xy_tune_out
    xy_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']
    assert 'z' in mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    assert mk.front.status({'stepper_enable': None})['stepper_enable']['steppers']['stepper motor_z'] is True

    # Verify xc: omitting CHIP= on multi-carriage X axis refuses cleanly; explicit CHIP= succeeds.
    with pytest.raises(SystemExit, match=r'CHIP='):
        cli.main(['verify', 'CARRIAGE=xc'])
    capsys.readouterr()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    xc_ver_tok = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={xc_ver_tok}']) == 0
    assert 'Lower vibration' in capsys.readouterr().out

    # Verify ylc with explicit CHIP="adxl345 Tool0" (exact SETUP Step 7 command):
    assert cli.main(['verify', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0']) == 0
    ylc_ver_tok = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main(['verify', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0', f'REVIEW={ylc_ver_tok}']) == 0
    assert 'Lower vibration' in capsys.readouterr().out
    assert 'z' in mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']

    # Preview manual Save with DRY_RUN=1, then confirm Save across printer.cfg + drivers_xy.cfg!
    assert cli.main(['save', 'CARRIAGE=xc,ylc', 'DRY_RUN=1']) == 0
    capsys.readouterr()
    assert cli.main(['save', 'CARRIAGE=xc,ylc', f'REVIEW={xy_tok}']) == 0
    capsys.readouterr()
    mount_and_configure_printer()
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_yl'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['toff'] == 4
    assert 'driver_TOFF: 4' in mk.files['drivers_xy.cfg']
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4
    assert_z_untouched()

    # Phase 3: Tune dual carriage wc with Tool1 sensor -> Verify wc -> manual Save (Series Step 3).
    assert cli.main([
        'tune', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    wc_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']
    capsys.readouterr()

    assert cli.main(['verify', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1']) == 0
    wc_ver_tok = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main(['verify', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1', f'REVIEW={wc_ver_tok}']) == 0
    assert 'Lower vibration' in capsys.readouterr().out

    assert cli.main(['save', 'CARRIAGE=wc', f'REVIEW={wc_tok}']) == 0
    capsys.readouterr()
    mount_and_configure_printer()
    assert mk.front.chips['tmc5160 stepper motor_w'].chopper()['toff'] == 4
    assert_z_untouched()

    # Phase 4: Analyze RECOMPUTE=1 & APPLY=1, Demo (xc,ylc and wc REPORT=1) preserving Z,
    # Clean superseded raw.sqlite3, summary.html, and privacy-preserving check.py --report.
    assert cli.main(['analyze', 'CARRIAGE=xc', 'RECOMPUTE=1', 'NO_HTML=1']) == 0
    assert 'driver_TOFF: 4' in capsys.readouterr().out
    assert cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1']) == 0
    capsys.readouterr()

    assert mk.front.run('G28 Z\nG90\nG1 Z15 F600') is None
    mk.front.head_moves.clear()
    assert cli.main([
        'demo', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0',
        'ROUNDS=2', 'REPEATS=1', 'MEASURE_TIME=0.45',
    ]) == 0
    capsys.readouterr()
    assert cli.main([
        'demo', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
        'REPORT=1', 'ITERATIONS=2', 'MEASURE_TIME=0.45',
    ]) == 0
    capsys.readouterr()
    assert mk.front.head_moves
    assert all(
        m['start'][0] == pytest.approx(m['end'][0]) or m['start'][1] == pytest.approx(m['end'][1])
        for m in mk.front.head_moves
    )
    assert 'z' in mk.front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes']
    assert mk.front.status({'stepper_enable': None})['stepper_enable']['steppers']['stepper motor_z'] is True
    assert mk.front.chips['tmc5160 stepper motor_w'].chopper()['toff'] == 4
    assert_z_untouched()

    # Collect a newer raw-enabled run on xc (choosing TOFF=4,TPFD=5) and save it as Series Step 4
    # so the earlier xc raw.sqlite3 becomes superseded and eligible for CHOPPER_CLEAN.
    time.sleep(1.05)
    mk.front.shake = lambda _spd, ch: (
        220.0 if (ch.get('toff') == 4 and ch.get('tpfd') == 5) else 650.0
    )
    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SPEED=45', 'SEARCH=grid',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4:5',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=0', 'YES=1',
    ]) == 0
    xc2_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']
    capsys.readouterr()

    raw_before = sorted(p.parent.name for p in (home / 'datasets').glob('*/raw.sqlite3'))
    assert len(raw_before) >= 3  # first xc, first ylc (plus scans), second xc

    assert cli.main(['clean']) == 0
    clean_prev = capsys.readouterr().out
    clean_tok = re.search(r'REVIEW=([0-9a-f]{16})', clean_prev).group(1)
    assert cli.main(['clean', f'REVIEW={clean_tok}']) == 0
    capsys.readouterr()

    # Latest xc and ylc raw archives remain intact for RECOMPUTE=1, while older xc raw was cleaned!
    raw_after = sorted(p.parent.name for p in (home / 'datasets').glob('*/raw.sqlite3'))
    assert len(raw_after) < len(raw_before)
    assert cli.main(['analyze', 'CARRIAGE=xc', 'RECOMPUTE=1', 'NO_HTML=1']) == 0
    assert cli.main(['analyze', 'CARRIAGE=ylc', 'RECOMPUTE=1', 'NO_HTML=1']) == 0
    capsys.readouterr()

    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={xc2_tok}']) == 0
    capsys.readouterr()
    mount_and_configure_printer()
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['tpfd'] == 5

    # Check local summary.html and privacy-preserving check.py --report:
    summary_text = (home / 'summary.html').read_text(encoding='utf-8')
    assert '127.0.0.1' not in summary_text and '<front>' not in summary_text

    def query_host(path):
        if '?' not in path:
            return {}
        query = parse_qs(path.partition('?')[2])
        return {
            'status': mk.front.status({
                k: fields[0].split(',')
                for k, fields in query.items()
                if k != 'mcu'
            }),
        }

    monkeypatch.setattr(check_host, '_get', query_host)
    check_main = runpy.run_path(str(CHECK_SCRIPT))['main']
    monkeypatch.setitem(check_main.__globals__, 'RESULTS_HOME', home)
    assert check_main(['--report', '--printer', '9']) == 0
    chk_captured = capsys.readouterr()
    report_file, = fake_user_home.glob('chopper-check-9-*.json')
    report_text = report_file.read_text(encoding='utf-8')
    for custom_token in (
        'motor_x', 'motor_w', 'motor_yl', 'motor_yr', 'motor_z',
        'Tool0', 'Tool1', 'tool0', 'tool1',
        '"xc"', '"wc"', '"ylc"', '"yrc"', '"zc"',
        'carriage:xc', 'dual_carriage:wc', 'carriage:ylc',
    ):
        assert custom_token not in report_text
        assert custom_token not in chk_captured.out
    report_payload = json.loads(report_text)
    assert report_payload['host']['kinematics'] == 'generic_cartesian'
    assert report_payload['host']['warnings'] == []

    # Phase 5: CHOPPER_RESTORE BACKUP=1 undoes only the last step (xc TPFD 5 -> 4),
    # and CHOPPER_RESTORE ALL=1 rolls back the entire E -> xc,ylc -> wc -> xc series
    # across printer.cfg and drivers_xy.cfg while keeping z_axis.cfg byte-for-byte untouched!
    assert cli.main(['restore', 'BACKUP=1']) == 0
    capsys.readouterr()
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['tpfd'] == 4
    assert mk.front.chips['tmc5160 stepper motor_w'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_yl'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['toff'] == 4
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4
    assert_z_untouched()

    assert cli.main(['restore', 'ALL=1']) == 0
    all_prev_out = capsys.readouterr().out
    all_tok = re.search(r'REVIEW=([0-9a-f]{16})', all_prev_out).group(1)
    assert cli.main(['restore', 'ALL=1', f'REVIEW={all_tok}']) == 0
    capsys.readouterr()

    assert mk.files['printer.cfg'] == orig_printer_cfg
    assert mk.files['drivers_xy.cfg'] == orig_drivers_xy_cfg
    assert mk.files['z_axis.cfg'] == orig_z_axis_cfg
    for sec in (
        'tmc5160 stepper motor_x',
        'tmc5160 stepper motor_w',
        'tmc5160 stepper motor_yl',
        'tmc5160 stepper motor_yr',
    ):
        assert mk.front.chips[sec].chopper()['toff'] == tmc.KLIPPER_DEFAULT_TPFD.toff
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == tmc.DRIVERS['2209'].default.toff
    assert_z_untouched()


def test_vostok9_out_of_scope_commands_and_z_axis_refuse_cleanly_without_touching_printer(
        tmp_path, monkeypatch):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    init_files = _vostok9_multifile_trial_files()
    mk = klipper_front.FrontMoonraker(
        source,
        init_files['printer.cfg'],
        extra_files={
            'drivers_xy.cfg': init_files['drivers_xy.cfg'],
            'z_axis.cfg': init_files['z_axis.cfg'],
        },
    )
    _bind_front(monkeypatch, mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    refused_commands = [
        (['tune', 'CARRIAGE=zc'], r'Z-axis|#138'),
        (['collect', 'CARRIAGE=zc', 'SPEED=20'], r'Z-axis|#138'),
        (['find-speed', 'CARRIAGE=zc'], r'Z-axis|#138'),
        (['verify', 'CARRIAGE=zc'], r'Z-axis|#138'),
        (['save', 'CARRIAGE=zc', 'REVIEW=0123456789abcdef'], r'Z-axis|#138'),
        (['restore', 'DEFAULTS=1', 'CARRIAGE=zc'], r'Z-axis|#138'),
        (['tune', 'MOTOR=A'], r'CARRIAGE='),
        (['tune', 'MOTOR=B'], r'CARRIAGE='),
        (['belts'], r'generic_cartesian'),
        (['current'], r'generic_cartesian'),
        (['envelope'], r'generic_cartesian'),
        (['map'], r'generic_cartesian'),
        (['repeatability', 'MOTOR=A', 'SPEED=50'], r'generic_cartesian'),
        (['tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', 'SAVE=1'], r'SAVE=1'),
        (['analyze', 'CARRIAGE=xc', 'SAVE=1'], r'SAVE=1'),
        (['save', 'CARRIAGE=xc', 'AUDIBLE_KHZ=20'], r'AUDIBLE_KHZ'),
        (['restore', 'BACKUP=1', 'WHOLE_FILES=0123456789abcdef'], r'WHOLE_FILES'),
    ]
    for argv, pattern in refused_commands:
        with pytest.raises(SystemExit, match=pattern):
            cli.main(argv)

    assert mk.front.scripts == []
    assert mk.uploads == []
    assert mk.restarts == 0
    assert mk.files['printer.cfg'] == init_files['printer.cfg']
    assert mk.files['drivers_xy.cfg'] == init_files['drivers_xy.cfg']
    assert mk.files['z_axis.cfg'] == init_files['z_axis.cfg']


def test_vostok9_ambiguous_y_sensor_without_resonance_tester_requires_explicit_chip(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    files = _vostok9_multifile_trial_files()
    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(files['printer.cfg'])
    assert parser.remove_section('resonance_tester')
    buf = io.StringIO()
    parser.write(buf)
    no_tester_printer_cfg = (
        buf.getvalue().rstrip()
        + '\n\n[include drivers_xy.cfg]\n[include z_axis.cfg]\n'
    )

    mk = klipper_front.FrontMoonraker(
        source,
        no_tester_printer_cfg,
        extra_files={
            'drivers_xy.cfg': files['drivers_xy.cfg'],
            'z_axis.cfg': files['z_axis.cfg'],
        },
    )
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)
    _bind_front(monkeypatch, mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    # Without [resonance_tester], two accelerometer sections make single-carriage ylc ambiguous:
    with pytest.raises(SystemExit, match=r'CHIP='):
        cli.main(['tune', 'CARRIAGE=ylc'])
    assert mk.front.scripts == []

    assert cli.main([
        'tune', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    mk.front.scripts.clear()
    with pytest.raises(SystemExit, match=r'CHIP='):
        cli.main(['verify', 'CARRIAGE=ylc'])
    assert mk.front.scripts == []

    assert cli.main(['verify', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0']) == 0
    ver_tok = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    assert cli.main([
        'verify', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0', f'REVIEW={ver_tok}',
    ]) == 0
    assert 'Lower vibration' in capsys.readouterr().out
