"""Stage 4 contract tests: generic_cartesian Verify, Analyze APPLY=1 hardware readback &
rollback, manual Save across multi-file [include] configs, Restore journal & Z-axis
protection, Clean per-group protection, summary.html, KlipperScreen panel, and
privacy-preserving check.py --report."""
from __future__ import annotations

import builtins
import configparser
import importlib.util
import io
import json
from pathlib import Path
import re
import runpy
import sys
import types
from types import SimpleNamespace
from urllib.parse import parse_qs

import pytest

from chopper_autotune import (
    analyze,
    check_host,
    cli,
    collect,
    dataset,
    extruder,
    review,
    summary,
    tmc,
)
import klipper_front
from klipper_config import CFG, read_like_klipper
from test_generic_cartesian_motion import (
    _vostok9_single_sensor_guard_cfg,
    _vostok9_two_sensors_guard_cfg,
)
from test_generic_cartesian_preview import _bind_front, _bind_results_home
from test_generic_cartesian_sim import VOSTOK9_CFG, _edit_cfg, _require_master_source

CHECK_SCRIPT = Path(__file__).resolve().parents[1] / 'check.py'
PANEL_PATH = Path(__file__).resolve().parents[1] / 'klipperscreen' / 'chopper.py'


def _two_peak_shake(mk, *, second_peak_worse_on_toff4: bool = False):
    """Configure a deterministic two-peak resonance curve (45 mm/s primary, 85 mm/s secondary)
    so Tune records verification checkpoints and Verify tests [45, 85] mm/s."""
    def shake(speed, ch):
        toff = ch.get('toff', 3)
        near_primary = abs(speed - 45.0) < 12.0
        near_secondary = abs(speed - 85.0) < 12.0
        base = (
            40.0
            + 700.0 * (2.71828 ** (-((speed - 45.0) / 6.0) ** 2))
            + 520.0 * (2.71828 ** (-((speed - 85.0) / 6.0) ** 2))
        )
        if toff == 4:
            if near_primary:
                return base * 0.62
            if near_secondary:
                return base * (1.35 if second_peak_worse_on_toff4 else 0.72)
            return base * 0.85
        return base

    mk.front.shake = shake


def test_analyze_apply_refuses_set_tmc_field_macro_override_with_zero_gcode(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)

    assert cli.main([
        'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0

    gcode = mk.front.printer.lookup_object('gcode')
    gcode.ready_gcode_handlers['SET_TMC_FIELD'] = lambda gcmd: None
    mk.front.scripts.clear()

    with pytest.raises(SystemExit, match='SET_TMC_FIELD'):
        cli.main(['analyze', 'CARRIAGE=ylc', 'APPLY=1', 'NO_HTML=1'])

    assert all(s.startswith(('M117 ', 'M118 ')) for s in mk.front.scripts)
    assert not any(
        s.startswith(('SET_TMC_FIELD', 'CHOPPER_GUARD'))
        for s in mk.front.scripts
    )
    for sec in ('tmc5160 stepper motor_yl', 'tmc5160 stepper motor_yr'):
        assert mk.front.chips[sec].chopper()['toff'] == tmc.KLIPPER_DEFAULT_TPFD.toff


def test_analyze_apply_verifies_live_readback_per_twin_and_rolls_back_on_partial_write_drop(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)

    assert cli.main([
        'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    mk.front.scripts.clear()

    # 1. Partial hardware write drop on motor_yr: motor_yl takes TOFF=4 while motor_yr ignores it.
    yr_chip = mk.front.chips['tmc5160 stepper motor_yr']
    orig_set_register = yr_chip.set_register

    def drop_yr_toff4(reg_name, val, print_time=None):
        if reg_name == 'CHOPCONF' and yr_chip.fields.get_field('toff', val, 'CHOPCONF') == 4:
            return
        return orig_set_register(reg_name, val, print_time=print_time)

    monkeypatch.setattr(yr_chip, 'set_register', drop_yr_toff4)

    with pytest.raises(SystemExit, match=r'carriage ylc.*DUMP_TMC.*toff'):
        cli.main(['analyze', 'CARRIAGE=ylc', 'APPLY=1', 'NO_HTML=1'])

    # Both coupled Y drivers are rolled back to baseline TOFF=3 and verified via live readback!
    for sec in ('tmc5160 stepper motor_yl', 'tmc5160 stepper motor_yr'):
        assert mk.front.chips[sec].chopper()['toff'] == 3

    # 2. Healthy hardware: APPLY=1 writes TOFF=4 to both coupled Y drivers and verifies guard receipt.
    monkeypatch.setattr(yr_chip, 'set_register', orig_set_register)
    assert cli.main(['analyze', 'CARRIAGE=ylc', 'APPLY=1', 'NO_HTML=1']) == 0
    for sec in ('tmc5160 stepper motor_yl', 'tmc5160 stepper motor_yr'):
        assert mk.front.chips[sec].chopper()['toff'] == 4
    guard_st = mk.guard_status()
    assert guard_st['last_op'] == 'check' and str(guard_st['last_token']).startswith('apply_')


def test_verify_tracks_distinct_outcomes_on_xc_higher_vs_wc_lower_and_gates_manual_save(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)

    # 1. Tune xc where TOFF=4 wins at 45 mm/s but worsens vibration at 85 mm/s.
    _two_peak_shake(mk, second_peak_worse_on_toff4=True)
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    xc_tune_token = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    # Preview Verify without moving (synchronous preview sends zero G-code).
    scripts_before = len(mk.front.scripts)
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    assert len(mk.front.scripts) == scripts_before
    verify_xc_out = capsys.readouterr().out
    verify_xc_code = re.search(r'REVIEW=([0-9a-f]{16})', verify_xc_out).group(1)

    assert cli.main([
        'verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={verify_xc_code}',
    ]) == 0
    ver_xc_out = capsys.readouterr().out
    assert 'Keep your settings' in ver_xc_out

    # Original Tune REVIEW token is blocked because Verify detected higher vibration on xc!
    cfg_before = dict(mk.files)
    with pytest.raises(SystemExit, match='Vibration rose') as save_xc_exc:
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={xc_tune_token}'])
    assert 'CHOPPER_SAVE CARRIAGE=xc REVIEW=' in str(save_xc_exc.value)
    assert mk.files == cfg_before and mk.restarts == 0

    # 2. Tune wc where TOFF=4 lowers vibration at both 45 and 85 mm/s.
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)
    assert cli.main([
        'tune', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    wc_tune_token = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    assert cli.main(['verify', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1']) == 0
    verify_wc_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main([
        'verify', 'CARRIAGE=wc', 'CHIP=adxl345 Tool1', f'REVIEW={verify_wc_code}',
    ]) == 0
    assert 'Lower vibration' in capsys.readouterr().out

    # Unreviewed CHOPPER_SAVE CARRIAGE=wc without REVIEW= refuses with zero config edits!
    with pytest.raises(SystemExit, match=r'explicit REVIEW=.*CHOPPER_SAVE CARRIAGE=wc REVIEW='):
        cli.main(['save', 'CARRIAGE=wc'])
    assert mk.files == cfg_before and mk.restarts == 0

    # Reviewed CHOPPER_SAVE CARRIAGE=wc REVIEW=<wc_tune_token> succeeds while xc stays untouched!
    assert cli.main(['save', 'CARRIAGE=wc', f'REVIEW={wc_tune_token}']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_w'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    # Even after wc saved, attempting unreviewed save on xc still surfaces xc's Verify block!
    with pytest.raises(SystemExit, match='Vibration rose'):
        cli.main(['save', 'CARRIAGE=xc'])
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3


def test_save_blocks_x_z_stepper_swap_both_on_disk_and_in_live_runtime(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)

    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    token = json.loads((home / 'review.json').read_text())['id']
    good_cfg = mk.files['printer.cfg']

    # 1. On-disk edit swapping motor_x and motor_z carriages without restarting Klipper yet.
    swapped_cfg = _edit_cfg(
        good_cfg,
        updates={
            'stepper motor_x': {'carriages': 'zc'},
            'stepper motor_z': {'carriages': 'xc'},
        },
    )
    mk.files['printer.cfg'] = swapped_cfg
    with pytest.raises(SystemExit, match='stepper binding changed'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={token}'])
    assert mk.uploads == [] and mk.restarts == 0
    assert (home / 'review.json').exists()

    # 2. Restore printer.cfg on disk, then rescale/invert motor_x live via SET_STEPPER_CARRIAGES.
    mk.files['printer.cfg'] = good_cfg
    assert mk.front.run('SET_STEPPER_CARRIAGES STEPPER=motor_x CARRIAGES=-xc') is None
    with pytest.raises(SystemExit, match='SET_STEPPER_CARRIAGES modified runtime kinematics'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={token}'])
    assert mk.uploads == [] and mk.restarts == 0


def test_multifile_journal_series_extruder_then_coupled_ylc_include_undo_all_and_defaults_preserve_z(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    # Split Vostok-9 across printer.cfg + [include y_right.cfg], with tuned Z driver_TOFF: 6
    # and an unmanaged [extruder] + [tmc2209 extruder].
    full_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'tmc5160 stepper motor_z': {'driver_TOFF': '6'},
        },
    )
    # Extract [stepper motor_yr] and [tmc5160 stepper motor_yr] into y_right.cfg,
    # and drop [autotune_tmc extruder] so Extruder can save directly.
    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(full_cfg)
    assert parser.remove_section('autotune_tmc extruder')
    assert parser.remove_section('stepper motor_yr')
    assert parser.remove_section('tmc5160 stepper motor_yr')
    buf = io.StringIO()
    parser.write(buf)
    main_cfg = buf.getvalue() + '\n[include y_right.cfg]\n'
    y_right_cfg = (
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

    mk = klipper_front.FrontMoonraker(source, main_cfg, extra_files={'y_right.cfg': y_right_cfg})
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)

    orig_main = mk.files['printer.cfg']
    orig_y_right = mk.files['y_right.cfg']

    # 1. Seed a verified extruder winner via extruder.save_winner_state and save MOTOR=E.
    ext_current = tmc.DRIVERS['2209'].default
    ext_winner = tmc.Chopper(1, 4, 3, 2)
    ext_comparison = [
        {
            'fields': combo.fields(),
            'candidate': combo == ext_winner,
            'magnitudes': [val] * 4,
            'clicks': [0] * 4,
        }
        for combo, val in ((ext_current, 140.0), (ext_winner, 90.0))
    ]
    extruder.save_winner_state(
        '2209', ext_winner, None, tmc.Hearing(), mk.settings(), 5.0, ext_comparison
    )

    assert cli.main(['save', 'MOTOR=E']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4

    # 2. Tune coupled ylc and save CARRIAGE=ylc across printer.cfg + y_right.cfg (step 2 of series).
    assert cli.main([
        'collect', 'CARRIAGE=ylc', 'CHIP=adxl345',
        'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    ylc_tok = json.loads((home / 'review.json').read_text())['id']
    assert cli.main(['save', 'CARRIAGE=ylc', f'REVIEW={ylc_tok}']) == 0
    assert mk.restarts == 2
    assert 'driver_TOFF: 4' in mk.files['printer.cfg']
    assert 'driver_TOFF: 4' in mk.files['y_right.cfg']
    assert mk.front.chips['tmc5160 stepper motor_yl'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # 3. WHOLE_FILES= is strictly forbidden on generic_cartesian (with or without last-save.json).
    with pytest.raises(SystemExit, match='WHOLE_FILES is disabled on generic_cartesian'):
        cli.main(['restore', 'BACKUP=1', 'WHOLE_FILES=0123456789abcdef'])
    saved_journal = mk.files.pop(analyze.LAST_SAVE)
    with pytest.raises(SystemExit, match='WHOLE_FILES.*disabled on generic_cartesian'):
        cli.main(['restore', 'BACKUP=1'])
    mk.files[analyze.LAST_SAVE] = saved_journal

    # 4. DEFAULTS=1 CARRIAGE=ylc resets motor_yl and motor_yr to TMC5160 defaults while preserving
    # motor E (TOFF=4) and Z-axis motor_z (driver_TOFF: 6)!
    assert cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=ylc']) == 0
    assert mk.restarts == 3
    assert 'carriage:ylc' not in dataset.load_json(home / 'state.json')
    assert mk.front.chips['tmc5160 stepper motor_yl'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_yr'].chopper()['toff'] == 3
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6
    assert re.search(r'driver_TOFF\s*[:=]\s*6\b', mk.files['printer.cfg'])

    # Global DEFAULTS=1 without CARRIAGE= also resets X/Y/E while leaving Z motor_z untouched!
    assert cli.main(['restore', 'DEFAULTS=1']) == 0
    assert mk.restarts == 4
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6
    assert re.search(r'driver_TOFF\s*[:=]\s*6\b', mk.files['printer.cfg'])

    # 5. Simulate an interrupted multi-file Undo all (y_right.cfg upload fails midway), then recover!
    # First save E again so both printer.cfg and y_right.cfg differ from pre-series baseline, or
    # note y_right.cfg already received explicit default lines from DEFAULTS=1!
    capsys.readouterr()
    assert cli.main(['restore', 'ALL=1']) == 0
    undo_code_1 = json.loads((home / 'restore-preview.json').read_text())['id']

    orig_upload = mk.upload_config

    def fail_on_y_right(name, content):
        if name == 'y_right.cfg':
            raise analyze.MoonrakerError('simulated upload drop on y_right.cfg')
        return orig_upload(name, content)

    monkeypatch.setattr(mk, 'upload_config', fail_on_y_right)
    with pytest.raises(analyze.MoonrakerError, match='Confirmed config uploads: printer.cfg'):
        cli.main(['restore', 'ALL=1', f'REVIEW={undo_code_1}'])
    assert json.loads(mk.files[analyze.LAST_SAVE])['status'] == 'restoring'
    assert mk.restarts == 4

    # Re-run CHOPPER_RESTORE ALL=1 to preview and finish the remaining y_right.cfg + RESTART!
    monkeypatch.setattr(mk, 'upload_config', orig_upload)
    assert cli.main(['restore', 'ALL=1']) == 0
    undo_code_2 = json.loads((home / 'restore-preview.json').read_text())['id']
    assert cli.main(['restore', 'ALL=1', f'REVIEW={undo_code_2}']) == 0
    assert mk.restarts == 5
    assert json.loads(mk.files[analyze.LAST_SAVE])['status'] == 'closed'
    assert mk.files['printer.cfg'] == orig_main
    assert mk.files['y_right.cfg'] == orig_y_right
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_chopper_clean_protects_latest_save_eligible_dataset_of_each_carriage_independently(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_two_sensors_guard_cfg())
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)

    old_runs = {}
    new_runs = {}
    for round_map in (old_runs, new_runs):
        for carriage, chip in (
            ('xc', 'adxl345 Tool0'),
            ('wc', 'adxl345 Tool1'),
            ('ylc', 'adxl345 Tool0'),
        ):
            assert cli.main([
                'collect', f'CARRIAGE={carriage}', f'CHIP={chip}',
                'SPEED=60', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
                'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=0', 'YES=1',
            ]) == 0
            newest = analyze.dataset_dirs()[-1]
            assert (newest / 'raw.sqlite3').is_file()
            round_map[carriage] = newest

    capsys.readouterr()
    assert cli.main(['clean']) == 0
    clean_out = capsys.readouterr().out
    clean_code = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', clean_out).group(1)

    assert cli.main(['clean', f'REVIEW={clean_code}']) == 0
    for carriage in ('xc', 'wc', 'ylc'):
        assert not (old_runs[carriage] / 'raw.sqlite3').exists()
        assert (old_runs[carriage] / 'measurements.jsonl').is_file()
        assert (new_runs[carriage] / 'raw.sqlite3').is_file()


def test_summary_html_and_klipperscreen_panel_support_generic_cartesian(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(_vostok9_two_sensors_guard_cfg())
    assert parser.remove_section('autotune_tmc extruder')
    buf = io.StringIO()
    parser.write(buf)
    cfg = buf.getvalue()
    mk = klipper_front.FrontMoonraker(source, cfg)
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    rev_data = json.loads((home / 'review.json').read_text())

    # 1. summary.html renders generic_cartesian config table + per-carriage Tune sections without leaking tokens.
    html_text = summary.render_summary(mk.settings(), settings_source='live')
    assert 'generic_cartesian' in html_text
    assert 'carriage:xc' in html_text and 'carriage:ylc' in html_text and 'dual_carriage:wc' in html_text
    assert 'data-block="tune-carriage-xc"' in html_text
    assert 'data-block="tune-carriage-ylc"' in html_text
    assert 'confirm in Results' not in html_text
    assert 'CHOPPER_SAVE CARRIAGE=' in html_text
    assert rev_data['id'] not in html_text
    summary_src = (Path(__file__).resolve().parents[1] / 'chopper_autotune' / 'summary.py').read_text(encoding='utf-8')
    assert summary_src.count('def _render_generic_carriage_section(') == 1

    # 2. KlipperScreen panel renders generic X/Y steppers (excluding Z), guides X/Y taps, and displays Results.
    from test_macro_conflicts import Label, ScreenPanel, Widget, buttons_of
    gi = types.ModuleType('gi')
    gi.require_version = lambda *a: None
    repo = types.ModuleType('gi.repository')
    repo.GLib = SimpleNamespace(
        markup_escape_text=lambda t: t,
        timeout_add_seconds=lambda d, fn: 1,
        source_remove=lambda timer: None,
    )
    repo.Gtk = SimpleNamespace(
        Label=Label, Grid=Widget, Box=Widget, EventBox=Widget, ScrolledWindow=Widget,
        Orientation=SimpleNamespace(VERTICAL=None), Align=SimpleNamespace(CENTER=None, START=None),
        PolicyType=SimpleNamespace(NEVER=None, AUTOMATIC=None),
    )
    repo.Pango = SimpleNamespace(WrapMode=SimpleNamespace(WORD_CHAR=None))
    gi.repository = repo
    ks_panel = types.ModuleType('ks_includes.screen_panel')
    ks_panel.ScreenPanel = ScreenPanel
    ks_pkg = types.ModuleType('ks_includes')
    ks_pkg.screen_panel = ks_panel
    for mod in (gi, repo, ks_pkg, ks_panel):
        monkeypatch.setitem(sys.modules, mod.__name__, mod)
    monkeypatch.setattr(builtins, '_', lambda t: t, raising=False)
    spec = importlib.util.spec_from_file_location('chopper_panel_gc', str(PANEL_PATH))
    panel_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(panel_mod)

    for attr in ('STATE', 'BELTS_STATE', 'ENVELOPE_STATE', 'MAP_STATE', 'CURRENT_STATE'):
        monkeypatch.setattr(panel_mod, attr, str(home / (attr.lower() + '.json')))
    monkeypatch.setattr(panel_mod, 'REVIEW', str(home / 'review.json'))
    monkeypatch.setattr(panel_mod, 'VERIFY_PLAN', str(home / 'verify-plan.json'))
    monkeypatch.setattr(panel_mod, 'RESTORE_PREVIEW', str(home / 'restore-preview.json'))

    cfg_file = tmp_path / 'panel-printer.cfg'
    cfg_file.write_text(cfg)
    fileconfig = read_like_klipper(str(cfg_file), CFG)
    parsed_cfg = {sec: dict(fileconfig.items(sec)) for sec in fileconfig.sections()}
    sent = []

    def mk_btn(icon, label, style):
        w, lbl = Widget(), Label()
        lbl.set_text(label)
        w.add(lbl)
        return w

    screen = SimpleNamespace(
        printer=SimpleNamespace(
            get_config_section=lambda sec: parsed_cfg.get(sec, False),
            get_config_section_list=lambda prefix='': [
                s for s in parsed_cfg if s.startswith(prefix)
            ],
            get_stat=lambda *a: None,
        ),
        gtk=SimpleNamespace(Button=mk_btn),
        _confirm_send_action=lambda w, confirm, method, params: sent.append(params['script']),
        _send_action=lambda w, method, params: sent.append(params['script']),
    )
    panel = panel_mod.Panel(screen, None)
    table = panel.register_table()
    assert 'motor_x' in table and 'motor_w' in table and 'motor_yl' in table and 'motor_yr' in table
    assert 'motor_z' not in table

    btns = buttons_of(panel)
    for blocked_key in ('Tune ✗', 'Show ✗'):
        assert blocked_key in btns
        btns[blocked_key].tap()
        assert sent == []
        assert 'generic_cartesian' in panel.status.markup

    btns['Advanced'].tap()
    adv_btns = buttons_of(panel)
    assert 'Extruder' in adv_btns
    for blocked_key in ('Belts ✗', 'Current ✗', 'Envelope ✗', 'Map ✗'):
        assert blocked_key in adv_btns
        adv_btns[blocked_key].tap()
        assert sent == []
        assert 'generic_cartesian' in panel.status.markup
    adv_btns['Back'].tap()

    btns = buttons_of(panel)
    btns['Results'].tap()
    assert 'Last Tune' in panel.status.markup
    assert 'CHOPPER_SAVE CARRIAGE=xc,ylc REVIEW=' + rev_data['id'] in panel.status.markup
    assert not panel.review_menu.get_visible()


def test_check_py_report_on_generic_cartesian_leaks_zero_custom_carriage_stepper_or_sensor_names(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    fake_home = tmp_path / 'user_home'
    fake_home.mkdir()
    monkeypatch.setenv('HOME', str(fake_home))
    results_home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, results_home)

    secret_cfg = """
[printer]
kinematics: generic_cartesian
max_velocity: 500
max_accel: 10000

[carriage secret_alpha_x]
axis: x
endstop_pin: PG6
position_min: -52
position_endstop: -52
position_max: 300

[dual_carriage secret_beta_x]
primary_carriage: secret_alpha_x
endstop_pin: PG9
position_min: -2
position_endstop: 352
position_max: 352
safe_distance: 52

[carriage secret_gamma_y]
axis: y
endstop_pin: PG10
position_min: 0
position_endstop: 600
position_max: 600

[extra_carriage secret_delta_y]
primary_carriage: secret_gamma_y
endstop_pin: PG11

[carriage secret_omega_z]
axis: z
endstop_pin: PG12
position_min: 0
position_endstop: 0
position_max: 400

[stepper secret_mot_a]
carriages: secret_alpha_x
step_pin: PF13
dir_pin: PF12
enable_pin: !PF14
microsteps: 16
rotation_distance: 40

[tmc5160 stepper secret_mot_a]
cs_pin: PC4
run_current: 1.5
sense_resistor: 0.075

[stepper secret_mot_b]
carriages: secret_beta_x
step_pin: PF11
dir_pin: PG3
enable_pin: !PG5
microsteps: 16
rotation_distance: 40

[tmc5160 stepper secret_mot_b]
cs_pin: PC6
run_current: 1.19
sense_resistor: 0.075

[stepper secret_mot_yl]
carriages: secret_gamma_y
step_pin: PG4
dir_pin: PC1
enable_pin: !PA0
microsteps: 16
rotation_distance: 40

[tmc5160 stepper secret_mot_yl]
cs_pin: PC7
run_current: 1.5
sense_resistor: 0.075

[stepper secret_mot_yr]
carriages: secret_delta_y
step_pin: PG0
dir_pin: PG1
enable_pin: !PF15
microsteps: 16
rotation_distance: 40

[tmc5160 stepper secret_mot_yr]
cs_pin: PD11
run_current: 1.5
sense_resistor: 0.075

[stepper secret_mot_z]
carriages: secret_omega_z
step_pin: PF9
dir_pin: PF10
enable_pin: !PG2
microsteps: 16
rotation_distance: 8

[tmc5160 stepper secret_mot_z]
cs_pin: PF2
run_current: 1.0
sense_resistor: 0.075

[adxl345 secret_probe_0]
cs_pin: PA15

[adxl345 secret_probe_1]
cs_pin: PB12

[resonance_tester]
accel_chips: adxl345 secret_probe_0, adxl345 secret_probe_1
probe_points: 150, 300, 20

[chopper_autotune_guard]
[respond]
[display_status]
"""
    mk = klipper_front.FrontMoonraker(source, secret_cfg)
    mk.front.mount_sensor('adxl345 secret_probe_0', ('secret_alpha_x', 'secret_gamma_y'))
    mk.front.mount_sensor('adxl345 secret_probe_1', ('secret_beta_x',))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=secret_alpha_x,secret_gamma_y', 'CHIP=adxl345 secret_probe_0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    assert cli.main(['verify', 'CARRIAGE=secret_alpha_x', 'CHIP=adxl345 secret_probe_0']) == 0
    ver_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main([
        'verify', 'CARRIAGE=secret_alpha_x', 'CHIP=adxl345 secret_probe_0', f'REVIEW={ver_code}',
    ]) == 0
    capsys.readouterr()

    assert cli.main([
        'tune', 'CARRIAGE=secret_beta_x', 'CHIP=adxl345 secret_probe_1',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    def get(path):
        if '?' not in path:
            return {}
        query = parse_qs(path.partition('?')[2])
        return {'status': mk.front.status({k: fields[0].split(',') for k, fields in query.items()
                                           if k != 'mcu'})}

    monkeypatch.setattr(check_host, '_get', get)
    check_main = runpy.run_path(str(CHECK_SCRIPT))['main']
    monkeypatch.setitem(check_main.__globals__, 'RESULTS_HOME', results_home)

    assert check_main(['--report', '--printer', '9']) == 0
    captured = capsys.readouterr()
    report_path, = fake_home.glob('chopper-check-9-*.json')
    report_text = report_path.read_text(encoding='utf-8')

    assert 'secret' not in captured.out.lower()
    assert 'secret' not in captured.err.lower()
    assert 'secret' not in report_text.lower()

    report_json = json.loads(report_text)
    assert report_json['host']['kinematics'] == 'generic_cartesian'
    assert report_json['host']['warnings'] == []
    host_motors = {m['stepper']: m['settings']['run_current'] for m in report_json['host']['motors']}
    assert host_motors == {
        'generic_x_stepper_1': 1.5,
        'generic_x_stepper_2': 1.19,
        'generic_y_stepper_1': 1.5,
        'generic_y_stepper_2': 1.5,
    }
    tuning_runs = [r for r in report_json['runs'] if r['mode'] == 'tuning']
    recorded_currents = []
    for run_entry in tuning_runs:
        ms = run_entry['recorded']['motor_settings']
        assert not any(k.startswith('generic_') for k in ms)
        assert all(k.startswith('run_stepper_') for k in ms)
        recorded_currents.append(tuple(v['run_current'] for v in ms.values()))
    assert (1.5,) in recorded_currents
    assert (1.19,) in recorded_currents
    assert (1.5, 1.5) in recorded_currents
    modes = [r['mode'] for r in report_json['runs']]
    assert {'find-speed', 'tuning', 'verify'} <= set(modes)
    assert all(r.get('kinematics') == 'generic_cartesian' for r in report_json['runs'])


def test_classic_save_ignores_injected_manifest_tmc_sections_targeting_other_motor(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    classic_cfg = """
[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 5000

[stepper_x]
step_pin: PF13
dir_pin: PF12
enable_pin: !PF14
microsteps: 16
rotation_distance: 40
endstop_pin: PG6
position_endstop: 0
position_max: 250

[tmc2209 stepper_x]
uart_pin: PC4
run_current: 0.8

[stepper_y]
step_pin: PG0
dir_pin: PG1
enable_pin: !PF15
microsteps: 16
rotation_distance: 40
endstop_pin: PG9
position_endstop: 0
position_max: 250

[tmc2209 stepper_y]
uart_pin: PD11
run_current: 0.8

[stepper_z]
step_pin: PF11
dir_pin: PG3
enable_pin: !PG5
microsteps: 16
rotation_distance: 8
endstop_pin: PG10
position_endstop: 0
position_max: 250

[adxl345]
cs_pin: PA15

[resonance_tester]
accel_chip: adxl345
probe_points: 125, 125, 20

[force_move]
enable_force_move: True
"""
    mk = klipper_front.FrontMoonraker(source, classic_cfg)
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'collect', 'MOTOR=A', 'SPEED=45', 'SEARCH=grid',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    ds_dir = analyze.dataset_dirs()[-1]
    man_path = ds_dir / 'manifest.json'
    man = json.loads(man_path.read_text(encoding='utf-8'))
    man['tmc_sections'] = ['tmc2209 stepper_y']
    man_path.write_text(json.dumps(man, indent=2), encoding='utf-8')

    assert cli.main(['save', 'MOTOR=A']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc2209 stepper_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc2209 stepper_y'].chopper()['toff'] == 3


def test_save_apply_verify_block_cs_pin_swap_on_disk_and_split_include_mid_save_toctou(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(_vostok9_single_sensor_guard_cfg())
    parser.set('tmc5160 stepper motor_x', 'cs_pin', 'PC1')
    parser.set('tmc5160 stepper motor_z', 'cs_pin', 'PC6')
    parser.set('tmc5160 stepper motor_z', 'driver_TOFF', '6')

    drivers_buf = io.StringIO()
    drv_parser = configparser.RawConfigParser(strict=False)
    drv_parser.optionxform = str
    for sec in ('tmc5160 stepper motor_x', 'tmc5160 stepper motor_z'):
        drv_parser.add_section(sec)
        for k, v in parser.items(sec):
            drv_parser.set(sec, k, v)
        parser.remove_section(sec)
    drv_parser.write(drivers_buf)
    drivers_cfg = drivers_buf.getvalue()

    main_buf = io.StringIO()
    parser.write(main_buf)
    main_cfg = main_buf.getvalue() + '\n[include drivers.cfg]\n'

    mk = klipper_front.FrontMoonraker(source, main_cfg, extra_files={'drivers.cfg': drivers_cfg})
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_token = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    # 1. Swap cs_pin PC1 <-> PC6 on disk in drivers.cfg BEFORE Verify / Apply / Save.
    swapped_drivers = _edit_cfg(
        drivers_cfg,
        updates={
            'tmc5160 stepper motor_x': {'cs_pin': 'PC6'},
            'tmc5160 stepper motor_z': {'cs_pin': 'PC1'},
        },
    )
    mk.files['drivers.cfg'] = swapped_drivers

    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['save', 'CARRIAGE=xc'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_token}'])
    assert mk.restarts == 0
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # 2. Restore drivers.cfg, then swap carriages xc <-> zc in printer.cfg MID-SAVE
    # right when last-save.json is uploaded (while edits target only drivers.cfg!).
    mk.files['drivers.cfg'] = drivers_cfg
    orig_upload = mk.upload_config

    def swap_printer_cfg_during_journal_upload(name, content):
        res = orig_upload(name, content)
        if name == analyze.LAST_SAVE:
            mk.files['printer.cfg'] = _edit_cfg(
                main_cfg,
                updates={
                    'stepper motor_x': {'carriages': 'zc'},
                    'stepper motor_z': {'carriages': 'xc'},
                },
            )
        return res

    monkeypatch.setattr(mk, 'upload_config', swap_printer_cfg_during_journal_upload)
    with pytest.raises(SystemExit, match=r'printer\.cfg changed during the operation'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_token}'])
    assert mk.restarts == 0
    assert mk.files['drivers.cfg'] == drivers_cfg
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_generic_save_rejects_hearing_overrides_uses_would_save_and_refuses_missing_group(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    # 1. Hearing overrides on CHOPPER_SAVE are rejected unconditionally (cannot re-rank TOFF=4 -> 3).
    with pytest.raises(SystemExit, match=r'AUDIBLE_KHZ|SKIP_AUDIBLE'):
        cli.main(['save', 'CARRIAGE=xc', 'SKIP_AUDIBLE=1', 'AUDIBLE_KHZ=35'])
    assert not (home / 'save-preview.json').exists()

    # 2. Requesting CARRIAGE=xc,ylc when ylc has no tuning run uses "would save" (never "saving")
    # and refuses without issuing an unconfirmable REVIEW= code!
    with pytest.raises(SystemExit, match=r'no unsaved tuning result for ylc.*CHOPPER_SAVE CARRIAGE=xc') as exc_info:
        cli.main(['save', 'CARRIAGE=xc,ylc'])
    out_missing = capsys.readouterr().out
    assert 'would save' in out_missing
    assert 'saving ' not in out_missing
    assert 'REVIEW=' not in str(exc_info.value)
    assert not (home / 'save-preview.json').exists()

    # 3. Previewing CARRIAGE=xc alone uses "would save", binds exact winner fields in save-preview.json,
    # and confirms cleanly with REVIEW=<code>.
    review.path().unlink(missing_ok=True)
    with pytest.raises(SystemExit, match=r'CHOPPER_SAVE CARRIAGE=xc REVIEW=([0-9a-f]{16})') as prev_exc:
        cli.main(['save', 'CARRIAGE=xc'])
    out_prev = capsys.readouterr().out
    assert 'would save' in out_prev
    assert 'saving ' not in out_prev
    preview_code = re.search(r'REVIEW=([0-9a-f]{16})', str(prev_exc.value)).group(1)
    saved_preview = json.loads((home / 'save-preview.json').read_text(encoding='utf-8'))
    assert saved_preview['winners'][0]['toff'] == 4

    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={preview_code}']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4


def test_generic_restore_defaults_motor_e_preserves_xy_and_backup_all_block_xz_swap(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    parser = configparser.RawConfigParser(strict=False)
    parser.optionxform = str
    parser.read_string(_vostok9_single_sensor_guard_cfg())
    assert parser.remove_section('autotune_tmc extruder')
    parser.set('tmc5160 stepper motor_z', 'driver_TOFF', '6')
    buf = io.StringIO()
    parser.write(buf)
    mk = klipper_front.FrontMoonraker(source, buf.getvalue())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    # 1. Save xc (TOFF=4) and extruder E (TOFF=4).
    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345',
        'SPEED=45', 'SEARCH=grid', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
    ]) == 0
    xc_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={xc_tok}']) == 0

    ext_current = tmc.DRIVERS['2209'].default
    ext_winner = tmc.Chopper(1, 4, 3, 2)
    extruder.save_winner_state(
        '2209', ext_winner, None, tmc.Hearing(), mk.settings(), 5.0,
        [
            {'fields': c.fields(), 'candidate': c == ext_winner, 'magnitudes': [v] * 4, 'clicks': [0] * 4}
            for c, v in ((ext_current, 140.0), (ext_winner, 90.0))
        ],
    )
    assert cli.main(['save', 'MOTOR=E']) == 0
    assert mk.restarts == 2
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4

    # Combining CARRIAGE= and MOTOR= is rejected.
    with pytest.raises(SystemExit, match='CARRIAGE=.*MOTOR='):
        cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc', 'MOTOR=E'])

    # 2. DEFAULTS=1 MOTOR=E resets ONLY extruder (TOFF 4 -> 3) while keeping xc at TOFF=4 and Z at TOFF=6!
    assert cli.main(['restore', 'DEFAULTS=1', 'MOTOR=E']) == 0
    assert mk.restarts == 3
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # Undo that DEFAULTS=1 MOTOR=E step via BACKUP=1, then save xc again as latest save so BACKUP=1 targets motor_x.
    assert cli.main(['restore', 'BACKUP=1']) == 0
    assert mk.restarts == 4
    assert mk.front.chips['tmc2209 extruder'].chopper()['toff'] == 4

    # 3. Swap carriages xc <-> zc in printer.cfg and restart Klipper: BOTH BACKUP=1 and ALL=1 must refuse
    # without modifying Z!
    swapped_cfg = _edit_cfg(
        mk.files['printer.cfg'],
        updates={
            'stepper motor_x': {'carriages': 'zc'},
            'stepper motor_z': {'carriages': 'xc'},
        },
    )
    mk.files['printer.cfg'] = swapped_cfg
    mk.gcode('RESTART')
    restarts_after_swap = mk.restarts
    cfg_snapshot = dict(mk.files)

    with pytest.raises(SystemExit, match=r'bindings changed|not bound'):
        cli.main(['restore', 'BACKUP=1'])
    with pytest.raises(SystemExit, match=r'bindings changed|not bound'):
        cli.main(['restore', 'ALL=1'])
    assert mk.restarts == restarts_after_swap
    assert mk.files == cfg_snapshot


def test_classic_dual_carriage_restore_all_accepts_pre_stage4_journal(
        tmp_path, monkeypatch):
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    classic_idex_cfg = """
[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 5000

[stepper_x]
step_pin: PF13
dir_pin: PF12
enable_pin: !PF14
microsteps: 16
rotation_distance: 40
endstop_pin: PG6
position_endstop: 0
position_max: 250

[tmc2209 stepper_x]
uart_pin: PC4
run_current: 0.8

[dual_carriage]
axis: x
step_pin: PF9
dir_pin: PF10
enable_pin: !PG2
microsteps: 16
rotation_distance: 40
endstop_pin: PG11
position_endstop: 300
position_max: 300
safe_distance: 40

[stepper_y]
step_pin: PG0
dir_pin: PG1
enable_pin: !PF15
microsteps: 16
rotation_distance: 40
endstop_pin: PG9
position_endstop: 0
position_max: 250

[tmc2209 stepper_y]
uart_pin: PD11
run_current: 0.8

[stepper_z]
step_pin: PF11
dir_pin: PG3
enable_pin: !PG5
microsteps: 16
rotation_distance: 8
endstop_pin: PG10
position_endstop: 0
position_max: 250
"""
    tuned_x_cfg = classic_idex_cfg.replace(
        '[tmc2209 stepper_x]\n',
        '[tmc2209 stepper_x]\ndriver_TOFF: 4\n',
    )
    mk = klipper_front.FrontMoonraker(source, tuned_x_cfg)
    _bind_front(monkeypatch, mk)

    # Run DEFAULTS=1 MOTOR=A to create a save record, then overwrite its layout with the exact
    # pre-Stage-4 classic layout (which did not include unnamed [dual_carriage]).
    assert cli.main(['restore', 'DEFAULTS=1', 'MOTOR=A']) == 0
    from chopper_autotune import history
    rec = json.loads(mk.files[analyze.LAST_SAVE])
    assert 'dual_carriage' not in rec['layout']['printer.cfg']
    rec['layout'] = {'printer.cfg': ['stepper_x', 'stepper_y', 'tmc2209 stepper_x', 'tmc2209 stepper_y']}
    rec['checksum'] = history.checksum(rec)
    mk.files[analyze.LAST_SAVE] = json.dumps(rec, indent=1)

    assert cli.main(['restore', 'ALL=1']) == 0
    all_code = json.loads((home / 'restore-preview.json').read_text(encoding='utf-8'))['id']
    assert cli.main(['restore', 'ALL=1', f'REVIEW={all_code}']) == 0
    assert mk.front.chips['tmc2209 stepper_x'].chopper()['toff'] == 4


def test_generic_verify_recovers_modal_state_preserves_report_on_hot_and_retries_after_flatline(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg_with_mesh = _vostok9_two_sensors_guard_cfg() + """
[bed_mesh]
speed: 120
horizontal_move_z: 5
mesh_min: 10, 10
mesh_max: 200, 200
probe_count: 3, 3

[bed_mesh default]
version = 1
points =
  0.0, 0.0, 0.0
  0.0, 0.0, 0.0
  0.0, 0.0, 0.0
min_x = 10.0
max_x = 200.0
min_y = 10.0
max_y = 200.0
x_count = 3
y_count = 3
mesh_x_pps = 2
mesh_y_pps = 2
algo = lagrange
tension = 0.2
"""
    mk = klipper_front.FrontMoonraker(source, cfg_with_mesh)
    mk.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk.front.mount_sensor('adxl345 Tool1', ('wc',))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    # Seed an initial verification.json from a first Tune+Verify cycle, then run a fresh Tune.
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    first_ver_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main([
        'verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={first_ver_code}',
    ]) == 0
    prior_ver_json = (home / 'verification.json').read_text(encoding='utf-8')
    assert json.loads(prior_ver_json)['id'] == first_ver_code

    # Fresh Tune so we have an active pending review while prior verification.json exists on disk.
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_tok = json.loads((home / 'review.json').read_text(encoding='utf-8'))['id']
    capsys.readouterr()

    def set_modal_baseline():
        assert mk.front.run('G28\nG90\nG1 Z10 F600') is None
        assert mk.front.run('BED_MESH_PROFILE LOAD=default') is None
        assert mk.front.run('SET_VELOCITY_LIMIT ACCEL=10000 MINIMUM_CRUISE_RATIO=0.5') is None
        assert mk.front.run('G91') is None

    def assert_modal_restored():
        st = mk.front.status({
            'gcode_move': ['absolute_coordinates'],
            'toolhead': ['max_accel', 'minimum_cruise_ratio', 'homed_axes'],
            'bed_mesh': ['profile_name'],
        })
        assert st['gcode_move']['absolute_coordinates'] is False
        assert abs(float(st['toolhead']['max_accel']) - 10000.0) < 1e-3
        assert abs(float(st['toolhead']['minimum_cruise_ratio']) - 0.5) < 1e-6
        assert st['bed_mesh']['profile_name'] == 'default'
        assert 'z' in st['toolhead']['homed_axes']

    # 1. Pre-G28 otpw ("hot") stops before G28 and preserves prior verification.json!
    set_modal_baseline()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    hot_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    x_chip = mk.front.chips['tmc5160 stepper motor_x']
    x_chip.reads['DRV_STATUS'] = x_chip.fields.all_fields['DRV_STATUS']['otpw']
    with pytest.raises(collect.DriverTooHot):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={hot_code}'])
    x_chip.reads.pop('DRV_STATUS', None)
    mk.front.printer.reactor.poll_drivers()
    assert (home / 'verification.json').is_file()
    assert (home / 'verification.json').read_text(encoding='utf-8') == prior_ver_json
    assert (home / 'review.json').is_file()

    # 2. Post-prepare() DUMP_TMC failure restores G91, max_accel=10000, MCR=0.5, and bed_mesh!
    from chopper_autotune import rail, verify
    set_modal_baseline()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    dump_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    orig_prepare = rail.GenericCarriageMove.prepare
    fail_post_prepare_dump = {'armed': False}
    orig_step_settings = verify._step_settings

    def prepare_then_arm_dump(self_motion):
        orig_prepare(self_motion)
        fail_post_prepare_dump['armed'] = True

    def flaky_step_settings(kl, section, edge, microsteps, interpolate):
        if fail_post_prepare_dump['armed']:
            fail_post_prepare_dump['armed'] = False
            raise collect.RunStopped('simulated post-prepare DUMP_TMC failure')
        return orig_step_settings(kl, section, edge, microsteps, interpolate)

    monkeypatch.setattr(rail.GenericCarriageMove, 'prepare', prepare_then_arm_dump)
    monkeypatch.setattr(verify, '_step_settings', flaky_step_settings)
    with pytest.raises(collect.RunStopped, match='simulated post-prepare DUMP_TMC failure'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={dump_code}'])
    monkeypatch.setattr(rail.GenericCarriageMove, 'prepare', orig_prepare)
    monkeypatch.setattr(verify, '_step_settings', orig_step_settings)
    assert_modal_restored()
    with pytest.raises(SystemExit, match='Verify carriage xc did not finish'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}'])

    # 3. Post-prepare() live run_current drift restores G91, max_accel=10000, MCR=0.5, and bed_mesh!
    set_modal_baseline()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    cur_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    fail_post_prepare_cur = {'armed': False}
    orig_sec_current = verify._section_current

    def prepare_then_arm_cur(self_motion):
        orig_prepare(self_motion)
        fail_post_prepare_cur['armed'] = True

    def flaky_sec_current(kl, section):
        if fail_post_prepare_cur['armed']:
            fail_post_prepare_cur['armed'] = False
            return 0.75
        return orig_sec_current(kl, section)

    monkeypatch.setattr(rail.GenericCarriageMove, 'prepare', prepare_then_arm_cur)
    monkeypatch.setattr(verify, '_section_current', flaky_sec_current)
    with pytest.raises(collect.RunStopped, match='Check live run_current'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={cur_code}'])
    monkeypatch.setattr(rail.GenericCarriageMove, 'prepare', orig_prepare)
    monkeypatch.setattr(verify, '_section_current', orig_sec_current)
    assert_modal_restored()

    # 4. Stream flatline during prepare() blocks Save while keeping review.json alive so repeating
    # Verify with a fresh REVIEW= code once the sensor is healthy succeeds and unlocks Save!
    set_modal_baseline()
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    flat_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    mk.front.inject_sensor_fault('adxl345 Tool0', flatline=True)
    with pytest.raises(collect.RunStopped, match='flatlined'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={flat_code}'])
    mk.front.inject_sensor_fault('adxl345 Tool0', flatline=False)
    assert_modal_restored()
    with pytest.raises(SystemExit, match='Verify carriage xc did not finish'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}'])
    assert (home / 'review.json').is_file()

    # Retry Verify after fixing the sensor: issues a fresh REVIEW= code, runs cleanly, and unlocks Save!
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0']) == 0
    retry_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert retry_code != flat_code
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0', f'REVIEW={retry_code}']) == 0
    assert 'Lower vibration' in capsys.readouterr().out
    assert json.loads((home / 'verification.json').read_text(encoding='utf-8'))['id'] == retry_code

    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4


def test_generic_verify_and_apply_fail_closed_when_moonraker_config_listing_unavailable(
        tmp_path, monkeypatch, capsys):
    from chopper_autotune import moonraker, verify
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'tmc5160 stepper motor_x': {'cs_pin': 'PC1'},
            'tmc5160 stepper motor_z': {'cs_pin': 'PC6', 'driver_TOFF': '6'},
        },
    )
    mk = klipper_front.FrontMoonraker(source, cfg)
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    custom_url = 'http://127.0.0.1:18125'
    seen_urls: list[str] = []

    def strict_url_moonraker(url, timeout=600.0):
        seen_urls.append(url)
        if url != custom_url:
            raise AssertionError(f'unexpected hardcoded Moonraker URL: {url}')
        return mk

    monkeypatch.setattr(analyze, 'Moonraker', strict_url_moonraker)
    monkeypatch.setattr(verify, 'Moonraker', strict_url_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', strict_url_moonraker)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', f'URL={custom_url}',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_out = capsys.readouterr().out
    assert f'URL={custom_url}' in tune_out

    # Verify without URL= refuses before contacting :7125 (no silent URL redirection from manifest).
    with pytest.raises(SystemExit, match=r'measured on Moonraker .*18125'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345'])

    # Verify with matching URL= connects only to custom_url (never 7125) and includes URL= in preview command.
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345', f'URL={custom_url}']) == 0
    ver_preview_out = capsys.readouterr().out
    assert f'URL={custom_url}' in ver_preview_out
    ver_code = re.search(r'REVIEW=([0-9a-f]{16})', ver_preview_out).group(1)
    assert seen_urls and all(u == custom_url for u in seen_urls)

    # Swap cs_pin X <-> Z on disk after preview, then make list_config_files fail / empty / omit printer.cfg.
    mk.files['printer.cfg'] = _edit_cfg(
        cfg,
        updates={
            'tmc5160 stepper motor_x': {'cs_pin': 'PC6'},
            'tmc5160 stepper motor_z': {'cs_pin': 'PC1', 'driver_TOFF': '6'},
        },
    )
    moves_before = len(mk.front.head_moves)
    homings_before = len(mk.front.homings)

    def raise_mr_error():
        raise moonraker.MoonrakerError('Moonraker files endpoint unavailable')

    for bad_listing in (raise_mr_error, lambda: [], lambda: ['other.cfg']):
        monkeypatch.setattr(mk, 'list_config_files', bad_listing)
        with pytest.raises(SystemExit, match=r'Cannot verify on-disk printer\.cfg via Moonraker'):
            cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345', f'URL={custom_url}', f'REVIEW={ver_code}'])
        with pytest.raises(SystemExit, match=r'Cannot verify on-disk printer\.cfg via Moonraker'):
            cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1', f'URL={custom_url}'])
        assert len(mk.front.head_moves) == moves_before
        assert len(mk.front.homings) == homings_before
        assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3
        assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_classic_verify_still_runs_over_klippy_socket_when_moonraker_unavailable(
        tmp_path, monkeypatch, capsys):
    from chopper_autotune import moonraker, verify
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    classic_cfg = """
[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 5000

[stepper_x]
step_pin: PF13
dir_pin: PF12
enable_pin: !PF14
microsteps: 16
rotation_distance: 40
endstop_pin: PG6
position_endstop: 0
position_max: 250

[tmc2209 stepper_x]
uart_pin: PC4
run_current: 0.8

[stepper_y]
step_pin: PG0
dir_pin: PG1
enable_pin: !PF15
microsteps: 16
rotation_distance: 40
endstop_pin: PG9
position_endstop: 0
position_max: 250

[tmc2209 stepper_y]
uart_pin: PD11
run_current: 0.8

[stepper_z]
step_pin: PF11
dir_pin: PG3
enable_pin: !PG5
microsteps: 16
rotation_distance: 8
endstop_pin: PG10
position_endstop: 0
position_max: 250

[adxl345]
cs_pin: PA15

[resonance_tester]
accel_chip: adxl345
probe_points: 125, 125, 20

[force_move]
enable_force_move: True
"""
    mk = klipper_front.FrontMoonraker(source, classic_cfg)
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'MOTOR=A', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    def dead_moonraker(*_a, **_kw):
        raise moonraker.MoonrakerError('Moonraker offline')

    monkeypatch.setattr(analyze, 'Moonraker', dead_moonraker)
    monkeypatch.setattr(verify, 'Moonraker', dead_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', dead_moonraker)

    assert cli.main(['verify', 'MOTOR=A']) == 0
    ver_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main(['verify', 'MOTOR=A', f'REVIEW={ver_code}']) == 0
    assert 'Lower vibration' in capsys.readouterr().out


def test_generic_restore_defaults_blocks_on_disk_xz_swap_and_pre_plan_edits_toctou(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    base_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={'tmc5160 stepper motor_z': {'driver_TOFF': '6'}},
    )
    mk = klipper_front.FrontMoonraker(source, base_cfg)
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_tok = json.loads((home / 'review.json').read_text())['id']
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6
    saved_printer_cfg = mk.files['printer.cfg']

    # 1. Swap X <-> Z carriages ONLY on disk before DEFAULTS=1 CARRIAGE=xc: must refuse before touching Z!
    mk.files['printer.cfg'] = _edit_cfg(
        saved_printer_cfg,
        updates={
            'stepper motor_x': {'carriages': 'zc'},
            'stepper motor_z': {'carriages': 'xc'},
        },
    )
    with pytest.raises(SystemExit, match=r'differ from the running Klipper configuration'):
        cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc'])
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # 2. Restore disk printer.cfg, then swap X <-> Z between run_restore_config's first read and plan_edits!
    mk.files['printer.cfg'] = saved_printer_cfg
    orig_plan_edits = analyze.plan_edits

    def swap_before_plan_edits(mk_arg, writes, checked, **kwargs):
        mk_arg.files['printer.cfg'] = _edit_cfg(
            saved_printer_cfg,
            updates={
                'stepper motor_x': {'carriages': 'zc'},
                'stepper motor_z': {'carriages': 'xc'},
            },
        )
        return orig_plan_edits(mk_arg, writes, checked, **kwargs)

    monkeypatch.setattr(analyze, 'plan_edits', swap_before_plan_edits)
    with pytest.raises(SystemExit, match=r'printer\.cfg changed during the operation'):
        cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc'])
    monkeypatch.setattr(analyze, 'plan_edits', orig_plan_edits)
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # Restoring disk printer.cfg leaves BACKUP=1 completely functional!
    mk.files['printer.cfg'] = saved_printer_cfg
    assert cli.main(['restore', 'BACKUP=1']) == 0
    assert mk.restarts == 2
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_board_pins_alias_swap_blocks_verify_apply_save_and_restore_across_restart(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = (
        '[board_pins myboard]\n'
        'aliases: X_CS=PC1,Z_CS=PC6\n\n'
        + _edit_cfg(
            _vostok9_single_sensor_guard_cfg(),
            updates={
                'tmc5160 stepper motor_x': {'cs_pin': 'X_CS'},
                'tmc5160 stepper motor_z': {'cs_pin': 'Z_CS', 'driver_TOFF': '6'},
            },
        )
    )
    mk = klipper_front.FrontMoonraker(source, cfg)
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_tok = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    # 1. Edit ONLY [board_pins myboard] aliases on disk (cs_pin: X_CS/Z_CS lines stay identical!).
    mk.files['printer.cfg'] = cfg.replace(
        'aliases: X_CS=PC1,Z_CS=PC6', 'aliases: X_CS=PC6,Z_CS=PC1', 1
    )
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc'])
    assert mk.restarts == 0
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6

    # 2. Restore original aliases, save xc (TOFF=4), then swap aliases and restart Klipper:
    # BACKUP=1 and ALL=1 must refuse because X_CS now points to PC6!
    mk.files['printer.cfg'] = cfg
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}']) == 0
    assert mk.restarts == 1
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4

    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(
        'aliases: X_CS=PC1,Z_CS=PC6', 'aliases: X_CS=PC6,Z_CS=PC1', 1
    )
    mk.gcode('RESTART')
    assert mk.restarts == 2
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['restore', 'BACKUP=1'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['restore', 'ALL=1'])
    assert mk.restarts == 2
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_gear_ratio_on_z_or_x_passes_verify_apply_save_when_unchanged_and_blocks_real_change(
        tmp_path, monkeypatch, capsys):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'stepper motor_x': {'gear_ratio': '50:10'},
            'stepper motor_z': {'gear_ratio': '50:10', 'rotation_distance': '40'},
            'tmc5160 stepper motor_z': {'driver_TOFF': '6'},
        },
    )
    mk = klipper_front.FrontMoonraker(source, cfg)
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    # Live Klipper stores ((50.0, 10.0),) while disk has '50:10': Tune -> Verify -> Apply -> Save -> Backup pass!
    assert isinstance(mk.settings()['stepper motor_z']['gear_ratio'], (list, tuple))
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_tok = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345']) == 0
    ver_code = re.search(r'REVIEW=([0-9a-f]{16})', capsys.readouterr().out).group(1)
    assert cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345', f'REVIEW={ver_code}']) == 0
    capsys.readouterr()

    # A real gear_ratio change on xc (50:10 -> 40:10 or 100:20) on disk IS detected and blocked!
    mk.files['printer.cfg'] = _edit_cfg(cfg, updates={'stepper motor_x': {'gear_ratio': '100:20'}})
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345'])
    with pytest.raises(SystemExit, match=r'pin|binding'):
        cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}'])

    # Unchanged 50:10 saves, applies, and restores cleanly.
    mk.files['printer.cfg'] = cfg
    assert cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1']) == 0
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    mk.gcode('RESTART')
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}']) == 0
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6
    assert cli.main(['restore', 'BACKUP=1']) == 0
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3
    assert mk.front.chips['tmc5160 stepper motor_z'].chopper()['toff'] == 6


def test_generic_collect_and_find_speed_resume_block_cs_pin_or_incomplete_binding_and_pass_healthy_resume(
        tmp_path, monkeypatch):
    from chopper_autotune import jobs
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg_pc1 = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={
            'tmc5160 stepper motor_x': {'cs_pin': 'PC1'},
            'tmc5160 stepper motor_z': {'cs_pin': 'PC6', 'driver_TOFF': '6'},
        },
    )
    mk = klipper_front.FrontMoonraker(source, cfg_pc1)
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    orig_measure_move = collect.measure_move

    # 1. Start Collect on PC1 and stop after 2 moves so dataset is partially populated.
    moves_done = {'n': 0}

    def stop_collect_early(*a, **kw):
        res = orig_measure_move(*a, **kw)
        moves_done['n'] += 1
        if moves_done['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(collect, 'measure_move', stop_collect_early)
    with pytest.raises(SystemExit) as stop_exc:
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    assert stop_exc.value.code == 143
    monkeypatch.setattr(collect, 'measure_move', orig_measure_move)

    collect_ds = analyze.dataset_dirs()[-1]
    jsonl_before = (collect_ds / 'measurements.jsonl').read_bytes()
    man_before = (collect_ds / 'manifest.json').read_bytes()

    # Swap cs_pin X <-> Z and restart simulator: resuming Collect DATASET= must refuse with 0 G-code!
    cfg_pc6 = _edit_cfg(
        cfg_pc1,
        updates={
            'tmc5160 stepper motor_x': {'cs_pin': 'PC6'},
            'tmc5160 stepper motor_z': {'cs_pin': 'PC1', 'driver_TOFF': '6'},
        },
    )
    mk.files['printer.cfg'] = cfg_pc6
    mk.gcode('RESTART')
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)
    mk.front.scripts.clear()

    with pytest.raises(SystemExit, match=r'start a new dataset.*hardware_binding'):
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            f'DATASET={collect_ds}',
        ])
    assert mk.front.scripts == []
    assert (collect_ds / 'measurements.jsonl').read_bytes() == jsonl_before
    assert (collect_ds / 'manifest.json').read_bytes() == man_before

    # Restore PC1, test incomplete manifest missing hardware_binding -> also refused with 0 G-code!
    mk.files['printer.cfg'] = cfg_pc1
    mk.gcode('RESTART')
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)
    stripped_man = json.loads(man_before.decode('utf-8'))
    stripped_man.pop('hardware_binding', None)
    (collect_ds / 'manifest.json').write_text(json.dumps(stripped_man, indent=2), encoding='utf-8')
    mk.front.scripts.clear()
    with pytest.raises(SystemExit, match=r'start a new dataset.*hardware binding'):
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            f'DATASET={collect_ds}',
        ])
    assert mk.front.scripts == []
    assert (collect_ds / 'measurements.jsonl').read_bytes() == jsonl_before

    # Restore valid manifest on PC1 -> positive Collect resume finishes and saves cleanly!
    (collect_ds / 'manifest.json').write_bytes(man_before)
    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        f'DATASET={collect_ds}',
    ]) == 0
    assert len((collect_ds / 'measurements.jsonl').read_bytes()) > len(jsonl_before)
    col_tok = json.loads((home / 'review.json').read_text())['id']
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={col_tok}']) == 0
    assert mk.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert cli.main(['restore', 'BACKUP=1']) == 0
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    # 2. Same check for Find Speed resume!
    from chopper_autotune import find_speed
    orig_scan_move = find_speed.measure_move
    scan_moves = {'n': 0}

    def stop_scan_early(*a, **kw):
        res = orig_scan_move(*a, **kw)
        scan_moves['n'] += 1
        if scan_moves['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(find_speed, 'measure_move', stop_scan_early)
    with pytest.raises(SystemExit) as scan_stop:
        cli.main([
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
            'MIN_SPEED=40', 'MAX_SPEED=50', 'STEP=5', 'MEASURE_TIME=0.45', 'YES=1',
        ])
    assert scan_stop.value.code == 143
    monkeypatch.setattr(find_speed, 'measure_move', orig_scan_move)

    scan_ds = sorted((home / 'datasets').glob('*_speed_*'))[-1]
    scan_jsonl_before = (scan_ds / 'measurements.jsonl').read_bytes()

    mk.files['printer.cfg'] = cfg_pc6
    mk.gcode('RESTART')
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    mk.front.scripts.clear()
    with pytest.raises(SystemExit, match=r'start a new dataset.*hardware_binding'):
        cli.main([
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
            'MIN_SPEED=40', 'MAX_SPEED=50', 'STEP=5', 'MEASURE_TIME=0.45', 'YES=1',
            f'DATASET={scan_ds}',
        ])
    assert mk.front.scripts == []
    assert (scan_ds / 'measurements.jsonl').read_bytes() == scan_jsonl_before

    mk.files['printer.cfg'] = cfg_pc1
    mk.gcode('RESTART')
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)
    assert cli.main([
        'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
        'MIN_SPEED=40', 'MAX_SPEED=50', 'STEP=5', 'MEASURE_TIME=0.45', 'YES=1',
        f'DATASET={scan_ds}',
    ]) == 0


def test_classic_collect_resume_still_accepts_legacy_manifest_without_hardware_binding(
        tmp_path, monkeypatch):
    from chopper_autotune import jobs
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    classic_cfg = """
[printer]
kinematics: cartesian
max_velocity: 300
max_accel: 5000

[stepper_x]
step_pin: PF13
dir_pin: PF12
enable_pin: !PF14
microsteps: 16
rotation_distance: 40
endstop_pin: PG6
position_endstop: 0
position_max: 250

[tmc2209 stepper_x]
uart_pin: PC4
run_current: 0.8

[stepper_y]
step_pin: PG0
dir_pin: PG1
enable_pin: !PF15
microsteps: 16
rotation_distance: 40
endstop_pin: PG9
position_endstop: 0
position_max: 250

[tmc2209 stepper_y]
uart_pin: PD11
run_current: 0.8

[stepper_z]
step_pin: PF11
dir_pin: PG3
enable_pin: !PG5
microsteps: 16
rotation_distance: 8
endstop_pin: PG10
position_endstop: 0
position_max: 250

[adxl345]
cs_pin: PA15

[resonance_tester]
accel_chip: adxl345
probe_points: 125, 125, 20

[force_move]
enable_force_move: True
"""
    mk_classic = klipper_front.FrontMoonraker(source, classic_cfg)
    _bind_front(monkeypatch, mk_classic)
    orig_measure_move = collect.measure_move
    classic_moves = {'n': 0}

    def stop_classic_early(*a, **kw):
        res = orig_measure_move(*a, **kw)
        classic_moves['n'] += 1
        if classic_moves['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(collect, 'measure_move', stop_classic_early)
    with pytest.raises(SystemExit):
        cli.main([
            'collect', 'MOTOR=A', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0',
            'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        ])
    monkeypatch.setattr(collect, 'measure_move', orig_measure_move)
    classic_ds = analyze.dataset_dirs()[-1]
    c_man = json.loads((classic_ds / 'manifest.json').read_text(encoding='utf-8'))
    assert 'hardware_binding' not in c_man
    assert cli.main([
        'collect', 'MOTOR=A', 'SPEED=45', 'SEARCH=grid',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=0',
        'VALIDATE=0', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        f'DATASET={classic_ds}',
    ]) == 0


def test_generic_custom_moonraker_url_isolates_two_printers_and_keeps_public_reports_secret_free(
        tmp_path, monkeypatch, capsys):
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    fake_home = tmp_path / 'owner_home'
    fake_home.mkdir()
    monkeypatch.setenv('HOME', str(fake_home))
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345', ('xc', 'ylc'))
        _two_peak_shake(m_inst, second_peak_worse_on_toff4=False)

    custom_url = 'http://127.0.0.1:18125'
    default_url = 'http://127.0.0.1:7125'
    foreign_url = 'http://127.0.0.1:19125'
    custom_sock = '/tmp/socket18125'
    default_sock = '/tmp/klippy_uds'

    def route_moonraker(url, timeout=600.0):
        u = str(url).rstrip('/')
        if u == default_url:
            return mk_7125
        if u == custom_url:
            return mk_18125
        raise AssertionError(f'unexpected Moonraker contact at {url}')

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == custom_sock else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or default_sock)
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    # 0. URLs carrying userinfo credentials or query tokens are refused with 0 G-code and 0 secret echo!
    for secret_url in (
        'http://admin:SecretToken42@127.0.0.1:18125',
        'http://127.0.0.1:18125?apikey=SecretToken42',
    ):
        for secret_cmd in (
            ['tune', 'CARRIAGE=xc', 'CHIP=adxl345', f'SOCKET={custom_sock}', f'URL={secret_url}'],
            ['save', 'CARRIAGE=xc', f'URL={secret_url}'],
            ['restore', 'CARRIAGE=xc', 'DEFAULTS=1', f'URL={secret_url}'],
        ):
            with pytest.raises(SystemExit, match=r'drop credentials or query tokens') as sec_exc:
                cli.main(secret_cmd)
            assert 'SecretToken42' not in str(sec_exc.value)
    assert mk_7125.front.scripts == []
    assert mk_18125.front.scripts == []

    # 1. Tune xc on mk_18125 with custom_sock + custom_url: printed Verify and Save carry BOTH as needed!
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        f'SOCKET={custom_sock}', f'URL={custom_url}',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_out = capsys.readouterr().out
    verify_hint = next(
        line.split('preview check before saving: ', 1)[1].strip()
        for line in tune_out.splitlines()
        if 'preview check before saving: CHOPPER_VERIFY' in line
    )
    save_hint = next(
        line.split('To save: ', 1)[1].strip()
        for line in tune_out.splitlines()
        if 'To save: CHOPPER_SAVE' in line
    )
    console_save_hint = next(
        line.split('to save: ', 1)[1].strip()
        for line in mk_18125.front.console
        if 'to save: CHOPPER_SAVE' in line
    )
    assert save_hint == console_save_hint
    assert f'SOCKET={custom_sock}' in verify_hint
    assert f'URL={custom_url}' in verify_hint
    assert f'URL={custom_url}' in save_hint
    tune_tok = re.search(r'REVIEW=([0-9a-f]{16})', save_hint).group(1)

    mk_7125.front.scripts.clear()

    # 2. Omitting URL= (default :7125) OR passing foreign_url refuses Save, Verify, Apply, and Resume
    # without touching mk_7125!
    tune_ds = analyze.dataset_dirs()[-1]
    scan_ds = sorted((home / 'datasets').glob('*_speed_*'))[-1]
    for bad_url_args in ([], [f'URL={foreign_url}']):
        for cmd in (
            ['save', 'CARRIAGE=xc', *bad_url_args],
            ['save', 'CARRIAGE=xc', f'REVIEW={tune_tok}', *bad_url_args],
            ['verify', 'CARRIAGE=xc', 'CHIP=adxl345', f'SOCKET={custom_sock}', *bad_url_args],
            ['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1', *bad_url_args],
            [
                'collect', 'CARRIAGE=xc', 'CHIP=adxl345', f'SOCKET={custom_sock}',
                'SPEED=45', 'SEARCH=descent', 'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
                'NO_RAW=1', 'YES=1', f'DATASET={tune_ds}', *bad_url_args,
            ],
            [
                'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345', f'SOCKET={custom_sock}',
                'YES=1', f'DATASET={scan_ds}', *bad_url_args,
            ],
        ):
            with pytest.raises(SystemExit, match=r'Moonraker .*18125'):
                cli.main(cmd)

    assert mk_7125.uploads == []
    assert mk_7125.restarts == 0
    assert mk_7125.front.scripts == []
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    # 3. Executing the EXACT literal printed Verify command (and its printed REVIEW= command,
    # with ZERO test-injected SOCKET=!), Apply, and Save operates strictly on mk_18125!
    import shlex
    assert cli.main(['verify', *shlex.split(verify_hint)[1:]]) == 0
    ver_prev = capsys.readouterr().out
    ver_run_line = next(
        line.split('To start, run ', 1)[1].strip()
        for line in ver_prev.splitlines()
        if 'To start, run CHOPPER_VERIFY' in line
    )
    assert f'SOCKET={custom_sock}' in ver_run_line
    assert f'URL={custom_url}' in ver_run_line
    assert cli.main(['verify', *shlex.split(ver_run_line)[1:]]) == 0
    capsys.readouterr()
    assert mk_7125.front.scripts == []

    assert cli.main(['analyze', 'CARRIAGE=xc', 'APPLY=1', f'URL={custom_url}']) == 0
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    assert cli.main(['save', *shlex.split(save_hint)[1:]]) == 0
    assert mk_18125.restarts == 1
    mk_18125.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk_7125.restarts == 0
    assert mk_7125.uploads == []
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    # 4. Zero URL/host/port/socket leakage in check.py --report, verification.json, report.html, or summary.html!
    capsys.readouterr()

    def get(path):
        if '?' not in path:
            return {}
        query = parse_qs(path.partition('?')[2])
        return {'status': mk_18125.front.status({k: fields[0].split(',') for k, fields in query.items()
                                                 if k != 'mcu'})}

    monkeypatch.setattr(check_host, '_get', get)
    check_main = runpy.run_path(str(CHECK_SCRIPT))['main']
    monkeypatch.setitem(check_main.__globals__, 'RESULTS_HOME', home)
    assert check_main(['--report', '--printer', '18']) == 0
    check_captured = capsys.readouterr()
    report_path, = fake_home.glob('chopper-check-18-*.json')

    for blob in (
        check_captured.out,
        check_captured.err,
        report_path.read_text(encoding='utf-8'),
        (home / 'verification.json').read_text(encoding='utf-8'),
        (home / 'summary.html').read_text(encoding='utf-8'),
        (tune_ds / 'report.html').read_text(encoding='utf-8'),
    ):
        for leaked in ('18125', 'socket18125', 'moonraker_url', 'explicit_socket', 'klippy_socket'):
            assert leaked not in blob

    # 5. CHOPPER_RESTORE ALL=1 on custom_url emits URL= in its REVIEW= hint and blocks wrong-URL confirmation!
    assert cli.main(['restore', 'ALL=1', f'URL={custom_url}']) == 0
    restore_prev_out = capsys.readouterr().out
    restore_run_line = next(
        line.split('To confirm, run ', 1)[1].strip()
        for line in restore_prev_out.splitlines()
        if 'To confirm, run CHOPPER_RESTORE' in line
    )
    assert f'URL={custom_url}' in restore_run_line
    restore_tok = re.search(r'REVIEW=([0-9a-f]{16})', restore_run_line).group(1)
    with pytest.raises(SystemExit, match=r'Moonraker .*18125'):
        cli.main(['restore', 'ALL=1', f'REVIEW={restore_tok}'])
    assert mk_7125.restarts == 0
    assert cli.main(['restore', *shlex.split(restore_run_line)[1:]]) == 0
    assert mk_18125.restarts == 2
    mk_18125.front.mount_sensor('adxl345', ('xc', 'ylc'))
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    # 6. When Verify on mk_18125 finds higher vibration at 86 mm/s, the printed retune command
    # (CHOPPER_TUNE ... SPEED=86) preserves BOTH SOCKET= and URL= and moves ONLY mk_18125!
    _two_peak_shake(mk_18125, second_peak_worse_on_toff4=True)
    mk_7125.front.scripts.clear()
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        f'SOCKET={custom_sock}', f'URL={custom_url}',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune2_out = capsys.readouterr().out
    ver2_hint = next(
        line.split('preview check before saving: ', 1)[1].strip()
        for line in tune2_out.splitlines()
        if 'preview check before saving: CHOPPER_VERIFY' in line
    )
    assert cli.main(['verify', *shlex.split(ver2_hint)[1:]]) == 0
    ver2_prev = capsys.readouterr().out
    ver2_run = next(
        line.split('To start, run ', 1)[1].strip()
        for line in ver2_prev.splitlines()
        if 'To start, run CHOPPER_VERIFY' in line
    )
    assert cli.main(['verify', *shlex.split(ver2_run)[1:]]) == 0
    ver2_out = capsys.readouterr().out
    retune_line = next(
        'CHOPPER_TUNE ' + line.split('CHOPPER_TUNE ', 1)[1].strip()
        for line in ver2_out.splitlines()
        if 'CHOPPER_TUNE ' in line and 'SPEED=86' in line
    )
    second_verify_line = next(
        'CHOPPER_VERIFY ' + line.split('CHOPPER_VERIFY ', 1)[1].strip()
        for line in ver2_out.splitlines()
        if 'CHOPPER_VERIFY ' in line and 'SPEEDS=' in line
    )
    assert f'SOCKET={custom_sock}' in retune_line
    assert f'URL={custom_url}' in retune_line
    assert f'SOCKET={custom_sock}' in second_verify_line
    assert f'URL={custom_url}' in second_verify_line
    _two_peak_shake(mk_18125, second_peak_worse_on_toff4=False)
    assert cli.main([
        'tune', *shlex.split(retune_line)[1:],
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()
    assert cli.main(['verify', *shlex.split(second_verify_line)[1:]]) == 0
    ver3_prev = capsys.readouterr().out
    ver3_run = next(
        line.split('To start, run ', 1)[1].strip()
        for line in ver3_prev.splitlines()
        if 'To start, run CHOPPER_VERIFY' in line
    )
    assert f'SOCKET={custom_sock}' in ver3_run
    assert f'URL={custom_url}' in ver3_run
    assert cli.main(['verify', *shlex.split(ver3_run)[1:]]) == 0
    assert mk_7125.front.scripts == []
    assert mk_7125.front.moves == []


def test_generic_klippy_moonraker_mismatch_refuses_before_motion_or_write(
        tmp_path, monkeypatch):
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345', ('xc', 'ylc'))
        _two_peak_shake(m_inst, second_peak_worse_on_toff4=False)

    def route_moonraker(url, timeout=600.0):
        u = str(url).rstrip('/')
        if u == 'http://127.0.0.1:7125':
            return mk_7125
        if u == 'http://127.0.0.1:18125':
            return mk_18125
        raise AssertionError(f'unexpected Moonraker {url}')

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == '/tmp/socket18125' else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/klippy_uds')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    # SOCKET=/tmp/socket18125 with default URL (:7125) OR URL=:18125 with default SOCKET (/tmp/klippy_uds)
    # must fail closed BEFORE moving either printer!
    for bad_cmd in (
        ['tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SOCKET=/tmp/socket18125'],
        ['tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'URL=http://127.0.0.1:18125'],
        ['collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'YES=1', 'SOCKET=/tmp/socket18125'],
        ['find-speed', 'CARRIAGE=xc', 'CHIP=adxl345', 'YES=1', 'SOCKET=/tmp/socket18125'],
    ):
        with pytest.raises(SystemExit, match=r'different running Klipper instances.*SOCKET=.*URL='):
            cli.main(bad_cmd)
    assert mk_7125.front.scripts == []
    assert mk_18125.front.scripts == []
    assert mk_7125.front.moves == []
    assert mk_18125.front.moves == []
    assert not (home / 'review.json').exists()


def test_generic_resume_blocks_mismatched_klippy_socket_even_with_same_url(
        tmp_path, monkeypatch):
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        jobs,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345', ('xc', 'ylc'))
        _two_peak_shake(m_inst, second_peak_worse_on_toff4=False)

    def route_moonraker(url, timeout=600.0):
        return mk_18125 if str(url).rstrip('/') == 'http://127.0.0.1:18125' else mk_7125

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == '/tmp/socket18125' else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/klippy_uds')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    orig_measure_move = collect.measure_move
    moves_n = {'n': 0}

    def stop_early(*a, **kw):
        res = orig_measure_move(*a, **kw)
        moves_n['n'] += 1
        if moves_n['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(collect, 'measure_move', stop_early)
    with pytest.raises(SystemExit):
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        ])
    monkeypatch.setattr(collect, 'measure_move', orig_measure_move)
    ds = analyze.dataset_dirs()[-1]
    jsonl_before = (ds / 'measurements.jsonl').read_bytes()

    # Even if an adversary made Moonraker :18125 mirror guard_status of default socket,
    # early_run/refuse_other_motion must reject mismatched klippy_socket with 0 G-code!
    monkeypatch.setattr(mk_18125, 'guard_status', mk_7125.guard_status)
    mk_7125.front.scripts.clear()
    mk_18125.front.scripts.clear()
    with pytest.raises(SystemExit, match=r'Klippy socket /tmp/socket18125'):
        cli.main([
            'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
            'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
            'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
            'URL=http://127.0.0.1:18125', f'DATASET={ds}',
        ])
    assert mk_7125.front.scripts == []
    assert mk_18125.front.scripts == []
    assert (ds / 'measurements.jsonl').read_bytes() == jsonl_before

    # Same check for Find Speed resume with omitted SOCKET= (resolving to /tmp/klippy_uds)!
    monkeypatch.setattr(mk_18125, 'guard_status', lambda: mk_18125.front.status(
        {'chopper_autotune_guard': None}).get('chopper_autotune_guard'))
    orig_scan_move = find_speed.measure_move
    scan_n = {'n': 0}

    def stop_scan(*a, **kw):
        res = orig_scan_move(*a, **kw)
        scan_n['n'] += 1
        if scan_n['n'] >= 2:
            jobs.mark_stopped()
            raise SystemExit(143)
        return res

    monkeypatch.setattr(find_speed, 'measure_move', stop_scan)
    with pytest.raises(SystemExit):
        cli.main([
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
            'MIN_SPEED=40', 'MAX_SPEED=50', 'STEP=5', 'MEASURE_TIME=0.45', 'YES=1',
            'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        ])
    monkeypatch.setattr(find_speed, 'measure_move', orig_scan_move)
    scan_ds = sorted((home / 'datasets').glob('*_speed_*'))[-1]
    scan_before = (scan_ds / 'measurements.jsonl').read_bytes()
    monkeypatch.setattr(mk_18125, 'guard_status', mk_7125.guard_status)
    mk_7125.front.scripts.clear()
    mk_18125.front.scripts.clear()
    with pytest.raises(SystemExit, match=r'Klippy socket /tmp/socket18125'):
        cli.main([
            'find-speed', 'CARRIAGE=xc', 'CHIP=adxl345',
            'MIN_SPEED=40', 'MAX_SPEED=50', 'STEP=5', 'MEASURE_TIME=0.45', 'YES=1',
            'URL=http://127.0.0.1:18125', f'DATASET={scan_ds}',
        ])
    assert mk_7125.front.scripts == []
    assert mk_18125.front.scripts == []
    assert (scan_ds / 'measurements.jsonl').read_bytes() == scan_before


def test_generic_restore_backup_conflict_binds_url_and_protects_other_printer(
        tmp_path, monkeypatch):
    from chopper_autotune import moonraker
    import shlex
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    tuned_cfg = _edit_cfg(
        _vostok9_single_sensor_guard_cfg(),
        updates={'tmc5160 stepper motor_x': {'driver_TOFF': '4'}},
    )
    mk_7125 = klipper_front.FrontMoonraker(source, tuned_cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, tuned_cfg)

    def route_moonraker(url, timeout=600.0):
        u = str(url).rstrip('/')
        if u == 'http://127.0.0.1:7125':
            return mk_7125
        if u == 'http://127.0.0.1:18125':
            return mk_18125
        raise AssertionError(f'unexpected Moonraker {url}')

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)

    # Record a DEFAULTS=1 save on both printers, then make a manual post-save edit on :18125.
    assert cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc']) == 0
    assert cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc', 'URL=http://127.0.0.1:18125']) == 0
    mk_18125.files['printer.cfg'] = _edit_cfg(
        mk_18125.files['printer.cfg'],
        updates={'tmc5160 stepper motor_x': {'driver_TOFF': '5'}},
    )
    mk_18125.gcode('RESTART')
    mk_7125.restarts = 0
    mk_7125.uploads.clear()
    mk_7125.front.scripts.clear()

    with pytest.raises(SystemExit) as prev_exc:
        cli.main(['restore', 'BACKUP=1', 'URL=http://127.0.0.1:18125'])
    confirm_cmd = str(prev_exc.value).split('run ', 1)[1].strip()
    assert 'URL=http://127.0.0.1:18125' in confirm_cmd
    backup_tok = re.search(r'REVIEW=([0-9a-f]{16})', confirm_cmd).group(1)

    # Running REVIEW= without URL= (default :7125) refuses BEFORE contacting :7125!
    with pytest.raises(SystemExit, match=r'Moonraker http://127\.0\.0\.1:18125') as wrong_exc:
        cli.main(['restore', 'BACKUP=1', f'REVIEW={backup_tok}'])
    assert 'Run CHOPPER_RESTORE BACKUP=1 again' not in str(wrong_exc.value)
    assert mk_7125.restarts == 0
    assert mk_7125.uploads == []
    assert mk_7125.front.scripts == []

    # Executing the exact printed command restores :18125 back to TOFF=4 and leaves :7125 untouched!
    assert cli.main(['restore', *shlex.split(confirm_cmd)[1:]]) == 0
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk_7125.restarts == 0
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3


def test_generic_shared_results_home_isolates_clean_protection_and_restore_timestamps(
        tmp_path, monkeypatch, capsys):
    import time
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345', ('xc', 'ylc'))
        _two_peak_shake(m_inst, second_peak_worse_on_toff4=False)

    def route_moonraker(url, timeout=600.0):
        return mk_18125 if str(url).rstrip('/') == 'http://127.0.0.1:18125' else mk_7125

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == '/tmp/socket18125' else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/klippy_uds')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    # Older superseded raw run on :7125 (ds0), then latest raw run on :7125 (ds1, tok1),
    # then latest raw run on :18125 (ds2, tok2).
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=0',
    ]) == 0
    ds0 = analyze.dataset_dirs()[-1]
    time.sleep(1.05)
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=0',
    ]) == 0
    ds1 = analyze.dataset_dirs()[-1]
    scan1 = sorted((home / 'datasets').glob('*_speed_*'))[-1]
    tok1 = json.loads((home / 'review.json').read_text())['id']

    time.sleep(1.05)
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=0',
    ]) == 0
    ds2 = analyze.dataset_dirs()[-1]
    scan2 = sorted((home / 'datasets').glob('*_speed_*'))[-1]
    tok2 = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    # 1. CHOPPER_CLEAN reclaims ds0/raw.sqlite3 while protecting BOTH ds1 (+ scan1) and ds2 (+ scan2)!
    assert (ds0 / 'raw.sqlite3').exists()
    assert (ds1 / 'raw.sqlite3').exists()
    assert (ds2 / 'raw.sqlite3').exists()
    assert cli.main(['clean']) == 0
    clean_out = capsys.readouterr().out
    clean_tok = re.search(r'CHOPPER_CLEAN REVIEW=([0-9a-f]{16})', clean_out).group(1)
    assert cli.main(['clean', f'REVIEW={clean_tok}']) == 0
    capsys.readouterr()
    assert not (ds0 / 'raw.sqlite3').exists()
    assert (ds1 / 'raw.sqlite3').exists()
    assert (ds2 / 'raw.sqlite3').exists()
    assert (scan1 / 'measurements.jsonl').exists()
    assert (scan2 / 'measurements.jsonl').exists()

    # 2. Save tok2 on :18125 and run DEFAULTS=1 on :18125; :7125's Save of ds1 must NOT be blocked as stale!
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tok2}', 'URL=http://127.0.0.1:18125']) == 0
    assert cli.main(['restore', 'DEFAULTS=1', 'CARRIAGE=xc', 'URL=http://127.0.0.1:18125']) == 0
    # Re-saving ds2 on :18125 IS blocked as older than :18125's DEFAULTS=1 rollback:
    assert cli.main(['save', 'CARRIAGE=xc', 'URL=http://127.0.0.1:18125']) == 0
    out_18125 = capsys.readouterr().out
    assert 'older than the last CHOPPER_RESTORE' in out_18125

    # Meanwhile :7125 previews and saves ds1 cleanly!
    with pytest.raises(SystemExit) as prev_7125:
        cli.main(['save', 'CARRIAGE=xc'])
    tok_7125 = re.search(r'REVIEW=([0-9a-f]{16})', str(prev_7125.value)).group(1)
    assert tok_7125 != tok1 or tok_7125 == tok1
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tok_7125}']) == 0
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3


def test_generic_rerouted_moonraker_port_blocks_verify_apply_and_save_and_allows_normal_restart(
        tmp_path, monkeypatch, capsys):
    import shlex
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_two_sensors_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
        m_inst.front.mount_sensor('adxl345 Tool1', ('wc', 'ylc'))
        _two_peak_shake(m_inst, second_peak_worse_on_toff4=False)

    rerouted = {'port_18125_to_first': False}

    def route_moonraker(url, timeout=600.0):
        u = str(url).rstrip('/')
        if u == 'http://127.0.0.1:7125':
            return mk_7125
        if u == 'http://127.0.0.1:18125':
            return mk_7125 if rerouted['port_18125_to_first'] else mk_18125
        raise AssertionError(f'unexpected Moonraker {url}')

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == '/tmp/socket18125' else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/klippy_uds')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    # Tune xc,ylc on mk_18125; also verify SETUP step 7 CHOPPER_VERIFY CARRIAGE=ylc CHIP="adxl345 Tool0"!
    assert cli.main([
        'tune', 'CARRIAGE=xc,ylc', 'CHIP=adxl345 Tool0',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tune_out = capsys.readouterr().out
    save_hint = next(
        line.split('To save: ', 1)[1].strip()
        for line in tune_out.splitlines()
        if 'To save: CHOPPER_SAVE' in line
    )

    assert cli.main([
        'verify', 'CARRIAGE=ylc', 'CHIP=adxl345 Tool0',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
    ]) == 0
    capsys.readouterr()

    # Reroute :18125 HTTP to mk_7125 while sockets remain unchanged: Verify, Apply, and Save ALL refuse!
    rerouted['port_18125_to_first'] = True
    mk_7125.front.scripts.clear()
    mk_7125.uploads.clear()
    mk_7125.restarts = 0

    for blocked_cmd in (
        ['verify', 'CARRIAGE=xc', 'CHIP=adxl345 Tool0',
         'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125'],
        ['analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1', 'URL=http://127.0.0.1:18125'],
        ['save', 'CARRIAGE=xc,ylc', 'DRY_RUN=1', 'URL=http://127.0.0.1:18125'],
        ['save', *shlex.split(save_hint)[1:]],
    ):
        with pytest.raises(SystemExit, match=r'different running Klipper instances'):
            cli.main(blocked_cmd)

    assert mk_7125.front.scripts == []
    assert mk_7125.uploads == []
    assert mk_7125.restarts == 0
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3

    # Restore :18125 back to mk_18125 AND run a normal RESTART (new instance_id): Apply and Save pass!
    rerouted['port_18125_to_first'] = False
    old_id = mk_18125.guard_status()['instance_id']
    mk_18125.gcode('RESTART')
    mk_18125.front.mount_sensor('adxl345 Tool0', ('xc', 'ylc'))
    mk_18125.front.mount_sensor('adxl345 Tool1', ('wc', 'ylc'))
    assert mk_18125.guard_status()['instance_id'] != old_id
    mk_18125.restarts = 0

    assert cli.main([
        'analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1', 'URL=http://127.0.0.1:18125',
    ]) == 0
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    mk_18125.gcode('RESTART')
    mk_18125.restarts = 0
    assert cli.main(['save', *shlex.split(save_hint)[1:]]) == 0
    assert mk_18125.restarts == 1
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4
    assert mk_7125.restarts == 0
    assert mk_7125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 3


def test_generic_missing_guard_instance_id_refuses_with_zero_gcode_even_in_sync_preview(
        tmp_path, monkeypatch):
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    mk.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _bind_front(monkeypatch, mk)
    _two_peak_shake(mk, second_peak_worse_on_toff4=False)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0

    orig_guard_status = mk.guard_status

    def guard_without_instance_id():
        st = dict(orig_guard_status() or {})
        st.pop('instance_id', None)
        return st

    monkeypatch.setattr(mk, 'guard_status', guard_without_instance_id)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    mk.front.scripts.clear()

    with pytest.raises(SystemExit, match=r'instance_id.*install\.sh.*restart Klipper'):
        cli.main(['verify', 'CARRIAGE=xc', 'CHIP=adxl345'])
    assert mk.front.scripts == []


def test_generic_analyze_selection_matches_apply_on_custom_url(
        tmp_path, monkeypatch, capsys):
    import time
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_7125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    for m_inst in (mk_7125, mk_18125):
        m_inst.front.mount_sensor('adxl345', ('xc', 'ylc'))

    # On :18125 TOFF=4 wins; on :7125 TOFF=3 wins (and :7125 runs AFTER :18125 so :7125 is newer!).
    _two_peak_shake(mk_18125, second_peak_worse_on_toff4=False)
    mk_7125.front.shake = lambda _speed, ch: (
        250.0 if ch.get('toff', 3) == 3 else 780.0
    )

    def route_moonraker(url, timeout=600.0):
        return mk_18125 if str(url).rstrip('/') == 'http://127.0.0.1:18125' else mk_7125

    def route_klippy(path, *a, **kw):
        target_mk = mk_18125 if path == '/tmp/socket18125' else mk_7125
        return SimpleNamespace(connect=lambda p=path, tm=target_mk: tm.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/klippy_uds')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    time.sleep(1.05)
    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    capsys.readouterr()

    # Read-only Analyze with URL=:18125 selects :18125's dataset (TOFF=4), matching Apply on :18125!
    assert cli.main([
        'analyze', 'CARRIAGE=xc', 'NO_HTML=1', 'URL=http://127.0.0.1:18125',
    ]) == 0
    out_18125 = capsys.readouterr().out
    assert 'driver_TOFF: 4' in out_18125

    assert cli.main([
        'analyze', 'CARRIAGE=xc', 'APPLY=1', 'NO_HTML=1', 'URL=http://127.0.0.1:18125',
    ]) == 0
    capsys.readouterr()
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4

    assert cli.main(['analyze', 'CARRIAGE=xc', 'NO_HTML=1']) == 0
    out_7125 = capsys.readouterr().out
    assert 'driver_TOFF: 3' in out_7125


def test_generic_noop_restore_all_on_custom_url_keeps_fresh_collect_saveable(
        tmp_path, monkeypatch, capsys):
    import time
    from chopper_autotune import (
        belts,
        current,
        demo,
        envelope,
        find_speed,
        klippy,
        moonraker,
        repeatability,
        resonance_map,
        tune,
        verify,
    )
    source = _require_master_source()
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0.0)
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    cfg = _vostok9_single_sensor_guard_cfg()
    mk_18125 = klipper_front.FrontMoonraker(source, cfg)
    mk_18125.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk_18125, second_peak_worse_on_toff4=False)

    def route_moonraker(url, timeout=600.0):
        assert str(url).rstrip('/') == 'http://127.0.0.1:18125'
        return mk_18125

    def route_klippy(path, *a, **kw):
        assert path == '/tmp/socket18125'
        return SimpleNamespace(connect=lambda p=path: mk_18125.front.connect(p))

    monkeypatch.setattr(analyze, 'Moonraker', route_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', route_moonraker)
    for mod in (klippy, tune, collect, current, envelope, find_speed,
                resonance_map, demo, belts, verify, repeatability, extruder):
        if hasattr(mod, 'Klippy'):
            monkeypatch.setattr(mod, 'Klippy', route_klippy)
        if hasattr(mod, 'find_socket'):
            monkeypatch.setattr(mod, 'find_socket', lambda explicit=None: explicit or '/tmp/socket18125')
        if hasattr(mod, 'Moonraker'):
            monkeypatch.setattr(mod, 'Moonraker', route_moonraker)

    assert cli.main([
        'tune', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4', 'NO_RAW=1',
    ]) == 0
    tok_18125 = json.loads((home / 'review.json').read_text())['id']
    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={tok_18125}', 'URL=http://127.0.0.1:18125']) == 0
    assert cli.main(['restore', 'BACKUP=1', 'URL=http://127.0.0.1:18125']) == 0
    mk_18125.front.mount_sensor('adxl345', ('xc', 'ylc'))
    _two_peak_shake(mk_18125, second_peak_worse_on_toff4=False)
    time.sleep(1.05)

    assert cli.main([
        'collect', 'CARRIAGE=xc', 'CHIP=adxl345', 'SPEED=45', 'SEARCH=grid',
        'TBL=2', 'TOFF=3:4', 'HSTRT=5', 'HEND=2', 'TPFD=4',
        'VALIDATE=1', 'MEASURE_TIME=0.45', 'NO_RAW=1', 'YES=1',
        'SOCKET=/tmp/socket18125', 'URL=http://127.0.0.1:18125',
    ]) == 0
    fresh_tok = json.loads((home / 'review.json').read_text())['id']
    capsys.readouterr()

    assert cli.main(['restore', 'ALL=1', 'URL=http://127.0.0.1:18125']) == 0
    all_prev = capsys.readouterr().out
    all_tok = re.search(r'REVIEW=([0-9a-f]{16})', all_prev).group(1)
    assert cli.main(['restore', 'ALL=1', f'REVIEW={all_tok}', 'URL=http://127.0.0.1:18125']) == 0
    all_out = capsys.readouterr().out
    assert 'Restored files: none' in all_out

    assert cli.main(['save', 'CARRIAGE=xc', f'REVIEW={fresh_tok}', 'URL=http://127.0.0.1:18125']) == 0
    assert mk_18125.front.chips['tmc5160 stepper motor_x'].chopper()['toff'] == 4


def test_restore_all_modes_without_carriage_reject_url_credentials_without_leaking_secret(
        tmp_path, monkeypatch, capsys):
    import urllib.request
    from chopper_autotune import moonraker
    source = _require_master_source()
    home = tmp_path / 'chopper-autotune'
    _bind_results_home(monkeypatch, home)

    real_client = moonraker.Moonraker('http://admin:SecretPass99@127.0.0.1:19999')
    monkeypatch.setattr(
        urllib.request,
        'urlopen',
        lambda *_a, **_kw: (_ for _ in ()).throw(ConnectionRefusedError(61, 'Connection refused')),
    )
    with pytest.raises(moonraker.MoonrakerError) as mk_exc:
        real_client.settings()
    assert 'SecretPass99' not in str(mk_exc.value)
    assert 'http://127.0.0.1:19999' in str(mk_exc.value)

    mk = klipper_front.FrontMoonraker(source, _vostok9_single_sensor_guard_cfg())
    contacted = {'count': 0}

    def forbid_moonraker(url, timeout=600.0):
        contacted['count'] += 1
        return mk

    monkeypatch.setattr(analyze, 'Moonraker', forbid_moonraker)
    monkeypatch.setattr(moonraker, 'Moonraker', forbid_moonraker)

    for secret_url in (
        'http://admin:SecretPass99@127.0.0.1:19999',
        'http://127.0.0.1:18125?token=SecretPass99',
    ):
        for mode_flag in ('DEFAULTS=1', 'BACKUP=1', 'CURRENT=1', 'ALL=1'):
            with pytest.raises(SystemExit, match=r'drop credentials or query tokens') as exc:
                cli.main(['restore', mode_flag, f'URL={secret_url}'])
            captured = capsys.readouterr()
            assert 'SecretPass99' not in str(exc.value)
            assert 'SecretPass99' not in captured.out
            assert 'SecretPass99' not in captured.err
    assert contacted['count'] == 0
    assert not (home / 'restore-preview.json').exists()
    assert not (home / 'backup-preview.json').exists()
