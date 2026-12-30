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
    assert rev_data['id'] not in html_text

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
run_current: 1.5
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
    host_steppers = [m['stepper'] for m in report_json['host']['motors']]
    assert host_steppers == [
        'generic_x_stepper_1',
        'generic_x_stepper_2',
        'generic_y_stepper_1',
        'generic_y_stepper_2',
    ]
    modes = [r['mode'] for r in report_json['runs']]
    assert {'find-speed', 'tuning', 'verify'} <= set(modes)
    assert all(r.get('kinematics') == 'generic_cartesian' for r in report_json['runs'])
