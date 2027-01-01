"""Single-guarantee regression tests for analytics, instruments, installer, Moonraker, and UI."""
import argparse
import http.client
import io
from pathlib import Path
import subprocess
from types import SimpleNamespace
import urllib.request

import numpy as np
import pytest

from chopper_autotune import (belts, check_results, current, envelope, metrics, moonraker,
                              parameters, repeats, step_edges, tmc)
from chopper_autotune.dataset import measurement_id
from test_installer import installer
from test_macro_conflicts import built_panel, panel_module


def test_belts_resolve_pair_prefers_root_fundamental_when_three_harmonics_exist():
    fams_a = [
        {'freq': 110.0, 'cls': 'X', 'tries': 2, 'snr': 80.0},
        {'freq': 220.0, 'cls': 'X', 'tries': 3, 'snr': 200.0},
        {'freq': 440.0, 'cls': 'X', 'tries': 2, 'snr': 60.0},
    ]
    fams_b = [
        {'freq': 112.0, 'cls': 'X', 'tries': 2, 'snr': 85.0},
        {'freq': 224.0, 'cls': 'X', 'tries': 3, 'snr': 210.0},
        {'freq': 448.0, 'cls': 'X', 'tries': 2, 'snr': 55.0},
    ]
    pair = belts.resolve_pair(fams_a, fams_b)
    assert pair is not None
    assert (pair[0]['freq'], pair[1]['freq']) == (110.0, 112.0)


def test_belts_dominant_rejects_all_zero_and_nan_contaminated_spectra():
    freqs = np.linspace(10.0, 200.0, 191)
    with pytest.raises(SystemExit, match='no spectrum'):
        belts.dominant(freqs, np.zeros_like(freqs), (30.0, 180.0))
    contaminated = np.ones_like(freqs)
    contaminated[80] = np.nan
    with pytest.raises(SystemExit, match='no spectrum'):
        belts.dominant(freqs, contaminated, (30.0, 180.0))


def test_belts_window_tones_returns_empty_on_non_finite_or_zero_median_signal():
    t = np.arange(3840) / 3200.0
    underflow = np.column_stack([1e-163 * np.sin(2 * np.pi * 120.0 * t),
                                 np.zeros(3840), np.zeros(3840)])
    tones = belts._window_tones(underflow, 3200.0, (40.0, 400.0), 6)
    assert all(np.isfinite(snr) for _, snr in tones)
    assert belts._window_tones(np.zeros((3840, 3)), 3200.0, (2000.0, 3000.0), 6) == []


def test_belts_polar_class_picks_stronger_axis_when_non_orthogonal_shares_both_exceed_cutoff():
    assert belts.polar_class((120.0, 50.0, 0.66, 0.92)) == 'Y'
    assert belts.polar_class((120.0, 50.0, 0.70, 0.70)) == '?'


@pytest.mark.parametrize('min_freq, max_freq, rate', [
    (200.0, 100.0, 2.0),
    (100.0, 100.0, 2.0),
    (-10.0, 100.0, 2.0),
    (30.0, 200.0, 0.0),
    (30.0, 200.0, float('nan')),
])
def test_check_belts_rejects_invalid_sweep_bounds_before_motion(min_freq, max_freq, rate):
    args = argparse.Namespace(
        tolerance=5.0, sweep=True, min_freq=min_freq, max_freq=max_freq, hz_per_sec=rate,
    )
    with pytest.raises(SystemExit):
        parameters.check_belts(args)


def test_current_recommendation_rounds_up_so_margin_one_covers_threshold(monkeypatch):
    kl = SimpleNamespace(
        settings=lambda: {
            'printer': {'kinematics': 'cartesian', 'max_velocity': '300', 'max_accel': '3000'},
            'stepper_x': {'position_min': '0', 'position_max': '200', 'rotation_distance': '40',
                          'microsteps': '16'},
            'tmc2209 stepper_x': {'run_current': '0.80'},
        },
        gcode=lambda script: None,
        homed_axes=lambda: 'xy',
    )
    hw = SimpleNamespace(
        driver=tmc.DRIVERS['2209'], stepper='stepper_x', motor='A', kinematics='cartesian',
        axis_span=200.0, center=(100.0, 100.0), max_accel=3000.0, display=False,
        baseline={'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}, stealth=None, autotune=None,
        settled=False,
    )
    monkeypatch.setattr(current, 'detect_hardware', lambda kl_, m, accel=False: hw)
    monkeypatch.setattr(current, 'live_limits', lambda kl_: {'max_velocity': 300.0, 'max_accel': 3000.0})
    monkeypatch.setattr(current, 'planned_limits', lambda *args: None)
    monkeypatch.setattr(current, 'check_xy_path', lambda *args: None)
    monkeypatch.setattr(current, 'refuse_if_printing', lambda *args: None)
    monkeypatch.setattr(current, 'refuse_blind_z_hop', lambda *args: None)
    monkeypatch.setattr(current, 'ThermalGuard',
                        lambda *args: SimpleNamespace(preflight=lambda: None, check=lambda: None))
    monkeypatch.setattr(current, 'check_currents', lambda *args: None)
    monkeypatch.setattr(current, 'motion_restores', lambda *args: [])
    monkeypatch.setattr(current, 'home_xy', lambda *args: None)
    monkeypatch.setattr(current, 'free_strokes', lambda *args: None)
    monkeypatch.setattr(current, 'run_restore', lambda *steps, **kwargs: [s() for s in steps] or True)
    monkeypatch.setattr(current, 'run_rung', lambda *args, **kwargs: None)
    monkeypatch.setattr(current, 'bisect_threshold', lambda holds, lo, hi, res: 0.362)
    saved = {}
    monkeypatch.setattr(current, 'save_json', lambda path, data, merge=False: saved.update(data))
    monkeypatch.setattr(current.review, 'publish_measurement', lambda *args: 'CHOPPER_SAVE MOTOR=A REVIEW=abc')

    slips = iter([0.0, 1.0])
    monkeypatch.setattr(current, 'Referee', lambda *args: SimpleNamespace(
        home_start=lambda: None,
        calibrate=lambda: None,
        slipped=lambda: next(slips, 0.0),
    ))
    args = argparse.Namespace(
        axis='x', margin=1.0, per_motor=True, min_current=0.30, resolution=0.001,
        accel=3000.0, dry_run=False, yes=True, save=False, url='http://127.0.0.1:7125',
    )
    assert current.current_tune(kl, args) == 0
    assert saved['A']['recommended'] == 0.37


def test_envelope_deduplicates_low_base_accel_rungs_and_avoids_zero_recommendation():
    rungs = envelope.accel_rungs(100.0)
    assert len(rungs) == len(set(rungs))
    assert all(a > 0 for a in envelope.accel_rungs(30.0))
    rec = envelope.recommend_limits(
        {'A': 200}, {'A': 100}, kinematics='cartesian', shaper={}, printer_now={},
    )
    assert rec['max_accel'] > 0


def test_metrics_reject_nan_accelerometer_samples():
    data = np.column_stack([np.linspace(0.0, 1.0, 64), np.ones(64), np.zeros(64), np.zeros(64)])
    data[10, 1] = np.nan
    with pytest.raises(ValueError, match='non-finite'):
        metrics.vibration_score(data, 0.1)
    with pytest.raises(ValueError, match='non-finite'):
        metrics.transients(data)


def test_repeats_handles_zero_median_and_zero_scatter_repeats():
    zero_series = repeats.series([0.0, 0.0], None)
    assert zero_series['range_pct'] == 0.0
    exact_match = repeats.compare([100.0, 100.0], [100.0, 100.0], 10.0)
    assert exact_match['within_range'] is True
    single_vs_pair = repeats.compare([100.0], [90.0, 110.0], 10.0)
    assert single_vs_pair['within_range'] is False


def test_step_edges_accepts_post_colon_inverted_can_pin_and_rejects_double_bang():
    assert step_edges._mcu('EBBCan:!PD0') == 'mcu EBBCan'
    with pytest.raises(ValueError):
        step_edges._mcu('!EBBCan:!PD0')


def test_check_results_clears_failed_issue_when_tuning_move_is_retried_cleanly(tmp_path):
    stock = tmc.Chopper(2, 3, 5, 0)
    tuned = tmc.Chopper(2, 4, 5, 0)
    failed_id = measurement_id(tuned, 60, 0, 1)
    rows = [
        {'id': failed_id, 'kind': 'move', 'status': 'failed', 'error': 'timeout'},
    ]
    for combo, val in ((stock, 900.0), (tuned, 500.0)):
        for direction in (1, -1):
            rows.append({
                'id': measurement_id(combo, 60, 0, direction),
                'kind': 'move', 'status': 'ok', 'speed': 60, 'iteration': 0,
                'direction': direction, **combo.fields(),
                'score': {'median_magnitude': val, 'clicks': 0},
            })
    from test_check_results import write_run
    write_run(tmp_path, {'search': 'descent', 'winner': tuned.fields()}, rows)
    report = check_results.summarize(tmp_path)
    assert report['quality']['failed'] == 1
    assert report['quality']['all_failures_retried'] is True
    assert 'failed' not in report['issues']


def test_installer_detects_hyphenated_secondary_printer_and_allows_telegram_helper(monkeypatch):
    def fake_output(*args, **kwargs):
        return (
            'Id=klipper.service\nLoadState=loaded\nActiveState=active\nMainPID=100\n\n'
            'Id=moonraker-telegram-bot.service\nLoadState=loaded\nActiveState=active\nMainPID=101\n'
        )

    monkeypatch.setattr(subprocess, 'check_output', fake_output)
    assert 'klipper' in installer.services()

    def multi_printer(*args, **kwargs):
        return (
            'Id=klipper.service\nLoadState=loaded\nActiveState=active\nMainPID=100\n\n'
            'Id=klipper-voron_2.service\nLoadState=loaded\nActiveState=active\nMainPID=102\n'
        )

    monkeypatch.setattr(subprocess, 'check_output', multi_printer)
    with pytest.raises(RuntimeError, match='supports one printer only'):
        installer.services()


def test_moonraker_uses_collision_safe_boundary_and_wraps_delete_http_errors(monkeypatch):
    mk = moonraker.Moonraker('http://127.0.0.1:7125')
    captured = {}

    def fake_urlopen(req, timeout=0):
        if req.get_method() == 'DELETE':
            raise http.client.RemoteDisconnected('closed')
        captured['ctype'] = req.get_header('Content-type')
        captured['body'] = req.data.read().decode()
        return io.BytesIO(b'{}')

    monkeypatch.setattr(urllib.request, 'urlopen', fake_urlopen)
    content = 'line with ----chopper-autotune-boundary inside config\n'
    mk.upload_config('printer.cfg', content)
    boundary = captured['ctype'].split('boundary=', 1)[1]
    assert boundary not in content

    with pytest.raises(moonraker.MoonrakerError, match='invalid config filename'):
        mk.upload_config('bad"name.cfg', 'x')

    with pytest.raises(moonraker.MoonrakerError, match='cannot delete'):
        mk.delete_config('old.cfg')


def test_panel_activate_and_stop_close_open_restore_submenu(panel_module, built_panel):
    panel = built_panel('[tmc2209 stepper_x]\ndriver_toff: 7\n')
    panel.show_restore()
    assert panel.restore_menu.get_visible()
    assert not panel.grid.get_visible()

    panel.activate()
    assert not panel.restore_menu.get_visible()
    assert panel.grid.get_visible()

    panel.show_restore()
    panel.stop(None)
    assert not panel.restore_menu.get_visible()
    assert panel.grid.get_visible()
