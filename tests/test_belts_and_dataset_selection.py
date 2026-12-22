"""Regression tests for belt frame/harmonic ambiguity, dataset discovery, and AUDIBLE_WEIGHT."""
from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path

import numpy as np
import pytest

from chopper_autotune import analyze, belts as belts_mod, collect as collect_mod, search, tmc
from chopper_autotune.belts import load_state
from test_belts import pluck_pair, pluck_session


def _load_check_module():
    path = Path(__file__).resolve().parents[1] / 'check.py'
    spec = importlib.util.spec_from_file_location('check_cli', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _synth_pluck_window(tones, rot, fs=3200.0, total=4.8, burst_at=1.8, burst_len=0.8):
    ex, ey = rot
    ez = np.cross(ex, ey)
    t = np.arange(0, total, 1.0 / fs)
    rng = np.random.default_rng(11)
    acc = rng.normal(0.0, 0.01, (t.size, 3))
    mask = (t >= burst_at) & (t < burst_at + burst_len)
    env = np.exp(-(t[mask] - burst_at) / 0.25)
    axes = {'X': ex, 'Y': ey, 'Z': ez}
    for freq, amp, axis_name in tones:
        vec = axes[axis_name]
        acc[mask] += (amp * np.sin(2.0 * np.pi * freq * t[mask]) * env)[:, None] * vec[None, :]
    return np.column_stack([t, acc])


def test_vertical_frame_line_does_not_mask_polarized_belt_gap_and_withholds_equal_state(
        tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(belts_mod, 'STATE', str(tmp_path / 'belts.json'))
    real_pluck_tones = belts_mod.pluck_tones
    ex = np.array([1.0, 0.0, 0.0])
    ey = np.array([0.0, 1.0, 0.0])
    rot = (ex, ey)

    quiet = _synth_pluck_window([], rot, total=2.8, burst_at=0.5, burst_len=0.1)
    pluck_a = _synth_pluck_window(
        [(107.5, 1.0, 'X'), (215.0, 0.6, 'X'), (55.0, 0.35, 'Z')],
        rot,
    )
    pluck_b = _synth_pluck_window(
        [(112.5, 1.0, 'X'), (225.0, 0.6, 'X'), (55.0, 0.35, 'Z')],
        rot,
    )

    _, _, run = pluck_session(monkeypatch)
    monkeypatch.setattr(belts_mod, 'pluck_tones', real_pluck_tones)
    monkeypatch.setattr(belts_mod, 'machine_axes', lambda hw, kl: rot)
    captures = iter([
        (0.0, quiet),
        (0.0, pluck_a),
        (0.0, pluck_a),
        (0.0, pluck_b),
        (0.0, pluck_b),
    ])
    monkeypatch.setattr(collect_mod, 'capture_stream', lambda *a, **kw: next(captures))

    assert run() == 0
    out = capsys.readouterr().out
    assert 'Ambiguous peaks: directed A 107.' in out and '/ B 112.' in out
    assert 'shared peak A 54.' in out or 'shared peak A 55.' in out
    assert load_state() is None


@pytest.mark.parametrize('polarized', [True, False])
def test_three_harmonic_comb_keeps_fundamental_pair(tmp_path, monkeypatch, polarized):
    monkeypatch.setattr(belts_mod, 'STATE', str(tmp_path / 'belts.json'))
    if polarized:
        a = [(110.0, 120.0, 0.9, 0.1), (220.0, 140.0, 0.9, 0.1), (440.0, 80.0, 0.9, 0.1)]
        b = [(112.0, 120.0, 0.9, 0.1), (224.0, 140.0, 0.9, 0.1), (448.0, 80.0, 0.9, 0.1)]
    else:
        a = [(110.0, 120.0), (220.0, 140.0), (440.0, 80.0)]
        b = [(112.0, 120.0), (224.0, 140.0), (448.0, 80.0)]
    assert pluck_pair(monkeypatch, a, b) == 0
    state = load_state()
    assert state is not None
    assert (state['A'], state['B']) == (110.0, 112.0)


def test_check_latest_runs_accepts_same_second_numeric_suffix_and_rejects_nonstandard_names(
        tmp_path):
    check_mod = _load_check_module()
    stamp = 1_700_000_000

    def make_ds(name, mtime=stamp):
        folder = tmp_path / name
        folder.mkdir()
        manifest = folder / 'manifest.json'
        manifest.write_text(json.dumps({'axis': 'x'}))
        os.utime(manifest, (mtime, mtime))
        os.utime(folder, (mtime, mtime))
        return folder

    make_ds('20261222_120000_x')
    x2 = make_ds('20261222_120000_x_2')
    x10 = make_ds('20261222_120000_x_10')
    make_ds('20261222_120000_speed_y')
    sy2 = make_ds('20261222_120000_speed_y_2')
    for ignored in ('20261222_120000_x_0', '20261222_120000_x_1',
                    '20261222_120000_x_02', '20261222_120000_x_custom'):
        make_ds(ignored, mtime=stamp + 100)

    assert check_mod.latest_runs(tmp_path) == [sy2, x10]
    x10.rename(tmp_path / 'archived_x10')
    assert check_mod.latest_runs(tmp_path) == [sy2, x2]


def test_dataset_dirs_prefers_real_directory_over_symlink_independent_of_iterdir_order(
        tmp_path, monkeypatch):
    stamp = 1_700_000_000
    for name in ('alpha', 'beta'):
        folder = tmp_path / name
        folder.mkdir()
        manifest = folder / 'manifest.json'
        manifest.write_text(json.dumps({'axis': 'x', 'search': 'descent'}))
        os.utime(manifest, (stamp, stamp))
        os.utime(folder, (stamp, stamp))
    zulu = tmp_path / 'zulu'
    zulu.symlink_to(tmp_path / 'alpha')

    orders = [
        [zulu, tmp_path / 'alpha', tmp_path / 'beta'],
        [tmp_path / 'alpha', tmp_path / 'beta', zulu],
        [tmp_path / 'beta', zulu, tmp_path / 'alpha'],
    ]
    real_iterdir = Path.iterdir
    for order in orders:
        monkeypatch.setattr(
            Path, 'iterdir',
            lambda self, seq=order: iter(seq) if self == tmp_path else real_iterdir(self),
        )
        assert analyze.dataset_dirs([tmp_path]) == [tmp_path / 'alpha', tmp_path / 'beta']


def test_frequency_margin_penalty_never_exceeds_audible_weight_when_audible_candidates_participate():
    driver = tmc.DRIVERS['2209']
    below = tmc.Chopper(3, 5, 2, 0)   # 26.79 kHz (< 30 kHz)
    above = tmc.Chopper(3, 4, 2, 0)   # 31.25 kHz (above 30 kHz, inside CAUTION_RATIO margin)
    assert tmc.chopper_freq_hz(below, driver) == pytest.approx(26785.7, abs=1.0)
    assert tmc.chopper_freq_hz(above, driver) == pytest.approx(31250.0, abs=1.0)
    assert tmc.effective_hysteresis(below) == tmc.effective_hysteresis(above)

    zero = tmc.Hearing(limit_hz=30000.0, weight=0.0, skip=False)
    assert search.penalized_score(above, [100.0], driver, zero) == pytest.approx(
        search.penalized_score(below, [100.0], driver, zero))

    tiny = tmc.Hearing(limit_hz=30000.0, weight=0.01, skip=False)
    assert search.penalized_score(above, [100.0], driver, tiny) < search.penalized_score(
        below, [100.0], driver, tiny)

    default = tmc.Hearing(limit_hz=30000.0, weight=0.25, skip=False)
    assert search.penalized_score(above, [100.0], driver, default) == pytest.approx(104.5833333)
    assert search.penalized_score(below, [100.0], driver, default) == pytest.approx(125.0)


def test_skip_audible_and_hysteresis_edge_penalty_stay_unchanged_at_zero_audible_weight():
    driver = tmc.DRIVERS['2209']
    above_with_hyst = tmc.Chopper(3, 4, 5, 2)  # 31.25 kHz, h_eff = 5
    caution = 30000.0 * tmc.CAUTION_RATIO
    hyst_part = tmc.HYST_EDGE_WEIGHT * tmc.effective_hysteresis(above_with_hyst) / tmc.HYST_CAP
    freq_part = tmc.FREQ_MARGIN_WEIGHT * (caution - 31250.0) / (caution - 30000.0)

    skip_zero = tmc.Hearing(limit_hz=30000.0, weight=0.0, skip=True)
    assert tmc.edge_penalty(above_with_hyst, driver, skip_zero) == pytest.approx(freq_part + hyst_part)

    noskip_zero = tmc.Hearing(limit_hz=30000.0, weight=0.0, skip=False)
    assert tmc.edge_penalty(above_with_hyst, driver, noskip_zero) == pytest.approx(hyst_part)
