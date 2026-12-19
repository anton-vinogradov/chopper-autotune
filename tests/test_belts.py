import os

import pytest
import numpy as np

from chopper_autotune import belts as belts_mod
from chopper_autotune.belts import (CAPTURE, capture_span, dominant, gap_pct, insensitive,
                                    load_state, progress_message, save_state,
                                    tension_newtons, verdict, wait_for_capture, welch_psd)


def _raw_csv(path, freq, fs=3200.0, seconds=1.5, tones=None):
    """A Klipper-style raw-accel CSV with sine tone(s) on one axis."""
    t = np.arange(0, seconds, 1 / fs)
    ax = np.zeros_like(t)
    for f, amp in (tones or [(freq, 1.0)]):
        ax += amp * np.sin(2 * np.pi * f * t)
    rows = np.column_stack([t, ax, np.zeros_like(t), np.zeros_like(t)])
    with open(path, 'w') as fh:
        fh.write('#time,accel_x,accel_y,accel_z\n')
        for r in rows:
            fh.write('%.6f,%.4f,%.4f,%.4f\n' % tuple(r))


def response(path, band):
    """The sweep's resonance from its capture."""
    return dominant(*welch_psd(path), band)


def test_the_response_is_the_tone(tmp_path):
    csv = tmp_path / 'raw.csv'
    _raw_csv(str(csv), freq=130.0)
    peak, binwidth = response(str(csv), band=(20.0, 200.0))
    assert abs(peak - 130.0) <= binwidth        # within one FFT bin


def test_the_response_keeps_to_the_band(tmp_path):
    # a strong tone outside the band must not be picked
    csv = tmp_path / 'raw.csv'
    _raw_csv(str(csv), freq=250.0)
    peak, _ = response(str(csv), band=(20.0, 200.0))
    assert peak <= 200.0


def test_the_response_is_stable_on_a_comb(tmp_path):
    """A real belt answers with a comb of near-equal span modes (measured 138/153/162 within
    8%); a bare argmax jitters between the teeth as their heights breathe run-to-run. The
    centroid must land mid-cluster and move only slightly when the tallest tooth flips."""
    a = tmp_path / 'a.csv'
    b = tmp_path / 'b.csv'
    _raw_csv(str(a), None, seconds=3.0, tones=[(138, 0.77), (153, 0.96), (162, 1.0)])
    _raw_csv(str(b), None, seconds=3.0, tones=[(138, 0.77), (153, 1.0), (162, 0.96)])
    peak_a, _ = response(str(a), band=(20.0, 200.0))
    peak_b, _ = response(str(b), band=(20.0, 200.0))
    assert 145.0 <= peak_a <= 165.0
    assert abs(peak_a - peak_b) < 5.0       # argmax would jump 162 -> 153 (9 Hz)


def test_capture_span_reads_the_edges(tmp_path):
    csv = tmp_path / 'raw.csv'
    _raw_csv(str(csv), freq=100.0, seconds=2.0)
    assert capture_span(str(csv)) == pytest.approx(2.0, abs=0.01)


def test_wait_for_capture_rejects_a_truncated_sweep(tmp_path):
    # size is stable but the capture covers only 2 s of an expected 60 s sweep
    csv = tmp_path / 'raw_data_beltA.csv'
    _raw_csv(str(csv), freq=100.0, seconds=2.0)
    with pytest.raises(SystemExit, match='incomplete'):
        wait_for_capture(str(tmp_path / 'raw_data_*beltA*.csv'), min_span_sec=60.0, timeout=2.5)


def test_verdict_matched_and_gap():
    assert 'matched' in verdict(155.0, 153.0)                  # ~1.3% apart
    m = verdict(155.0, 133.0)                                  # ~15% apart, B lower
    assert 'GAP' in m and 'diagonal B responds lower' in m
    # honesty: no tighten order, and the structural caveat is spelled out
    assert 'Tighten belt' not in m and 'structural' in m and 'pluck test' in m
    assert 'diagonal A responds lower' in verdict(133.0, 155.0)


def test_verdict_tolerance_is_configurable():
    # 8% apart: matched under a 10% tolerance, a gap under the 5% default
    assert 'matched' in verdict(104.0, 96.0, tolerance=10.0)
    assert 'GAP' in verdict(104.0, 96.0, tolerance=5.0)


def test_insensitive_flags_a_frozen_response():
    # nothing moved since the last run -> the tension-does-not-track warning fires
    assert insensitive({'A': 153.5, 'B': 131.0}, {'A': 153.7, 'B': 131.4})
    # a belt actually moved -> no warning
    assert not insensitive({'A': 153.7, 'B': 142.0}, {'A': 153.7, 'B': 131.4})
    # no previous run -> nothing to compare
    assert not insensitive({'A': 153.7, 'B': 131.4}, None)


def test_wait_for_capture_returns_a_settled_file(tmp_path):
    csv = tmp_path / 'raw_data_beltA.csv'
    _raw_csv(str(csv), freq=100.0, seconds=2.0)
    assert wait_for_capture(str(tmp_path / 'raw_data_*beltA*.csv'),
                            min_span_sec=1.5, timeout=5.0) == str(csv)


def test_the_sweep_capture_is_found_in_klippy_tmpdir(tmp_path, monkeypatch):
    # Kalico's TEST_RESONANCES writes the raw file to klippy's TMPDIR, which the tool inherits
    import tempfile
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    csv = tmp_path / 'raw_data_beltA.csv'
    _raw_csv(str(csv), freq=100.0, seconds=2.0)
    found = wait_for_capture(CAPTURE % 'A', min_span_sec=1.5, timeout=5.0)
    assert os.path.realpath(found) == os.path.realpath(str(csv))


def test_wait_for_capture_times_out_on_nothing(tmp_path):
    # where it looked: no [resonance_tester] option sets the output directory
    with pytest.raises(SystemExit, match=r'0s of the 0s sweep flushed in .*raw_data_\*\.csv$'):
        wait_for_capture(str(tmp_path / 'raw_data_*.csv'), timeout=0.8)


def test_belts_macro_args_translate():
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    args = parser.parse_args(_gcode_args(
        ['belts', 'MIN_FREQ=40', 'MAX_FREQ=180', 'TOLERANCE=8', 'DRY_RUN=1'],
        boolean_flags(parser)))
    assert (args.min_freq == 40 and args.max_freq == 180 and args.tolerance == 8
            and args.dry_run)


def test_progress_message_first_run_and_delta():
    # first run: no previous state -> gap and which diagonal is lower, no delta, no order
    first = progress_message(156.0, 132.0, prev=None)
    assert 'B lower' in first and 'gap 16.7%' in first and '156/132Hz' in first
    assert '->' not in first and 'Tighten' not in first
    # second run: B came up 9 Hz -> show the change per belt and the closing gap
    second = progress_message(156.0, 141.0, prev={'A': 156.0, 'B': 132.0})
    assert 'B+9' in second and 'A+0' in second
    assert '16.7->' in second and 'B lower' in second


def test_progress_message_matched():
    msg = progress_message(156.0, 154.0, prev={'A': 156.0, 'B': 141.0})
    assert msg.startswith('Diag matched') and 'B+13' in msg


def test_gap_pct():
    assert gap_pct(156.0, 132.0) == pytest.approx(16.67, abs=0.1)
    assert gap_pct(150.0, 150.0) == 0.0


def test_state_round_trips(tmp_path, monkeypatch):
    monkeypatch.setattr(belts_mod, 'STATE', str(tmp_path / 'belts.json'))
    assert load_state() is None                      # nothing yet
    save_state(156.0, 132.0)
    assert load_state() == {'A': 156.0, 'B': 132.0, 'harmonic_order': None,
                            'gap_pct': pytest.approx(100 / 6)}


def test_tension_newtons():
    # T = mu * (2 L f)^2: GT2 6mm, 35 cm span, 104.6 Hz -> ~41 N
    t = tension_newtons(104.6, span_cm=35.0, mu_g_per_m=7.7)
    assert t == pytest.approx(41.3, abs=1.0)
    # tension goes as f^2: +5% frequency -> ~+10% tension
    assert tension_newtons(109.8, 35.0, 7.7) / t == pytest.approx(1.10, abs=0.01)


def _pluck_samples(freq, fs=3200.0, total=4.8, burst_at=2.0, burst_len=0.6, amp=1.0,
                   ambient_freq=None):
    """A pluck capture: a decaying tone burst somewhere inside a long window, plus an
    optional always-on ambient line (a fan)."""
    t = np.arange(0, total, 1 / fs)
    ax = 0.02 * np.random.default_rng(7).standard_normal(t.size)
    burst = (t >= burst_at) & (t < burst_at + burst_len)
    ax[burst] += amp * np.sin(2 * np.pi * freq * t[burst]) * np.exp(-(t[burst] - burst_at) / 0.2)
    if ambient_freq:
        ax += 0.15 * np.sin(2 * np.pi * ambient_freq * t)
    return np.column_stack([t, ax, np.zeros_like(t), np.zeros_like(t)])


def test_pluck_tones_finds_a_short_burst_in_a_long_window():
    # a weak 0.6 s ring inside 4.8 s: a whole-window FFT dilutes it (the measured
    # "nothing heard" failure); the sub-window scan must catch it
    samples = _pluck_samples(246.0, amp=0.4)
    tones = belts_mod.pluck_tones(samples)
    assert tones and abs(tones[0][0] - 246.0) < 3.0


def test_pluck_tones_excludes_the_ambient_line():
    # a persistent ~600 Hz line (measured on the rig) must not be reported as a pluck
    samples = _pluck_samples(246.0, amp=0.4, ambient_freq=600.0)
    quiet = _pluck_samples(0.0, amp=0.0, ambient_freq=600.0)
    ambient = belts_mod.pluck_tones(quiet)
    assert any(abs(f - 600.0) < 6.0 for f, _ in ambient)
    tones = belts_mod.pluck_tones(samples, ambient=ambient)
    assert tones and abs(tones[0][0] - 246.0) < 3.0
    assert all(abs(f - 600.0) > 6.0 for f, _ in tones)


def test_pluck_macro_args_translate():
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    # pluck is the default
    args = parser.parse_args(_gcode_args(['belts', 'SPAN=35', 'PLUCKS=6'], boolean_flags(parser)))
    assert not args.sweep and args.span == 35 and args.plucks == 6 and args.mu == 7.7
    # the sweep diagnostic is now the opt-in
    args = parser.parse_args(_gcode_args(['belts', 'SWEEP=1'], boolean_flags(parser)))
    assert args.sweep
    assert not parser.parse_args(_gcode_args(['belts'], boolean_flags(parser))).sweep


def test_belts_show_args():
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    # SHOW=B -> just jog belt B; case-insensitive
    args = parser.parse_args(_gcode_args(['belts', 'SHOW=B'], boolean_flags(parser)))
    assert args.show == 'b'


def test_two_plucks_agree_within_the_scatter_of_the_pump_lines():
    from chopper_autotune.belts import tone_families
    # field: front-span pump tries landed 308.3 and 301.6 (2.2% apart) and were
    # rejected at 2% — the pump lines scatter wider than the fundamentals
    assert [family['tries'] for family in tone_families([[(308.3, 50.0)], [(301.6, 50.0)]])] == [2]
    assert tone_families([[(308.3, 50.0)], [(295.0, 50.0)]]) == []    # 4.4%: a real disagreement


def test_state_default_paths_split_pluck_from_sweep():
    # belts.json is what the panel renders as TENSION — the sweep's structural
    # frequencies must live in their own file (the falsified reading, measured)
    assert belts_mod.SWEEP_STATE != belts_mod.STATE


def test_polar_class_names_the_clean_axis():
    from chopper_autotune.belts import polar_class
    assert polar_class((285.0, 150.0, 0.9, 0.1)) == 'X'
    assert polar_class((285.0, 150.0, 0.2, 0.8)) == 'Y'
    assert polar_class((285.0, 150.0, 0.5, 0.5)) == '?'   # mixed = structural mode
    assert polar_class((285.0, 150.0)) == '?'             # no polarization data


def test_window_tones_polarization_follows_the_motion_axis():
    import numpy as np

    from chopper_autotune.belts import _window_tones
    fs, seconds = 3200.0, 1.2
    t = np.arange(int(fs * seconds)) / fs
    tone = np.sin(2 * np.pi * 285.0 * t)
    # motion purely along chip axis 0; machine X mapped to that axis
    acc = np.stack([tone * 4000, np.random.default_rng(1).normal(0, 3, t.size),
                    np.random.default_rng(2).normal(0, 3, t.size)], axis=1)
    rot = (np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]))
    tones = _window_tones(acc, fs, (40.0, 1000.0), 3, rot=rot)
    assert tones and abs(tones[0][0] - 285.0) < 2.0
    assert tones[0][2] > 0.9                              # X share dominates


def test_axis_direction_pca_separates_a_45_degree_mount():
    # per-axis RMS reads both jogs of a 45deg-mounted chip as the same direction;
    # the principal component keeps the sign and tells them apart
    import numpy as np
    fs = 3200.0
    t = np.arange(int(fs * 1.0)) / fs
    burst = np.sin(2 * np.pi * 30 * t) * 2000
    x_jog = np.stack([burst * 0.707, burst * 0.707, np.zeros_like(burst)], axis=1)
    y_jog = np.stack([burst * 0.707, -burst * 0.707, np.zeros_like(burst)], axis=1)

    def pca(acc):
        _, vecs = np.linalg.eigh(np.cov(acc.T))
        return vecs[:, -1]

    ex, ey = pca(x_jog), pca(y_jog)
    assert abs(float(np.dot(ex, ey))) < 0.1          # orthogonal, as they truly are
    rms = lambda a: np.sqrt((a ** 2).mean(axis=0)) / np.linalg.norm(np.sqrt((a ** 2).mean(axis=0)))
    assert abs(float(np.dot(rms(x_jog), rms(y_jog)))) > 0.9   # the bug PCA fixes


def test_exclude_ambient_handles_polarized_tuples():
    from chopper_autotune.belts import exclude_ambient
    tones = [(285.0, 150.0, 0.9, 0.1), (144.0, 90.0, 0.2, 0.8)]
    ambient = [(285.5, 40.0, 0.5, 0.5)]                 # 4-tuples on both sides
    left = exclude_ambient(tones, ambient)
    assert [t[0] for t in left] == [144.0]


def test_families_and_resolver_reproduce_the_field_verdict():
    """The exact failing field run: belt A's true front-span pump (293, pol=X) sat one
    SNR notch below a side-span line (88, pol=Y) and lost a greedy accept; the family
    resolver must pick the X pair shared with belt B -> matched fundamentals."""
    from chopper_autotune.belts import resolve_pair, tone_families
    a_tries = [
        [(331.1, 39.0, 0.8, 0.2)],
        [(367.2, 88.0, 0.5, 0.5)],
        [(133.5, 98.0, 0.8, 0.2), (293.0, 42.0, 0.8, 0.2)],
        [(87.7, 333.0, 0.2, 0.8), (294.0, 316.0, 0.8, 0.2), (134.0, 87.0, 0.7, 0.3)],
        [(86.5, 341.0, 0.2, 0.8), (274.0, 212.0, 0.5, 0.5)],
    ]
    b_tries = [
        [(293.6, 302.0, 0.8, 0.2), (276.0, 212.0, 0.5, 0.5), (91.0, 171.0, 0.3, 0.7)],
        [(292.8, 43.0, 0.8, 0.2)],
    ]
    fams_a, fams_b = tone_families(a_tries), tone_families(b_tries)
    assert any(f['cls'] == 'Y' for f in fams_a)      # the side-span decoy IS there
    pair = resolve_pair(fams_a, fams_b)
    assert pair is not None
    fam_a, fam_b = pair
    assert fam_a['cls'] == fam_b['cls'] == 'X'       # the shared front-span family wins
    assert abs(fam_a['freq'] - 293.5) < 2 and abs(fam_b['freq'] - 293.2) < 2
    # halved: ~146.8 vs ~146.6 -> matched, exactly what the phone said


def test_resolver_refuses_when_no_shared_family():
    from chopper_autotune.belts import resolve_pair
    assert resolve_pair([{'freq': 88, 'cls': 'Y', 'tries': 2, 'snr': 300}],
                        [{'freq': 293, 'cls': 'X', 'tries': 2, 'snr': 300}]) is None


def test_resolver_frequency_window_rejects_cross_mode_pairs():
    """Field: same-polarization matching alone paired a 315 Hz mode of belt A with an
    invisible 91 Hz family of belt B — a +1107% verdict no belt pair can produce."""
    from chopper_autotune.belts import resolve_pair
    fams_a = [{'freq': 315.4, 'cls': 'Y', 'tries': 2, 'snr': 127}]
    fams_b = [{'freq': 90.8, 'cls': 'Y', 'tries': 2, 'snr': 171},
              {'freq': 288.9, 'cls': '?', 'tries': 2, 'snr': 246}]
    pair = resolve_pair(fams_a, fams_b)
    assert pair is not None
    fam_a, fam_b = pair
    assert fam_b['freq'] == 288.9                   # the near-frequency partner wins
    assert resolve_pair(fams_a, [fams_b[0]]) is None  # only the 91 Hz mode: refuse


def replies(console):
    if isinstance(console, Exception):
        raise console
    return list(console)


def sweep_run(monkeypatch, tmp_path, tester, dry_run=False, sections=(), console=(),
              captures=None, cutoffs=None):
    """belts SWEEP=1 on a fake printer; returns the G-code it sent. `console`: what a
    sweep prints; `captures` collects the file pattern each sweep waits for."""
    from types import SimpleNamespace

    from chopper_autotune.collect import resolve_accel_chip
    settings = dict({section.lower(): {} for section in sections},
                    resonance_tester=dict(tester, probe_points=[[100, 100, 20]]))
    hw = SimpleNamespace(kinematics='limited_corexy', accel_chip=resolve_accel_chip(settings, 'x'),
                         display=True)
    scripts = []
    kl = SimpleNamespace(settings=lambda: settings, homed_axes=lambda: 'xyz', gcode=scripts.append,
                         gcode_output=lambda script: scripts.append(script) or replies(console),
                         config_sections=lambda: list(sections))
    monkeypatch.setattr(belts_mod, 'detect_hardware', lambda kl, motor, accel: hw)
    monkeypatch.setattr(belts_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(belts_mod, 'home_xy', lambda kl, script: None)
    monkeypatch.setattr(belts_mod, 'wait_for_capture', lambda pattern, min_span_sec, newer_than: (
        captures if captures is not None else []).append(pattern)
        or (cutoffs if cutoffs is not None else []).append(newer_than) or 'capture.csv')
    monkeypatch.setattr(belts_mod, 'welch_psd', lambda path: (None, None))
    monkeypatch.setattr(belts_mod, 'dominant', lambda freqs, psd, band: (100.0, 1.0))
    monkeypatch.setattr(belts_mod, 'top_peaks', lambda freqs, psd, band: [100.0])
    monkeypatch.setattr(belts_mod, 'SWEEP_STATE', str(tmp_path / 'belts_sweep.json'))
    args = SimpleNamespace(show=None, sweep=True, min_freq=30, max_freq=200,
                           hz_per_sec=1.0, dry_run=dry_run, yes=True, tolerance=3.0)
    assert belts_mod.belts(kl, args) == 0
    return scripts


@pytest.mark.parametrize('tester, chip', [
    ({'accel_chip': 'lis2dw'}, 'lis2dw'),
    ({'accel_chip': 'adxl345 hotend'}, 'adxl345 hotend'),
    ({'accel_chip': 'beacon'}, 'beacon'),
    ({'accel_chip_x': 'lis2dw hotend', 'accel_chip_y': 'adxl345 bed'}, 'lis2dw hotend'),
])
def test_the_sweep_names_its_chip(monkeypatch, tmp_path, tester, chip):
    # with several chips TEST_RESONANCES writes one file per chip, and the newest one
    # could be another chip's; Klipper v0.13+ and Kalico look any name up as given
    scripts = sweep_run(monkeypatch, tmp_path, tester)
    sweeps = [script for script in scripts if script.startswith('TEST_RESONANCES')]
    assert len(sweeps) == 2 and all('CHIPS="%s"' % chip in sweep for sweep in sweeps)


KALICO_CHIPS = {'accel_chips': 'adxl345 bed, lis2dw hotend'}
SECTIONS = ['adxl345 bed', 'lis2dw hotend', 'adxl345 Head']


@pytest.mark.parametrize('chip', ['lis2dw', 'adxl345 head'])
def test_a_chip_klipper_never_looked_up_is_not_named(monkeypatch, tmp_path, chip):
    # Kalico reads accel_chip_x beside accel_chips without looking it up at start, and a
    # CHIPS= lookup of a missing name there is a config error: Klipper shuts down. The
    # lookup is exact, while settings keeps its section names lower-cased
    tester = dict(KALICO_CHIPS, accel_chip_x=chip, accel_chip_y=chip)
    with pytest.raises(SystemExit, match='accel_chip_x names %s, which is not a section' % chip):
        sweep_run(monkeypatch, tmp_path, tester, sections=SECTIONS)


def test_a_section_named_with_capitals_is_named_as_written(monkeypatch, tmp_path):
    tester = dict(KALICO_CHIPS, accel_chip_x='adxl345 Head', accel_chip_y='adxl345 Head')
    scripts = sweep_run(monkeypatch, tmp_path, tester, sections=SECTIONS)
    assert sum('CHIPS="adxl345 Head"' in script for script in scripts) == 2


def test_diagonal_chips_follow_the_resonance_tester():
    from chopper_autotune.belts import diagonal_chips
    assert diagonal_chips({'resonance_tester': {'accel_chip': ' adxl345 '}}) == ['adxl345']
    assert diagonal_chips({'resonance_tester': {'accel_chip_x': 'adxl345 head',
                                                'accel_chip_y': 'adxl345 head'}}) == ['adxl345 head']
    # Kalico reads accel_chips first; an accel_chip beside it is a leftover
    assert diagonal_chips({'resonance_tester': {'accel_chips': 'lis2dw, adxl345',
                                                'accel_chip': 'mpu9250'}}) == ['adxl345', 'lis2dw']


def pluck_session(monkeypatch, home=None, hot_at=None):
    """pluck_mode on a fake printer: the real 1 s dwell split, a guard that counts (and
    raises DriverTooHot at check number hot_at), nothing ever heard."""
    import re
    from types import SimpleNamespace

    import chopper_autotune.belts as belts_mod
    from chopper_autotune.collect import DriverTooHot
    events = []

    class Guard:
        def __init__(self, kl, settings):
            self.checks = 0

        def preflight(self):
            events.append('preflight')

        def check(self):
            self.checks += 1
            events.append('check')
            if self.checks == hot_at:
                raise DriverTooHot('tmc2240 stepper_y overheating (111 C)')
    monkeypatch.setattr(belts_mod, 'ThermalGuard', Guard)
    monkeypatch.setattr(belts_mod, 'home_xy', home or (lambda kl, script: events.append('home')))
    monkeypatch.setattr(belts_mod, 'release_gantry', lambda kl: events.append('release'))
    monkeypatch.setattr(belts_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(belts_mod, 'Screen', lambda kl, display: SimpleNamespace(
        update=lambda *a, **k: None, final=lambda *a: None))
    monkeypatch.setattr(belts_mod, 'machine_axes', lambda hw, kl: events.append('shuttles'))
    monkeypatch.setattr(belts_mod, 'pluck_tones', lambda *a, **k: [])      # nothing heard
    kl = SimpleNamespace(gcode=events.append, settings=lambda: {'stepper_y': {'position_max': 300}},
                         subscribe_accel=lambda chip: None, print_time=lambda: 10.0,
                         wait_for_sample=lambda t: None,
                         samples_between=lambda a, b: [[a + i * 0.001, 0, 0, 0] for i in range(6000)])
    hw = SimpleNamespace(kl=kl, center=(150.0, 150.0), display=True, accel_chip='adxl345')
    dwells = lambda: [i for i, e in enumerate(events) if isinstance(e, str) and re.match(r'G4 P\d+', e)]
    args = SimpleNamespace(dry_run=False, plucks=2, tolerance=5., span=30., mu=7.7)
    return events, dwells, lambda: belts_mod.pluck_mode(kl, hw, args)


def test_every_second_of_the_pluck_session_is_checked(monkeypatch):
    # #133: four of five driver shutdowns came in this session, motors held at standstill
    import pytest
    events, dwells, run = pluck_session(monkeypatch)
    with pytest.raises(SystemExit, match='no two agreeing plucks'):
        run()
    assert events[:2] == ['preflight', 'home'] and events[-1] == 'release'
    assert len(dwells()) == 2 + 3 + 2 * (3 + 5)             # settle, quiet, 2 tries x (Ready + PLUCK)
    for i in dwells():
        assert events[i - 1] == 'check' and int(events[i].split()[1][1:]) <= 1000


def test_a_hot_driver_before_the_calibration_stops_before_the_shuttles(monkeypatch):
    import pytest

    from chopper_autotune.collect import DriverTooHot
    # checks: 2 settle, 3 quiet, then the one before the calibration shuttles
    events, _, run = pluck_session(monkeypatch, hot_at=6)
    with pytest.raises(DriverTooHot):
        run()
    assert 'shuttles' not in events and events[-1] == 'release'


def test_a_stop_during_the_pluck_preflight_hands_the_motors_over(monkeypatch):
    import pytest
    events, _, run = pluck_session(monkeypatch)

    def stopped(self):
        events.append('preflight')
        raise SystemExit(143)                        # CHOPPER_STOP while the drivers poll
    monkeypatch.setattr(belts_mod.ThermalGuard, 'preflight', stopped)
    with pytest.raises(SystemExit):
        run()
    assert events == ['preflight', 'release']


def test_a_hot_driver_in_a_pluck_window_stops_and_hands_the_motors_over(monkeypatch):
    import pytest

    from chopper_autotune.collect import DriverTooHot
    # checks: 2 settle, 3 quiet, 1 before the shuttles, 3 Ready, then the PLUCK window
    events, dwells, run = pluck_session(monkeypatch, hot_at=11)
    with pytest.raises(DriverTooHot):
        run()
    assert events[-1] == 'release' and len(dwells()) == 2 + 3 + 3 + 1


def test_a_failed_homing_in_the_pluck_session_hands_the_motors_over(monkeypatch):
    import pytest

    from chopper_autotune.klippy import KlippyError

    def home(kl, script):
        raise KlippyError('stepper_y: drv_err')
    events, _, run = pluck_session(monkeypatch, home=home)
    with pytest.raises(KlippyError):
        run()
    assert events[-1] == 'release'


def test_show_refuses_an_unhomed_z_before_enabling_anything(monkeypatch):
    # the preflight enables X/Y: a z_hop refusal after it left them under current
    from types import SimpleNamespace

    import pytest

    import chopper_autotune.belts as belts_mod
    from chopper_autotune.collect import ZNotHomed
    scripts = []
    settings = {'safe_z_home': {'z_hop': 10.0}, 'tmc2240 stepper_x': {}, 'tmc2240 stepper_y': {}}
    kl = SimpleNamespace(settings=lambda: settings, homed_axes=lambda: '', gcode=scripts.append)
    monkeypatch.setattr(belts_mod, 'detect_hardware', lambda kl, motor, accel: SimpleNamespace(
        kinematics='corexy', display=True))
    monkeypatch.setattr(belts_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(belts_mod, 'Screen', lambda kl, display: SimpleNamespace(
        update=lambda *a, **k: None, final=lambda *a: None))
    with pytest.raises(ZNotHomed):
        belts_mod.belts(kl, SimpleNamespace(show='a', sweep=False, dry_run=False))
    assert scripts == []


def test_show_on_a_hot_driver_hands_the_motors_over(monkeypatch):
    from types import SimpleNamespace

    import pytest

    import chopper_autotune.belts as belts_mod
    from chopper_autotune.collect import DriverTooHot
    events = []

    class Guard:
        def __init__(self, kl, settings):
            pass

        def preflight(self):
            raise DriverTooHot('tmc2240 stepper_x overheating (otpw)')
    kl = SimpleNamespace(settings=lambda: {}, homed_axes=lambda: 'xyz', gcode=events.append)
    monkeypatch.setattr(belts_mod, 'ThermalGuard', Guard)
    monkeypatch.setattr(belts_mod, 'detect_hardware', lambda kl, motor, accel: SimpleNamespace(
        kinematics='corexy', display=True))
    monkeypatch.setattr(belts_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(belts_mod, 'release_gantry', lambda kl: events.append('release'))
    monkeypatch.setattr(belts_mod, 'Screen', lambda kl, display: SimpleNamespace(
        update=lambda *a, **k: None, final=lambda *a: None))
    with pytest.raises(DriverTooHot):
        belts_mod.belts(kl, SimpleNamespace(show='a', sweep=False, dry_run=False))
    assert events == ['release']


@pytest.mark.parametrize('hot_at, sweeps', [(2, 'A'), (3, 'AB')])
def test_a_hot_driver_after_a_diagonal_stops_the_sweep_without_a_re_home(monkeypatch, tmp_path,
                                                                        hot_at, sweeps):
    # each diagonal holds the motors ~1.5 min: the guard checks before each and after the
    # last, and the closing step releases the gantry instead of a G28 on the hot driver
    from chopper_autotune.collect import DriverTooHot
    events = []

    class Guard:
        def __init__(self, kl, settings):
            pass

        def preflight(self):
            events.append('preflight')

        def check(self):
            events.append('check')
            if events.count('check') == hot_at:
                raise DriverTooHot('tmc2240 stepper_y overheating (104 C)')
    closing = []
    sweep_command = belts_mod.sweep_command
    monkeypatch.setattr(belts_mod, 'ThermalGuard', Guard)
    monkeypatch.setattr(belts_mod, 'sweep_command', lambda axis, label, *a: (
        events.append('sweep ' + label), sweep_command(axis, label, *a))[1])
    monkeypatch.setattr(belts_mod, 'rehome_unless_hot', lambda kl: closing.append(
        isinstance(__import__('sys').exc_info()[1], DriverTooHot)))
    with pytest.raises(DriverTooHot):
        sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'})
    assert events == ['preflight'] + [e for label in sweeps for e in ('check', 'sweep ' + label)] \
        + ['check'] and closing == [True]


def live_accel(accel: float):
    """objects/query of the live limits: an M204 left from a print, not the config's."""
    return lambda method, params=None: {'status': {
        'toolhead': {'max_velocity': 500.0, 'max_accel': accel, 'minimum_cruise_ratio': 0.5},
        'gcode_move': {'speed_factor': 1.0}}}


def test_a_failed_shuttle_puts_absolute_moves_and_the_accel_back(monkeypatch):
    # the shuttle runs M204 S800 and G91 first: a move that fails midway skips its G90;
    # the accel comes back as it was, not as printer.cfg has it
    from types import SimpleNamespace

    import chopper_autotune.collect as collect_mod
    from chopper_autotune.klippy import KlippyError
    sent = []

    def capture(hw, script, duration):
        raise KlippyError('gcode/script failed: Move out of range')
    monkeypatch.setattr(collect_mod, 'capture_stream', capture)
    with pytest.raises(KlippyError):
        belts_mod.machine_axes(SimpleNamespace(max_accel=3000.0),
                               SimpleNamespace(gcode=sent.append, request=live_accel(2500.0)))
    assert sent == ['G90\nM204 S2500']


def test_a_stop_after_the_shuttles_is_not_swallowed(monkeypatch):
    # run_restore swallows a SIGTERM on purpose; the accel restore after good shuttles
    # is a plain command, so a Stop that lands there still stops the session
    from types import SimpleNamespace

    import chopper_autotune.collect as collect_mod

    def gcode(script):
        if script == 'G90\nM204 S2500':
            raise SystemExit(143)
    samples = np.column_stack([np.arange(400) / 400.0] + [np.sin(np.arange(400) * k) for k in (0.1, 0.2, 0.3)])
    monkeypatch.setattr(collect_mod, 'capture_stream', lambda hw, script, duration: (0.0, samples))
    with pytest.raises(SystemExit) as stop:
        belts_mod.machine_axes(SimpleNamespace(max_accel=3000.0),
                               SimpleNamespace(gcode=gcode, request=live_accel(2500.0)))
    assert stop.value.code == 143


def test_the_sweep_waits_for_the_file_the_console_named(monkeypatch, tmp_path):
    # over SSH the tool does not share klippy's TMPDIR, where Kalico wrote the raw file;
    # nor can it clean it there, so last run's file under that name is not taken
    import time
    captures, cutoffs = [], []
    before = time.time()
    sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'}, captures=captures, console=[
        '// Writing raw accelerometer data to /srv/klippy-tmp/raw_data_x_beltA.csv file'],
        cutoffs=cutoffs)
    assert captures == ['/srv/klippy-tmp/raw_data_x_beltA.csv'] * 2
    assert all(before - 2 < cutoff <= time.time() for cutoff in cutoffs) and len(cutoffs) == 2
    captures.clear()
    sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'}, captures=captures)
    assert captures == [CAPTURE % 'A', CAPTURE % 'B']


def test_a_sweep_whose_console_fence_was_lost_still_finds_its_file(monkeypatch, tmp_path):
    from chopper_autotune.klippy import ConsoleFenceLost
    captures = []
    sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'}, captures=captures,
              console=ConsoleFenceLost('console fence BEGIN not seen (256 console lines captured)'))
    assert captures == [CAPTURE % 'A', CAPTURE % 'B']


@pytest.mark.parametrize('angle', [0., np.pi / 4])
@pytest.mark.parametrize('z, expected', [(0., 'X'), (7., '?')])
def test_machine_axis_fraction_counts_vertical_energy(angle, z, expected):
    ex = np.array([np.cos(angle), 0., np.sin(angle)])
    ey = np.array([0., 1., 0.])
    ez = np.cross(ex, ey)
    t = np.arange(3840) / 3200.
    acc = np.sin(2 * np.pi * 110. * t[:, None]) * (ex + z * ez)
    peak = belts_mod._window_tones(acc, 3200., (40., 1000.), 1, (ex, ey))[0]
    assert peak[2] == pytest.approx(1. / (1. + z ** 2))
    assert belts_mod.polar_class(peak) == expected


def pluck_pair(monkeypatch, a, b):
    _, _, run = pluck_session(monkeypatch)
    windows = iter([[], a, a, b, b])
    monkeypatch.setattr(belts_mod, 'pluck_tones', lambda *args, **kwargs: next(windows))
    return run()


@pytest.mark.parametrize('a, b, expected', [
    (100., 105., 'within'), (105., 100., 'within'),
    (100., 106., 'outside'), (106., 100., 'outside')])
def test_pluck_tolerance_compares_frequency_gap_in_either_order(monkeypatch, capsys, a, b, expected):
    assert pluck_pair(monkeypatch, [(a, 90.)], [(b, 100.)]) == 0
    text = capsys.readouterr().out
    assert expected + ' 5% tolerance' in text
    assert 'Harmonic unknown' in text and 'looser' not in text
    state = load_state()
    assert state['harmonic_order'] is None and state['gap_pct'] == pytest.approx(gap_pct(a, b))


@pytest.mark.parametrize('power', [30., 300.])
def test_repeated_octaves_keep_the_measured_lower_pair_when_amplitude_changes(monkeypatch, capsys, power):
    a = [(110., power, .9, .1), (220., 100., .1, .9), (345., 345.)]
    b = [(111., power, .9, .1), (222., 100., .1, .9)]
    assert pluck_pair(monkeypatch, a, b) == 0
    state = load_state()
    assert (state['A'], state['B']) == (110., 111.)
    text = capsys.readouterr().out
    assert 'Harmonic unknown' in text and 'If fundamental' in text and 'If second harmonic' in text


def test_different_harmonics_do_not_reuse_an_old_pluck_result(monkeypatch):
    save_state(100., 101.)
    with pytest.raises(SystemExit, match='no matching'):
        pluck_pair(monkeypatch, [(110., 130.)], [(220., 130.)])
    assert load_state() is None


@pytest.mark.parametrize('options', [['--plucks', '1'], ['--span', '0'], ['--span', '30', '--mu', 'nan'],
                                     ['--tolerance', 'inf']])
def test_unusable_pluck_settings_stop_before_parking(monkeypatch, options):
    from types import SimpleNamespace
    from chopper_autotune.cli import build_parser
    monkeypatch.setattr(belts_mod, 'detect_hardware', lambda *a, **kw: SimpleNamespace(kinematics='corexy'))
    with pytest.raises(SystemExit, match='PLUCKS|TOLERANCE|SPAN'):
        belts_mod.belts(SimpleNamespace(settings=lambda: {}), build_parser().parse_args(['belts', *options]))
