"""Compare repeatable pluck frequencies or the response to a diagonal sweep.

A belt pluck can shake the toolhead at the fundamental, a harmonic or a structural
resonance. Direction helps compare peaks but cannot identify harmonic order.
The optional sweep measures structural response separately on each diagonal.
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import numpy as np

from . import parameters
from .collect import (CAPTURE_MTIME_SLACK_SEC, DriverTooHot, PrinterBusy, Screen, ThermalGuard,
                      _SigtermHold, _motors_free_to_touch, await_flushed, capture_files,
                      capture_pattern, capture_span, confirmed, coupled_xy, detect_hardware,
                      home_xy, motion_started, motor_label, refuse_blind_z_hop, refuse_if_printing,
                      rehome_unless_hot, release_gantry, release_gantry_if_idle,
                      release_on_thermal_stop, run_restore, searched, written_files)
from .current import live_limits, stress_vector
from .dataset import load_json, save_json
from .klippy import ConsoleFenceLost, Klippy, find_socket

SEGMENT = 1024              # Welch window; ~0.3 s at the ADXL's ~3.2 kHz -> ~3 Hz resolution
MATCH_TOLERANCE = 5.0       # percent apart below which the belts count as matched
MAX_HZ_PER_SEC = 2.0        # Klipper caps the sweep rate here
STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/belts.json')
# Keep the sweep's run-to-run deltas separate from the panel's pluck frequencies.
SWEEP_STATE = os.path.expanduser('~/printer_data/config/chopper-autotune/belts_sweep.json')
CAPTURE = 'raw_data_*belt%s*.csv'   # TEST_RESONANCES OUTPUT=raw_data NAME=belt<label>

PLUCK_BAND = (40.0, 1000.0)  # near-head spans ring ~200-450 Hz, their 2f up to ~900;
                             # ambient lines (e.g. a persistent ~600 Hz) are excluded
                             # via the quiet reference instead of capping the band
PLUCK_SNR = 30.0            # a pluck tone must beat the window's median spectrum by this
GT2_MU = 7.7                # g/m, GT2 6 mm with a fiberglass core


def gap_pct(freq_a: float, freq_b: float) -> float:
    return abs(freq_a - freq_b) / ((freq_a + freq_b) / 2) * 100


def load_state(path: 'str | None' = None) -> 'dict | None':
    return load_json(path or STATE) or None


def save_state(freq_a: float, freq_b: float, path: 'str | None' = None):
    result = {'A': freq_a, 'B': freq_b}
    if path is None:
        result.update(gap_pct=gap_pct(freq_a, freq_b), harmonic_order=None)
    save_json(path or STATE, result)


def progress_message(freq_a: float, freq_b: float, prev: 'dict | None',
                     tolerance: float = MATCH_TOLERANCE) -> str:
    """A one-line status for the display: the gap now, how it changed since the previous run
    (per belt), and which diagonal responds lower — deliberately NOT a "tighten X" order:
    a gap can be structure, and the per-belt deltas are what tell you if a turn did anything."""
    gap = gap_pct(freq_a, freq_b)
    now = '%.0f/%.0fHz' % (freq_a, freq_b)
    if prev and 'A' in prev and 'B' in prev:
        change = 'gap %.1f->%.1f%% (A%+.0f B%+.0f)' % (
            gap_pct(prev['A'], prev['B']), gap, freq_a - prev['A'], freq_b - prev['B'])
    else:
        change = 'gap %.1f%%' % gap
    if gap < tolerance:
        return 'Diag matched %s %s' % (now, change)
    lower = 'A' if freq_a < freq_b else 'B'
    return '%s lower %s %s' % (lower, now, change)


def insensitive(freqs: 'dict[str, float]', prev: 'dict | None', threshold_hz: float = 3.0) -> bool:
    """True when nothing moved since the previous run — the signal that if a belt WAS
    tensioned in between, the response does not track tension on this machine (measured
    on the reference rig: a heavy overtension moved the response by 0 Hz)."""
    if not prev or 'A' not in prev or 'B' not in prev:
        return False
    return (abs(freqs['A'] - prev['A']) < threshold_hz
            and abs(freqs['B'] - prev['B']) < threshold_hz)


def wait_for_capture(pattern: str, min_span_sec: float = 0.0, timeout: float = 30.0,
                     newer_than: float = 0.0) -> str:
    """collect.await_flushed with a sweep-shaped error: TEST_RESONANCES returns before
    the background writer has flushed the raw CSV, and a truncated sweep reads as a
    phantom peak at whatever frequency the cut landed on (measured: '156 Hz')."""
    try:
        return await_flushed(pattern, min_span_sec, timeout, poll=0.3, newer_than=newer_than)
    except TimeoutError:
        files = capture_files(pattern)
        newest = max(files, key=os.path.getmtime) if files else None
        raise SystemExit('capture incomplete: %.0fs of the %.0fs sweep flushed in %s'
                         % (capture_span(newest) if newest else 0.0, min_span_sec,
                            ' or '.join(searched(pattern))))


def diagonal_chips(settings: dict) -> 'list[str]':
    """The chips TEST_RESONANCES measures a diagonal with when no CHIPS= names one: every
    chip [resonance_tester] names for X or Y (Kalico's accel_chips first)."""
    tester = settings.get('resonance_tester') or {}
    names = (tester.get('accel_chips') or '').split(',')
    if not any(name.strip() for name in names):
        names = ([tester.get('accel_chip_x'), tester.get('accel_chip_y')]
                 if tester.get('accel_chip_x') else [tester.get('accel_chip')])
    return sorted({name.strip() for name in names if name and name.strip()})


def sweep_chip(kl: Klippy, settings: dict, chip: str) -> str:
    """The chip to name in CHIPS=: with several chips each writes its own file and the
    newest could be another chip's, so the sweep always names the one it listens to."""
    if chip not in diagonal_chips(settings) and chip not in kl.config_sections():
        # Kalico reads accel_chip_x beside accel_chips without looking the chip up at start
        raise SystemExit('[resonance_tester] accel_chip_x names %s, which is not a section in the '
                         'config, and CHIPS= with it would shut Klipper down. Write the section '
                         'name exactly, as in accel_chips. Nothing was moved' % chip)
    return chip


def sweep_command(axis: str, label: str, chip: 'str | None', band: 'tuple[float, float]',
                  hz_per_sec: float) -> str:
    return ('TEST_RESONANCES AXIS=%s OUTPUT=raw_data NAME=belt%s%s FREQ_START=%g FREQ_END=%g '
            'HZ_PER_SEC=%g' % (axis, label, ' CHIPS="%s"' % chip if chip else '', band[0],
                               band[1], hz_per_sec))


def welch_psd(path: str) -> 'tuple[np.ndarray, np.ndarray]':
    """Welch PSD (segmented, Hann-windowed, summed over axes) of a Klipper raw-accel CSV."""
    data = np.loadtxt(path, delimiter=',', comments='#')
    times, acc = data[:, 0], data[:, 1:4]
    fs = 1.0 / np.median(np.diff(times))
    acc = acc - acc.mean(axis=0)
    window = np.hanning(SEGMENT)
    psd = None
    segments = 0
    for start in range(0, len(acc) - SEGMENT, SEGMENT // 2):
        block = acc[start:start + SEGMENT] * window[:, None]
        power = (np.abs(np.fft.rfft(block, axis=0)) ** 2).sum(axis=1)
        psd = power if psd is None else psd + power
        segments += 1
    if segments == 0:
        raise SystemExit('belt capture too short to analyze (%s)' % os.path.basename(path))
    return np.fft.rfftfreq(SEGMENT, 1 / fs), psd / segments


def dominant(freqs: np.ndarray, psd: np.ndarray, band: 'tuple[float, float]') -> 'tuple[float, float]':
    """Dominant response frequency within `band` as the energy centroid of the strongest
    region. A real belt answers with a comb of nearby span modes at comparable energies
    (measured: 138/153/162 Hz within 8 %), so a bare argmax jitters between the teeth by
    several bins run-to-run; the centroid of the contiguous >=50 %-of-max region is stable."""
    smooth = np.convolve(psd, np.ones(5) / 5, mode='same')
    mask = (freqs >= band[0]) & (freqs <= band[1])
    f, p = freqs[mask], smooth[mask]
    if len(p) == 0 or not np.isfinite(p).all() or float(np.max(p)) <= 0:
        raise SystemExit('no spectrum in %.0f-%.0f Hz — capture too short or sample rate too low'
                         % band)
    top = int(np.argmax(p))
    lo, hi = top, top
    while lo > 0 and p[lo - 1] >= 0.5 * p[top]:
        lo -= 1
    while hi < len(p) - 1 and p[hi + 1] >= 0.5 * p[top]:
        hi += 1
    region = slice(lo, hi + 1)
    centroid = float((f[region] * p[region]).sum() / p[region].sum())
    return centroid, float(freqs[1] - freqs[0])


def top_peaks(freqs: np.ndarray, psd: np.ndarray, band: 'tuple[float, float]',
              count: int = 3) -> 'list[float]':
    """The strongest local maxima within `band`, for the console — so a multi-peak comb
    (several belt spans) is visible instead of hiding behind the single number."""
    mask = (freqs >= band[0]) & (freqs <= band[1])
    f, p = freqs[mask], psd[mask]
    peaks = [(p[i], f[i]) for i in range(1, len(p) - 1) if p[i - 1] < p[i] > p[i + 1]]
    return [freq for _, freq in sorted(peaks, reverse=True)[:count]]


def verdict(freq_a: float, freq_b: float, tolerance: float = MATCH_TOLERANCE) -> str:
    apart = gap_pct(freq_a, freq_b)
    if apart < tolerance:
        return ('matched: %.1f%% apart (< %.0f%%) — the two diagonals respond alike.'
                % (apart, tolerance))
    lower = 'A' if freq_a < freq_b else 'B'
    return ('GAP: %.1f%% — diagonal %s responds lower. That can be a looser belt %s OR a '
            'structural asymmetry: verify with the pluck test before turning anything, and '
            'if you do adjust, make a SMALL change and watch the per-belt delta on the next '
            'run — if the number does not move, stop: the response does not track tension '
            'on this machine.' % (apart, lower, lower))


def identify_belt(kl: Klippy, hw, motor: str, screen: Screen, cycles: int = 4):
    """Jog the head along this belt's diagonal so ONLY its loop moves — on CoreXY a 1,-1
    move is pure motor B, leaving belt A still — so the user can see which belt to adjust —
    then release the gantry motors so the belt is easy to reach and tension."""
    cx, cy = hw.center
    vec = stress_vector(hw.kinematics, motor)
    span = min(40.0, hw.axis_span / 6)
    label = motor_label(motor)
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    print('Jogging belt %s so you can see which one it is, then releasing the motors...' % label)
    screen.update('Belt %s — the moving one' % label, force=True, short='Belt %s moves' % label)
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    kl.gcode('G90\nG1 X%.1f Y%.1f F6000\nM400' % (cx, cy))
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    moves = []
    for _ in range(cycles):
        moves += ['G1 X%.1f Y%.1f F4800' % (cx + span * vec[0], cy + span * vec[1]),
                  'G1 X%.1f Y%.1f F4800' % (cx - span * vec[0], cy - span * vec[1])]
    moves.append('G1 X%.1f Y%.1f F6000' % (cx, cy))
    # release the gantry (Z keeps holding) so the loosened belt is easy to reach and tension
    kl.gcode('\n'.join(moves) + '\nM400')
    if hasattr(kl, 'is_printing'):
        refuse_if_printing(kl)
    release_gantry(kl)


def run_belts(args) -> int:
    from . import groups
    completed = False
    blocked_kinematics = False
    kl = Klippy(find_socket(args.socket)).connect()
    try:
        code = belts(kl, args)
        completed = code == 0
        return code
    except groups.GenericCartesianMotionBlocked:
        blocked_kinematics = True
        raise
    finally:
        from . import summary
        kl_cfg = summary.kl_settings(kl)
        kl.close()
        if not args.dry_run and not args.show and not blocked_kinematics:
            summary.refresh_safely(kl_cfg, settings_source='live',
                                   only_if_home_exists=not completed)


def belts(kl: Klippy, args) -> int:
    from . import groups
    settings = kl.settings()
    groups.refuse_generic_cartesian_xy(settings, 'belts')
    hw = detect_hardware(kl, 'x', accel=not args.show)      # SHOW= only jogs a belt
    if not coupled_xy(hw.kinematics):
        raise SystemExit('belt-tension match is a CoreXY/H-bot check (two belts drive one '
                         'motion); kinematics here is %s — nothing to match' % hw.kinematics)

    if args.show:                                   # just point at a belt, no measurement
        motor = 'x' if args.show == 'a' else 'y'
        if args.dry_run:
            print('DRY_RUN: would home X/Y, jog motor %s and switch motors off'
                  % motor_label(motor))
            return 0
        screen = Screen(kl, hw.display)
        refuse_if_printing(kl)
        refuse_blind_z_hop(kl, settings)            # before the preflight enables anything
        try:
            ThermalGuard(kl, settings).preflight()  # not on a hot driver (#133)
            home_xy(kl, 'G28 X Y\nM400')
            identify_belt(kl, hw, motor, screen)
        except PrinterBusy:
            raise
        except DriverTooHot as hot:
            release_on_thermal_stop(kl, hot, release_fn=lambda: release_gantry(kl))
            raise
        except BaseException:
            run_restore(lambda: release_gantry(kl) if _motors_free_to_touch(kl) else None)
            raise
        screen.final('Motors off — belt %s is the one that moved' % motor_label(motor),
                     'Belt %s moved' % motor_label(motor))
        return 0                                     # leaves the motors off on purpose

    parameters.check_belts(args)
    if not args.sweep:
        return pluck_mode(kl, hw, args)

    tester = settings.get('resonance_tester') or {}
    if not tester.get('probe_points'):
        raise SystemExit('needs a [resonance_tester] with probe_points (same as Klipper '
                         'input-shaper calibration) — TEST_RESONANCES drives the excitation')
    chip = sweep_chip(kl, settings, hw.accel_chip)

    band = (float(args.min_freq), float(args.max_freq))
    hz_per_sec = min(args.hz_per_sec, MAX_HZ_PER_SEC)   # Klipper rejects a faster sweep
    if hz_per_sec < args.hz_per_sec:
        print('Capping sweep rate to %g Hz/s (Klipper maximum)' % MAX_HZ_PER_SEC)
    print('Belt-diagonal response comparison on %s: swept-sine %g-%g Hz per diagonal '
          '(motor A = head 1,1, motor B = head 1,-1), response spectrum computed here.'
          % (hw.kinematics, band[0], band[1]))
    if args.dry_run:
        return 0
    if not confirmed(args):
        return 1

    refuse_if_printing(kl)
    if 'z' not in kl.homed_axes():
        # TEST_RESONANCES moves Z to the probe point; homing Z here would lower the
        # nozzle onto whatever stands on the bed
        raise SystemExit('Z not homed: clear the bed, run G28, then retry (TEST_RESONANCES moves Z)')
    screen = Screen(kl, hw.display)
    peaks = {}
    guard = ThermalGuard(kl, settings)
    guard.preflight()                               # not on a hot driver (#133)
    sweeping = False
    hold = _SigtermHold()
    try:
        print('Homing X/Y (TEST_RESONANCES moves to the probe point)')
        home_xy(kl, 'G28 X Y\nM400')
        sweeping = True
        for motor in ('x', 'y'):
            guard.check()                           # each sweep holds the motors ~1.5 min
            label = motor_label(motor)
            vec = stress_vector(hw.kinematics, motor)
            axis = '%g,%g' % vec
            for stale in capture_files(CAPTURE % label):
                os.remove(stale)
            screen.update('Chopper belts: exciting %s' % label, force=True, short='Belt %s sweep' % label)
            print(' exciting belt %s (head diagonal %s)...' % (label, axis))
            started = time.time() - CAPTURE_MTIME_SLACK_SEC
            try:
                lines = kl.gcode_output(sweep_command(axis, label, chip, band, hz_per_sec) + '\nM400')
            except ConsoleFenceLost:
                lines = []                          # the sweep ran: look for its file by name
            path = wait_for_capture(capture_pattern(written_files(lines), CAPTURE % label),
                                    min_span_sec=(band[1] - band[0]) / hz_per_sec,
                                    newer_than=started)
            freqs, psd = welch_psd(path)
            peak, binwidth = dominant(freqs, psd, band)
            peaks[label] = peak
            edge = '  (near the sweep edge — raise MAX_FREQ)' if peak >= band[1] - 2 * binwidth else ''
            print('   belt %s: resonance %.1f Hz (peaks: %s)%s'
                  % (label, peak, ', '.join('%.0f' % f for f in top_peaks(freqs, psd, band)), edge))
        guard.check()                               # the last sweep heats too: before the G28
        hold.hold()
    except BaseException:
        hold.hold()
        raise
    finally:
        hold.hold()
        # after a thermal stop the motors go off instead: a G28 would re-energize them
        cleanup = ((lambda: rehome_unless_hot(kl))
                   if (sweeping or motion_started(kl))
                   else getattr(guard, 'undo_preflight', lambda: release_gantry_if_idle(kl)))
        run_restore(cleanup, hold=hold)

    prev = load_state(SWEEP_STATE)                  # the previous run, to show what changed
    save_state(peaks['A'], peaks['B'], SWEEP_STATE)
    print('\n=== Belt-diagonal response ===')
    print('Diagonal A %.1f Hz  |  Diagonal B %.1f Hz' % (peaks['A'], peaks['B']))
    print(verdict(peaks['A'], peaks['B'], args.tolerance))
    if prev and 'A' in prev and 'B' in prev:
        print('Since last run: gap %.1f%% -> %.1f%%  (A %+.1f, B %+.1f Hz)'
              % (gap_pct(prev['A'], prev['B']), gap_pct(peaks['A'], peaks['B']),
                 peaks['A'] - prev['A'], peaks['B'] - prev['B']))
        if insensitive(peaks, prev):
            print('Nothing moved since the last run. If you changed a belt tension in '
                  'between, the response does NOT track tension on this machine — do not '
                  'keep tightening. Check pluck frequencies independently.')

    message = progress_message(peaks['A'], peaks['B'], prev, args.tolerance)
    if gap_pct(peaks['A'], peaks['B']) >= args.tolerance:
        # release the gantry so the belts are easy to reach; the Motor A/B buttons
        # (SHOW=) point at a motor when needed
        release_gantry(kl)
        message += ' · motors off'
    lower = 'A' if peaks['A'] < peaks['B'] else 'B'
    screen.final(message, '%s %.0f/%.0f' % ('Diag ok' if gap_pct(peaks['A'], peaks['B']) < args.tolerance
                                           else '%s lower' % lower, peaks['A'], peaks['B']))
    print('\nIf you adjust a belt, change it a LITTLE and re-run: the per-belt delta tells '
          'you whether the response follows the tension at all. After any mechanical change, '
          're-run CHOPPER_TUNE — the chopper optimum is measured against the mechanics you '
          'leave in place.')
    return 0


def _window_tones(acc: np.ndarray, fs: float, band: 'tuple[float, float]',
                  count: int, rot: 'tuple | None' = None) -> 'list[tuple]':
    acc = acc - acc.mean(axis=0)
    n = acc.shape[0]
    window = np.hanning(n)[:, None]
    nfft = 1 << int(np.ceil(np.log2(4 * n)))
    ffts = np.fft.rfft(acc * window, n=nfft, axis=0)
    spec = (np.abs(ffts) ** 2).sum(axis=1)
    if rot is not None:
        # Project onto the machine axes. A mostly vertical line must keep its
        # vertical power in the denominator even if X dominates the XY projection.
        ex, ey = rot
        px = np.abs(ffts @ ex) ** 2
        py = np.abs(ffts @ ey) ** 2
    freqs = np.fft.rfftfreq(nfft, 1 / fs)
    mask = (freqs >= band[0]) & (freqs <= band[1])
    f, p = freqs[mask], spec[mask]
    if len(p) == 0 or not np.isfinite(p).all():
        return []
    median = float(np.median(p))
    if median <= 0:
        return []
    floor = max(PLUCK_SNR * median, 1e-3 * float(np.max(p)))
    peaks = [(p[i], f[i], i) for i in range(2, len(p) - 2)
             if p[i - 1] < p[i] > p[i + 1] and p[i] > floor]
    peaks.sort(reverse=True)
    if rot is not None:
        fx, fy = px[mask], py[mask]
    out, taken = [], []
    for power, freq, i in peaks:
        if all(abs(freq - t) > 5.0 for t in taken):
            if rot is not None:
                shares = float(fx[i] / power), float(fy[i] / power)
                out.append((float(freq), float(power / median)) + shares)
            else:
                out.append((float(freq), float(power / median)))
            taken.append(freq)
        if len(out) >= count:
            break
    return out


def exclude_ambient(tones: 'list[tuple[float, float]]',
                    ambient: 'list[tuple[float, float]] | None') -> 'list[tuple[float, float]]':
    """Drop tones that were already ringing in the quiet reference (fans, electronics —
    measured: a persistent ~600 Hz line on the reference rig)."""
    if not ambient:
        return tones
    return [t for t in tones
            if all(abs(t[0] - a) > max(6.0, 0.02 * a) for a, *_ in ambient)]


def pluck_tones(samples: np.ndarray, band: 'tuple[float, float]' = PLUCK_BAND,
                ambient: 'list[tuple[float, float]] | None' = None,
                count: int = 6, rot: 'tuple | None' = None) -> 'list[tuple]':
    """Tonal peaks of a pluck capture as (freq, snr-over-median), strongest first.
    The pluck ring lives in a fraction of the capture and decays fast, so a whole-window
    FFT dilutes it below the noise (measured: near-head plucks read "nothing heard");
    scan overlapping ~1.2 s sub-windows and take the loudest one instead."""
    fs = 1.0 / np.median(np.diff(samples[:, 0]))
    acc = samples[:, 1:4]
    step = max(1, int(1.2 * fs))
    best, best_snr = [], 0.0
    for start in range(0, max(1, acc.shape[0] - step + 1), step // 2):
        tones = exclude_ambient(_window_tones(acc[start:start + step], fs, band, count,
                                              rot=rot), ambient)
        if tones and tones[0][1] > best_snr:
            best, best_snr = tones, tones[0][1]
    return best


FAMILY_TOLERANCE = 0.03
IN_PLANE_SHARE = 0.5


def _tone_plane(tone: tuple) -> 'float | None':
    if len(tone) < 4:
        return None
    return min(1.0, float(tone[2] + tone[3]))


def tone_families(tries: 'list[list[tuple]]', tol: float = FAMILY_TOLERANCE) -> 'list[dict]':
    """Cluster every line seen across the plucks into families (within tol); a family
    counts once per try. The strongest single line is not the verdict — the FAMILY
    seen most consistently is (field: the true front-span pump sat one SNR notch
    below a side-span line and kept losing a greedy accept). 3%: the pump lines
    scatter wider than the fundamentals (field: 308.3 vs 301.6)."""
    families = []
    for try_no, tones in enumerate(tries):
        for tone in tones:
            freq = tone[0]
            plane = _tone_plane(tone)
            for fam in families:
                if abs(freq - fam['freq']) <= tol * 0.5 * (freq + fam['freq']):
                    if try_no not in fam['try_nos']:
                        fam['try_nos'].add(try_no)
                        fam['freqs'].append(freq)
                        fam['freq'] = sum(fam['freqs']) / len(fam['freqs'])
                        cls = polar_class(tone)
                        if cls != '?':
                            fam['classes'].append(cls)
                        if plane is not None:
                            fam['planes'].append(plane)
                    fam['snr'] = max(fam['snr'], tone[1])
                    break
            else:
                cls = polar_class(tone)
                families.append({'freq': freq, 'freqs': [freq], 'try_nos': {try_no},
                                 'snr': tone[1], 'classes': [cls] if cls != '?' else [],
                                 'planes': [plane] if plane is not None else []})
    for fam in families:
        fam['tries'] = len(fam['try_nos'])
        x, y = fam['classes'].count('X'), fam['classes'].count('Y')
        fam['cls'] = 'X' if x > y else 'Y' if y > x else '?'
        fam['plane'] = (sum(fam['planes']) / len(fam['planes'])) if fam['planes'] else None
    return [f for f in families if f['tries'] >= 2]


PAIR_RATIO = 1.35           # belts of one machine never differ 2x in tension: the
                            # A/B verdict pair must sit within ~35% in frequency
                            # (field: same-polarization matching alone paired a 315 Hz
                            # mode with a 91 Hz one -> a nonsense +1107% verdict)


def _is_octave(lower: dict, higher: dict) -> bool:
    twice = 2 * lower['freq']
    return abs(higher['freq'] - twice) <= FAMILY_TOLERANCE * twice


def _same_polarized(fa: dict, fb: dict) -> bool:
    return fa['cls'] == fb['cls'] and fa['cls'] in ('X', 'Y')


def _family_in_plane(fam: dict) -> bool:
    plane = fam.get('plane')
    return plane is None or plane >= IN_PLANE_SHARE


def _in_plane(fa: dict, fb: dict) -> bool:
    return _family_in_plane(fa) and _family_in_plane(fb)


def _has_octave(family: dict, families: 'list[dict]', *, in_plane_only: bool = False) -> bool:
    return any(_is_octave(family, f) and (not in_plane_only or _family_in_plane(f))
               for f in families)


def competing_suboctave(fams_a: 'list[dict]', fams_b: 'list[dict]',
                        fam_a: dict, fam_b: dict) -> 'tuple[dict, dict] | None':
    """Find a competing peak hypothesis that disputes the chosen pair's belt gap."""
    primary_gap = gap_pct(fam_a['freq'], fam_b['freq'])
    same = _same_polarized(fam_a, fam_b)
    in_plane = _in_plane(fam_a, fam_b)
    octaves = (_has_octave(fam_a, fams_a, in_plane_only=in_plane)
               and _has_octave(fam_b, fams_b, in_plane_only=in_plane))
    candidates = []
    if same or octaves:
        for sa in fams_a:
            if not _is_octave(sa, fam_a):
                continue
            for sb in fams_b:
                if not _is_octave(sb, fam_b) or (same and _same_polarized(sa, sb)):
                    continue
                ratio = max(sa['freq'], sb['freq']) / min(sa['freq'], sb['freq'])
                if ratio <= PAIR_RATIO and abs(primary_gap - gap_pct(sa['freq'], sb['freq'])) >= 1.0:
                    candidates.append(((sa['tries'] + sb['tries'], -ratio, sa['snr'] + sb['snr']), sa, sb))
    if not same:
        for ha in fams_a:
            if not _is_octave(fam_a, ha):
                continue
            for hb in fams_b:
                if not _is_octave(fam_b, hb):
                    continue
                upper_oct = _has_octave(ha, fams_a) and _has_octave(hb, fams_b)
                if not (upper_oct or _same_polarized(ha, hb)):
                    continue
                ratio = max(ha['freq'], hb['freq']) / min(ha['freq'], hb['freq'])
                if ratio <= PAIR_RATIO and abs(primary_gap - gap_pct(ha['freq'], hb['freq'])) >= 1.0:
                    candidates.append(((ha['tries'] + hb['tries'], -ratio, ha['snr'] + hb['snr']), ha, hb))
        primary_snr = fam_a['snr'] + fam_b['snr']
        for da in fams_a:
            for db in fams_b:
                if not (_in_plane(da, db) and _same_polarized(da, db)):
                    continue
                ratio = max(da['freq'], db['freq']) / min(da['freq'], db['freq'])
                if (ratio <= PAIR_RATIO
                        and da['snr'] + db['snr'] > primary_snr
                        and abs(primary_gap - gap_pct(da['freq'], db['freq'])) >= 1.0):
                    candidates.append(((da['tries'] + db['tries'], -ratio, da['snr'] + db['snr']), da, db))
    for da in fams_a:
        if da['snr'] <= fam_a['snr']:
            continue
        for db in fams_b:
            if (db['snr'] <= fam_b['snr']
                    or (in_plane and not _in_plane(da, db))
                    or (_is_octave(fam_a, da) and _is_octave(fam_b, db))):
                continue
            ratio = max(da['freq'], db['freq']) / min(da['freq'], db['freq'])
            if ratio <= PAIR_RATIO and abs(primary_gap - gap_pct(da['freq'], db['freq'])) >= 1.0:
                candidates.append(((da['tries'] + db['tries'], -ratio, da['snr'] + db['snr']), da, db))
    if not candidates:
        return None
    _, alt_a, alt_b = max(candidates, key=lambda item: item[0])
    return alt_a, alt_b


def resolve_pair(fams_a: 'list[dict]', fams_b: 'list[dict]') -> 'tuple[dict, dict] | None':
    """Compare observed peaks. Prefer in-plane gantry modes over out-of-plane frame lines,
    and a full harmonic series over an isolated single line."""
    pairs = [(fa, fb, max(fa['freq'], fb['freq']) / min(fa['freq'], fb['freq']))
             for fa in fams_a for fb in fams_b
             if max(fa['freq'], fb['freq']) / min(fa['freq'], fb['freq']) <= PAIR_RATIO]
    top_in_a = max((f['snr'] for f in fams_a if _family_in_plane(f)), default=0.0)
    top_in_b = max((f['snr'] for f in fams_b if _family_in_plane(f)), default=0.0)
    top_all_a = max((f['snr'] for f in fams_a), default=0.0)
    top_all_b = max((f['snr'] for f in fams_b), default=0.0)
    best = None
    for fa, fb, ratio in pairs:
        in_plane = _in_plane(fa, fb)
        ref_a = top_in_a if in_plane and top_in_a > 0 else top_all_a
        ref_b = top_in_b if in_plane and top_in_b > 0 else top_all_b
        prominent = fa['snr'] >= 0.05 * ref_a and fb['snr'] >= 0.05 * ref_b
        same = _same_polarized(fa, fb)
        octaves = (_has_octave(fa, fams_a, in_plane_only=in_plane)
                   and _has_octave(fb, fams_b, in_plane_only=in_plane))
        pair_gap = gap_pct(fa['freq'], fb['freq'])
        is_harmonic = any(
            _is_octave(sa, fa) and _is_octave(sb, fb)
            and (not in_plane or _in_plane(sa, sb))
            and (not same or _same_polarized(sa, sb))
            and abs(pair_gap - gap_pct(sa['freq'], sb['freq'])) < 1.0
            for sa, sb, _ in pairs
        )
        score = (in_plane,
                 prominent,
                 same and octaves and not is_harmonic,
                 octaves and not is_harmonic,
                 same and not is_harmonic,
                 same,
                 octaves,
                 fa['tries'] + fb['tries'],
                 -ratio,
                 fa['snr'] + fb['snr'])
        if best is None or score > best[0]:
            best = (score, fa, fb)
    if best is None:
        return None                                 # nothing comparable was heard
    return best[1], best[2]


def polar_class(tone: tuple) -> str:
    """'X'/'Y' when a line's energy is clearly along one machine axis, '?' otherwise
    (mixed = a structural mode, not a clean belt line)."""
    if len(tone) < 4:
        return '?'
    _, _, share_x, share_y = tone[:4]
    if share_x >= 0.65 and share_x > share_y:
        return 'X'
    if share_y >= 0.65 and share_y > share_x:
        return 'Y'
    return '?'


def machine_axes(hw, kl) -> 'tuple | None':
    """Find the machine X/Y directions with two jogs. Return None if they look alike."""
    from .collect import capture_stream, run_restore

    def direction(letter):
        # a slow multi-cycle shuttle at low accel, NOT a sharp jog: a 2 ms jerk mostly
        # excites the frame's ring, and raw PCA then reads the ring's direction for
        # BOTH axes (field: 'ambiguous' persisted after the sign fix). The commanded
        # shuttle lives at ~3 Hz — low-pass it out from under the 85+ Hz ring.
        shuttle = 'M204 S800\nG91\n' + 'G1 %s-3 F1200\nG1 %s3 F1200\n' % (letter, letter) * 3 \
                  + 'G90\nM400'
        if hasattr(kl, 'is_printing'):
            refuse_if_printing(kl)
        _, s = capture_stream(hw, shuttle, 1.8)
        fs = 1.0 / np.median(np.diff(s[:, 0]))
        acc = s[:, 1:4] - s[:, 1:4].mean(axis=0)
        kernel = np.ones(max(1, int(fs * 0.04))) / max(1, int(fs * 0.04))
        low = np.stack([np.convolve(acc[:, i], kernel, mode='same') for i in range(3)], axis=1)
        _, vecs = np.linalg.eigh(np.cov(low.T))
        return vecs[:, -1]

    accel = live_limits(kl)['max_accel']
    try:
        ex, ey = direction('X'), direction('Y')
    finally:
        # the shuttles lowered the accel; one that fails midway leaves relative moves too
        run_restore(lambda: kl.gcode('G90\nM204 S%.0f' % accel))
    if abs(float(np.dot(ex, ey))) > 0.5:            # jogs read alike: mounting is odd,
        return None                                 # fall back to unpolarized analysis
    return ex, ey


def tension_newtons(freq: float, span_cm: float, mu_g_per_m: float = GT2_MU) -> float:
    """String-model tension if freq is the fundamental of the specified span."""
    wave_speed = 2 * (span_cm / 100.0) * freq
    return (mu_g_per_m / 1000.0) * wave_speed * wave_speed


def pluck_mode(kl: Klippy, hw, args) -> int:
    """Guided pluck on each belt's LONGEST free span: with the head parked at the rear, a
    side span on small printers, the front span on big ones (field-tested: near-head spans
    are too short and stiff to ring usefully). A belt is
    accepted once two plucks show the same tone family (tone_families) — repeatability is
    the control. Motors stay enabled DURING the measurement (the pulley is held, so the
    span has defined ends) and are released at the end: the user's next move is a
    tensioner screw, and holding motors would fight it."""
    from .collect import capture_stream
    print('Pluck test: the head parks at the REAR so the side spans are at their longest. '
          'On the display cue, pluck the LONGEST free span of each belt (a side span on '
          'small printers, the front span on big ones) mid-span, like a guitar string — '
          'pull ~5 mm sideways, release sharply. Pluck HARD; equal spans for both belts. '
          'Each belt needs two agreeing plucks.')
    if args.dry_run:
        return 0
    refuse_if_printing(kl)
    kl.subscribe_accel(hw.accel_chip)
    # park at the REAR, X centered (user idea, field-born on a 120 mm V0): the side
    # spans between the front idlers and the gantry are then at their longest — twice
    # the center-parked length. f ~ 1/L, but the win is amplitude and ring time: a
    # longer span is softer at mid-point and decays slower, which is exactly what a
    # short stiff belt lacked. Left/right side spans stay equal (X centered), so the
    # A-vs-B comparison stays honest; the front span is unchanged for big machines.
    cx, _ = hw.center
    rear_y = float(kl.settings()['stepper_y']['position_max']) - 3.0
    # the session holds X and Y under current at standstill for 1 to 1.5 minutes: in
    # #133 four of five driver shutdowns came here. The guard checks at least once a
    # second, and every exit hands the motors over (release_gantry in the finally)
    guard = ThermalGuard(kl, kl.settings())
    screen = Screen(kl, hw.display)

    def cue(text, short):
        screen.update(text, force=True, short=short)
        print('>> %s' % text, flush=True)

    def hold(ms):
        # a dwell in 1 s pieces with the guard before each, as capture_stream does
        for start in range(0, ms, 1000):
            guard.check()
            kl.gcode('G4 P%d\nM400' % min(1000, ms - start))

    def measure_belt(label, ambient, rot):
        tries = []
        for attempt in range(1, args.plucks + 1):
            cue('Ready: belt %s in 3s' % label, 'Belt %s in 3s' % label)
            hold(3000)
            cue('PLUCK belt %s now! (listening 5s...)' % label, 'PLUCK %s NOW!' % label)
            _, samples = capture_stream(hw, 'G4 P5000', 4.8, guard.check)
            tones = pluck_tones(samples, ambient=ambient, rot=rot)
            if not tones:
                cue('Belt %s: nothing heard — again' % label, '%s: none, again' % label)
                print('   belt %s try %d: nothing heard' % (label, attempt))
                continue
            tries.append(tones)
            print('   belt %s try %d: [%s]' % (label, attempt, ', '.join(
                '%.0f(x%.0f%s)' % (t[0], t[1],
                                   ' %s' % polar_class(t) if polar_class(t) != '?' else '')
                for t in tones[:3])))
            fams = tone_families(tries)
            if fams:
                strongest = max(fams, key=lambda f: (f['tries'], f['snr']))
                print('   belt %s: family %.1f Hz seen %dx (pol=%s)'
                      % (label, strongest['freq'], strongest['tries'], strongest['cls']))
                if strongest['tries'] >= 2 and attempt >= 2:
                    return tone_families(tries)
            cue('Belt %s heard — once more' % label, '%s heard, again' % label)
        fams = tone_families(tries)
        if fams:
            return fams
        cue('FAILED: belt %s gave no stable tone' % label, '%s no tone: FAIL' % label)    # the display must say why
        raise SystemExit('belt %s: no two agreeing plucks in %d tries — pluck harder, '
                         'mid-span, and re-run' % (label, args.plucks))

    families = {}
    sigterm_hold = _SigtermHold()
    try:
        guard.preflight()                           # not on a hot driver
        Path(STATE).unlink(missing_ok=True)
        home_xy(kl, 'G28 X Y\nG90\nG1 X%.1f Y%.1f F6000\nM400' % (cx, rear_y))
        print('Capturing the quiet reference (do not touch)...')
        hold(1500)                                  # let the parking move's ring die out
        _, quiet = capture_stream(hw, 'G4 P3000', 2.8, guard.check)
        ambient = pluck_tones(quiet)
        if ambient:
            print('   ambient lines excluded: %s' % ', '.join('%.0f Hz' % f for f, *_ in ambient))
        # the calibration shuttles ring the belts, so they run AFTER the quiet reference —
        # a reference taken after them catches the belt's own lines and then subtracts the
        # very signal the plucks are for (field: 321/361 'ambient' = the 4f family)
        guard.check()
        rot = machine_axes(hw, kl)
        print('Axis calibration: %s' % ('X/Y directions identified' if rot else
                                        'ambiguous, comparing peaks without direction'))
        for label in ('A', 'B'):
            families[label] = measure_belt(label, ambient, rot)
        sigterm_hold.hold()
    except BaseException:
        sigterm_hold.hold()
        raise
    finally:
        sigterm_hold.hold()
        # hand the gantry over on every exit — verdict, failed plucks, Stop or a hot
        # driver — the user's next move is a tensioner screw; no parting G28: the
        # release forgets the homing (hands move the head) and every next job homes first
        exc = sys.exc_info()[1]
        if isinstance(exc, PrinterBusy):
            sigterm_hold.release(False, exc)
        elif isinstance(exc, DriverTooHot):
            release_on_thermal_stop(kl, exc, hold=sigterm_hold,
                                    release_fn=lambda: release_gantry(kl))
        else:
            run_restore(lambda: release_gantry(kl) if _motors_free_to_touch(kl) else None,
                        hold=sigterm_hold)

    pair = resolve_pair(families['A'], families['B'])
    if pair is None:
        raise SystemExit('no matching span family on both belts (A: %s / B: %s) — pluck '
                         'the SAME span on both and re-run'
                         % (', '.join('%.0fHz pol=%s' % (f['freq'], f['cls'])
                                      for f in families['A']),
                            ', '.join('%.0fHz pol=%s' % (f['freq'], f['cls'])
                                      for f in families['B'])))
    fam_a, fam_b = pair

    for label, family in (('A', fam_a), ('B', fam_b)):
        print('Belt %s peak %.1f Hz (axis %s, seen %dx)'
              % (label, family['freq'], family['cls'], family['tries']))
    fa, fb = fam_a['freq'], fam_b['freq']
    gap = gap_pct(fa, fb)
    competing = competing_suboctave(families['A'], families['B'], fam_a, fam_b)
    if competing is not None:
        alt_a, alt_b = competing
        alt_gap = gap_pct(alt_a['freq'], alt_b['freq'])
        primary_kind = 'directed' if _same_polarized(fam_a, fam_b) else 'candidate'
        message = ('Ambiguous peaks: %s A %.1f / B %.1f Hz (gap %.2f%%) vs shared peak '
                   'A %.1f / B %.1f Hz (axis %s/%s, gap %.2f%%). Harmonic unknown.'
                   % (primary_kind, fa, fb, gap, alt_a['freq'], alt_b['freq'],
                      alt_a['cls'], alt_b['cls'], alt_gap))
        print(message)
        print('Verify the peaks independently before adjusting a belt. Equal tension not recorded.')
        screen.final(message + ' Motors off.', 'Ambiguous f?')
        return 0
    verdict = 'within' if gap < args.tolerance else 'outside'
    message = ('Peaks A %.1f / B %.1f Hz, gap %.2f%% (%s %g%% tolerance). Harmonic unknown.'
               % (fa, fb, gap, verdict, args.tolerance))
    print(message)
    print('Only for identical belts, equal spans and the same harmonic, '
          'estimated tension A vs B is %+.1f%%.' % (((fa / fb) ** 2 - 1) * 100))
    if args.span:
        for label, order in [('fundamental', 1), ('second harmonic', 2)]:
            ta = tension_newtons(fa / order, args.span, args.mu)
            tb = tension_newtons(fb / order, args.span, args.mu)
            print('If %s at SPAN=%g cm and MU=%g g/m, A ~ %.1f N, B ~ %.1f N.'
                  % (label, args.span, args.mu, ta, tb))
    print('Verify the peaks independently before adjusting a belt.')
    save_state(fa, fb)
    screen.final(message + ' Motors off.', 'Gap %.1f%% f?' % gap)
    return 0
