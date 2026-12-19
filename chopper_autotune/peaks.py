"""Peak selection shared by the speed scan and the offline diagnostic report."""
from __future__ import annotations


def smooth(values: 'list[float]') -> 'list[float]':
    if len(values) < 3:
        return list(values)
    inner = [(values[i - 1] + values[i] + values[i + 1]) / 3 for i in range(1, len(values) - 1)]
    return [values[0]] + inner + [values[-1]]


def _peak_bases(magnitudes, *, edges=False):
    """Yield each maximum and the higher of its two surrounding valleys."""
    n = len(magnitudes)
    for i, height in enumerate(magnitudes):
        if not edges and i in (0, n - 1):
            continue
        if i and magnitudes[i - 1] > height:
            continue
        # On a plateau touching either edge, keep the boundary as a check.
        if i + 1 < n and (magnitudes[i + 1] > height or (i and magnitudes[i + 1] == height)):
            continue
        valleys = []
        for side in (range(i - 1, -1, -1), range(i + 1, n)):
            if not side:
                continue
            valley = height
            for j in side:
                if magnitudes[j] > height:
                    break
                valley = min(valley, magnitudes[j])
            valleys.append(valley)
        if valleys:
            yield i, max(valleys)


def find_peaks(magnitudes: 'list[float]', prominence_ratio: float = 0.15) -> 'list[int]':
    """Indices of local maxima whose prominence exceeds the given share of the curve span."""
    if len(magnitudes) < 3:
        return []
    span = max(magnitudes) - min(magnitudes)
    if span <= 0:
        return []
    return [i for i, base in _peak_bases(magnitudes)
            if magnitudes[i] - base >= prominence_ratio * span]


def find_valleys(magnitudes: 'list[float]', prominence_ratio: float = 0.15) -> 'list[int]':
    """Indices of local minima — the mirror of find_peaks — the quiet dips between resonances."""
    return find_peaks([-magnitude for magnitude in magnitudes], prominence_ratio)


def recommend(curve: 'list[tuple[int, float]]', peaks: 'list[int]') -> 'int | None':
    """Lowest peak at least half as strong as every peak and both ends of the scan.

    A weak low-speed hump is a worse tuning point than the dominant resonance:
    register differences drown in noise there.
    """
    if not peaks:
        return None
    strongest = max(curve[0][1], curve[-1][1], max(curve[i][1] for i in peaks))
    for i in peaks:
        if curve[i][1] >= 0.5 * strongest:
            return curve[i][0]
    return None


def _check_peaks(smoothed, required=()):
    # A dominant peak can hide smaller ones if we use the whole scan's span (#180).
    return {i: base for i, base in _peak_bases(smoothed, edges=True)
            if smoothed[i] > base and (smoothed[i] - base >= 0.15 * smoothed[i] or i in required)}


def _peak_warnings(i, base, raw, sides):
    warnings = []
    if i <= 1 or i >= len(raw) - 2:
        warnings.append('near scan edge')
    # A single spike can fill all three points of a smoothed maximum.
    window = raw[max(0, i - 1):i + 2]
    if not any(a > base and b > base for a, b in zip(window, window[1:])):
        warnings.append('possible single spike')
    # Allow a shift of one scan step between the two directions.
    fwd, rev = (any(j in side for j in range(i - 1, i + 2)) for side in sides)
    if fwd != rev:
        warnings.append('forward only' if fwd else 'reverse only')
    elif not fwd:
        warnings.append('neither direction meets the local peak threshold')
    return warnings


def add_speeds(points, primary, extra=()) -> 'list[dict]':
    """Merge requested speeds with a plan, including when there was no scan."""
    by_speed = {point['speed']: dict(point) for point in points}
    if primary is not None and primary not in by_speed:
        by_speed[primary] = dict(speed=primary, reason='tuning speed', uncertain=False)
    for speed in extra:
        if speed not in by_speed:
            by_speed[speed] = dict(speed=speed, reason='user speed', uncertain=False)
    return [by_speed[speed] for speed in sorted(by_speed)]


def checkpoints(curve, forward, reverse, primary, extra=(), *, use_smoothed=True) -> 'list[dict]':
    """Select speeds to compare from a complete scan of one motor, in speed order."""
    if len(forward) != len(curve) or len(reverse) != len(curve):
        raise ValueError('incomplete scan directions')
    extra = tuple(extra)
    requested = extra if primary is None else (*extra, primary)
    if any(type(s) is not int or not curve or not curve[0][0] <= s <= curve[-1][0]
           for s in requested):
        raise ValueError('check speeds must be integers within the scanned range')
    raw = [m for _, m in curve]
    heights = smooth(raw) if use_smoothed else raw
    tuning = set(find_peaks(heights))
    sides = [_check_peaks(smooth(values) if use_smoothed else values) for values in (forward, reverse)]
    required = {i for i, (s, _) in enumerate(curve) if s in requested}
    if primary is not None:
        # On a high background, a peak reported by Tune can miss the local threshold.
        required.update(tuning)
    points = []
    for i, base in _check_peaks(heights, required).items():
        speed = curve[i][0]
        if i in (0, len(curve) - 1):
            peak = 'scan-edge maximum'
        else:
            peak = 'peak' if i in tuning else 'weak peak'
        reasons = ['tuning speed'] if speed == primary else []
        reasons.append('%s (%.0f%% prominence)' % (peak, 100 * (heights[i] - base) / heights[i]))
        warnings = _peak_warnings(i, base, raw, sides)
        points.append(dict(speed=speed, reason=', '.join(reasons + warnings),
                           uncertain=bool(warnings)))
    return add_speeds(points, primary, extra)
