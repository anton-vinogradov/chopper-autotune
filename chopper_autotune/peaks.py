"""Peak selection shared by the speed scan and the offline diagnostic report."""
from __future__ import annotations


def smooth(values: 'list[float]') -> 'list[float]':
    if len(values) < 3:
        return list(values)
    inner = [(values[i - 1] + values[i] + values[i + 1]) / 3 for i in range(1, len(values) - 1)]
    return [values[0]] + inner + [values[-1]]


def find_peaks(magnitudes: 'list[float]', prominence_ratio: float = 0.15) -> 'list[int]':
    """Indices of local maxima whose prominence exceeds the given share of the curve span."""
    n = len(magnitudes)
    if n < 3:
        return []
    span = max(magnitudes) - min(magnitudes)
    if span <= 0:
        return []
    peaks = []
    for i in range(1, n - 1):
        if not magnitudes[i - 1] <= magnitudes[i] > magnitudes[i + 1]:
            continue
        left_min = right_min = magnitudes[i]
        for j in range(i - 1, -1, -1):
            if magnitudes[j] > magnitudes[i]:
                break
            left_min = min(left_min, magnitudes[j])
        for j in range(i + 1, n):
            if magnitudes[j] > magnitudes[i]:
                break
            right_min = min(right_min, magnitudes[j])
        if magnitudes[i] - max(left_min, right_min) >= prominence_ratio * span:
            peaks.append(i)
    return peaks


def find_valleys(magnitudes: 'list[float]', prominence_ratio: float = 0.15) -> 'list[int]':
    """Indices of local minima — the mirror of find_peaks — the quiet dips between resonances."""
    return find_peaks([-magnitude for magnitude in magnitudes], prominence_ratio)


def recommend(curve: 'list[tuple[int, float]]', peaks: 'list[int]') -> 'int | None':
    """Lowest peak speed that is at least half as strong as the strongest peak.

    A weak low-speed hump is a worse tuning point than the dominant resonance:
    register differences drown in noise there.
    """
    if not peaks:
        return None
    strongest = max(curve[i][1] for i in peaks)
    for i in peaks:
        if curve[i][1] >= 0.5 * strongest:
            return curve[i][0]
    return None
