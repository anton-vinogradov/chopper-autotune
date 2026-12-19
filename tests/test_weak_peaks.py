import pytest

from chopper_autotune import peaks


def test_issue_180_motor_b_sc2_checks_both_weak_peaks_at_step_two():
    # Rounded readings at 20, 22, ..., 120 mm/s from 20261216_114207_speed_y_SC2.
    forward = [
        648, 892, 1186, 1117, 1022, 933, 888, 800, 804, 829, 815, 951, 1217,
        1059, 1235, 1611, 1199, 1066, 992, 1006, 979, 1063, 1071, 1138, 1019, 998,
        1066, 1215, 1259, 1246, 1274, 1289, 1489, 1951, 2641, 2594, 2632, 3123, 4330,
        7225, 5447, 3236, 2246, 2036, 1946, 1847, 1689, 1709, 1668, 1678, 1695,
    ]
    reverse = [
        701, 893, 1155, 1198, 1102, 1034, 917, 870, 861, 926, 907, 1037, 1449,
        1405, 1525, 2098, 1470, 1162, 1012, 998, 1004, 1059, 1116, 1061, 973, 939,
        1016, 1081, 1184, 1143, 1172, 1146, 1145, 1460, 1762, 2047, 2343, 2867, 3893,
        5294, 3491, 2696, 2146, 1852, 1781, 1653, 1548, 1513, 1486, 1532, 1469,
    ]
    values = [(a + b) / 2 for a, b in zip(forward, reverse)]
    curve = list(zip(range(20, 121, 2), values))
    tuning = peaks.find_peaks(peaks.smooth(values))
    assert [curve[i][0] for i in tuning] == [98]
    primary = peaks.recommend(curve, tuning)
    checks = peaks.checkpoints(curve, forward, reverse, primary)
    assert [point['speed'] for point in checks] == [26, 50, 98]
    assert all('weak peak' in point['reason'] for point in checks[:2])


def test_a_scan_peak_below_the_local_threshold_still_needs_verification():
    speeds = range(20, 121, 2)
    values = [max(3000, 4100 - 100 * abs(s - 60), 3350 - 50 * abs(s - 92)) for s in speeds]
    curve = list(zip(speeds, values))
    tuning = peaks.find_peaks(peaks.smooth(values))
    assert [curve[i][0] for i in tuning] == [60, 92]
    primary = peaks.recommend(curve, tuning)
    assert primary == 60
    points = peaks.checkpoints(curve, values, values, primary)
    assert [point['speed'] for point in points] == [60, 92]


@pytest.mark.parametrize('right, expected', [(850, [22]), (851, [])])
def test_local_threshold_includes_15_percent_above_the_higher_valley(right, expected):
    values = [200, 920, 1160, 920, right]
    curve = list(enumerate(values, 20))
    points = peaks.checkpoints(curve, values, values, None)
    assert [point['speed'] for point in points] == expected


@pytest.mark.parametrize('spike', [1100, 2200])
def test_a_single_spike_at_the_tuning_speed_is_suspect_even_after_smoothing(spike):
    values = [1000, 1000, 1000, spike, 1000, 1000, 1000]
    curve = list(enumerate(values, 20))
    primary = peaks.recommend(curve, peaks.find_peaks(peaks.smooth(values)))
    point, = peaks.checkpoints(curve, values, values, primary)
    assert point['uncertain'] and 'spike' in point['reason']


def test_clipped_peaks_stay_inside_both_edges_of_the_scan():
    values = [2400, 1900, 1100, 1000, 1100, 1900, 2400]
    points = peaks.checkpoints(list(enumerate(values, 20)), values, values, None)
    assert [point['speed'] for point in points] == [20, 26]
    assert all(point['uncertain'] and 'scan-edge maximum' in point['reason'] for point in points)


def test_nearly_flat_curve_has_no_checkpoints():
    values = [1000, 1010, 990, 1000] * 4
    assert not peaks.checkpoints(list(enumerate(values, 20)), values, values, None)


def test_requested_speeds_include_gaps_in_the_grid_and_merge_with_peaks():
    values = [100, 200, 300, 200, 100]
    curve = list(zip(range(20, 29, 2), values))
    points = peaks.checkpoints(curve, values, values, 24, (26, 23, 24, 23))
    assert [point['speed'] for point in points] == [23, 24, 26]
    assert 'tuning speed' in points[1]['reason'] and 'peak' in points[1]['reason']


def test_explicit_speeds_without_a_scan_keep_the_tuning_speed_once():
    low, high = peaks.add_speeds([], 104, (52, 104, 52))
    assert low['speed'] == 52 and high['speed'] == 104
    assert 'tuning speed' in high['reason']


def test_missing_direction_stops_selection():
    values = [100, 200, 300, 200, 100]
    with pytest.raises(ValueError, match='incomplete scan'):
        peaks.checkpoints(list(enumerate(values, 20)), values, values[:-1], 22)


@pytest.mark.parametrize('primary, extra', [(19, ()), (22, (25,)), (22, (20.5,))])
def test_invalid_requests_stop_selection(primary, extra):
    values = [100, 200, 300, 200, 100]
    with pytest.raises(ValueError, match='scanned range'):
        peaks.checkpoints(list(enumerate(values, 20)), values, values, primary, extra)


@pytest.mark.parametrize('reverse', [False, True])
def test_a_plateau_touching_the_scan_boundary_requires_review_from_either_side(reverse):
    from chopper_autotune import tune
    values = [50, 60, 40, 10, 10, 10, 40, 90, 50, 10, 10]
    if reverse:
        values.reverse()
    curve = list(zip(range(20, 42, 2), values))
    tuning = peaks.find_peaks(peaks.smooth(values))
    primary = peaks.recommend(curve, tuning)
    assert [curve[i][0] for i in tuning] == [26 if reverse else 34]
    checks = peaks.checkpoints(curve, values, values, primary)
    extra, = [point for point in checks if point['speed'] != primary]
    assert extra['speed'] == (40 if reverse else 20)
    assert extra['uncertain'] and 'near scan edge' in extra['reason']
    candidate = dict(axis='x', speeds=[primary], tune_comparison=dict(
        lower_by_direction=[4, 4], selected=[900] * 4, yours=[1000] * 4))
    warning, _ = tune.autosave_review([candidate], {'x': dict(checkpoints=checks)})
    assert 'No motors saved' in warning and '%s mm/s' % extra['speed'] in warning


def test_a_lone_uncertain_tuning_peak_does_not_authorize_an_automatic_write():
    from chopper_autotune import tune
    values = [1000, 1000, 1000, 2200, 1000, 1000, 1000]
    curve = list(enumerate(values, 20))
    primary = peaks.recommend(curve, peaks.find_peaks(peaks.smooth(values)))
    checks = peaks.checkpoints(curve, values, values, primary)
    candidate = dict(axis='x', speeds=[primary], tune_comparison=dict(
        lower_by_direction=[4, 4], selected=[900] * 4, yours=[1000] * 4))
    warning, _ = tune.autosave_review([candidate], {'x': dict(checkpoints=checks)})
    assert 'No motors saved' in warning and 'uncertain' in warning


def test_a_weak_interior_hump_is_not_a_recommendation_above_a_dominant_edge():
    values = [100, 100, 260, 360, 260, 100, 100, 210, 550, 940]
    for raw in (values, values[::-1]):
        curve = list(enumerate(raw, 30))
        tuning = peaks.find_peaks(peaks.smooth(raw))
        assert tuning
        assert peaks.recommend(curve, tuning) is None
