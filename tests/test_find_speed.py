import pytest

from chopper_autotune.dataset import Dataset
from chopper_autotune.find_speed import (build_curve, cruise_for, find_peaks, recommend,
                                         scan_id, smooth)
from conftest import parked_query


def test_motor_b_in_issue_180_selects_the_smoothed_peak_at_104():
    # Rounded medians at 35..110 mm/s from the TMC2240/LIS2DW report in
    # https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7739020451
    # The progress log of that version printed means instead of these medians.
    medians = [
        712, 653, 679, 685, 628, 642, 650, 805, 914, 1038,
        1035, 921, 851, 890, 939, 1039, 1128, 1210, 1138, 970,
        883, 882, 990, 925, 926, 847, 819, 834, 829, 861,
        914, 969, 1020, 1111, 987, 908, 916, 895, 919, 939,
        971, 962, 1011, 988, 1041, 1000, 1104, 1204, 1295, 1431,
        1597, 1803, 1900, 2053, 2085, 1985, 1964, 1869, 1872, 1816,
        1850, 1897, 2152, 2381, 2694, 3123, 3393, 4025, 5102, 4973,
        4368, 3916, 3145, 2728, 2433, 2153,
    ]
    curve = list(enumerate(medians, 35))
    smoothed = smooth(medians)
    assert 52 - 35 in find_peaks(smoothed, prominence_ratio=0)
    peaks = find_peaks(smoothed)
    assert [curve[i][0] for i in peaks] == [104]
    assert recommend(curve, peaks) == 104


@pytest.mark.parametrize('resume', [False, True])
def test_scan_progress_shows_the_same_median_as_the_curve(tmp_path, monkeypatch, capsys, resume):
    from types import SimpleNamespace
    from chopper_autotune import find_speed

    ds = Dataset.create(tmp_path, {})
    values = iter([10, 10, 10, 10, 10, 100])
    if resume:
        for i in range(2):
            for direction in (1, -1):
                ds.append(dict(kind='speed', id=scan_id(104, i, direction), speed=104,
                               status='ok', score={'median_magnitude': next(values)}))

    def measure(hw, ds, args, record, *rest):
        record.update(status='ok', score={'median_magnitude': next(values)})
        ds.append(record)

    monkeypatch.setattr(find_speed, 'measure_move', measure)
    find_speed.run_sweep(SimpleNamespace(motor='B'), ds, SimpleNamespace(iterations=3, source='stream'),
                         [(104, 0.4)], 1000, SimpleNamespace(update=lambda *a, **kw: None),
                         None, ds.done_ids())
    assert build_curve(ds) == [(104, 10)]
    assert '104 mm/s: median 10.0' in capsys.readouterr().out


def test_scan_sweeps_on_stock_registers_and_restores(tmp_path, monkeypatch):
    # a well-tuned config suppresses the very resonance peak the scan looks for,
    # so the sweep must run on Klipper defaults and restore the tuning afterwards
    import chopper_autotune.find_speed as fs
    from chopper_autotune import tmc
    from chopper_autotune.cli import build_parser
    from chopper_autotune.collect import Hardware

    class FakeKl:
        path = '<sock>'
        request = staticmethod(parked_query)

        def __init__(self):
            self.scripts = []

        def settings(self):
            return {}

        def absolute_coordinates(self):
            return True

        def stepper_states(self):
            return {'stepper_x': True, 'stepper_y': True, 'stepper_z': True}

        def gcode(self, script):
            self.scripts.append(script)

        def gcode_output(self, script):
            if 'REGISTER=GCONF' in script:
                return ['GCONF: 00000004 en_spreadcycle=1']
            if 'REGISTER=CHOPCONF' in script:
                return ['CHOPCONF: 00000622 toff=2 hstrt=2 hend=12']
            return []

        def subscribe_accel(self, chip):
            pass

        def is_printing(self):
            return False

    kl = FakeKl()
    baseline = {'tbl': 0, 'toff': 2, 'hstrt': 2, 'hend': 12}
    hw = Hardware(kl=kl, stepper='stepper_x', driver=tmc.DRIVERS['2209'],
                  accel_chip='adxl345', kinematics='corexy', axis_span=260,
                  center=(130, 130), max_accel=10000, baseline=baseline)
    monkeypatch.setattr(fs, 'detect_hardware', lambda kl_, axis: hw)
    monkeypatch.setattr(fs, 'measure_baseline', lambda hw_, ds, args, done: None)

    def fake_move(hw_, ds, args, record, speed, cruise, travel, direction, accel, before):
        record['status'] = 'ok'
        record['score'] = {'median_magnitude': 100.0}
        ds.append(record)
        return record

    monkeypatch.setattr(fs, 'measure_move', fake_move)
    args = build_parser().parse_args(
        ['find-speed', '--axis', 'x', '--yes', '--min-speed', '58', '--max-speed', '58',
         '--dataset', str(tmp_path / 'ds'), '--no-raw'])
    code, recommended, loudest = fs.scan(kl, args)
    assert (code, recommended, loudest) == (0, None, 58)      # single flat point: no peaks

    sweep_set = next(s for s in kl.scripts if 'FIELD=hend' in s and 'VALUE=0' in s)
    restore_set = next(s for s in reversed(kl.scripts) if 'FIELD=hend' in s)
    assert 'VALUE=0' in sweep_set                     # Klipper default hend for the sweep
    assert 'VALUE=12' in restore_set                  # tuned baseline restored afterwards
    assert Dataset.open(tmp_path / 'ds').manifest()['scan_registers'] == \
        tmc.KLIPPER_DEFAULT.fields()


def test_cruise_for_respects_travel_limit():
    assert cruise_for(50, 1000, 104, 1.0) == 1.0
    # 120 mm/s: accel path 14.4mm leaves 89.6mm -> 0.747s of cruise
    assert cruise_for(120, 1000, 104, 1.0) == pytest.approx((104 - 14.4) / 120)


def test_find_peaks_two_humps():
    curve = [100, 120, 500, 900, 520, 140, 130, 300, 1400, 2100, 1300, 400, 200]
    peaks = find_peaks(curve)
    assert [curve[i] for i in peaks] == [900, 2100]


def test_find_peaks_ignores_noise_and_flat():
    assert find_peaks([100.0] * 10) == []
    noisy = [100, 104, 99, 103, 101, 98, 102, 100]
    assert find_peaks(noisy, prominence_ratio=1.0) == []


def test_smooth_keeps_length_and_ends():
    values = [1.0, 10.0, 1.0, 10.0, 1.0]
    smoothed = smooth(values)
    assert len(smoothed) == 5
    assert smoothed[0] == 1.0 and smoothed[-1] == 1.0
    assert smoothed[1] == pytest.approx(4.0)


def test_recommend_skips_weak_low_peak():
    # real case from the first hardware sweep: 34 mm/s hump is 2.4x weaker than 58 mm/s
    curve = [(32, 1100), (34, 1120), (36, 1000), (56, 2000), (58, 2676), (60, 2100)]
    assert recommend(curve, [1, 4]) == 58
    # comparable peaks: prefer the lowest speed
    assert recommend([(50, 2000), (100, 2100)], [0, 1]) == 50
    assert recommend([(50, 2000)], []) is None


def test_scan_id():
    assert scan_id(55, 0, 1) == 'v055_i0_fwd'
    assert scan_id(120, 2, -1) == 'v120_i2_rev'


def test_build_curve_medians(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {'mode': 'find-speed'})
    for speed, magnitudes in ((40, (100, 140)), (42, (900, 1100))):
        for i, magnitude in enumerate(magnitudes):
            ds.append({'id': 'v%03d_%d' % (speed, i), 'kind': 'speed', 'status': 'ok',
                       'speed': speed, 'score': {'median_magnitude': magnitude}})
    ds.append({'id': 'baseline', 'kind': 'baseline', 'status': 'ok',
               'score': {'median_magnitude': 50}})
    ds.append({'id': 'v040_bad', 'kind': 'speed', 'status': 'failed', 'speed': 40})

    assert build_curve(ds) == [(40, 120), (42, 1000)]


def test_rising_at_edge_flags_a_clipped_peak():
    from chopper_autotune.find_speed import rising_at_edge
    # the measured failure: monotonic rise into the range top = the peak is clipped
    rising = [(100, 1500), (110, 1800), (120, 2230)]
    assert rising_at_edge(rising, max_speed=120, step=2)
    # an interior maximum is not an edge case
    interior = [(40, 900), (58, 2676), (80, 1200), (120, 800)]
    assert not rising_at_edge(interior, max_speed=120, step=2)
    # too little data to judge
    assert not rising_at_edge([(20, 100), (22, 200)], max_speed=22, step=2)


def test_fit_max_speed_respects_the_travel_limit():
    from chopper_autotune.find_speed import MIN_CRUISE_SEC, cruise_for, fit_max_speed
    accel, limit, measure_time = 1000.0, 104.0, 1.0
    top = fit_max_speed(accel, limit, measure_time, step=2)
    assert cruise_for(top, accel, limit, measure_time) >= MIN_CRUISE_SEC
    assert cruise_for(top + 2, accel, limit, measure_time) < MIN_CRUISE_SEC
    assert top > 120                     # the old default was nowhere near the real ceiling


def test_cruise_for_zero_speed_is_zero_not_a_crash():
    assert cruise_for(0, 4000, 200, 2.0) == 0.0


def scan_failing(stub_printer, monkeypatch, failing_every: int, rising: bool = False,
                 command: str = 'find-speed', fails_above: int = 10 ** 6):
    """The real scan on the stub printer; every `failing_every`-th move fails, and every
    move above `fails_above` mm/s, the first failure with the driver error. `rising`: a
    curve still rising at the range edge."""
    import chopper_autotune.find_speed as find_speed
    from chopper_autotune import resonance_map
    from chopper_autotune.cli import build_parser
    moves = stub_printer.speeds = []

    def move(hw, ds, args, record, speed, cruise, travel, direction, accel, before_move):
        moves.append(speed)
        if len(moves) % failing_every == 0 or speed > fails_above:
            first = not any(r.get('status') == 'failed' for r in ds.records())
            record.update(status='failed', error='drv_err=1' if first else 'TimeoutError')
        else:
            record.update(status='ok', score={'median_magnitude': float(speed) if rising
                                              else 2000.0 - 30 * abs(speed - 60)})
        ds.append(record)
        return record
    monkeypatch.setattr(find_speed, 'measure_move', move)
    args = build_parser().parse_args([command, '--axis', 'x', '--yes', '--no-raw'])
    if command == 'map':
        return resonance_map.resonance_map(stub_printer.kl(), args)
    return find_speed.scan(stub_printer.kl(), args)


def test_a_scan_that_mostly_failed_names_its_first_error(stub_printer, monkeypatch):
    # #133: 95 of 102 moves failed on a driver error, and the user read 'no clear peaks'
    with pytest.raises(SystemExit, match=r'^motor A: the speed scan failed on \d+ of \d+ moves; '
                                         r'the first error: drv_err=1$'):
        scan_failing(stub_printer, monkeypatch, failing_every=2)


@pytest.mark.parametrize('rising', [False, True])
def test_an_incomplete_scan_offers_neither_a_peak_nor_a_fallback_speed(
        stub_printer, monkeypatch, capsys, rising):
    result = scan_failing(stub_printer, monkeypatch, failing_every=10, rising=rising)
    assert result == (2, None, None)
    assert max(stub_printer.speeds) <= 120
    out = capsys.readouterr().out
    assert 'scan moves failed; the first error: drv_err=1' in out and 'Resonance peaks' not in out
    assert [s for s in stub_printer.log if s.startswith('M117 ')][-1] == 'M117 A scan failed'
    assert [s for s in stub_printer.log if s.startswith('M118 ')] == [
        'M118 Motor A: incomplete speed scan. Check the log and repeat the scan.']


def test_a_failing_scan_is_not_extended_to_faster_moves(stub_printer, monkeypatch):
    # a rising curve asks for faster moves: not on a setup that fails half of them
    with pytest.raises(SystemExit, match='motor A: the speed scan failed'):
        scan_failing(stub_printer, monkeypatch, failing_every=2, rising=True)
    assert max(stub_printer.speeds) <= 120


def test_a_map_of_a_mostly_failed_scan_is_no_map(stub_printer, monkeypatch):
    # CHOPPER_MAP draws its peaks and dips from the same sweep: its holes read as dips
    with pytest.raises(SystemExit, match='motor A: the speed scan failed'):
        scan_failing(stub_printer, monkeypatch, failing_every=2, command='map')


def test_failures_of_a_range_this_run_does_not_measure_do_not_count(tmp_path):
    # a resumed dataset may hold the failed moves of an earlier, wider scan
    from chopper_autotune.find_speed import planned_ids, refuse_a_failed_scan
    ds = Dataset.create(tmp_path / 'resumed', {})
    plan = [(speed, 1.0) for speed in (20, 22)]
    for speed, status in ((20, 'ok'), (22, 'ok'), (160, 'failed'), (180, 'failed'), (200, 'failed')):
        for direction in (1, -1):
            ds.append({'id': scan_id(speed, 0, direction), 'kind': 'speed', 'status': status,
                       'error': 'drv_err=1', 'score': {'median_magnitude': 100}})
    refuse_a_failed_scan(ds, 'A', planned_ids(plan, 1))
    with pytest.raises(SystemExit, match='failed on 6 of 10 moves'):
        refuse_a_failed_scan(ds, 'A', planned_ids(plan + [(160, 1.0), (180, 1.0), (200, 1.0)], 1))


def test_extended_scan_keeps_the_full_plan_for_verification(stub_printer, monkeypatch):
    from chopper_autotune import check_results
    scan_failing(stub_printer, monkeypatch, 1000, rising=True)
    assert max(stub_printer.speeds) > 120
    report = check_results.summarize(stub_printer.roots[0])
    assert report['replay'] == 'complete'
    assert report['curve'][-1][0] == max(stub_printer.speeds)


def test_failures_of_the_extended_range_count_too(stub_printer, monkeypatch):
    # the curve rises past 120, and every faster move fails
    with pytest.raises(SystemExit, match='motor A: the speed scan failed on 40 of 142 moves'):
        scan_failing(stub_printer, monkeypatch, failing_every=10 ** 6, rising=True, fails_above=120)


def test_a_map_with_many_peaks_names_on_the_display_those_that_fit(stub_printer, monkeypatch):
    # the conftest guard holds every M117 to a 16-character LCD row
    import chopper_autotune.find_speed as find_speed
    from chopper_autotune import resonance_map
    from chopper_autotune.cli import build_parser

    def move(hw, ds, args, record, speed, cruise, travel, direction, accel, before_move):
        record.update(status='ok', score={'median_magnitude': 1000.0 + 600 * (speed // 10 % 2)})
        ds.append(record)
        return record
    monkeypatch.setattr(find_speed, 'measure_move', move)
    monkeypatch.setattr(resonance_map, 'save_state', lambda *args: None)
    assert resonance_map.resonance_map(stub_printer.kl(), build_parser().parse_args(
        ['map', '--axis', 'x', '--yes', '--no-raw'])) == 0
    shown = [line[len('M117 '):] for line in stub_printer.log if line.startswith('M117 A pk')]
    assert shown and shown[-1].count(',') >= 2


def test_a_map_asked_about_a_print_speed_answers_it_on_the_display(stub_printer, monkeypatch):
    # PRINT_SPEED asks whether that speed rings: the answer is what the display keeps
    import re

    import chopper_autotune.find_speed as find_speed
    from chopper_autotune import resonance_map
    from chopper_autotune.cli import build_parser

    def move(hw, ds, args, record, speed, cruise, travel, direction, accel, before_move):
        record.update(status='ok', score={'median_magnitude': 1000.0 + 600 * (speed // 10 % 2)})
        ds.append(record)
        return record
    monkeypatch.setattr(find_speed, 'measure_move', move)
    monkeypatch.setattr(resonance_map, 'save_state', lambda *args: None)
    resonance_map.resonance_map(stub_printer.kl(), build_parser().parse_args(
        ['map', '--axis', 'x', '--yes', '--no-raw', '--print-speed', '50']))
    shown = [line[len('M117 '):] for line in stub_printer.log if line.startswith('M117 ')]
    assert re.match(r'^A 50( ok|>\d)', shown[-1]), shown[-1]


@pytest.mark.parametrize('stop_at', [84, 150])
def test_resume_finishes_the_recorded_extension_before_choosing_another(
        stub_printer, monkeypatch, tmp_path, stop_at, capsys):
    from chopper_autotune import check_results, find_speed
    from chopper_autotune.cli import build_parser

    def scan(*extra):
        args = build_parser().parse_args(['find-speed', '--axis', 'x', '--yes',
                                          '--dataset', str(tmp_path), *extra])
        return find_speed.scan(stub_printer.kl(), args)

    measured = []
    def move(hw, ds, args, record, speed, *rest):
        if speed == stop_at:
            raise KeyboardInterrupt
        measured.append(record['id'])
        record.update(status='ok', score={'median_magnitude': max(100, 3000 - (
            20 if speed < 140 else 100) * abs(speed - 140))})
        ds.append(record)
    monkeypatch.setattr(find_speed, 'measure_move', move)
    with pytest.raises(KeyboardInterrupt):
        scan()
    assert 'additional moves' in capsys.readouterr().out
    ds = Dataset.open(tmp_path)
    assert ds.manifest()['speeds'][-1] == (120 if stop_at == 84 else 160)
    before = len(measured)
    stop_at = None
    with pytest.raises(SystemExit, match='new dataset'):
        scan('--iterations', '2')
    if ds.manifest()['speeds'][-1] == 160:
        with monkeypatch.context() as patch:
            patch.setattr(find_speed, 'fit_max_speed', lambda *args: 140)
            with pytest.raises(SystemExit, match='motion limits'):
                scan()
    assert len(measured) == before
    assert scan() == (0, 138, 140)  # smoothing shifts the asymmetric peak one step
    result = check_results.summarize(tmp_path)
    assert result['replay'] == 'complete' and result['quality']['missing'] == 0
    assert result['issues'] == [] and result['curve'][-1][0] == 160
    assert len(measured) == len(set(measured)) == 142
    assert ds.manifest()['initial_speeds'][-1] == 120
    assert ds.manifest()['speeds'][-1] == 160
    assert 'Could not verify the scan' not in (tmp_path / 'report.html').read_text()
    ds.update_manifest(speeds=ds.manifest()['speeds'][:-1])
    with pytest.raises(SystemExit, match='outside_plan'):
        scan()
    assert len(measured) == 142


@pytest.mark.parametrize('tail', [[300, 500, 400], [300, 500, 500], [300, 300, 500]])
def test_a_falling_flat_or_isolated_high_tail_never_adds_moves(tail):
    from chopper_autotune.find_speed import rising_at_edge
    assert not rising_at_edge(list(zip([116, 118, 120], tail)), max_speed=120, step=2)


def test_a_dominant_edge_holds_a_weak_interior_peak_without_extending_the_scan(
        stub_printer, monkeypatch, tmp_path, capsys):
    from chopper_autotune import check_results, find_speed
    from chopper_autotune.cli import build_parser

    def move(hw, ds, args, record, speed, *rest):
        magnitudes = [100, 100, 260, 360, 260, 100, 100, 210, 550, 940]
        record.update(status='ok', score={'median_magnitude': magnitudes[speed - 30]})
        ds.append(record)

    monkeypatch.setattr(find_speed, 'measure_move', move)
    args = build_parser().parse_args(['find-speed', '--axis', 'x', '--yes',
                                      '--dataset', str(tmp_path), '--min-speed', '30',
                                      '--max-speed', '39', '--step', '1'])
    assert find_speed.scan(stub_printer.kl(), args) == (0, None, 39)
    assert 'too weak compared with the edge' in capsys.readouterr().out
    report = check_results.summarize(tmp_path)
    assert report['recommended_speed'] is None and report['quality']['ok'] == 20
    assert 'No clear resonance peak' in (tmp_path / 'report.html').read_text()


def test_a_missing_record_stops_a_rising_scan_before_the_extension(
        stub_printer, monkeypatch, tmp_path):
    from chopper_autotune import check_results, find_speed
    from chopper_autotune.cli import build_parser

    def move(hw, ds, args, record, speed, *rest):
        record.update(status='ok', score={'median_magnitude': speed * 10})
        if speed != 84 or record['direction'] != 1:
            ds.append(record)

    monkeypatch.setattr(find_speed, 'measure_move', move)
    args = build_parser().parse_args(['find-speed', '--yes', '--dataset', str(tmp_path)])
    assert find_speed.scan(stub_printer.kl(), args) == (2, None, None)
    report = check_results.summarize(tmp_path)
    assert report['curve'][-1][0] == 120
    assert report['issues'] == ['missing'] and report['recommended_speed'] is None
    assert 'Incomplete measurements' in (tmp_path / 'report.html').read_text()
