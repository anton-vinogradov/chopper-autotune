import pytest

import klipper_front
from chopper_autotune import check_results, collect, resonance_map as map_mod
from chopper_autotune.cli import build_parser
from chopper_autotune.dataset import Dataset, load_json, save_json, scan_id
from chopper_autotune.find_speed import find_valleys
from chopper_autotune.resonance_map import quieter_alternatives, render_map
from test_klipper_front import SOURCES, TUNED, assert_clean, printer_cfg, require, run_tool


def test_find_valleys_are_mirrored_peaks():
    # a dip at index 3 (200) between two humps
    mags = [500, 800, 900, 200, 850, 880, 520]
    valleys = find_valleys(mags)
    assert 3 in valleys
    # an endpoint minimum is not a valley (we don't recommend the slowest speed)
    assert 0 not in valleys and len(mags) - 1 not in valleys


def test_quieter_alternatives_flags_a_bump():
    # 200 mm/s sits on a bump (1646); 180 (1266) and 240 (1190) are quieter
    curve = [(180, 1266), (190, 1332), (200, 1646), (210, 1626), (240, 1190)]
    at, below, above = quieter_alternatives(curve, 200)
    assert at == (200, 1646)
    assert below == (180, 1266)          # quietest within the window below
    assert above == (240, 1190)          # quietest within the window above


def test_quieter_alternatives_none_when_already_quiet():
    curve = [(160, 1300), (170, 1287), (180, 1266), (190, 1332), (200, 1646)]
    at, below, above = quieter_alternatives(curve, 180)
    assert at == (180, 1266)
    assert below is None and above is None   # nothing nearby is meaningfully quieter


def test_render_map_flags_peaks_and_valleys():
    curve = [(20, 100), (30, 100), (40, 400), (50, 100), (60, 90)]
    lines = render_map(curve, peaks=[2], valleys=[3])
    row = lambda s: [l for l in lines if l.strip().startswith(s)][0]
    assert 'VFA risk' in row('40') and 'avoid cruising' in row('40')
    assert 'quiet dip' in row('50')
    assert 'VFA' not in row('50') and 'quiet dip' not in row('40')


def test_map_macro_args_translate():
    from chopper_autotune.cli import _gcode_args, boolean_flags
    parser = build_parser()
    args = parser.parse_args(_gcode_args(
        ['map', 'MOTOR=B', 'MAX_SPEED=300', 'STEP=5', 'PRINT_SPEED=200', 'DRY_RUN=1'],
        boolean_flags(parser)))
    assert (args.axis == 'y' and args.max_speed == 300 and args.step == 5
            and args.print_speed == 200 and args.dry_run)


def test_map_state_round_trips():
    map_mod.save_state('A', [140, 210], [170], '200 measured, quieter 160/240')
    map_mod.save_state('B', [95], [], None)          # a second motor merges, not replaces
    state = load_json(map_mod.STATE)
    assert state['A'] == {'complete': True, 'method': 'unsmoothed_median', 'peaks': [140, 210],
                          'dips': [170], 'advice': '200 measured, quieter 160/240'}
    assert state['B'] == {'complete': True, 'method': 'unsmoothed_median', 'peaks': [95],
                          'dips': [], 'advice': None}


@pytest.mark.parametrize('defect', ['failed', 'missing', 'overflow', 'duplicate', 'wrong_direction',
                                    'late_failure', 'zero', 'fractional_speed'])
def test_an_incomplete_map_has_a_diagnostic_plot_but_no_verdict(
        stub_printer, monkeypatch, capsys, defect):
    map_mod.save_state('A', [110], [], '110→90')
    map_mod.save_state('B', [95], [], None)
    previous = load_json(map_mod.STATE)
    append = Dataset.append

    def lose_one_return(ds, record):
        if record['id'] == 'v060_i0_rev':
            if defect == 'missing':
                return
            if defect == 'failed':
                record.update(status='failed', error='drv_err=1')
            if defect == 'overflow':
                record['score']['overflows'] = 1
            if defect == 'duplicate':
                append(ds, record)
            if defect == 'late_failure':
                append(ds, record)
                return append(ds, dict(record, status='failed'))
            if defect == 'wrong_direction':
                record['direction'] = 1
            if defect == 'zero':
                record['score']['median_magnitude'] = 0
            if defect == 'fractional_speed':
                record['speed'] = 60.5
        append(ds, record)

    monkeypatch.setattr(Dataset, 'append', lose_one_return)
    args = build_parser().parse_args(['map', '--yes', '--max-speed', '100', '--print-speed', '60'])
    assert map_mod.resonance_map(stub_printer.kl(), args) == 2
    out = capsys.readouterr().out
    if defect == 'failed':
        assert '1 of 18 scan moves failed' in out and 'drv_err=1' in out
    if defect == 'overflow':
        assert 'Start a new dataset without DATASET=' in out
    if defect in ('failed', 'missing'):
        assert 'Start a new dataset' not in out
    assert 'Report for incomplete map:' in out and 'VFA' not in out and 'Your print speed' not in out
    assert 'M117 A map failed' in stub_printer.log
    assert [s for s in stub_printer.log if s.startswith('M118 ')] == [
        'M118 Motor A: incomplete resonance map. Check the log and repeat the map.']
    report = (stub_printer.roots[0] / 'report.html').read_text()
    assert 'median magnitude' in report and 'incomplete resonance map' in report
    assert 'resonance peaks' not in report
    replay = check_results.summarize(stub_printer.roots[0])
    assert replay['replay'] == 'incomplete' and replay['peaks'] == []
    assert load_json(map_mod.STATE) == {'B': previous['B']}


@pytest.mark.parametrize('source', SOURCES)
def test_a_successful_retry_can_complete_a_map(source, tmp_path, monkeypatch):
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    original = collect.capture_stream

    def lose_both_attempts(hw, script, duration, *rest):
        samples = original(hw, script, duration, *rest)
        if 'DISTANCE=-' in script and 'VELOCITY=60.0 ' in script:
            raise TimeoutError('no samples on the return stroke')
        return samples

    args = ['map', '--yes', '--dataset', str(tmp_path), '--print-speed', '60']
    config = printer_cfg().replace(*TUNED)
    front = klipper_front.Front(source, config)
    with monkeypatch.context() as first:
        first.setattr(collect, 'capture_stream', lose_both_attempts)
        assert run_tool(front, map_mod.resonance_map, args) == 2
    assert_clean(front)
    assert not load_json(map_mod.STATE)
    before = check_results.summarize(tmp_path)
    assert before['quality']['missing'] == 1 and not before['peaks']

    front = klipper_front.Front(source, config)
    assert run_tool(front, map_mod.resonance_map, args) == 0
    assert_clean(front)
    assert [move['speed'] for move in front.moves] == [60]
    assert 'resonance peaks' in (tmp_path / 'report.html').read_text()
    state = load_json(map_mod.STATE)['A']
    assert state['complete'] and state['peaks'] == [60] and state['advice']
    replay = check_results.summarize(tmp_path)
    assert replay['quality']['failed'] == 1 and replay['quality']['all_failures_retried']
    assert replay['replay'] == 'complete' and replay['peaks'] == [60]


@pytest.mark.parametrize('changed', [dict(mode='find-speed'), dict(axis='y'), dict(iterations=2),
                                     dict(speeds=[60, 70]), dict(registers={'toff': 3})])
def test_a_map_cannot_reuse_another_scans_moves(stub_printer, tmp_path, changed):
    ds = Dataset.create(tmp_path, {'mode': 'resonance-map', **changed})
    ds.append(dict(kind='speed', id='v060_i0_rev', speed=60, status='ok',
                   score={'median_magnitude': 5000}))
    args = build_parser().parse_args(['map', '--yes', '--dataset', str(tmp_path), '--max-speed', '100'])
    with pytest.raises(SystemExit, match='start a new dataset'):
        map_mod.resonance_map(stub_printer.kl(), args)
    assert not stub_printer.log


def test_a_stock_scan_cannot_fill_a_missing_map_move(stub_printer, tmp_path):
    from chopper_autotune.find_speed import scan

    ds = Dataset.create(tmp_path, {'mode': 'resonance-map', 'axis': 'x', 'iterations': 1,
                                   'speeds': [50, 60, 70]})
    for speed in (50, 60, 70):
        for direction in (1, -1):
            ds.append(dict(kind='speed', id=scan_id(speed, 0, direction), speed=speed,
                           direction=direction, iteration=0, score={'median_magnitude': 100},
                           status='failed' if (speed, direction) == (60, -1) else 'ok'))
    args = build_parser().parse_args(['find-speed', '--yes', '--dataset', str(tmp_path),
                                      '--min-speed', '50', '--max-speed', '70', '--step', '10',
                                      '--iterations', '1'])
    with pytest.raises(SystemExit, match='start a new dataset'):
        scan(stub_printer.kl(), args)
    assert not stub_printer.log and 'v060_i0_rev' not in ds.done_ids()


@pytest.mark.parametrize('command', ['map', 'find-speed'])
def test_a_scan_cannot_adopt_measurements_with_no_manifest(command, stub_printer, tmp_path):
    from chopper_autotune.find_speed import scan

    ds = Dataset(tmp_path)
    ds.append(dict(kind='speed', id='v060_i0_rev', speed=60, status='ok',
                   score={'median_magnitude': 5000}))
    args = build_parser().parse_args([command, '--yes', '--dataset', str(tmp_path)])
    run = map_mod.resonance_map if command == 'map' else scan
    with pytest.raises(SystemExit, match='manifest.json'):
        run(stub_printer.kl(), args)
    assert not stub_printer.log and not ds.manifest_path.exists()


@pytest.mark.parametrize('source', SOURCES)
def test_a_map_cannot_resume_after_registers_changed_live(source, tmp_path, monkeypatch):
    require(source)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    config = printer_cfg().replace(*TUNED)
    args = ['map', '--yes', '--dataset', str(tmp_path), '--min-speed', '50', '--max-speed', '70']
    first = klipper_front.Front(source, config)
    append = Dataset.append

    def omit_return(ds, move):
        if move['id'] != 'v060_i0_rev':
            append(ds, move)

    with monkeypatch.context() as patch:
        patch.setattr(Dataset, 'append', omit_return)
        assert run_tool(first, map_mod.resonance_map, args) == 2
    ds = Dataset.open(tmp_path)
    second = klipper_front.Front(source, config)
    second.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=toff VALUE=8')
    with pytest.raises(SystemExit, match='live registers'):
        run_tool(second, map_mod.resonance_map, args)
    assert not second.moves and 'v060_i0_rev' not in ds.done_ids()
    assert ds.manifest()['scan_registers']['toff'] == 4 and not load_json(map_mod.STATE)


def test_a_map_with_lost_samples_refuses_resume_before_motion(stub_printer, tmp_path):
    ds = Dataset.create(tmp_path, {'mode': 'resonance-map'})
    ds.append(dict(kind='speed', id='v060_i0_rev', speed=60, status='ok', direction=-1,
                   iteration=0, score={'median_magnitude': 100, 'overflows': 1}))
    args = build_parser().parse_args(['map', '--yes', '--dataset', str(tmp_path)])
    with pytest.raises(SystemExit, match='start a new dataset.*v060_i0_rev'):
        map_mod.resonance_map(stub_printer.kl(), args)
    assert not stub_printer.log


def test_a_map_without_a_live_reading_cannot_mix_in_new_moves(stub_printer):
    args = build_parser().parse_args(['map', '--yes', '--min-speed', '50', '--max-speed', '70'])
    assert map_mod.resonance_map(stub_printer.kl(), args) == 0
    args.dataset = stub_printer.roots[0]
    stub_printer.log.clear()
    with pytest.raises(SystemExit, match='did not record the live registers'):
        map_mod.resonance_map(stub_printer.kl(), args)
    assert not stub_printer.log


def test_stopping_a_map_clears_the_previous_result(stub_printer, monkeypatch):
    map_mod.save_state('A', [110], [], '110→90')

    def stop(*args):
        raise KeyboardInterrupt

    monkeypatch.setattr(map_mod, 'run_sweep', stop)
    with pytest.raises(KeyboardInterrupt):
        map_mod.resonance_map(stub_printer.kl(), build_parser().parse_args(['map', '--yes']))
    assert not load_json(map_mod.STATE)


def test_a_map_refuses_to_leave_a_stale_result(stub_printer, monkeypatch):
    map_mod.save_state('A', [110], [], '110→90')
    monkeypatch.setattr(map_mod, 'save_json', lambda *args, **kwargs: None)
    with pytest.raises(SystemExit, match='map.json'):
        map_mod.resonance_map(stub_printer.kl(), build_parser().parse_args(['map', '--yes']))
    assert not stub_printer.log


@pytest.mark.parametrize('previous', [
    {}, {'complete': True}, {'complete': True, 'method': 'unknown'},
    {'complete': False, 'method': map_mod.MAP_METHOD},
])
def test_the_envelope_uses_only_complete_maps_with_known_peaks(monkeypatch, capsys, previous):
    from types import SimpleNamespace

    from chopper_autotune import envelope
    from test_thermal import StatusKl, hardware

    save_json(map_mod.STATE, {'A': {'peaks': [110], 'dips': [90], 'advice': '110→90', **previous}})
    map_mod.save_state('B', [95], [80], '95 measured, quieter 80')
    monkeypatch.setattr(collect, 'PREFLIGHT_SEC', 0)
    monkeypatch.setattr(envelope, 'detect_hardware', lambda kl, axis, accel=False: hardware(kl))
    monkeypatch.setattr(envelope, 'Referee', lambda *a: SimpleNamespace(
        calibrate=lambda: None, slipped=lambda: 0.0))
    monkeypatch.setattr(envelope, 'enter_spreadcycle', lambda *a, **kw: None)
    monkeypatch.setattr(envelope, 'exit_spreadcycle', lambda *a: None)
    envelope.envelope(StatusKl(), build_parser().parse_args(['envelope', '--yes']))
    out = capsys.readouterr().out
    assert 'Map B: peaks 95, dips 80 mm/s' in out
    assert 'CHOPPER_MAP' in out and 'CHOPPER_FIND_SPEED' not in out
    assert 'Map A:' not in out
    assert '110→90' not in out


@pytest.mark.parametrize('requested, summary', [
    (60, '60 measured'), (64, '64 requested, 60 measured'),
    (19, '19 outside 20-100'), (101, '101 outside 20-100')])
def test_map_labels_the_sample_and_limits_advice_to_the_measured_motor(
        stub_printer, capsys, requested, summary):
    args = build_parser().parse_args(['map', '--yes', '--max-speed', '100', '--print-speed', str(requested)])
    assert map_mod.resonance_map(stub_printer.kl(), args) == 0
    text = capsys.readouterr().out
    advice = load_json(map_mod.STATE)['A']['advice']
    assert advice.startswith(summary) and summary in text
    assert 'Motor A only' in text
    if 'outside' in summary:
        assert 'quieter' not in advice and 'nearest' in text
    if requested == 64:
        assert 'M117 A req64 at60' in stub_printer.log
        assert '64 mm/s measures' not in text and '64 ok' not in text


def test_corexy_map_explains_the_direction_of_the_print_move(stub_printer, capsys):
    args = build_parser().parse_args(['map', '--yes', '--max-speed', '100', '--print-speed', '150'])
    assert map_mod.resonance_map(stub_printer.kl(), args) == 0
    text = capsys.readouterr().out
    assert 'both belts at 150 mm/s' in text and '212' in text and 'which diagonal' in text


def test_map_rejects_nonpositive_print_speed():
    with pytest.raises(SystemExit):
        build_parser().parse_args(['map', '--print-speed', '0'])


def test_map_and_replay_keep_peaks_on_the_high_readings_when_adjacent_speeds_alternate(
        stub_printer, monkeypatch, capsys):
    from chopper_autotune import find_speed

    def alternating(hw, ds, args, record, speed, *unused):
        magnitude = 1600 if speed // 10 % 2 else 1000
        record.update(status='ok', score={'median_magnitude': magnitude})
        ds.append(record)
        return record

    monkeypatch.setattr(find_speed, 'measure_move', alternating)
    args = build_parser().parse_args(['map', '--yes', '--max-speed', '100', '--print-speed', '50'])
    assert map_mod.resonance_map(stub_printer.kl(), args) == 0
    state = load_json(map_mod.STATE)['A']
    assert state['peaks'] == [30, 50, 70, 90]
    assert state['dips'] == [40, 60, 80]
    assert '60 mm/s (1000' in capsys.readouterr().out
    root = stub_printer.roots[0]
    replay = check_results.summarize(root)
    assert replay['peaks'] == state['peaks']
    assert [point['speed'] for point in replay['checkpoints']] == state['peaks']
    assert 'Peaks at 30, 50, 70, 90 mm/s' in (root / 'report.html').read_text()
