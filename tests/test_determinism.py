"""Determinism and canonical tie-breaking across search, ranking, datasets and config walks."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

import pytest

from test_macro_conflicts import built_panel, buttons_of, panel_module

from chopper_autotune import analyze, belts, extruder, host_setup, tmc
from chopper_autotune.cli import build_parser
from chopper_autotune.collect import (Hardware, Screen, collect, default_dataset_root,
                                      measurement_id, run_descent, validate_top)
from chopper_autotune.dataset import Dataset
from chopper_autotune.search import run_simulate, seed_start
from chopper_autotune.tmc import Range


def test_rank_breaks_equal_score_ties_by_canonical_register_order():
    driver = tmc.DRIVERS['2240']
    # Same (tbl, toff) and hstrt + hend = 7, plus distinct tpfd values -> bit-identical scores.
    combos = [
        tmc.Chopper(2, 3, 4, 3, tpfd=6),
        tmc.Chopper(2, 3, 2, 5, tpfd=4),
        tmc.Chopper(2, 3, 2, 5, tpfd=2),
        tmc.Chopper(2, 3, 3, 4, tpfd=0),
    ]
    forward = [{'chopper': c, 'magnitude': 500.0, 'spread': 0.0, 'n': 2, 'clicks': 0}
               for c in combos]
    backward = [{'chopper': c, 'magnitude': 500.0, 'spread': 0.0, 'n': 2, 'clicks': 0}
                for c in reversed(combos)]

    ranked_fwd = [entry['chopper'] for entry in analyze.rank(forward, driver, tmc.Hearing())]
    ranked_rev = [entry['chopper'] for entry in analyze.rank(backward, driver, tmc.Hearing())]
    assert ranked_fwd == ranked_rev == sorted(combos, key=lambda c: c.sort_key())


def test_compare_top_overlap_is_independent_of_hash_seed_and_excludes_skipped_audible(tmp_path):
    for name, order in (('a', range(8)), ('b', reversed(range(8)))):
        ds = Dataset.create(tmp_path / name, {'driver': '2209', 'stepper': 'stepper_x'})
        # Audible combo (toff=8 -> 19.7 kHz) with tiny magnitude that --skip-audible must exclude.
        loud_audible = tmc.Chopper(2, 8, 2, 2)
        ds.append({'id': measurement_id(loud_audible, 60, 0, 1), 'kind': 'move', 'status': 'ok',
                   'direction': 1, 'speed': 60, 'iteration': 0, **loud_audible.fields(),
                   'score': {'median_magnitude': 10.0, 'clicks': 0}})
        ds.append({'id': measurement_id(loud_audible, 60, 0, -1), 'kind': 'move', 'status': 'ok',
                   'direction': -1, 'speed': 60, 'iteration': 0, **loud_audible.fields(),
                   'score': {'median_magnitude': 10.0, 'clicks': 0}})
        for hstrt in order:
            hend = 7 - hstrt
            combo = tmc.Chopper(1, 3, hstrt, hend)
            for d in (1, -1):
                ds.append({'id': measurement_id(combo, 60, 0, d), 'kind': 'move', 'status': 'ok',
                           'direction': d, 'speed': 60, 'iteration': 0, **combo.fields(),
                           'score': {'median_magnitude': 500.0, 'clicks': 0}})

    code = (
        "import argparse; from chopper_autotune.analyze import run_compare; "
        f"run_compare(argparse.Namespace(dataset_a={str(tmp_path / 'a')!r}, "
        f"dataset_b={str(tmp_path / 'b')!r}, top=3, audible_khz=30.0, "
        "audible_weight=0.25, skip_audible=True))"
    )
    outputs = []
    for seed in ('1', '4294967295'):
        proc = subprocess.run([sys.executable, '-c', code],
                              env=dict(os.environ, PYTHONHASHSEED=seed),
                              capture_output=True, text=True, check=True)
        outputs.append(proc.stdout)
    assert outputs[0] == outputs[1]
    assert 'Common combos: 8' in outputs[0]
    assert 'Top-3 overlap: 3/3' in outputs[0]


def test_seed_start_breaks_equal_score_ties_by_register_order(tmp_path):
    driver = tmc.DRIVERS['2209']
    hearing = tmc.Hearing()
    c1 = tmc.Chopper(1, 4, 1, 5)
    c2 = tmc.Chopper(1, 4, 3, 3)

    seeds = []
    for tag, order in (('fwd', (c2, c1)), ('rev', (c1, c2))):
        ds = Dataset.create(tmp_path / tag, {'driver': '2209'})
        for combo in order:
            for d in (1, -1):
                ds.append({'id': measurement_id(combo, 60, 0, d), 'kind': 'move', 'status': 'ok',
                           'direction': d, 'speed': 60, 'iteration': 0, **combo.fields(),
                           'score': {'median_magnitude': 600.0, 'clicks': 0}})
        seeds.append(seed_start(ds, driver, hearing))
    assert seeds[0] == seeds[1] == c1


def test_extruder_select_winner_breaks_equal_score_ties_by_register_order():
    driver = tmc.DRIVERS['2209']
    hearing = tmc.Hearing()
    c1 = tmc.Chopper(1, 4, 1, 5)
    c2 = tmc.Chopper(1, 4, 3, 3)
    current = tmc.stock_chopper(driver, False)
    base_trials = [
        {'fields': current.fields(), 'candidate': False, 'magnitudes': [900.0] * 4, 'clicks': [0] * 4},
        {'fields': c2.fields(), 'candidate': True, 'magnitudes': [600.0] * 4, 'clicks': [0] * 4},
        {'fields': c1.fields(), 'candidate': True, 'magnitudes': [600.0] * 4, 'clicks': [0] * 4},
    ]
    w_fwd = extruder.select_winner(base_trials, current, driver, hearing)
    w_rev = extruder.select_winner([base_trials[0], base_trials[2], base_trials[1]],
                                   current, driver, hearing)
    assert w_fwd == w_rev == c1


def test_simulate_handles_null_baseline_tpfd_on_swept_grid_and_breaks_ties(tmp_path, capsys):
    space = tmc.Space(Range(2, 2), Range(3, 3), Range(5, 5), Range(2, 2), Range(3, 5))
    ds = Dataset.create(tmp_path / 'grid2240', {
        'driver': '2240', 'stepper': 'stepper_x', 'speeds': [60], 'iterations': 1,
        'baseline_registers': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 2, 'tpfd': None},
        **space.manifest_fields(),
    })
    for tpfd in (5, 4, 3):
        combo = tmc.Chopper(2, 3, 5, 2, tpfd=tpfd)
        for d in (1, -1):
            ds.append({'id': measurement_id(combo, 60, 0, d), 'kind': 'move', 'status': 'ok',
                       'direction': d, 'speed': 60, 'iteration': 0, **combo.fields(),
                       'score': {'median_magnitude': 500.0, 'clicks': 0}})

    assert run_simulate(argparse.Namespace(dataset=str(ds.root))) == 0
    out = capsys.readouterr().out
    assert 'Grid coverage: 3/3 combinations (100.0%)' in out
    assert 'Descent evaluated 3/3 combinations' in out
    assert 'Global best:  tbl2_toff3_hstrt5_hend2_tpfd3' in out


def test_resumed_descent_and_validate_top_ignore_post_search_and_partial_final_moves(
        stub_printer, monkeypatch):
    import chopper_autotune.collect as collect_mod

    # Candidate toff=3 looks quiet on iteration 0 (100) so descent visits its neighbours,
    # then regresses on validation iterations 1..2 (900). Resuming after partial validation
    # must still take the exact same descent path and keep the validation budget intact.
    def score_of(combo, iteration):
        if combo.toff == 3:
            return 100.0 if iteration == 0 else 900.0
        if combo.toff == 4:
            return 120.0 + combo.hend * 5
        return 300.0 + combo.toff * 10 + combo.hend * 5

    stub_printer.magnitude = score_of
    argv = ['collect', '--speed', '58', '--search', 'descent', '--tbl', '2', '--toff', '2:5',
            '--hstrt', '4', '--hend', '0:3', '--validate', '2', '--yes']

    code_clean, root_clean = collect(stub_printer.kl(), build_parser().parse_args(argv))
    assert code_clean == 0
    clean_winner = Dataset.open(root_clean).manifest()['winner']
    clean_moves = [
        (r['tbl'], r['toff'], r['hstrt'], r['hend'], r['iteration'], r['direction'])
        for r in Dataset.open(root_clean).records() if r.get('kind') == 'move'
    ]

    # Second run: crash halfway through validate_top (after 6 validation strokes), then resume.
    stub_printer.measured.clear()
    real_run_measurement = collect_mod.run_measurement
    val_strokes = []

    def crash_in_validation(hw, ds, args, combo, speed, iteration, direction, *rest):
        if iteration >= 1:
            val_strokes.append((combo, iteration, direction))
            if len(val_strokes) == 5:
                raise collect_mod.RunStopped('simulated interrupt in validate_top')
        return real_run_measurement(hw, ds, args, combo, speed, iteration, direction, *rest)

    monkeypatch.setattr(collect_mod, 'run_measurement', crash_in_validation)
    partial_root = Path(root_clean).parent / 'interrupted'
    with pytest.raises(collect_mod.RunStopped):
        collect(stub_printer.kl(), build_parser().parse_args(argv + ['--dataset', str(partial_root)]))

    monkeypatch.setattr(collect_mod, 'run_measurement', real_run_measurement)
    code_resumed, _ = collect(stub_printer.kl(),
                              build_parser().parse_args(argv + ['--dataset', str(partial_root)]))
    assert code_resumed == 0
    resumed_ds = Dataset.open(partial_root)
    resumed_moves = [
        (r['tbl'], r['toff'], r['hstrt'], r['hend'], r['iteration'], r['direction'])
        for r in resumed_ds.records() if r.get('kind') == 'move'
    ]
    assert resumed_ds.manifest()['winner'] == clean_winner
    assert set(resumed_moves) == set(clean_moves)
    assert len(resumed_moves) == len(clean_moves)


def test_dataset_discovery_agrees_on_equal_mtime_and_deduplicates_bases(tmp_path):
    base = tmp_path / 'datasets'
    for name in ('run_alpha', 'run_beta'):
        ds = Dataset.create(base / name, {'driver': '2209', 'axis': 'x', 'search': 'descent'})
        ds.append({'id': 'm1', 'kind': 'move', 'status': 'ok', 'tbl': 2, 'toff': 3,
                   'hstrt': 5, 'hend': 0, 'score': {'median_magnitude': 100.0}})
        os.utime(base / name / 'measurements.jsonl', (1700000000, 1700000000))
        os.utime(base / name / 'manifest.json', (1700000000, 1700000000))

    bases = (base, base / '.')
    dirs = analyze.dataset_dirs(bases)
    assert [p.name for p in dirs] == ['run_alpha', 'run_beta']
    assert analyze.newest_dataset(bases).name == 'run_beta'
    assert Path(analyze.latest_dataset(bases, axis='x')).name == 'run_beta'


def test_default_dataset_root_appends_counter_on_same_second_collision(tmp_path, monkeypatch):
    monkeypatch.setattr('chopper_autotune.collect.RESULTS_HOME', tmp_path)
    first = default_dataset_root('20261222_230000_x')
    Dataset.create(first, {'driver': '2209'})
    second = default_dataset_root('20261222_230000_x')
    assert second != first and second.name == '20261222_230000_x_2'


def test_belt_tone_families_are_independent_of_pluck_order_and_count_one_vote_per_try():
    t_low = (300.0, 50.0, 0.9, 0.1)
    t_high = (309.0, 50.0, 0.9, 0.1)
    fwd = belts.tone_families([[t_low], [t_high]])
    rev = belts.tone_families([[t_high], [t_low]])
    assert len(fwd) == len(rev) == 1
    assert fwd[0]['freq'] == pytest.approx(rev[0]['freq'])

    # Pluck 0 has one X peak; pluck 1 has two close Y comb teeth (<3% apart).
    # One pluck must not outvote another 2-to-1.
    fams = belts.tone_families([
        [(250.0, 40.0, 0.9, 0.1)],
        [(250.0, 40.0, 0.1, 0.9), (256.0, 35.0, 0.1, 0.9)],
    ])
    assert len(fams) == 1 and fams[0]['cls'] == '?'


def test_tmc_validate_rejects_booleans_and_unsupported_tpfd():
    assert tmc.validate(tmc.Chopper(True, 3, 4, 2)) is not None
    assert tmc.validate(tmc.Chopper(2, 3, 4, 2, tpfd=True), tmc.DRIVERS['2240']) is not None
    assert tmc.validate(tmc.Chopper(2, 3, 4, 2, tpfd=4), tmc.DRIVERS['2209']) is not None
    assert tmc.validate(tmc.Chopper(2, 3, 4, 2, tpfd=4), tmc.DRIVERS['2240']) is None


def test_host_setup_config_files_deduplicates_dotdot_cycles_in_sorted_order(tmp_path):
    cfg = tmp_path / 'config'
    sub = cfg / 'sub'
    sub.mkdir(parents=True)
    (cfg / 'printer.cfg').write_text('[include sub/a.cfg]\n[printer]\n')
    (sub / 'a.cfg').write_text('[include ../printer.cfg]\n')
    target = cfg / host_setup.MACROS

    visited = [path.name for path, _ in host_setup.config_files(cfg, target)]
    assert visited == ['printer.cfg', 'a.cfg']


def test_check_host_sorts_mcus_before_capping_at_sixteen(monkeypatch):
    from chopper_autotune import check_host

    names = [f'mcu node_{i:02d}' for i in range(19, -1, -1)]
    settings = {'printer': {'kinematics': 'corexy'}, **{n: {} for n in names}}
    queries = []

    def fake_get(path):
        queries.append(path)
        if 'configfile' in path:
            return {'status': {'configfile': {'settings': settings, 'config': {}}}}
        if 'mcu_version' in path:
            return {'status': {n: {'mcu_version': f'v0.13.0-0-g{i:07x}'}
                               for i, n in enumerate(['mcu', *sorted(names)[:16]])}}
        return {'server_version': 'v0.9.3-0-g1234567', 'software_version': 'v0.13.0-0-g1234567'}

    monkeypatch.setattr(check_host, '_get', fake_get)
    snap = check_host.snapshot()
    assert len(snap['mcu_versions']) == 17
    mcu_query = queries[-1]
    positions = [mcu_query.index(f'node_{i:02d}') for i in range(16)]
    assert positions == sorted(positions)
    assert 'node_16' not in mcu_query


def test_panel_results_keep_canonical_motor_order_regardless_of_json_key_order(
        panel_module, built_panel, tmp_path, monkeypatch):
    import json

    for name, entries in {
        'CURRENT_STATE': {'B': {'threshold': 0.45, 'recommended': 0.9},
                          'A': {'threshold': 0.40, 'recommended': 0.8}},
        'MAP_STATE': {'B': {'complete': True, 'method': 'unsmoothed_median', 'peaks': [80], 'dips': [55]},
                      'A': {'complete': True, 'method': 'unsmoothed_median', 'peaks': [70], 'dips': [50]}},
        'ENVELOPE_STATE': {'B': {'speed': '300+', 'accel': '7.5k'},
                           'A': {'speed': '280+', 'accel': '7.0k'}},
    }.items():
        path = tmp_path / name
        path.write_text(json.dumps(entries))
        monkeypatch.setattr(panel_module, name, path)

    review_path = tmp_path / 'review.json'
    review = {
        'id': '0123456789abcdef', 'motors': 'AB', 'lines': ['Tune summary'],
        'verify_lower': {'B': [50, 98], 'A': [26, 60]},
    }
    review_path.write_text(json.dumps(review))
    monkeypatch.setattr(panel_module, 'REVIEW', review_path)
    monkeypatch.setattr(panel_module, 'STATE', tmp_path / 'state.json')
    monkeypatch.setattr(panel_module, 'BELTS_STATE', tmp_path / 'belts.json')

    panel = built_panel('[tmc2209 stepper_x]\nrun_current: 0.8\n'
                        '[tmc2209 stepper_y]\nrun_current: 0.8\n')
    text = panel.results_text()
    assert text.index('A 0.4A') < text.index('B 0.45A')
    assert text.index('A 280+ mm/s') < text.index('B 300+ mm/s')
    assert text.index('map A:') < text.index('map B:')

    buttons_of(panel)['Results'].tap()
    assert panel.status.markup.index('Verify A.') < panel.status.markup.index('Verify B.')

