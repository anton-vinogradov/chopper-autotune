import pytest

from chopper_autotune import tmc
from chopper_autotune.cli import build_parser
from chopper_autotune.collect import (Hardware, Screen, VALIDATE_EXTRA_ITERATIONS,
                                      measurement_id, report_winner, validate_top)
from chopper_autotune.dataset import Dataset, validation_incomplete

import chopper_autotune.collect as collect_module


class FakeKl:
    def __init__(self):
        self.scripts = []

    def gcode(self, script):
        self.scripts.append(script)

    def settings(self):
        return {}              # no X/Y driver sections: the thermal guard stays idle


def make_hw(kl, driver='2209'):
    return Hardware(kl=kl, stepper='stepper_x', driver=tmc.DRIVERS[driver],
                    accel_chip='adxl345', kinematics='corexy', axis_span=260,
                    center=(130, 130), max_accel=10000, baseline={})


def make_args(validate=2):
    # the datasets below hold TBL 0 and TOFF up to 15: the run's ranges take them in
    args = build_parser().parse_args(['collect', '--speed', '58', '--tbl', '0:3', '--toff', '1:15',
                                      '--validate', str(validate)])
    args.trim, args.source = 0.1, 'stream'
    return args


def seed_dataset(tmp_path):
    ds = Dataset.create(tmp_path / 'ds', {})
    for toff, magnitude in ((5, 900.0), (6, 1000.0), (7, 1100.0), (8, 1200.0)):
        combo = tmc.Chopper(0, toff, 4, 4)
        for direction in ('fwd', 'rev'):
            ds.append({'id': '%s_v58_i0_%s' % (combo.label(), direction), 'kind': 'move',
                       'status': 'ok', **combo.fields(),
                       'score': {'median_magnitude': magnitude}})
    return ds


def validate_and_report(hw, ds, args, speeds, travel, accel, done, motion, screen):
    ok, failed, winner, rounds = validate_top(hw, ds, args, speeds, travel, accel, done, motion)
    if winner is not None:
        report_winner(hw, ds, args, screen, max(10, args.validate), winner, rounds)
    return ok, failed


def test_validate_top_remeasures_finalists(tmp_path, monkeypatch, capsys):
    ds = seed_dataset(tmp_path)
    kl = FakeKl()
    calls = []

    def fake_measurement(hw, ds_, args, combo, speed, iteration, direction, travel, accel,
                         before_move):
        calls.append((combo.toff, iteration, direction))
        loud = 1000.0 if combo == tmc.DRIVERS['2209'].default else 0.0
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  'status': 'ok', **combo.fields(),
                  'score': {'median_magnitude': 800.0 + combo.toff + loud}}
        ds_.append(record)
        return record

    monkeypatch.setattr(collect_module, 'run_measurement', fake_measurement)
    ok, failed = validate_and_report(make_hw(kl), ds, make_args(validate=2), [58], 70.0, 1000,
                                     set(), lambda: None, Screen(kl, display=True))

    # 2 finalists (toff 5 and 6) x 2 extra iterations x 2 directions; they stay on
    # top after validation, so the round loop converges without touching anyone else;
    # then the winner and Klipper defaults (toff 3) in turns, 4 rounds x 2 directions
    rechecks = [c for c in calls if c[1] in (1, 2)]
    assert ok == 8 + 16 and failed == 0
    assert {c[0] for c in rechecks} == {5, 6} and len(rechecks) == 8
    assert sorted(c[:2] for c in calls if c[1] > 2) == sorted(
        (toff, i) for toff in (5, 3) for i in range(3, 7) for _ in (1, -1))
    out = capsys.readouterr().out
    assert 'Validating 2 candidate' in out
    assert 'Recommended for printer.cfg' in out
    # the recommendation is recorded so save/tune persist THIS combo later
    assert ds.manifest()['winner'] == {'tbl': 0, 'toff': 5, 'hstrt': 4, 'hend': 4}


def test_validate_top_skips_done_ids(tmp_path, monkeypatch):
    ds = seed_dataset(tmp_path)
    kl = FakeKl()
    calls = []

    def fake_measurement(hw, ds_, args, combo, speed, iteration, direction, travel, accel,
                         before_move):
        calls.append(combo.toff)
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  'status': 'ok', **combo.fields(), 'score': {'median_magnitude': 900.0}}
        ds_.append(record)
        return record

    monkeypatch.setattr(collect_module, 'run_measurement', fake_measurement)
    best = tmc.Chopper(0, 5, 4, 4)
    stock = tmc.stock_chopper(tmc.DRIVERS['2209'], False)
    done = {measurement_id(best, 58, i, d) for i in (1, 2) for d in (1, -1)} \
        | {measurement_id(c, 58, i, d) for c in (best, stock) for i in range(3, 7) for d in (1, -1)}
    ok, _ = validate_and_report(make_hw(kl), ds, make_args(validate=1), [58], 70.0, 1000,
                                done, lambda: None, Screen(kl, display=True))
    assert ok == 0 and calls == []


def test_validate_extra_iterations_constant():
    assert VALIDATE_EXTRA_ITERATIONS == 2


def test_a_negative_shortlist_cannot_bypass_validation(stub_printer):
    with pytest.raises(SystemExit, match='VALIDATE must be 0 or more'):
        collect_module.collect(stub_printer.kl(), make_args(validate=-1))
    assert not stub_printer.roots


def validation_fake(true_of):
    """Fake measurement: iteration 0 is the seeded value; validation iterations
    (>=1) return true_of[combo.toff], so lucky seeds regress on re-measurement."""
    def fake(hw, ds_, args, combo, speed, iteration, direction, travel, accel, before_move):
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  'status': 'ok', **combo.fields(),
                  'score': {'median_magnitude': float(true_of[combo.toff])}}
        ds_.append(record)
        return record
    return fake


def seed_grid(tmp_path, seed_of):
    ds = Dataset.create(tmp_path / 'ds', {})
    for toff, magnitude in seed_of.items():
        combo = tmc.Chopper(0, toff, 4, 4)
        for direction in ('fwd', 'rev'):
            ds.append({'id': '%s_v58_i0_%s' % (combo.label(), direction), 'kind': 'move',
                       'status': 'ok', **combo.fields(),
                       'score': {'median_magnitude': float(magnitude)}})
    return ds


def test_validate_recommends_consistent_combo_not_lucky_seed(tmp_path, monkeypatch, capsys):
    # toff4 is measured consistently; the others got lucky-low n=2 seeds and regress
    # hard on validation. The recommendation must be toff4, not a lucky seed.
    seed = {2: 1000, 3: 1010, 4: 1020, 5: 1030, 6: 1040, 7: 1050}
    true = {2: 1600, 3: 1600, 4: 1022, 5: 1600, 6: 1045, 7: 1600}
    ds = seed_grid(tmp_path, seed)
    kl = FakeKl()
    monkeypatch.setattr(collect_module, 'run_measurement', validation_fake(true))

    validate_and_report(make_hw(kl), ds, make_args(validate=2), [58], 70.0, 1000,
                        set(), lambda d, t: None, Screen(kl, display=True))
    snippet = capsys.readouterr().out.split('Recommended for printer.cfg:')[1]
    assert 'driver_TOFF: 4' in snippet


def test_validate_recommends_only_from_validated_set(tmp_path, monkeypatch):
    # every validation returns worse than every seed, so after the round budget the
    # whole-grid rank-1 is an unvalidated lucky seed; the recommendation must still
    # be a combo we actually re-measured (n > 2), never that untouched lucky seed.
    seed = {t: 1000 + t for t in range(2, 16)}
    true = {t: 3000 for t in range(2, 16)}
    ds = seed_grid(tmp_path, seed)
    kl = FakeKl()
    monkeypatch.setattr(collect_module, 'run_measurement', validation_fake(true))

    validate_and_report(make_hw(kl), ds, make_args(validate=2), [58], 70.0, 1000,
                        set(), lambda d, t: None, Screen(kl, display=True))

    from chopper_autotune.analyze import aggregate, rank
    ranked = rank(aggregate(ds, False, 0.1), tmc.DRIVERS['2209'], tmc.Hearing())
    stock = tmc.stock_chopper(tmc.DRIVERS['2209'], False)        # measured back to back
    validated = {a['chopper'] for a in ranked if a['n'] > 2 and a['chopper'] != stock}
    # the untouched lucky seeds still top the whole-grid ranking
    assert ranked[0]['chopper'] not in validated
    # 4 rounds x 2 per round = 8 combos validated, none left at magnitude 3000-free luck
    assert len(validated) == 8


@pytest.mark.parametrize('include_stock, position, moves', [(True, 14, 14), (False, 11, 6)])
def test_tune_explains_a_choice_below_the_top_ten(tmp_path, monkeypatch, capsys,
                                                 include_stock, position, moves):
    # As in #180 the four batches of repeats leave the first row with only two moves.
    ds = seed_grid(tmp_path, {t: 1000 + t for t in range(2, 16)})
    hw = make_hw(FakeKl())
    args = make_args(validate=1)
    if not include_stock:
        args.tbl = tmc.Range(0, 0)
    measure = drifting(lambda c: 4000 if c == hw.driver.default else 3000, drift=0)
    monkeypatch.setattr(collect_module, 'run_measurement', measure)
    validate_and_report(hw, ds, args, [58], 70.0, 1000, set(), None, Screen(hw.kl, display=False))
    out = capsys.readouterr().out
    assert 'Selected rank %d (n=%d). Rank 1 has n=2.' % (position, moves) in out
    if include_stock:
        assert 'The best rechecked candidate enters the final comparison' in out
        assert 'extra moves can change the ranking' in out
    else:
        assert 'final comparison' not in out
        assert 'best of the rechecked candidates' in out


def test_descent_rechecks_until_its_recommendation_tops_the_table(tmp_path, monkeypatch, capsys):
    # #164: the first three combos the descent meets read low once and regress on the
    # re-check, as tbl0_toff3_hstrt3_hend15_tpfd15 did; checked once, one of them was
    # recommended from below the ten rows the table shows
    order = []

    def lucky_first(hw, ds_, args, combo, speed, iteration, direction, travel, accel,
                    before_move):
        if combo not in order:
            order.append(combo)
        index = order.index(combo)
        value = (900.0 if iteration == 0 else 1300.0) if index < 3 else 1000.0 + index
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  'status': 'ok', **combo.fields(), 'score': {'median_magnitude': value}}
        ds_.append(record)
        return record

    monkeypatch.setattr(collect_module, 'run_measurement', lucky_first)
    ds = Dataset.create(tmp_path / 'ds', {})
    kl = FakeKl()
    args = build_parser().parse_args(['collect', '--speed', '58', '--tbl', '1:2', '--toff', '2:5',
                                      '--hstrt', '0:3', '--hend', '0:6'])
    args.trim, args.source = 0.1, 'stream'
    hw, screen = make_hw(kl), Screen(kl, display=True)
    collect_module.run_descent(hw, ds, args, tmc.Space.of(args), [58], 70.0, 1000,
                               set(), None, screen)
    validate_and_report(hw, ds, args, [58], 70.0, 1000, set(), None, screen)

    from chopper_autotune.analyze import aggregate, rank
    ranked = rank(aggregate(ds, False, 0.1), tmc.DRIVERS['2209'], tmc.Hearing())
    winner = tmc.Chopper(**ds.manifest()['winner'])
    assert winner == ranked[0]['chopper'] and ranked[0]['n'] >= 6
    assert winner not in order[:3]
    table = capsys.readouterr().out.split('rank  tbl')[-1].split('Recommended for printer.cfg')[0]
    assert 'Selected rank' not in table
    assert table.split('\n')[1].split()[1:5] == [str(winner.tbl), str(winner.toff),
                                                 str(winner.hstrt), str(winner.hend)]


def test_the_table_adds_the_recommended_row_at_its_own_rank(capsys):
    from chopper_autotune.analyze import print_table, rank
    ranked = rank([{'chopper': tmc.Chopper(0, toff, 4, 4), 'magnitude': 1000.0 + toff,
                    'spread': 10.0, 'n': 2} for toff in range(2, 16)], tmc.DRIVERS['2209'],
                  tmc.Hearing())
    print_table(ranked, 10, ranked[12])
    rows = capsys.readouterr().out.strip().split('\n')[1:]
    assert [row.split()[0] for row in rows] == [str(n) for n in range(1, 11)] + ['13']
    assert rows[-1].split()[2] == str(ranked[12]['chopper'].toff)
    print_table(ranked, 10, ranked[3])
    assert len(capsys.readouterr().out.strip().split('\n')) == 11


def drifting(true_of, drift, clicks_of=lambda combo: 0):
    """Fake measurement: each combo's true magnitude, louder by `drift` per move made so
    far, as a printer heating over a run, and its clicks per move."""
    moves = []

    def fake(hw, ds_, args, combo, speed, iteration, direction, travel, accel, before_move):
        moves.append(combo)
        value = true_of(combo) * (1 + drift * len(moves))
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  'status': 'ok', **combo.fields(), 'speed': speed, 'direction': direction,
                  'iteration': iteration,
                  'score': {'median_magnitude': value, 'clicks': clicks_of(combo)}}
        ds_.append(record)
        return record
    return fake


def back_to_back_run(tmp_path, monkeypatch, true_of, drift, baseline=None, driver='2209',
                     args=None, clicks_of=lambda combo: 0):
    seed = {toff: 1000 + 10 * toff for toff in range(2, 8)}
    seed[2] = 700                                     # the pick's lucky first draw
    ds = seed_grid(tmp_path, seed)
    kl = FakeKl()
    hw = make_hw(kl, driver)
    hw.baseline = baseline or {}
    finals = []
    screen = Screen(kl, display=True)               # its texts must fit the LCD (conftest)
    shown = screen.final
    screen.final = lambda text, short=None: (finals.append(text), shown(text, short))
    monkeypatch.setattr(collect_module, 'run_measurement', drifting(true_of, drift, clicks_of))
    validate_and_report(hw, ds, args or make_args(validate=2), [58], 70.0, 1000, set(),
                        lambda d, t: None, screen)
    return ds.manifest(), finals[0]


def test_a_tie_under_drift_claims_no_gain_and_keeps_the_registers(tmp_path, monkeypatch, capsys):
    # #164: the winner's early lucky moves and defaults measured late, on a printer that
    # got twice as loud over the run, printed 1.5x where back to back it was 1.12x
    manifest, final = back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0, drift=0.01)
    out = capsys.readouterr().out
    assert manifest['improvement'] is None and 'less vibration' not in final
    # the motor's registers are Klipper defaults here: the run says to keep them
    assert manifest['kept'] and manifest['winner'] == tmc.DRIVERS['2209'].default.fields()
    assert 'Selected rank 5 (n=8). Rank 1 has n=6.' in out
    assert 'Keep your registers tbl2_toff3_hstrt5_hend0' in out and final.startswith('Chopper: keep')


def test_a_real_gain_is_claimed_at_its_size(tmp_path, monkeypatch, capsys):
    stock = tmc.DRIVERS['2209'].default
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1500.0 if combo == stock else 1000.0, drift=0.001)
    assert not manifest['kept'] and manifest['winner'] != stock.fields()
    assert abs(manifest['improvement'] - 1.5) < 0.03
    assert '33% less vibration' in final
    assert 'back to back: 1.50x less vibration, lower in each of 4 rounds' \
        in capsys.readouterr().out


def test_the_own_registers_stay_unless_the_winner_beats_them_every_round(tmp_path, monkeypatch,
                                                                        capsys):
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(1, 4, 2, 3)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1500.0 if combo == stock else 1000.0, drift=0.01,
        baseline=own.fields())
    out = capsys.readouterr().out
    assert manifest['kept'] and manifest['winner'] == own.fields()
    assert 'Keep your registers tbl1_toff4_hstrt2_hend3' in out
    # what the kept registers bought over Klipper defaults is still measured back to back
    assert 1.4 < manifest['improvement'] < 1.6 and final.startswith('Chopper: keep tbl1_toff4')


def test_three_like_sets_under_drift_keep_the_own_registers(tmp_path, monkeypatch, capsys):
    # the winner, Klipper defaults and the motor's own registers play back to back: a set
    # that played earlier than the others on average would beat them on the drift alone
    own = tmc.Chopper(1, 4, 2, 3)
    manifest, final = back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0, drift=0.01,
                                       baseline=own.fields())
    out = capsys.readouterr().out
    assert 'Measuring tbl0_toff2_hstrt4_hend4 / tbl2_toff3_hstrt5_hend0 / ' \
           'tbl1_toff4_hstrt2_hend3 back to back' in out
    assert manifest['kept'] and manifest['winner'] == own.fields()
    assert manifest['improvement'] is None and final.startswith('Chopper: keep tbl1_toff4')


def test_a_winner_that_ties_with_defaults_replaces_louder_registers_with_no_gain_claimed(
        tmp_path, monkeypatch, capsys):
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(1, 4, 2, 3)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1200.0 if combo == own else 1000.0, drift=0.01,
        baseline=own.fields())
    assert not manifest['kept'] and manifest['winner'] not in (own.fields(), stock.fields())
    assert manifest['improvement'] is None and 'less vibration' not in final
    assert 'vibration not lower in all 4 rounds, so no gain this run can tell from noise' \
        in capsys.readouterr().out


def test_whining_own_registers_give_way_though_they_shake_a_little_less(tmp_path, monkeypatch,
                                                                        capsys):
    # the rounds add the audible penalty: 24 kHz own registers at 950 count as 1188
    own = tmc.Chopper(2, 6, 4, 4)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 950.0 if combo == own else
        1500.0 if combo == tmc.DRIVERS['2209'].default else 1000.0, drift=0.0,
        baseline=own.fields())
    assert not manifest['kept'] and manifest['winner'] != own.fields()
    assert 'Keep your registers' not in capsys.readouterr().out


def test_klipper_defaults_that_beat_the_own_registers_become_the_recommendation(
        tmp_path, monkeypatch, capsys):
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(1, 4, 2, 3)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 800.0 if combo == stock else 1100.0, drift=0.0,
        baseline=own.fields())
    out = capsys.readouterr().out
    assert manifest['winner'] == stock.fields() and not manifest['kept']
    assert 'Klipper defaults tbl2_toff3_hstrt5_hend0 were quieter than' in out
    assert manifest['improvement'] is None              # no gain over themselves


# the 5160's defaults as a run that leaves TPFD alone spells them
STOCK_5160 = tmc.stock_chopper(tmc.DRIVERS['5160'], False)


def test_a_tie_on_a_tmc5160_keeps_the_registers_and_claims_no_gain(tmp_path, monkeypatch,
                                                                   capsys):
    # #164: the ranking's edge penalty, 3.7% on the 5160 defaults and 1.9% on the winner,
    # turned a tie into a win in each of 4 rounds and an improvement of 1.0
    manifest, final = back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0, drift=0.0,
                                       driver='5160')
    out = capsys.readouterr().out
    assert manifest['kept'] and manifest['winner'] == STOCK_5160.fields()
    assert manifest['improvement'] is None and 'less vibration' not in out + final
    assert 'Keep your registers tbl2_toff3_hstrt5_hend2' in out
    assert final.startswith('Chopper: keep')


def test_a_winner_louder_than_klipper_defaults_claims_no_gain(tmp_path, monkeypatch, capsys):
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1000.0 if combo == STOCK_5160 else 1015.0,
        drift=0.0, driver='5160')
    out = capsys.readouterr().out
    assert manifest['winner'] == STOCK_5160.fields()
    assert manifest['improvement'] is None and 'less vibration' not in out + final


def test_own_registers_quieter_than_a_winner_with_a_smaller_edge_penalty_stay(
        tmp_path, monkeypatch, capsys):
    # the edge penalty of 1/4/7/6 on a 5160 is 7.1%, the winner's 1.9%
    own = tmc.Chopper(1, 4, 7, 6)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1000.0 if combo == own else 1040.0, drift=0.0,
        baseline=dict(own.fields(), tpfd=14), driver='5160')
    out = capsys.readouterr().out
    assert manifest['kept'] and manifest['winner'] == own.fields()
    assert 'Keep your registers tbl1_toff4_hstrt7_hend6' in out
    # one decimal printed this gain as 1.0x
    assert 'back to back: 1.04x less vibration, lower in each of 4 rounds (1040 -> 1000)' in out
    assert manifest['improvement'] == 1.04
    assert final == 'Chopper: keep tbl1_toff4_hstrt7_hend6 — 4% less vibration'


def test_clicking_own_registers_give_way_though_they_shake_a_little_less(tmp_path, monkeypatch,
                                                                         capsys):
    # a click a move counts as much as doubling the vibration: 950 counts as 1900
    own = tmc.Chopper(1, 4, 2, 3)
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 950.0 if combo == own else 1000.0, drift=0.0,
        baseline=own.fields(), clicks_of=lambda combo: 1 if combo == own else 0)
    out = capsys.readouterr().out
    assert not manifest['kept'] and manifest['winner'] != own.fields()
    assert 'Keep your registers' not in out
    assert '\nIn the back-to-back rounds, your registers tbl1_toff4_hstrt2_hend3 lost to the ' \
        'best found, tbl0_toff2_hstrt4_hend4 because of the penalties for clicks, not because ' \
        'of vibration\n' in out


def test_a_gain_that_does_not_hold_in_every_round_is_not_claimed(tmp_path, monkeypatch, capsys):
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(1, 4, 2, 3)
    moves = []

    def true_of(combo):
        if combo != stock:
            return 1000.0
        moves.append(combo)
        return 900.0 if len(moves) in (5, 6) else 1300.0     # the two moves of its third round
    manifest, final = back_to_back_run(tmp_path, monkeypatch, true_of, drift=0.0,
                                       baseline=own.fields())
    out = capsys.readouterr().out
    assert manifest['kept'] and manifest['improvement'] is None and 'less vibration' not in final
    assert 'vibration not lower in all 4 rounds, so no gain this run can tell from noise ' \
        '(1200 -> 1000)' in out


def test_a_gain_that_two_decimals_show_as_1_00x_is_not_claimed(tmp_path, monkeypatch, capsys):
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1000.0 if combo == STOCK_5160 else 997.0,
        drift=0.0, driver='5160')
    out = capsys.readouterr().out
    assert manifest['winner'] != STOCK_5160.fields() and manifest['improvement'] is None
    assert 'less vibration' not in out + final
    assert 'back to back: lower vibration in each of 4 rounds, but by less than 0.5% on average, ' \
        'so the run claims no gain (1000 -> 997)' in out


@pytest.mark.parametrize('defaults, shown, pct', [
    (1007.0, 1.01, 1),            # the least gain that two decimals show
    (1046.0, 1.05, 4),            # compute percent before rounding the factor to 1.05
])
def test_percent_uses_the_unrounded_gain(tmp_path, monkeypatch, capsys, defaults,
                                                   shown, pct):
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: defaults if combo == STOCK_5160 else 1000.0,
        drift=0.0, driver='5160')
    assert 'back to back: %.2fx less vibration, lower in each of 4 rounds (%.0f -> 1000)' \
        % (shown, defaults) in capsys.readouterr().out
    assert manifest['improvement'] == shown and final.endswith(' — %d%% less vibration' % pct)


def test_klipper_defaults_that_lose_the_rounds_by_their_whine_alone_give_no_gain(
        tmp_path, monkeypatch, capsys):
    # under AUDIBLE_KHZ=40 the 2209 defaults, 39.5 kHz, count 25% more than they vibrate
    args = make_args(validate=2)
    args.audible_khz = 40.0
    stock = tmc.DRIVERS['2209'].default
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1000.0 if combo == stock else 1100.0, drift=0.0,
        args=args)
    out = capsys.readouterr().out
    assert manifest['winner'] != stock.fields() and manifest['improvement'] is None
    assert 'less vibration' not in out + final
    # the motor runs Klipper defaults here: they are its registers
    assert '\n\nIn the back-to-back rounds, your registers tbl2_toff3_hstrt5_hend0 lost to the ' \
        'best found, tbl0_toff2_hstrt4_hend4 because of the penalties for a chopper frequency ' \
        'below the 40 kHz audible limit, not because of vibration\n\n' \
        'vs Klipper defaults tbl2_toff3_hstrt5_hend0, back to back: vibration not lower in all 4 ' \
        'rounds, so no gain this run can tell from noise (1000 -> 1100)\n' in out


def test_klipper_defaults_that_lose_the_rounds_by_their_clicks_give_no_gain(
        tmp_path, monkeypatch, capsys):
    # with the clicks counted the recommendation wins every round and 1.01x on average:
    # the claim is vibration alone, and in it the recommendation loses 3 rounds of 4
    stock = tmc.DRIVERS['2209'].default
    moves = []

    def true_of(combo):
        if combo == stock:
            moves.append(combo)
            return 1000.0
        return 660.0 if len(moves) > 6 else 1100.0     # the last round plays defaults first
    manifest, final = back_to_back_run(tmp_path, monkeypatch, true_of, drift=0.0,
                                       clicks_of=lambda combo: 1 if combo == stock else 0)
    out = capsys.readouterr().out
    assert manifest['winner'] != stock.fields() and manifest['improvement'] is None
    assert 'less vibration' not in out + final
    # the motor runs Klipper defaults here: they are its registers
    assert '\n\nIn the back-to-back rounds, your registers tbl2_toff3_hstrt5_hend0 lost to the ' \
        'best found, tbl0_toff2_hstrt4_hend4 because of the penalties for clicks, not because ' \
        'of vibration\n\nvs Klipper defaults tbl2_toff3_hstrt5_hend0, back to back: vibration ' \
        'not lower in all 4 rounds, so no gain this run can tell from noise (1000 -> 990)\n' in out


def test_clicks_that_do_not_decide_the_rounds_are_not_named(tmp_path, monkeypatch, capsys):
    # clicking, the defaults at 400 count as 800 and win the third round against the own
    # 1000; by vibration alone they win that round only too
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(1, 4, 2, 3)
    moves = []

    def true_of(combo):
        if combo != stock:
            return 1000.0
        moves.append(combo)
        return 400.0 if len(moves) in (5, 6) else 1300.0
    manifest, final = back_to_back_run(tmp_path, monkeypatch, true_of, drift=0.0,
                                       baseline=own.fields(),
                                       clicks_of=lambda combo: 1 if combo == stock else 0)
    out = capsys.readouterr().out
    assert manifest['kept'] and manifest['improvement'] is None
    assert 'not because of vibration' not in out


def test_klipper_defaults_that_vibrate_less_lose_by_clicks_in_two_rounds(tmp_path, monkeypatch,
                                                                          capsys):
    # the defaults win rounds 3 and 4 even with the clicks counted, so they do not replace
    # the own registers; by vibration alone they would
    stock, own = tmc.DRIVERS['2209'].default, tmc.Chopper(0, 2, 4, 4)
    moves = []

    def clicks_of(combo):
        if combo != stock:
            return 0
        moves.append(combo)
        return 1 if len(moves) <= 4 else 0
    manifest, final = back_to_back_run(
        tmp_path, monkeypatch, lambda combo: 1000.0 if combo == stock else 1100.0, drift=0.0,
        baseline=own.fields(), clicks_of=clicks_of)
    assert manifest['winner'] == own.fields() and manifest['improvement'] is None
    assert '\n\nIn the back-to-back rounds, Klipper defaults tbl2_toff3_hstrt5_hend0 lost to ' \
        'your registers tbl0_toff2_hstrt4_hend4 because of the penalties for clicks, not ' \
        'because of vibration\n\n' in capsys.readouterr().out


def test_klipper_defaults_that_whine_and_click_in_one_round_get_both_penalties_named(
        tmp_path, monkeypatch, capsys):
    args = make_args(validate=2)
    args.audible_khz = 40.0
    stock = tmc.DRIVERS['2209'].default
    moves = []

    def clicks_of(combo):
        if combo != stock:
            return 0
        moves.append(combo)
        return 1 if len(moves) > 6 else 0              # its last round only
    back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0 if combo == stock else 1100.0,
                     drift=0.0, args=args, clicks_of=clicks_of)
    assert '\nIn the back-to-back rounds, your registers tbl2_toff3_hstrt5_hend0 lost to the ' \
        'best found, tbl0_toff2_hstrt4_hend4 because of the penalties for clicks and a ' \
        'chopper frequency below the 40 kHz audible limit, not because of vibration\n' \
        in capsys.readouterr().out


@pytest.mark.parametrize('audible_khz, weight, clicking, penalties', [
    (60.0, 0.25, 'defaults', 'clicks'),          # the winner, 57.7 kHz, is below 60 kHz too
    (40.0, 0.0, 'defaults', 'clicks'),           # a weight of 0 makes a whine cost nothing
    (40.0, 0.25, 'all', 'a chopper frequency below the 40 kHz audible limit'),
])
def test_a_penalty_that_costs_the_winner_as_much_is_not_named(tmp_path, monkeypatch, capsys,
                                                               audible_khz, weight, clicking,
                                                               penalties):
    args = make_args(validate=2)
    args.audible_khz, args.audible_weight = audible_khz, weight
    stock = tmc.DRIVERS['2209'].default
    back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0 if combo == stock else 1100.0,
                     drift=0.0, args=args,
                     clicks_of=lambda combo: 1 if clicking == 'all' or combo == stock else 0)
    assert '\nIn the back-to-back rounds, your registers tbl2_toff3_hstrt5_hend0 lost to the ' \
        'best found, tbl0_toff2_hstrt4_hend4 because of the penalties for %s, not because of ' \
        'vibration\n' % penalties in capsys.readouterr().out


def test_the_rounds_are_measured_afresh_every_time(tmp_path, monkeypatch):
    # a resumed run must not pair this session's moves with an earlier session's
    ds = seed_grid(tmp_path, {2: 1000, 3: 1100})
    kl = FakeKl()
    hw = make_hw(kl)
    monkeypatch.setattr(collect_module, 'run_measurement', drifting(lambda combo: 1000.0, 0.0))
    combos = [tmc.Chopper(0, 2, 4, 4), tmc.DRIVERS['2209'].default]
    taken = []
    for _ in range(2):
        rounds, ok, failed = collect_module.back_to_back(hw, ds, make_args(), combos, [58], 70.0,
                                                         1000, set(), lambda d, t: None)
        assert ok == 16 and failed == 0 and len(rounds[combos[0]]) == 4
        taken.append({record['id'] for record in ds.records()})
    assert len(taken[1] - taken[0]) == 16                  # no id of the first rounds again


def test_a_run_with_no_gain_clears_the_panel_figure(tmp_path, monkeypatch):
    import json

    from chopper_autotune import dataset as dataset_mod
    from chopper_autotune.demo import write_state
    write_state('x', tmc.DRIVERS['2209'].default, 1.3)       # an older run's figure
    back_to_back_run(tmp_path, monkeypatch, lambda combo: 1000.0, drift=0.01)
    state = json.loads((dataset_mod.RESULTS_HOME / 'state.json').read_text())
    assert state['x']['quieter'] is None


@pytest.mark.parametrize('validate', ['0', '2'])
def test_failed_restore_blocks_later_save_and_apply(stub_printer, monkeypatch, tmp_path, validate):
    from chopper_autotune import analyze, tune
    from chopper_autotune.dataset import load_json
    from chopper_autotune.klippy import KlippyError

    root = str(tmp_path / 'stopped')
    args = build_parser().parse_args(['collect', '--axis', 'x', '--dataset', root, '--speed', '58',
                                      '--tbl', '1', '--toff', '2:3', '--hstrt', '4', '--hend', '2',
                                      '--validate', validate, '--yes'])

    def fail(kl, drive):
        raise KlippyError('register timeout')

    with monkeypatch.context() as patch:
        patch.setattr(collect_module, 'restore_chopper', fail)
        patch.setattr(collect_module, 'release_gantry', lambda kl, cycle: None)
        with pytest.raises(collect_module.RunStopped, match='register timeout'):
            collect_module.collect(stub_printer.kl(), args)
    assert Dataset.open(root).moves()
    assert not Dataset.open(root).manifest().get('winner')
    assert not load_json(collect_module.RESULTS_HOME / 'state.json').get('x')
    with pytest.raises(SystemExit, match='restore'):
        tune.winner_of(root)
    message, item, blocked = analyze.axis_choice(args, 'x', {}, 0, [tmp_path / 'stopped'], None, {})
    assert blocked and not item and 'restore' in message
    for action in ('--apply', '--save'):
        with pytest.raises(SystemExit, match='restore'):
            analyze.run_analyze(build_parser().parse_args(['analyze', root, '--no-html', action]))
    assert collect_module.collect(stub_printer.kl(), args)[0] == 0
    assert tune.winner_of(root)


@pytest.mark.parametrize('search', ['grid', 'descent'])
def test_a_failed_resume_forgets_the_old_winner_until_validation_finishes(
        stub_printer, monkeypatch, tmp_path, search, capsys):
    from chopper_autotune import tune
    from chopper_autotune.dataset import load_json, save_json

    root = str(tmp_path / 'resumed')
    argv = ['collect', '--motor', 'a', '--search', search, '--dataset', root, '--speed', '58',
            '--tbl', '1:2', '--toff', '2:3', '--hstrt', '4:5', '--hend', '0:2', '--yes']

    def run(*extra):
        args = build_parser().parse_args(argv + list(extra))
        return collect_module.collect(stub_printer.kl(), args)[0]

    assert run() == 0
    ds = Dataset.open(root)
    assert ds.manifest()['winner']
    first = ds.manifest()['final_rounds']['first']
    state = collect_module.RESULTS_HOME / 'state.json'
    save_json(state, {'x': {'quieter': 1.4}, 'y': {'quieter': 1.2}})
    capsys.readouterr()

    def fail(hw, ds, args, combo, speed, iteration, direction, *rest):
        record = {'id': measurement_id(combo, speed, iteration, direction), 'kind': 'move',
                  **combo.fields(), 'iteration': iteration, 'status': 'failed', 'error': 'timeout'}
        ds.append(record)
        return record

    with monkeypatch.context() as patch:
        patch.setattr(collect_module, 'run_measurement', fail)
        assert run() == 2
    out = capsys.readouterr().out
    assert 'back-to-back comparison is missing' in out and 'Recommended' not in out
    assert 'Selected rank' not in out
    assert 'M117 A incomplete' in stub_printer.log
    assert load_json(state) == {'x': {}, 'y': {'quieter': 1.2}}
    assert ds.manifest()['winner'] is None and not ds.manifest()['kept']
    assert ds.manifest()['final_rounds'] is None
    with pytest.raises(SystemExit, match='incomplete'):
        tune.winner_of(root)
    with pytest.raises(SystemExit, match='VALIDATE'):
        run('--validate', '0')
    assert run() == 0
    assert tune.winner_of(root)[1].fields() == ds.manifest()['winner']
    assert ds.manifest()['final_rounds']['first'] > first


@pytest.mark.parametrize('search', ['grid', 'descent'])
def test_a_resume_completes_the_first_pair_after_a_stop(stub_printer, monkeypatch, tmp_path, search):
    root = str(tmp_path / 'partial')
    argv = ['collect', '--motor', 'a', '--search', search, '--dataset', root, '--speed', '58',
            '--tbl', '1:2', '--toff', '2:3', '--hstrt', '4:5', '--hend', '0:2', '--yes']
    measure = collect_module.run_measurement

    def stop(hw, ds, args, combo, speed, iteration, direction, *rest):
        if direction == -1:
            raise KeyboardInterrupt
        return measure(hw, ds, args, combo, speed, iteration, direction, *rest)

    with monkeypatch.context() as patch:
        patch.setattr(collect_module, 'run_measurement', stop)
        with pytest.raises(KeyboardInterrupt):
            collect_module.collect(stub_printer.kl(), build_parser().parse_args(argv))
    ds = Dataset.open(root)
    assert validation_incomplete(ds.manifest())
    with pytest.raises(SystemExit, match='ITERATIONS must be at least 1'):
        invalid = build_parser().parse_args(argv + ['--iterations', '-2'])
        collect_module.collect(stub_printer.kl(), invalid)
    first, = ds.moves()
    assert collect_module.collect(stub_printer.kl(), build_parser().parse_args(argv))[0] == 0
    assert first['id'].replace('_fwd', '_rev') in ds.done_ids()
    assert ds.manifest()['winner'] and not validation_incomplete(ds.manifest())


@pytest.mark.parametrize('search', ['grid', 'descent'])
@pytest.mark.parametrize('lost', [1, -1], ids=['forward', 'reverse'])
def test_search_scores_a_pair_only_after_the_lost_move_is_replaced(
        stub_printer, monkeypatch, tmp_path, capsys, search, lost):
    from chopper_autotune.search import dataset_history

    root = tmp_path / 'overflow'
    args = build_parser().parse_args([
        'collect', '--axis', 'x', '--dataset', str(root), '--search', search, '--speed', '60',
        '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0', '--validate', '0', '--yes'])
    stock, rival = tmc.Chopper(2, 3, 5, 0), tmc.Chopper(2, 4, 5, 0)
    stub_printer.magnitude = lambda combo, iteration: 1000 if combo == stock else 100
    append = Dataset.append

    def lose_one(ds, row):
        if row['toff'] == rival.toff and row['direction'] == lost:
            row['score']['overflows'] = 1
        append(ds, row)

    with monkeypatch.context() as patch:
        patch.setattr(Dataset, 'append', lose_one)
        assert collect_module.collect(stub_printer.kl(), args)[0] == 2
    out = capsys.readouterr().out
    assert 'overflows' in out and '3 ok, 1 failed' in out
    if search == 'descent':
        assert 'Descent best ' + stock.label() in out
    else:
        assert rival.label() + ' v60: median' not in out
    ds = Dataset.open(root)
    assert set(dataset_history(ds)) == {stock}

    # The first good stroke was 100. Only its noisy counterpart (1500) needs a new move.
    stub_printer.magnitude = lambda combo, iteration: 1500
    before = len(ds.records())
    assert collect_module.collect(stub_printer.kl(), args)[0] == 0
    replacement, = ds.records()[before:]
    assert replacement['id'] == measurement_id(rival, 60, 0, lost)
    assert dataset_history(ds)[rival].magnitudes == [100, 1500]
    out = capsys.readouterr().out
    if search == 'descent':
        assert 'Descent best ' + rival.label() in out
    else:
        assert rival.label() + ' v60: median 800.0' in out


@pytest.mark.parametrize('iterations', [1, 2, 5, 7])
def test_a_resume_drops_an_unpaired_move_from_an_earlier_comparison(
        tmp_path, monkeypatch, iterations):
    from chopper_autotune.search import dataset_history

    kl = FakeKl()
    hw = make_hw(kl)
    args = make_args(validate=3)
    args.iterations = iterations
    ds = Dataset.create(tmp_path / 'resumed', {'search': 'grid', 'validate': args.validate,
                                               'iterations': iterations})
    steady, uneven = tmc.Chopper(2, 4, 5, 3), tmc.Chopper(2, 4, 5, 2)
    stock = hw.driver.default
    first_run = True

    def measure(hw, ds, args, combo, speed, iteration, direction, *rest):
        magnitude = 3000 if combo == stock else 1950
        if combo == uneven:
            magnitude = (900 if direction == 1 else 2900) + (200 if iteration >= 3 else 0)
        row = dict(id=measurement_id(combo, speed, iteration, direction), kind='move',
                   speed=speed, iteration=iteration, direction=direction, **combo.fields())
        if first_run and combo == uneven and iteration == 6 and direction == -1:
            row.update(status='failed', error='timeout')
        else:
            row.update(status='ok', score={'median_magnitude': magnitude})
        ds.append(row)
        return row

    # In the previous run the first three pairs put uneven first. Losing its
    # return stroke in the last round makes its mean 1931 instead of 2000.
    for iteration in range(7):
        for combo in (steady, uneven, stock) if iteration < 3 else (uneven, stock):
            for direction in (1, -1):
                measure(hw, ds, args, combo, 58, iteration, direction)
    first_run = False
    monkeypatch.setattr(collect_module, 'run_measurement', measure)
    done = ds.done_ids()
    before = len(ds.records())
    screen = Screen(kl, display=False)
    plan = [(combo, 58) for combo in (steady, uneven, stock)]
    collect_module.run_grid(kl, hw, ds, args, plan, 70, 1000, done, None, screen)
    # With seven search iterations the missing stroke has just been measured.
    assert len(dataset_history(ds)[uneven].magnitudes) == (14 if iterations == 7 else 12)
    validate_and_report(hw, ds, args, [58], 70, 1000, done, None, screen)
    expected = steady if iterations >= 5 else uneven
    assert ds.manifest()['winner'] == expected.fields()
    assert measurement_id(uneven, 58, 6, 1) in ds.done_ids()
    if iterations == 1:
        # Only the new four rounds on the winner and stock need fresh moves.
        fresh = ds.records()[before:]
        assert len(fresh) == 16 and all(row['iteration'] >= 7 for row in fresh)


def test_descent_pairs_magnitudes_and_clicks_at_the_same_speed_and_iteration(tmp_path):
    from chopper_autotune.search import dataset_history

    ds = Dataset.create(tmp_path / 'resumed', {'search': 'descent', 'validate': 3, 'iterations': 1})
    combo = tmc.DRIVERS['2209'].default
    for speed, iteration, direction in [(58, 3, 1), (60, 3, -1), (58, 4, -1),
                                        (58, 5, 1), (58, 5, -1)]:
        ds.append(dict(id=measurement_id(combo, speed, iteration, direction), kind='move',
                       speed=speed, iteration=iteration, direction=direction, status='ok',
                       score={'median_magnitude': 1000 + iteration, 'clicks': 1}, **combo.fields()))
    measured = dataset_history(ds)[combo]
    assert measured.magnitudes == [1005, 1005]
    assert measured.clicks == 2


def test_parker_parks_before_drift_reaches_rail():
    parks = []
    kl = FakeKl()
    hw = make_hw(kl)
    import chopper_autotune.collect as cm
    original = cm.park
    cm.park = lambda kl_, hw_, release=True: parks.append(True)
    try:
        before_move = cm.make_parker(kl, hw, rehome=cm.park)
        # span 260 -> headroom 120; alternating moves never park
        for _ in range(3):
            before_move(1, 104.0)
            before_move(-1, 104.0)
        assert parks == []
        # a same-direction retry would put net at 208 > 120: must re-park first
        before_move(1, 104.0)
        before_move(1, 104.0)
        assert parks == [True]
    finally:
        cm.park = original


@pytest.mark.parametrize('bad_score', [{'median_magnitude': 0},
                                       {'median_magnitude': 1000, 'overflows': 1}])
def test_bad_sensor_data_in_one_final_direction_prevents_a_recommendation(
        stub_printer, monkeypatch, capsys, bad_score):
    from chopper_autotune import tune

    def signal(hw, ds, args, combo, speed, iteration, direction, *rest):
        score = {'median_magnitude': 5000 if combo.toff == 3 else 2000}
        if iteration >= 3 and combo.toff == 3 and direction == -1:
            score = bad_score
        row = dict(id=measurement_id(combo, speed, iteration, direction), kind='move',
                   status='ok', **combo.fields(), speed=speed, iteration=iteration,
                   direction=direction, score=score)
        ds.append(row)
        return row

    monkeypatch.setattr(collect_module, 'run_measurement', signal)
    args = build_parser().parse_args([
        'collect', '--axis', 'x', '--speed', '60', '--search', 'grid', '--iterations', '1',
        '--validate', '2', '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0', '--yes'])
    status, root = collect_module.collect(stub_printer.kl(), args)
    assert status == 2 and 'Invalid final measurement' in capsys.readouterr().out
    assert Dataset.open(root).manifest()['cleanup_complete']
    with pytest.raises(SystemExit, match='incomplete'):
        tune.winner_of(root)


def test_interrupted_descent_reuses_the_clamped_seed_and_candidate_order(
        stub_printer, monkeypatch, tmp_path):
    seed = Dataset.create(tmp_path / 'seed', {})
    seed.append(dict(id='best', kind='move', status='ok', tbl=2, toff=7, hstrt=0, hend=0,
                     score=dict(median_magnitude=100.)))
    base = ['collect', '--speed', '58', '--search', 'descent', '--tbl', '2', '--toff', '1:6',
            '--hstrt', '0', '--hend', '0', '--validate', '0', '--yes', '--no-raw']

    def run(name, *extra):
        args = build_parser().parse_args(base + ['--dataset', str(tmp_path / name), *extra])
        return collect_module.collect(stub_printer.kl(), args)[0]

    assert run('uninterrupted', '--seed-from', str(seed.root)) == 0
    original = Dataset.open(tmp_path / 'uninterrupted')
    assert original.moves()[0]['toff'] == 6
    measure = collect_module.run_measurement

    def stop_after_pair(hw, ds, *args):
        if len(ds.moves()) >= 2:
            raise KeyboardInterrupt
        return measure(hw, ds, *args)

    with monkeypatch.context() as patch:
        patch.setattr(collect_module, 'run_measurement', stop_after_pair)
        with pytest.raises(KeyboardInterrupt):
            run('stopped', '--seed-from', str(seed.root))
    seed.root.rename(tmp_path / 'archived')
    resumed = Dataset.open(tmp_path / 'stopped')
    before = resumed.manifest()
    assert before['descent_start']['toff'] == 6
    for option, value in [('--toff', '1:5'), ('--trim', '0.2'), ('--iterations', '2'),
                          ('--search', 'grid'), ('--audible-weight', '1.0')]:
        with pytest.raises(SystemExit, match='interrupted descent'):
            run('stopped', option, value)
        assert resumed.manifest() == before
    assert run('stopped') == 0
    assert [m['id'] for m in resumed.moves()] == [m['id'] for m in original.moves()]
    assert resumed.manifest()['winner'] == original.manifest()['winner']


def test_a_failed_descent_keeps_its_start_after_restoring_the_driver(
        stub_printer, monkeypatch, tmp_path):
    root = tmp_path / 'retry'
    args = build_parser().parse_args(['collect', '--speed', '58', '--search', 'descent',
                                      '--dataset', str(root), '--tbl', '2', '--toff', '2:4',
                                      '--hstrt', '0', '--hend', '0', '--validate', '0', '--yes'])

    def lose_sample(ds, row):
        if row.get('toff') == 3:
            row['score']['overflows'] = 1
        append(ds, row)

    append = Dataset.append
    with monkeypatch.context() as patch:
        patch.setattr(Dataset, 'append', lose_sample)
        assert collect_module.collect(stub_printer.kl(), args)[0] == 2
    assert Dataset.open(root).manifest()['cleanup_complete']
    args.toff = tmc.SEARCH_SPACE.toff
    with pytest.raises(SystemExit, match='interrupted descent'):
        collect_module.collect(stub_printer.kl(), args)


def test_managed_register_change_stops_a_resumed_descent_before_another_candidate(
        stub_printer, monkeypatch, tmp_path):
    args = build_parser().parse_args(['collect', '--speed', '58', '--search', 'descent',
                                      '--dataset', str(tmp_path), '--tbl', '2', '--toff', '2:4',
                                      '--hstrt', '0', '--hend', '0', '--validate', '0', '--yes'])
    detect = collect_module.detect_hardware

    def managed(kl, axis):
        hw = detect(kl, axis)
        hw.autotune = 'performance'
        return hw

    def read_live(kl, hw):
        hw.baseline = dict(hw.baseline, toff=toff)

    def stop(*args):
        raise KeyboardInterrupt

    monkeypatch.setattr(collect_module, 'detect_hardware', managed)
    monkeypatch.setattr(collect_module, 'enter_spreadcycle', read_live)
    toff = 3
    with monkeypatch.context() as patch:
        patch.setattr(collect_module, 'run_measurement', stop)
        with pytest.raises(KeyboardInterrupt):
            collect_module.collect(stub_printer.kl(), args)
    toff = 4
    with pytest.raises(SystemExit, match='managed registers'):
        collect_module.collect(stub_printer.kl(), args)
    assert not stub_printer.measured
