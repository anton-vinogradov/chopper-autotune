"""Cross-check single-speed Tune results on a virtual CoreXY with TMC2240 drivers.

HEND identifies each synthetic response curve. The ratios in the first test
come from #180, but the register values only label the curves.
"""
from dataclasses import replace
from random import Random

import pytest

import klipper_front
from chopper_autotune import analyze, collect, dataset, demo, tmc
from test_apply_demo import tuned
from test_klipper_front import SOURCES, assert_clean, printer_cfg, require, run_tool
from test_rail import chips, tune_through

STOCK = tmc.DRIVERS['2240'].default


@pytest.fixture(params=SOURCES)
def source(request, monkeypatch):
    require(request.param)
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    return request.param


def printer(source, vibration, loaded=STOCK):
    cfg = tuned(printer_cfg(driver='2240'), '2240', stepper_y=loaded)
    mk = klipper_front.FrontMoonraker(source, cfg)
    mk.front.vibration = vibration
    return mk


def tune_b(mk, monkeypatch, speed, hend):
    original = chips(mk.front)
    front = tune_through(mk, monkeypatch, [
        '--motor', 'b', '--speed', str(speed), '--tbl', '2', '--toff', '3',
        '--hstrt', '5', '--hend', hend, '--tpfd', '4', '--no-raw'])
    assert_clean(front)
    assert chips(front) == original and not mk.uploads and not mk.restarts
    _, manifest = next(analyze.motor_runs('y'))
    return manifest


def panel_ratio(speed):
    """Measured vibration relative to stock. The panel stores the inverse."""
    result = dataset.load_json(dataset.RESULTS_HOME / 'state.json')['y']
    assert result['speed'] == speed
    assert result['quieter'] is not None
    return 1 / result['quieter']


def demo_ratio(front, speed):
    original = chips(front)
    assert run_tool(front, demo.demo, ['demo', '--axis', 'y', '--speed', str(speed),
                                       '--report', '--iterations', '4']) == 0
    assert_clean(front)
    assert chips(front) == original
    return panel_ratio(speed)


@pytest.mark.parametrize('speed, winner, ratio, other_speed, other_ratio', [
    (104, 1, .828, 52, 2.922),
    (52, 3, .902, 104, .983),
])
def test_demo_remeasures_the_winner_at_the_other_speed(
        source, monkeypatch, speed, winner, ratio, other_speed, other_ratio):
    # The four DEMOs have different controls. Match each candidate to its own
    # control before playing both candidates against one virtual stock motor.
    profiles = {52: (1200, {1: 3428 / 1173, 2: 1, 3: 1313 / 1455}),
                104: (4800, {1: 4006 / 4837, 2: 1, 3: 4978 / 5063})}

    def vibration(move):
        stock, factors = profiles[move['speed']]
        return stock * factors[move['chips']['tmc2240 stepper_y']['hend']]

    result = tune_b(printer(source, vibration), monkeypatch, speed, '1:3')
    assert result['winner']['hend'] == winner
    assert panel_ratio(speed) == pytest.approx(ratio, abs=.001)
    loaded = printer(source, vibration, tmc.Chopper(**result['winner']))
    assert demo_ratio(loaded.front, other_speed) == pytest.approx(other_ratio, abs=.001)


@pytest.mark.parametrize('warming', [False, True], ids=['steady', 'drift and scatter'])
def test_tune_keeps_the_owners_registers_when_every_setting_vibrates_alike(
        source, monkeypatch, warming):
    def vibration(move):
        if not warming:
            return 1000
        # A fixed seed per stroke keeps its scatter the same across sample batches.
        start = move['window'][0]
        return 1000 + 8 * start + Random(round(start * 1000)).uniform(-3, 3)

    own = replace(STOCK, hend=3)
    result = tune_b(printer(source, vibration, own), monkeypatch, 57, '1:3')
    assert result['winner'] == own.fields()
    assert result['improvement'] is None


@pytest.mark.parametrize('speed, winner', [(57, 1), (91, 3)])
@pytest.mark.parametrize('extra_peak, middle_ratio', [(False, .902), (True, 2.601)])
def test_a_compromise_can_beat_stock_at_both_peaks_and_lose_in_between(
        source, monkeypatch, speed, winner, extra_peak, middle_ratio):
    def vibration(move):
        def peak(center, width):
            return 1 / (1 + ((move['speed'] - center) / width) ** 2)

        hend = move['chips']['tmc2240 stepper_y']['hend']
        low, high = {1: (.50, 1.40), 2: (1, 1), 3: (1.35, .50), 4: (.80, .80)}[hend]
        level = 300 + 1300 * low * peak(57, 4) + 4200 * high * peak(91, 4)
        if extra_peak and hend == 4:
            level += 1000 * peak(74, 1.8)
        return level

    # The owner already runs the compromise. Keep it loaded for the DEMO.
    mk = printer(source, vibration, replace(STOCK, hend=4))
    result = tune_b(mk, monkeypatch, speed, '1:4')
    assert result['winner']['hend'] == winner
    checked = result['tune_comparison']
    assert len(checked['yours']) == len(checked['defaults']) == 4
    assert all(own < stock for own, stock in zip(checked['yours'], checked['defaults']))
    assert demo_ratio(mk.front, 74) == pytest.approx(middle_ratio, abs=.001)
