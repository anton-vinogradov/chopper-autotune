import itertools

import pytest

from chopper_autotune import tmc
from chopper_autotune.analyze import hyst_matrix, rank, tbl_toff_matrix, write_report
from chopper_autotune.cli import main
from chopper_autotune.dataset import Dataset

DRIVER = tmc.DRIVERS['2209']


def make_ranked():
    aggregates = []
    for t, o, hs, he in itertools.product(range(0, 4), range(2, 9), range(0, 8, 2), range(0, 16, 4)):
        combo = tmc.Chopper(t, o, hs, he)
        if tmc.validate(combo) is not None:
            continue
        magnitude = 500 + 300 * abs(o - 6) + 50 * abs(hs - 4) + 20 * abs(he - 8)
        aggregates.append({'chopper': combo, 'magnitude': float(magnitude),
                           'spread': 30.0, 'n': 2})
    return rank(aggregates, DRIVER, tmc.Hearing())


def test_rank_prefers_clean_over_slightly_quieter_clicky(tmp_path, capsys):
    from chopper_autotune.analyze import aggregate, print_table
    ds = Dataset.create(tmp_path / 'ds', {})
    # measured case: the clicky config wins the median by ~4% but clicks every move
    for i, (combo, magnitude, clicks) in enumerate((
            (tmc.Chopper(2, 1, 7, 11), 1180.0, 5),
            (tmc.Chopper(2, 1, 7, 11), 1180.0, 6),
            (tmc.Chopper(2, 1, 5, 3), 1227.0, 0),
            (tmc.Chopper(2, 1, 5, 3), 1227.0, 0))):
        ds.append({'id': 'm%d' % i, 'kind': 'move', 'status': 'ok', **combo.fields(),
                   'score': {'median_magnitude': magnitude, 'clicks': clicks}})
    ranked = rank(aggregate(ds, False, 0.1), DRIVER, tmc.Hearing())
    assert ranked[0]['chopper'] == tmc.Chopper(2, 1, 5, 3)          # clean wins
    assert ranked[1]['clicks'] == 11
    print_table(ranked, 5)
    out = capsys.readouterr().out
    assert 'clicks' in out


def test_tbl_toff_matrix_medians_and_audible_mark():
    ranked = make_ranked()
    tbls, toffs, z, text = tbl_toff_matrix(ranked, DRIVER, tmc.Hearing())
    assert tbls == [0, 1, 2, 3]
    assert toffs == list(range(2, 9))
    # magnitude does not depend on tbl in the synthetic surface
    column = toffs.index(6)
    assert z[0][column] == z[3][column] == min(z[0])
    # tbl3/toff8 -> f_chop 18.8 kHz, must carry the audible mark
    assert text[3][toffs.index(8)].endswith('!')
    assert not text[0][toffs.index(2)].endswith('!')


def test_hyst_matrix_shape_and_values():
    ranked = make_ranked()
    hstrts, hends, z = hyst_matrix(ranked, tbl=0, toff=6)
    assert hstrts == [0, 2, 4, 6]
    assert hends == [0, 4, 8, 12]
    assert min(v for row in z for v in row if v is not None) == 500 + 0 + 0
    assert z[hstrts.index(4)][hends.index(8)] == 500.0


def test_write_report_produces_all_sections(tmp_path):
    pytest.importorskip('plotly')
    ranked = make_ranked()
    path = tmp_path / 'report.html'
    write_report(ranked, DRIVER, tmc.Hearing(), 'tmc2209 stepper_x', str(path))
    html = path.read_text()
    assert html.count('<div') >= 4
    assert 'chopper frequency landscape' in html
    assert 'hysteresis landscape' in html
    assert 'top 30 configurations' in html
    assert 'vibration vs chopper frequency' in html
    assert len(html) < 6_000_000
    assert_offline(html)


def assert_offline(html):
    assert 'name="viewport"' in html
    assert '<script src=' not in html
    assert html.count('plotly.js v') == 1


def test_report_keeps_the_finalist_and_its_hysteresis_plot_after_reranking(tmp_path, capsys):
    selected = tmc.Chopper(2, 4, 5, 0)
    current = DRIVER.default
    comparison = dict(current=current.fields(), yours=[1000] * 4, selected=[900] * 4,
                      defaults=[1000] * 4, directions=[-30, 10], lower_by_direction=[4, 0])
    ds = Dataset.create(tmp_path, dict(
        driver='2209', axis='x', stepper='stepper_x', speeds=[98], iterations=1,
        winner=selected.fields(), tune_comparison=comparison,
        final_rounds=dict(first=1, count=4, references={'yours': current.fields()}),
        cleanup_complete=True,
        verification={'checkpoints': [{'speed': 26}, {'speed': 50}, {'speed': 98}]}))

    def pair(combo, iteration, forward, reverse):
        for direction, magnitude in [(1, forward), (-1, reverse)]:
            ds.append(dict(kind='move', status='ok', **combo.fields(), speed=98, iteration=iteration,
                           direction=direction, score={'median_magnitude': magnitude}))

    pair(selected, 0, 400, 400)
    pair(tmc.Chopper(1, 3, 5, 0), 0, 780, 780)
    pair(tmc.Chopper(2, 4, 4, 0), 0, 950, 950)
    for i in range(1, 5):
        pair(selected, i, 700, 1100)
        pair(current, i, 1000, 1000)
    assert main(['analyze', str(ds.root)]) == 0
    assert 'Selected rank 2' in capsys.readouterr().out
    html = (tmp_path / 'report.html').read_text()
    header = html.split('</header>')[0]
    assert 'Selected 2/4/5/0' in header and 'Original 2/3/5/0' in header
    assert 'Rank 2 has 10 moves. Rank 1 has 2' in header
    assert '98 mm/s' in header and '26, 50 mm/s' in header
    assert 'reverse +10.0%' in header and 'Keep your settings' in header
    assert 'hysteresis landscape at TBL 2 and TOFF 4' in html


def test_report_explains_a_filtered_winner_without_transferring_its_gain(tmp_path):
    from test_hearing import reported_dataset
    ds = reported_dataset(tmp_path, tmc.Hearing(), winner=tmc.Chopper(3, 7, 0, 0))
    ds.update_manifest(tune_comparison=dict(current=DRIVER.default.fields(), directions=[-30, -30],
                                            selected=[700] * 4, yours=[1000] * 4))
    assert main(['analyze', str(ds.root), '--audible-khz', '31', '--skip-audible']) == 0
    header = (ds.root / 'report.html').read_text().split('</header>')[0]
    assert '3/4/0/0' in header and 'excluded' in header and '-30' not in header


@pytest.mark.parametrize('metadata, message', [
    ({'mode': 'demo'}, 'DEMO measurements are for inspection only'),
    ({'cleanup_complete': False}, 'restore the driver settings'),
    ({'autotune': True}, 'Do not save'),
    ({'tune_comparison': {'current': None}}, 'Keep your settings'),
    ({'kept': True}, 'Kept 3/7/0/0'),
])
def test_report_distinguishes_runs_that_should_leave_registers_alone(tmp_path, metadata, message):
    from test_hearing import reported_dataset
    ds = reported_dataset(tmp_path, tmc.Hearing(), winner=tmc.Chopper(3, 7, 0, 0))
    ds.update_manifest(**metadata)
    assert main(['analyze', str(ds.root)]) == 0
    header = (ds.root / 'report.html').read_text().split('</header>')[0]
    assert message in header and 'Selected' not in header and 'before saving' not in header


def test_incomplete_scan_never_offers_a_speed_even_when_the_curve_has_a_peak(tmp_path):
    from chopper_autotune import find_speed
    path = tmp_path / 'report.html'
    find_speed.write_report([(20, 200), (30, 600), (40, 100)], [1], '<motor>', path, incomplete=True)
    html = path.read_text()
    header = html.split('</header>')[0]
    assert 'Incomplete measurements' in header and '&lt;motor&gt;' in header
    assert '30 mm/s' not in header and 'resonance peaks' not in html


def test_scan_report_includes_weak_peaks_in_the_offline_summary(tmp_path, monkeypatch):
    import klipper_front
    from chopper_autotune import collect, find_speed
    from test_klipper_front import SOURCES, printer_cfg, require, run_tool

    def profile(move):
        speed = move['speed']
        return max(500, 1000 - 100 * abs(speed - 26), 1100 - 100 * abs(speed - 50),
                   4500 - 400 * abs(speed - 98))

    require(SOURCES[-1])
    monkeypatch.setattr(collect, 'time', klipper_front.Clock())
    front = klipper_front.Front(SOURCES[-1], printer_cfg())
    front.vibration = profile
    args = ['find-speed', '--motor', 'b', '--yes', '--dataset', str(tmp_path)]
    assert run_tool(front, find_speed.scan, args)[:2] == (0, 98)
    html = (tmp_path / 'report.html').read_text()
    assert_offline(html)
    header = html.split('</header>')[0]
    assert 'motor B' in header and '98 mm/s' in header
    assert '26 mm/s' in header and '50 mm/s' in header and header.count('weak peak') == 2
