"""Regression tests for repeat Verify blocks, TMC2208 extruder comparison against loaded config, and INI edits."""
from __future__ import annotations

import pytest

import klipper_front
from chopper_autotune import (analyze, cli, collect, dataset, extruder, review, tmc,
                              verification_report, verify_save)
from test_klipper_front import SOURCES, printer_cfg, require
from test_rail import tune_through
from test_save import CFG_ABE, FakeMoonraker, changed
from test_verification_report import CANDIDATE, ORIGINAL, measurements
from test_verify_front import connect_printer, preview as verify_preview


def test_inconclusive_repeat_verify_keeps_prior_higher_block_on_original_save_command(monkeypatch):
    # Two-motor Tune issues a Save command for A and B.
    mk = connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver='2209'))
    front = mk.front
    tune_through(mk, monkeypatch, [
        '--motor', 'ab', '--no-raw',
        '--tbl', '2', '--toff', '3:4', '--hstrt', '5', '--hend', '0:2',
    ])
    pending = dataset.load_json(review.path())
    original_token = pending['id']
    assert pending['motors'] == 'AB'

    # First Verify on A at [50, 98]: reverse stroke at 50 mm/s rises +50% in all 4 rounds.
    stock_fields = tmc.DRIVERS['2209'].default.fields()

    def is_candidate(move):
        chip = move['chips']['tmc2209 stepper_x']
        return any(chip[k] != v for k, v in stock_fields.items())

    def higher_at_50(move):
        if move.get('speed') == 50 and move.get('distance', 1) < 0:
            return 1500.0 if is_candidate(move) else 1000.0
        return 800.0 if is_candidate(move) else 1000.0

    front.vibration = higher_at_50
    assert cli.main(verify_preview(['verify', 'MOTOR=A', 'SPEEDS=50'])) == 0

    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    with pytest.raises(SystemExit, match='Nothing saved'):
        cli.main(['save', 'MOTOR=AB', 'REVIEW=' + original_token])
    assert not mk.uploads and not mk.restarts

    # Second Verify on A at [50, 98]: 50 mm/s reverse gets +50%, -20%, -20%, -20% (inconclusive).
    cand_50_rev = iter([1500.0, 800.0, 800.0, 800.0])

    def inconclusive_at_50(move):
        if move.get('speed') == 50 and move.get('distance', 1) < 0:
            return next(cand_50_rev) if is_candidate(move) else 1000.0
        return 800.0 if is_candidate(move) else 1000.0

    front.vibration = inconclusive_at_50
    assert cli.main(verify_preview(['verify', 'MOTOR=A', 'SPEEDS=50'])) == 0
    latest = dataset.load_json(dataset.RESULTS_HOME / 'verification.json')
    assert latest['outcome'] == 'inconclusive'

    # The original Tune Save token and unconfirmed manual Save must remain blocked.
    with pytest.raises(SystemExit, match='Nothing saved') as exc:
        cli.main(['save', 'MOTOR=AB', 'REVIEW=' + original_token])
    assert not mk.uploads and not mk.restarts
    assert 'REVIEW=' in str(exc.value)
    with pytest.raises(SystemExit, match='Nothing saved'):
        cli.main(['save', 'MOTOR=A'])
    assert not mk.uploads and not mk.restarts


def test_inconclusive_verify_without_prior_increase_still_allows_save_with_warning():
    rows = measurements(50, 98, readings={
        (50, -1): ([1000.0] * 4, [1500.0, 800.0, 800.0, 800.0]),
    })
    res = verification_report.summarize(rows, [50, 98], ORIGINAL, CANDIDATE)
    assert res['outcome'] == 'inconclusive'
    issues = verify_save._unresolved([], res, [50, 98])
    assert issues == [{'speed': 50}]
    assert all('change_pct' not in item for item in issues)


def test_tmc2208_extruder_refuses_save_when_candidate_is_louder_than_loaded_registers_after_removing_autotune(
        tmp_path, monkeypatch):
    driver = tmc.DRIVERS['2208']
    hearing = tmc.Hearing()
    live_auto = tmc.Chopper(1, 4, 5, 3)   # 900 during autotune
    stock = tmc.stock_chopper(driver, False)  # 300 in printer.cfg once autotune is removed
    winner = tmc.Chopper(2, 4, 0, 3)      # 500: beat 900, but 66.7% worse than 300!
    comparison = [
        {'fields': live_auto.fields(), 'candidate': False, 'magnitudes': [900.0] * 4, 'clicks': [0] * 4},
        {'fields': stock.fields(), 'candidate': False, 'magnitudes': [300.0] * 4, 'clicks': [0] * 4},
        {'fields': winner.fields(), 'candidate': True, 'magnitudes': [500.0] * 4, 'clicks': [0] * 4},
    ]
    cfg_after = (
        '[printer]\nkinematics: corexy\n'
        '[extruder]\nrotation_distance: 22.67\nmin_extrude_temp: 170\nmicrosteps: 16\n'
        '[tmc2208 extruder]\nuart_pin: PA3\nrun_current: 0.6\ninterpolate: True\n'
    )
    settings_after = {
        'printer': {'kinematics': 'corexy'},
        'extruder': {'rotation_distance': 22.67, 'min_extrude_temp': 170, 'microsteps': 16},
        'tmc2208 extruder': {'run_current': 0.6, 'interpolate': True},
    }
    settings_during = dict(settings_after, **{
        'autotune_tmc extruder': {'motor': 'ldo-36sth20-1004ahg', 'tuning_goal': 'auto'},
    })
    monkeypatch.setattr(extruder, 'STATE', str(tmp_path / 'extruder.json'))
    state = extruder.save_winner_state(
        '2208', winner, None, hearing, settings_during, 5.0, comparison,
        compared=live_auto.fields())

    refusal = extruder.comparison_refusal(state, settings_after)
    assert 'not quieter than loaded registers' in refusal

    mk = FakeMoonraker({'printer.cfg': cfg_after}, settings=settings_after)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    with pytest.raises(SystemExit, match='not quieter than loaded registers'):
        cli.main(['save', 'MOTOR=E'])
    with pytest.raises(SystemExit, match='not quieter than loaded registers'):
        cli.main(['extruder', 'SAVE_LAST=1'])
    assert not mk.uploads and 'RESTART' not in mk.scripts


def test_tmc2208_extruder_refuses_uncompared_loaded_registers_and_skips_in_abe_batch(
        tmp_path, monkeypatch):
    driver = tmc.DRIVERS['2208']
    hearing = tmc.Hearing()
    live_auto = tmc.Chopper(1, 4, 5, 3)
    stock = tmc.stock_chopper(driver, False)
    winner = tmc.Chopper(2, 4, 0, 3)
    comparison = [
        {'fields': live_auto.fields(), 'candidate': False, 'magnitudes': [900.0] * 4, 'clicks': [0] * 4},
        {'fields': stock.fields(), 'candidate': False, 'magnitudes': [850.0] * 4, 'clicks': [0] * 4},
        {'fields': winner.fields(), 'candidate': True, 'magnitudes': [500.0] * 4, 'clicks': [0] * 4},
    ]
    settings_after = {
        'printer': {'kinematics': 'corexy'},
        'extruder': {'rotation_distance': 22.67, 'min_extrude_temp': 170, 'microsteps': 16},
        'tmc2208 extruder': {'run_current': 0.6, 'interpolate': True, 'driver_toff': 5},
    }
    settings_during = dict(settings_after, **{
        'autotune_tmc extruder': {'motor': 'ldo-36sth20-1004ahg', 'tuning_goal': 'auto'},
    })
    monkeypatch.setattr(extruder, 'STATE', str(tmp_path / 'extruder.json'))
    state = extruder.save_winner_state(
        '2208', winner, None, hearing, settings_during, 5.0, comparison,
        compared=live_auto.fields())

    assert 'were not compared' in extruder.comparison_refusal(state, settings_after)

    # In MOTOR=ABE, valid A/B runs save while E is skipped without writing uncompared extruder registers.
    cfg_abe_2208 = CFG_ABE.replace('[tmc2209 extruder]\nuart_pin: PA3\ndriver_TOFF: 3',
                                   '[tmc2208 extruder]\nuart_pin: PA3\nrun_current: 0.6\ndriver_TOFF: 5')
    for idx, (axis, stepper) in enumerate((('x', 'stepper_x'), ('y', 'stepper_y'))):
        combo = tmc.Chopper(2, 4, 5, 0)
        ds = dataset.Dataset.create(dataset.RESULTS_HOME / 'datasets' / ('run_%d_%s' % (idx, axis)), {
            'driver': '2209', 'axis': axis, 'stepper': stepper, 'search': 'descent',
            'speeds': [98], 'iterations': 1, 'cleanup_complete': True,
            'winner': combo.fields(), 'tune_comparison': {'current': {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}},
            'motor_settings': {stepper: {'run_current': 0.8, 'microsteps': 16, 'interpolate': True}},
        })
        for d in (1, -1):
            ds.append({'id': dataset.measurement_id(combo, 98, 0, d), 'kind': 'move', 'status': 'ok',
                       'direction': d, 'speed': 98, 'iteration': 0, **combo.fields(),
                       'score': {'median_magnitude': 500.0}})
    full_settings = dict(settings_after, **{
        'stepper_x': {'microsteps': 16, 'rotation_distance': 40},
        'stepper_y': {'microsteps': 16, 'rotation_distance': 40},
        'tmc2209 stepper_x': {'run_current': 0.8, 'interpolate': True, 'driver_toff': 3},
        'tmc2209 stepper_y': {'run_current': 0.8, 'interpolate': True, 'driver_toff': 3},
    })
    mk = FakeMoonraker({'printer.cfg': cfg_abe_2208}, settings=full_settings)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    assert cli.main(['save', 'MOTOR=ABE']) == 0
    extruder_sec = mk.files['printer.cfg'].split('[tmc2208 extruder]')[1]
    assert 'driver_TOFF: 5' in extruder_sec and 'driver_TOFF: 4' not in extruder_sec


@pytest.mark.parametrize('source', SOURCES)
def test_save_and_restore_defaults_preserve_indented_section_options_in_klipper_and_kalico(
        source, monkeypatch):
    require(source)
    base_cfg = printer_cfg(driver='2209')
    indented = (
        '[tmc2209 stepper_x]\n'
        '  uart_pin: P30\n'
        '  run_current: 0.8\n'
        '  sense_resistor: 0.110\n'
        '  driver_TOFF:\n'
        '      5\n\n'
    )
    old_block = (
        '[tmc2209 stepper_x]\n'
        'uart_pin: P30\n'
        'run_current: 0.8\n'
        'sense_resistor: 0.110\n\n'
    )
    assert old_block in base_cfg
    cfg = base_cfg.replace(old_block, indented)
    front_initial = klipper_front.Front(source, cfg)
    mk = FakeMoonraker({'printer.cfg': cfg}, settings=front_initial.connect().settings())
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)

    # 1. RESTORE DEFAULTS=1 must produce a config that virtual Klipper & Kalico load cleanly.
    assert cli.main(['restore', 'DEFAULTS=1', 'MOTOR=A']) == 0
    front_restored = klipper_front.Front(source, mk.files['printer.cfg'])
    loaded_restored = front_restored.connect().settings()['tmc2209 stepper_x']
    assert float(loaded_restored['run_current']) == pytest.approx(0.8)
    assert int(loaded_restored['driver_toff']) == 3

    # 2. SAVE must also preserve indented options and parse cleanly in virtual Klipper & Kalico.
    analyze.run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(1, 4, 6, 2))])
    front_saved = klipper_front.Front(source, mk.files['printer.cfg'])
    loaded_saved = front_saved.connect().settings()['tmc2209 stepper_x']
    assert float(loaded_saved['run_current']) == pytest.approx(0.8)
    assert int(loaded_saved['driver_toff']) == 4
    assert int(loaded_saved['driver_hend']) == 2


def test_updated_options_preserves_column_zero_semicolon_comment_inside_multiline_value():
    cfg = (
        '[tmc2209 stepper_x]\n'
        'uart_pin: P30\n'
        'run_current: 0.8\n'
        'driver_TOFF:\n'
        '; important\n'
        '  5\n'
    )
    edited = analyze.updated_options(cfg, 'tmc2209 stepper_x', {'driver_TOFF': '3'})
    assert '; important' in edited
    parsed = analyze.file_settings(['printer.cfg'], {'printer.cfg': edited}.__getitem__)
    assert parsed['tmc2209 stepper_x']['driver_toff'] == '3'
    assert parsed['tmc2209 stepper_x']['run_current'] == '0.8'


def test_include_with_parent_traversal_refuses_before_writing_inactive_file(monkeypatch):
    # On disk: shared -> vendor/machine, so [include shared/../drivers.cfg] loads vendor/drivers.cfg,
    # while an inactive ./drivers.cfg sits beside printer.cfg.
    files = {
        'printer.cfg': '[include shared/../drivers.cfg]\n[printer]\nkinematics: corexy\n',
        'drivers.cfg': '[tmc2209 stepper_x]\nuart_pin: PA1\nrun_current: 0.8\ndriver_TOFF: 5\n',
        'vendor/drivers.cfg': '[tmc2209 stepper_x]\nuart_pin: PA1\nrun_current: 0.8\ndriver_TOFF: 5\n',
        'shared/machine.cfg': '[respond]\n',
    }
    snapshot = dict(files)
    mk = FakeMoonraker(files, settings={'tmc2209 stepper_x': {'run_current': 0.8, 'driver_toff': 5}})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)

    with pytest.raises(SystemExit, match=r'\.\.'):
        cli.main(['restore', 'DEFAULTS=1', 'MOTOR=A'])
    with pytest.raises(SystemExit, match=r'\.\.'):
        analyze.run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(2, 4, 5, 0))])
    assert mk.files == snapshot
    assert mk.uploads == [] and 'RESTART' not in mk.scripts
