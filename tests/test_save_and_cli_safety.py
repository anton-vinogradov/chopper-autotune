"""Regression tests for CLI flag isolation, Verify noise-floor regressions, Extruder TMC2208 save, and INI edits."""
import configparser
import json
from types import SimpleNamespace
import zlib

import pytest

from chopper_autotune import (analyze, cli, dataset, extruder, review, tmc,
                              verification_report, verify_save)
from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser, main
from chopper_autotune.dataset import Dataset, measurement_id
from chopper_autotune.moonraker import MoonrakerError
from test_macro_conflicts import built_panel, panel_module
from test_verification_report import CANDIDATE, ORIGINAL, measurements


def test_save_rejects_foreign_boolean_flag_save_zero_without_writing_config(monkeypatch):
    parser = build_parser()
    with pytest.raises(SystemExit):
        parser.parse_args(_gcode_args(['save', 'MOTOR=A', 'SAVE=0'], boolean_flags(parser)))

    called = []
    monkeypatch.setattr(analyze, 'run_save_latest', lambda *a, **k: called.append(True) or 0)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    with pytest.raises(SystemExit):
        main(['save', 'MOTOR=A', 'SAVE=0'])
    assert not called


@pytest.mark.parametrize('command, foreign', [
    ('verify', 'SAVE=0'),
    ('status', 'APPLY=0'),
    ('current', 'SWEEP=0'),
    ('belts', 'SAVE=0'),
])
def test_other_subcommands_reject_foreign_zero_boolean_flags(command, foreign):
    parser = build_parser()
    with pytest.raises(SystemExit):
        parser.parse_args(_gcode_args([command, foreign], boolean_flags(parser)))


def test_gcode_args_handles_leading_dash_value():
    parser = build_parser()
    flags = boolean_flags(parser)
    parsed = parser.parse_args(_gcode_args(['analyze', 'DATASET=-my-run', 'NO_HTML=1'], flags))
    assert parsed.dataset_opt == '-my-run'


def test_analyze_and_compare_validate_trim_and_top_ranges():
    parser = build_parser()
    for bad in (['analyze', '--trim', '0.5'], ['analyze', '--trim', '-0.1'],
                ['analyze', '--top', '0'], ['compare', 'a', 'b', '--top', '0']):
        with pytest.raises(SystemExit):
            parser.parse_args(bad)


def test_repeatability_announces_failure_when_empty_review_code_is_passed(monkeypatch):
    import chopper_autotune.klippy as klippy_mod

    sent = []

    class FakeKl:
        def __init__(self, path):
            pass

        def connect(self):
            return self

        def gcode(self, script):
            sent.append(script)

        def close(self):
            pass

    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    monkeypatch.setattr(klippy_mod, 'Klippy', FakeKl)
    monkeypatch.setattr(klippy_mod, 'find_socket', lambda explicit=None: '<sock>')
    monkeypatch.setattr('chopper_autotune.collect.accepted_commands', lambda kl: {'M118', 'M117'})

    # Preview (review is None) stays silent; an explicit empty REVIEW='' attempt is detached and must announce.
    cli.announce_failure(SimpleNamespace(command='repeatability', review=None, dry_run=False, socket=None),
                         'repeatability FAILED: preview error')
    assert sent == []
    cli.announce_failure(SimpleNamespace(command='repeatability', review='', dry_run=False, socket=None),
                         'repeatability FAILED: expired code')
    assert any('repeatability FAILED: expired code' in s for s in sent)


def test_verify_detects_vibration_increase_from_quiet_noise_floor():
    # Resting p95 is 1200.0; original is quiet (1150 <= 1200), candidate jumps to 3600 (+213%).
    rows = measurements(25, 50, readings={(25, 1): ([1150.0] * 4, [3600.0] * 4)})
    result = verification_report.summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['comparisons'][0]['trend'] == 'higher'
    assert result['outcome'] == 'keep'
    assert '25 mm/s forward' in result['verdict']


def test_verify_keeps_noise_buried_fluctuation_as_near_noise_floor():
    # Both original (300) and candidate (350) stay well below the resting p95 floor (1200).
    rows = measurements(25, 50, readings={(25, 1): ([300.0] * 4, [350.0] * 4)})
    result = verification_report.summarize(rows, [25, 50], ORIGINAL, CANDIDATE)
    assert result['comparisons'][0]['trend'] == 'near_noise_floor'
    assert result['outcome'] == 'inconclusive'


def test_verify_save_preserves_inconclusive_speed_when_another_speed_is_higher():
    # Run 1 at [25, 50, 98]: 25 is inconclusive, 50 is higher (+40%), 98 is lower (-20%).
    rows1 = measurements(25, 50, 98, readings={
        (25, 1): ([2000.0] * 4, [2000.0, 1900.0, 1900.0, 1900.0]),
        (50, 1): ([2000.0] * 4, [2800.0] * 4),
    })
    res1 = verification_report.summarize(rows1, [25, 50, 98], ORIGINAL, CANDIDATE)
    assert res1['outcome'] == 'keep'
    issues1 = verify_save._unresolved([], res1, [25, 50, 98])
    by_speed1 = {item['speed']: item for item in issues1}
    assert set(by_speed1) == {25, 50}
    assert 'change_pct' in by_speed1[50] and 'change_pct' not in by_speed1[25]

    # Run 2 rechecks only [50, 98] and both are lower: 50 clears, 25 remains inconclusive.
    rows2 = measurements(50, 98)
    res2 = verification_report.summarize(rows2, [50, 98], ORIGINAL, CANDIDATE)
    assert res2['outcome'] == 'lower'
    issues2 = verify_save._unresolved(issues1, res2, [50, 98])
    assert issues2 == [{'speed': 25}]


def test_verify_save_clears_resolved_speed_even_when_another_speed_turns_higher():
    rows1 = measurements(25, 50, readings={(50, 1): ([2000.0] * 4, [2600.0] * 4)})
    res1 = verification_report.summarize(rows1, [25, 50], ORIGINAL, CANDIDATE)
    issues1 = verify_save._unresolved([], res1, [25, 50])
    assert [i['speed'] for i in issues1] == [50]

    # Next check at [25, 50]: 50 now passes lower, while 25 rises (+25%).
    rows2 = measurements(25, 50, readings={(25, 1): ([2000.0] * 4, [2500.0] * 4)})
    res2 = verification_report.summarize(rows2, [25, 50], ORIGINAL, CANDIDATE)
    issues2 = verify_save._unresolved(issues1, res2, [25, 50])
    assert [i['speed'] for i in issues2] == [25]
    assert issues2[0]['change_pct'] == 25.0


def test_extruder_on_tmc2208_remains_savable_after_removing_autotune_section(
        panel_module, built_panel, tmp_path, monkeypatch):
    driver = tmc.DRIVERS['2208']
    hearing = tmc.Hearing()
    # Config had driver_toff=5, while autotune_tmc ran live 1/4/5/3 during measurement.
    live_auto = tmc.Chopper(1, 4, 5, 3)
    stock = tmc.stock_chopper(driver, False)
    winner = tmc.Chopper(2, 4, 0, 3)
    comparison = [
        {'fields': live_auto.fields(), 'candidate': False, 'magnitudes': [900.0] * 4, 'clicks': [0] * 4},
        {'fields': stock.fields(), 'candidate': False, 'magnitudes': [850.0] * 4, 'clicks': [0] * 4},
        {'fields': winner.fields(), 'candidate': True, 'magnitudes': [500.0] * 4, 'clicks': [0] * 4},
    ]
    settings_during = {
        'printer': {'kinematics': 'corexy'},
        'extruder': {'rotation_distance': 22.67, 'min_extrude_temp': 170, 'microsteps': 16},
        'tmc2208 extruder': {'run_current': 0.6, 'microsteps': 16, 'interpolate': True, 'driver_toff': 5},
        'autotune_tmc extruder': {'motor': 'ldo-36sth20-1004ahg', 'tuning_goal': 'auto'},
    }
    state_path = tmp_path / 'extruder.json'
    monkeypatch.setattr(extruder, 'STATE', str(state_path))
    state = extruder.save_winner_state(
        '2208', winner, None, hearing, settings_during, 5.0, comparison,
        compared=live_auto.fields())

    # User removes [autotune_tmc extruder] and restarts Klipper, as autotune_advice instructs on TMC2208.
    settings_after_remove = {k: v for k, v in settings_during.items() if k != 'autotune_tmc extruder'}
    assert extruder.comparison_refusal(state, settings_after_remove) == ''

    # After saving winner registers into printer.cfg, KlipperScreen marks Extruder completed.
    monkeypatch.setattr(panel_module, 'REVIEW', tmp_path / 'review.json')
    cfg_saved = (
        '[printer]\nkinematics: corexy\n'
        '[extruder]\nrotation_distance: 22.67\nmicrosteps: 16\n'
        '[tmc2208 extruder]\nrun_current: 0.6\ninterpolate: True\n'
        'driver_TBL: 2\ndriver_TOFF: 4\ndriver_HSTRT: 0\ndriver_HEND: 3\n'
    )
    panel = built_panel(cfg_saved)
    assert panel.completed_extruder() is True


def test_updated_options_and_restore_handle_multiline_ini_values_without_orphan_lines():
    original = (
        '[tmc2209 stepper_x]\n'
        'uart_pin: P30\n'
        'driver_TOFF:\n'
        '    4\n'
        'run_current: 0.8\n'
    )
    before = analyze.option_lines(original, 'tmc2209 stepper_x', ['driver_TOFF'])
    assert analyze.option_values(before['driver_TOFF']) == ['4']

    edited = analyze.updated_options(original, 'tmc2209 stepper_x', {'driver_TOFF': '3'})
    parser = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))
    parser.read_string(edited)
    assert int(parser.get('tmc2209 stepper_x', 'driver_toff')) == 3

    restored = analyze.replaced_options(edited, 'tmc2209 stepper_x', before)
    parser2 = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))
    parser2.read_string(restored)
    assert int(parser2.get('tmc2209 stepper_x', 'driver_toff')) == 4


def test_restore_defaults_records_rollback_before_restart(tmp_path, monkeypatch):
    monkeypatch.setattr(dataset, 'RESULTS_HOME', tmp_path)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', tmp_path)
    files = {
        'printer.cfg': '[tmc2209 stepper_x]\nuart_pin: P30\nrun_current: 0.8\ndriver_TOFF: 4\n',
    }

    class RestartDisconnectMoonraker:
        def settings(self):
            return {'printer': {}, 'tmc2209 stepper_x': {'run_current': 0.8, 'driver_toff': 4}}

        def list_config_files(self):
            return list(files)

        def download_config(self, name, missing_ok=False):
            if name not in files:
                if missing_ok:
                    return None
                raise MoonrakerError('missing ' + name)
            return files[name]

        def upload_config(self, name, text):
            files[name] = text

        def delete_config(self, name):
            files.pop(name, None)

        def is_printing(self):
            return False

        def accepted_commands(self):
            return {'RESPOND'}

        def gcode(self, script):
            if script == 'RESTART':
                raise MoonrakerError('socket closed during restart')

    monkeypatch.setattr(analyze, 'Moonraker', lambda url: RestartDisconnectMoonraker())
    args = build_parser().parse_args(['restore', '--defaults', '--motor', 'A'])
    with pytest.raises(MoonrakerError):
        analyze.run_restore_config(args)
    assert analyze.last_restore('A') > 0.0


def test_recompute_catches_corrupt_zlib_and_verifies_raw_backed_winner(tmp_path, monkeypatch):
    combo = tmc.Chopper(2, 3, 5, 0)
    ds = Dataset.create(tmp_path / 'corrupt_ds', {
        'driver': '2209', 'axis': 'x', 'search': 'descent', 'speeds': [60], 'iterations': 1,
        'winner': combo.fields(),
    })
    for d in (1, -1):
        ds.append({'id': measurement_id(combo, 60, 0, d), 'kind': 'move', 'status': 'ok',
                   'direction': d, 'speed': 60, 'iteration': 0, 'raw': 'ok.csv.gz',
                   **combo.fields(), 'score': {}})
    # Missing precomputed score fails default require_winner_data, passes with recompute=True.
    with pytest.raises(SystemExit):
        analyze.require_winner_data(ds, ds.manifest())
    analyze.require_winner_data(ds, ds.manifest(), recompute=True)

    record = ds.records()[0]
    monkeypatch.setattr(ds, 'open_raw', lambda rec: (_ for _ in ()).throw(zlib.error('bad stream')))
    with pytest.raises(SystemExit, match='Cannot recompute'):
        analyze._recomputed_score(ds, record, ds.manifest(), None)
