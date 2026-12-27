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


@pytest.mark.parametrize('driver', ['2208', '2209'])
@pytest.mark.parametrize('bad_cfg', [
    'driver_TOFF: 0',
    'driver_HEND: 14',
    'driver_TOFF: 1\ndriver_TBL: 1',
])
def test_autotune_managed_extruder_skips_invalid_file_registers_and_blocks_later_uncompared_save(
        driver, bad_cfg, monkeypatch):
    from test_klipper_front import HOTEND
    require(SOURCES[-1])
    clean_hotend = HOTEND.replace('2209', driver).replace('uart_pin: P65', 'uart_pin: P65\n' + bad_cfg)
    managed_cfg = printer_cfg(extra=clean_hotend + '[autotune_tmc extruder]\nmotor: ldo-42sth48-2004ac\n')
    front = klipper_front.Front(SOURCES[-1], managed_cfg)
    key = 'tmc%s extruder' % driver
    live = tmc.Chopper(1, 4, 5, 3)
    front.run(tmc.set_fields_script('extruder', live.fields()))
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['extruder', 'SPEED=5', '--yes', 'ALLOW_AUTOTUNE=1',
                     'TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=2:4']) == 0
    executed = [tmc.baseline_chopper(m['chips'][key]) for m in front.moves]
    assert executed and not [c for c in executed if tmc.validate(c, tmc.DRIVERS[driver])]
    assert tmc.baseline_chopper(front.chips[key].chopper()) == live
    assert front.printer.objects['extruder'].target_temp == 0


def test_tmc2208_refuses_saving_after_autotune_removal_when_configured_registers_were_invalid(
        monkeypatch):
    from test_klipper_front import HOTEND
    require(SOURCES[-1])
    clean_hotend = HOTEND.replace('2209', '2208').replace(
        'uart_pin: P65', 'uart_pin: P65\ndriver_TOFF: 1\ndriver_TBL: 1')
    clean_cfg = printer_cfg(extra=clean_hotend)
    front = klipper_front.Front(SOURCES[-1], clean_cfg + '[autotune_tmc extruder]\nmotor: ldo-42sth48-2004ac\n')
    key = 'tmc2208 extruder'
    live = tmc.Chopper(1, 4, 5, 3)
    candidate = tmc.Chopper(2, 4, 0, 3)
    scores = {live: 900.0, candidate: 450.0, tmc.DRIVERS['2208'].default: 700.0}
    front.run(tmc.set_fields_script('extruder', live.fields()))
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setattr(extruder, 'measure',
                        lambda hw, speed, min_temp: (scores.get(tmc.baseline_chopper(front.chips[key].chopper()), 950.0), 0))
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['extruder', 'SPEED=5', '--yes', 'ALLOW_AUTOTUNE=1',
                     'TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=3']) == 0
    assert extruder.load_winner_state()['fields'] == candidate.fields()

    mk = klipper_front.FrontMoonraker(SOURCES[-1], clean_cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    for cmd in (['save', 'MOTOR=E'], ['extruder', 'SAVE_LAST=1']):
        with pytest.raises(SystemExit, match='not compared'):
            cli.main(cmd)
    assert not mk.uploads and not mk.restarts


@pytest.mark.parametrize('mode', ['BACKUP=1', 'ALL=1'])
def test_restore_backup_and_all_roundtrip_duplicate_option_lines(mode, monkeypatch):
    from chopper_autotune import history
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 4\ndriver_TOFF: 5')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert mk.settings()['tmc2209 stepper_x']['driver_toff'] == 5
    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    assert mk.settings()['tmc2209 stepper_x']['driver_toff'] == 3
    assert cli.main(['restore', mode]) == 0
    if mode == 'ALL=1':
        code = dataset.load_json(history.preview_path())['id']
        assert cli.main(['restore', mode, 'REVIEW=' + code]) == 0
    assert mk.settings()['tmc2209 stepper_x']['driver_toff'] == 5
    assert 'driver_TOFF: 4\ndriver_TOFF: 5' in mk.files['printer.cfg']


def test_restore_defaults_preserves_literal_backslash_include_without_touching_slash_path(
        monkeypatch, tmp_path):
    from test_klipper_contract import DiskMoonraker, read_main_config
    require('klipper-v0.13.0')
    root = tmp_path / 'cfg'
    (root / 'sections').mkdir(parents=True)
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    s = cfg.index('[tmc2209 stepper_x]')
    e = cfg.index('[tmc2209 stepper_y]')
    (root / 'printer.cfg').write_text(cfg[:s] + r'[include sections\motor.cfg]' + '\n' + cfg[e:])
    (root / r'sections\motor.cfg').write_text(cfg[s:e])
    inactive = '[tmc5160 stepper_x]\ncs_pin: P44\nrun_current: 1.0\nsense_resistor: 0.110\ndriver_TOFF: 6\n'
    (root / 'sections/motor.cfg').write_text(inactive)

    before = read_main_config('klipper-v0.13.0', str(root / 'printer.cfg'), monkeypatch)
    mk = DiskMoonraker(root)
    mk.settings = lambda: {sec: dict(before.items(sec)) for sec in before.sections()}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(SystemExit, match='invalid config filename'):
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert not mk.scripts
    assert (root / 'sections/motor.cfg').read_text() == inactive


def test_restore_defaults_with_double_star_include_leaves_klipper_inactive_parent_file_untouched(
        monkeypatch, tmp_path):
    from test_klipper_contract import DiskMoonraker, read_main_config
    require('klipper-v0.13.0')
    root = tmp_path / 'cfg'
    (root / 'sections' / 'gantry').mkdir(parents=True)
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    s = cfg.index('[tmc2209 stepper_x]')
    e = cfg.index('[tmc2209 stepper_y]')
    (root / 'printer.cfg').write_text(cfg[:s] + '[include sections/**/*.cfg]\n' + cfg[e:])
    (root / 'sections/gantry/motor.cfg').write_text(cfg[s:e])
    inactive = '[tmc5160 stepper_x]\ncs_pin: P44\nrun_current: 1.0\nsense_resistor: 0.110\ndriver_TOFF: 6\n'
    (root / 'sections/motor.cfg').write_text(inactive)

    before = read_main_config('klipper-v0.13.0', str(root / 'printer.cfg'), monkeypatch)
    mk = DiskMoonraker(root)
    mk.settings = lambda: {sec: dict(before.items(sec)) for sec in before.sections()}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(SystemExit, match=r'\*\*'):
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert not mk.scripts
    assert (root / 'sections/motor.cfg').read_text() == inactive


def test_readonly_tune_with_parent_traversal_include_completes_while_autosave_refuses_upfront(
        monkeypatch):
    from chopper_autotune import tune
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    s = cfg.index('[tmc2209 stepper_x]')
    e = cfg.index('[tmc2209 stepper_y]')
    mk.files['printer.cfg'] = cfg[:s] + '[include parts/group.cfg]\n' + cfg[e:]
    mk.files['parts/group.cfg'] = '[include ../drivers.cfg]\n'
    mk.files['drivers.cfg'] = cfg[s:e]
    front = mk.front
    front.vibration = lambda move: 500.0 if move['chips']['tmc2209 stepper_x']['toff'] == 3 else 900.0
    monkeypatch.setattr(tune, 'Klippy', lambda path: front)
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(tune, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(SystemExit, match=r'\.\.'):
        cli.main(['tune', 'MOTOR=A', 'SPEED=58', 'RAW=0', 'SAVE=1',
                  'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0'])
    assert front.moves == [] and front.homings == []

    assert cli.main(['tune', 'MOTOR=A', 'SPEED=58', 'RAW=0',
                     'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0']) == 0
    assert front.moves and len(front.homings) == 2
    assert not mk.uploads and not mk.restarts


@pytest.mark.parametrize('driver,expected_max,expected_word', [
    ('2209', 5, 'up to five settings'),
    ('2208', 6, 'up to six settings'),
])
def test_autotune_managed_extruder_includes_extra_configured_set_only_on_tmc2208_and_matches_plan_count(
        driver, expected_max, expected_word, monkeypatch, capsys):
    from test_klipper_front import HOTEND
    require(SOURCES[-1])
    clean_hotend = HOTEND.replace('2209', driver).replace('uart_pin: P65', 'uart_pin: P65\ndriver_TOFF: 5')
    managed_cfg = printer_cfg(extra=clean_hotend + '[autotune_tmc extruder]\nmotor: ldo-42sth48-2004ac\n')
    front = klipper_front.Front(SOURCES[-1], managed_cfg)
    key = 'tmc%s extruder' % driver
    live = tmc.Chopper(1, 4, 5, 3)
    front.run(tmc.set_fields_script('extruder', live.fields()))
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['extruder', 'SPEED=5', '--yes', 'ALLOW_AUTOTUNE=1',
                     'TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=2:4']) == 0
    out = capsys.readouterr().out
    assert expected_word in out
    assert len(extruder.load_winner_state()['comparison']) == expected_max


def test_extruder_refuses_invalid_live_registers_before_feeding_filament(monkeypatch):
    from test_klipper_front import HOTEND
    require(SOURCES[-1])
    managed_cfg = printer_cfg(extra=HOTEND + '[autotune_tmc extruder]\nmotor: ldo-42sth48-2004ac\n')
    front = klipper_front.Front(SOURCES[-1], managed_cfg)
    front.run(tmc.set_fields_script('extruder', {'tbl': 1, 'toff': 1, 'hstrt': 5, 'hend': 0}))
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(collect.RunStopped, match='toff=1 requires tbl >= 2'):
        cli.main(['extruder', 'SPEED=5', '--yes', 'ALLOW_AUTOTUNE=1',
                  'TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=2:4'])
    assert front.moves == []
    assert front.printer.objects['extruder'].target_temp == 0


def test_backslash_target_rejected_before_any_upload_preserving_previous_backup_rollback(
        monkeypatch, tmp_path):
    import io
    from chopper_autotune import moonraker
    from test_klipper_contract import DiskMoonraker, read_main_config
    require('klipper-v0.13.0')
    cfg = (printer_cfg(driver='2209')
           .replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
           .replace('uart_pin: P31', 'uart_pin: P31\ndriver_TOFF: 5'))
    root = tmp_path / 'cfg'
    root.mkdir()
    s, e = cfg.index('[tmc2209 stepper_y]'), cfg.index('[adxl345]')
    (root / r'motors\y.cfg').write_text(cfg[s:e])
    (root / 'printer.cfg').write_text(cfg[:s] + '[include motors\\y.cfg]\n' + cfg[e:])
    before = read_main_config('klipper-v0.13.0', str(root / 'printer.cfg'), monkeypatch)
    mk = DiskMoonraker(root)
    mk.settings = lambda: {sec: dict(before.items(sec)) for sec in before.sections()}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(moonraker.urllib.request, 'urlopen', lambda *a, **kw: io.BytesIO())
    real_client = moonraker.Moonraker('http://fake.invalid')
    uploads = []

    def upload(name, content):
        real_client.upload_config(name, content)
        uploads.append(name)
        return DiskMoonraker.upload_config(mk, name, content)

    mk.upload_config = upload
    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    uploads.clear()
    with pytest.raises((moonraker.MoonrakerError, SystemExit)):
        cli.main(['restore', 'MOTOR=AB', 'DEFAULTS=1'])
    assert uploads == []
    assert cli.main(['restore', 'BACKUP=1']) == 0
    after = read_main_config('klipper-v0.13.0', str(root / 'printer.cfg'), monkeypatch)
    assert after.getint('tmc2209 stepper_x', 'driver_TOFF') == 5


def test_pending_double_star_include_edit_refuses_before_touching_inactive_file(
        monkeypatch, tmp_path):
    from test_klipper_contract import DiskMoonraker
    require('klipper-v0.13.0')
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    cfg = cfg[:cfg.index('[adxl345]')]
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    s, e = cfg.index('[tmc2209 stepper_x]'), cfg.index('[tmc2209 stepper_y]')
    inactive = root / 'motors' / 'x.cfg'
    inactive.write_text(cfg[s:e])
    front = klipper_front.Front('klipper-v0.13.0', cfg)
    loaded = {}
    for (sec, opt), val in front.tracking.items():
        loaded.setdefault(sec, {})[opt] = val
    (root / 'printer.cfg').write_text(cfg[:s] + '[include motors/**/*.cfg]\n' + cfg[e:])
    mk = DiskMoonraker(root)
    mk.settings = lambda: loaded
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(SystemExit):
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert inactive.read_text() == cfg[s:e]
    assert 'RESTART' not in mk.scripts


def test_trailing_slash_in_include_glob_matches_no_regular_files(monkeypatch, tmp_path):
    from test_klipper_contract import DiskMoonraker
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors' / 'unused').mkdir(parents=True)
    inactive = root / 'motors' / 'unused' / 'x.cfg'
    inactive_text = '[tmc5160 stepper_x]\ncs_pin: P44\nrun_current: 1.0\nsense_resistor: 0.110\ndriver_TOFF: 6\n'
    inactive.write_text(inactive_text)
    (root / 'printer.cfg').write_text('[include motors/**/*.cfg/]\n' + cfg)
    mk = DiskMoonraker(root)
    mk.settings = klipper_front.FrontMoonraker(SOURCES[-1], cfg).settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    assert inactive.read_text() == inactive_text


def test_readonly_tune_completes_when_inactive_double_star_file_has_parse_error(monkeypatch):
    from types import SimpleNamespace
    from chopper_autotune import tune
    require('klipper-v0.13.0')
    cfg = printer_cfg(driver='2209')
    mk = klipper_front.FrontMoonraker('klipper-v0.13.0', cfg)
    s, e = cfg.index('[tmc2209 stepper_x]'), cfg.index('[tmc2209 stepper_y]')
    mk.files['printer.cfg'] = cfg[:s] + '[include parts/**/*.cfg]\n' + cfg[e:]
    mk.files['parts/live/drivers.cfg'] = cfg[s:e]
    mk.files['parts/unused.cfg'] = '[tmc2209 stepper_x]\nunfinished'
    front = mk.front
    front.vibration = lambda move: 500.0 if move['chips']['tmc2209 stepper_x']['toff'] == 3 else 900.0
    monkeypatch.setattr(tune, 'Klippy', lambda path: SimpleNamespace(connect=front.connect))
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(tune, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['tune', 'MOTOR=A', 'SPEED=58', 'RAW=0',
                     'TBL=2:2', 'TOFF=3:4', 'HSTRT=5:5', 'HEND=0:0']) == 0
    assert front.moves and len(front.homings) == 2 and not mk.uploads


@pytest.mark.parametrize('mode', ['BACKUP=1', 'ALL=1'])
@pytest.mark.parametrize('entries', [
    'driver_TOFF: 4 ; first value\n# note\nDRIVER_TOFF = 5 # last value',
    'driver_TOFF: 4 ; first value\n# note\nDRIVER_TOFF =\n  ; last value\n  5',
    'driver_TOFF:\n  4 ; first value\n# note\nDRIVER_TOFF =\n  ; last value\n  5',
])
def test_restore_duplicate_multiline_and_inline_comments_without_duplicating_last_note(
        mode, entries, monkeypatch):
    from chopper_autotune import history
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\n' + entries)
    sec_end = cfg.index('[tmc2209 stepper_x]') + len('[tmc2209 stepper_x]')
    nxt = cfg.index('[tmc2209 stepper_y]')
    cfg = cfg[:sec_end] + cfg[sec_end:nxt].rstrip().replace('\n', '\n  ') + '\n' + cfg[nxt:]
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    assert cli.main(['restore', mode]) == 0
    if mode == 'ALL=1':
        code = dataset.load_json(history.preview_path())['id']
        assert cli.main(['restore', mode, 'REVIEW=' + code]) == 0
    restored = mk.files['printer.cfg']
    for marker in ('first value', 'last value', '# note'):
        assert restored.count(marker) == cfg.count(marker)


@pytest.mark.parametrize('demo', [False, True])
def test_extruder_and_demo_send_zero_tmc_writes_when_live_autotune_registers_are_invalid(
        demo, monkeypatch):
    from test_klipper_front import HOTEND
    require(SOURCES[-1])
    managed_cfg = printer_cfg(extra=HOTEND + '[autotune_tmc extruder]\nmotor: ldo-42sth48-2004ac\n')
    front = klipper_front.Front(SOURCES[-1], managed_cfg)
    front.run(tmc.set_fields_script(
        'extruder', {'tbl': 1, 'toff': 1, 'hstrt': 5, 'hend': 0, 'en_spreadcycle': 0}))
    front.scripts.clear()
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    with pytest.raises(collect.RunStopped, match='toff=1 requires tbl >= 2'):
        cli.main(['extruder', 'SPEED=5', '--yes']
                 + (['DEMO=1'] if demo else ['ALLOW_AUTOTUNE=1', 'TBL=2', 'TOFF=4', 'HSTRT=0', 'HEND=2:4']))
    assert front.moves == [] and front.printer.objects['extruder'].target_temp == 0
    assert not [s for s in front.scripts if 'SET_TMC_FIELD' in s]


def _install_validated_disk_moonraker(source, file, monkeypatch):
    import io
    from chopper_autotune import moonraker
    from test_klipper_contract import DiskMoonraker, read_main_config
    parsed = read_main_config(source, str(file), monkeypatch)
    mk = DiskMoonraker(file.parent)
    mk.settings = lambda: {s: dict(parsed.items(s)) for s in parsed.sections()}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    monkeypatch.setattr(moonraker.urllib.request, 'urlopen', lambda *a, **kw: io.BytesIO())
    validator = moonraker.Moonraker('http://fake.invalid')
    mk.uploads = []

    def upload(name, content):
        validator.upload_config(name, content)
        mk.uploads.append(name)
        return DiskMoonraker.upload_config(mk, name, content)

    mk.upload_config = upload
    return mk


def test_directory_dot_include_glob_matches_no_regular_files(monkeypatch, tmp_path):
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    inactive = root / 'motors' / 'unused.cfg'
    inactive_text = '[tmc5160 stepper_x]\ncs_pin: P44\nrun_current: 1.0\nsense_resistor: 0.110\ndriver_TOFF: 6\n'
    inactive.write_text(inactive_text)
    file = root / 'printer.cfg'
    file.write_text('[include motors/*.cfg/.]\n' + cfg)
    mk = _install_validated_disk_moonraker(SOURCES[-1], file, monkeypatch)
    assert 'tmc5160 stepper_x' not in mk.settings()

    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    assert inactive.read_text() == inactive_text


def test_direct_include_of_legacy_backup_refuses_migration_before_breaking_startup(
        monkeypatch, tmp_path):
    from test_klipper_contract import read_main_config
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    file = root / 'printer.cfg'
    old = root / 'motors' / 'x.chopper-backup.cfg'
    x = root / 'motors' / 'x.cfg'
    pos = cfg.index('[tmc2209 stepper_x]')
    end = cfg.index('[tmc2209 stepper_y]')
    x.write_text(cfg[pos:end])
    old.write_text(x.read_text().replace('driver_TOFF: 5', 'driver_TOFF: 4'))
    file.write_text(cfg[:pos] + '[include motors/x.cfg]\n[include motors/x.chopper-backup.cfg]\n' + cfg[end:])
    mk = _install_validated_disk_moonraker(SOURCES[-1], file, monkeypatch)

    with pytest.raises(SystemExit, match='chopper-backup'):
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert not mk.uploads and 'RESTART' not in mk.scripts and old.exists()
    after = read_main_config(SOURCES[-1], str(file), monkeypatch)
    assert after.getint('tmc2209 stepper_x', 'driver_TOFF') == 4


def test_defaults_validates_all_target_files_before_migrating_legacy_copies(monkeypatch, tmp_path):
    from test_klipper_contract import read_main_config
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    cfg = cfg.replace('uart_pin: P31', 'uart_pin: P31\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    file = root / 'printer.cfg'
    old = root / 'motors' / 'x.chopper-backup.cfg'
    x = root / 'motors' / 'x.cfg'
    y = root / r'axis\y.cfg'
    ix, iy, end = [cfg.index(s) for s in ('[tmc2209 stepper_x]', '[tmc2209 stepper_y]', '[adxl345]')]
    x.write_text(cfg[ix:iy])
    old.write_text(x.read_text().replace('driver_TOFF: 5', 'driver_TOFF: 4'))
    y.write_text(cfg[iy:end])
    file.write_text(cfg[:ix] + '[include motors/*.cfg]\n[include ' + y.name + ']\n' + cfg[end:])
    mk = _install_validated_disk_moonraker(SOURCES[-1], file, monkeypatch)

    with pytest.raises(SystemExit):
        cli.main(['restore', 'MOTOR=AB', 'DEFAULTS=1'])
    assert not mk.uploads and 'RESTART' not in mk.scripts and old.exists()
    after = read_main_config(SOURCES[-1], str(file), monkeypatch)
    assert after.getint('tmc2209 stepper_x', 'driver_TOFF') == 4


def test_whole_file_recovery_validates_every_target_path_before_first_upload(monkeypatch, tmp_path):
    import re
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    root.mkdir()
    file = root / 'printer.cfg'
    file.write_text(cfg)
    backup = root / analyze.backup_name('printer.cfg')
    backup.parent.mkdir(parents=True)
    backup.write_text(cfg.replace('driver_TOFF: 5', 'driver_TOFF: 4'))
    (root / analyze.backup_name(r'z\legacy.cfg')).write_text('[pause_resume]\n')
    mk = _install_validated_disk_moonraker(SOURCES[-1], file, monkeypatch)

    with pytest.raises(SystemExit) as preview_exc:
        cli.main(['restore', 'BACKUP=1'])
    code = re.search(r'WHOLE_FILES=[0-9a-f]+', str(preview_exc.value))
    if code is not None:
        with pytest.raises(SystemExit):
            cli.main(['restore', 'BACKUP=1', code[0]])
    assert not mk.uploads and 'RESTART' not in mk.scripts
    assert file.read_text() == cfg


@pytest.mark.parametrize('second', ['defaults', 'save', 'save_with_later_note'])
def test_undo_all_after_multiple_saves_restores_spilled_comments_once_and_keeps_later_notes(
        monkeypatch, second):
    from chopper_autotune import history
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace(
        'uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 4 ; v1\n# owner note\ndriver_TOFF: 5 ; v2')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    if second == 'defaults':
        assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    else:
        if second == 'save_with_later_note':
            mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(
                'uart_pin: P30', 'uart_pin: P30\n# added later', 1)
        analyze.run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(2, 6, 5, 0))])

    assert cli.main(['restore', 'ALL=1']) == 0
    code = dataset.load_json(history.preview_path())['id']
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + code]) == 0
    assert mk.settings()['tmc2209 stepper_x']['driver_toff'] == 5
    actual = mk.files['printer.cfg']
    for note in ('; v1', '; v2', '# owner note'):
        assert actual.count(note) == 1
    if second == 'save_with_later_note':
        assert actual.count('# added later') == 1


@pytest.mark.parametrize('scenario', ['extruder_demo_hyst', 'extruder_short_toff', 'boundary_pairs'])
def test_chopconf_transitions_keep_every_intermediate_write_valid_in_both_directions(
        monkeypatch, scenario):
    from dataclasses import replace
    from chopper_autotune import extruder
    from test_klipper_front import HOTEND
    require(SOURCES[-1])

    if scenario == 'boundary_pairs':
        for drv_name, pairs in [
            ('2209', [(tmc.Chopper(2, 3, 0, 15), tmc.Chopper(2, 3, 7, 11)),
                      (tmc.Chopper(1, 4, 3, 3), tmc.Chopper(2, 1, 3, 3))]),
            ('2660', [(tmc.Chopper(2, 4, 2, 13), tmc.Chopper(2, 4, 7, 8)),
                      (tmc.Chopper(0, 2, 0, 15), tmc.Chopper(2, 1, 6, 9))]),
        ]:
            front = klipper_front.Front(SOURCES[-1], printer_cfg(driver=drv_name))
            driver = tmc.DRIVERS[drv_name]
            chip = front.chips['tmc%s stepper_x' % drv_name]
            for left, right in pairs:
                for target in (left, right, left):
                    chip.writes.clear()
                    assert front.run(tmc.set_fields_script('stepper_x', target.fields())) is None
                    assert tmc.baseline_chopper(chip.chopper(), default=driver.default) == replace(
                        target, tpfd=driver.default.tpfd if driver.has_tpfd else None)
                    decoded = [
                        tmc.Chopper(**{f: chip.fields.get_field(f, val, reg) for f in tmc.COMMON_FIELDS})
                        for reg, val in chip.writes if reg == 'CHOPCONF'
                    ]
                    assert decoded
                    assert not [c for c in decoded if tmc.validate(c, driver) is not None]
        return

    initial = 'driver_HSTRT: 0\ndriver_HEND: 14' if scenario == 'extruder_demo_hyst' else 'driver_TOFF: 1'
    hotend = HOTEND.replace('uart_pin: P65', 'uart_pin: P65\n' + initial)
    front = klipper_front.Front(SOURCES[-1], printer_cfg(extra=hotend))
    chip = front.chips['tmc2209 extruder']
    driver = tmc.DRIVERS['2209']
    start = chip.chopper()
    chip.writes.clear()
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: front)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    argv = ['extruder', 'SPEED=5', '--yes'] + (['DEMO=1'] if scenario == 'extruder_demo_hyst' else [])
    assert cli.main(argv) == 0
    assert chip.chopper() == start
    decoded = [
        tmc.Chopper(**{f: chip.fields.get_field(f, val, reg) for f in tmc.COMMON_FIELDS})
        for reg, val in chip.writes if reg == 'CHOPCONF'
    ]
    assert decoded and not [c for c in decoded if tmc.validate(c, driver) is not None]


def _load_disk_front(source, file, monkeypatch):
    import io
    from test_klipper_contract import read_main_config
    parsed = read_main_config(source, str(file), monkeypatch)
    buf = io.StringIO()
    parsed.write(buf)
    return klipper_front.FrontMoonraker(source, buf.getvalue())


@pytest.mark.parametrize('mode', [
    'absolute_direct',
    'absolute_indirect',
    'restored_backup_direct',
    'restored_backup_nested',
])
def test_legacy_backup_migration_refuses_unresolved_or_restored_direct_includes(
        mode, monkeypatch, tmp_path):
    import re
    source = SOURCES[-1]
    require(source)
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    file = root / 'printer.cfg'
    old = root / 'motors' / 'x.chopper-backup.cfg'
    x = root / 'motors' / 'x.cfg'
    pos = cfg.index('[tmc2209 stepper_x]')
    end = cfg.index('[tmc2209 stepper_y]')
    x.write_text(cfg[pos:end])
    old.write_text(x.read_text().replace('driver_TOFF: 5', 'driver_TOFF: 4'))

    if mode == 'absolute_direct':
        spec = '[include motors/x.cfg]\n[include %s]\n' % old
    elif mode == 'absolute_indirect':
        alias = root / 'sub.cfg'
        alias.write_text('[include motors/x.chopper-backup.cfg]\n')
        spec = '[include motors/x.cfg]\n[include %s]\n' % alias
    elif mode == 'restored_backup_direct':
        archived = cfg[:pos] + '[include motors/x.cfg]\n[include motors/x.chopper-backup.cfg]\n' + cfg[end:]
        (root / 'printer.chopper-backup.cfg').write_text(archived)
        spec = '[include motors/*.cfg]\n'
    else:
        (root / 'sub.cfg').write_text('[include motors/x.cfg]\n[include motors/x.chopper-backup.cfg]\n')
        archived = cfg[:pos] + '[include sub.cfg]\n' + cfg[end:]
        (root / 'printer.chopper-backup.cfg').write_text(archived)
        spec = '[include motors/*.cfg]\n'

    file.write_text(cfg[:pos] + spec + cfg[end:])
    mk = _install_validated_disk_moonraker(source, file, monkeypatch)
    mk.settings = _load_disk_front(source, file, monkeypatch).settings
    assert int(mk.settings()['tmc2209 stepper_x']['driver_toff']) == 4

    with pytest.raises(SystemExit) as exc:
        if mode.startswith('restored_backup'):
            try:
                cli.main(['restore', 'BACKUP=1'])
            except SystemExit as preview_exc:
                token = re.search(r'WHOLE_FILES=[0-9a-f]+', str(preview_exc))
                if token is None:
                    raise
                cli.main(['restore', 'BACKUP=1', token[0]])
        else:
            cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert 'include' in str(exc.value).lower()
    assert not mk.uploads and old.exists() and 'RESTART' not in mk.scripts
    assert _load_disk_front(source, file, monkeypatch).settings()['tmc2209 stepper_x']['driver_toff'] == 4


def test_legacy_backup_migration_refuses_dropping_sole_required_option_and_keeps_copy(
        monkeypatch, tmp_path):
    source = SOURCES[-1]
    require(source)
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    (root / 'motors').mkdir(parents=True)
    file = root / 'printer.cfg'
    old = root / 'motors' / 'x.chopper-backup.cfg'
    x = root / 'motors' / 'x.cfg'
    pos = cfg.index('[tmc2209 stepper_x]')
    end = cfg.index('[tmc2209 stepper_y]')
    x.write_text(cfg[pos:end].replace('run_current:', '#run_current:'))
    old.write_text(cfg[pos:end].replace('driver_TOFF: 5', 'driver_TOFF: 4'))
    file.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])

    mk = _install_validated_disk_moonraker(source, file, monkeypatch)
    mk.settings = _load_disk_front(source, file, monkeypatch).settings
    assert mk.settings()['tmc2209 stepper_x']['run_current'] == 0.8

    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    assert 'run_current' in str(exc.value) and 'motors/x.chopper-backup.cfg' in str(exc.value)
    assert not mk.uploads and old.exists() and 'RESTART' not in mk.scripts
    assert _load_disk_front(source, file, monkeypatch).settings()['tmc2209 stepper_x']['run_current'] == 0.8


@pytest.mark.parametrize('undo_mode', ['BACKUP=1', 'ALL=1'])
def test_rollback_preserves_matching_owner_comment_on_unrelated_option(undo_mode, monkeypatch):
    from chopper_autotune import history
    require(SOURCES[-1])
    cfg = printer_cfg(driver='2209').replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5 # stock')
    mk = klipper_front.FrontMoonraker(SOURCES[-1], cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
    edited = mk.files['printer.cfg'].replace('driver_TOFF: 3 # stock', 'driver_TOFF: 3 # testing')
    edited = edited.replace('uart_pin: P30\n', 'uart_pin: P30\n# stock\n')
    mk.files['printer.cfg'] = edited

    assert cli.main(['restore', undo_mode]) == 0
    if undo_mode == 'ALL=1':
        code = dataset.load_json(history.preview_path())['id']
        assert cli.main(['restore', 'ALL=1', 'REVIEW=' + code]) == 0

    assert mk.settings()['tmc2209 stepper_x']['driver_toff'] == 5
    actual = mk.files['printer.cfg']
    assert 'driver_TOFF: 5 # stock' in actual and '# testing' in actual
    assert 'uart_pin: P30\n# stock\n' in actual


@pytest.mark.parametrize('twins,pending_restart,entrypoint', [
    (False, False, 'save'),
    (True, False, 'save'),
    (False, True, 'save'),
    (True, True, 'analyze_save'),
])
def test_save_refuses_fixed_tpfd_winner_after_loaded_or_pending_tpfd_change_without_resetting_tpfd(
        twins, pending_restart, entrypoint, monkeypatch, tmp_path):
    from test_klipper_front import awd_cfg, run_tool
    source = SOURCES[-1]
    require(source)
    target = 'stepper_x1' if twins else 'stepper_x'
    section = 'tmc5160 ' + target
    cfg = awd_cfg('voron-5160') if twins else printer_cfg(driver='5160')
    updated = cfg.replace('[' + section + ']', '[' + section + ']\ndriver_TPFD: 6')
    run_dir = tmp_path / 'runs' / '20261223_160000_x'

    front = klipper_front.Front(source, cfg)
    vib = lambda move: 200.0 if move['chips'][section]['hend'] == 4 else 800.0
    if twins:
        front.head_vibration = vib
    else:
        front.vibration = vib
    status, _ = run_tool(front, collect.collect, [
        'collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(run_dir), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert status == 0
    assert dataset.Dataset.open(run_dir).manifest()['winner']['hend'] == 4

    mk = klipper_front.FrontMoonraker(source, cfg if pending_restart else updated)
    if pending_restart:
        mk.files['printer.cfg'] = updated
    before_text = mk.files['printer.cfg']
    before_chip_tpfd = mk.front.chips[section].chopper()['tpfd']

    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (run_dir.parent,))
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    cmd = (['save', 'MOTOR=A'] if entrypoint == 'save'
           else ['analyze', 'DATASET=' + str(run_dir), 'SAVE=1', 'NO_HTML=1'])
    with pytest.raises(SystemExit) as exc:
        cli.main(cmd)
    assert exc.value.code != 0 and 'TPFD' in str(exc.value).upper()
    assert not mk.uploads and mk.restarts == 0
    assert mk.files['printer.cfg'] == before_text
    assert mk.front.chips[section].chopper()['tpfd'] == before_chip_tpfd


@pytest.mark.parametrize('action', ['save', 'preview', 'analyze', 'partial_ab'])
def test_rejected_save_keeps_legacy_backup_files_next_boot_and_review_token(
        action, monkeypatch, tmp_path):
    import io
    from chopper_autotune import review
    from test_klipper_contract import read_main_config
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    require(source)
    cfg = printer_cfg(driver='5160')
    files = tmp_path / 'cfg'
    (files / 'motors').mkdir(parents=True)
    main_cfg = files / 'printer.cfg'
    legacy = files / 'motors' / 'x.chopper-backup.cfg'
    current_x = files / 'motors' / 'x.cfg'
    section_x = 'tmc5160 stepper_x'
    pos = cfg.index('[' + section_x + ']')
    end = cfg.index('[tmc5160 stepper_y]')
    tmc_x = cfg[pos:end]

    if action == 'partial_ab':
        current_x.write_text(tmc_x.replace('cs_pin:', 'driver_TPFD: 6\ncs_pin:'))
        main_cfg.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])
    else:
        current_x.write_text(tmc_x.replace('cs_pin:', 'driver_TPFD: 6\ncs_pin:'))
        legacy.write_text(tmc_x.replace('cs_pin:', 'driver_TPFD: 4\ncs_pin:'))
        main_cfg.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])

    def load_boot():
        parsed = read_main_config(source, str(main_cfg), monkeypatch)
        buf = io.StringIO()
        parsed.write(buf)
        return klipper_front.Front(source, buf.getvalue())

    collect_front = klipper_front.Front(source, cfg) if action == 'partial_ab' else load_boot()
    collect_front.vibration = lambda move: 200 if move['chips'][section_x]['hend'] == 3 else 800
    root_x = tmp_path / 'runs' / '20261224_010000_x'
    code, _ = run_tool(collect_front, collect.collect, [
        'collect', '--axis', 'x', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(root_x), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert code == 0
    assert_clean(collect_front)

    if action == 'partial_ab':
        collect_front.vibration = lambda move: 200 if move['chips']['tmc5160 stepper_y']['hend'] == 4 else 800
        root_y = tmp_path / 'runs' / '20261224_010001_y'
        code_y, _ = run_tool(collect_front, collect.collect, [
            'collect', '--axis', 'y', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(root_y), '--yes', '--no-raw',
            '--validate', '1', '--search', 'grid'])
        assert code_y == 0

    boot_front = load_boot()
    mk = _install_validated_disk_moonraker(source, main_cfg, monkeypatch)
    mk.settings = lambda: boot_front.status({'configfile': ['settings']})['configfile']['settings']
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (root_x.parent,))
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    if action != 'partial_ab':
        pending_review = {'id': 'keep-token-123456', 'kind': 'current', 'motors': 'B'}
        review.store(pending_review)
        before_files = {name: mk.download_config(name) for name in mk.list_config_files()}
        cmds = {
            'save': ['save', 'MOTOR=A'],
            'preview': ['save', 'MOTOR=A', 'DRY_RUN=1'],
            'analyze': ['analyze', 'DATASET=' + str(root_x), 'SAVE=1', 'NO_HTML=1'],
        }
        with pytest.raises(SystemExit) as exc:
            cli.main(cmds[action])
        assert 'TPFD' in str(exc.value).upper()
        after_files = {name: mk.download_config(name) for name in mk.list_config_files()}
        assert before_files == after_files and 'RESTART' not in mk.scripts
        assert load_boot().chips[section_x].chopper()['tpfd'] == 4
        assert dataset.load_json(review.path()) == pending_review
    else:
        assert cli.main(['save', 'MOTOR=AB']) == 0
        assert 'RESTART' in mk.scripts
        reloaded = load_boot()
        assert reloaded.chips['tmc5160 stepper_x'].chopper()['tpfd'] == 6
        assert reloaded.chips['tmc5160 stepper_y'].chopper()['hend'] == 4


@pytest.mark.parametrize('mode', [
    'same', 'equivalent', 'missing', 'nested', 'invalid', 'changed', 'intentional_current_save',
])
def test_migration_compares_effective_current_and_allows_intentional_current_save(
        mode, monkeypatch, tmp_path, capsys):
    from chopper_autotune import current as current_mod, review

    source = SOURCES[-1]
    require(source)
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 5')
    root = tmp_path / 'cfg'
    motors_dir = root / 'motors'
    motors_dir.mkdir(parents=True)
    main_cfg = root / 'printer.cfg'
    x_cfg = motors_dir / 'x.cfg'
    old_cfg = motors_dir / 'x.chopper-backup.cfg'
    pos = cfg.index('[tmc2209 stepper_x]')
    end = cfg.index('[tmc2209 stepper_y]')
    section = cfg[pos:end]
    saved = section if mode == 'intentional_current_save' else section.replace('driver_TOFF: 5', 'driver_TOFF: 4')

    if mode in ('missing', 'nested'):
        section = section.replace('run_current: 0.8\n', '')
    replacements = {
        'invalid': '0,8',
        'changed': '1.6',
        'equivalent': '0.80',
        'intentional_current_save': '0.80',
    }
    if mode in replacements:
        section = section.replace('run_current: 0.8', 'run_current: ' + replacements[mode])
    if mode == 'nested':
        (motors_dir / 'base').mkdir()
        (motors_dir / 'base' / 'current.cfg').write_text('[tmc2209 stepper_x]\nrun_current: 0.8\n')
        saved = '[include base/current.cfg]\n' + saved.replace('run_current: 0.8\n', '')

    old_cfg.write_text(saved)
    x_cfg.write_text(section)
    main_cfg.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])
    mk = _install_validated_disk_moonraker(source, main_cfg, monkeypatch)
    mk.settings = _load_disk_front(source, main_cfg, monkeypatch).settings
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    assert mk.settings()['tmc2209 stepper_x']['run_current'] == 0.8

    if mode == 'intentional_current_save':
        result = {'A': {'threshold': 0.31, 'recommended': 0.62, 'margin': 2.0}}
        dataset.save_json(current_mod.STATE, result)
        save_cmd = review.publish_measurement('current', mk.settings(), 'A', result,
                                              ['A run_current 0.8 A -> 0.62 A'])
        token = next(part.split('=', 1)[1] for part in save_cmd.split() if part.startswith('REVIEW='))
        assert cli.main(['save', 'MOTOR=A', 'REVIEW=' + token]) == 0
        assert 'RESTART' in mk.scripts and not old_cfg.exists()
        after = _load_disk_front(source, main_cfg, monkeypatch)
        assert after.settings()['tmc2209 stepper_x']['run_current'] == pytest.approx(0.62)
        return

    if mode in ('same', 'equivalent'):
        capsys.readouterr()
        assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
        assert 'Writing Klipper default registers into:' in capsys.readouterr().out
        assert 'RESTART' in mk.scripts and not old_cfg.exists()
        after = _load_disk_front(source, main_cfg, monkeypatch)
        assert after.settings()['tmc2209 stepper_x']['run_current'] == 0.8
        assert after.settings()['tmc2209 stepper_x']['driver_toff'] == 3
    else:
        capsys.readouterr()
        with pytest.raises(SystemExit) as exc:
            cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
        assert 'Writing Klipper default registers into:' not in capsys.readouterr().out
        msg = str(exc.value)
        assert 'motor A' in msg and 'run_current' in msg and 'motors/x.chopper-backup.cfg' in msg
        if mode == 'nested':
            assert 'motors/base/current.cfg' in msg and '0.8' in msg
        elif mode == 'invalid':
            assert 'motors/x.cfg' in msg and '0,8' in msg
        elif mode == 'changed':
            assert 'motors/x.cfg' in msg and '0.8' in msg and '1.6' in msg
        assert not mk.uploads and 'RESTART' not in mk.scripts
        assert old_cfg.read_text() == saved and x_cfg.read_text() == section
        after = _load_disk_front(source, main_cfg, monkeypatch)
        assert after.settings()['tmc2209 stepper_x']['run_current'] == 0.8


@pytest.mark.parametrize('twins', [False, True], ids=['single', 'twins'])
@pytest.mark.parametrize('entry', ['save', 'analyze'])
def test_save_and_analyze_refuse_completed_legacy_fixed_tpfd_without_post_homing_confirmation(
        twins, entry, monkeypatch, tmp_path):
    from test_klipper_front import assert_clean, awd_cfg, run_tool

    source = SOURCES[-1]
    require(source)
    section = 'tmc5160 ' + ('stepper_x1' if twins else 'stepper_x')
    cfg = awd_cfg('voron-5160') if twins else printer_cfg(driver='5160')

    def run_collect(front, folder, extra_args=()):
        def vibration(move):
            fields = move['chips'][section]
            if fields['hend'] not in (3, 4):
                return 1000
            return ({3: 100, 4: 300} if fields['tpfd'] == 6 else {3: 800, 4: 200})[fields['hend']]

        if twins:
            front.head_vibration = vibration
        else:
            front.vibration = vibration
        status, _ = run_tool(front, collect.collect, [
            'collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
            '--validate', '1', '--search', 'grid', *extra_args])
        assert status == 0
        assert_clean(front)
        return dataset.Dataset.open(folder)

    # Fresh confirmed fixed-TPFD run saves normally.
    clean_root = tmp_path / 'clean' / '20261224_030000_x'
    clean_ds = run_collect(klipper_front.Front(source, cfg), clean_root)
    assert clean_ds.manifest()['winner']['hend'] == 4

    # Swept-TPFD run saves normally even without confirmed_rail_tpfd.
    sweep_root = tmp_path / 'sweep' / '20261224_030001_x'
    sweep_ds = run_collect(klipper_front.Front(source, cfg), sweep_root, ('--tpfd', '4:4'))
    assert sweep_ds.manifest()['winner']['tpfd'] == 4

    # Simulate a legacy completed fixed-TPFD archive whose homing macro changed TPFD to 6
    # while manifest only recorded pre-homing baseline_registers / rail_tpfd = 4.
    legacy_root = tmp_path / 'legacy' / '20261224_030002_x'
    legacy_front = klipper_front.Front(source, cfg)
    real_run = legacy_front.run
    homed = []

    def spoof_homing_tpfd(script):
        err = real_run(script)
        if 'G28 X Y' in script and not err and not homed:
            homed.append(script)
            assert real_run('SET_TMC_FIELD STEPPER=%s FIELD=tpfd VALUE=6' % section.split()[1]) is None
        return err

    with monkeypatch.context() as patch:
        patch.setattr(legacy_front, 'run', spoof_homing_tpfd)
        patch.setattr(collect, '_verify_post_wake_fixed_tpfd',
                      lambda kl, hw: {d.stepper: 4 for d in hw.rail})
        legacy_ds = run_collect(legacy_front, legacy_root)
    legacy_ds.drop_manifest('confirmed_rail_tpfd')
    assert legacy_ds.manifest()['winner']['hend'] == 3
    assert legacy_ds.manifest()['baseline_registers']['tpfd'] == 4
    assert legacy_ds.manifest()['rail_tpfd'][section.split()[1]] == 4
    assert 'confirmed_rail_tpfd' not in legacy_ds.manifest()

    # Viewing in Analyze remains available.
    assert cli.main(['analyze', 'DATASET=' + str(legacy_root), 'NO_HTML=1']) == 0

    monkeypatch.setenv('CHOPPER_SYNC', '1')

    def attempt(folder):
        mk = klipper_front.FrontMoonraker(source, cfg)
        monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
        monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))
        cmd = (['save', 'MOTOR=A'] if entry == 'save'
               else ['analyze', 'DATASET=' + str(folder), 'SAVE=1', 'NO_HTML=1'])
        return mk, cmd

    mk_clean, cmd_clean = attempt(clean_root)
    assert cli.main(cmd_clean) == 0 and mk_clean.restarts == 1
    assert mk_clean.front.chips[section].chopper()['hend'] == 4

    mk_sweep, cmd_sweep = attempt(sweep_root)
    assert cli.main(cmd_sweep) == 0 and mk_sweep.restarts == 1
    assert mk_sweep.front.chips[section].chopper()['hend'] == 4

    mk_legacy, cmd_legacy = attempt(legacy_root)
    with pytest.raises(SystemExit) as exc:
        cli.main(cmd_legacy)
    assert 'TPFD' in str(exc.value).upper()
    assert not mk_legacy.uploads and mk_legacy.restarts == 0


def _split_tmc_config(source, file, monkeypatch, driver, active_tail, legacy_tail=None):
    require(source)
    cfg = printer_cfg(driver=driver)
    motors = file.parent / 'motors'
    motors.mkdir(parents=True, exist_ok=True)
    pos = cfg.index('[tmc' + driver + ' stepper_x]')
    end = cfg.index('[tmc' + driver + ' stepper_y]')
    tmc_block = cfg[pos:end].replace('sense_resistor: 0.110', '')
    (motors / 'x.cfg').write_text(tmc_block + active_tail + '\n')
    if legacy_tail is not None:
        (motors / 'x.chopper-backup.cfg').write_text(tmc_block + legacy_tail + '\n')
    file.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])
    mk = _install_validated_disk_moonraker(source, file, monkeypatch)
    mk.settings = _load_disk_front(source, file, monkeypatch).settings
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    return mk


def _disk_files(mk):
    return {name: mk.download_config(name) for name in mk.list_config_files()}


@pytest.mark.parametrize('case', [
    'partial_ab',
    'save_b',
    'shared_partial_ab',
    'shared_save_b',
    'reject_a',
    'partial_ab_no_copy',
])
def test_partial_or_single_motor_save_refuses_migration_changing_unselected_or_rejected_motor(
        case, monkeypatch, tmp_path, capsys):
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    legacy = case != 'partial_ab_no_copy'
    shared = case.startswith('shared_')
    if shared:
        require(source)
        cfg = printer_cfg(driver='5160')
        motors_dir = file.parent / 'motors'
        motors_dir.mkdir(parents=True, exist_ok=True)
        pos = cfg.index('[tmc5160 stepper_x]')
        y_pos = cfg.index('[tmc5160 stepper_y]')
        x_block = cfg[pos:y_pos].replace('sense_resistor: 0.110', 'sense_resistor: 0.110\ndriver_TPFD: 6')
        x_legacy = cfg[pos:y_pos].replace('sense_resistor: 0.110', 'sense_resistor: 0.110\ndriver_TPFD: 4')
        y_block = cfg[y_pos:]
        (motors_dir / 'steppers.cfg').write_text(x_block + '\n' + y_block)
        (motors_dir / 'steppers.chopper-backup.cfg').write_text(x_legacy + '\n' + y_block)
        file.write_text(cfg[:pos] + '[include motors/*.cfg]\n')
        mk = _install_validated_disk_moonraker(source, file, monkeypatch)
        mk.settings = _load_disk_front(source, file, monkeypatch).settings
        monkeypatch.setenv('CHOPPER_SYNC', '1')
    else:
        mk = _split_tmc_config(
            source, file, monkeypatch, '5160',
            'sense_resistor: 0.110\ndriver_TPFD: %d' % (6 if legacy else 4),
            'sense_resistor: 0.110\ndriver_TPFD: 4' if legacy else None)
    front = _load_disk_front(source, file, monkeypatch).front
    x_sec, y_sec = 'tmc5160 stepper_x', 'tmc5160 stepper_y'
    for axis, sec, desired in [('x', x_sec, 3), ('y', y_sec, 4)]:
        front.vibration = lambda move, s=sec, d=desired: 200 if move['chips'][s]['hend'] == d else 800
        folder = tmp_path / 'runs' / ('20261224_120000_' + axis)
        code, _ = run_tool(front, collect.collect, [
            'collect', '--axis', axis, '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
            '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
            '--validate', '1', '--search', 'grid'])
        assert code == 0
        assert_clean(front)
    if not legacy:
        x_file = file.parent / 'motors' / 'x.cfg'
        x_file.write_text(x_file.read_text().replace('driver_TPFD: 4', 'driver_TPFD: 6'))
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))
    before_tpfd = _load_disk_front(source, file, monkeypatch).front.chips[x_sec].chopper()['tpfd']
    snapshot = _disk_files(mk)
    capsys.readouterr()
    motor = 'A' if case == 'reject_a' else ('B' if case.endswith('save_b') else 'AB')
    if case == 'reject_a' or shared:
        with pytest.raises(SystemExit) as exc:
            cli.main(['save', 'MOTOR=' + motor])
        msg = str(exc.value)
        assert 'TPFD' in msg.upper()
        if shared:
            assert 'motors/steppers.chopper-backup.cfg' in msg
            assert 'driver_tpfd' in msg.lower()
        assert 'RESTART' not in mk.scripts and _disk_files(mk) == snapshot
    else:
        assert cli.main(['save', 'MOTOR=' + motor]) == 0
        out = capsys.readouterr().out
        assert 'RESTART' in mk.scripts
        if case.startswith('partial'):
            assert 'motor A:' in out and 'TPFD' in out
        assert _load_disk_front(source, file, monkeypatch).front.chips[y_sec].chopper()['hend'] == 4
    after_tpfd = _load_disk_front(source, file, monkeypatch).front.chips[x_sec].chopper()['tpfd']
    assert after_tpfd == before_tpfd


@pytest.mark.parametrize('setting,old,new,equivalent', [
    ('hold_current', '0.40', '0.8', False),
    ('sense_resistor', '0.11', '0.22', False),
    ('sense_resistor', '0.11', '0,11', False),
    ('hold_current', '0.40', '0.4', True),
    ('sense_resistor', '0.11', '0.110', True),
])
def test_defaults_migration_checks_effective_hold_current_and_sense_resistor(
        setting, old, new, equivalent, monkeypatch, tmp_path):
    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    section = 'tmc2209 stepper_x'
    extra = 'sense_resistor: 0.110\n' if setting != 'sense_resistor' else ''
    mk = _split_tmc_config(
        source, file, monkeypatch, '2209',
        '%sdriver_TOFF: 5\n%s: %s' % (extra, setting, new),
        '%sdriver_TOFF: 4\n%s: %s' % (extra, setting, old))

    def read_state():
        client = _load_disk_front(source, file, monkeypatch)
        drive = client.settings()[section]
        chip = client.front.chips[section]
        return (drive['run_current'], drive[setting],
                chip.field('irun'), chip.field('ihold'), chip.field('vsense'))

    before = read_state()
    snapshot = _disk_files(mk)
    if equivalent:
        assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
        assert 'RESTART' in mk.scripts
    else:
        with pytest.raises(SystemExit) as exc:
            cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
        assert setting in str(exc.value)
        assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    assert read_state() == before


@pytest.mark.parametrize('legacy', [True, False], ids=['legacy_other_motor', 'no_legacy_copy'])
def test_empty_defaults_restore_protects_other_motor_and_preserves_active_review(
        legacy, monkeypatch, tmp_path):
    from chopper_autotune import current as current_mod

    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    mk = _split_tmc_config(
        source, file, monkeypatch, '5160',
        'sense_resistor: 0.110\ndriver_TPFD: 6',
        'sense_resistor: 0.110\ndriver_TPFD: 4' if legacy else None)
    section = 'tmc5160 stepper_x'
    before = _load_disk_front(source, file, monkeypatch).front.chips[section].chopper()['tpfd']
    result = {'B': {'threshold': 0.31, 'recommended': 0.62, 'margin': 2.0}}
    dataset.save_json(current_mod.STATE, result)
    cmd = review.publish_measurement('current', mk.settings(), 'B', result,
                                     ['B run_current 0.8 A -> 0.62 A'])
    dry_save = ['save', *cmd.split()[1:], 'DRY_RUN=1']
    assert cli.main(dry_save) == 0
    snapshot = _disk_files(mk)
    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'MOTOR=B', 'DEFAULTS=1'])
    if legacy:
        assert 'TPFD' in str(exc.value).upper() or 'no tuned TMC sections' in str(exc.value)
    else:
        assert 'no tuned TMC sections' in str(exc.value)
    after = _load_disk_front(source, file, monkeypatch).front.chips[section].chopper()['tpfd']
    assert after == before and _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    assert cli.main(dry_save) == 0


@pytest.mark.parametrize('mode', [
    'explicit_interpolate_true',
    'missing_required_in_backup',
    'no_extra_control',
])
def test_whole_files_restore_allows_explicit_default_interpolate_and_reports_accurate_missing_source(
        mode, monkeypatch, tmp_path):
    import re
    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    base = 'sense_resistor: 0.110\ndriver_TOFF: 5\n'
    active_extra = 'interpolate: True' if mode == 'explicit_interpolate_true' else ''
    mk = _split_tmc_config(source, file, monkeypatch, '2209', base + active_extra, base)
    if mode == 'missing_required_in_backup':
        old_path = file.parent / 'motors' / 'x.chopper-backup.cfg'
        old_path.write_text(old_path.read_text().replace('run_current: 0.8\n', ''))
        mk.settings = _load_disk_front(source, file, monkeypatch).settings
    snapshot = _disk_files(mk)

    if mode == 'missing_required_in_backup':
        with pytest.raises(SystemExit) as exc:
            cli.main(['restore', 'BACKUP=1'])
        msg = str(exc.value)
        assert 'run_current' in msg
        assert 'motors/x.cfg (included via' not in msg
        assert 'Restore run_current in your active config file' not in msg
        assert 'Set run_current in your active config file' not in msg
        assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
        return

    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    assert _disk_files(mk) == snapshot
    token = re.search(r'WHOLE_FILES=[a-f0-9]{16}', str(exc.value))
    assert token is not None
    assert cli.main(['restore', 'BACKUP=1', token.group()]) == 0
    assert 'RESTART' in mk.scripts
    boot = _load_disk_front(source, file, monkeypatch).settings()['tmc2209 stepper_x']
    assert boot['interpolate'] is True and boot['run_current'] == 0.8


@pytest.mark.parametrize('twins', [False, True], ids=['single', 'twins'])
@pytest.mark.parametrize('entry', ['save', 'save_review', 'analyze_save'])
@pytest.mark.parametrize('mode', [
    'sweep_then_fixed',
    'fixed_then_sweep',
    'mixed_records_same_winner_mode',
    'fresh_fixed_control',
    'fresh_sweep_control',
])
def test_mixed_tpfd_mode_archives_remain_viewable_but_block_all_save_paths(
        twins, entry, mode, monkeypatch, tmp_path):
    from test_klipper_front import assert_clean, awd_cfg, run_tool

    source = SOURCES[-1]
    require(source)
    section = 'tmc5160 ' + ('stepper_x1' if twins else 'stepper_x')
    base_cfg = (awd_cfg('voron-5160') if twins else printer_cfg(driver='5160')).replace(
        'driver_TOFF: 5', 'driver_TOFF: 3').replace('driver_HEND: 6', 'driver_HEND: 2')

    def run_legacy_or_fresh(config, folder, extra, *, bypass_legacy_guards=False):
        front = klipper_front.Front(source, config)

        def vibration(move):
            f = move['chips'][section]
            if f['hend'] not in (2, 3, 4):
                return 1000
            if f['hend'] == 2:
                return 900
            return ({3: 100, 4: 300} if f['tpfd'] == 6 else {3: 800, 4: 200})[f['hend']]

        if twins:
            front.head_vibration = vibration
        else:
            front.vibration = vibration

        def run_for_tune(kl, parsed):
            if entry == 'save_review':
                parsed.for_tune = True
            return collect.collect(kl, parsed)

        with monkeypatch.context() as patch:
            if bypass_legacy_guards:
                patch.setattr(collect, '_check_tpfd_resume', lambda *a, **kw: None)
                patch.setattr(collect, 'check_dataset_tpfd_records', lambda *a, **kw: None)
            status, _ = run_tool(front, run_for_tune, [
                'collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
                '--hend', '2:4', '--dataset', str(folder), '--yes', '--no-raw',
                '--validate', '1', '--search', 'grid', *extra])
        assert status == 0
        assert_clean(front)
        return dataset.Dataset.open(folder)

    folder = tmp_path / 'runs' / '20261224_150000_x'
    if mode == 'sweep_then_fixed':
        run_legacy_or_fresh(base_cfg, folder, ('--tpfd', '6:6'))
        ds = run_legacy_or_fresh(base_cfg, folder, (), bypass_legacy_guards=True)
        ds.drop_manifest('confirmed_rail_tpfd')
        assert ds.manifest()['ranges']['tpfd'] is None
        assert ds.manifest()['winner'].get('tpfd') == 6
    elif mode == 'fixed_then_sweep':
        cfg_tpfd6 = base_cfg.replace('[' + section + ']', '[' + section + ']\ndriver_TPFD: 6')
        if twins:
            cfg_tpfd6 = cfg_tpfd6.replace('[tmc5160 stepper_x]', '[tmc5160 stepper_x]\ndriver_TPFD: 6')
        run_legacy_or_fresh(cfg_tpfd6, folder, ())
        ds = run_legacy_or_fresh(base_cfg, folder, ('--tpfd', '4:4'), bypass_legacy_guards=True)
        ds.drop_manifest('confirmed_rail_tpfd')
        assert ds.manifest()['ranges']['tpfd'] == [4, 4]
        assert ds.manifest()['winner'].get('tpfd') is None
    elif mode == 'mixed_records_same_winner_mode':
        ds = run_legacy_or_fresh(base_cfg, folder, ('--tpfd', '4:4'))
        # Inject an earlier fixed-TPFD record into the pre-upgrade archive.
        ds.append({
            'id': 'tbl2_toff3_hstrt5_hend2_v58_i99_fwd',
            'kind': 'move', 'status': 'ok', 'source': 'stream',
            'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 2,
            'speed': 58, 'iteration': 99, 'direction': 1,
            'score': {'median_magnitude': 900.0, 'clicks': 0},
        })
    elif mode == 'fresh_fixed_control':
        ds = run_legacy_or_fresh(base_cfg, folder, ())
    else:
        ds = run_legacy_or_fresh(base_cfg, folder, ('--tpfd', '4:4'))

    assert cli.main(['analyze', 'DATASET=' + str(folder), 'NO_HTML=1']) == 0
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    mk = klipper_front.FrontMoonraker(source, base_cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))

    if entry == 'save':
        cmd = ['save', 'MOTOR=A']
    elif entry == 'save_review':
        token = review.publish(['A tuned'], [ds.manifest()])
        cmd = ['save', 'MOTOR=A', 'REVIEW=' + token]
    else:
        cmd = ['analyze', 'DATASET=' + str(folder), 'SAVE=1', 'NO_HTML=1']

    if mode.endswith('_control'):
        assert cli.main(cmd) == 0
        assert mk.restarts == 1
        saved = mk.front.chips[section].chopper()
        assert saved['tpfd'] == 4 and saved['hend'] == 4
    else:
        with pytest.raises(SystemExit) as exc:
            cli.main(cmd)
        assert 'TPFD' in str(exc.value).upper()
        assert not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('op', [
    'empty_save_b',
    'preview_b_unmoved',
    'preview_b_moved_control',
    'undo_backup',
    'undo_defaults_b',
    'undo_all',
    'no_legacy_backup_control',
])
def test_single_motor_save_with_independent_legacy_copy_keeps_undo_and_preview_consistent(
        op, monkeypatch, tmp_path, capsys):
    import re
    import klipper_front
    from test_klipper_front import assert_clean, printer_cfg, run_tool

    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    legacy = op != 'no_legacy_backup_control'
    x_tpfd = 4 if op == 'preview_b_moved_control' else 6
    mk = _split_tmc_config(
        source, file, monkeypatch, '5160',
        'sense_resistor: 0.075\ndriver_TPFD: %d' % x_tpfd,
        'sense_resistor: 0.075\ndriver_TPFD: 4' if legacy else None)
    sec_x = 'tmc5160 stepper_x'
    sec_y = 'tmc5160 stepper_y'
    if not legacy:
        mk.upload_config('motors/x.cfg', mk.download_config('motors/x.cfg').replace(
            'driver_TPFD: 6', 'driver_TPFD: 4'))
        mk.settings = _load_disk_front(source, file, monkeypatch).settings

    assert _load_disk_front(source, file, monkeypatch).front.chips[sec_x].chopper()['tpfd'] == 4

    if op == 'empty_save_b':
        assert cli.main(['save', 'MOTOR=B']) == 0
        assert 'RESTART' not in mk.scripts
        assert _load_disk_front(source, file, monkeypatch).front.chips[sec_x].chopper()['tpfd'] == 4
        return

    front = _load_disk_front(source, file, monkeypatch).front
    origin_y = front.chips[sec_y].chopper()
    front.vibration = lambda move: 200 if move['chips'][sec_y]['hend'] == 4 else 800
    folder = tmp_path / 'runs' / '20261224_200000_y'
    code, _ = run_tool(front, collect.collect, [
        'collect', '--axis', 'y', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert code == 0
    assert_clean(front)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))

    if op.startswith('preview_b_'):
        capsys.readouterr()
        assert cli.main(['save', 'MOTOR=B', 'DRY_RUN=1']) == 0
        preview = capsys.readouterr().out
        assert cli.main(['save', 'MOTOR=B']) == 0
        moved = 'motors/x.chopper-backup.cfg' not in mk.list_config_files()
        assert moved is (op == 'preview_b_moved_control')
        assert ('would move' in preview and 'motors/x.chopper-backup.cfg' in preview) is moved
        assert _load_disk_front(source, file, monkeypatch).front.chips[sec_x].chopper()['tpfd'] == 4
        return

    assert cli.main(['save', 'MOTOR=B']) == 0
    assert 'RESTART' in mk.scripts
    reloaded = _load_disk_front(source, file, monkeypatch)
    mk.settings = reloaded.settings
    assert reloaded.front.chips[sec_x].chopper()['tpfd'] == 4
    assert reloaded.front.chips[sec_y].chopper()['hend'] == 4

    if op in ('undo_backup', 'no_legacy_backup_control'):
        assert cli.main(['restore', 'BACKUP=1']) == 0
    elif op == 'undo_defaults_b':
        assert cli.main(['restore', 'DEFAULTS=1', 'MOTOR=B']) == 0
    else:
        capsys.readouterr()
        assert cli.main(['restore', 'ALL=1']) == 0
        token = re.search(r'REVIEW=[0-9a-f]+', capsys.readouterr().out)
        assert token is not None
        assert cli.main(['restore', 'ALL=1', token.group()]) == 0

    after = _load_disk_front(source, file, monkeypatch).front
    assert after.chips[sec_x].chopper()['tpfd'] == 4
    assert after.chips[sec_y].chopper() == origin_y


@pytest.mark.parametrize('setting', [
    'run_current',
    'hold_current',
    'equal',
    'no_tuning_control',
])
def test_empty_defaults_reports_migration_refusal_or_restart_requirement(
        setting, monkeypatch, tmp_path):
    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    before_tpfd = 4 if setting == 'no_tuning_control' else 8
    copy_extra = 'sense_resistor: 0.075\ndriver_TPFD: %d' % before_tpfd
    if setting == 'hold_current':
        copy_extra += '\nhold_current: 0.4'
    mk = _split_tmc_config(source, file, monkeypatch, '5160', 'sense_resistor: 0.075', copy_extra)
    if setting == 'run_current':
        old_name = 'motors/x.chopper-backup.cfg'
        mk.upload_config(old_name, mk.download_config(old_name).replace(
            'run_current: 0.8', 'run_current: 0.4'))
        mk.settings = _load_disk_front(source, file, monkeypatch).settings
    sec_x = 'tmc5160 stepper_x'
    assert _load_disk_front(source, file, monkeypatch).front.chips[sec_x].chopper()['tpfd'] == before_tpfd

    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1'])
    msg = str(exc.value)
    after_tpfd = _load_disk_front(source, file, monkeypatch).front.chips[sec_x].chopper()['tpfd']
    if setting in ('run_current', 'hold_current'):
        assert after_tpfd == 8 and 'RESTART' not in mk.scripts
        assert setting in msg and 'already runs' not in msg
    elif setting == 'equal':
        assert after_tpfd == 4 and 'RESTART' not in mk.scripts
        assert 'already runs' not in msg and 'restart' in msg.lower()
    else:
        assert after_tpfd == 4
        assert 'already runs' in msg


@pytest.mark.parametrize('kind', ['active', 'inactive', 'bak'])
@pytest.mark.parametrize('missing', [True, False], ids=['missing_current', 'valid_control'])
def test_whole_files_validates_required_options_without_active_legacy_copy(
        kind, missing, monkeypatch, tmp_path):
    import re
    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    mk = _split_tmc_config(source, file, monkeypatch, '5160', 'sense_resistor: 0.075', None)
    if kind != 'active':
        file.write_text(file.read_text().replace('motors/*.cfg', 'motors/x.cfg'))
    name = 'motors/x.cfg'
    copy_name = analyze.backup_name(name) if kind == 'bak' else 'motors/x.chopper-backup.cfg'
    text = mk.download_config(name)
    if missing:
        assert 'run_current: 0.8\n' in text
        text = text.replace('run_current: 0.8\n', '')
    mk.upload_config(copy_name, text)
    mk.settings = _load_disk_front(source, file, monkeypatch).settings
    snapshot = _disk_files(mk)

    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    token = re.search(r'WHOLE_FILES=[a-f0-9]{16}', str(exc.value))
    if missing:
        assert token is None and 'run_current' in str(exc.value)
        return
    assert token is not None
    assert cli.main(['restore', 'BACKUP=1', token.group()]) == 0
    assert 'RESTART' in mk.scripts
    assert _load_disk_front(source, file, monkeypatch).settings()['tmc5160 stepper_x']['run_current'] == 0.8


@pytest.mark.parametrize('driver', ['2240', '5160'])
@pytest.mark.parametrize('case', ['mixed', 'fixed', 'swept_control'])
@pytest.mark.parametrize('entry', ['save', 'analyze_save'])
def test_pre_ranges_tpfd_archives_block_mixed_and_fixed_saves_while_allowing_swept(
        driver, case, entry, monkeypatch, tmp_path):
    import klipper_front
    from test_klipper_front import assert_clean, printer_cfg, run_tool

    source = SOURCES[-1]
    base_cfg = printer_cfg(driver=driver)
    section = 'tmc%s stepper_x' % driver

    def run_pre_ranges(folder, swept: bool):
        front = klipper_front.Front(source, base_cfg)
        level = 100 if swept else 800
        front.vibration = lambda _move: level
        extra = ('--tpfd', '6:6') if swept else ()
        with monkeypatch.context() as patch:
            patch.setattr(collect, '_check_tpfd_resume', lambda *a, **kw: None)
            patch.setattr(collect, 'check_dataset_tpfd_records', lambda *a, **kw: None)
            status, _ = run_tool(front, collect.collect, [
                'collect', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
                '--hend', '3:3', '--dataset', str(folder), '--yes', '--no-raw',
                '--validate', '0', '--search', 'grid', *extra])
        assert status == 0
        assert_clean(front)
        ds = dataset.Dataset.open(folder)
        ds.drop_manifest('ranges', 'max_hysteresis', 'confirmed_rail_tpfd', 'rail_tpfd')
        best_tpfd = 6 if swept else None
        ds.update_manifest(winner=tmc.Chopper(2, 3, 5, 3, best_tpfd).fields())
        return ds

    folder = tmp_path / 'runs' / ('20261224_220000_%s_%s_x' % (driver, case))
    for swept_step in {'swept_control': (True,), 'fixed': (False,), 'mixed': (False, True)}[case]:
        ds = run_pre_ranges(folder, swept_step)
    assert 'ranges' not in ds.manifest()
    assert {m.get('tpfd') for m in ds.moves()} == {
        'mixed': {None, 6}, 'swept_control': {6}, 'fixed': {None},
    }[case]

    assert cli.main(['analyze', 'DATASET=' + str(folder), 'NO_HTML=1']) == 0
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    mk = klipper_front.FrontMoonraker(source, base_cfg)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))
    cmd = (['save', 'MOTOR=A'] if entry == 'save'
           else ['analyze', 'DATASET=' + str(folder), 'NO_HTML=1', 'SAVE=1'])

    if case == 'swept_control':
        assert cli.main(cmd) == 0
        assert mk.restarts == 1
        assert mk.front.chips[section].chopper()['tpfd'] == 6
    else:
        with pytest.raises(SystemExit) as exc:
            cli.main(cmd)
        assert 'TPFD' in str(exc.value).upper()
        assert not mk.uploads and mk.restarts == 0


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('case', [
    'optional_position_min',
    'new_driver_valid',
    'new_driver_missing_current',
    'new_driver_invalid_current',
    'missing_include',
    'sense_resistor_flavor',
    'unknown_flavor_missing_sense_resistor',
])
def test_whole_files_validates_replaced_sections_includes_optional_defaults_and_firmware_flavor(
        source, case, monkeypatch, tmp_path):
    import re
    from test_klipper_contract import DiskMoonraker
    from test_klipper_front import printer_cfg, require

    require(source)
    file = tmp_path / 'printer.cfg'
    current = printer_cfg(driver='2209')
    if case == 'optional_position_min':
        current = current.replace('position_max: 250', 'position_max: 250\nposition_min: 0', 1)
    file.write_text(current)

    copy = printer_cfg(driver='2209')
    if case.startswith('new_driver_'):
        copy = copy.replace('[tmc2209 stepper_x]', '[tmc2208 stepper_x]')
    if case == 'new_driver_missing_current':
        copy = copy.replace('run_current: 0.8\n', '', 1)
    elif case == 'new_driver_invalid_current':
        copy = copy.replace('run_current: 0.8\n', 'run_current: 0,8\n', 1)
    elif case in ('sense_resistor_flavor', 'unknown_flavor_missing_sense_resistor'):
        copy = copy.replace('sense_resistor: 0.110\n', '', 1)
    elif case == 'missing_include':
        copy += '\n[include old-accelerometer.cfg]\n'

    mk = DiskMoonraker(tmp_path)
    mk.upload_config(analyze.backup_name('printer.cfg'), copy)
    booted = _load_disk_front(source, file, monkeypatch)
    if case == 'unknown_flavor_missing_sense_resistor':
        mk.settings = lambda: {'printer': booted.settings().get('printer', {})}
    else:
        mk.settings = booted.settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    valid = (case in ('optional_position_min', 'new_driver_valid')
             or (case == 'sense_resistor_flavor' and not source.startswith('kalico')))
    snapshot = _disk_files(mk)
    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    token = re.search(r'WHOLE_FILES=[a-f0-9]{16}', str(exc.value))
    if not valid:
        assert token is None
        if case == 'unknown_flavor_missing_sense_resistor':
            assert 'Kalico' in str(exc.value) and 'Klipper' in str(exc.value)
        return

    assert token is not None
    assert cli.main(['restore', 'BACKUP=1', token.group()]) == 0
    assert 'RESTART' in mk.scripts and file.read_text() == copy
    after = _load_disk_front(source, file, monkeypatch)
    drv = 'tmc2208' if case.startswith('new_driver_') else 'tmc2209'
    assert after.settings()[drv + ' stepper_x']['run_current'] == 0.8


@pytest.mark.parametrize('op', ['defaults_a', 'empty_save_a', 'external_edit_refused_control'])
def test_undo_all_succeeds_after_sanctioned_migration_of_independent_legacy_copy(
        op, monkeypatch, tmp_path):
    import json
    from chopper_autotune import history
    from test_klipper_front import assert_clean, run_tool

    source = SOURCES[-1]
    file = tmp_path / 'cfg' / 'printer.cfg'
    mk = _split_tmc_config(
        source, file, monkeypatch, '5160',
        'sense_resistor: 0.075\ndriver_TPFD: 6',
        'sense_resistor: 0.075\ndriver_TPFD: 4')
    sec_x = 'tmc5160 stepper_x'
    sec_y = 'tmc5160 stepper_y'
    front = _load_disk_front(source, file, monkeypatch).front
    origin_y = front.chips[sec_y].chopper()
    assert front.chips[sec_x].chopper()['tpfd'] == 4 and origin_y['hend'] != 4

    front.vibration = lambda move: 200 if move['chips'][sec_y]['hend'] == 4 else 800
    folder = tmp_path / 'runs' / '20261224_230000_y'
    code, _ = run_tool(front, collect.collect, [
        'collect', '--axis', 'y', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert code == 0
    assert_clean(front)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))

    assert cli.main(['save', 'MOTOR=B']) == 0
    reloaded = _load_disk_front(source, file, monkeypatch)
    mk.settings = reloaded.settings
    assert cli.main(['restore', 'ALL=1']) == 0

    if op == 'empty_save_a':
        assert cli.main(['save', 'MOTOR=A']) == 0
    elif op == 'defaults_a':
        assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
        reloaded = _load_disk_front(source, file, monkeypatch)
        mk.settings = reloaded.settings
    else:
        x_text = mk.download_config('motors/x.cfg')
        mk.delete_config('motors/x.chopper-backup.cfg')
        mk.delete_config('motors/x.cfg')
        mk.upload_config('motors/a_renamed.cfg', x_text)
        with pytest.raises(SystemExit, match='Config files or motor sections changed'):
            cli.main(['restore', 'ALL=1'])
        return

    assert cli.main(['restore', 'ALL=1']) == 0
    token = json.loads(history.preview_path().read_text())['id']
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + token]) == 0
    restored = _load_disk_front(source, file, monkeypatch).front
    assert restored.chips[sec_y].chopper() == origin_y


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('case', [
    'missing_max_temp',
    'missing_cs_pin',
    'missing_chain_position',
    'omit_default_sense',
    'equal_control',
])
def test_whole_files_rejects_missing_tmc_and_non_stepper_required_options(
        source, case, monkeypatch, tmp_path):
    import re
    from test_klipper_contract import DiskMoonraker
    from test_klipper_front import HOTEND, printer_cfg, require

    require(source)
    file = tmp_path / 'printer.cfg'
    current = printer_cfg(driver='5160', extra=HOTEND)
    for i in (1, 2):
        current = current.replace(
            f'cs_pin: P{29 + i}\n',
            f'cs_pin: P33\nchain_length: 2\nchain_position: {i}\n',
        )
    file.write_text(current)

    copy = current
    if case == 'missing_max_temp':
        copy = current.replace('max_temp: 300\n', '', 1)
    elif case == 'missing_cs_pin':
        copy = current.replace('cs_pin: P33\n', '', 1)
    elif case == 'missing_chain_position':
        copy = current.replace('chain_position: 1\n', '', 1)
    elif case == 'omit_default_sense':
        copy = current.replace('sense_resistor: 0.110\n', '', 1)

    mk = DiskMoonraker(tmp_path)
    mk.upload_config(analyze.backup_name('printer.cfg'), copy)
    booted = _load_disk_front(source, file, monkeypatch)
    mk.settings = booted.settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    valid = (case == 'equal_control'
             or (case == 'omit_default_sense' and not source.startswith('kalico')))
    snapshot = _disk_files(mk)
    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    token = re.search(r'WHOLE_FILES=[a-f0-9]{16}', str(exc.value))
    if not valid:
        assert token is None
        return

    assert token is not None
    assert cli.main(['restore', 'BACKUP=1', token.group()]) == 0
    assert 'RESTART' in mk.scripts and file.read_text() == copy


@pytest.mark.parametrize('op', ['defaults_a', 'empty_save_a', 'external_rename_control'])
def test_undo_all_succeeds_after_migrating_legacy_copy_with_nested_include(
        op, monkeypatch, tmp_path):
    import json
    from chopper_autotune import history
    from test_klipper_contract import DiskMoonraker
    from test_klipper_front import assert_clean, printer_cfg, require, run_tool

    source = SOURCES[-1]
    require(source)
    sec_x = 'tmc5160 stepper_x'
    sec_y = 'tmc5160 stepper_y'
    file = tmp_path / 'cfg' / 'printer.cfg'
    cfg = printer_cfg(driver='5160')
    motors = file.parent / 'motors'
    (motors / 'legacy').mkdir(parents=True)
    pos, end = cfg.index('[' + sec_x + ']'), cfg.index('[' + sec_y + ']')
    block = cfg[pos:end] + '\ndriver_TPFD: '
    (motors / 'x.cfg').write_text(block + '6\n')
    (motors / 'legacy' / 'x.cfg').write_text(block + '4\n')
    (motors / 'x.chopper-backup.cfg').write_text('[include legacy/x.cfg]\n')
    file.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])

    mk = DiskMoonraker(file.parent)
    booted = _load_disk_front(source, file, monkeypatch)
    mk.settings = booted.settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    origin_y = booted.front.chips[sec_y].chopper()
    assert booted.front.chips[sec_x].chopper()['tpfd'] == 4 and origin_y['hend'] != 4

    booted.front.vibration = lambda move: 200 if move['chips'][sec_y]['hend'] == 4 else 800
    folder = tmp_path / 'runs' / '20261225_014000_y'
    code, _ = run_tool(booted.front, collect.collect, [
        'collect', '--axis', 'y', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert code == 0
    assert_clean(booted.front)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))

    assert cli.main(['save', 'MOTOR=B']) == 0
    reloaded = _load_disk_front(source, file, monkeypatch)
    mk.settings = reloaded.settings
    assert cli.main(['restore', 'ALL=1']) == 0

    if op == 'empty_save_a':
        assert cli.main(['save', 'MOTOR=A']) == 0
    else:
        assert cli.main(['restore', 'MOTOR=A', 'DEFAULTS=1']) == 0
        reloaded = _load_disk_front(source, file, monkeypatch)
        mk.settings = reloaded.settings

    if op == 'external_rename_control':
        (motors / 'x.cfg').rename(motors / 'renamed-x.cfg')
        with pytest.raises(SystemExit, match='Config files or motor sections changed'):
            cli.main(['restore', 'ALL=1'])
        return

    assert cli.main(['restore', 'ALL=1']) == 0
    token = json.loads(history.preview_path().read_text())['id']
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + token]) == 0
    restored = _load_disk_front(source, file, monkeypatch).front
    assert restored.chips[sec_y].chopper() == origin_y


@pytest.mark.parametrize('rename_at', ['before', 'during', 'after_control', 'unchanged_control'])
def test_undo_all_detects_concurrent_independent_file_rename_during_legacy_migration(
        rename_at, monkeypatch, tmp_path):
    import json
    from chopper_autotune import history
    from test_klipper_contract import DiskMoonraker
    from test_klipper_front import HOTEND, assert_clean, printer_cfg, require, run_tool

    source = SOURCES[-1]
    require(source)
    sec_x = 'tmc5160 stepper_x'
    sec_y = 'tmc5160 stepper_y'
    file = tmp_path / 'cfg' / 'printer.cfg'
    cfg = printer_cfg(driver='5160')
    motors = file.parent / 'motors'
    motors.mkdir(parents=True)
    pos, end = cfg.index('[' + sec_x + ']'), cfg.index('[' + sec_y + ']')
    block = cfg[pos:end] + '\ndriver_TPFD: '
    (motors / 'x.cfg').write_text(block + '6\n')
    (motors / 'x.chopper-backup.cfg').write_text(block + '4\n')
    extra = motors / 'e.cfg'
    extra.write_text(HOTEND)
    file.write_text(cfg[:pos] + '[include motors/*.cfg]\n' + cfg[end:])

    mk = DiskMoonraker(file.parent)
    booted = _load_disk_front(source, file, monkeypatch)
    mk.settings = booted.settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    origin_y = booted.front.chips[sec_y].chopper()

    booted.front.vibration = lambda move: 200 if move['chips'][sec_y]['hend'] == 4 else 800
    folder = tmp_path / 'runs' / '20261225_024000_y'
    code, _ = run_tool(booted.front, collect.collect, [
        'collect', '--axis', 'y', '--speed', '58', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '3:4', '--dataset', str(folder), '--yes', '--no-raw',
        '--validate', '1', '--search', 'grid'])
    assert code == 0
    assert_clean(booted.front)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (folder.parent,))

    assert cli.main(['save', 'MOTOR=B']) == 0
    reloaded = _load_disk_front(source, file, monkeypatch)
    mk.settings = reloaded.settings
    assert cli.main(['restore', 'ALL=1']) == 0
    assert 'motors/e.cfg' in json.loads(mk.download_config(analyze.LAST_SAVE))['layout']

    during_hits = []
    if rename_at == 'before':
        extra.rename(extra.with_suffix('.off'))
    elif rename_at == 'during':
        real_delete = mk.delete_config

        def delete_and_rename(name):
            during_hits.append(name)
            real_delete(name)
            extra.rename(extra.with_suffix('.off'))

        mk.delete_config = delete_and_rename

    assert cli.main(['save', 'MOTOR=A']) == 0
    if rename_at == 'during':
        assert during_hits == ['motors/x.chopper-backup.cfg']
    if rename_at == 'after_control':
        extra.rename(extra.with_suffix('.off'))
    assert 'motors/x.chopper-backup.cfg' not in mk.list_config_files()

    if rename_at != 'unchanged_control':
        with pytest.raises(SystemExit, match='Config files or motor sections changed'):
            cli.main(['restore', 'ALL=1'])
        return

    assert cli.main(['restore', 'ALL=1']) == 0
    token = json.loads(history.preview_path().read_text())['id']
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + token]) == 0
    restored = _load_disk_front(source, file, monkeypatch).front
    assert restored.chips[sec_y].chopper() == origin_y


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('case', [
    'missing_cs_pin_spi_2240',
    'missing_chain_position_spi_2240',
    'complete_spi_2240_control',
    'uart_2240_without_cs_pin_control',
])
def test_whole_files_validates_spi_and_uart_pins_on_replaced_driver_model(
        source, case, monkeypatch, tmp_path):
    import re
    from types import SimpleNamespace
    from test_klipper_contract import DiskMoonraker, read_main_config
    from test_klipper_front import printer_cfg, require

    def boot_spi_or_uart(path):
        parsed = read_main_config(source, str(path), monkeypatch)
        mk_loaded = _load_disk_front(source, path, monkeypatch)
        if 'uart_pin:' in path.read_text():
            return mk_loaded
        with klipper_front.release_modules(source, mk_loaded.front) as load:
            spi = load('extras.tmc2130')
            spi.MCU_TMC_SPI_chain = lambda _cfg, n: SimpleNamespace(
                chain_len=n, taken_chain_positions=[])
            for idx, axis in enumerate('xy', 1):
                sec = next(s for s in parsed.sections() if s.endswith(' stepper_' + axis))
                chain, pos_idx = spi.lookup_tmc_spi_chain(
                    klipper_front.Config(mk_loaded.front, sec))
                assert chain.chain_len == 2 and pos_idx == idx
        return mk_loaded

    require(source)
    file = tmp_path / 'printer.cfg'
    current = printer_cfg(driver='5160')
    for i in (1, 2):
        current = current.replace(
            f'cs_pin: P{29 + i}\n',
            f'cs_pin: P33\nchain_length: 2\nchain_position: {i}\n',
        )
    file.write_text(current)

    copy = current
    if case == 'uart_2240_without_cs_pin_control':
        for i in (1, 2):
            copy = copy.replace(
                f'cs_pin: P33\nchain_length: 2\nchain_position: {i}\n',
                f'uart_pin: P{29 + i}\n',
            )
    elif case == 'missing_cs_pin_spi_2240':
        copy = copy.replace('cs_pin: P33\n', '', 1)
    elif case == 'missing_chain_position_spi_2240':
        copy = copy.replace('chain_position: 1\n', '', 1)
    copy = copy.replace('tmc5160 stepper_', 'tmc2240 stepper_').replace(
        'sense_resistor: 0.110', 'rref: 12000', 2)

    mk = DiskMoonraker(tmp_path)
    mk.upload_config(analyze.backup_name('printer.cfg'), copy)
    booted = boot_spi_or_uart(file)
    mk.settings = booted.settings
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    valid = case in ('complete_spi_2240_control', 'uart_2240_without_cs_pin_control')
    snapshot = _disk_files(mk)
    with pytest.raises(SystemExit) as exc:
        cli.main(['restore', 'BACKUP=1'])
    assert _disk_files(mk) == snapshot and 'RESTART' not in mk.scripts
    token = re.search(r'WHOLE_FILES=[a-f0-9]{16}', str(exc.value))
    if not valid:
        assert token is None
        return

    assert token is not None
    assert cli.main(['restore', 'BACKUP=1', token.group()]) == 0
    assert 'RESTART' in mk.scripts and file.read_text() == copy
    after = boot_spi_or_uart(file)
    assert after.settings()['tmc2240 stepper_x']['run_current'] == 0.8
