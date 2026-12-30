"""Tests for Stage 2.1: targeted run_current rollback CHOPPER_RESTORE CURRENT=1 (#178)."""
from __future__ import annotations

import json
import re

import pytest

from chopper_autotune import analyze, cli, dataset, review
from chopper_autotune.analyze import run_save, run_save_currents
from chopper_autotune.collect import PrinterBusy
from chopper_autotune.moonraker import MoonrakerError
from test_macro_conflicts import CFG, another_tool, built_panel, buttons_of, panel_module, panel_on
from test_next_step import pasted
from test_save import (
    A,
    AUTOSAVE,
    B,
    BEFORE_SAVE,
    EXTRA_CFG,
    X,
    Y,
    FakeMoonraker,
    console,
    extruder_for,
    read,
)


def assert_no_writes_or_restart(mk, files):
    assert mk.files == files and not mk.uploads and not mk.deletes
    assert 'RESTART' not in mk.scripts


def preview_current():
    assert cli.main(['restore', 'CURRENT=1']) == 0
    return json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())


def confirm_current(plan):
    assert cli.main(['restore', 'CURRENT=1', 'REVIEW=' + plan['id']]) == 0


@pytest.fixture
def current_then_tune(monkeypatch):
    """#178 workflow: save lowered run_current on A and B, SAVE_CONFIG calibration,
    then save Tune registers on A, B and E."""
    cfg_xy = BEFORE_SAVE.replace(
        '[tmc2209 stepper_y]\nuart_pin: PA2\nrun_current: 1.20',
        '[tmc2209 stepper_y]\nuart_pin: PA2\nrun_current: 1.15',
    )
    mk = FakeMoonraker({'printer.cfg': cfg_xy, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.8), ('2209', 'stepper_y', 0.8)])
    mk.files['printer.cfg'] += AUTOSAVE
    run_save(mk, [(X, A), (Y, B)])
    run_save(mk, [], extruder_for(mk))
    mk.scripts.clear()
    mk.uploads.clear()
    return mk


def test_preview_shows_date_motors_currents_restart_warning_and_writes_nothing(
        current_then_tune, monkeypatch):
    monkeypatch.delenv('CHOPPER_SYNC')
    monkeypatch.setattr(cli, 'announce_failure', lambda args, message: None)
    files = dict(current_then_tune.files)
    plan = preview_current()
    assert_no_writes_or_restart(current_then_tune, files)
    assert plan['mode'] == 'current'
    assert re.fullmatch('[0-9a-f]{16}', plan['id'])

    full_text = '\n'.join(plan['lines'])
    assert re.search(r'Restore run_current from save on \d{4}-\d{2}-\d{2} \d{2}:\d{2} \(motors A, B\):',
                     plan['lines'][0])
    assert 'printer.cfg [tmc2209 stepper_x] motor A: run_current 0.80 A -> 1.20 A' in full_text
    assert 'printer.cfg [tmc2209 stepper_y] motor B: run_current 0.80 A -> 1.15 A' in full_text
    assert 'Later driver_* chopper registers stay as saved.' in full_text
    assert 'Confirming will edit printer.cfg and run RESTART.' in full_text
    assert 'does not prove suitability for printing' in full_text

    retune_line = next(line for line in plan['lines'] if ': CHOPPER_TUNE' in line)
    parsed_retune = pasted(retune_line)
    assert parsed_retune.command == 'tune' and parsed_retune.axis == 'xy' and not parsed_retune.save

    console_text = '\n'.join(console(current_then_tune))
    assert 'CHOPPER_RESTORE CURRENT=1 REVIEW=' + plan['id'] in console_text
    assert 'Restore current ready' in console_text


def test_confirm_restores_current_keeps_later_registers_and_invalidates_stale_reviews(
        current_then_tune):
    # Seed active confirmation files and gantry measurement files from the old 0.80 A current.
    for stale_file in ('review.json', 'verify-plan.json', 'repeatability-plan.json'):
        (dataset.RESULTS_HOME / stale_file).write_text('{"id": "1111222233334444"}')
    for gantry_file in ('current.json', 'envelope.json', 'map.json', 'belts.json'):
        (dataset.RESULTS_HOME / gantry_file).write_text('{"A": 1}')
    (dataset.RESULTS_HOME / 'state.json').write_text(
        json.dumps({'x': {'regs': '2/4/5/0'}, 'y': {'regs': '2/6/5/0'}, 'extruder': {'regs': '2/7/5/0'}}))

    plan = preview_current()
    confirm_current(plan)

    parsed = read(current_then_tune.files['printer.cfg'])
    assert parsed['tmc2209 stepper_x']['run_current'] == '1.20'
    assert parsed['tmc2209 stepper_y']['run_current'] == '1.15'
    # Later Tune registers on X, Y and E stay intact, along with SAVE_CONFIG tail.
    assert parsed['tmc2209 stepper_x']['driver_toff'] == str(A.toff)
    assert parsed['tmc2209 stepper_y']['driver_toff'] == str(B.toff)
    assert read(current_then_tune.files['extra.cfg'])['tmc2209 extruder']['driver_toff'] == '7'
    assert current_then_tune.files['printer.cfg'].endswith(AUTOSAVE)
    assert current_then_tune.scripts == ['RESTART']

    # All stale REVIEW tokens and gantry measurement badges are cleared; extruder stays.
    for cleared in ('review.json', 'restore-preview.json', 'verify-plan.json',
                    'repeatability-plan.json', 'current.json', 'envelope.json',
                    'map.json', 'belts.json'):
        assert not (dataset.RESULTS_HOME / cleared).exists()
    assert json.loads((dataset.RESULTS_HOME / 'state.json').read_text()) == {
        'extruder': {'regs': '2/7/5/0'}
    }
    assert analyze.last_restore('A') > 0 and analyze.last_restore('B') > 0
    assert analyze.last_restore('E') == 0.0

    # Reusing the consumed confirmation code is rejected without writes or restart.
    files_after = dict(current_then_tune.files)
    current_then_tune.uploads.clear()
    current_then_tune.scripts.clear()
    with pytest.raises(SystemExit, match='out of date'):
        confirm_current(plan)
    assert_no_writes_or_restart(current_then_tune, files_after)


@pytest.mark.parametrize('next_action', ['backup', 'all', 'new_tune_then_all'])
def test_backup_and_all_continue_working_after_restore_current(current_then_tune, next_action):
    confirm_current(preview_current())
    current_then_tune.scripts.clear()
    current_then_tune.uploads.clear()

    if next_action == 'backup':
        # Last save in current_then_tune was extruder; BACKUP=1 undoes extruder while keeping X/Y.
        assert cli.main(['restore', 'BACKUP=1']) == 0
        assert read(current_then_tune.files['extra.cfg']) == read(EXTRA_CFG)
        parsed = read(current_then_tune.files['printer.cfg'])
        assert parsed['tmc2209 stepper_x']['run_current'] == '1.20'
        assert parsed['tmc2209 stepper_x']['driver_toff'] == str(A.toff)
    elif next_action == 'all':
        assert cli.main(['restore', 'ALL=1']) == 0
        all_plan = json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())
        assert cli.main(['restore', 'ALL=1', 'REVIEW=' + all_plan['id']]) == 0
        parsed = read(current_then_tune.files['printer.cfg'])
        assert parsed['tmc2209 stepper_x']['run_current'] == '1.20'
        assert parsed['tmc2209 stepper_y']['run_current'] == '1.15'
        assert 'driver_toff' not in parsed['tmc2209 stepper_y']
        assert current_then_tune.files['extra.cfg'] == EXTRA_CFG
    else:
        # User follows advice, saves a new Tune on the restored current, then runs ALL=1.
        run_save(current_then_tune, [(X, B)])
        assert cli.main(['restore', 'ALL=1']) == 0
        all_plan = json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())
        assert cli.main(['restore', 'ALL=1', 'REVIEW=' + all_plan['id']]) == 0
        parsed = read(current_then_tune.files['printer.cfg'])
        assert parsed['tmc2209 stepper_x']['run_current'] == '1.20'
        assert parsed['tmc2209 stepper_y']['run_current'] == '1.15'
        assert current_then_tune.files['extra.cfg'] == EXTRA_CFG


def test_multiple_current_saves_restore_only_latest_and_keep_all_series_valid(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.9), ('2209', 'stepper_y', 0.75)])
    run_save(mk, [(X, A), (Y, B)])
    run_save_currents(mk, [('2209', 'stepper_x', 0.7)])
    run_save(mk, [(X, B)])
    mk.scripts.clear()
    mk.uploads.clear()

    plan = preview_current()
    assert '(motor A)' in plan['lines'][0]
    assert any('0.70 A -> 0.90 A' in line for line in plan['lines'])
    assert any(line.endswith(': CHOPPER_TUNE MOTOR=A') for line in plan['lines'])
    confirm_current(plan)

    parsed = read(mk.files['printer.cfg'])
    assert parsed['tmc2209 stepper_x']['run_current'] == '0.90'
    assert parsed['tmc2209 stepper_y']['run_current'] == '0.75'
    assert parsed['tmc2209 stepper_x']['driver_toff'] == str(B.toff)

    # Repeating CURRENT=1 does not jump unjournaled steps; ALL=1 restores the original 1.20 / 1.20.
    files_after = dict(mk.files)
    mk.uploads.clear()
    mk.scripts.clear()
    assert cli.main(['restore', 'CURRENT=1']) == 0
    assert_no_writes_or_restart(mk, files_after)

    assert cli.main(['restore', 'ALL=1']) == 0
    all_plan = json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + all_plan['id']]) == 0
    assert read(mk.files['printer.cfg']) == read(BEFORE_SAVE)


def test_busy_printer_refuses_confirm_without_consuming_preview(current_then_tune):
    plan = preview_current()
    files = dict(current_then_tune.files)
    current_then_tune.printing = True
    with pytest.raises(PrinterBusy):
        confirm_current(plan)
    assert_no_writes_or_restart(current_then_tune, files)
    assert (dataset.RESULTS_HOME / 'restore-preview.json').exists()

    current_then_tune.printing = False
    confirm_current(plan)
    assert read(current_then_tune.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '1.20'


@pytest.mark.parametrize('tamper, expected', [
    ('hand_edit_current', 'run_current changed outside'),
    ('moved_section', 'Config files or motor sections changed'),
    ('changed_driver', 'Config files or motor sections changed'),
    ('added_twin', 'Config files or motor sections changed'),
    ('damaged_journal', 'invalid'),
    ('no_current_in_series', 'No saved run_current change'),
    ('missing_journal', 'No recorded saves'),
    ('interrupted_undo_all', 'Undo all was interrupted'),
])
def test_conflicts_and_invalid_states_stop_before_writing(
        current_then_tune, monkeypatch, tamper, expected):
    mk = current_then_tune
    if tamper == 'hand_edit_current':
        mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(
            'run_current: 0.80', 'run_current: 0.85', 1)
    elif tamper == 'moved_section':
        mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(AUTOSAVE, EXTRA_CFG + AUTOSAVE)
        mk.files['extra.cfg'] = ''
    elif tamper == 'changed_driver':
        mk.files['extra.cfg'] = mk.files['extra.cfg'].replace('tmc2209', 'tmc2240')
    elif tamper == 'added_twin':
        mk.files['extra.cfg'] += '\n[stepper_x1]\n[tmc2209 stepper_x1]\nrun_current: 0.80\n'
    elif tamper == 'damaged_journal':
        rec = json.loads(mk.files[analyze.LAST_SAVE])
        rec['history'][0]['sections']['tmc2209 stepper_x']['run_current']['before'] = []
        mk.files[analyze.LAST_SAVE] = json.dumps(rec)
    elif tamper == 'no_current_in_series':
        mk2 = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
        monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk2)
        run_save(mk2, [(X, A)])
        mk2.uploads.clear()
        mk2.scripts.clear()
        mk = mk2
    elif tamper == 'missing_journal':
        del mk.files[analyze.LAST_SAVE]
    elif tamper == 'interrupted_undo_all':
        rec = json.loads(mk.files[analyze.LAST_SAVE])
        from chopper_autotune import history
        history.write_record(mk, rec, 'restoring')
        mk.uploads.clear()

    files = dict(mk.files)
    with pytest.raises(SystemExit, match=expected):
        cli.main(['restore', 'CURRENT=1'])
    assert_no_writes_or_restart(mk, files)


@pytest.mark.parametrize('bad_args', [
    ['CURRENT=1', 'MOTOR=A'],
    ['CURRENT=1', 'ALL=1'],
    ['CURRENT=1', 'BACKUP=1'],
    ['CURRENT=1', 'DEFAULTS=1'],
    ['CURRENT=1', 'WHOLE_FILES=abcd1234abcd1234'],
])
def test_mixed_restore_flags_with_current_refuse_before_writing(current_then_tune, bad_args):
    files = dict(current_then_tune.files)
    with pytest.raises(SystemExit):
        cli.main(['restore', *bad_args])
    assert_no_writes_or_restart(current_then_tune, files)


def test_interrupted_two_file_upload_and_lost_restart_recover_cleanly(monkeypatch, capsys):
    printer_only_x = BEFORE_SAVE.split('[tmc2209 stepper_y]')[0] + '[include y.cfg]\n'
    y_cfg = '[tmc2209 stepper_y]' + BEFORE_SAVE.split('[tmc2209 stepper_y]')[1]
    y_cfg = y_cfg.replace('run_current: 1.20', 'run_current: 1.10')
    mk = FakeMoonraker({'printer.cfg': printer_only_x, 'y.cfg': y_cfg, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.75), ('2209', 'stepper_y', 0.75)])
    run_save(mk, [(X, A), (Y, B)])
    mk.scripts.clear()
    mk.uploads.clear()

    plan1 = preview_current()
    real_upload = mk.upload_config
    attempted = []

    def fail_second_cfg(name, content):
        if name.endswith('.cfg'):
            attempted.append(name)
            if len(attempted) == 2:
                raise MoonrakerError('lost connection mid-upload')
        real_upload(name, content)

    with monkeypatch.context() as patch:
        patch.setattr(mk, 'upload_config', fail_second_cfg)
        with pytest.raises(MoonrakerError, match='lost connection mid-upload'):
            confirm_current(plan1)
    assert 'RESTART' not in mk.scripts

    # Fresh preview shows first file already back, edits only the remaining file,
    # and still recommends tuning both restored motors once Klipper restarts.
    plan2 = preview_current()
    assert plan2['id'] != plan1['id']
    text2 = '\n'.join(plan2['lines'])
    assert 'already 1.20 A (unchanged)' in text2
    assert 'y.cfg [tmc2209 stepper_y] motor B: run_current 0.75 A -> 1.10 A' in text2
    assert 'Confirming will edit y.cfg and run RESTART.' in text2
    retune2 = next(line for line in plan2['lines'] if ': CHOPPER_TUNE' in line)
    parsed_retune2 = pasted(retune2)
    assert parsed_retune2.command == 'tune' and parsed_retune2.axis == 'xy'

    # Now simulate lost connection on RESTART after y.cfg uploads.
    with monkeypatch.context() as patch:
        patch.setattr(mk, 'gcode', lambda cmd: (_ for _ in ()).throw(MoonrakerError('lost restart')))
        with pytest.raises(MoonrakerError, match='lost restart'):
            confirm_current(plan2)

    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '1.20'
    assert read(mk.files['y.cfg'])['tmc2209 stepper_y']['run_current'] == '1.10'
    assert read(mk.files['y.cfg'])['tmc2209 stepper_y']['driver_toff'] == str(B.toff)

    files_done = dict(mk.files)
    mk.uploads.clear()
    mk.scripts.clear()
    capsys.readouterr()
    assert cli.main(['restore', 'CURRENT=1']) == 0
    assert_no_writes_or_restart(mk, files_done)
    out = capsys.readouterr().out
    assert 'Check the loaded settings' in out and 'RESTART' in out


@pytest.mark.parametrize('channel', ['display', 'console', 'reopen'])
def test_klipperscreen_restore_current_preview_mode_isolation_and_confirm(
        built_panel, tmp_path, panel_module, channel):
    panel = built_panel('')
    buttons_of(panel)['Restore'].tap()
    assert 'Restore current' in buttons_of(panel)
    buttons_of(panel)['Restore current'].tap()
    assert panel.sent == [('CHOPPER_RESTORE CURRENT=1', None)]

    preview_record = {
        'mode': 'current',
        'id': 'a1b2c3d4e5f60718',
        'lines': [
            'Restore run_current from save on 2026-12-27 07:30 (motors A, B):',
            'printer.cfg [tmc2209 stepper_x] motor A: run_current 0.80 A -> 1.20 A',
            'Later driver_* chopper registers stay as saved.',
            'Confirming will edit printer.cfg and run RESTART.',
        ],
    }
    (tmp_path / 'restore-preview.json').write_text(json.dumps(preview_record))
    if channel == 'display':
        panel.process_update('notify_status_update',
                             {'display_status': {'message': 'Restore current ready'}})
    elif channel == 'console':
        panel.process_update('notify_gcode_response', 'Chopper: Restore current ready')
    else:
        buttons_of(panel)['Restore'].tap()

    assert 'Restore current preview' in panel.status.markup
    assert '0.80 A -&gt; 1.20 A' in panel.status.markup or '0.80 A -> 1.20 A' in panel.status.markup
    assert set(buttons_of(panel)) == {'Restore current', 'Keep settings', 'Stop'}

    buttons_of(panel)['Restore current'].tap()
    command, confirm = panel.sent[-1]
    assert command == 'CHOPPER_RESTORE CURRENT=1 REVIEW=' + preview_record['id']
    assert 'restart Klipper' in confirm and 'driver_*' in confirm

    # Mode isolation: an ALL=1 preview file cannot satisfy a Restore current request and vice versa.
    panel2 = built_panel('')
    buttons_of(panel2)['Restore'].tap()
    buttons_of(panel2)['Undo all'].tap()
    dataset.save_json(tmp_path / 'restore-preview.json', preview_record)
    panel2.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    assert 'Cannot read the preview' in panel2.status.markup
    assert 'Undo all' not in buttons_of(panel2)

    # Replaced macro guard blocks Restore current preview too.
    panel3 = built_panel('')
    replaced = panel_on(panel_module, CFG, another_tool(tmp_path, 'CHOPPER_RESTORE'))
    panel3.printer.get_config_section = replaced.printer.get_config_section
    panel3.activate()
    buttons_of(panel3)['⚠ Restore'].tap()
    buttons_of(panel3)['Restore current'].tap()
    assert panel3.sent == [] and 'CHOPPER_RESTORE here runs another tool' in panel3.status.markup


def test_duplicate_run_current_lines_roundtrip_while_keeping_later_registers(monkeypatch):
    dup_cfg = BEFORE_SAVE.replace('run_current: 1.20', 'run_current: 1.00\nrun_current: 1.20', 1)
    mk = FakeMoonraker({'printer.cfg': dup_cfg, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
    run_save(mk, [(X, A)])
    mk.scripts.clear()
    mk.uploads.clear()

    plan = preview_current()
    assert any('0.80 A -> 1.20 A' in line for line in plan['lines'])
    confirm_current(plan)
    assert 'run_current: 1.00\nrun_current: 1.20' in mk.files['printer.cfg']
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['driver_toff'] == str(A.toff)


@pytest.mark.parametrize('trigger', ['on_respond', 'after_first_of_two', 'after_all_uploads'])
def test_print_starting_mid_restore_never_restarts_and_reports_uploaded_files(
        monkeypatch, trigger):
    printer_only_x = BEFORE_SAVE.split('[tmc2209 stepper_y]')[0] + '[include y.cfg]\n'
    y_cfg = '[tmc2209 stepper_y]' + BEFORE_SAVE.split('[tmc2209 stepper_y]')[1]
    y_cfg = y_cfg.replace('run_current: 1.20', 'run_current: 1.10')
    mk = FakeMoonraker({'printer.cfg': printer_only_x, 'y.cfg': y_cfg, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.delenv('CHOPPER_SYNC', raising=False)
    monkeypatch.setattr(cli, 'announce_failure', lambda args, message: None)
    run_save_currents(mk, [('2209', 'stepper_x', 0.75), ('2209', 'stepper_y', 0.75)])
    run_save(mk, [(X, A), (Y, B)])
    mk.scripts.clear()
    mk.uploads.clear()

    plan = preview_current()
    mk.scripts.clear()
    mk.uploads.clear()
    files_before = dict(mk.files)

    real_gcode = mk.gcode
    real_upload = mk.upload_config

    if trigger == 'on_respond':
        def start_print_on_respond(script):
            real_gcode(script)
            if 'Restoring run_current' in script:
                mk.printing = True
        monkeypatch.setattr(mk, 'gcode', start_print_on_respond)
    elif trigger == 'after_first_of_two':
        def start_print_after_first_cfg(name, content):
            real_upload(name, content)
            if name == 'printer.cfg':
                mk.printing = True
        monkeypatch.setattr(mk, 'upload_config', start_print_after_first_cfg)
    else:
        def start_print_after_last_cfg(name, content):
            real_upload(name, content)
            if name == 'y.cfg':
                mk.printing = True
        monkeypatch.setattr(mk, 'upload_config', start_print_after_last_cfg)

    with pytest.raises(PrinterBusy) as stop:
        confirm_current(plan)

    msg = str(stop.value)
    assert 'RESTART' not in mk.scripts
    if trigger == 'on_respond':
        assert mk.files == files_before and not mk.uploads
        assert 'not touching the config' in msg
    elif trigger == 'after_first_of_two':
        assert [u for u in mk.uploads if u.endswith('.cfg')] == ['printer.cfg']
        assert read(mk.files['y.cfg'])['tmc2209 stepper_y']['run_current'] == '0.75'
        assert 'Updated config files: printer.cfg' in msg
        assert 'y.cfg' in msg and 'CHOPPER_RESTORE CURRENT=1' in msg
    else:
        assert [u for u in mk.uploads if u.endswith('.cfg')] == ['printer.cfg', 'y.cfg']
        assert 'Updated config files: printer.cfg, y.cfg' in msg
        assert 'not restarting Klipper during a print' in msg
        assert 'RESTART' in msg


def test_unchanged_preview_keeps_fresh_tune_reviews_plans_and_last_restore_intact(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
    # User restores 1.20 A by hand, then runs a fresh Tune that writes review & plan files.
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('run_current: 0.80', 'run_current: 1.20', 1)
    mk.uploads.clear()
    mk.scripts.clear()

    preserved_files = {
        'review.json': '{"id": "aaaa1111bbbb2222", "motors": "A", "lines": ["A tuned"]}',
        'verify-plan.json': '{"id": "cccc3333dddd4444"}',
        'repeatability-plan.json': '{"id": "eeee5555ffff6666"}',
        'state.json': '{"x": {"regs": "2/4/5/0"}}',
        'current.json': '{"A": {"recommended": 0.9, "threshold": 0.45}}',
        'map.json': '{"A": {"peaks": [50], "dips": [80], "complete": true, "method": "unsmoothed_median"}}',
    }
    dataset.RESULTS_HOME.mkdir(parents=True, exist_ok=True)
    for name, content in preserved_files.items():
        (dataset.RESULTS_HOME / name).write_text(content)
    restore_before = analyze.last_restore('A')

    assert cli.main(['restore', 'CURRENT=1']) == 0
    assert_no_writes_or_restart(mk, mk.files)
    assert analyze.last_restore('A') == restore_before
    for name, content in preserved_files.items():
        path = dataset.RESULTS_HOME / name
        assert path.exists() and path.read_text() == content


def test_disk_full_before_or_after_upload_never_says_no_settings_saved(monkeypatch):
    # Case A: disk_free_status is already (0, 0) when confirm starts -> stops before upload.
    mk_pre = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk_pre)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk_pre, [('2209', 'stepper_x', 0.8)])
    run_save(mk_pre, [(X, A)])
    mk_pre.uploads.clear()
    mk_pre.scripts.clear()
    plan_pre = preview_current()
    files_pre = dict(mk_pre.files)
    with monkeypatch.context() as patch:
        patch.setattr(dataset, 'disk_free_status', lambda _target: (0, 0))
        with pytest.raises(SystemExit) as stop_pre:
            confirm_current(plan_pre)
    msg_pre = str(stop_pre.value)
    assert 'No settings saved' not in msg_pre
    assert 'No config files changed' in msg_pre
    assert_no_writes_or_restart(mk_pre, files_pre)

    # Case B: disk_free_status turns (0, 0) after upload_config -> names changed files & RESTART status.
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
    run_save(mk, [(X, A)])
    mk.uploads.clear()
    mk.scripts.clear()

    plan = preview_current()
    real_upload = mk.upload_config

    def exhaust_disk_after_cfg_upload(name, content):
        real_upload(name, content)
        if name == 'printer.cfg':
            monkeypatch.setattr(dataset, 'disk_free_status', lambda _target: (0, 0))

    monkeypatch.setattr(mk, 'upload_config', exhaust_disk_after_cfg_upload)

    with pytest.raises(SystemExit) as stop:
        confirm_current(plan)

    msg = str(stop.value)
    assert 'No settings saved' not in msg
    assert 'Updated config files (printer.cfg)' in msg
    assert 'Klipper was not restarted' in msg
    assert 'Free disk space' in msg and 'RESTART' in msg
    assert 'RESTART' not in mk.scripts
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '1.20'
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['driver_toff'] == str(A.toff)


@pytest.mark.parametrize('during_record', ['hand_edit', 'print_start'])
def test_concurrent_edit_or_print_during_local_record_restore_stops_before_first_upload(
        current_then_tune, monkeypatch, during_record):
    plan = preview_current()
    current_then_tune.uploads.clear()
    current_then_tune.scripts.clear()
    real_record = analyze._record_restore
    fired = False

    def race_during_local_io(sections):
        nonlocal fired
        real_record(sections)
        if not fired:
            fired = True
            if during_record == 'hand_edit':
                current_then_tune.files['printer.cfg'] += '\n# concurrent owner edit\n'
            else:
                current_then_tune.printing = True

    monkeypatch.setattr(analyze, '_record_restore', race_during_local_io)
    expected_snapshot = None

    if during_record == 'hand_edit':
        with pytest.raises(SystemExit, match='printer.cfg changed during the operation'):
            confirm_current(plan)
        assert current_then_tune.files['printer.cfg'].endswith('\n# concurrent owner edit\n')
        assert read(current_then_tune.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '0.80'
    else:
        expected_snapshot = dict(current_then_tune.files)
        with pytest.raises(PrinterBusy, match='not touching the config'):
            confirm_current(plan)
        assert current_then_tune.files == expected_snapshot

    assert not current_then_tune.uploads and not current_then_tune.deletes
    assert 'RESTART' not in current_then_tune.scripts


def test_upgrade_adding_stock_guard_cfg_preserves_open_two_save_journal_for_current_and_all(
        monkeypatch):
    with open(CFG, encoding='utf-8') as f:
        new_macros = f.read()
    old_macros = new_macros.replace('[include chopper-autotune/chopper_autotune_guard.cf?]\n', '')
    assert old_macros != new_macros

    base_printer = '[include chopper_autotune.cfg]\n' + BEFORE_SAVE
    mk = FakeMoonraker({
        'printer.cfg': base_printer,
        'extra.cfg': EXTRA_CFG,
        'chopper_autotune.cfg': old_macros,
    })
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')

    # Pre-upgrade open series with two saves: CURRENT followed by TUNE.
    run_save_currents(mk, [('2209', 'stepper_x', 0.8), ('2209', 'stepper_y', 0.8)])
    run_save(mk, [(X, A), (Y, B)])
    saved_record = json.loads(mk.files['chopper-autotune/last-save.json'])
    assert 'chopper-autotune/chopper_autotune_guard.cfg' not in saved_record['layout']
    assert 'chopper-autotune/chopper_autotune_guard.cfg' not in saved_record['history'][0]['layout']

    # Simulate git pull + install.sh adding narrow wildcard include and stock guard.cfg.
    mk.files['chopper_autotune.cfg'] = new_macros
    mk.files['chopper-autotune/chopper_autotune_guard.cfg'] = '[chopper_autotune_guard]\n'
    mk.scripts.clear()
    mk.uploads.clear()

    # Checking other files is NOT weakened: an added user file or modified guard.cfg still blocks!
    mk.files['printer.cfg'] = '[include user_added.cfg]\n' + mk.files['printer.cfg']
    mk.files['user_added.cfg'] = '# empty user include\n'
    with pytest.raises(SystemExit, match='Config files or motor sections changed'):
        preview_current()
    del mk.files['user_added.cfg']
    mk.files['printer.cfg'] = mk.files['printer.cfg'].removeprefix('[include user_added.cfg]\n')

    mk.files['chopper-autotune/chopper_autotune_guard.cfg'] = (
        '[chopper_autotune_guard]\n[gcode_macro EXTRA]\ngcode:\n    M118 hi\n'
    )
    with pytest.raises(SystemExit, match='Config files or motor sections changed'):
        preview_current()
    mk.files['chopper-autotune/chopper_autotune_guard.cfg'] = '[chopper_autotune_guard]\n'

    # With stock guard.cfg, both CURRENT=1 and ALL=1 rollbacks succeed cleanly.
    cur_plan = preview_current()
    confirm_current(cur_plan)
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '1.20'
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['driver_toff'] == str(A.toff)

    assert cli.main(['restore', 'ALL=1']) == 0
    all_plan = json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + all_plan['id']]) == 0
    assert read(mk.files['printer.cfg']) == read(base_printer)
