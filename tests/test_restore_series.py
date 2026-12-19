import json
import re

import pytest

from chopper_autotune import analyze, cli, dataset
from chopper_autotune.analyze import run_save, run_save_currents
from chopper_autotune.moonraker import MoonrakerError
from test_save import A, AUTOSAVE, B, BEFORE_SAVE, E, EXTRA_CFG, X, Y, FakeMoonraker, console, read


@pytest.fixture
def series(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
    mk.files['printer.cfg'] += AUTOSAVE
    run_save(mk, [(X, A), (Y, B)])
    run_save(mk, [], {'driver': '2209', 'fields': E.fields()})
    run_save_currents(mk, [('2209', 'stepper_x', 0.7)])
    mk.scripts.clear()
    mk.uploads.clear()
    return mk


def preview(mode='ALL=1'):
    assert cli.main(['restore', mode]) == 0
    return json.loads((dataset.RESULTS_HOME / 'restore-preview.json').read_text())


def confirm(plan):
    assert cli.main(['restore', 'ALL=1', 'REVIEW=' + plan['id']]) == 0


def assert_no_writes_or_restart(mk, files):
    assert mk.files == files and not mk.uploads and not mk.deletes
    assert 'RESTART' not in mk.scripts


def test_preview_shows_the_changes_and_confirmation_without_writing(series, monkeypatch):
    monkeypatch.delenv('CHOPPER_SYNC')
    monkeypatch.setattr(cli, 'announce_failure', lambda args, message: None)
    files = dict(series.files)
    plan = preview()
    assert_no_writes_or_restart(series, files)
    assert re.fullmatch('[0-9a-f]{16}', plan['id'])
    assert 'CHOPPER_RESTORE ALL=1 REVIEW=' + plan['id'] in '\n'.join(console(series))
    changes = '\n'.join(plan['lines'])
    for item in ('printer.cfg', 'stepper_x', 'run_current', '1.20', 'driver_TOFF',
                 'stepper_y', 'extra.cfg', 'extruder'):
        assert item in changes


def test_all_restores_original_values_and_keeps_later_edits(series):
    edit = ('run_current: 0.65', 'run_current: 0.64  # by hand')
    series.files['extra.cfg'] = series.files['extra.cfg'].replace(*edit)
    confirm(preview())
    printer = series.files['printer.cfg']
    assert read(printer) == read(BEFORE_SAVE)
    assert 'driver_toff = 3  # by hand' in printer
    assert printer.endswith(AUTOSAVE)
    assert series.files['extra.cfg'] == EXTRA_CFG.replace(*edit)
    assert series.scripts.count('RESTART') == 1


def test_repeating_backup_stops_after_one_step_and_all_undoes_the_rest(series):
    cli.main(['restore', 'BACKUP=1'])
    printer = read(series.files['printer.cfg'])
    assert printer['tmc2209 stepper_x']['run_current'] == '0.80'
    assert printer['tmc2209 stepper_y']['driver_toff'] == '6'
    assert read(series.files['extra.cfg'])['tmc2209 extruder']['driver_toff'] == '7'
    after_one = dict(series.files)
    cli.main(['restore', 'BACKUP=1'])
    assert series.files == after_one and series.scripts.count('RESTART') == 1
    confirm(preview())
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)
    assert series.files['extra.cfg'] == EXTRA_CFG


@pytest.mark.parametrize('repeat', ['backup', 'confirmation'])
def test_a_closed_series_cannot_be_restored_again(series, repeat):
    plan = preview('--all')
    assert cli.main(['restore', '--all', '--review', plan['id']]) == 0
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)
    files = dict(series.files)
    series.uploads.clear()
    series.scripts.clear()
    if repeat == 'backup':
        assert cli.main(['restore', '--backup']) == 0
    else:
        confirm(plan)
    assert_no_writes_or_restart(series, files)


@pytest.mark.parametrize('mode', ['ALL=1', 'BACKUP=1'])
def test_after_a_lost_restart_the_owner_gets_recovery_steps_without_a_retry(
        series, monkeypatch, capsys, mode):
    plan = preview()

    def disconnect(command):
        assert command == 'RESTART'
        raise MoonrakerError('lost connection')

    with monkeypatch.context() as patch:
        patch.setattr(series, 'gcode', disconnect)
        with pytest.raises(MoonrakerError, match='lost connection'):
            confirm(plan)
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)
    assert series.files['extra.cfg'] == EXTRA_CFG
    files = dict(series.files)
    series.uploads.clear()
    capsys.readouterr()
    assert cli.main(['restore', mode]) == 0
    assert_no_writes_or_restart(series, files)
    message = capsys.readouterr().out
    assert 'Check the loaded settings' in message and 'RESTART' in message


def test_a_stale_code_leaves_the_new_preview_usable(series):
    old = preview()
    run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    current = preview()
    with pytest.raises(SystemExit, match='out of date'):
        confirm(old)
    confirm(current)
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)


@pytest.mark.parametrize('change, reason', [
    ('new save', 'out of date'), ('hand edit', 'run_current')])
def test_an_old_confirmation_cannot_overwrite_a_later_change(series, change, reason):
    plan = preview()
    if change == 'new save':
        run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    else:
        printer = series.files['printer.cfg']
        series.files['printer.cfg'] = printer.replace('run_current: 0.70', 'run_current: 0.60')
    files = dict(series.files)
    series.uploads.clear()
    series.scripts.clear()
    with pytest.raises(SystemExit, match=reason):
        confirm(plan)
    assert_no_writes_or_restart(series, files)


@pytest.mark.parametrize('conflict', ['hand edit', 'moved section', 'changed driver'])
def test_one_conflict_blocks_the_entire_series(series, conflict):
    extra = series.files['extra.cfg']
    if conflict == 'hand edit':
        series.files['extra.cfg'] = extra.replace('driver_TOFF: 7', 'driver_TOFF: 5')
    elif conflict == 'moved section':
        printer = series.files['printer.cfg']
        series.files['printer.cfg'] = printer.replace(AUTOSAVE, extra + AUTOSAVE)
        series.files['extra.cfg'] = ''
    else:
        series.files['extra.cfg'] = extra.replace('tmc2209', 'tmc2240')
    files = dict(series.files)
    with pytest.raises(SystemExit, match='extruder'):
        cli.main(['restore', 'ALL=1'])
    assert_no_writes_or_restart(series, files)


def test_retry_after_an_interruption_only_restores_the_remaining_file(series, monkeypatch):
    plan = preview()
    upload = series.upload_config
    attempted = []

    def interrupt(name, content):
        if name.endswith('.cfg'):
            attempted.append(name)
            if len(attempted) == 2:
                raise MoonrakerError('lost connection')
        upload(name, content)

    with monkeypatch.context() as patch:
        patch.setattr(series, 'upload_config', interrupt)
        with pytest.raises(MoonrakerError, match='lost connection'):
            confirm(plan)
    assert 'RESTART' not in series.scripts
    retry = preview()
    assert retry['id'] != plan['id']
    written, remaining = attempted
    changes = '\n'.join(retry['lines'])
    assert written not in changes and remaining in changes
    confirm(retry)
    assert [name for name in series.uploads if name.endswith('.cfg')] == attempted
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)
    assert series.files['extra.cfg'] == EXTRA_CFG
    assert series.scripts.count('RESTART') == 1


@pytest.mark.parametrize('args', [
    ['ALL=1', 'MOTOR=A'], ['ALL=1', 'BACKUP=1'], ['ALL=1', 'DEFAULTS=1'],
    ['ALL=1', 'WHOLE_FILES=abcd'], ['BACKUP=1', 'REVIEW=abcd'], ['DEFAULTS=1', 'REVIEW=abcd']])
def test_mixed_restore_modes_do_not_write(series, args):
    files = dict(series.files)
    with pytest.raises(SystemExit):
        cli.main(['restore', *args])
    assert_no_writes_or_restart(series, files)


def test_busy_printer_can_confirm_the_same_preview_when_idle(series):
    from chopper_autotune.collect import PrinterBusy
    plan = preview()
    files = dict(series.files)
    series.printing = True
    with pytest.raises(PrinterBusy):
        confirm(plan)
    assert_no_writes_or_restart(series, files)
    series.printing = False
    confirm(plan)
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)


def test_interrupted_close_requires_finishing_the_series_before_another_save(series, monkeypatch):
    plan = preview()
    upload = series.upload_config

    def interrupt(name, content):
        if name == analyze.LAST_SAVE and json.loads(content)['status'] == 'closed':
            raise MoonrakerError('lost connection')
        upload(name, content)

    with monkeypatch.context() as patch:
        patch.setattr(series, 'upload_config', interrupt)
        with pytest.raises(MoonrakerError, match='lost connection'):
            confirm(plan)
    files = dict(series.files)
    series.uploads.clear()
    with pytest.raises(SystemExit, match='interrupted'):
        cli.main(['restore', 'BACKUP=1'])
    with pytest.raises(SystemExit, match='interrupted'):
        run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    assert_no_writes_or_restart(series, files)
    confirm(preview())
    assert series.uploads == [analyze.LAST_SAVE]
    assert series.scripts == ['RESTART']


def test_a_new_series_starts_from_the_new_working_current(series):
    confirm(preview())
    series.files['printer.cfg'] = series.files['printer.cfg'].replace('1.20', '1.10')
    run_save_currents(series, [('2209', 'stepper_x', 0.9)])
    confirm(preview())
    assert read(series.files['printer.cfg'])['tmc2209 stepper_x']['run_current'] == '1.10'
    assert series.files['chopper-autotune/originals/printer.cfg.bak'] == BEFORE_SAVE


@pytest.fixture
def legacy(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    monkeypatch.setenv('CHOPPER_SYNC', '1')
    run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
    old = json.loads(mk.files[analyze.LAST_SAVE])
    mk.files[analyze.LAST_SAVE] = json.dumps({k: old[k] for k in ('time', 'copies', 'sections')})
    return mk


@pytest.mark.parametrize('another_save', [False, True])
def test_an_old_single_save_is_the_first_known_step(legacy, another_save):
    mk = legacy
    # The legacy save only copied printer.cfg. The stepper itself can live elsewhere.
    mk.files['extra.cfg'] += '\n[stepper_x]\nmicrosteps: 16\n'
    if another_save:
        run_save(mk, [(X, A)])
    confirm(preview())
    assert read(mk.files['printer.cfg']) == read(BEFORE_SAVE)
    cli.main(['restore', 'BACKUP=1'])
    assert read(mk.files['printer.cfg']) == read(BEFORE_SAVE)


@pytest.mark.parametrize('extruder', [False, True])
def test_closing_a_series_keeps_new_measurements_on_an_already_restored_axis(legacy, extruder):
    cli.main(['restore', 'BACKUP=1'])
    if extruder:
        run_save(legacy, [], {'driver': '2209', 'fields': E.fields()})
    current = dataset.RESULTS_HOME / 'current.json'
    current.write_text('{"A": {"recommended": 0.9}}')
    restored = analyze.last_restore('A')
    confirm(preview())
    assert current.exists() and analyze.last_restore('A') == restored


@pytest.mark.parametrize('another_save', [False, True])
@pytest.mark.parametrize('driver', ['', '[tmc2209 stepper_x1]\nrun_current: 0.80\n'])
def test_an_old_save_cannot_restore_only_one_motor_of_a_new_pair(legacy, another_save, driver):
    legacy.files['extra.cfg'] += '\n[stepper_x1]\n' + driver
    if another_save:
        run_save(legacy, [(Y, B)])
    files = dict(legacy.files)
    legacy.uploads.clear()
    legacy.scripts.clear()
    with pytest.raises(SystemExit, match='stepper_x'):
        preview()
    assert_no_writes_or_restart(legacy, files)


def test_a_damaged_earlier_step_blocks_writes_and_both_restores(series):
    record = json.loads(series.files[analyze.LAST_SAVE])
    current = record['history'][0]['sections']['tmc2209 stepper_x']['run_current']
    current['before'] = ['run_current: 1.99\n']
    series.files[analyze.LAST_SAVE] = json.dumps(record)
    files = dict(series.files)
    with pytest.raises(SystemExit, match='invalid'):
        preview()
    with pytest.raises(SystemExit, match='invalid'):
        cli.main(['restore', 'BACKUP=1'])
    with pytest.raises(SystemExit, match='invalid'):
        run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    assert_no_writes_or_restart(series, files)


def test_a_manual_change_between_saves_is_not_erased(series):
    series.files['printer.cfg'] = series.files['printer.cfg'].replace('0.70', '0.66')
    run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    files = dict(series.files)
    series.uploads.clear()
    series.scripts.clear()
    with pytest.raises(SystemExit, match='run_current'):
        preview()
    assert_no_writes_or_restart(series, files)
    series.files['printer.cfg'] = series.files['printer.cfg'].replace('0.60', '1.20')
    confirm(preview())
    assert read(series.files['printer.cfg']) == read(BEFORE_SAVE)


@pytest.mark.parametrize('comment', ['  # tuned', '  ; tuned'])
def test_all_ignores_formatting_and_keeps_comments_in_a_series(series, comment):
    printer = series.files['printer.cfg'].replace('run_current: 0.70', 'run_current = 0.70' + comment)
    series.files['printer.cfg'] = printer.replace('\n', '\r\n')
    run_save_currents(series, [('2209', 'stepper_x', 0.6)])
    printer = series.files['printer.cfg']
    assert comment in printer and '\n' not in printer.replace('\r\n', '')
    series.files['printer.cfg'] = printer.replace('driver_HEND: 2', 'driver_HEND: 2  # tested')
    confirm(preview())
    restored = series.files['printer.cfg']
    assert read(restored) == read(BEFORE_SAVE)
    assert comment in restored and '# tested' in restored and '# by hand' in restored
    assert '\n' not in restored.replace('\r\n', '')
    assert restored.endswith(AUTOSAVE.replace('\n', '\r\n'))
