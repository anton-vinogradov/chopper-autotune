"""KlipperScreen should be usable even with interrupted or older measurements."""
import json

import pytest

from test_macro_conflicts import (built_panel, buttons_of, panel_module, request_undo,
                                  request_verify, verify_panel)


@pytest.mark.parametrize('bad', [
    None, [], {'A': 100, 'B': 0}, {'A': 100, 'B': '100'}, {'A': True, 'B': 42},
    {'A': 100, 'B': float('nan')}, {'A': 100, 'B': float('inf')}, {'A': 100, 'B': -10},
])
def test_bad_files_never_break_results_or_mark_a_step_done(
        panel_module, built_panel, tmp_path, monkeypatch, bad):
    for name in ('STATE', 'BELTS_STATE', 'ENVELOPE_STATE', 'MAP_STATE', 'CURRENT_STATE'):
        path = tmp_path / name
        path.write_text(json.dumps(bad))
        monkeypatch.setattr(panel_module, name, path)
    panel = built_panel('[tmc2209 stepper_x]\ndriver_toff: 7\n')
    buttons_of(panel)['Results'].tap()
    assert not any(panel.step_states().values())
    assert 'Stop' in buttons_of(panel) and 'Hz' not in panel.status.markup


def test_bad_nested_entries_do_not_hide_valid_results(panel_module, built_panel, tmp_path, monkeypatch):
    for name, entries in {
        'STATE': {'x': {'regs': '2/7/5/0', 'own': True, 'speed': 50, 'quieter': 1e-320},
                  'y': 'unknown'},
        'CURRENT_STATE': {'A': {'threshold': 0.4}, 'B': {'threshold': 0.45, 'recommended': 0.9}},
        'MAP_STATE': {'A': {'complete': True, 'method': 'unsmoothed_median', 'peaks': None, 'dips': [50]},
                      'B': {'complete': True, 'method': 'unsmoothed_median', 'peaks': [80], 'dips': [55]}},
        'ENVELOPE_STATE': {'A': None, 'B': {'speed': '300+', 'accel': '7.5k'},
                           'recommend': {'per_axis': {'max_x_velocity': 200}}},
    }.items():
        path = tmp_path / name
        path.write_text(json.dumps(entries))
        monkeypatch.setattr(panel_module, name, path)
    panel = built_panel('[tmc2209 stepper_x]\ndriver_toff: 7\n[tmc2209 stepper_y]\nrun_current: 1.2\n')
    text = panel.results_text()
    assert 'B 0.45A' in text and 'map B' in text and 'B 300+ mm/s' in text
    assert 'map A' not in text and '[printer]' not in text and '@50' not in text


def test_old_belt_estimates_are_not_presented_as_measured_frequencies(
        panel_module, built_panel, tmp_path, monkeypatch):
    # A previous release halved some peaks, so 55 can mean a measured 110 Hz.
    path = tmp_path / 'belts.json'
    path.write_text(json.dumps({'A': 55, 'B': 56}))
    monkeypatch.setattr(panel_module, 'BELTS_STATE', path)
    panel = built_panel('')
    text = panel.results_text()
    assert not panel.step_states()['Belts']
    assert 'Repeat Belts' in text and '55' not in text and '56' not in text
    assert json.loads(path.read_text()) == {'A': 55, 'B': 56}


def test_only_plucks_supply_measured_belt_peaks(panel_module, built_panel, tmp_path, monkeypatch):
    from chopper_autotune import belts
    from test_belts import sweep_run
    monkeypatch.setattr(panel_module, 'BELTS_STATE', belts.STATE)
    panel = built_panel('')
    sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'})
    assert belts.load_state(belts.SWEEP_STATE) == {'A': 100, 'B': 100}
    assert not panel.step_states()['Belts'] and 'Hz' not in panel.results_text()

    belts.save_state(110., 112.)
    sweep_run(monkeypatch, tmp_path, {'accel_chip': 'adxl345'})
    text = panel.results_text()
    assert 'A 110 / B 112 Hz' in text and 'Harmonic unknown' in text
    assert 'tension' not in text and panel.step_states()['Belts']


@pytest.mark.parametrize('metadata', [
    {'harmonic_order': None}, {'gap_pct': 0.}, {'gap_pct': '0', 'harmonic_order': None},
    {'gap_pct': float('nan'), 'harmonic_order': None}, {'gap_pct': 0., 'harmonic_order': 2},
    {'gap_pct': 0., 'harmonic_order': None, 'A': 0.1, 'B': 0.1},
])
def test_bad_belt_metadata_cannot_confirm_a_pluck(panel_module, built_panel, tmp_path, monkeypatch,
                                                 metadata):
    path = tmp_path / 'belts.json'
    path.write_text(json.dumps({'A': 110., 'B': 110., **metadata}))
    monkeypatch.setattr(panel_module, 'BELTS_STATE', path)
    panel = built_panel('')
    assert not panel.step_states()['Belts'] and 'Hz' not in panel.results_text()


@pytest.mark.parametrize('driver, registers', [('2209', '2/7/5/0'), ('2240', '2/7/5/2/4')])
def test_partial_registers_show_driver_defaults_without_claiming_a_tune(
        built_panel, driver, registers):
    panel = built_panel(''.join('[tmc%s stepper_%s]\ndriver_toff: 7\n' % (driver, axis)
                                for axis in 'xy'))
    assert panel.tuned_registers('stepper_x') == registers
    table = panel.register_table()
    assert registers + '*' in table and '* includes defaults' in table
    assert not panel.step_states()['Tune']


def test_tune_counts_retained_defaults_and_expires_after_a_current_change(
        panel_module, built_panel, monkeypatch):
    from chopper_autotune import dataset
    from test_verify_front import connect_printer
    from test_klipper_front import SOURCES, printer_cfg
    from test_rail import resonance_at, tune_through
    resonance_at(monkeypatch)
    printer = connect_printer(monkeypatch, SOURCES[-1], printer_cfg())
    tune_through(printer, monkeypatch, ['--no-raw', '--tbl', '2',
                                       '--toff', '3', '--hstrt', '5', '--hend', '0'])
    monkeypatch.setattr(panel_module, 'STATE', dataset.RESULTS_HOME / 'state.json')
    panel = built_panel(printer_cfg())
    assert panel.step_states()['Tune']
    changed = built_panel(printer_cfg().replace('run_current: 0.8', 'run_current: 0.6', 1))
    assert not changed.step_states()['Tune']


def test_tune_follows_autotune_profiles_and_the_actual_drivers_on_each_axis(
        panel_module, built_panel, monkeypatch):
    from chopper_autotune import dataset, tune
    state = dataset.RESULTS_HOME / 'state.json'
    monkeypatch.setattr(panel_module, 'STATE', state)
    dataset.save_json(state, {axis: dict(regs='2/3/5/0') for axis in 'xy'})
    motion = '[%s]\nmicrosteps: 16\n[tmc2209 %s]\nrun_current: 0.8\n'
    cfg = ''.join(motion % (name, name) for name in ('stepper_x', 'stepper_y'))
    extra = motion % ('stepper_x1', 'stepper_x1')
    profile = '[autotune_tmc stepper_x]\ntuning_goal: performance\n'
    runs = [dict(axis=axis, driver='2209', motor_settings={
        'stepper_' + axis: dict(run_current=0.8, microsteps=16, interpolate=True)}) for axis in 'xy']
    settings = {'autotune_tmc stepper_x': {'tuning_goal': 'performance'}}
    tune.record_completed_tune(runs, settings)
    assert built_panel(cfg + profile).step_states()['Tune']
    assert not built_panel(cfg).step_states()['Tune']
    assert not built_panel(cfg + profile.replace('performance', 'silent')).step_states()['Tune']
    assert not built_panel(cfg + profile + extra).step_states()['Tune']
    runs[0]['motor_settings']['stepper_x1'] = dict(runs[0]['motor_settings']['stepper_x'])
    settings['autotune_tmc stepper_x1'] = {'tuning_goal': 'silent'}
    tune.record_completed_tune(runs, settings)
    rail = cfg + profile + extra + '[autotune_tmc stepper_x1]\ntuning_goal: silent\n'
    assert built_panel(rail).step_states()['Tune']
    assert not built_panel(rail.replace('silent', 'performance')).step_states()['Tune']
    assert not built_panel(cfg + profile).step_states()['Tune']


@pytest.mark.parametrize('change', ['run_current: 0.6', 'driver_TOFF: 6', 'interpolate: False'])
def test_tune_settings_changed_on_a_leave_only_b_available_to_verify(
        verify_panel, built_panel, change, monkeypatch, capsys):
    from test_klipper_front import SOURCES
    from test_verify_front import connect_printer
    _, printer = verify_panel
    cfg = printer.files['printer.cfg']
    if change.startswith('run_current'):
        cfg = cfg.replace('run_current: 0.8', change, 1)
    else:
        cfg = cfg.replace('[tmc2209 stepper_x]', '[tmc2209 stepper_x]\n' + change)
    restarted = connect_printer(monkeypatch, SOURCES[-1], cfg)
    panel = built_panel(cfg)
    buttons_of(panel)['Results'].tap()
    buttons = buttons_of(panel)
    assert 'Save AB' not in buttons and 'Verify A' not in buttons
    assert 'Settings changed for A' in panel.status.markup
    assert {'Stop', 'Keep settings', 'Verify B'} <= buttons.keys()
    request_verify(panel, 'B', capsys)
    assert not restarted.front.moves and not restarted.uploads


@pytest.mark.parametrize('action', ['Save AB', 'Verify A'])
def test_tune_action_rechecks_loaded_settings_after_results_open(verify_panel, built_panel, action):
    panel, printer = verify_panel
    cfg = printer.files['printer.cfg'].replace('microsteps: 16', 'microsteps: 32', 1)
    panel._screen.printer = built_panel(cfg).printer
    buttons_of(panel)[action].tap()
    assert not panel.sent
    assert 'Reopen Results' in panel.status.markup


def test_tune_save_checks_every_driver_on_the_rail(built_panel, monkeypatch, panel_module):
    from chopper_autotune import review
    from test_klipper_front import SOURCES, awd_cfg
    from test_rail import resonance_at, tune_through
    from test_tune_review import COMPARE_TOFF
    from test_verify_front import connect_printer
    cfg = awd_cfg('voron-2209')
    printer = connect_printer(monkeypatch, SOURCES[-1], cfg)
    resonance_at(monkeypatch)
    tune_through(printer, monkeypatch, COMPARE_TOFF)
    monkeypatch.setattr(panel_module, 'REVIEW', review.path())
    panel = built_panel(cfg)
    buttons_of(panel)['Results'].tap()
    assert 'Save AB' in buttons_of(panel)
    changed = cfg.replace('[tmc2209 stepper_y1]', '[tmc2209 stepper_y1]\ndriver_TOFF: 5')
    panel = built_panel(changed)
    buttons_of(panel)['Results'].tap()
    assert 'Save AB' not in buttons_of(panel)
    assert 'Settings changed for B' in panel.status.markup


def test_invalid_undo_preview_keeps_advanced_after_reopening_restore(built_panel, tmp_path):
    panel = built_panel('')
    request_undo(panel)
    buttons_of(panel)['Restore'].tap()
    (tmp_path / 'restore-preview.json').write_text('{')
    panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    assert 'Cannot read the preview' in panel.status.markup
    buttons_of(panel)['Advanced'].tap()
    assert {'Back', 'Current', 'Stop'} <= buttons_of(panel).keys()


def test_incomplete_tune_snapshot_cannot_offer_a_save(built_panel, tmp_path):
    panel = built_panel('[stepper_x]\nmicrosteps: 16\n[tmc2209 stepper_x]\nrun_current: 0.8\n')
    incomplete = dict(driver='2209', settings={
        'stepper_x': dict(run_current=0.8, microsteps=16, interpolate=True)})
    record = dict(id='1234567812345678', lines=['Measured'], motors='A', tune_settings={'A': incomplete})
    (tmp_path / 'review.json').write_text(json.dumps(record))
    buttons_of(panel)['Results'].tap()
    assert 'Measured' in panel.status.markup
    assert not {'Save A', 'Verify A'} & buttons_of(panel).keys()


@pytest.mark.parametrize('kind, motor, stepper, cfg', [
    ('current', 'A', 'stepper_x', '[stepper_x]\nmicrosteps: 16\nrotation_distance: 40\n'),
    ('extruder', 'E', 'extruder', '[extruder]\nmicrosteps: 16\nrotation_distance: 40\n'),
])
def test_old_measurement_shows_the_result_but_cannot_offer_a_save_on_changed_settings(
        built_panel, tmp_path, kind, motor, stepper, cfg):
    cfg += '[tmc2240 %s]\nrun_current: 0.8\ndriver_slope_control: 1\n' % stepper
    before = dict(driver='2240', run_current=0.8, microsteps=16, interpolate=True, slope_control=1,
                  rotation_distance=40, stealthchop_threshold=0, autotune=None,
                  registers=dict(tbl=2, toff=3, hstrt=5, hend=2, tpfd=4))
    review = dict(kind=kind, id='1234567812345678', lines=['Measured'], motors=motor,
                  settings={motor: before})
    (tmp_path / 'review.json').write_text(json.dumps(review))
    for old, new in [('0.8', '0.5'), ('microsteps: 16', 'microsteps: 32'),
                     ('slope_control: 1', 'slope_control: 2')]:
        panel = built_panel(cfg.replace(old, new))
        buttons_of(panel)['Results'].tap()
        assert 'Measured' in panel.status.markup and 'changed' in panel.status.markup
        assert 'Save ' + motor not in buttons_of(panel)
    current = built_panel(cfg)
    buttons_of(current)['Results'].tap()
    assert 'Save ' + motor in buttons_of(current)


def test_extruder_mark_requires_matching_measurement_and_no_later_rollback(
        panel_module, built_panel, tmp_path):
    cfg = '[extruder]\nmicrosteps: 16\nrotation_distance: 40\n[tmc2209 extruder]\nrun_current: 0.5\n'
    winner = dict(tbl=2, toff=4, hstrt=5, hend=0)
    state = dict(driver='2209', fields=winner,
                 before=dict(driver='2209', run_current=0.5, microsteps=16, interpolate=True,
                             rotation_distance=40, stealthchop_threshold=0, autotune=None,
                             registers=dict(winner, toff=3)))
    state['id'] = panel_module.Panel.code([[], [state]])
    (tmp_path / 'extruder.json').write_text(json.dumps(state))
    assert not built_panel(cfg).step_states()['Extruder']
    applied = cfg + 'driver_toff: 4\n'
    assert built_panel(applied).step_states()['Extruder']
    assert not built_panel(applied.replace('0.5', '0.6')).step_states()['Extruder']
    (tmp_path / 'restored.json').write_text(json.dumps({'E': 1e10}))
    assert not built_panel(applied).step_states()['Extruder']


def test_locked_job_blocks_repeat_taps_but_never_stop_or_a_later_run(
        built_panel, panel_module, tmp_path, monkeypatch):
    import fcntl
    import os
    from test_macro_conflicts import REVIEW

    timers = {}

    def add_timer(delay, callback):
        timers[len(timers) + 1] = callback
        return len(timers)

    monkeypatch.setattr(panel_module.GLib, 'timeout_add_seconds', add_timer)
    monkeypatch.setattr(panel_module.GLib, 'source_remove', timers.pop)
    panel = built_panel('')
    panel.activate()
    panel.activate()
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    (tmp_path / '.running').write_text('tune')
    fd = os.open(tmp_path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        assert timers[1]()
        buttons_of(panel)['Tune'].tap()
        assert 'running' in panel.status.markup
        buttons_of(panel)['Results'].tap()
        buttons_of(panel)['Verify B'].tap()
        assert not panel.sent
        buttons_of(panel)['Stop'].tap()
        assert panel.sent == [('CHOPPER_STOP', None)]
    finally:
        os.close(fd)
    # A stale marker is harmless after a process exits.
    assert timers[1]()
    buttons_of(panel)['Tune'].tap()
    assert panel.sent[-1][0] == 'CHOPPER_TUNE MOTOR=AB'
    panel.deactivate()
    assert not timers


def test_progress_does_not_reread_json_but_changed_measurements_refresh_marks(
        built_panel, panel_module, tmp_path, monkeypatch):
    path = tmp_path / 'belts.json'
    monkeypatch.setattr(panel_module, 'BELTS_STATE', path)
    panel = built_panel('')
    with monkeypatch.context() as patch:
        patch.setattr(panel, 'load_json', lambda file: pytest.fail('progress read ' + str(file)))
        for index in range(10):
            panel.process_update('notify_status_update', {'display_status': {'message': str(index)}})
    path.write_text(json.dumps({'A': 90, 'B': 90, 'harmonic_order': None, 'gap_pct': 0.}))
    assert panel.refresh_operation()
    buttons_of(panel)['Advanced'].tap()
    assert '✓ Belts' in buttons_of(panel)


def test_current_review_stays_available_for_a_matching_autotune_profile(built_panel, tmp_path):
    cfg = ('[stepper_x]\nmicrosteps: 16\n[tmc2209 stepper_x]\nrun_current: 0.8\n'
           '[autotune_tmc stepper_x]\ntuning_goal: performance\n')
    before = dict(driver='2209', run_current=0.8, microsteps=16, interpolate=True,
                  autotune='performance', registers=dict(tbl=2, toff=3, hstrt=5, hend=0))
    review = dict(kind='current', id='1234567812345678', lines=['Measured'], motors='A',
                  settings={'A': before})
    (tmp_path / 'review.json').write_text(json.dumps(review))
    panel = built_panel(cfg)
    buttons_of(panel)['Results'].tap()
    assert 'Save A' in buttons_of(panel)
    changed = built_panel(cfg.replace('performance', 'silent'))
    buttons_of(changed)['Results'].tap()
    assert 'Save A' not in buttons_of(changed)
