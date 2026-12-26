import http.client
import json
import os
import re
import time
from datetime import datetime

import pytest

from chopper_autotune import tmc
from chopper_autotune.analyze import LAST_SAVE, register_options, run_save, updated_options

CFG = """[include mainsail.cfg]

[tmc2209 stepper_x]
uart_pin: PC11
run_current: 1.8
# driver_TBL: 0
driver_TOFF: 3
driver_hend: 13

[tmc2209 stepper_y]
uart_pin: PC11
driver_TOFF: 5
"""

FIELDS = {'tbl': 0, 'toff': 8, 'hstrt': 7, 'hend': 5}


def test_updated_options_replaces_and_inserts():
    out = updated_options(CFG, 'tmc2209 stepper_x', register_options(FIELDS))
    x_section = out.split('[tmc2209 stepper_y]')[0]
    assert 'driver_TBL: 0\ndriver_TOFF: 8\ndriver_HSTRT: 7\ndriver_HEND: 5\n' in x_section
    assert '# driver_TBL: 0' in x_section          # commented history is kept
    assert x_section.count('driver_TOFF') == 1     # active line replaced, not duplicated
    assert 'driver_hend: 13' not in x_section      # replaced case-insensitively
    assert 'run_current: 1.8' in x_section
    # the other section is untouched
    assert 'driver_TOFF: 5' in out.split('[tmc2209 stepper_y]')[1]


def test_updated_options_errors():
    with pytest.raises(SystemExit, match='not found'):
        updated_options(CFG, 'tmc2209 stepper_z', register_options(FIELDS))
    doubled = CFG + '\n[tmc2209 stepper_x]\nuart_pin: PC10\n'
    with pytest.raises(SystemExit, match='2 times'):
        updated_options(doubled, 'tmc2209 stepper_x', register_options(FIELDS))


class FakeMoonraker:
    def __init__(self, files, printing=False, settings=None, commands=None):
        self.files = dict(files)
        self.printing = printing
        self.config_settings = settings or {}
        self.commands = commands
        self.uploads = []
        self.deletes = []
        self.scripts = []

    def settings(self):
        return self.config_settings

    def accepted_commands(self):
        return self.commands

    def is_printing(self):
        return self.printing

    def list_config_files(self):
        return list(self.files)

    def download_config(self, name, missing_ok=False):
        return self.files.get(name) if missing_ok else self.files[name]

    def upload_config(self, name, content):
        self.uploads.append(name)
        self.files[name] = content

    def delete_config(self, name):
        self.deletes.append(name)
        del self.files[name]

    def gcode(self, script):
        self.scripts.append(script)

    def set_tmc_fields(self, stepper, fields):             # as Moonraker sends it
        self.gcode(tmc.set_fields_script(stepper, fields))


def test_run_save_backs_up_edits_and_restarts(capsys):
    mk = FakeMoonraker({'printer.cfg': CFG, 'mainsail.cfg': '[respond]\n'})
    run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))])

    assert mk.uploads == ['chopper-autotune/backups/printer.cfg.bak', LAST_SAVE, 'printer.cfg']
    assert mk.files['chopper-autotune/backups/printer.cfg.bak'] == CFG
    assert 'driver_TOFF: 8' in mk.files['printer.cfg']
    assert mk.scripts == ['RESTART']
    assert 'Saved the new registers to printer.cfg' in capsys.readouterr().out


def test_an_edit_during_the_backup_survives_the_save(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    upload = mk.upload_config

    def calibrate(name, text):
        upload(name, text)
        if name == LAST_SAVE:
            mk.files['printer.cfg'] += AUTOSAVE

    monkeypatch.setattr(mk, 'upload_config', calibrate)
    with pytest.raises(SystemExit, match='printer.cfg changed'):
        run_save(mk, [(X, A)])
    assert mk.files['printer.cfg'] == BEFORE_SAVE + AUTOSAVE
    assert 'RESTART' not in mk.scripts


def test_run_save_refuses_when_printing():
    mk = FakeMoonraker({'printer.cfg': CFG}, printing=True)
    with pytest.raises(SystemExit, match='busy printing'):
        run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == []


@pytest.mark.parametrize('operation', ['save', 'apply', 'restore', 'move copies'])
@pytest.mark.parametrize('state, message', [
    ('paused', 'paused'), (None, 'missing print_stats.state'), ('unknown', 'unknown print_stats.state'),
    (OSError('disconnected'), 'disconnected'),
])
def test_moonraker_refuses_changes_without_an_idle_printer(monkeypatch, operation, state, message):
    import io
    import urllib.parse

    from chopper_autotune import analyze
    from chopper_autotune.moonraker import Moonraker

    def urlopen(req, timeout):
        assert req.get_method() == 'GET'
        path = urllib.parse.urlsplit(req.full_url)
        if path.path == '/printer/objects/list':
            result = {'objects': ['print_stats', 'virtual_sdcard', 'idle_timeout']}
        else:
            assert path.path == '/printer/objects/query'
            assert urllib.parse.parse_qs(path.query) == {
                'print_stats': ['state'], 'pause_resume': ['is_paused'], 'idle_timeout': ['state']}
            if isinstance(state, Exception):
                raise state
            result = {'status': {'print_stats': {'state': state}, 'idle_timeout': {'state': 'Idle'}}}
        return io.BytesIO(json.dumps({'result': result}).encode())

    monkeypatch.setattr('urllib.request.urlopen', urlopen)
    mk = FakeMoonraker({'printer.cfg': CFG})
    if operation == 'move copies':
        mk.files['printer.chopper-backup.cfg'] = CFG
    mk.is_printing = Moonraker().is_printing
    combo = tmc.Chopper(**FIELDS)
    with pytest.raises(SystemExit, match=message):
        if operation == 'save':
            run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, combo)])
        elif operation == 'apply':
            analyze.run_apply(mk, '2209', ['stepper_x'], combo)
        elif operation == 'restore':
            backup(mk, monkeypatch)
        else:
            analyze.move_old_copies(mk)
    assert not mk.scripts and not mk.uploads and not mk.deletes


def test_run_save_refuses_a_winner_klipper_would_not_load():
    # a TMC2660 winner from an older dataset with raw hstrt + hend 16..18: saving it
    # would keep Klipper from starting, so nothing is written
    mk = FakeMoonraker({'printer.cfg': CFG.replace('tmc2209', 'tmc2660')})
    with pytest.raises(SystemExit, match='Klipper refuses'):
        run_save(mk, [({'driver': '2660', 'stepper': 'stepper_x'}, tmc.Chopper(2, 4, 7, 9))])
    assert mk.uploads == [] and mk.scripts == []


def test_run_save_refuses_genuinely_ambiguous_sections():
    # both files are actually loaded (printer.cfg includes extra.cfg) and both carry
    # the section -> genuine ambiguity, refuse
    files = {'printer.cfg': '[include extra.cfg]\n' + CFG,
             'extra.cfg': '[tmc2209 stepper_x]\nrun_current: 1\n'}
    mk = FakeMoonraker(files)
    with pytest.raises(SystemExit, match='several files'):
        run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))])


def test_run_save_ignores_unincluded_dated_backups():
    # Mainsail/SAVE_CONFIG leftovers carry the same section but are not [include]d;
    # they must not block or receive the save
    files = {'printer.cfg': CFG,
             'mainsail.cfg': '[respond]\n',
             'printer-20250922_211125.cfg': CFG,
             'printer-20260307_201242.cfg': CFG}
    mk = FakeMoonraker(files)
    run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == ['chopper-autotune/backups/printer.cfg.bak', LAST_SAVE, 'printer.cfg']
    assert 'driver_TOFF: 8' in mk.files['printer.cfg']
    # the dated backups are untouched
    assert mk.files['printer-20250922_211125.cfg'] == CFG


def test_run_save_ignores_its_own_backups():
    mk = FakeMoonraker({'printer.cfg': CFG})
    item = [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))]
    run_save(mk, item)
    mk.uploads.clear()
    # the copy now sits in the config folder with the same section: must not confuse a re-save
    run_save(mk, item)
    first = 'chopper-autotune/originals/printer.cfg.bak'
    assert mk.uploads == [first, 'chopper-autotune/backups/printer.cfg.bak', LAST_SAVE, 'printer.cfg']
    mk.uploads.clear()
    run_save(mk, item)
    assert first not in mk.uploads
    assert mk.files[first] == CFG


def test_run_save_uploads_all_backups_before_edits():
    files = {'printer.cfg': '[include extra.cfg]\n' + CFG,
             'extra.cfg': '[tmc2209 stepper_z]\nuart_pin: PC10\ndriver_TOFF: 4\n'}
    mk = FakeMoonraker(files)
    run_save(mk, [
        ({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5)),
        ({'driver': '2209', 'stepper': 'stepper_z'}, tmc.Chopper(1, 6, 5, 4)),
    ])
    assert mk.uploads[:3] == ['chopper-autotune/backups/printer.cfg.bak',
                              'chopper-autotune/backups/extra.cfg.bak', LAST_SAVE]
    assert set(mk.uploads[3:]) == {'printer.cfg', 'extra.cfg'}
    assert mk.scripts == ['RESTART']
    assert 'driver_TOFF: 6' in mk.files['extra.cfg']


CONFIG_WITH_TUNING = """[tmc2209 stepper_x]
uart_pin: PA1
run_current: 1.0
driver_TBL: 0
driver_TOFF: 2
driver_HSTRT: 7
driver_HEND: 11

[tmc2209 stepper_y]
uart_pin: PA2
run_current: 1.0

[tmc2209 extruder]
uart_pin: PA3
run_current: 0.65
driver_TBL: 3
driver_TOFF: 7
driver_HSTRT: 6
driver_HEND: 0
"""


def test_tuned_tmc_sections_finds_only_tuned_motors():
    from chopper_autotune.analyze import tuned_tmc_sections
    sections = tuned_tmc_sections({'printer.cfg': CONFIG_WITH_TUNING})
    # stepper_y carries no driver_* lines: already stock, must not be rewritten
    assert sections == ['tmc2209 stepper_x', 'tmc2209 extruder']


def test_restore_defaults_rewrites_tuned_sections_only(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': CONFIG_WITH_TUNING})
    restore(mk, monkeypatch, 'DEFAULTS')
    text = mk.files['printer.cfg']
    x = text[text.index('[tmc2209 stepper_x]'):text.index('[tmc2209 stepper_y]')]
    assert 'driver_TBL: 2' in x and 'driver_HEND: 0' in x    # stock registers written
    assert 'run_current: 1.0' in x                           # the current is untouched
    assert mk.files['chopper-autotune/backups/printer.cfg.bak']  # snapshot taken first
    assert mk.scripts == ['RESTART']


def test_restore_needs_exactly_one_mode(monkeypatch):
    from types import SimpleNamespace

    import pytest

    import chopper_autotune.analyze as analyze
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: FakeMoonraker({}))
    with pytest.raises(SystemExit, match='pick one'):
        analyze.run_restore_config(SimpleNamespace(defaults=False, backup=False, motor=None, url=''))


def test_restore_resets_the_plan_marks(tmp_path, monkeypatch):
    import chopper_autotune.analyze as analyze
    monkeypatch.setattr(analyze, 'RESULTS_HOME', tmp_path)
    for name in ('belts.json', 'current.json', 'envelope.json', 'map.json',
                 'state.json', 'extruder.json'):
        (tmp_path / name).write_text('{}')
    mk = FakeMoonraker({'printer.cfg': CONFIG_WITH_TUNING})
    restore(mk, monkeypatch, 'DEFAULTS')
    # thresholds/ceilings/map were measured against the rolled-away registers
    for name in ('belts.json', 'current.json', 'envelope.json', 'map.json', 'state.json'):
        assert not (tmp_path / name).exists(), name
    # the runs stay; a save skips them by the time of the rollback
    assert (tmp_path / 'extruder.json').exists()


CONFIG_2240_TUNED = """[tmc2240 stepper_x]
cs_pin: PA1
run_current: 1.0
driver_TBL: 1
driver_TOFF: 8
driver_HSTRT: 4
driver_HEND: 8
driver_TPFD: 14

[tmc2240 stepper_y]
cs_pin: PA2
run_current: 1.0
driver_TPFD: 7
"""


def test_restore_defaults_writes_the_drivers_own_stock_registers(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': CONFIG_2240_TUNED})
    restore(mk, monkeypatch, 'DEFAULTS')
    text = mk.files['printer.cfg']
    x = text[text.index('[tmc2240 stepper_x]'):text.index('[tmc2240 stepper_y]')]
    # the 2240 stock is hend 2 / tpfd 4, not the 2209's hend 0 — and the tuned TPFD
    # line must not survive a "restore" that claims stock registers
    assert 'driver_HEND: 2' in x and 'driver_TPFD: 4' in x
    assert 'driver_TPFD: 14' not in x and 'driver_HEND: 0' not in x


def test_tuned_tmc_sections_sees_a_tpfd_only_tuning():
    from chopper_autotune.analyze import tuned_tmc_sections
    assert tuned_tmc_sections({'printer.cfg': CONFIG_2240_TUNED}) \
        == ['tmc2240 stepper_x', 'tmc2240 stepper_y']


def test_rank_never_recommends_a_combo_klipper_would_not_load():
    from chopper_autotune.analyze import rank
    rows = [{'chopper': tmc.Chopper(2, 4, 7, 9), 'magnitude': 10.0, 'n': 2},    # raw 16
            {'chopper': tmc.Chopper(2, 4, 7, 8), 'magnitude': 50.0, 'n': 2}]
    assert [r['chopper'] for r in rank(rows, tmc.DRIVERS['2660'], tmc.Hearing())] == [tmc.Chopper(2, 4, 7, 8)]
    assert len(rank(rows, tmc.DRIVERS['2209'], tmc.Hearing())) == 2


RAIL_CFG = CFG + """
[tmc2209 stepper_x1]
uart_pin: PC12
driver_TOFF: 4
"""
RAIL = {'driver': '2209', 'stepper': 'stepper_x', 'motion': 'rail', 'steppers': ['stepper_x', 'stepper_x1']}
RAIL_SETTINGS = {'stepper_x': {}, 'stepper_x1': {}, 'tmc2209 stepper_x': {},
                 'tmc2209 stepper_x1': {}}


def test_run_save_writes_a_rails_winner_into_each_of_its_sections_in_one_restart():
    # AWD: stepper_x1 drives the same belt (#129), the rail run measured both drivers
    mk = FakeMoonraker({'printer.cfg': RAIL_CFG}, settings=RAIL_SETTINGS)
    run_save(mk, [(RAIL, tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == ['chopper-autotune/backups/printer.cfg.bak', LAST_SAVE, 'printer.cfg']
    assert mk.scripts == ['RESTART']
    text = mk.files['printer.cfg']
    for section in ('[tmc2209 stepper_x]\n', '[tmc2209 stepper_x1]\n'):
        assert section + 'driver_TBL: 0\ndriver_TOFF: 8\ndriver_HSTRT: 7\ndriver_HEND: 5\n' in text
    assert text.count('driver_TOFF: 8') == 2 and 'driver_TOFF: 4' not in text
    assert 'driver_TOFF: 5' in text.split('[tmc2209 stepper_y]')[1]     # motor B untouched


@pytest.mark.parametrize('settings, manifest, refusal', [
    # a twin with no section of the model the rail measured: no save of half the rail
    ({'stepper_x': {}, 'stepper_x1': {}, 'tmc2209 stepper_x': {}}, RAIL,
     'tune motor A again: its dataset measured TMC2209 drivers, the config gives stepper_x1 no '
     'TMC section now'),
    # the drivers swapped for another model since the run
    (RAIL_SETTINGS, dict(RAIL, driver='5160'),
     'its dataset measured TMC5160 drivers, the config gives stepper_x TMC2209, stepper_x1 '
     'TMC2209'),
    # a dataset of stepper_x alone would leave the twin on its old registers
    ({'stepper_x': {}, 'stepper_x1': {}}, {'driver': '2209', 'stepper': 'stepper_x'},
     'tune motor A again: its dataset measured stepper_x alone, the config drives the axis with '
     'stepper_x, stepper_x1 now'),
    # the rail changed since the run
    ({'stepper_x': {}}, RAIL,
     'tune motor A again: its dataset measured stepper_x, stepper_x1, the config drives the axis '
     'with stepper_x alone now'),
    ({'stepper_x': {}, 'stepper_x1': {}, 'stepper_x2': {}}, RAIL, 'tune motor A again'),
])
def test_run_save_refuses_a_dataset_of_another_rail_than_the_configs(settings, manifest, refusal):
    mk = FakeMoonraker({'printer.cfg': RAIL_CFG}, settings=settings)
    with pytest.raises(SystemExit, match=re.escape(refusal)):
        run_save(mk, [(manifest, tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == [] and mk.scripts == []


def test_apply_sets_every_driver_of_a_rail_and_refuses_one_of_them(capsys):
    # the rail's motors go on first, then every driver gets the set in one script, as a run
    # writes it; a twin without an enable pin of its own gets the warning, its main motor
    # does not
    from chopper_autotune.analyze import run_apply
    mk = FakeMoonraker({}, settings=dict(RAIL_SETTINGS, stepper_x={'enable_pin': '!PA1'}))
    combo = tmc.Chopper(0, 8, 7, 5)
    with pytest.raises(SystemExit, match='tune motor A again: its dataset measured stepper_x alone'):
        run_apply(mk, '2209', ['stepper_x'], combo)
    assert mk.scripts == []
    run_apply(mk, '2209', ['stepper_x', 'stepper_x1'], combo)
    assert mk.scripts[:2] == ['SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1\n'
                              'SET_STEPPER_ENABLE STEPPER=stepper_x1 ENABLE=1',
                              tmc.set_fields_script('stepper_x', combo.fields()) + '\n'
                              + tmc.set_fields_script('stepper_x1', combo.fields())]
    assert [script for script in mk.scripts if script.startswith('M118')] \
        == ['M118 WARNING: stepper_x1 has no enable pin of its own: at the next motors off and on '
            'Klipper puts toff back to the config value and keeps the other applied registers; '
            'SAVE=1 keeps the whole set']
    assert 'stepper_x has no enable pin' not in capsys.readouterr().out


@pytest.mark.parametrize('enable_pins, shared', [
    ({'stepper_x': '!PA1', 'stepper_y': '!PA2'}, False),
    ({'stepper_x': '!PA1', 'stepper_y': 'PA1'}, True),          # one EN line for both
    ({}, True),                                                 # no enable pin at all
])
def test_apply_enables_the_motor_before_its_registers(enable_pins, shared, capsys):
    # toff written to a motor Klipper counts as off energizes it, and Klipper's own enable
    # would put its config toff back; a shared enable does that at every motors off and on
    from chopper_autotune.analyze import run_apply
    settings = {name: {'enable_pin': pin} for name, pin in enable_pins.items()}
    mk = FakeMoonraker({}, settings=dict({'stepper_x': {}}, **settings))
    run_apply(mk, '2209', ['stepper_x'], tmc.Chopper(2, 3, 5, 0))
    assert mk.scripts[0] == 'SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1'
    assert mk.scripts[1].startswith('SET_TMC_FIELD')
    assert ('no enable pin of its own' in capsys.readouterr().out) is shared
    # APPLY runs detached: the warning reaches the console too, not just the log
    assert (mk.scripts[-1].startswith('M118 WARNING: stepper_x has no enable pin')) is shared


def test_apply_sends_its_warning_only_where_klipper_takes_m118(capsys):
    # without [respond] the M118 drew an 'Unknown command' line and a KlipperScreen error
    from chopper_autotune.analyze import run_apply
    mk = FakeMoonraker({}, settings={'stepper_x': {}}, commands={'M117', 'SET_TMC_FIELD'})
    run_apply(mk, '2209', ['stepper_x'], tmc.Chopper(2, 3, 5, 0))
    assert 'no enable pin of its own' in capsys.readouterr().out
    assert not any(script.startswith('M118') for script in mk.scripts)


def test_moonraker_reads_the_commands_klipper_takes(monkeypatch):
    from chopper_autotune.moonraker import Moonraker, MoonrakerError
    mk = Moonraker('http://x')
    monkeypatch.setattr(mk, '_request', lambda method, path, params=None: {
        'status': {'gcode': {'commands': {'M117': {}, 'RESPOND': {}}}}})
    assert mk.accepted_commands() == {'M117', 'RESPOND'}

    def down(method, path, params=None):
        raise MoonrakerError('cannot reach Moonraker')
    monkeypatch.setattr(mk, '_request', down)
    assert mk.accepted_commands() is None


@pytest.mark.parametrize('restore_fails', [False, True])
def test_partial_apply_on_one_driver_restores_its_loaded_registers_or_warns(restore_fails):
    from chopper_autotune.analyze import run_apply
    from chopper_autotune.moonraker import MoonrakerError

    mk = FakeMoonraker({}, settings={'tmc2209 stepper_x': {'driver_hend': 7}})
    loaded = dict(tmc.KLIPPER_DEFAULT.fields(), hend=7)
    held = loaded.copy()
    writes = []

    def apply(script):
        if not script.startswith('SET_TMC_FIELD'):
            return
        writes.append(script)
        for field, value in re.findall(r'FIELD=(\w+) VALUE=(\d+)', script):
            if (field == 'hend' and len(writes) == 1) or (restore_fails and len(writes) == 2):
                raise MoonrakerError('partial write')
            held[field] = int(value)
    mk.gcode = apply
    with pytest.raises(SystemExit, match='restart Klipper' if restore_fails else 'DUMP_TMC'):
        run_apply(mk, '2209', ['stepper_x'], tmc.Chopper(0, 4, 3, 5))
    assert writes[1:] == [tmc.set_fields_script('stepper_x', loaded)]
    assert (held == loaded) is not restore_fails
    assert not mk.uploads


@pytest.mark.parametrize('bad_reply', [
    b'{"result":', b'{}', b'[]', b'{"result":null}', b'{"result":false}',
    http.client.IncompleteRead(b'{"res'),
])
@pytest.mark.parametrize('restore_confirmed', [False, True])
def test_unconfirmed_apply_only_attempts_to_restore_once(monkeypatch, bad_reply, restore_confirmed):
    import io
    import urllib.parse

    from chopper_autotune.analyze import run_apply
    from chopper_autotune.moonraker import Moonraker

    mk = Moonraker()
    mk.is_printing = lambda: False
    mk.settings = lambda: {'tmc2209 stepper_x': {'driver_hend': 7}}
    combo = tmc.Chopper(0, 4, 3, 5)
    loaded = dict(tmc.KLIPPER_DEFAULT.fields(), hend=7)
    scripts = []
    ok = b'{"result":"ok"}'
    replies = iter([ok, bad_reply, ok if restore_confirmed else bad_reply])

    def urlopen(req, timeout):
        assert req.get_method() == 'POST' and req.full_url.endswith('/printer/gcode/script')
        scripts.append(urllib.parse.parse_qs(req.data.decode())['script'][0])
        reply = next(replies)
        if isinstance(reply, Exception):
            raise reply
        return io.BytesIO(reply)

    monkeypatch.setattr('urllib.request.urlopen', urlopen)
    with pytest.raises(SystemExit, match='DUMP_TMC' if restore_confirmed else 'restart Klipper'):
        run_apply(mk, '2209', ['stepper_x'], combo)
    assert scripts == ['SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1',
                       tmc.set_fields_script('stepper_x', combo.fields()),
                       tmc.set_fields_script('stepper_x', loaded)]


def test_apply_refuses_while_printing():
    from chopper_autotune.analyze import run_apply
    mk = FakeMoonraker({}, printing=True, settings={'stepper_x': {}})
    with pytest.raises(SystemExit, match='busy printing'):
        run_apply(mk, '2209', ['stepper_x'], tmc.Chopper(2, 3, 5, 0))
    assert mk.scripts == []


def test_restore_defaults_resets_both_drivers_of_a_pair():
    # an AWD pair tuned by hand in both sections: a stock reset must reach the twin too,
    # or the two motors of one belt end up on different choppers
    from chopper_autotune.analyze import tuned_tmc_sections
    text = ('[tmc5160 stepper_x]\ndriver_TBL: 1\n\n[tmc5160 stepper_x1]\ndriver_TBL: 1\n\n'
            '[tmc5160 stepper_y]\nrun_current: 1.0\n')
    assert tuned_tmc_sections({'printer.cfg': text}) == ['tmc5160 stepper_x', 'tmc5160 stepper_x1']


AUTOTUNE = {'autotune_tmc stepper_x': {'motor': 'ldo-42sth48-2004mah', 'tuning_goal': 'performance'}}


def test_run_save_refuses_a_motor_klipper_tmc_autotune_manages():
    # autotune writes its own tbl/toff/hstrt/hend at every Klipper start: saved values
    # would never reach the driver, and the restart would be for nothing
    mk = FakeMoonraker({'printer.cfg': CFG}, settings=AUTOTUNE)
    with pytest.raises(SystemExit, match=r"autotune resets its chopper at start"):
        run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x'}, tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == [] and mk.scripts == []


@pytest.mark.parametrize('command, driver, stepper', [('tune', '2240', 'stepper_x'),
                                                       ('extruder', '5160', 'extruder'),
                                                       ('save', '2209', 'stepper_y')])
def test_the_autotune_refusal_points_the_display_at_the_log(command, driver, stepper):
    # announce_failure puts failure_display on the display: a bare "remove it" there would
    # drop the StallGuard threshold sensorless homing stops on
    from chopper_autotune.collect import autotune_refusal, failure_display
    shown = failure_display('%s FAILED: %s' % (command, autotune_refusal(driver, stepper)))
    assert 'the log says what to do' in shown and 'remove' not in shown


# the options each [tmc...] section reads, as Klipper records them in the settings
MASTER_2240 = {'driver_sgt': 0, 'driver_sg4_thrs': 0, 'driver_slope_control': 0}


@pytest.mark.parametrize('driver, section, reads, lines', [
    ('2209', {'sg4_thrs': 80}, {'driver_sgthrs': 0}, ['driver_SGTHRS: 80']),
    # SG4_THRS 0 too: it replaces an old line, and Klipper homes on SG4 when it is not 0
    ('2240', {'sgt': 2, 'sg4_thrs': 0}, MASTER_2240,
     ['driver_SGT: 2', 'driver_SG4_THRS: 0', 'driver_SLOPE_CONTROL: 3']),
    ('2240', {'sgt': 1, 'sg4_thrs': 60}, MASTER_2240,
     ['driver_SGT: 1', 'driver_SG4_THRS: 60', 'driver_SLOPE_CONTROL: 3']),
    # Klipper v0.13.0 has no sg4_thrs option: a line naming it stops Klipper at start
    ('2240', {'sgt': 1, 'sg4_thrs': 60}, {'driver_sgt': 0, 'driver_slope_control': 0},
     ['driver_SGT: 1', 'driver_SLOPE_CONTROL: 3']),
    ('5160', {'sgt': -4}, {'driver_sgt': 0}, ['driver_SGT: -4']),
    ('2208', {}, {}, []),
])
def test_the_advice_carries_over_what_autotune_sets(driver, section, reads, lines):
    # Klipper records autotune's defaults in the settings too; its own README moves the
    # StallGuard thresholds from [tmc...] into [autotune_tmc], so they must come back
    from chopper_autotune.collect import autotune_advice, autotune_carry_over
    settings = {'autotune_tmc stepper_x': section, 'tmc%s stepper_x' % driver: reads}
    assert autotune_carry_over(settings, driver, 'stepper_x') == lines
    advice = autotune_advice(settings, driver, 'stepper_x')
    assert all(line in advice for line in lines)
    # a TMC2208 has no CoolStep: its result stays good once autotune is off
    assert ('tune it again with SAVE=1, or save a result already measured' if driver == '2208'
            else 'tune again') in advice


def test_a_winner_measured_under_autotune_is_not_saved_once_it_is_gone():
    # its CoolStep lowers the current under load: the optimum was found at another current
    mk = FakeMoonraker({'printer.cfg': CFG}, settings={})
    with pytest.raises(SystemExit, match='measured under autotune; the log says what to do'):
        run_save(mk, [({'driver': '2209', 'stepper': 'stepper_x', 'autotune': 'performance'},
                       tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == [] and mk.scripts == []


CFG_ABE = """[tmc2209 stepper_x]
uart_pin: PA1
driver_TOFF: 3

[tmc2209 stepper_y]
uart_pin: PA2
driver_TOFF: 3

[tmc2209 extruder]
uart_pin: PA3
driver_TOFF: 3
"""

A, B, E = tmc.Chopper(0, 8, 7, 5), tmc.Chopper(1, 6, 4, 2), tmc.Chopper(3, 7, 6, 0)
# what the line of a save of motor A adds for TBL 0, an edge the default search leaves out
TBL0_A = ('. These registers have TBL 0, an edge the search leaves out by default. On two printers, '
          'registers with both TBL 0 and effective hysteresis 16 were noisy at 5 and 10 mm/s. We do '
          'not know which of the two makes the noise. To search without this edge: CHOPPER_TUNE MOTOR=A')
X, Y = {'driver': '2209', 'stepper': 'stepper_x'}, {'driver': '2209', 'stepper': 'stepper_y'}


@pytest.fixture
def runs(tmp_path, monkeypatch):
    """runs(name, axis, winner, top=winner, age=0, kept=False, **manifest): a tuning run of
    motor A (axis x) or B (y) that CHOPPER_SAVE finds, written `age` seconds ago. `top`
    is its rank 1; without a winner the run recorded none, without either it measured
    nothing."""
    from chopper_autotune import analyze
    from chopper_autotune.dataset import Dataset
    base = tmp_path / 'datasets'
    listing = analyze.dataset_dirs
    monkeypatch.setattr(analyze, 'dataset_dirs', lambda: listing((base,)))

    def run(name, axis, winner=None, top=None, age=0.0, kept=False, **manifest):
        ds = Dataset.create(base / name, dict({'axis': axis, 'search': 'descent', 'driver': '2209',
                                               'stepper': 'stepper_' + axis, 'trim': 0.1}, **manifest))
        if winner:
            ds.update_manifest(winner=winner.fields(), kept=kept)
        if top or winner:
            lead = top or winner
            fallback = tmc.Chopper(2, 3, 5, 0, 4 if lead.tpfd is not None else None)
            for combo, magnitude in ((lead, 900.0), (fallback, 1000.0)):
                ds.append({'id': combo.label(), 'kind': 'move', 'status': 'ok', **combo.fields(),
                           'score': {'median_magnitude': magnitude}})
        when = time.time() - age
        for path in (ds.manifest_path, ds.records_path):
            if path.exists():
                os.utime(path, (when, when))
        return ds.root
    return run


def extruder_run(winner, age=0.0, driver='2209', autotune=None, hearing=tmc.Hearing(), settings=None):
    """The winner CHOPPER_EXTRUDER stored, `age` seconds ago."""
    from chopper_autotune import extruder
    current = tmc.DRIVERS[driver].default
    comparison = [dict(fields=combo.fields(), candidate=combo == winner, magnitudes=[value] * 4, clicks=[0] * 4)
                  for combo, value in [(current, 100.), (winner, 50.)]]
    settings = settings or {'tmc%s extruder' % driver: {'driver_toff': 3}}
    state = extruder.save_winner_state(driver, winner, autotune, hearing, settings, 5., comparison)
    when = time.time() - age
    os.utime(extruder.STATE, (when, when))
    return state


def extruder_for(mk):
    from chopper_autotune.analyze import restart_settings
    mk.config_settings['tmc2209 extruder'] = restart_settings(mk)['tmc2209 extruder']
    return extruder_run(E, settings=mk.settings())


@pytest.fixture
def save(monkeypatch):
    """CHOPPER_SAVE with the macro's parameters against `mk` (default: printer.cfg = CFG_ABE)."""
    from chopper_autotune import analyze
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser

    def run(*params, mk=None):
        mk = mk or FakeMoonraker({'printer.cfg': CFG_ABE})
        if 'tmc2209 extruder' not in mk.config_settings and 'tmc2209 extruder' in mk.files.get('printer.cfg', ''):
            mk.config_settings['tmc2209 extruder'] = {'driver_toff': 3}
        monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
        parser = build_parser()
        analyze.run_save_latest(parser.parse_args(_gcode_args(['save', *params],
                                                              boolean_flags(parser))))
        return mk
    return run


def console(mk) -> 'list[str]':
    """What reached the Klipper console, line by line."""
    return [re.fullmatch(r'RESPOND PREFIX="Chopper:" MSG="(.*)"', line).group(1)
            for script in mk.scripts for line in script.split('\n') if line.startswith('RESPOND')]


def timeless(files: dict) -> dict:
    """The files of a save with the time left out of its record."""
    return dict(files, **{LAST_SAVE: json.loads(files[LAST_SAVE])['sections']})


def changed(mk) -> 'set[str]':
    """The sections of CFG_ABE whose registers a save rewrote."""
    text = mk.files['printer.cfg']
    return {name for name in ('stepper_x', 'stepper_y', 'extruder')
            if re.search(r'driver_TOFF: (\d+)', text.split('[tmc2209 %s]' % name)[1]).group(1) != '3'}


@pytest.mark.parametrize('motor, saved', [
    ('A', {'stepper_x'}), ('B', {'stepper_y'}), ('E', {'extruder'}), ('ae', {'stepper_x', 'extruder'}),
    ('AB', {'stepper_x', 'stepper_y'}), ('ABE', {'stepper_x', 'stepper_y', 'extruder'})])
def test_save_writes_only_the_motors_it_is_given(runs, save, motor, saved):
    # a tester who re-tuned motor A would otherwise write motor B's older, noisy result too
    runs('01_y', 'y', B, age=60)
    runs('02_x', 'x', A)
    extruder_run(E)
    mk = save('MOTOR=' + motor)
    assert changed(mk) == saved
    assert mk.scripts[-1] == 'RESTART'


@pytest.mark.parametrize('params', [(), ('DRY_RUN=0',)])
def test_save_without_motor_previews_even_an_older_extruder_result_without_writing(runs, save, params):
    extruder_run(E, age=3600)
    runs('01_y', 'y', B)
    runs('02_x', 'x', A)
    mk = save(*params)
    assert mk.files == {'printer.cfg': CFG_ABE}
    assert not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts
    lines = console(mk)
    assert any('preview only' in line and 'MOTOR=AB ' in line and 'MOTOR=ABE' in line
               for line in lines)
    assert [line[:7] for line in lines if ': would save ' in line] == ['motor A', 'motor B', 'motor E']


def test_save_without_motor_leaves_legacy_backups_in_place(save):
    mk = save(mk=split_config())
    assert mk.uploads == [] and mk.deletes == []


def test_the_console_names_the_registers_and_the_run_of_each_motor_before_the_restart(runs, save):
    # the save runs detached: its log is not seen, and the restart ends the session
    from chopper_autotune import extruder
    runs('01_y', 'y', B, age=60)
    runs('02_x', 'x', A)
    extruder_run(E, age=30)
    mk = save('MOTOR=ABE')
    when = datetime.fromtimestamp(os.path.getmtime(extruder.STATE)).strftime('%Y-%m-%d %H:%M')
    assert console(mk) == ['motor A: saving %s from run 02_x%s' % (A.label(), TBL0_A),
                           'motor B: saving %s from run 01_y' % B.label(),
                           'motor E: saving %s from the CHOPPER_EXTRUDER run of %s' % (E.label(), when)]
    assert mk.scripts[-1] == 'RESTART' and 'RESPOND' in mk.scripts[0]


@pytest.mark.parametrize('sync, commands', [(True, None), (False, {'M117', 'SET_TMC_FIELD'})])
def test_the_lines_reach_the_console_only_where_they_can(runs, save, monkeypatch, capsys, sync, commands):
    # a foreground run's macro holds Klipper's G-code queue, and its output reaches the
    # console anyway; without [respond] a RESPOND is an 'Unknown command' line
    runs('01_x', 'x', A)
    if sync:
        monkeypatch.setenv('CHOPPER_SYNC', '1')
    mk = save('MOTOR=A', 'DRY_RUN=1', mk=FakeMoonraker({'printer.cfg': CFG_ABE}, commands=commands))
    assert mk.scripts == []
    assert 'motor A: would save %s from run 01_x' % A.label() in capsys.readouterr().out


def test_a_dry_run_shows_the_same_lines_and_writes_nothing(runs, save):
    runs('01_y', 'y', B, age=60)
    runs('02_x', 'x', A)
    extruder_run(E, age=30)
    saved = save('MOTOR=ABE')
    dry = save('MOTOR=ABE', 'DRY_RUN=1')
    assert console(dry) == [line.replace(': saving ', ': would save ') for line in console(saved)] \
        + ['DRY_RUN=1: nothing written, Klipper keeps running']
    assert dry.uploads == [] and 'RESTART' not in dry.scripts


def started(files: dict) -> FakeMoonraker:
    """A printer whose Klipper read these files at its last start, old copies included;
    printer.cfg is [include config/*.cfg] unless files give it."""
    from chopper_autotune.analyze import file_settings
    mk = FakeMoonraker(dict({'printer.cfg': '[include config/*.cfg]\n'}, **files))
    mk.config_settings = file_settings(mk.list_config_files(), mk.download_config)
    return mk


def config_on(text: str, **sections: tmc.Chopper) -> str:
    """The config with these registers in the TMC2209 sections (stepper_x=A...)."""
    for name, combo in sections.items():
        text = updated_options(text, 'tmc2209 ' + name, register_options(combo.fields()))
    return text


def rewritten(mk, before: str) -> 'set[str]':
    """The sections of printer.cfg (`before` a save) whose lines the save changed."""
    after = read(mk.files['printer.cfg'])
    return {section.split()[1] for section, options in read(before).items()
            if after[section] != options}


def test_a_motor_whose_run_kept_its_registers_is_not_rewritten(runs, save):
    # nothing to write for it: no backup, no restart
    own = tmc.Chopper(0, 2, 2, 12)
    runs('01_x', 'x', own, kept=True)
    runs('02_y', 'y', B, age=60)
    mk = save('MOTOR=ABE', mk=started({'printer.cfg': config_on(CFG_ABE, stepper_x=own)}))
    assert rewritten(mk, config_on(CFG_ABE, stepper_x=own)) == {'stepper_y'}
    assert console(mk)[0] == ('motor A: your registers %s stay. In run 01_x, neither the winner '
                              'nor Klipper defaults was quieter than them in all 4 rounds'
                              % own.label())
    mk = save('MOTOR=A', mk=started({'printer.cfg': config_on(CFG_ABE, stepper_x=own)}))
    assert mk.uploads == [] and 'RESTART' not in mk.scripts


def test_registers_a_run_kept_are_saved_once_the_config_holds_others(runs, save):
    # another save or a hand edit since: the motor's last result is not in the config
    own = tmc.Chopper(0, 2, 2, 12)
    runs('01_x', 'x', own, kept=True)
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_ABE},
                                          settings={'tmc2209 stepper_x': {'driver_toff': 3}}))
    assert 'driver_TOFF: 2' in mk.files['printer.cfg'].split('[tmc2209 stepper_y]')[0]
    assert console(mk) == ['motor A: saving %s from run 01_x%s' % (own.label(), TBL0_A)]


@pytest.mark.parametrize('manifest', [{}, {'search': 'grid', 'validate': 0}])
def test_a_run_without_a_winner_links_to_analysis_without_writing(
        runs, save, monkeypatch, manifest, capsys):
    # stopped before its finalists were re-measured, or a grid with VALIDATE=0: its rank 1
    # was measured once; an older run of the motor is not what the person meant either
    from chopper_autotune import analyze, cli
    runs('01_x', 'x', B, age=60)
    root = runs('02_x', 'x', top=A, **manifest)
    mk = save('MOTOR=A')
    assert mk.uploads == [] and 'RESTART' not in mk.scripts
    command = 'CHOPPER_ANALYZE DATASET=%s' % root
    line = console(mk)[0]
    assert 'motor A' in line and 'Unconfirmed' in line
    assert line.endswith(command) and 'SAVE=1' not in line and 'APPLY=1' not in line
    analyzed = FakeMoonraker({'printer.cfg': CFG_ABE})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: analyzed)
    assert cli.main(['analyze'] + command.split()[1:] + ['NO_HTML=1']) == 0
    assert not analyzed.uploads and not analyzed.scripts
    if manifest.get('search') == 'grid':
        out = capsys.readouterr().out
        assert 'Unconfirmed ranking' in out and 'Recommended for printer.cfg' not in out
    # The owner can still request the top-ranked result explicitly.
    assert cli.main(['analyze'] + command.split()[1:] + ['NO_HTML=1', 'SAVE=1']) == 0
    assert 'driver_TOFF: %d' % A.toff in analyzed.files['printer.cfg'].split('[tmc2209 stepper_y]')[0]


def test_a_failed_validation_skips_only_that_motor_and_offers_no_override(runs, save):
    runs('01_x', 'x', A, age=60)
    runs('02_x', 'x', top=B, validate=3)
    runs('03_y', 'y', B)
    mk = save('MOTOR=AB')
    assert changed(mk) == {'stepper_y'}
    reason = console(mk)[0]
    assert '02_x' in reason and 'incomplete' in reason and 'CHOPPER_TUNE MOTOR=A' in reason
    assert 'SAVE=1' not in reason


def test_a_failed_search_never_saves_the_previous_winner(runs, save):
    from chopper_autotune.dataset import Dataset
    runs('01_x', 'x', A, age=60)
    ds = Dataset(runs('02_x', 'x', validate=3))
    ds.append({'id': 'baseline', 'kind': 'baseline', 'status': 'ok'})
    assert changed(save('MOTOR=A')) == {'stepper_x'}
    ds.append({'id': B.label(), 'kind': 'move', 'status': 'failed', **B.fields(), 'error': 'timeout'})
    mk = FakeMoonraker({'printer.cfg': CFG_ABE})
    with pytest.raises(SystemExit, match='incomplete for run 02_x'):
        save('MOTOR=A', mk=mk)
    assert not mk.uploads and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('args', [[], ['--motor', 'a']])
def test_analyze_of_failed_moves_names_the_run_to_repeat(tmp_path, monkeypatch, args):
    from chopper_autotune import analyze
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import Dataset
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (tmp_path,))
    ds = Dataset.create(tmp_path / 'failed', dict(X, axis='x', search='descent', validate=3))
    ds.append({'id': B.label(), 'kind': 'move', 'status': 'failed', **B.fields(), 'error': 'timeout'})
    with pytest.raises(SystemExit, match='validation incomplete for run failed.*CHOPPER_TUNE MOTOR=A'):
        analyze.run_analyze(build_parser().parse_args(['analyze'] + args))


@pytest.fixture
def demo_run(tmp_path):
    from chopper_autotune.dataset import Dataset
    stock = tmc.DRIVERS['2209'].default
    ds = Dataset.create(tmp_path / 'demo', dict(X, axis='x', mode='demo', speed=60, report=True,
                                                 rounds=4, repeats=1, default=stock.label(),
                                                 tuned=B.label()))
    for combo in (stock, B):
        for iteration in range(4):
            for direction, magnitude in ((1, 1000), (-1, 3000)):
                row = dict(kind='move', speed=60, iteration=iteration, direction=direction,
                           **combo.fields())
                if combo == B and iteration == 3 and direction == -1:
                    ds.append(dict(row, status='failed', error='timeout'))
                else:
                    ds.append(dict(row, status='ok', score={'median_magnitude': magnitude}))
    return ds.root


@pytest.mark.parametrize('action', ['--apply', '--save'])
def test_analyze_never_applies_or_saves_demo_measurements(demo_run, monkeypatch, action):
    from chopper_autotune import analyze
    from chopper_autotune.cli import build_parser
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: pytest.fail('contacted the printer'))
    with pytest.raises(SystemExit, match='DEMO.*CHOPPER_TUNE'):
        analyze.run_analyze(build_parser().parse_args(['analyze', str(demo_run), action, '--no-html']))


def test_analyze_labels_demo_as_measurements_only(demo_run, capsys):
    from chopper_autotune import analyze
    from chopper_autotune.cli import build_parser
    assert analyze.run_analyze(build_parser().parse_args(['analyze', str(demo_run)])) == 0
    out = capsys.readouterr().out
    assert 'rank  tbl' in out and 'DEMO' in out and 'printer.cfg' not in out
    assert '(DEMO measurements only, no recommendation)' in (demo_run / 'report.html').read_text()


def test_incomplete_validation_allows_analysis_but_no_recommendation_or_write(
        runs, monkeypatch, capsys):
    from chopper_autotune import analyze
    from chopper_autotune.cli import build_parser
    root = runs('02_x', 'x', top=A, validate=3)
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: pytest.fail('contacted the printer'))
    titles = []
    monkeypatch.setattr(analyze, 'write_report', lambda ranked, driver, hearing, title, path, **kwargs:
                        titles.append(title))
    argv = ['analyze', str(root)]
    assert analyze.run_analyze(build_parser().parse_args(argv)) == 0
    assert titles == ['tmc2209 stepper_x (validation incomplete)']
    out = capsys.readouterr().out
    assert 'rank  tbl' in out and 'incomplete' in out and 'printer.cfg' not in out
    for action in ('--apply', '--save'):
        with pytest.raises(SystemExit, match='incomplete'):
            analyze.run_analyze(build_parser().parse_args(argv + [action]))


def test_a_run_stopped_before_its_first_measurement_leaves_the_older_one_in_force(runs, save):
    # as collect writes it: the noise floor with the motors off, then a move that failed
    from chopper_autotune.dataset import Dataset
    runs('01_x', 'x', A, age=60)
    ds = Dataset(runs('02_x', 'x'))
    ds.append({'id': 'baseline', 'kind': 'baseline', 'status': 'ok', 'score': {'median_magnitude': 40.0}})
    ds.append({'id': B.label(), 'kind': 'move', 'status': 'failed', **B.fields(), 'error': 'timeout'})
    assert changed(save('MOTOR=A')) == {'stepper_x'}


@pytest.mark.parametrize('extra', [{}, {'search': 'grid', 'winner': B.fields()}])
def test_only_a_tuning_run_is_the_run_of_a_motor(runs, save, extra):
    # a speed scan and a demo measure the motor too, but they choose no registers
    from chopper_autotune.dataset import Dataset
    base = runs('01_x', 'x', A, age=60).parent
    for name, mode in (('02_speed_x', 'find-speed'), ('03_demo_x', 'demo'), ('04_map', 'resonance-map')):
        ds = Dataset.create(base / name, {'mode': mode, 'axis': 'x', 'stepper': 'stepper_x',
                                          'driver': '2209', **extra})
        ds.append({'id': B.label(), 'kind': 'move', 'status': 'ok', **B.fields(),
                   'score': {'median_magnitude': 500.0}})
    mk = save('MOTOR=A')
    assert console(mk) == ['motor A: saving %s from run 01_x%s' % (A.label(), TBL0_A)]


@pytest.mark.parametrize('backup, record', [(False, False), (True, False), (True, True)])
def test_runs_from_before_the_last_restore_are_not_saved(runs, save, monkeypatch, backup, record):
    # the next save must not write the rolled-back registers again
    old = runs('01_x', 'x', A, age=60)
    extruder_run(E, age=60)
    mk = FakeMoonraker({'printer.cfg': CFG_ABE, 'printer.chopper-backup.cfg': CFG_ABE})
    if record:
        run_save(mk, [(X, A)], extruder_for(mk))
    if backup and not record:
        confirm_whole_files(mk, monkeypatch)
    else:
        restore(mk, monkeypatch, 'BACKUP' if backup else 'DEFAULTS')
    mk = save('MOTOR=ABE')
    assert console(mk) == ['motor A: not saving run 01_x: it is older than the last CHOPPER_RESTORE '
                           'that rolled this motor back. Saving it would undo that rollback. To save '
                           'it anyway: CHOPPER_ANALYZE DATASET=%s SAVE=1' % old,
                           'motor B: no tuning run to save',
                           'motor E: not saving the last CHOPPER_EXTRUDER run: it is older than the '
                           'last CHOPPER_RESTORE that rolled this motor back. Saving it would undo '
                           'that rollback',
                           'Nothing to save, Klipper keeps running']
    assert mk.uploads == [] and 'RESTART' not in mk.scripts
    runs('02_x', 'x', B, age=-60)
    extruder_run(E, age=-60)
    assert changed(save('MOTOR=ABE')) == {'stepper_x', 'extruder'}


@pytest.mark.parametrize('files, printing, failure', [
    ({'printer.cfg': CFG_ABE}, True, 'busy printing'),
    ({'printer.cfg': CFG_ABE.replace('tmc2209 stepper_x', 'tmc2240 stepper_x')}, False,
     r'section \[tmc2209 stepper_x\] not found')])
def test_the_console_hears_of_a_save_only_once_it_can_write(runs, save, files, printing, failure):
    # 'saving' and then the failure would announce a write that never happens
    runs('01_x', 'x', A)
    mk = FakeMoonraker(files, printing=printing)
    with pytest.raises(SystemExit, match=failure):
        save('MOTOR=A', mk=mk)
    assert console(mk) == [] and mk.uploads == []


def test_a_refusal_reaches_the_console_once(runs, save):
    # as the failure itself: M118 from a detached run, stderr from a dry run
    runs('01_x', 'x', A)
    mk = FakeMoonraker({'printer.cfg': CFG_ABE}, settings=AUTOTUNE)
    with pytest.raises(SystemExit, match=r'^motor A: not saving \[tmc2209 stepper_x\]'):
        save('MOTOR=A', mk=mk)
    assert console(mk) == []


def test_a_test_reads_no_datasets_but_its_own(save, tmp_path, monkeypatch):
    # a developer's ./datasets (git ignores it) or the printer's own runs turned save tests red
    from chopper_autotune.dataset import Dataset
    checkout = tmp_path / 'checkout'
    ds = Dataset.create(checkout / 'datasets' / '01_x', {'axis': 'x', 'search': 'descent',
                                                         'driver': '2209', 'stepper': 'stepper_x',
                                                         'winner': A.fields()})
    ds.append({'id': A.label(), 'kind': 'move', 'status': 'ok', **A.fields(),
               'score': {'median_magnitude': 900.0}})
    monkeypatch.chdir(checkout)
    assert console(save('MOTOR=A')) == ['motor A: no tuning run to save',
                                        'Nothing to save, Klipper keeps running']


def test_with_nothing_to_save_klipper_keeps_running(save):
    mk = save('MOTOR=ABE')
    assert console(mk) == ['motor A: no tuning run to save', 'motor B: no tuning run to save',
                           'motor E: no CHOPPER_EXTRUDER run to save',
                           'Nothing to save, Klipper keeps running']
    assert mk.uploads == [] and 'RESTART' not in mk.scripts


def test_save_last_saves_what_save_motor_e_saves(runs, save, monkeypatch):
    from chopper_autotune import analyze, extruder
    from chopper_autotune.cli import build_parser
    runs('01_x', 'x', A)
    extruder_run(E)
    saved = save('MOTOR=E')
    mk = FakeMoonraker({'printer.cfg': CFG_ABE}, settings=read(CFG_ABE))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    assert extruder.extruder_tune(None, build_parser().parse_args(['extruder', '--save-last'])) == 0
    # the record of each save carries its own time
    assert console(mk) == console(saved) and timeless(mk.files) == timeless(saved.files)
    assert changed(mk) == {'extruder'}


def test_save_skips_a_motor_with_a_twin_and_saves_the_rest(runs, save):
    # AWD on X only: motor A would reach one driver of its pair; B and the extruder still save
    runs('01_x', 'x', A)
    runs('02_y', 'y', B)
    extruder_run(E)
    mk = save('MOTOR=ABE', mk=FakeMoonraker({'printer.cfg': CFG_ABE}, settings={'stepper_x': {}, 'stepper_x1': {}}))
    assert changed(mk) == {'stepper_y', 'extruder'}
    assert console(mk)[0].startswith('motor A: tune motor A again: its dataset measured stepper_x '
                                     'alone, the config drives the axis with stepper_x, stepper_x1 now')


def test_save_skips_the_autotune_motor_and_saves_the_other(runs, save):
    runs('01_x', 'x', A)
    runs('02_y', 'y', B)
    mk = save('MOTOR=AB', mk=FakeMoonraker({'printer.cfg': CFG_ABE}, settings=AUTOTUNE))
    assert changed(mk) == {'stepper_y'}
    # alone, the refusal is the failure: the display says what to change
    from chopper_autotune.collect import failure_display
    with pytest.raises(SystemExit, match=r'^motor A: not saving \[tmc2209 stepper_x\]: autotune resets') \
            as refused:
        save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_ABE}, settings=AUTOTUNE))
    assert 'the log says what to do' in failure_display('save FAILED: %s' % refused.value.code)


def test_save_skips_a_run_measured_under_autotune(runs, save):
    # its CoolStep lowered the current under load: the optimum was found at another current
    runs('01_x', 'x', A, autotune='auto')
    extruder_run(E, autotune='silent')
    mk = FakeMoonraker({'printer.cfg': CFG_ABE})
    with pytest.raises(SystemExit, match=r'not saving \[tmc2209 stepper_x\]: measured under autotune'):
        save('MOTOR=AE', mk=mk)
    assert mk.uploads == [] and 'RESTART' not in mk.scripts
    assert len(console(mk)) == 1
    assert console(mk)[0].startswith('motor E: not saving [tmc2209 extruder]: measured under autotune')
    # the other motor still saves
    runs('02_y', 'y', B)
    mk = save('MOTOR=AB')
    assert changed(mk) == {'stepper_y'}
    assert console(mk)[0].startswith('motor A: not saving [tmc2209 stepper_x]: measured under autotune')


def test_save_skips_an_extruder_winner_klipper_would_not_load(runs, save):
    # a TMC2660 winner stored before the hysteresis limit: it must not block the motors
    runs('01_x', 'x', A)
    stale = tmc.Chopper(2, 4, 7, 10)
    extruder_run(stale, driver='2660')
    files = {'printer.cfg': CFG_ABE.replace('tmc2209 extruder', 'tmc2660 extruder')}
    mk = save('MOTOR=ABE', mk=FakeMoonraker(files))
    assert 'driver_TOFF: 8' in mk.files['printer.cfg'] and 'driver_TOFF: 4' not in mk.files['printer.cfg']
    assert console(mk)[2].startswith('motor E: refusing to save %s to [tmc2660 extruder]' % stale.label())
    with pytest.raises(SystemExit, match='Klipper refuses'):
        save('MOTOR=E', mk=FakeMoonraker(files))


def test_a_rail_measured_under_autotune_names_each_of_its_sections():
    mk = FakeMoonraker({'printer.cfg': RAIL_CFG}, settings=RAIL_SETTINGS)
    with pytest.raises(SystemExit, match=re.escape(
            'not saving [tmc2209 stepper_x] and [tmc2209 stepper_x1]: measured under autotune')):
        run_save(mk, [(dict(RAIL, autotune='performance'), tmc.Chopper(0, 8, 7, 5))])
    assert mk.uploads == [] and mk.scripts == []


def test_the_advice_for_a_rail_names_each_driver_with_the_thresholds_of_its_own():
    from chopper_autotune.collect import autotune_advice, autotune_refusal
    settings = {'autotune_tmc stepper_x': {'sg4_thrs': 80}, 'autotune_tmc stepper_x1': {'sg4_thrs': 60}}
    advice = autotune_advice(settings, '2209', 'stepper_x', 'stepper_x1')
    assert ('1) in [tmc2209 stepper_x] set driver_SGTHRS: 80 and in [tmc2209 stepper_x1] set '
            'driver_SGTHRS: 60 (autotune sets these') in advice
    assert '2) remove [autotune_tmc stepper_x] and [autotune_tmc stepper_x1] and restart' in advice
    assert autotune_refusal('2209', 'stepper_x', 'stepper_x1', settings=settings).startswith(
        'not saving [tmc2209 stepper_x] and [tmc2209 stepper_x1]: autotune resets')
    assert 'remove [autotune_tmc stepper_x] and [autotune_tmc stepper_x1], restart' \
        in autotune_advice({}, '2208', 'stepper_x', 'stepper_x1')


CFG_RAIL_ABE = CFG_ABE + """
[tmc2209 stepper_x1]
uart_pin: PA4
driver_TOFF: 3
"""
RAIL_RUN = {'motion': 'rail', 'steppers': ['stepper_x', 'stepper_x1']}
RAIL_ON_X = {'stepper_x': {}, 'stepper_x1': {}, 'tmc2209 stepper_x': {}, 'tmc2209 stepper_x1': {}}


def rail_on(text: str, combo: tmc.Chopper, *steppers: str) -> str:
    """The config with combo in [tmc2209 <stepper>] of each of steppers, motor A's rail by default."""
    for stepper in steppers or RAIL_RUN['steppers']:
        text = updated_options(text, 'tmc2209 ' + stepper, register_options(combo.fields()))
    return text


def rail_changed(mk) -> 'set[str]':
    """changed(), the twin of motor A too."""
    text = mk.files['printer.cfg']
    twin = re.search(r'driver_TOFF: (\d+)', text.split('[tmc2209 stepper_x1]')[1]).group(1)
    return changed(mk) | ({'stepper_x1'} if twin != '3' else set())


def test_save_writes_a_rail_into_every_section_of_it_and_the_line_names_them(runs, save):
    # AWD on X (#129): the registers go to both drivers of motor A, and the console says so
    runs('01_x', 'x', A, **RAIL_RUN)
    runs('02_y', 'y', B)
    line = ('motor A: %s ' + A.label() + ' into [tmc2209 stepper_x] and [tmc2209 stepper_x1] '
            'from run 01_x' + TBL0_A)
    dry = save('MOTOR=A', 'DRY_RUN=1', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE},
                                                        settings=RAIL_ON_X))
    assert console(dry) == [line % 'would save', 'DRY_RUN=1: nothing written, Klipper keeps running']
    assert dry.uploads == [] and 'RESTART' not in dry.scripts
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE}, settings=RAIL_ON_X))
    assert rail_changed(mk) == {'stepper_x', 'stepper_x1'}
    assert console(mk) == [line % 'saving'] and mk.scripts[-1] == 'RESTART'


def test_a_rail_that_kept_its_shared_registers_is_not_rewritten(runs, save):
    own = tmc.Chopper(0, 2, 2, 12)
    runs('01_x', 'x', own, kept=True, **RAIL_RUN)
    holding = {'driver_' + field: value for field, value in own.fields().items()}
    settings = dict(RAIL_ON_X, **{'tmc2209 stepper_x': holding, 'tmc2209 stepper_x1': holding})
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': rail_on(CFG_RAIL_ABE, own)},
                                          settings=settings))
    assert mk.uploads == [] and 'RESTART' not in mk.scripts
    assert console(mk)[0] == ('motor A: your registers %s stay in [tmc2209 stepper_x] and '
                              '[tmc2209 stepper_x1]. In run 01_x, neither the winner nor Klipper '
                              'defaults was quieter than them in all 4 rounds' % own.label())
    # the twin on other registers since: the save puts the pair on the kept ones again
    settings['tmc2209 stepper_x1'] = {'driver_toff': 3}
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE}, settings=settings))
    assert rail_changed(mk) == {'stepper_x', 'stepper_x1'}


@pytest.mark.parametrize('run, settings, refusal', [
    # klipper_tmc_autotune came onto the twin after the run
    (RAIL_RUN, dict(RAIL_ON_X, **{'autotune_tmc stepper_x1': {'tuning_goal': 'performance'}}),
     'motor A: not saving [tmc2209 stepper_x1]: autotune resets'),
    # the twin got another driver model since
    (RAIL_RUN, {'stepper_x': {}, 'stepper_x1': {}, 'tmc2209 stepper_x': {}, 'tmc5160 stepper_x1': {}},
     'motor A: tune motor A again: its dataset measured TMC2209 drivers, the config gives '
     'stepper_x1 TMC5160 now'),
    # the run measured the pair, the config drives the axis with stepper_x alone now
    (RAIL_RUN, {'stepper_x': {}, 'tmc2209 stepper_x': {}},
     'motor A: tune motor A again: its dataset measured stepper_x, stepper_x1, the config '
     'drives the axis with stepper_x alone now'),
    (dict(RAIL_RUN, autotune='auto'), RAIL_ON_X,
     'motor A: not saving [tmc2209 stepper_x] and [tmc2209 stepper_x1]: measured under autotune'),
])
def test_save_skips_a_rail_it_may_not_write_whole_and_saves_the_rest(runs, save, run, settings,
                                                                     refusal):
    runs('01_x', 'x', A, **run)
    runs('02_y', 'y', B)
    mk = save('MOTOR=AB', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE}, settings=settings))
    assert rail_changed(mk) == {'stepper_y'}
    assert console(mk)[0].startswith(refusal)
    with pytest.raises(SystemExit, match='^' + re.escape(refusal)):
        save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE}, settings=settings))


BEFORE_SAVE = """[include extra.cfg]

[tmc2209 stepper_x]
driver_TBL: 1
driver_toff = 3  # by hand
uart_pin: PA1
run_current: 1.20

[tmc2209 stepper_y]
uart_pin: PA2
run_current: 1.20
"""
EXTRA_CFG = """[tmc2209 extruder]
uart_pin: PA3
run_current: 0.65
"""
# as SAVE_CONFIG appends it after SHAPER_CALIBRATE and PROBE_CALIBRATE: inside the span
# of the last section of printer.cfg
AUTOSAVE = """
#*# <---------------------- SAVE_CONFIG ---------------------->
#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.
#*#
#*# [input_shaper]
#*# shaper_type_x = mzv
#*# shaper_freq_x = 52.4
#*#
#*# [probe]
#*# z_offset = 1.725
"""


def read(text: str) -> dict:
    """The options of each section as Klipper reads them: '#' starts a comment anywhere."""
    import configparser
    fileconfig = configparser.RawConfigParser(strict=False, inline_comment_prefixes=(';', '#'))
    fileconfig.read_string('\n'.join(line.split('#', 1)[0] for line in text.split('\n')))
    return {section: dict(fileconfig.items(section)) for section in fileconfig.sections()}


def saved_registers() -> FakeMoonraker:
    """A printer whose last save wrote registers of motors A and B into printer.cfg."""
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    run_save(mk, [(X, A), (Y, B)])
    mk.scripts.clear()
    return mk


def test_backup_puts_back_only_the_lines_the_last_save_wrote(monkeypatch):
    mk = saved_registers()
    # after the save: SAVE_CONFIG appends its block, a hand lowers a current the save did not write
    by_hand = ('run_current: 1.20\n', 'run_current: 1.10\n', 1)
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(*by_hand) + AUTOSAVE
    backup(mk, monkeypatch)
    assert mk.files['printer.cfg'] == BEFORE_SAVE.replace(*by_hand) + AUTOSAVE
    assert mk.files['extra.cfg'] == EXTRA_CFG
    assert mk.scripts[-1] == 'RESTART'


def test_backup_undoes_the_last_save_alone(monkeypatch):
    # save 1 wrote the extruder into extra.cfg, save 2 the run currents into printer.cfg:
    # the copies of both files are there, the rollback undoes save 2 only
    from chopper_autotune.analyze import run_save_currents
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    run_save(mk, [], extruder_for(mk))
    first = dict(mk.files)
    run_save_currents(mk, [('2209', 'stepper_x', 0.8), ('2209', 'stepper_y', 0.9)])
    backup(mk, monkeypatch)
    assert read(mk.files['printer.cfg']) == read(first['printer.cfg'])
    assert mk.files['extra.cfg'] == first['extra.cfg']
    assert read(first['extra.cfg'])['tmc2209 extruder']['driver_toff'] == '7'


def test_a_second_backup_finds_nothing_to_put_back(monkeypatch):
    from chopper_autotune import analyze
    mk = saved_registers()
    backup(mk, monkeypatch)
    # measured after the rollback, against the registers it put back
    envelope = analyze.RESULTS_HOME / 'envelope.json'
    envelope.write_text('{}')
    rolled_back, mk.uploads, mk.scripts = dict(mk.files), [], []
    backup(mk, monkeypatch)
    assert mk.files == rolled_back and mk.uploads == [] and 'RESTART' not in mk.scripts
    assert console(mk) == ['Nothing to put back from the last save, made %s: the lines it wrote '
                           'already have the values they had before it. Klipper keeps running' % when(mk)]
    assert envelope.exists()


def test_a_backup_after_a_hand_put_the_lines_back_still_rolls_the_save_back(runs, save, monkeypatch):
    # the next CHOPPER_SAVE would write the rolled-back registers again
    runs('01_x', 'x', A, age=60)
    mk = save('MOTOR=ABE')
    mk.files['printer.cfg'], mk.scripts = CFG_ABE, []
    backup(mk, monkeypatch)
    assert console(mk) == ['Nothing to put back from the last save, made %s: the lines it wrote '
                           'already have the values they had before it. Klipper keeps running' % when(mk)]
    mk.scripts = []
    save('MOTOR=ABE', mk=mk)
    assert console(mk)[0].startswith('motor A: not saving run 01_x: it is older than the last '
                                     'CHOPPER_RESTORE')
    assert mk.files['printer.cfg'] == CFG_ABE


def test_a_backup_after_defaults_puts_back_the_registers_it_replaced(monkeypatch):
    mk = saved_registers()
    tuned = read(mk.files['printer.cfg'])
    restore(mk, monkeypatch, 'DEFAULTS')
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['driver_tbl'] == '2'
    mk.files['printer.cfg'] += AUTOSAVE
    backup(mk, monkeypatch)
    assert read(mk.files['printer.cfg']) == tuned
    assert mk.files['printer.cfg'].endswith(AUTOSAVE)


def test_an_extruder_tune_that_saves_is_rolled_back_too(monkeypatch):
    # CHOPPER_EXTRUDER SAVE=1 writes through a call of its own, not through CHOPPER_SAVE's
    from types import SimpleNamespace

    from chopper_autotune import extruder, moonraker
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG}, settings=read(EXTRA_CFG))
    monkeypatch.setattr(moonraker, 'Moonraker', lambda url: mk)
    sent = []
    kl = SimpleNamespace(settings=lambda: read(EXTRA_CFG), gcode=sent.append, subscribe_accel=lambda chip: None)
    monkeypatch.setattr('chopper_autotune.extruder.wait_for_heat', lambda *args: None)
    monkeypatch.setattr('chopper_autotune.extruder.check_live', lambda *args: None)
    kl.request = lambda *args: {'status': {'extruder': {'target': 0}}}
    for name, stub in (('refuse_if_printing', lambda kl: None),
                       ('extruder_hardware', lambda kl, axis: SimpleNamespace(accel_chip='adxl345',
                                                                           display=False)),
                       ('resolve_extruder_stealth', lambda kl, driver, stealth: None),
                       ('measure', lambda *args: (50. if 'FIELD=toff VALUE=4' in sent[-1] else 100., 0))):
        monkeypatch.setattr(extruder, name, stub)
    parser = build_parser()
    extruder.extruder_tune(kl, parser.parse_args(_gcode_args(['extruder', 'SPEED=5', 'YES=1', 'SAVE=1'],
                                                             boolean_flags(parser))))
    assert {'driver_tbl', 'driver_toff', 'driver_hstrt', 'driver_hend'} \
        <= set(read(mk.files['extra.cfg'])['tmc2209 extruder'])
    backup(mk, monkeypatch)
    assert mk.files['extra.cfg'] == EXTRA_CFG and mk.files['printer.cfg'] == BEFORE_SAVE


def when(mk) -> str:
    return datetime.fromtimestamp(json.loads(mk.files[LAST_SAVE])['time']).strftime('%Y-%m-%d %H:%M')


@pytest.mark.parametrize('edit, warning', [
    # a hand or another tool rewrote a line of the save
    (('driver_TOFF: 8', 'driver_TOFF: 5'),
     '[tmc2209 stepper_x] driver_TOFF changed after the save: the save wrote 8, the config has 5. '
     'Confirm to restore 3'),
    (('driver_TOFF: 8  # by hand\n', ''),
     '[tmc2209 stepper_x] driver_TOFF changed after the save: the save wrote 8, the config has '
     'no such line. Confirm to restore 3'),
    (('driver_HEND: 2\n', 'driver_HEND: 9\n'),
     '[tmc2209 stepper_y] driver_HEND changed after the save: the save wrote 2, the config has 9. '
     "Confirm to restore Klipper's default"),
])
def test_overwriting_a_later_manual_edit_requires_confirmation(monkeypatch, edit, warning):
    mk = saved_registers()
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace(*edit)
    before = dict(mk.files)
    mk.uploads.clear()
    with pytest.raises(SystemExit, match='CHOPPER_RESTORE BACKUP=1 REVIEW=') as pending:
        backup(mk, monkeypatch)
    assert [line for line in console(mk) if 'changed after the save' in line] == [warning]
    assert mk.files == before and not mk.uploads and 'RESTART' not in mk.scripts
    restore(mk, monkeypatch, 'BACKUP', str(pending.value).split()[-1])
    config = read(mk.files['printer.cfg'])
    assert config['tmc2209 stepper_x']['driver_toff'] == '3'
    assert config['tmc2209 stepper_x']['driver_tbl'] == '1'
    assert not any(option.startswith('driver_') for option in config['tmc2209 stepper_y'])
    assert mk.scripts[-1] == 'RESTART'


@pytest.mark.parametrize('comment', ['# stock', '; stock'])
def test_a_line_put_back_by_hand_stays_as_the_hand_wrote_it(monkeypatch, comment):
    # Klipper reads the value without the comment: nothing changed after the save, nothing to say
    mk = saved_registers()
    by_hand = 'driver_TOFF: 3 %s\n' % comment
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('driver_TOFF: 8  # by hand\n', by_hand)
    backup(mk, monkeypatch)
    assert not any('changed after the save' in line for line in console(mk))
    assert by_hand in mk.files['printer.cfg']


def test_the_console_names_the_lines_before_klipper_restarts(monkeypatch):
    mk = saved_registers()
    backup(mk, monkeypatch)
    assert console(mk) == [
        'Rolling back the last save, made %s:' % when(mk),
        "printer.cfg [tmc2209 stepper_x] gets back driver_TBL: 1, driver_TOFF: 3 and Klipper's "
        'defaults for driver_HSTRT, driver_HEND',
        "printer.cfg [tmc2209 stepper_y] gets back Klipper's defaults for driver_TBL, driver_TOFF, "
        'driver_HSTRT, driver_HEND',
        'The rest of the config stays as it is, including what SAVE_CONFIG wrote. Klipper restarts now']
    assert [script.startswith('RESPOND') for script in mk.scripts] == [True, False]
    assert mk.scripts[-1] == 'RESTART'


def test_a_section_gone_since_the_save_is_named_and_the_rest_goes_back(monkeypatch):
    mk = saved_registers()
    text = mk.files['printer.cfg']
    mk.files['printer.cfg'] = text[:text.index('[tmc2209 stepper_y]')]
    backup(mk, monkeypatch)
    assert '[tmc2209 stepper_y] is not in the config any more: nothing to put back there' \
        in console(mk)
    assert read(mk.files['printer.cfg'])['tmc2209 stepper_x']['driver_toff'] == '3'
    # the rollback did not reach motor B
    from chopper_autotune.analyze import last_restore
    assert last_restore('A') > 0 and last_restore('B') == 0


def test_with_every_section_of_the_save_gone_nothing_goes_back(monkeypatch):
    # the motors got another driver: no line of the save is left to hold its old value
    mk = saved_registers()
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('[tmc2209 ', '[tmc2240 ')
    files = dict(mk.files)
    backup(mk, monkeypatch)
    assert console(mk) == [
        '[tmc2209 stepper_x] is not in the config any more: nothing to put back there',
        '[tmc2209 stepper_y] is not in the config any more: nothing to put back there',
        'Nothing to put back from the last save, made %s. Klipper keeps running' % when(mk)]
    assert mk.files == files and 'RESTART' not in mk.scripts


def test_a_file_that_ends_without_a_newline_gets_its_lines_back(monkeypatch):
    # as a web editor may leave it: the old last line goes back under the section header
    extra = EXTRA_CFG + 'driver_TOFF: 3'
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': extra})
    run_save(mk, [], extruder_for(mk))
    backup(mk, monkeypatch)
    assert read(mk.files['extra.cfg']) == read(extra)


# motor A on two drivers (#129), stepper_x in printer.cfg, its twin in awd.cfg
RAIL_PRINTER = """[include awd.cfg]

[stepper_x]
step_pin: PA0

[tmc2209 stepper_x]
uart_pin: PA2
driver_TOFF: 3

[stepper_y]
step_pin: PA5

[tmc2209 stepper_y]
uart_pin: PA4
driver_TOFF: 3
"""
RAIL_AWD = """[stepper_x1]
step_pin: PA1

[tmc2209 stepper_x1]
uart_pin: PA3
driver_TOFF: 3
"""
W, O = tmc.Chopper(1, 4, 4, 3), tmc.Chopper(0, 2, 2, 12)
RAIL_X = dict(RAIL_RUN, driver='2209', stepper='stepper_x', axis='x')


def rail_registers(mk) -> 'list[dict]':
    """The driver_* lines of each driver of motor A as Klipper reads them at its next start."""
    from chopper_autotune.analyze import restart_settings
    klipper = restart_settings(mk)
    return [{option: value for option, value in klipper['tmc2209 ' + stepper].items()
             if option.startswith('driver_')} for stepper in RAIL_RUN['steppers']]


def test_backup_gives_each_driver_of_a_rail_its_own_lines_back(monkeypatch):
    # the drivers of motor A in two files, on different registers before the save; a hand
    # changed the twin after it
    awd = RAIL_AWD.replace('driver_TOFF: 3', 'driver_TOFF: 5')
    mk = started({'printer.cfg': RAIL_PRINTER, 'awd.cfg': awd})
    run_save(mk, [(RAIL_X, W)])
    assert sorted(json.loads(mk.files[LAST_SAVE])['sections']) == ['tmc2209 stepper_x',
                                                                   'tmc2209 stepper_x1']
    mk.files['awd.cfg'] = mk.files['awd.cfg'].replace('driver_TOFF: 4', 'driver_TOFF: 6')
    mk.scripts = []
    files = dict(mk.files)
    with pytest.raises(SystemExit, match='REVIEW=') as pending:
        backup(mk, monkeypatch)
    assert mk.files == files and 'RESTART' not in mk.scripts
    restore(mk, monkeypatch, 'BACKUP', str(pending.value).split()[-1])
    assert read(mk.files['printer.cfg']) == read(RAIL_PRINTER) and read(mk.files['awd.cfg']) == read(awd)
    assert ('[tmc2209 stepper_x1] driver_TOFF changed after the save: the save wrote 4, the config '
            'has 6. Confirm to restore 5') in console(mk)
    assert mk.scripts[-1] == 'RESTART'


def test_backup_after_defaults_on_a_rail_gives_each_driver_its_registers_back(monkeypatch):
    printer = rail_on(RAIL_PRINTER, W, 'stepper_x')
    awd = rail_on(RAIL_AWD, O, 'stepper_x1')
    mk = started({'printer.cfg': printer, 'awd.cfg': awd})
    restore(mk, monkeypatch, 'DEFAULTS')
    stock = {'driver_' + field: str(value) for field, value in tmc.DRIVERS['2209'].default.fields().items()}
    assert rail_registers(mk) == [stock, stock]
    backup(mk, monkeypatch)
    assert read(mk.files['printer.cfg']) == read(printer) and read(mk.files['awd.cfg']) == read(awd)


# a config split into folders, as [include config/*.cfg] reads it
STEPPERS = """[tmc2209 stepper_x]
uart_pin: PA1
run_current: 1.20
driver_TOFF: 3

[tmc2209 stepper_y]
uart_pin: PA2
run_current: 1.20
"""
# what an older version left beside the file before the save that wrote driver_TOFF: 3
OLD_COPY = STEPPERS.replace('driver_TOFF: 3', 'driver_TOFF: 5')
MOVE = ('This command moves the backup copies that older versions of the tool left next to your '
        'files into chopper-autotune/backups: %s. Their new names end in .bak, so Klipper does not '
        'read them through an [include] of .cfg files')
RESTART = '. Klipper stops using the old values when it restarts'
# the line of a config split into folders with OLD_COPY beside config/steppers.cfg
STEPPERS_COPY = ('Klipper reads config/steppers.chopper-backup.cfg through an [include]. In '
                 '[tmc2209 stepper_x], Klipper uses old values from it instead of the values in '
                 'your config. '
                 + MOVE % 'config/steppers.chopper-backup.cfg' + RESTART)


def split_config(**files) -> FakeMoonraker:
    """printer.cfg with [include config/*.cfg], config/steppers.cfg = STEPPERS and OLD_COPY
    beside it, unless files say otherwise."""
    return FakeMoonraker(dict({'printer.cfg': '[include config/*.cfg]\n', 'config/steppers.cfg': STEPPERS,
                               'config/steppers.chopper-backup.cfg': OLD_COPY}, **files))


def test_a_save_copies_each_file_into_the_backups_folder():
    # no [include ...*.cfg] takes these names: Klipper never reads the old values over the saved ones
    mk = FakeMoonraker({'printer.cfg': '[include config/*.cfg]\n[include extra.cfg]\n',
                        'config/steppers.cfg': STEPPERS, 'extra.cfg': EXTRA_CFG})
    run_save(mk, [(X, A)], extruder_for(mk))
    assert mk.uploads[:2] == ['chopper-autotune/backups/config/steppers.cfg.bak',
                              'chopper-autotune/backups/extra.cfg.bak']
    assert mk.files['chopper-autotune/backups/config/steppers.cfg.bak'] == STEPPERS
    assert mk.files['chopper-autotune/backups/extra.cfg.bak'] == EXTRA_CFG


def test_a_save_moves_the_old_copies_before_it_writes():
    # [include config/*.cfg] takes config/steppers.chopper-backup.cfg too, after the file it is
    # a copy of: Klipper merges the two sections, the values of the copy win
    mk = FakeMoonraker({'printer.cfg': '[include config/*.cfg]\n', 'config/steppers.cfg': STEPPERS,
                        'config/steppers.chopper-backup.cfg': OLD_COPY,
                        'printer.chopper-backup.cfg': 'pristine'})
    run_save(mk, [(X, A)], lines=['motor A: saving'])
    assert console(mk) == [
        'Klipper reads config/steppers.chopper-backup.cfg through an [include]. In '
        '[tmc2209 stepper_x], Klipper uses old values from it instead of the values in your '
        'config. '
        + MOVE % 'config/steppers.chopper-backup.cfg, printer.chopper-backup.cfg' + RESTART,
        'motor A: saving']
    assert mk.deletes == ['config/steppers.chopper-backup.cfg', 'printer.chopper-backup.cfg']
    assert mk.uploads == ['chopper-autotune/backups/config/steppers.cfg.bak',
                          'chopper-autotune/backups/printer.cfg.bak',
                          'chopper-autotune/backups/config/steppers.cfg.bak', LAST_SAVE,
                          'config/steppers.cfg']
    assert mk.files['chopper-autotune/backups/printer.cfg.bak'] == 'pristine'
    assert mk.files['chopper-autotune/backups/config/steppers.cfg.bak'] == STEPPERS
    assert not any(name.endswith('.chopper-backup.cfg') for name in mk.files)
    assert read(mk.files['config/steppers.cfg'])['tmc2209 stepper_x']['driver_toff'] == '8'


def restore(mk, monkeypatch, mode, *params):
    """CHOPPER_RESTORE <mode>=1 with the macro's other `params` against mk."""
    from chopper_autotune import analyze
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    parser = build_parser()
    analyze.run_restore_config(parser.parse_args(_gcode_args(['restore', mode + '=1', *params],
                                                             boolean_flags(parser))))


def backup(mk, monkeypatch):
    """CHOPPER_RESTORE BACKUP=1 against mk."""
    restore(mk, monkeypatch, 'BACKUP')


@pytest.mark.parametrize('mode, after', [
    ('BACKUP', 'Replacing whole files: '
               'config/steppers.cfg from chopper-autotune/backups/config/steppers.cfg.bak'),
    ('DEFAULTS', None)])
def test_a_restore_moves_the_old_copies_before_it_writes(monkeypatch, mode, after):
    mk = split_config()
    if mode == 'BACKUP':
        confirm_whole_files(mk, monkeypatch)
    else:
        restore(mk, monkeypatch, mode)
    assert console(mk)[0] == STEPPERS_COPY
    assert console(mk)[1:2] == ([after] if after else [])
    assert mk.uploads[0] == 'chopper-autotune/backups/config/steppers.cfg.bak'
    assert mk.deletes == ['config/steppers.chopper-backup.cfg']
    assert mk.scripts[-1] == 'RESTART'


@pytest.mark.parametrize('save', [
    lambda mk, monkeypatch: run_save(mk, [(X, A)]),
    lambda mk, monkeypatch: confirm_whole_files(mk, monkeypatch)])
def test_the_console_hears_of_the_old_copies_before_the_first_write(monkeypatch, save):
    from chopper_autotune.moonraker import MoonrakerError
    mk = split_config()

    def fail(name, content):
        raise MoonrakerError('cannot upload %s' % name)
    mk.upload_config = fail
    with pytest.raises(MoonrakerError):
        save(mk, monkeypatch)
    assert console(mk) == [STEPPERS_COPY]
    assert mk.files['config/steppers.chopper-backup.cfg'] == OLD_COPY


def test_with_nothing_to_save_the_old_copies_move_all_the_same(save):
    # else Klipper reads the old registers until a save that writes something
    mk = save('MOTOR=ABE', mk=split_config())
    assert console(mk) == [STEPPERS_COPY, 'motor A: no tuning run to save',
                           'motor B: no tuning run to save', 'motor E: no CHOPPER_EXTRUDER run to save',
                           'Nothing to save, Klipper keeps running']
    assert mk.deletes == ['config/steppers.chopper-backup.cfg'] and 'RESTART' not in mk.scripts


def test_a_dry_run_names_the_old_copies_and_moves_nothing(save):
    mk = save('DRY_RUN=1', mk=split_config())
    assert console(mk)[0] == STEPPERS_COPY.replace(' moves ', ' would move ').replace(RESTART, '')
    assert mk.uploads == [] and mk.deletes == []


def test_the_old_copies_stay_while_printing(save):
    mk = split_config()
    mk.printing = True
    with pytest.raises(SystemExit, match='busy printing'):
        save('MOTOR=ABE', mk=mk)
    assert console(mk) == [] and mk.uploads == [] and mk.deletes == []


def test_klipper_settings_are_weighed_as_without_the_old_copies():
    # an option and a section that only the copy has go, a value the copy gave goes back
    from chopper_autotune.analyze import old_copies, settings_without
    mk = split_config(**{'config/steppers.chopper-backup.cfg': OLD_COPY.replace(
        'driver_TOFF: 5', 'driver_TOFF: 5\ndriver_HEND: 9') + '\n[tmc2209 stepper_z]\nuart_pin: PA4\n'})
    klipper = {'tmc2209 stepper_x': {'uart_pin': 'PA1', 'driver_toff': 5, 'driver_hend': 9},
               'tmc2209 stepper_y': {'uart_pin': 'PA2'}, 'tmc2209 stepper_z': {'uart_pin': 'PA4'}}
    assert settings_without(klipper, old_copies(mk)[2]) == {
        'tmc2209 stepper_x': {'uart_pin': 'PA1', 'driver_toff': '3'},
        'tmc2209 stepper_y': {'uart_pin': 'PA2'}}


def test_defaults_moves_the_old_copies_with_nothing_else_to_write(monkeypatch):
    # the config has no driver_* line left, and Klipper reads the copy's
    mk = split_config(**{'config/steppers.cfg': STEPPERS.replace('driver_TOFF: 3\n', '')})
    with pytest.raises(SystemExit, match='no tuned TMC sections found'):
        restore(mk, monkeypatch, 'DEFAULTS')
    assert console(mk) == [STEPPERS_COPY]
    assert mk.deletes == ['config/steppers.chopper-backup.cfg']


def test_a_save_to_a_section_only_an_old_copy_holds_keeps_the_copy_in_place():
    mk = split_config(**{'config/steppers.cfg': STEPPERS.split('\n\n')[1]})
    with pytest.raises(SystemExit, match=r'section \[tmc2209 stepper_x\] not found in any config file'):
        run_save(mk, [(X, A)])
    assert not mk.deletes and not mk.uploads and 'RESTART' not in mk.scripts


def test_registers_a_run_kept_from_an_old_copy_go_into_the_config(runs, save):
    # Klipper ran the motor on the registers of the copy, and the run kept them: once the
    # copy moves, the lines of the config would run instead
    own = tmc.Chopper(0, 2, 2, 12)
    runs('01_x', 'x', own, kept=True)
    mk = split_config(**{'config/steppers.chopper-backup.cfg': updated_options(
        STEPPERS, 'tmc2209 stepper_x', register_options(own.fields()))})
    mk.config_settings = {'tmc2209 stepper_x': {'driver_' + field: value
                                                for field, value in own.fields().items()}}
    save('MOTOR=A', mk=mk)
    assert console(mk) == [STEPPERS_COPY, 'motor A: saving %s from run 01_x%s' % (own.label(), TBL0_A)]
    assert read(mk.files['config/steppers.cfg'])['tmc2209 stepper_x']['driver_toff'] == '2'


RAIL_MAIN = RAIL_PRINTER.replace('[include awd.cfg]\n\n', '')
RAIL_STEPPERS = RAIL_MAIN + '\n' + RAIL_AWD
RAIL_SAVING = 'motor A: saving %s into [tmc2209 stepper_x] and [tmc2209 stepper_x1] from run 01_x'


@pytest.mark.parametrize('files', [
    # an older version saved W and left its copy beside the file: Klipper reads the copy last
    {'config/steppers.cfg': rail_on(RAIL_STEPPERS, W),
     'config/steppers.chopper-backup.cfg': rail_on(RAIL_STEPPERS, O)},
    # the twin in a file of its own, without a copy: Klipper runs stepper_x on O, stepper_x1 on W
    {'config/main.cfg': rail_on(RAIL_MAIN, W, 'stepper_x'),
     'config/main.chopper-backup.cfg': rail_on(RAIL_MAIN, O, 'stepper_x'),
     'config/zz_awd.cfg': rail_on(RAIL_AWD, W, 'stepper_x1')}], ids=['copy', 'twin apart'])
def test_a_rail_run_ending_on_the_registers_of_the_files_is_saved_while_klipper_runs_a_copy(
        runs, save, files):
    runs('01_x', 'x', W, **RAIL_RUN)
    mk = save('MOTOR=A', mk=started(files))
    assert console(mk)[1] == RAIL_SAVING % W.label() and mk.scripts[-1] == 'RESTART'
    regs = {'driver_' + field: str(value) for field, value in W.fields().items()}
    assert rail_registers(mk) == [regs, regs]


@pytest.mark.parametrize('kept', [False, True])
def test_a_rail_run_ending_on_what_klipper_runs_is_saved_once_a_copy_moved_without_a_restart(
        runs, save, kept):
    # a CHOPPER_SAVE with nothing to write moved the copy: Klipper runs O until it restarts,
    # the file gives W
    mk = started({'config/steppers.cfg': rail_on(RAIL_STEPPERS, W),
                  'config/steppers.chopper-backup.cfg': rail_on(RAIL_STEPPERS, O)})
    save('MOTOR=ABE', mk=mk)
    assert 'config/steppers.chopper-backup.cfg' not in mk.files and 'RESTART' not in mk.scripts
    runs('01_x', 'x', O, kept=kept, **RAIL_RUN)
    mk.scripts = []
    save('MOTOR=A', mk=mk)
    assert console(mk) == [RAIL_SAVING % O.label() + TBL0_A] and mk.scripts[-1] == 'RESTART'
    regs = {'driver_' + field: str(value) for field, value in O.fields().items()}
    assert rail_registers(mk) == [regs, regs]


@pytest.mark.parametrize('kept', [False, True])
def test_a_rail_run_ending_on_registers_klipper_runs_from_a_copy_names_how_to_save_them(
        runs, save, kept):
    # an older version saved W, then CHOPPER_RESTORE DEFAULTS=1 wrote the defaults and left
    # the copy with W beside the file: Klipper runs W. Once the copy moves, a restart brings
    # the defaults, so each command that says what is left to do names the save
    from chopper_autotune import analyze, collect
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import Dataset
    root = runs('01_x', 'x', W, kept=kept, **RAIL_RUN)
    mk = started({'config/steppers.cfg': RAIL_STEPPERS,
                  'config/steppers.chopper-backup.cfg': rail_on(RAIL_STEPPERS, W)})
    ds = Dataset.open(root)
    assert collect.hear_and_save(mk.settings(), ds, mk) == [
        'To hear the registers this run found, set them live: CHOPPER_ANALYZE MOTOR=A APPLY=1',
        'To save the registers this run found: CHOPPER_SAVE MOTOR=A']
    applied = analyze.applied_line(mk, ds.manifest(), str(root), W,
                                   build_parser().parse_args(['analyze', str(root), '--apply']))
    assert applied.endswith('until Klipper restarts. Klipper runs them from the config it loaded. '
                            'At its next start, Klipper loads other registers from its config '
                            'files. To save them: CHOPPER_ANALYZE DATASET=%s SAVE=1' % root)
    save('MOTOR=A', mk=mk)
    assert console(mk)[1] == RAIL_SAVING % W.label() and mk.scripts[-1] == 'RESTART'


SAVING = 'motor A: saving %s from run 01_x'


def registers(mk) -> dict:
    """The driver_* lines of [tmc2209 stepper_x] as Klipper reads them at its next start."""
    from chopper_autotune.analyze import restart_settings
    return {option: value for option, value in restart_settings(mk)['tmc2209 stepper_x'].items()
            if option.startswith('driver_')}


def test_a_run_ending_on_the_registers_of_the_files_is_saved_while_klipper_runs_a_copy(runs,
                                                                                       save):
    # an older version saved W and left its copy beside the file: Klipper reads the copy last
    runs('01_x', 'x', W)
    mk = save('MOTOR=A', mk=started({'config/steppers.cfg': config_on(STEPPERS, stepper_x=W),
                                     'config/steppers.chopper-backup.cfg':
                                         config_on(STEPPERS, stepper_x=O)}))
    assert console(mk)[1] == SAVING % W.label() and mk.scripts[-1] == 'RESTART'
    assert registers(mk) == {'driver_' + field: str(value) for field, value in W.fields().items()}


@pytest.mark.parametrize('kept', [False, True])
def test_a_run_ending_on_what_klipper_runs_is_saved_once_a_copy_moved_without_a_restart(
        runs, save, kept):
    # a CHOPPER_SAVE with nothing to write moved the copy: Klipper runs O until it restarts,
    # the file gives W
    mk = started({'config/steppers.cfg': config_on(STEPPERS, stepper_x=W),
                  'config/steppers.chopper-backup.cfg': config_on(STEPPERS, stepper_x=O)})
    save('MOTOR=ABE', mk=mk)
    assert 'config/steppers.chopper-backup.cfg' not in mk.files and 'RESTART' not in mk.scripts
    runs('01_x', 'x', O, kept=kept)
    mk.scripts = []
    save('MOTOR=A', mk=mk)
    assert console(mk) == [(SAVING + '%s') % (O.label(), TBL0_A)] and mk.scripts[-1] == 'RESTART'
    assert registers(mk) == {'driver_' + field: str(value) for field, value in O.fields().items()}


@pytest.mark.parametrize('kept', [False, True])
def test_a_run_ending_on_registers_klipper_runs_from_a_copy_names_how_to_save_them(
        runs, save, kept):
    # an older version saved W, then CHOPPER_RESTORE DEFAULTS=1 wrote the defaults and left
    # the copy with W beside the file: Klipper runs W. Once the copy moves, a restart brings
    # the defaults, so each command that says what is left to do names the save
    from chopper_autotune import analyze, collect
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import Dataset
    root = runs('01_x', 'x', W, kept=kept)
    mk = started({'config/steppers.cfg': STEPPERS,
                  'config/steppers.chopper-backup.cfg': config_on(STEPPERS, stepper_x=W)})
    ds = Dataset.open(root)
    assert collect.hear_and_save(mk.settings(), ds, mk) == [
        'To hear the registers this run found, set them live: CHOPPER_ANALYZE MOTOR=A APPLY=1',
        'To save the registers this run found: CHOPPER_SAVE MOTOR=A']
    applied = analyze.applied_line(mk, ds.manifest(), str(root), W,
                                   build_parser().parse_args(['analyze', str(root), '--apply']))
    assert applied.endswith('until Klipper restarts. Klipper runs them from the config it loaded. '
                            'At its next start, Klipper loads other registers from its config '
                            'files. To save them: CHOPPER_ANALYZE DATASET=%s SAVE=1' % root)
    save('MOTOR=A', mk=mk)
    assert console(mk)[1] == SAVING % W.label() and mk.scripts[-1] == 'RESTART'


# the first sentence of the line about OLD_COPY beside config/steppers.cfg
OLD_STEPPER_X = ('Klipper reads config/steppers.chopper-backup.cfg through an [include]. In '
                 '[tmc2209 stepper_x], Klipper uses old values from it instead of the values in '
                 'your config')
NONE_CHANGES = ('Klipper reads config/steppers.chopper-backup.cfg through an [include], but this '
                'changes none of the values Klipper uses')


@pytest.mark.parametrize('files, line', [
    # the copy differs in one section: Klipper reads that one from it
    ({'config/steppers.chopper-backup.cfg': OLD_COPY, 'config/steppers.cfg': STEPPERS}, OLD_STEPPER_X),
    # listed in another order: Klipper reads the files a pattern takes sorted by name
    ({'config/steppers.cfg': STEPPERS, 'config/steppers.chopper-backup.cfg': OLD_COPY,
      'config/extruder.chopper-backup.cfg': EXTRA_CFG.replace('0.65', '0.50'),
      'config/extruder.cfg': EXTRA_CFG},
     'Klipper reads config/extruder.chopper-backup.cfg, config/steppers.chopper-backup.cfg through '
     'an [include]. In [tmc2209 extruder], [tmc2209 stepper_x], Klipper uses old values from them '
     'instead of the values in your config'),
    # a copy Klipper reads that changes nothing is not named with the one that does
    ({'config/steppers.cfg': STEPPERS, 'config/steppers.chopper-backup.cfg': OLD_COPY,
      'config/extruder.chopper-backup.cfg': EXTRA_CFG, 'config/extruder.cfg': EXTRA_CFG},
     OLD_STEPPER_X),
    # two copies give one option: Klipper takes it from the one it reads last
    ({'config/steppers.chopper-backup.cfg': OLD_COPY, 'config/steppers.cfg': STEPPERS,
      'late/steppers.chopper-backup.cfg': OLD_COPY,
      'printer.cfg': '[include config/*.cfg]\n[include late/*.cfg]\n'},
     'Klipper reads late/steppers.chopper-backup.cfg through an [include]. In [tmc2209 stepper_x], '
     'Klipper uses old values from it instead of the values in your config'),
    # a section the config no longer has comes back from the copy, with options or without
    ({'config/steppers.chopper-backup.cfg': STEPPERS + '\n[tmc2209 stepper_z]\nuart_pin: PA4\n',
      'config/steppers.cfg': STEPPERS},
     'Klipper reads config/steppers.chopper-backup.cfg through an [include]. In '
     '[tmc2209 stepper_z], Klipper uses old values from it instead of the values in your config'),
    ({'config/steppers.chopper-backup.cfg': STEPPERS + '\n[exclude_object]\n',
      'config/steppers.cfg': STEPPERS},
     'Klipper reads config/steppers.chopper-backup.cfg through an [include]. In [exclude_object], '
     'Klipper uses old values from it instead of the values in your config'),
    # a pattern is taken from the folder of the file the [include] is in
    ({'printer.cfg': '[include config/main.cfg]\n', 'config/main.cfg': '[include parts/*.cfg]\n',
      'config/parts/steppers.cfg': STEPPERS, 'config/parts/steppers.chopper-backup.cfg': OLD_COPY},
     'Klipper reads config/parts/steppers.chopper-backup.cfg through an [include]. In '
     '[tmc2209 stepper_x], Klipper uses old values from it instead of the values in your config'),
    ({'config/steppers.chopper-backup.cfg': STEPPERS, 'config/steppers.cfg': STEPPERS}, NONE_CHANGES),
    # read later, the file itself puts its values back over the copy, which still holds others
    ({'config/steppers.chopper-backup.cfg': OLD_COPY, 'config/steppers.cfg': STEPPERS,
      'printer.cfg': '[include config/*.cfg]\n[include config/steppers.cfg]\n'}, NONE_CHANGES),
    # a section of the file with the [include], above it, loses to the copy
    ({'config/steppers.chopper-backup.cfg': STEPPERS.replace('uart_pin: PA2\nrun_current: 1.20',
                                                             'uart_pin: PA2\nrun_current: 1.00'),
      'config/steppers.cfg': STEPPERS,
      'printer.cfg': '[tmc2209 stepper_y]\nrun_current: 1.20\n\n[include config/*.cfg]\n'},
     'Klipper reads config/steppers.chopper-backup.cfg through an [include]. In '
     '[tmc2209 stepper_y], Klipper uses old values from it instead of the values in your config'),
    # one below it wins over the copy
    ({'config/steppers.chopper-backup.cfg': OLD_COPY.replace('run_current: 1.20', 'run_current: 1.00'),
      'config/steppers.cfg': STEPPERS.replace('driver_TOFF: 3', 'driver_TOFF: 5'),
      'printer.cfg': '[include config/*.cfg]\n\n[tmc2209 stepper_x]\nrun_current: 1.20\n'
                     '[tmc2209 stepper_y]\nrun_current: 1.20\n'}, NONE_CHANGES),
    ({'config/steppers.chopper-backup.cfg': OLD_COPY, 'config/steppers.cfg': STEPPERS,
      'printer.cfg': '[include config/steppers.cfg]\n'}, None),
])
def test_the_old_copies_line_names_the_sections_klipper_reads_from_them(files, line):
    from chopper_autotune.analyze import old_copies
    moves, lines, _ = old_copies(FakeMoonraker(dict({'printer.cfg': '[include config/*.cfg]\n'},
                                                    **files)))
    old = [name for name in files if name.endswith('.chopper-backup.cfg')]
    assert lines == [(line + '. ' if line else '') + MOVE % ', '.join(old)
                     + (RESTART if line and ' uses old values ' in line else '')]
    assert moves == {name: ('chopper-autotune/backups/'
                            + name.replace('.chopper-backup.cfg', '.cfg.bak'), files[name])
                     for name in old}


def test_without_old_copies_nothing_moves():
    from chopper_autotune.analyze import old_copies
    mk = FakeMoonraker({'printer.cfg': CFG, 'chopper-autotune/backups/printer.cfg.bak': CFG})
    assert old_copies(mk) == ({}, [], {})


WHOLE_FILES = ('Replacing whole files: '
               'printer.cfg from chopper-autotune/backups/printer.cfg.bak, extra.cfg from '
               'chopper-autotune/backups/extra.cfg.bak')
LOST = ('This also undoes anything written to these files after the tool copied them, such as the '
        'input shaper, bed mesh and Z offset from SAVE_CONFIG. Klipper restarts now')


def preview_whole_files(mk, monkeypatch):
    with pytest.raises(SystemExit, match='last-save.json') as refusal:
        backup(mk, monkeypatch)
    command = re.search(r'CHOPPER_RESTORE BACKUP=1 (WHOLE_FILES=[0-9a-f]{16})', str(refusal.value))
    assert command
    return command.group(1)


def confirm_whole_files(mk, monkeypatch):
    confirmation = preview_whole_files(mk, monkeypatch)
    mk.scripts.clear()
    restore(mk, monkeypatch, 'BACKUP', confirmation)


def test_a_save_without_a_record_needs_confirmation_before_replacing_files(monkeypatch):
    # a save of an older version wrote no record
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE + AUTOSAVE, 'extra.cfg': EXTRA_CFG,
                        'chopper-autotune/backups/printer.cfg.bak': BEFORE_SAVE,
                        'chopper-autotune/backups/extra.cfg.bak': '# pristine\n'})
    files = dict(mk.files)
    confirmation = preview_whole_files(mk, monkeypatch)
    assert mk.files == files and not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts
    preview = ' '.join(console(mk))
    assert 'printer.cfg' in preview and 'extra.cfg' in preview and 'SAVE_CONFIG' in preview
    mk.scripts.clear()
    restore(mk, monkeypatch, 'BACKUP', confirmation)
    assert mk.files['printer.cfg'] == BEFORE_SAVE and mk.files['extra.cfg'] == '# pristine\n'
    assert console(mk) == [WHOLE_FILES, LOST]
    assert [script.startswith('RESPOND') for script in mk.scripts] == [True, False]
    assert mk.scripts[-1] == 'RESTART'


def test_preview_leaves_an_included_backup_in_place(monkeypatch):
    mk = split_config()
    files = dict(mk.files)
    preview_whole_files(mk, monkeypatch)
    assert 'config/steppers.cfg' in ' '.join(console(mk))
    assert 'config/steppers.chopper-backup.cfg' in ' '.join(console(mk))
    assert mk.files == files and not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts


def test_conflicting_backups_have_no_whole_file_confirmation(monkeypatch):
    mk = split_config(**{'chopper-autotune/backups/config/steppers.cfg.bak': STEPPERS})
    with pytest.raises(SystemExit, match='Conflicting copies') as refusal:
        backup(mk, monkeypatch)
    assert 'WHOLE_FILES' not in str(refusal.value)
    assert not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts


def test_a_new_included_copy_requires_another_preview_even_with_the_same_contents(monkeypatch):
    mk = split_config()
    old = 'config/steppers.chopper-backup.cfg'
    mk.files['chopper-autotune/backups/config/steppers.cfg.bak'] = mk.files.pop(old)
    confirmation = preview_whole_files(mk, monkeypatch)
    mk.files[old] = OLD_COPY
    with pytest.raises(SystemExit, match='preview'):
        restore(mk, monkeypatch, 'BACKUP', confirmation)
    assert not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('whole_files', [False, True])
def test_restore_refuses_if_printing_starts_while_reading_config(monkeypatch, whole_files):
    mk = saved_registers()
    params = []
    if whole_files:
        del mk.files[LAST_SAVE]
        params.append(preview_whole_files(mk, monkeypatch))
    mk.uploads.clear()
    download = mk.download_config

    def start_print(name, **kwargs):
        if name == 'printer.cfg':
            mk.printing = True
        return download(name, **kwargs)

    mk.download_config = start_print
    with pytest.raises(SystemExit, match='busy printing'):
        restore(mk, monkeypatch, 'BACKUP', *params)
    assert not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('changed', ['printer.cfg', 'chopper-autotune/backups/printer.cfg.bak'])
def test_confirmation_expires_when_a_file_or_its_copy_changes(monkeypatch, changed):
    mk = saved_registers()
    del mk.files[LAST_SAVE]
    confirmation = preview_whole_files(mk, monkeypatch)
    mk.files[changed] += AUTOSAVE
    files = dict(mk.files)
    mk.uploads.clear()
    with pytest.raises(SystemExit, match='preview'):
        restore(mk, monkeypatch, 'BACKUP', confirmation)
    assert mk.files == files and not mk.uploads and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('mode', ['BACKUP', 'DEFAULTS'])
def test_confirmation_cannot_override_a_record_or_reset_defaults(monkeypatch, mode):
    mk = saved_registers()
    record = mk.files.pop(LAST_SAVE)
    confirmation = preview_whole_files(mk, monkeypatch)
    mk.files[LAST_SAVE] = record
    mk.uploads.clear()
    with pytest.raises(SystemExit, match='WHOLE_FILES'):
        restore(mk, monkeypatch, mode, confirmation)
    assert not mk.uploads and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('printer, extra', [
    ('printer.chopper-backup.cfg', 'extra.chopper-backup.cfg'),
    ('printer.chopper-backup.cfg', 'chopper-autotune/backups/extra.cfg.bak'),
    ('chopper-autotune/backups/printer.cfg.bak', 'extra.chopper-backup.cfg')])
def test_whole_files_go_back_from_the_copies_in_either_place(monkeypatch, printer, extra):
    # an older version keeps its copies beside the files
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE + AUTOSAVE, 'extra.cfg': EXTRA_CFG,
                        printer: BEFORE_SAVE, extra: '# pristine\n'})
    confirm_whole_files(mk, monkeypatch)
    assert mk.files['printer.cfg'] == BEFORE_SAVE and mk.files['extra.cfg'] == '# pristine\n'
    assert sorted(console(mk)[-2].split(': ', 1)[1].split(', ')) \
        == sorted(WHOLE_FILES.split(': ', 1)[1].split(', '))
    assert console(mk)[-1] == LOST
    assert mk.scripts[-1] == 'RESTART'


@pytest.mark.parametrize('saved_b', [True, False])
def test_whole_files_that_set_the_drivers_of_a_rail_apart_name_them(monkeypatch, saved_b):
    # an older version saved W into both files of motor A, copying each beside it, then
    # motor B: the copy of printer.cfg holds A's save, the copy of awd.cfg the file before it
    after_a = rail_on(RAIL_PRINTER, W, 'stepper_x')
    files = {'printer.cfg': after_a, 'awd.cfg': rail_on(RAIL_AWD, W, 'stepper_x1'),
             'printer.chopper-backup.cfg': RAIL_PRINTER, 'awd.chopper-backup.cfg': RAIL_AWD}
    if saved_b:
        files.update({'printer.cfg': updated_options(after_a, 'tmc2209 stepper_y',
                                                     register_options(O.fields())),
                      'printer.chopper-backup.cfg': after_a})
    mk = started(files)
    confirm_whole_files(mk, monkeypatch)
    apart = ('After the files go back, the drivers of motor A get different registers: '
             'stepper_x %s, stepper_x1 %s. CHOPPER_DEMO refuses such a motor. To give its '
             'drivers one set, copy the driver_* lines of one section into the others and '
             'restart Klipper'
             % (W.label(), tmc.DRIVERS['2209'].default.label()))
    moved, whole, *rest = console(mk)
    assert moved.startswith('This command moves the backup copies')
    assert whole.startswith('Replacing whole files: ')
    assert rest == [LOST] + ([apart] if saved_b else [])
    assert read(mk.files['printer.cfg']) == read(after_a if saved_b else RAIL_PRINTER)
    assert read(mk.files['awd.cfg']) == read(RAIL_AWD)


@pytest.mark.parametrize('rolled_back', [False, True])
def test_a_conflicting_old_copy_stays_in_place_with_the_record(monkeypatch, rolled_back):
    # it left a copy beside the file and the record of the save before it alone. After a
    # rollback of that save, its copy can match the copy of that save byte for byte
    mk = saved_registers()
    if rolled_back:
        backup(mk, monkeypatch)
    copied = mk.files['printer.cfg']
    mk.files['printer.chopper-backup.cfg'] = copied
    mk.files['printer.cfg'] = updated_options(copied, 'tmc2209 stepper_x', register_options(B.fields()))
    assert_restore_refused(mk, monkeypatch, 'does not match')


def saved_with_copies_beside_the_files() -> FakeMoonraker:
    """saved_registers() as an older version that writes the record leaves it: the copies
    beside their files, and the digest in the record taken over them there."""
    import hashlib
    mk = saved_registers()
    for copy in [name for name in mk.files if name.startswith('chopper-autotune/backups/')]:
        name = copy[len('chopper-autotune/backups/'):-len('.cfg.bak')] + '.chopper-backup.cfg'
        mk.files[name] = mk.files.pop(copy)
    digest = hashlib.sha256()
    for name in sorted(name for name in mk.files if name.endswith('.chopper-backup.cfg')):
        digest.update(('%s\0%s\0' % (name, mk.files[name])).encode())
    mk.files[LAST_SAVE] = json.dumps(dict(json.loads(mk.files[LAST_SAVE]), copies=digest.hexdigest()))
    return mk


@pytest.mark.parametrize('moved_by_a_save', [False, True])
def test_a_record_with_the_copies_beside_the_files_still_rolls_back_by_its_lines(
        save, monkeypatch, moved_by_a_save):
    # the copies move, the record stays the record of the last save: what SAVE_CONFIG
    # wrote after it stays too
    mk = saved_with_copies_beside_the_files()
    mk.files['printer.cfg'] += AUTOSAVE
    if moved_by_a_save:
        save('MOTOR=ABE', mk=mk)
    mk.scripts = []
    backup(mk, monkeypatch)
    assert mk.files['printer.cfg'] == BEFORE_SAVE + AUTOSAVE
    assert 'Rolling back the last save, made %s:' % when(mk) in console(mk)
    assert not any(name.endswith('.chopper-backup.cfg') for name in mk.files)
    mk.scripts = []
    backup(mk, monkeypatch)
    assert console(mk) == ['Nothing to put back from the last save, made %s: the lines it wrote '
                           'already have the values they had before it. Klipper keeps running' % when(mk)]


def assert_restore_refused(mk, monkeypatch, reason):
    from chopper_autotune import review
    files = dict(mk.files)
    mk.scripts.clear()
    mk.uploads.clear()
    review.path().parent.mkdir(parents=True, exist_ok=True)
    review.path().write_text('pending')
    with pytest.raises(SystemExit, match=reason) as refusal:
        backup(mk, monkeypatch)
    assert LAST_SAVE in str(refusal.value) and 'WHOLE_FILES' not in str(refusal.value)
    assert mk.files == files and not mk.uploads and not mk.deletes and 'RESTART' not in mk.scripts
    assert review.path().read_text() == 'pending'


@pytest.mark.parametrize('change', ['current', 'extruder'])
def test_interrupted_save_cannot_roll_back_a_later_calibration(monkeypatch, change):
    from chopper_autotune.analyze import run_save_currents
    from chopper_autotune.moonraker import MoonrakerError
    mk = saved_registers()
    mk.files['printer.cfg'] += AUTOSAVE
    printer = mk.files['printer.cfg']
    upload = mk.upload_config

    def fail_at_the_record(name, content):
        if name == LAST_SAVE:
            raise MoonrakerError('cannot upload %s' % name)
        upload(name, content)
    mk.upload_config = fail_at_the_record
    with pytest.raises(MoonrakerError, match=LAST_SAVE):
        if change == 'current':
            run_save_currents(mk, [('2209', 'stepper_x', 0.8)])
        else:
            run_save(mk, [], extruder_for(mk))
    mk.upload_config = upload
    assert mk.files['printer.cfg'] == printer
    assert_restore_refused(mk, monkeypatch, 'does not match')


@pytest.mark.parametrize('invalid', ['', '{', 'null', '{}', 'missing copy', 'bad option'])
def test_damaged_record_or_missing_copy_blocks_restore(monkeypatch, invalid):
    mk = saved_registers()
    if invalid == 'missing copy':
        del mk.files['chopper-autotune/backups/printer.cfg.bak']
    elif invalid == 'bad option':
        record = json.loads(mk.files[LAST_SAVE])
        record['sections']['tmc2209 stepper_x']['driver_TBL']['before'] = ['uart_pin: PA2\n']
        mk.files[LAST_SAVE] = json.dumps(record)
    else:
        mk.files[LAST_SAVE] = invalid
    assert_restore_refused(mk, monkeypatch, 'does not match|invalid')


def test_damaged_record_blocks_migration_of_the_old_copies(monkeypatch):
    mk = saved_with_copies_beside_the_files()
    record = json.loads(mk.files[LAST_SAVE])
    del record['sections']
    mk.files[LAST_SAVE] = json.dumps(record)
    assert_restore_refused(mk, monkeypatch, 'invalid')


@pytest.mark.parametrize('failure', ['printer.cfg', 'extra.cfg', 'RESTART'])
def test_rollback_after_interrupted_upload_only_writes_changed_files(monkeypatch, failure):
    from chopper_autotune.moonraker import MoonrakerError
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    upload, gcode = mk.upload_config, mk.gcode

    def interrupt(name, *args):
        if name == failure:
            raise MoonrakerError('lost connection at ' + name)
        return upload(name, *args) if args else gcode(name)

    mk.upload_config = mk.gcode = interrupt
    with pytest.raises(MoonrakerError, match=failure):
        run_save(mk, [(X, A)], extruder_for(mk))
    mk.upload_config, mk.gcode = upload, gcode
    changed = [name for name in mk.uploads if name.endswith('.cfg')]
    mk.uploads.clear()
    mk.files['printer.cfg'] += AUTOSAVE
    backup(mk, monkeypatch)
    assert mk.uploads == changed
    assert mk.files['printer.cfg'] == BEFORE_SAVE + AUTOSAVE and mk.files['extra.cfg'] == EXTRA_CFG
    assert mk.scripts.count('RESTART') == int(bool(changed))


@pytest.mark.parametrize('record', [True, False])
def test_the_console_hears_what_goes_back_before_an_upload_fails(monkeypatch, record):
    # the files may be half written by then: the console has named them already
    from chopper_autotune.moonraker import MoonrakerError
    mk = saved_registers() if record else FakeMoonraker({
        'printer.cfg': BEFORE_SAVE + AUTOSAVE, 'chopper-autotune/backups/printer.cfg.bak': BEFORE_SAVE})

    def fail(name, content):
        raise MoonrakerError('cannot upload %s' % name)
    mk.upload_config = fail
    with pytest.raises(MoonrakerError):
        if record:
            backup(mk, monkeypatch)
        else:
            confirm_whole_files(mk, monkeypatch)
    assert console(mk) and console(mk)[-1].endswith('Klipper restarts now')


def test_a_missing_record_reads_as_none_and_other_failures_raise(monkeypatch):
    import io
    import urllib.error

    from chopper_autotune.moonraker import Moonraker, MoonrakerError

    def answer(code):
        def urlopen(req, timeout):
            raise urllib.error.HTTPError(req.full_url, code, 'status %d' % code, {}, io.BytesIO())
        monkeypatch.setattr('urllib.request.urlopen', urlopen)
    answer(404)
    assert Moonraker().download_config(LAST_SAVE, missing_ok=True) is None
    with pytest.raises(MoonrakerError):
        Moonraker().download_config('printer.cfg')
    answer(500)
    with pytest.raises(MoonrakerError):
        Moonraker().download_config(LAST_SAVE, missing_ok=True)


@pytest.mark.parametrize('name, fields, filename', [
    (LAST_SAVE, {'root': 'config', 'path': 'chopper-autotune'}, 'last-save.json'),
    ('chopper-autotune/backups/config/steppers.cfg.bak',
     {'root': 'config', 'path': 'chopper-autotune/backups/config'}, 'steppers.cfg.bak'),
    ('printer.cfg', {'root': 'config'}, 'printer.cfg')])
def test_an_upload_names_its_folder_where_moonraker_creates_it(monkeypatch, name, fields, filename):
    # Moonraker creates the folders of the path field; a folder in the file name must exist
    import contextlib
    import io

    from chopper_autotune.moonraker import Moonraker
    sent = []

    def urlopen(req, timeout):
        body = req.data.read()
        assert req.get_header('Content-length') == str(len(body))
        sent.append(body.decode())
        return contextlib.closing(io.BytesIO(b'{}'))
    monkeypatch.setattr('urllib.request.urlopen', urlopen)
    Moonraker().upload_config(name, 'text')
    assert dict(re.findall(r'name="(\w+)"\r\n\r\n([^\r]*)\r\n', sent[0])) == fields
    assert re.findall(r'filename="([^"]*)"', sent[0]) == [filename]


def test_moonraker_lists_every_file_of_the_config_folder_and_deletes_one(monkeypatch):
    # the copies end in .bak: a listing of .cfg files alone would hide them from the restore
    import contextlib
    import io

    from chopper_autotune.moonraker import Moonraker
    mk = Moonraker('http://x')
    monkeypatch.setattr(mk, '_request', lambda method, path, params=None: [
        {'path': 'printer.cfg'}, {'path': 'chopper-autotune/backups/printer.cfg.bak'},
        {'path': 'chopper-autotune/last-save.json'}])
    assert mk.list_config_files() == ['printer.cfg', 'chopper-autotune/backups/printer.cfg.bak',
                                      'chopper-autotune/last-save.json']
    sent = []

    def urlopen(req, timeout):
        sent.append((req.get_method(), req.full_url))
        return contextlib.closing(io.BytesIO(b'{}'))
    monkeypatch.setattr('urllib.request.urlopen', urlopen)
    mk.delete_config('config/my steppers.chopper-backup.cfg')
    assert sent == [('DELETE', 'http://x/server/files/config/config/my%20steppers.chopper-backup.cfg')]


# a config folder: dated SAVE_CONFIG copies, nested and hidden folders, the tool's own files
TREE = ['printer.cfg', 'printer-20250922_211125.cfg', 'mainsail.cfg', 'moonraker.conf',
        'config/a.cfg', 'config/a.chopper-backup.cfg', 'config/b.cfg', 'config/.c.cfg',
        'config/sub/d.cfg', 'config/sub/deeper/e.cfg', '.old/f.cfg', 'config/.old/g.cfg',
        'chopper-autotune/last-save.json', 'chopper-autotune/backups/printer.cfg.bak',
        'chopper-autotune/backups/config/a.cfg.bak']


@pytest.mark.parametrize('pattern', [
    'mainsail.cfg', 'config/a.cfg', '*.cfg', 'config/*.cfg', 'config/*', '*/*.cfg', '*/*/*.cfg',
    '**/*.cfg', 'config/**/*.cfg', 'config/**', '**', '**/*', 'config/?.cfg', 'config/[ab].cfg',
    'config/.*', '.*/*.cfg', 'config/.old/*.cfg', 'config/**/.*', '**.cfg', 'chopper-autotune/**/*.cfg'])
def test_an_include_pattern_takes_what_glob_takes(tmp_path, pattern):
    # Klipper and Kalico resolve [include] with glob.glob: Kalico recursive, Klipper not,
    # where ** is a plain *
    import glob

    from chopper_autotune.analyze import glob_takes
    for name in TREE:
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_text('')

    def taken(recursive):
        return {os.path.relpath(path, tmp_path)
                for path in glob.glob(os.path.join(str(tmp_path), pattern), recursive=recursive)
                if os.path.isfile(path)}
    ours = {name for name in TREE if glob_takes(pattern, name)}
    assert ours == taken(True)
    assert taken(False) <= ours


def test_an_include_counts_as_klipper_reads_it():
    # Klipper cuts each line at '#' first; an [include] must open the line
    from chopper_autotune.analyze import active_config_files
    files = {'printer.cfg': '[include config/*.cfg]  # [tmc2209 stepper_x] and [tmc2209 stepper_y]\n'
                            '# [include old.cfg]\n'
                            '[gcode_macro HOME]\ngcode:\n  [include indented.cfg]\n',
             'config/a.cfg': '[tmc2209 stepper_x]\n', 'old.cfg': '', 'indented.cfg': ''}
    assert list(active_config_files(FakeMoonraker(files))) == ['printer.cfg', 'config/a.cfg']


def holding(**sections) -> dict:
    """Klipper's settings of a config whose TMC2209 sections (stepper_x=A...) hold these
    registers."""
    return {'tmc2209 ' + name: {'driver_' + field: value for field, value in combo.fields().items()}
            for name, combo in sections.items()}


def test_a_motor_whose_winner_the_config_already_has_is_not_rewritten(runs, save):
    # the run ended on the config's registers without marking them kept: rewriting them
    # would replace the copy of the config and restart Klipper for nothing
    from chopper_autotune import extruder
    runs('01_x', 'x', A)
    runs('02_y', 'y', B, age=60)
    extruder_run(E)
    when = datetime.fromtimestamp(os.path.getmtime(extruder.STATE)).strftime('%Y-%m-%d %H:%M')
    config = config_on(CFG_ABE, stepper_x=A, extruder=E)
    mk = save('MOTOR=ABE', mk=started({'printer.cfg': config}))
    assert rewritten(mk, config) == {'stepper_y'} and mk.scripts[-1] == 'RESTART'
    assert console(mk) == [
        'motor A: the config already has %s, the result of run 01_x, so there is nothing to write'
        % A.label(),
        'motor B: saving %s from run 02_y' % B.label(),
        'motor E: the config already has %s, the result of the CHOPPER_EXTRUDER run of %s, so there '
        'is nothing to write' % (E.label(), when)]
    for params in (['MOTOR=AE'], ['MOTOR=AE', 'DRY_RUN=1']):
        mk = save(*params, mk=started({'printer.cfg': config}))
        assert mk.uploads == [] and 'RESTART' not in mk.scripts
        assert console(mk)[:2] == [line for line in console(save('MOTOR=ABE', mk=started(
            {'printer.cfg': config}))) if not line.startswith('motor B')]
    # a register without its line runs at the driver's stock value: so do the winner's
    runs('03_y', 'y', tmc.Chopper(2, 3, 5, 0))
    mk = save('MOTOR=B', mk=FakeMoonraker({'printer.cfg': CFG_ABE}, settings={'tmc2209 stepper_y': {}}))
    assert mk.uploads == [] and console(mk)[0].startswith('motor B: the config already has ')


@pytest.mark.parametrize('combo, edges, both, these', [
    (tmc.Chopper(0, 8, 7, 5), 'TBL 0, an edge', 'both TBL 0 and effective hysteresis 16', 'this edge'),
    (tmc.Chopper(2, 4, 7, 11), 'effective hysteresis 16, an edge',
     'both TBL 0 and effective hysteresis 16', 'this edge'),
    (tmc.Chopper(0, 4, 7, 11), 'TBL 0 and effective hysteresis 16, edges', 'both edges',
     'these edges')])
def test_a_save_on_an_edge_the_search_leaves_out_warns_and_still_saves(runs, save, combo, edges,
                                                                       both, these):
    # a run from before these defaults could record such a winner; the person asked for the save
    from chopper_autotune import extruder
    runs('01_x', 'x', combo)
    extruder_run(combo)
    when = datetime.fromtimestamp(os.path.getmtime(extruder.STATE)).strftime('%Y-%m-%d %H:%M')
    warning = ('. These registers have %s the search leaves out by default. On two printers, '
               'registers with %s were noisy at 5 and 10 mm/s. We do not know which of the two '
               'makes the noise. To search without %s: ' % (edges, both, these))
    lines = ['motor A: saving %s from run 01_x%sCHOPPER_TUNE MOTOR=A' % (combo.label(), warning),
             'motor E: saving %s from the CHOPPER_EXTRUDER run of %s%sCHOPPER_EXTRUDER'
             % (combo.label(), when, warning)]
    mk = save('MOTOR=AE')
    assert console(mk) == lines and changed(mk) == {'stepper_x', 'extruder'}
    assert console(save('MOTOR=AE', 'DRY_RUN=1'))[:2] == [line.replace(': saving ', ': would save ')
                                                          for line in lines]
    # the command named searches without the edge
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    for line in lines:
        words = line.split(': ')[-1].split()
        args = parser.parse_args(_gcode_args([words[0][len('CHOPPER_'):].lower()] + words[1:],
                                             boolean_flags(parser)))
        assert getattr(args, 'axis', 'x') == 'x' and tmc.Space.of(args).outside(combo)


def test_analyze_save_names_what_it_saves_and_warns_of_an_edge(runs, monkeypatch):
    # as CHOPPER_SAVE does before the restart: from the console the log is not seen
    from chopper_autotune import analyze
    from chopper_autotune.cli import build_parser
    for root, line, stepper in (
            (runs('01_x', 'x', A), 'motor A: saving %s from run 01_x%s' % (A.label(), TBL0_A), 'stepper_x'),
            (runs('02_y', 'y', A), 'motor B: saving %s from run 02_y%s'
             % (A.label(), TBL0_A.replace('MOTOR=A', 'MOTOR=B')), 'stepper_y'),
            (runs('03_x', 'x', B), 'motor A: saving %s from run 03_x' % B.label(), 'stepper_x')):
        mk = FakeMoonraker({'printer.cfg': CFG_ABE})
        monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
        analyze.run_analyze(build_parser().parse_args(['analyze', str(root), '--save', '--no-html']))
        assert console(mk) == [line] and changed(mk) == {stepper}
        assert mk.scripts[-1] == 'RESTART'


def test_registers_inside_the_default_search_get_no_warning(runs, save):
    # TBL 1 and effective hysteresis 15 are the edges the search keeps: (7+1)+(10-3) = 15
    combo = tmc.Chopper(1, 4, 7, 10)
    assert tmc.effective_hysteresis(combo) == tmc.SEARCH_SPACE.max_hysteresis == 15
    runs('01_x', 'x', combo)
    assert console(save('MOTOR=A')) == ['motor A: saving %s from run 01_x' % combo.label()]


CFG_5160 = """[tmc5160 stepper_x]
cs_pin: PA1
driver_TOFF: 3
"""


@pytest.mark.parametrize('field', ['tbl', 'toff', 'hstrt', 'hend', 'tpfd'])
def test_a_winner_one_register_away_from_the_config_is_saved(runs, save, field):
    # every register of the winner counts: with the config's TPFD 4 under a winner with
    # TPFD 8, the motor keeps the noise the run measured away
    winner = tmc.Chopper(1, 6, 4, 2, 8)
    runs('01_x', 'x', winner, driver='5160')
    same = {'tmc5160 stepper_x': {'driver_' + name: value for name, value in winner.fields().items()}}
    other = {'tmc5160 stepper_x': dict(same['tmc5160 stepper_x'],
                                       **{'driver_' + field: winner.fields()[field] + 1})}
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_5160}, settings=other))
    assert console(mk) == ['motor A: saving %s from run 01_x' % winner.label()]
    assert mk.scripts[-1] == 'RESTART'
    mk = save('MOTOR=A', mk=started({'printer.cfg': updated_options(
        CFG_5160, 'tmc5160 stepper_x', register_options(winner.fields()))}))
    assert console(mk)[0].startswith('motor A: the config already has ') and mk.uploads == []


def test_registers_a_rollback_put_back_are_not_written_again(runs, save, monkeypatch):
    # BACKUP=1 undid a reset to Klipper defaults: the config has the runs' registers again,
    # so a save has nothing to write and no rollback to undo
    from chopper_autotune import extruder
    runs('01_x', 'x', B, age=60)
    extruder_run(E, age=60)
    when = datetime.fromtimestamp(os.path.getmtime(extruder.STATE)).strftime('%Y-%m-%d %H:%M')
    mk = save('MOTOR=AE')
    restore(mk, monkeypatch, 'DEFAULTS')
    backup(mk, monkeypatch)
    sections = read(mk.files['printer.cfg'])
    for section, combo in (('tmc2209 stepper_x', B), ('tmc2209 extruder', E)):
        assert {name: int(sections[section]['driver_' + name]) for name in combo.fields()} \
            == combo.fields()
    mk = save('MOTOR=AE', mk=FakeMoonraker(dict(mk.files), settings=holding(stepper_x=B, extruder=E)))
    assert console(mk) == [
        'motor A: the config already has %s, the result of run 01_x, so there is nothing to write'
        % B.label(),
        'motor E: the config already has %s, the result of the CHOPPER_EXTRUDER run of %s, so there '
        'is nothing to write' % (E.label(), when),
        'Nothing to save, Klipper keeps running']
    assert mk.uploads == [] and 'RESTART' not in mk.scripts


def test_a_rails_registers_a_rollback_put_back_are_not_written_again(runs, save, monkeypatch):
    # as on one motor: the run's registers are back on every driver of the rail, so a save
    # has no rollback to undo
    runs('01_x', 'x', B, age=60, **RAIL_RUN)
    mk = save('MOTOR=A', mk=FakeMoonraker({'printer.cfg': CFG_RAIL_ABE}, settings=RAIL_ON_X))
    restore(mk, monkeypatch, 'DEFAULTS')
    backup(mk, monkeypatch)
    sections = read(mk.files['printer.cfg'])
    for stepper in RAIL_RUN['steppers']:
        assert {name: int(sections['tmc2209 ' + stepper]['driver_' + name])
                for name in B.fields()} == B.fields()
    settings = dict(RAIL_ON_X, **holding(stepper_x=B, stepper_x1=B))
    mk = save('MOTOR=A', mk=FakeMoonraker(dict(mk.files), settings=settings))
    assert console(mk) == [
        'motor A: the config already has %s, the result of run 01_x, in [tmc2209 stepper_x] and '
        '[tmc2209 stepper_x1], so there is nothing to write' % B.label(),
        'Nothing to save, Klipper keeps running']
    assert mk.uploads == [] and 'RESTART' not in mk.scripts


CFG_RAILS = """[tmc2209 stepper_x]
uart_pin: PA1
driver_TOFF: 5

[tmc2209 stepper_x1]
uart_pin: PA4
driver_TOFF: 5

[tmc2209 stepper_y]
uart_pin: PA2
driver_TOFF: 5

[tmc2209 extruder]
uart_pin: PA3
driver_TOFF: 5
"""


def reset(mk) -> 'set[str]':
    """The sections of CFG_RAILS that got Klipper's default registers."""
    text = mk.files['printer.cfg']
    return {name for name in ('stepper_x', 'stepper_x1', 'stepper_y', 'extruder')
            if 'driver_TOFF: 3' in text.split('[tmc2209 %s]' % name)[1].split('[')[0]}


@pytest.mark.parametrize('motor, sections', [
    ('B', {'stepper_y'}), ('A', {'stepper_x', 'stepper_x1'}), ('E', {'extruder'}),
    ('ea', {'stepper_x', 'stepper_x1', 'extruder'}),
    (None, {'stepper_x', 'stepper_x1', 'stepper_y', 'extruder'})])
def test_defaults_reset_only_the_motors_given_every_driver_of_an_axis(monkeypatch, motor, sections):
    # "leave motor B on Klipper's defaults": one command, the other motors keep their tuning
    mk = FakeMoonraker({'printer.cfg': CFG_RAILS})
    restore(mk, monkeypatch, 'DEFAULTS', *(['MOTOR=' + motor] if motor else []))
    assert reset(mk) == sections and mk.scripts[-1] == 'RESTART'
    assert mk.files['printer.cfg'].count('driver_TOFF: 5') == 4 - len(sections)


def test_defaults_of_a_motor_on_its_stock_registers_change_nothing(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': CFG_RAILS.replace('PA2\ndriver_TOFF: 5\n', 'PA2\n')})
    with pytest.raises(SystemExit, match="^no tuned TMC sections found for motor B: it already runs "
                                         "Klipper's default registers$"):
        restore(mk, monkeypatch, 'DEFAULTS', 'MOTOR=B')
    with pytest.raises(SystemExit, match='^no tuned TMC sections found for motors A, B and E: they'):
        restore(FakeMoonraker({'printer.cfg': '[tmc2209 stepper_x]\nrun_current: 1.0\n'}),
                monkeypatch, 'DEFAULTS')
    assert mk.uploads == [] and mk.scripts == []


def test_a_backup_puts_back_the_whole_save_and_takes_no_motor(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': CFG_RAILS})
    run_save(mk, [(X, A)])
    files = dict(mk.files)
    with pytest.raises(SystemExit) as refused:
        restore(mk, monkeypatch, 'BACKUP', 'MOTOR=B')
    assert refused.value.code == ('leave MOTOR out: BACKUP=1 puts back the whole last save, every '
                                  'motor in it. To set only motor B to Klipper\'s default '
                                  'registers: CHOPPER_RESTORE DEFAULTS=1 MOTOR=B')
    assert mk.files == files
    # the command it names resets motor B
    mode, motor = refused.value.code.split(': ')[-1].split()[1:]
    restore(mk, monkeypatch, mode[:-len('=1')], motor)
    assert reset(mk) == {'stepper_y'}


def test_a_restore_of_one_motor_keeps_the_runs_of_the_others_to_save(runs, save, monkeypatch):
    # a run of motor A was measured on the registers motor A still has
    from chopper_autotune import analyze
    runs('01_x', 'x', A, age=60)
    runs('02_y', 'y', B, age=60)
    extruder_run(E, age=60)
    for name in analyze.STALE_ON_RESTORE:
        state = analyze.RESULTS_HOME / name
        state.parent.mkdir(parents=True, exist_ok=True)
        state.write_text('{}')
    # the plan's XY marks and Results were not measured on the extruder
    restore(FakeMoonraker({'printer.cfg': CFG_ABE}), monkeypatch, 'DEFAULTS', 'MOTOR=E')
    assert all((analyze.RESULTS_HOME / name).exists() for name in analyze.STALE_ON_RESTORE)
    restore(FakeMoonraker({'printer.cfg': CFG_ABE}), monkeypatch, 'DEFAULTS', 'MOTOR=B')
    assert not any((analyze.RESULTS_HOME / name).exists() for name in analyze.STALE_ON_RESTORE)
    mk = save('MOTOR=ABE')
    assert changed(mk) == {'stepper_x'}
    assert console(mk)[1:] == [
        'motor B: not saving run 02_y: it is older than the last CHOPPER_RESTORE that rolled this '
        'motor back. Saving it would undo that rollback. To save it anyway: CHOPPER_ANALYZE '
        'DATASET=%s SAVE=1' % (analyze.dataset_dirs()[1]),
        'motor E: not saving the last CHOPPER_EXTRUDER run: it is older than the last '
        'CHOPPER_RESTORE that rolled this motor back. Saving it would undo that rollback']


# printer.cfg with only the extruder tuned, and with only motor B on Klipper's defaults
CFG_E = re.sub(r'(PA[12]\n)driver_TOFF: 3\n', r'\1', CFG_ABE)
CFG_AE = re.sub(r'(PA2\n)driver_TOFF: 3\n', r'\1', CFG_ABE)
# the extruder in a file of its own, and the copy an older version of the tool made of it
SPLIT_ABE = {'printer.cfg': '[include extra.cfg]\n\n' + CFG_ABE[:CFG_ABE.index('[tmc2209 extruder]')],
             'extra.cfg': CFG_ABE[CFG_ABE.index('[tmc2209 extruder]'):]}
OLD_COPY_E = dict(SPLIT_ABE, **{'chopper-autotune/backups/extra.cfg.bak': SPLIT_ABE['extra.cfg']})


@pytest.mark.parametrize('files, steps, rolled', [
    # the last save wrote motor B alone
    ({'printer.cfg': CFG_ABE}, [('save', 'MOTOR=B'), ('BACKUP',)], 'B'),
    # motor B runs Klipper's defaults already: the reset changes motor A alone
    ({'printer.cfg': CFG_AE}, [('DEFAULTS', 'MOTOR=AB')], 'A'),
    # the panel's Klipper defaults where only the extruder is tuned
    ({'printer.cfg': CFG_E}, [('DEFAULTS',)], 'E'),
    # the undo of a reset of motor E
    ({'printer.cfg': CFG_ABE}, [('DEFAULTS', 'MOTOR=E'), ('BACKUP',)], 'E'),
    # whole files go back: the copy holds the extruder alone
    (OLD_COPY_E, [('whole files',)], 'E')])
def test_a_rollback_holds_back_the_runs_of_the_motors_it_rolled_back_alone(runs, save, monkeypatch,
                                                                         files, steps, rolled):
    # "older than the last CHOPPER_RESTORE that rolled this motor back" has to be true
    from chopper_autotune import analyze
    runs('01_x', 'x', A, age=60)
    runs('02_y', 'y', B, age=60)
    extruder_run(E, age=60)
    for name in analyze.STALE_ON_RESTORE:
        state = analyze.RESULTS_HOME / name
        state.parent.mkdir(parents=True, exist_ok=True)
        state.write_text('{}')
    mk = FakeMoonraker(files)
    for step in steps:
        if step[0] == 'save':
            save(*step[1:], mk=mk)
        elif step[0] == 'whole files':
            confirm_whole_files(mk, monkeypatch)
        else:
            restore(mk, monkeypatch, *step)
    mk.scripts = []
    save('MOTOR=ABE', mk=mk)
    assert [line[len('motor ')] for line in console(mk) if 'rolled this motor back' in line] \
        == list(rolled)
    assert [line[len('motor ')] for line in console(mk) if ': saving ' in line] \
        == [motor for motor in 'ABE' if motor not in rolled]
    # the plan's marks and Results were measured on motors A and B
    assert all((analyze.RESULTS_HOME / name).exists() for name in analyze.STALE_ON_RESTORE) \
        == (rolled == 'E')


def test_a_restore_recorded_by_an_older_version_holds_for_every_motor():
    from chopper_autotune import analyze
    from chopper_autotune.dataset import save_json
    save_json(analyze.RESULTS_HOME / analyze.RESTORED, {'time': 100.0})
    assert [analyze.last_restore(motor) for motor in 'ABE'] == [100.0] * 3
    analyze._record_restore(['tmc2209 stepper_y'])
    assert analyze.last_restore('A') == analyze.last_restore('E') == 100.0
    assert analyze.last_restore('B') > 100.0


@pytest.mark.parametrize('bad', ['', '[]', '{}', None])
def test_unreadable_newest_run_never_selects_an_older_winner(runs, save, bad):
    from chopper_autotune.demo import known_speed
    runs('previous', 'x', A, age=60)
    manifest = runs('latest', 'x', B) / 'manifest.json'
    if bad is None:
        manifest.unlink()
    else:
        manifest.write_text(bad)
    mk = FakeMoonraker({'printer.cfg': CFG_ABE})
    with pytest.raises(SystemExit, match='latest/manifest.json'):
        known_speed('x')
    with pytest.raises(SystemExit, match='latest/manifest.json'):
        save('MOTOR=A', mk=mk)
    assert not mk.uploads and not mk.scripts


def test_a_new_run_remains_usable_after_an_older_manifest_was_damaged(runs, save):
    from chopper_autotune.demo import known_speed
    (runs('previous', 'x', A, age=60) / 'manifest.json').write_text('')
    runs('latest', 'x', B, speeds=[60])
    assert known_speed('x') == 60
    assert changed(save('MOTOR=A')) == {'stepper_x'}


@pytest.mark.parametrize('motor,remaining', [('A', {'extruder'}), ('E', {'x', 'y'}), ('ABE', set())])
def test_restore_keeps_demo_results_on_unaffected_equipment(motor, remaining, monkeypatch):
    from chopper_autotune import analyze
    from chopper_autotune.dataset import load_json, save_json
    path = analyze.RESULTS_HOME / 'state.json'
    entries = {name: {'regs': '2/4/5/0', 'quieter': 1.2} for name in ('x', 'y', 'extruder')}
    save_json(path, entries)
    restore(FakeMoonraker({'printer.cfg': CFG_ABE}), monkeypatch, 'DEFAULTS', 'MOTOR=' + motor)
    assert load_json(path) == {name: entries[name] for name in remaining}


def test_a_damaged_rollback_time_cannot_reapply_a_rolled_back_result(runs, save):
    from chopper_autotune import analyze
    runs('previous', 'x', A)
    analyze.RESULTS_HOME.mkdir(exist_ok=True)
    (analyze.RESULTS_HOME / analyze.RESTORED).write_text('{')
    with pytest.raises(SystemExit, match='restored.json'):
        save('MOTOR=A')


@pytest.mark.parametrize('new', ['4', '8', '3'])
def test_backup_confirmation_expires_when_manual_edit_changes(monkeypatch, new):
    mk = saved_with_copies_beside_the_files()
    mk.uploads.clear()
    mk.files['printer.cfg'] = mk.files['printer.cfg'].replace('driver_TOFF: 8', 'driver_TOFF: 5')
    with pytest.raises(SystemExit, match='REVIEW=') as pending:
        backup(mk, monkeypatch)
    text = mk.files['printer.cfg'].replace('driver_TOFF: 5', 'driver_TOFF: ' + new)
    mk.files['printer.cfg'] = text
    with pytest.raises(SystemExit, match='out of date'):
        restore(mk, monkeypatch, 'BACKUP', str(pending.value).split()[-1])
    assert mk.files['printer.cfg'] == text and not mk.uploads and 'RESTART' not in mk.scripts
    assert not mk.deletes and 'printer.chopper-backup.cfg' in mk.files


@pytest.mark.parametrize('whole', [False, True])
def test_backup_rechecks_each_config_after_the_announcement(monkeypatch, whole):
    mk = saved_registers()
    params = []
    if whole:
        del mk.files[LAST_SAVE]
        params.append(preview_whole_files(mk, monkeypatch))
    mk.uploads.clear()
    edited = mk.files['printer.cfg'] + '# new setting\n'
    send = mk.gcode

    def change_file(script):
        if 'Rolling back' in script or 'Replacing whole files' in script:
            mk.files['printer.cfg'] = edited
        send(script)

    mk.gcode = change_file
    with pytest.raises(SystemExit, match='printer.cfg changed'):
        restore(mk, monkeypatch, 'BACKUP', *params)
    assert mk.files['printer.cfg'] == edited and not mk.uploads and 'RESTART' not in mk.scripts


def test_partial_backup_lists_the_files_already_changed(monkeypatch):
    mk = FakeMoonraker({'printer.cfg': BEFORE_SAVE, 'extra.cfg': EXTRA_CFG})
    run_save(mk, [(X, A)], extruder_for(mk))
    mk.scripts.clear()
    mk.uploads.clear()
    send = mk.upload_config

    def change_second_file(name, text):
        send(name, text)
        mk.files['extra.cfg'] += '# new setting\n'

    mk.upload_config = change_second_file
    with pytest.raises(SystemExit, match='extra.cfg changed.*printer.cfg'):
        backup(mk, monkeypatch)
    assert mk.uploads == ['printer.cfg'] and 'RESTART' not in mk.scripts
    assert mk.files['extra.cfg'].endswith('# new setting\n')


def test_moonraker_names_a_config_file_it_cannot_decode(monkeypatch):
    import io
    from chopper_autotune.moonraker import Moonraker, MoonrakerError
    raw = '# ток мотора'.encode('cp1251')
    monkeypatch.setattr('urllib.request.urlopen', lambda req, timeout: io.BytesIO(raw))
    with pytest.raises(MoonrakerError, match='drivers.cfg.*UTF-8'):
        Moonraker().download_config('config/drivers.cfg', missing_ok=True)


@pytest.mark.parametrize('preview', [True, False])
def test_save_refuses_a_split_section_before_uploading(runs, save, preview):
    runs('x', 'x', A)
    files = {'printer.cfg': '[include extra.cfg]\n' + CFG_ABE,
             'extra.cfg': '[tmc2209 stepper_x]\nrun_current: 1.0\n'}
    mk = FakeMoonraker(files)
    with pytest.raises(SystemExit, match='several files: printer.cfg, extra.cfg'):
        save('MOTOR=A', 'DRY_RUN=%d' % preview, mk=mk)
    assert mk.files == files and not mk.uploads and 'RESTART' not in mk.scripts


@pytest.mark.parametrize('preview', [True, False])
def test_save_does_not_join_a_section_across_an_include(runs, save, preview):
    runs('x', 'x', A)
    files = {'printer.cfg': CFG_ABE + '\n[include extra.cfg]\ndriver_TOFF: 5\n',
             'extra.cfg': '[respond]\n'}
    mk = FakeMoonraker(files)
    with pytest.raises(SystemExit, match='printer.cfg'):
        save('MOTOR=A', 'DRY_RUN=%d' % preview, mk=mk)
    assert mk.files == files and not mk.uploads and 'RESTART' not in mk.scripts


def test_rewrite_preserves_crlf_and_terminates_a_header_at_eof():
    text = '[stepper_x]\r\n[tmc2209 stepper_x]'
    updated = updated_options(text, 'tmc2209 stepper_x', {'driver_TOFF': '7'})
    assert updated == text + '\r\ndriver_TOFF: 7\r\n'


def test_legacy_extruder_winner_is_skipped_even_in_a_batch(runs, save, monkeypatch):
    from chopper_autotune import analyze, extruder
    from chopper_autotune.cli import build_parser
    from chopper_autotune.dataset import save_json
    runs('01_x', 'x', A)
    runs('02_y', 'y', B)
    save_json(extruder.STATE, {'driver': '2209', 'fields': E.fields()})
    mk = FakeMoonraker({'printer.cfg': CFG_ABE})
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    with pytest.raises(SystemExit, match='comparison'):
        extruder.extruder_tune(None, build_parser().parse_args(['extruder', '--save-last']))
    assert not mk.uploads
    mk = save('MOTOR=ABE')
    assert changed(mk) == {'stepper_x', 'stepper_y'}
    assert any('comparison' in line for line in console(mk))
