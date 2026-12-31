"""Klipper merges a section that several config files declare and keeps, per option,
the value it read last: another tool's [gcode_macro CHOPPER_TUNE] read after ours
replaces our macro without a word, and CHOPPER_TUNE runs that tool (#132). The start-up
self-check names such macros; the KlipperScreen panel marks their buttons and sends
nothing to them."""
import builtins
import html
import importlib.util
import json
import os
import sys
import types
from types import SimpleNamespace

import pytest

import klipper_front
from chopper_autotune import belts, current, dataset, demo, envelope, extruder, resonance_map, tmc, tune
from chopper_autotune import review as tune_review
from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser, dispatch, main
from klipper_config import CFG, named, our_macros, read_like_klipper, run_selfcheck, selfcheck, settings_of
from test_klipper_front import SOURCES, awd_cfg, require
from test_rail import dual_y, tune_through
from test_tune_review import COMPARE_TOFF, printer as review_printer
from test_verify_front import connect_printer, preview, printer as verify_printer, verify_worse_return

PANEL = os.path.join(os.path.dirname(CFG), 'klipperscreen', 'chopper.py')


def another_tool(tmp_path, name='CHOPPER_TUNE'):
    path = tmp_path / ('%s.cfg' % name.lower())
    path.write_text('[gcode_macro %s]\ndescription: another tuner\ngcode:\n    _chop_workflow\n' % name)
    return str(path)


def gschpoozi(tmp_path):
    """Its CHOPPER_ANALYZE calls a shell command of our name, which runs its own script."""
    path = tmp_path / 'chopper-tuning.cfg'
    path.write_text('[gcode_shell_command chopper_analyze]\n'
                    'command: python3 ~/gschpoozi/scripts/tools/chopper_analyze.py\n'
                    '[gcode_macro CHOPPER_ANALYZE]\n'
                    'gcode:\n    RUN_SHELL_COMMAND CMD=chopper_analyze PARAMS="{rawparams}"\n')
    return str(path)


def wrapper(tmp_path):
    """A macro of your own around ours: it still runs our tool."""
    path = tmp_path / 'my_macros.cfg'
    path.write_text('[gcode_macro CHOPPER_TUNE]\ngcode:\n    G28\n'
                    "    RUN_SHELL_COMMAND CMD=chopper_tune PARAMS='{rawparams}'\n")
    return str(path)


def test_our_file_alone_passes_the_self_check():
    assert run_selfcheck(settings_of(read_like_klipper(CFG))) == (None, None)


@pytest.mark.parametrize('name', our_macros())
def test_a_macro_replaced_by_a_file_read_later_is_named(tmp_path, name):
    display, error = run_selfcheck(settings_of(read_like_klipper(CFG, another_tool(tmp_path, name))))
    assert error.startswith('chopper-autotune: %s runs another tool.' % name)
    assert named(error) == [name]
    assert "Keep one of the two tools: see 'Macro name conflicts'" in error
    # the display keeps it when a frontend still starting up misses the console line, in
    # what a 16-character LCD row shows
    label = 'REPEAT' if name == 'CHOPPER_REPEATABILITY' else name[len('CHOPPER_'):]
    assert display == 'Clash %s' % label and len(display) <= 16


def test_every_replaced_macro_is_named_in_one_error(tmp_path):
    error = selfcheck(settings_of(read_like_klipper(
        CFG, another_tool(tmp_path, 'CHOPPER_TUNE'), another_tool(tmp_path, 'CHOPPER_ANALYZE'))))
    assert error.startswith('chopper-autotune: CHOPPER_TUNE, CHOPPER_ANALYZE run another tool.')


def test_without_a_display_status_the_console_error_still_comes(tmp_path):
    # M117 is an unknown command there, and it would abort the check before the error
    settings = settings_of(read_like_klipper(CFG, another_tool(tmp_path)))
    display, error = run_selfcheck(settings, display_status=False)
    assert display is None and named(error) == ['CHOPPER_TUNE']


def test_a_shell_command_of_our_name_running_another_script_is_named(tmp_path):
    # gschpoozi's CHOPPER_ANALYZE passes the macro check: CMD=chopper_analyze
    assert named(selfcheck(settings_of(read_like_klipper(CFG, gschpoozi(tmp_path))))) == ['CHOPPER_ANALYZE']


def test_a_wrapper_of_your_own_that_runs_our_tool_is_not_named(tmp_path):
    assert run_selfcheck(settings_of(read_like_klipper(CFG, wrapper(tmp_path)))) == (None, None)


def test_a_tool_read_before_ours_loses_quietly(tmp_path):
    # ours is read last and wins: the other tool's CHOPPER_TUNE runs ours
    fileconfig = read_like_klipper(another_tool(tmp_path), CFG)
    assert 'CMD=chopper_tune' in fileconfig.get('gcode_macro CHOPPER_TUNE', 'gcode')
    assert selfcheck(settings_of(fileconfig)) is None


def test_every_macro_calls_the_shell_command_of_its_own_name():
    # the rule the self-check and the panel recognise our macros by
    fileconfig = read_like_klipper(CFG)
    assert len(our_macros()) == 17
    for name in our_macros():
        assert 'RUN_SHELL_COMMAND CMD=%s' % name.lower() in fileconfig.get('gcode_macro ' + name, 'gcode')
        script = name[len('CHOPPER_'):].lower() + '.sh'
        command = fileconfig.get('gcode_shell_command ' + name.lower(), 'command')
        assert command == '~/chopper-autotune/' + script
        assert os.access(os.path.join(os.path.dirname(CFG), script), os.X_OK)


def test_the_self_check_runs_at_every_start():
    fileconfig = read_like_klipper(CFG)
    section = 'delayed_gcode chopper_autotune_selfcheck'
    assert float(fileconfig.get(section, 'initial_duration')) > 0     # 0 never runs
    # the check itself, not a macro it calls: the console got a nested macro's error twice
    assert '_CHOPPER_REPLACED NAMES=' in fileconfig.get(section, 'gcode')


class Widget:
    """A GTK widget the panel builds: its children, and what a tap on it calls."""

    def __init__(self, *args, **kwargs):
        self.children, self.tap = [], None
        self.visible = not kwargs.get('no_show_all', False)

    def show(self):
        self.visible = True

    def hide(self):
        self.visible = False

    def get_visible(self):
        return self.visible

    def add(self, child, *place):
        self.children.append(child)

    attach = pack_start = add

    def get_children(self):
        return self.children

    def connect(self, signal, handler, *data):
        if signal == 'clicked':
            self.tap = lambda: handler(self, *data)

    def __getattr__(self, name):
        return lambda *args, **kwargs: None         # show, hide, set_policy and the like


class Label(Widget):
    def __init__(self, *args, **kwargs):
        super().__init__()
        self.text = self.markup = None

    def set_text(self, text):
        self.text = text

    def set_markup(self, markup):
        self.markup = markup


class ScreenPanel:
    """KlipperScreen's base of a panel: what ours takes from it."""

    def __init__(self, screen, title):
        self._screen, self._printer, self._gtk = screen, screen.printer, screen.gtk
        self.content = Widget()


@pytest.fixture
def panel_module(monkeypatch):
    """klipperscreen/chopper.py without GTK or KlipperScreen: only its logic runs."""
    gi = types.ModuleType('gi')
    gi.require_version = lambda *args: None
    repository = types.ModuleType('gi.repository')
    repository.GLib = SimpleNamespace(markup_escape_text=lambda text: text,
                                      timeout_add_seconds=lambda delay, action: 1,
                                      source_remove=lambda timer: None)
    repository.Gtk = SimpleNamespace(
        Label=Label, Grid=Widget, Box=Widget, EventBox=Widget, ScrolledWindow=Widget,
        Orientation=SimpleNamespace(VERTICAL=None), Align=SimpleNamespace(CENTER=None, START=None),
        PolicyType=SimpleNamespace(NEVER=None, AUTOMATIC=None))
    repository.Pango = SimpleNamespace(WrapMode=SimpleNamespace(WORD_CHAR=None))
    gi.repository = repository
    screen_panel = types.ModuleType('ks_includes.screen_panel')
    screen_panel.ScreenPanel = ScreenPanel
    ks_includes = types.ModuleType('ks_includes')
    ks_includes.screen_panel = screen_panel
    for module in (gi, repository, ks_includes, screen_panel):
        monkeypatch.setitem(sys.modules, module.__name__, module)
    monkeypatch.setattr(builtins, '_', lambda text: text, raising=False)
    spec = importlib.util.spec_from_file_location('chopper_panel', PANEL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def panel_on(module, *paths):
    """A panel on a printer whose config Klipper read from these files."""
    fileconfig = read_like_klipper(*paths) if paths else None
    config = {section: dict(fileconfig.items(section)) for section in fileconfig.sections()} if paths else {}
    panel = module.Panel.__new__(module.Panel)
    panel.advanced_menu = Widget(no_show_all=True)
    panel.sent, panel.shown = [], []
    panel._screen = SimpleNamespace(
        printer=SimpleNamespace(get_config_section=lambda section: config.get(section, False)),
        _confirm_send_action=lambda widget, confirm, method, params: panel.sent.append(params['script']),
        _send_action=lambda widget, method, params: panel.sent.append(params['script']))
    panel.status = SimpleNamespace(set_markup=panel.shown.append)
    return panel


def test_the_panel_sends_nothing_to_a_replaced_macro(tmp_path, panel_module):
    panel = panel_on(panel_module, CFG, another_tool(tmp_path))
    panel.run(None, 'CHOPPER_TUNE MOTOR=AB', 'Tune?')
    assert panel.sent == []
    assert 'CHOPPER_TUNE here runs another tool' in panel.shown[-1]


def test_the_panel_sends_nothing_to_our_name_running_another_script(tmp_path, panel_module):
    panel = panel_on(panel_module, CFG, gschpoozi(tmp_path))
    panel.run(None, 'CHOPPER_ANALYZE', 'Analyze?')
    assert panel.sent == []


def test_the_panel_sends_a_wrapper_of_your_own(tmp_path, panel_module):
    panel = panel_on(panel_module, CFG, wrapper(tmp_path))
    panel.run(None, 'CHOPPER_TUNE MOTOR=AB', 'Tune?')
    assert panel.sent == ['CHOPPER_TUNE MOTOR=AB']


def test_the_panel_sends_stop(panel_module):
    # KlipperScreen renamed _ws.klippy to _ws.api (4afd4bef09): _send_action is in both
    panel = panel_on(panel_module, CFG)
    panel.show_status = panel.shown.append
    panel.stop(None)
    assert panel.sent == ['CHOPPER_STOP'] and 'Stopping' in panel.shown[-1]


def test_the_panel_checks_stop_too(tmp_path, panel_module):
    panel = panel_on(panel_module, CFG, another_tool(tmp_path, 'CHOPPER_STOP'))
    panel.stop(None)
    assert panel.sent == []


@pytest.mark.parametrize('paths', [(CFG,), ()])
def test_the_panel_sends_our_macros_and_leaves_an_unknown_one_to_klipper(panel_module, paths):
    # no config yet (Klipper not connected): Klipper itself answers an unknown command
    panel = panel_on(panel_module, *paths)
    panel.run(None, 'CHOPPER_TUNE MOTOR=AB', 'Tune?')
    assert panel.sent == ['CHOPPER_TUNE MOTOR=AB']


def test_the_panel_marks_a_replaced_button(tmp_path, panel_module):
    panel = panel_on(panel_module, CFG, another_tool(tmp_path), another_tool(tmp_path, 'CHOPPER_STOP'))
    panel.buttons = {'Belts': Label(), 'Tune': Label(), 'Map': Label(), 'Stop': Label()}
    panel.commands = {'Belts': 'CHOPPER_BELTS', 'Tune': 'CHOPPER_TUNE MOTOR=AB',
                      'Map': 'CHOPPER_MAP', 'Stop': 'CHOPPER_STOP'}
    panel.step_states = lambda: {'Belts': True, 'Tune': True}
    panel.mark_done_steps()
    assert {label: button.text for label, button in panel.buttons.items()} == {
        'Belts': '✓ Belts', 'Tune': '⚠ Tune', 'Map': 'Map', 'Stop': '⚠ Stop'}


def test_the_panel_does_not_show_autotunes_motor_as_tuned(tmp_path, panel_module):
    # klipper_tmc_autotune writes its own chopper over these lines at every start
    managed = tmp_path / 'printer.cfg'
    managed.write_text('[tmc2209 stepper_x]\ndriver_tbl: 0\ndriver_toff: 8\ndriver_hstrt: 7\n'
                       'driver_hend: 5\n[autotune_tmc stepper_x]\nmotor: ldo-42sth48-2004mah\n'
                       '[tmc2209 stepper_y]\ndriver_tbl: 0\ndriver_toff: 8\ndriver_hstrt: 7\n'
                       'driver_hend: 5\n')
    panel = panel_on(panel_module, str(managed))
    assert panel.autotune('stepper_x') and not panel.autotune('stepper_y')
    assert panel.tuned_registers('stepper_x') == ''
    assert panel.tuned_registers('stepper_y') == '0/8/7/5'


@pytest.mark.parametrize('untested, prefix', [(['A'], 'tested: '), (None, 'set: ')])
def test_the_results_say_tested_where_the_envelope_ran_short(tmp_path, panel_module, monkeypatch,
                                                            untested, prefix):
    # no skip and a ladder the test stopped short of: the velocity is tested, not a limit
    recommend = {'max_velocity': 176, 'max_accel': 3000, 'print_accel': 2500}
    if untested:
        recommend['untested'] = untested
    (tmp_path / 'envelope.json').write_text(json.dumps(
        {'A': {'speed': '250+', 'accel': '12k+'}, 'recommend': recommend}))
    for name in ('STATE', 'CURRENT_STATE', 'BELTS_STATE', 'MAP_STATE'):
        monkeypatch.setattr(panel_module, name, str(tmp_path / 'none.json'))
    monkeypatch.setattr(panel_module, 'ENVELOPE_STATE', str(tmp_path / 'envelope.json'))
    panel = panel_on(panel_module, CFG)
    panel.motors = []
    assert prefix + '[printer] velocity ≤176' in panel.results_text()



def test_the_results_name_each_axis_on_limited_cartesian(tmp_path, panel_module, monkeypatch):
    # the head limits alone: Kalico refused a max_x_velocity left above them
    recommend = {'max_velocity': 471, 'max_accel': 11100, 'print_accel': None,
                 'per_axis': {'max_x_velocity': 400, 'max_y_velocity': 250,
                              'max_x_accel': 10000, 'max_y_accel': 5000}}
    (tmp_path / 'envelope.json').write_text(json.dumps(
        {'A': {'speed': '400', 'accel': '13k'}, 'recommend': recommend}))
    for name in ('STATE', 'CURRENT_STATE', 'BELTS_STATE', 'MAP_STATE'):
        monkeypatch.setattr(panel_module, name, str(tmp_path / 'none.json'))
    monkeypatch.setattr(panel_module, 'ENVELOPE_STATE', str(tmp_path / 'envelope.json'))
    panel = panel_on(panel_module, CFG)
    panel.motors = []
    assert ('[printer] velocity ≤471 (X ≤400, Y ≤250) · accel ≤11100 (X ≤10000, Y ≤5000)'
            in panel.results_text())


@pytest.mark.parametrize('previous', [
    {'advice': '110→90'}, {'complete': True, 'advice': '250 ok'},
    {'complete': True, 'advice': None}, {'complete': True, 'method': 'unknown'},
])
def test_panel_requests_a_new_map_only_for_the_motor_with_an_older_result(
        tmp_path, panel_module, monkeypatch, previous):
    for name in ('STATE', 'CURRENT_STATE', 'BELTS_STATE', 'ENVELOPE_STATE'):
        monkeypatch.setattr(panel_module, name, str(tmp_path / 'none.json'))
    monkeypatch.setattr(panel_module, 'MAP_STATE', resonance_map.STATE)
    panel = panel_on(panel_module, CFG)
    panel.motors = []
    # Smoothing a scan with alternating peaks and dips could swap them.
    old = {'peaks': [40, 60, 80], 'dips': [50, 70], **previous}
    dataset.save_json(resonance_map.STATE, {'A': old})
    assert not panel.step_states()['Map']
    resonance_map.save_state('B', [95], [80], '95 measured, quieter 80')
    assert panel.step_states()['Map']
    text = panel.results_text()
    assert 'map B: peaks 95 · dips 80 · 95 measured, quieter 80' in text
    assert 'Repeat Map A' in text and 'Repeat Map B' not in text
    assert '40,60,80' not in text and '250 ok' not in text and '110→90' not in text
    assert dataset.load_json(resonance_map.STATE)['A'] == old
    resonance_map.save_state('A', [30, 50, 70, 90], [40, 60, 80], None)
    assert 'Repeat Map' not in panel.results_text()
    assert 'map A: peaks 30,50,70,90' in panel.results_text()


def test_the_panel_shows_only_a_figure_that_a_run_of_that_motor_alone_wrote(tmp_path, panel_module,
                                                                          monkeypatch):
    # an older show of both motors wrote their gain together to each motor: motor A, which
    # gained nothing, would read -3%. That show never wrote the extruder's figure
    printer = tmp_path / 'printer.cfg'
    printer.write_text('[tmc2209 stepper_x]\ndriver_tbl: 1\ndriver_toff: 3\ndriver_hstrt: 4\n'
                       'driver_hend: 3\n[tmc2209 stepper_y]\ndriver_tbl: 2\ndriver_toff: 1\n'
                       'driver_hstrt: 4\ndriver_hend: 14\n[tmc2209 extruder]\ndriver_tbl: 1\n'
                       'driver_toff: 4\ndriver_hstrt: 5\ndriver_hend: 2\n')
    monkeypatch.setattr('chopper_autotune.dataset.RESULTS_HOME', tmp_path)
    (tmp_path / 'state.json').write_text(json.dumps({'x': {'regs': '1/3/4/3', 'quieter': 1.03},
                                                     'extruder': {'regs': '1/4/5/2', 'quieter': 1.25}}))
    demo.write_state('y', tmc.Chopper(2, 1, 4, 14), 1.06, speed=60)
    monkeypatch.setattr(panel_module, 'STATE', str(tmp_path / 'state.json'))
    panel = panel_on(panel_module, str(printer))
    panel.motors = (('stepper_x', 'A'), ('stepper_y', 'B'), ('extruder', 'E'))
    assert [row.rstrip() for row in panel.register_table().splitlines()[1:]] == [
        'A     2/3/5/0 → 1/3/4/3', 'B     2/3/5/0 → 2/1/4/14   -6% @60 mm/s',
        'E     2/3/5/0 → 1/4/5/2    -20%']


def test_the_panel_shows_the_speed_of_the_last_demo_for_the_same_registers(tmp_path, panel_module,
                                                                          monkeypatch):
    # Motor B from #180. The same registers made vibration worse at 52 and better at 104.
    printer = tmp_path / 'printer.cfg'
    printer.write_text('[tmc2240 stepper_y]\ndriver_tbl: 3\ndriver_toff: 4\ndriver_hstrt: 1\n'
                       'driver_hend: 0\ndriver_tpfd: 3\n')
    monkeypatch.setattr('chopper_autotune.dataset.RESULTS_HOME', tmp_path)
    monkeypatch.setattr(panel_module, 'STATE', str(tmp_path / 'state.json'))
    panel = panel_on(panel_module, str(printer))
    panel.motors = (('stepper_y', 'B'),)
    tuned = tmc.Chopper(3, 4, 1, 0, 3)
    demo.write_state('y', tuned, 4837 / 4006, speed=104)
    assert panel.register_table().endswith('-17% @104 mm/s')
    demo.write_state('y', tuned, 1173 / 3428, speed=52)
    assert panel.register_table().endswith('+192% @52 mm/s')


@pytest.mark.parametrize('context', [{}, {'speed': 52, 'custom': True}, {'speed': 52, 'own': False}])
def test_the_panel_needs_a_speed_and_a_single_motor_stock_comparison(panel_module, context):
    state = {'x': {'regs': '2/1/4/14', 'quieter': 1.08, 'own': True, **context}}
    assert panel_on(panel_module).noise_change('x', '2/1/4/14', state) == ''


@pytest.fixture
def built_panel(panel_module, tmp_path, monkeypatch):
    """The panel KlipperScreen opens on a printer with this printer.cfg and our macros,
    before anything is measured. Its `sent` keeps each script a tap sends, with the
    question asked first."""
    for name in ('STATE', 'BELTS_STATE', 'ENVELOPE_STATE', 'MAP_STATE', 'CURRENT_STATE'):
        monkeypatch.setattr(panel_module, name, str(tmp_path / 'none.json'))
    monkeypatch.setattr(panel_module, 'REVIEW', str(tmp_path / 'review.json'))
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', str(tmp_path / 'verify-plan.json'))
    monkeypatch.setattr(panel_module, 'RESTORE_PREVIEW', str(tmp_path / 'restore-preview.json'))

    def button(icon, label, style):
        widget, text = Widget(), Label()
        text.set_text(label)
        widget.add(text)
        return widget

    def build(cfg):
        printer = tmp_path / 'printer.cfg'
        printer.write_text(cfg)
        fileconfig = read_like_klipper(str(printer), CFG)
        config = {section: dict(fileconfig.items(section)) for section in fileconfig.sections()}
        sent = []
        screen = SimpleNamespace(
            printer=SimpleNamespace(get_config_section=lambda section: config.get(section, False),
                                    get_stat=lambda *args: None),
            gtk=SimpleNamespace(Button=button),
            _send_action=lambda widget, method, params: sent.append((params['script'], None)),
            _confirm_send_action=lambda widget, confirm, method, params:
                sent.append((params['script'], confirm)))
        panel = panel_module.Panel(screen, None)
        panel.sent = sent
        return panel
    return build


def buttons_of(panel):
    """Each button of the panel by the text on it."""
    menus = (panel.grid, panel.advanced_menu, panel.map_menu, panel.review_menu, panel.restore_menu,
             panel.footer)
    return {button.children[0].text: button for menu in menus if menu.visible
            for button in menu.children if button.visible}


REVIEW = {'id': 'a37c008411adfb53', 'motors': 'B',
          'lines': ['A skipped', 'B 104 mm/s only, 1.7 A, -17% vs yours and Klipper']}


def test_advanced_is_local_and_stop_stays_visible_on_every_page(built_panel, tmp_path):
    panel = built_panel('')
    home = {'Tune', 'Results', 'Show', 'Restore', 'Advanced', 'Stop'}
    assert set(buttons_of(panel)) == home
    buttons_of(panel)['Advanced'].tap()
    assert set(buttons_of(panel)) == {'Belts', 'Current', 'Extruder', 'Envelope', 'Motor A',
                                      'Motor B', 'Map', 'Back', 'Stop'}
    buttons_of(panel)['Back'].tap()
    assert set(buttons_of(panel)) == home
    buttons_of(panel)['Restore'].tap()
    assert 'Stop' in buttons_of(panel)
    buttons_of(panel)['Cancel'].tap()
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    buttons_of(panel)['Results'].tap()
    assert set(buttons_of(panel)) == {'Verify B', 'Save B', 'Keep settings', 'Stop'}
    assert not panel.sent
    buttons_of(panel)['Stop'].tap()
    assert panel.sent == [('CHOPPER_STOP', None)]
    assert set(buttons_of(panel)) == home


@pytest.mark.parametrize('motor', ['A', 'B'])
def test_map_asks_about_only_the_chosen_motor_and_keeps_stop_available(built_panel, motor):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    assert not panel.sent
    assert set(buttons_of(panel)) == {'Map A', 'Map B', 'Back', 'Stop'}
    buttons_of(panel)['Back'].tap()
    assert 'Map' in buttons_of(panel) and not panel.sent
    buttons_of(panel)['Map'].tap()
    buttons_of(panel)['Map ' + motor].tap()
    (command, confirm), = panel.sent
    assert command == 'CHOPPER_MAP MOTOR=' + motor
    assert 'motor ' + motor in confirm and 'home' in confirm
    assert 'Stop' in buttons_of(panel) and 'Advanced' in buttons_of(panel)


@pytest.mark.parametrize('blocked, allowed', [('A', 'B'), ('B', 'A')])
def test_map_refuses_only_the_selected_rail(built_panel, blocked, allowed):
    cfg = awd_cfg('voron-2209', twins=False)
    stepper = 'stepper_x1' if blocked == 'A' else 'stepper_y1'
    panel = built_panel(cfg + '\n[%s]\nmicrosteps: 16\n' % stepper)
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    buttons_of(panel)['Map ' + blocked + ' ✗'].tap()
    assert not panel.sent and stepper in panel.status.markup
    buttons_of(panel)['Map ' + allowed].tap()
    assert [command for command, _ in panel.sent] == ['CHOPPER_MAP MOTOR=' + allowed]


@pytest.mark.parametrize('cfg, reason', [
    ('[printer]\nkinematics: corexz\n[tmc2209 stepper_y]\nrun_current: 0.8\n', 'CoreXZ'),
    ('[stepper_y]\nmicrosteps: 16\n', 'supported TMC'),
])
def test_map_explains_an_unsupported_motor_without_sending_a_command(built_panel, cfg, reason):
    panel = built_panel(cfg)
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    buttons_of(panel)['Map B ✗'].tap()
    assert reason in panel.status.markup and not panel.sent


def test_an_open_map_choice_rechecks_a_reconnected_printer(built_panel):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    panel._screen.printer = built_panel(dual_y('voron-2209')).printer
    buttons_of(panel)['Map B'].tap()
    assert 'stepper_y1' in panel.status.markup and not panel.sent


def test_map_choices_refresh_after_a_printer_change(built_panel):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    panel._screen.printer = built_panel(dual_y('voron-2209')).printer
    panel.activate()
    assert 'Map B ✗' in buttons_of(panel)
    assert 'Map A' in buttons_of(panel) and not panel.sent


def test_map_selection_respects_the_lock(built_panel, monkeypatch):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['Map'].tap()
    monkeypatch.setattr(panel, 'job_running', lambda: True)
    buttons_of(panel)['Map B'].tap()
    assert not panel.sent and 'running' in panel.status.markup
    buttons_of(panel)['Stop'].tap()
    assert panel.sent == [('CHOPPER_STOP', None)]


@pytest.mark.parametrize('menu_open', [False, True])
@pytest.mark.parametrize('override', [
    '[gcode_macro CHOPPER_MAP]\ngcode:\n    _chop_workflow\n',
    # Losing MOTOR=B silently selects A, the default.
    '[gcode_macro CHOPPER_MAP]\ngcode:\n    RUN_SHELL_COMMAND CMD=chopper_map\n',
    '[gcode_shell_command chopper_map]\ncommand: ~/chopper-autotune/tune.sh\n',
])
def test_map_checks_the_macro_and_script_when_opening_the_menu_and_choosing_a_motor(
        built_panel, panel_module, tmp_path, override, menu_open):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    if menu_open:
        buttons_of(panel)['Map'].tap()
    path = tmp_path / 'override.cfg'
    path.write_text(override)
    replacement = panel_on(panel_module, CFG, str(path))
    original_section = panel.printer.get_config_section
    panel.printer.get_config_section = lambda key: (
        replacement.printer.get_config_section(key) if 'chopper_map' in key.lower() else original_section(key))
    if not menu_open:
        panel.activate()
    buttons_of(panel)['Map B' if menu_open else '⚠ Map'].tap()
    assert not panel.sent
    assert 'CHOPPER_MAP' in panel.status.markup and 'map.sh' in panel.status.markup


def test_map_marks_only_the_motor_with_a_complete_result(
        built_panel, panel_module, monkeypatch):
    dataset.save_json(resonance_map.STATE, {'A': {'complete': False, 'method': resonance_map.MAP_METHOD,
                                                'peaks': [80], 'dips': [60]}})
    resonance_map.save_state('B', [80], [60], None)
    monkeypatch.setattr(panel_module, 'MAP_STATE', resonance_map.STATE)
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)['✓ Map'].tap()
    assert {'Map A', '✓ Map B'} <= buttons_of(panel).keys()
    assert not panel.sent


@pytest.mark.parametrize('cfg', ['[tmc2660 stepper_x]\nrun_current: 1.2\n', dual_y('voron-2209'),
                                 '[autotune_tmc stepper_y]\nmotor: ldo-42sth48-2004mah\n'])
def test_the_panel_does_not_offer_verify_on_unsupported_motors(built_panel, tmp_path, cfg):
    panel = built_panel(cfg)
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    buttons_of(panel)['Results'].tap()
    assert 'Verify B' not in buttons_of(panel) and 'Save B' in buttons_of(panel)


@pytest.fixture
def verify_panel(built_panel, panel_module, monkeypatch):
    printer = connect_printer(monkeypatch, SOURCES[-1], awd_cfg('voron-2209', twins=False))

    def vibration(move):
        speed = move['speed']
        level = max(500, 1100 - 100 * abs(speed - 50), 4500 - 400 * abs(speed - 98))
        if move['chips']['tmc2209 ' + move['stepper']]['toff'] == 4:
            return level * (1.3 if speed == 50 else 0.8)
        return level

    printer.front.vibration = vibration
    tune_through(printer, monkeypatch, COMPARE_TOFF)
    printer.front.scripts.clear()
    printer.front.moves.clear()
    monkeypatch.setattr(panel_module, 'REVIEW', tune_review.path())
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', dataset.RESULTS_HOME / 'verify-plan.json')
    panel = built_panel(printer.files['printer.cfg'])
    buttons_of(panel)['Results'].tap()
    assert {'Verify A', 'Verify B'} <= buttons_of(panel).keys()
    return panel, printer


def request_verify(panel, motor, capsys):
    buttons_of(panel)['Verify ' + motor].tap()
    assert panel.sent == [('CHOPPER_VERIFY MOTOR=' + motor, None)]
    assert 'Stop' in buttons_of(panel)
    capsys.readouterr()
    assert main(['verify', *panel.sent[0][0].split()[1:]]) == 0
    return capsys.readouterr().out


@pytest.mark.parametrize('channel', ['console', 'reopen'])
def test_verify_preview_confirms_the_motor_speeds_and_moves_before_running(verify_panel, capsys, channel):
    panel, printer = verify_panel
    response = request_verify(panel, 'B', capsys)
    if channel == 'console':
        panel.process_update('notify_gcode_response', response)
    else:
        buttons_of(panel)['Results'].tap()
    assert not printer.front.scripts and not printer.front.moves
    assert len(panel.sent) == 2
    script, question = panel.sent[-1]
    assert 'To start, run ' + script in response
    assert 'Verify B' in question and '50, 98 mm/s' in question
    assert 'Yours 2/3/5/0 vs Tune 2/4/5/0' in question
    assert '32 measurement moves' in question and 'homing' in question and 'parking' in question
    assert 'No config write or restart' in question
    assert main(['verify', *script.split()[1:]]) == 0
    assert len(printer.front.moves) == 32
    assert not printer.uploads and not printer.restarts
    buttons_of(panel)['Results'].tap()
    assert 'Verify B' in panel.status.markup and '50 mm/s' in panel.status.markup
    buttons_of(panel)['Save AB'].tap()
    assert '50 mm/s' in panel.sent[-1][1] and 'anyway' in panel.sent[-1][1]


def test_declining_verify_sends_only_the_preview(verify_panel, capsys):
    panel, printer = verify_panel
    response = request_verify(panel, 'A', capsys)
    questions = []
    panel._screen._confirm_send_action = lambda widget, text, *args: questions.append(text)
    panel.process_update('notify_gcode_response', response)
    panel.process_update('notify_gcode_response', 'Command {chopper_verify} finished')
    buttons_of(panel)['Results'].tap()
    assert len(questions) == 1 and 'Verify A' in questions[0]
    assert len(panel.sent) == 1 and not printer.front.moves


@pytest.mark.parametrize('event', ['Stop', 'activate', 'new result', 'new plan', 'tamper', 'replaced', 'settings',
                                   'timeout'])
def test_a_late_or_changed_verify_plan_cannot_offer_motion(
        verify_panel, event, capsys, panel_module, tmp_path, built_panel):
    panel, printer = verify_panel
    response = request_verify(panel, 'B', capsys)
    if event == 'Stop':
        buttons_of(panel)['Stop'].tap()
        assert panel.sent[-1] == ('CHOPPER_STOP', None)
    elif event == 'activate':
        panel.activate()
    elif event == 'timeout':
        panel.process_update('notify_gcode_response', '// Command {chopper_verify} timed out')
    elif event == 'new result':
        dataset.save_json(tune_review.path(), REVIEW)
    elif event == 'new plan':
        assert main(['verify', 'MOTOR=A']) == 0
    elif event == 'settings':
        cfg = printer.files['printer.cfg'].replace('microsteps: 16', 'microsteps: 32')
        panel._screen.printer = built_panel(cfg).printer
    elif event == 'replaced':
        replaced = panel_on(panel_module, CFG, another_tool(tmp_path, 'CHOPPER_VERIFY'))
        panel.printer.get_config_section = replaced.printer.get_config_section
    else:
        path = panel_module.VERIFY_PLAN
        preview = dataset.load_json(path)
        preview['plan']['moves'] = 1
        dataset.save_json(path, preview)
    panel.process_update('notify_gcode_response', response)
    panel.process_update('notify_gcode_response', 'Command {chopper_verify} finished')
    assert all(question is None for _, question in panel.sent)
    assert not printer.front.moves and 'Stop' in buttons_of(panel)


def test_a_new_plan_after_the_verify_question_prevents_motion(verify_panel, capsys):
    panel, printer = verify_panel
    panel.process_update('notify_gcode_response', request_verify(panel, 'A', capsys))
    script, question = panel.sent[-1]
    assert question and 'REVIEW=' in script
    assert main(['verify', 'MOTOR=A', 'SPEEDS=70']) == 0
    with pytest.raises(SystemExit, match='Nothing moved'):
        main(['verify', *script.split()[1:]])
    assert not printer.front.moves


def test_one_speed_results_offer_a_console_check_without_a_broken_button(tune_panel, verify_printer):
    review = dataset.load_json(tune_review.path())
    assert review['verify_speed_counts'] == {'A': 1, 'B': 1}
    buttons_of(tune_panel)['Results'].tap()
    assert not {'Verify A', 'Verify B'} & buttons_of(tune_panel).keys()
    assert 'Save AB' in buttons_of(tune_panel)
    assert 'CHOPPER_VERIFY MOTOR=A SPEEDS=' in tune_panel.status.markup
    assert 'CHOPPER_VERIFY MOTOR=B SPEEDS=' in tune_panel.status.markup
    assert not tune_panel.sent and not verify_printer.front.moves


@pytest.mark.parametrize('reply', ['finished', 'exited with status 1'])
def test_a_failed_preview_never_reuses_the_previous_verify_code(tune_panel, verify_printer, reply):
    # Older results have no count. Keep the preview fallback for them.
    review = dataset.load_json(tune_review.path())
    review.pop('verify_speed_counts', None)
    dataset.save_json(tune_review.path(), review)
    assert main(['verify', 'MOTOR=A', 'SPEEDS=50']) == 0
    buttons_of(tune_panel)['Results'].tap()
    buttons_of(tune_panel)['Verify A'].tap()
    with pytest.raises(SystemExit, match='Only the Tune speed'):
        main(['verify', 'MOTOR=A'])
    tune_panel.process_update('notify_gcode_response', '// Command {chopper_verify} ' + reply)
    assert 'SPEEDS=' in tune_panel.status.markup
    # Another preview from the console belongs to a different request.
    assert main(['verify', 'MOTOR=A', 'SPEEDS=70']) == 0
    tune_panel.refresh_operation()
    assert tune_panel.sent == [('CHOPPER_VERIFY MOTOR=A', None)] and not verify_printer.front.moves


def test_a_changed_result_cannot_start_a_verify_preview(built_panel, tmp_path):
    panel = built_panel('')
    path = tmp_path / 'review.json'
    path.write_text(json.dumps(REVIEW))
    buttons_of(panel)['Results'].tap()
    path.write_text(json.dumps(dict(REVIEW, id='d7d4a9eb0ca0dcc1')))
    buttons_of(panel)['Verify B'].tap()
    assert 'Reopen Results' in panel.status.markup and not panel.sent


@pytest.mark.parametrize('wrapper', [
    '[gcode_macro CHOPPER_VERIFY]\ngcode:\n    G28\n'
    '    RUN_SHELL_COMMAND CMD=chopper_verify PARAMS="{rawparams}"\n',
    '[gcode_macro CHOPPER_VERIFY]\ngcode:\n'
    '    RUN_SHELL_COMMAND CMD=chopper_verify PARAMS="{rawparams}" {"\\nG28"}\n',
    '[gcode_shell_command chopper_verify]\ncommand: other-command ~/chopper-autotune/verify.sh\n',
    '[gcode_shell_command chopper_verify]\ncommand: ~/other-chopper-autotune/verify.sh\n',
])
def test_verify_preview_cannot_move_through_a_custom_wrapper(
        built_panel, tmp_path, panel_module, wrapper):
    panel = built_panel('')
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    path = tmp_path / 'wrapper.cfg'
    path.write_text(wrapper)
    panel.printer.get_config_section = panel_on(panel_module, CFG, str(path)).printer.get_config_section
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['⚠ Verify B'].tap()
    assert 'CHOPPER_VERIFY' in panel.status.markup and not panel.sent


def test_the_panel_saves_the_tune_it_showed_and_displays_the_loaded_result_after_restart(
        built_panel, review_printer, panel_module, monkeypatch):
    monkeypatch.setattr(panel_module, 'REVIEW', dataset.RESULTS_HOME / 'review.json')
    monkeypatch.setattr(panel_module, 'STATE', dataset.RESULTS_HOME / 'state.json')
    panel = built_panel(review_printer.files['printer.cfg'])
    buttons_of(panel)['Tune'].tap()
    command, *params = panel.sent[-1][0].split()
    assert command == 'CHOPPER_TUNE'
    tune_through(review_printer, monkeypatch, _gcode_args(params, boolean_flags(build_parser())))
    buttons_of(panel)['Results'].tap()
    assert panel.status.markup.count('60 mm/s') == 2 and '4/4' in panel.status.markup
    assert panel.status.markup.count('Range vs yours: forward') == 2
    buttons_of(panel)['Keep settings'].tap()
    assert len(panel.sent) == 1 and not review_printer.uploads and not review_printer.restarts
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['Save AB'].tap()
    command, *params = panel.sent[-1][0].split()
    assert command == 'CHOPPER_SAVE' and any(param.startswith('REVIEW=') for param in params)
    assert main(['save', *params]) == 0 and review_printer.restarts == 1
    reloaded = built_panel(review_printer.files['printer.cfg'])
    buttons_of(reloaded)['Results'].tap()
    assert 'Save AB' not in buttons_of(reloaded)
    assert reloaded.status.markup.count('-20% @60 mm/s') == 2


def test_tune_leaves_the_choice_to_save_the_reviewed_motor_to_the_user(built_panel, tmp_path):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Tune'].tap()
    (command, confirm), = panel.sent
    assert command == 'CHOPPER_TUNE MOTOR=AB'
    assert 'without saving' in confirm and 'Results' in confirm
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    panel.sent.clear()
    buttons_of(panel)['Results'].tap()
    assert '\n'.join(REVIEW['lines']) in panel.status.markup
    buttons_of(panel)['Keep settings'].tap()
    assert panel.sent == []
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['Save B'].tap()
    assert panel.sent == [('CHOPPER_SAVE MOTOR=B REVIEW=' + REVIEW['id'],
                           'Save the reviewed settings for B to the config and restart Klipper?')]


def test_verify_warnings_precede_tune_in_results_and_the_save_question(built_panel, tmp_path):
    panel = built_panel('')
    a = 'Verify A. Vibration rose at 50 mm/s reverse (+32.4%). Keep your settings.'
    b = 'Verify B was inconclusive. Keep your settings for now.'
    review = dict(REVIEW, motors='AB', lines=['A 98 mm/s', 'B 104 mm/s'],
                  verify_warnings={'B': b, 'A': a})
    (tmp_path / 'review.json').write_text(json.dumps(review))
    buttons_of(panel)['Results'].tap()
    warnings = a + '\n' + b
    assert warnings + '\n\nLast Tune' in panel.status.markup
    buttons_of(panel)['Keep settings'].tap()
    assert not panel.sent
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['Save AB'].tap()
    (command, confirm), = panel.sent
    assert confirm.startswith(warnings) and 'anyway' in confirm and 'restart Klipper' in confirm
    assert command == 'CHOPPER_SAVE MOTOR=AB REVIEW=' + tune_review.warning_id(review)


@pytest.mark.parametrize('bad', [[], {'B': 'bad'}, {'B': ['bad', None]}, {'B': ['bad\nline']}])
def test_bad_repeatability_details_cannot_hide_a_verify_warning(built_panel, tmp_path, bad):
    panel = built_panel('')
    warning = 'Verify B was inconclusive. Keep your settings for now.'
    review = dict(REVIEW, verify_warnings={'B': warning}, verify_repeatability=bad)
    (tmp_path / 'review.json').write_text(json.dumps(review))
    buttons_of(panel)['Results'].tap()
    assert warning in panel.status.markup and 'bad' not in panel.status.markup
    assert 'Save B' in buttons_of(panel)


def test_a_repeat_with_the_same_warning_uses_a_new_confirmation_code(built_panel, tmp_path):
    panel = built_panel('')
    warnings = {'B': 'Verify B. Vibration rose at 50 mm/s reverse (+32.4%). Keep your settings.'}
    for revision in ('fefb116cced90057', 'dcdf12bbcce3a49b'):
        review = dict(REVIEW, verify_warnings=warnings, verify_revision=revision, verify_unfinished='')
        (tmp_path / 'review.json').write_text(json.dumps(review))
        buttons_of(panel)['Results'].tap()
        buttons_of(panel)['Save B'].tap()
        assert panel.sent[-1][0] == 'CHOPPER_SAVE MOTOR=B REVIEW=' + tune_review.warning_id(review)
    (first, question), (second, repeated) = panel.sent
    assert question == repeated and first != second


@pytest.mark.parametrize('unfinished', ['A', 'B', 'AB'])
def test_an_unfinished_verify_replaces_save_with_recovery_advice(built_panel, tmp_path, unfinished):
    panel = built_panel('')
    review = dict(REVIEW, motors='AB', lines=['A 98 mm/s', 'B 104 mm/s'],
                  verify_warnings={}, verify_unfinished=unfinished, verify_speed_counts={'A': 1, 'B': 1})
    (tmp_path / 'review.json').write_text(json.dumps(review))
    buttons_of(panel)['Results'].tap()
    assert 'verify.log' in panel.status.markup and 'CHOPPER_VERIFY' in panel.status.markup
    assert 'Only one speed' not in panel.status.markup
    assert 'Save AB' not in buttons_of(panel)
    panel.save_button.tap()
    assert not panel.sent


@pytest.fixture
def tune_panel(built_panel, verify_printer, panel_module, monkeypatch):
    monkeypatch.setattr(panel_module, 'REVIEW', tune_review.path())
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', dataset.RESULTS_HOME / 'verify-plan.json')
    return built_panel(verify_printer.files['printer.cfg'])


def test_one_speed_hint_skips_the_motor_with_changed_settings(tune_panel, verify_printer, built_panel):
    cfg = verify_printer.files['printer.cfg'].replace('run_current: 0.8', 'run_current: 0.6', 1)
    panel = built_panel(cfg)
    buttons_of(panel)['Results'].tap()
    assert 'CHOPPER_VERIFY MOTOR=A' not in panel.status.markup
    assert 'CHOPPER_VERIFY MOTOR=B' in panel.status.markup


def test_results_show_only_the_motors_and_speeds_that_passed_verify(
        tune_panel, verify_printer, capsys):
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=25,50'])) == 0
    buttons_of(tune_panel)['Results'].tap()
    success = 'Verify B. Lower vibration at 25, 50, 60 mm/s'
    assert success in tune_panel.status.markup and 'Verify A.' not in tune_panel.status.markup
    assert 'Only one speed for A' in tune_panel.status.markup
    assert 'Only one speed for B' not in tune_panel.status.markup
    buttons_of(tune_panel)['Keep settings'].tap()
    capsys.readouterr()
    verify_worse_return(verify_printer, capsys)
    buttons_of(tune_panel)['Results'].tap()
    assert success in tune_panel.status.markup
    assert 'Vibration rose at 50 mm/s reverse' in tune_panel.status.markup
    assert 'Only one speed' not in tune_panel.status.markup


def test_results_show_the_latest_ranges_per_motor_without_losing_a_warning(tune_panel, verify_printer, capsys):
    verify_worse_return(verify_printer, capsys)
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=50'])) == 0
    assert main(preview(['verify', 'MOTOR=A', 'SPEEDS=25'])) == 0
    buttons_of(tune_panel)['Results'].tap()
    summary, ranges = tune_panel.status.markup.split('Latest Verify A. Repeatability')
    a, b = ranges.split('Latest Verify B. Repeatability')
    assert 'Vibration rose at 50 mm/s reverse' in summary
    assert '50 mm/s' not in a and '25 mm/s' not in b
    for lines, speeds in ((a, [25, 60]), (b, [50, 60])):
        assert lines.count('Range vs original') == 4
        for speed in speeds:
            assert f'{speed} mm/s forward' in lines and f'{speed} mm/s reverse' in lines
    expected = tune_review.warning_id(tune_panel.review)
    buttons_of(tune_panel)['Save AB'].tap()
    (command, confirm), = tune_panel.sent
    assert command == 'CHOPPER_SAVE MOTOR=AB REVIEW=' + expected
    assert '50 mm/s reverse' in confirm and 'Repeatability' not in confirm


def test_new_verify_warning_replaces_a_previous_success(tune_panel, verify_printer, capsys):
    assert main(preview(['verify', 'MOTOR=A', 'SPEEDS=25,50'])) == 0
    buttons_of(tune_panel)['Results'].tap()
    assert 'Verify A. Lower vibration' in tune_panel.status.markup
    buttons_of(tune_panel)['Keep settings'].tap()
    capsys.readouterr()
    verify_worse_return(verify_printer, capsys)
    buttons_of(tune_panel)['Results'].tap()
    assert 'Vibration rose at 50 mm/s reverse' in tune_panel.status.markup
    assert 'Lower vibration' not in tune_panel.status.markup


def test_verify_after_opening_results_requires_reading_the_warning_before_save(
        tune_panel, verify_printer, capsys):
    buttons_of(tune_panel)['Results'].tap()
    _, change = verify_worse_return(verify_printer, capsys)
    buttons_of(tune_panel)['Save AB'].tap()
    assert not tune_panel.sent and 'Reopen Results' in tune_panel.status.markup
    buttons_of(tune_panel)['Results'].tap()
    assert f'Vibration rose at 50 mm/s reverse ({change})' in tune_panel.status.markup
    buttons_of(tune_panel)['Save AB'].tap()
    (command, confirm), = tune_panel.sent
    assert '50 mm/s reverse' in confirm and change in confirm
    assert main(['save', *command.split()[1:]]) == 0
    assert verify_printer.restarts == 1


def test_a_save_dialog_opened_before_verify_cannot_confirm_without_the_warning(
        tune_panel, verify_printer, capsys):
    buttons_of(tune_panel)['Results'].tap()
    buttons_of(tune_panel)['Save AB'].tap()
    (command, question), = tune_panel.sent
    assert 'Verify A' not in question
    before = dataset.load_json(tune_review.path())
    assert before['verify_warnings'] == {}
    assert command == 'CHOPPER_SAVE MOTOR=AB REVIEW=' + tune_review.warning_id(before)
    verify_worse_return(verify_printer, capsys)
    with pytest.raises(SystemExit, match='review expired'):
        main(['save', *command.split()[1:]])
    assert not verify_printer.uploads and not verify_printer.restarts


@pytest.mark.parametrize('restore_before_accept, reason', [(False, 'Verify results changed'),
                                                          (True, 'review expired')])
def test_the_dialog_cannot_confirm_a_warning_for_the_wrong_motor(
        tune_panel, verify_printer, capsys, restore_before_accept, reason):
    path = tune_review.path()
    verify_worse_return(verify_printer, capsys)
    actual = dataset.load_json(path)
    dataset.save_json(path, dict(actual, verify_warnings={'B': 'Verify B was inconclusive.'}))
    buttons_of(tune_panel)['Results'].tap()
    buttons_of(tune_panel)['Save AB'].tap()
    (command, question), = tune_panel.sent
    assert 'Verify B' in question and 'Verify A' not in question
    if restore_before_accept:
        dataset.save_json(path, actual)
    with pytest.raises(SystemExit, match=reason):
        main(['save', *command.split()[1:]])
    assert not verify_printer.uploads and not verify_printer.restarts


def test_verify_text_is_never_markup_a_template_or_a_command(built_panel, tmp_path, panel_module,
                                                            monkeypatch):
    monkeypatch.setattr(panel_module.GLib, 'markup_escape_text', html.escape)
    panel = built_panel('')
    line = 'Verify B. <b>{{2+2}}</b> & CHOPPER_STOP'
    review = dict(REVIEW, verify_warnings={'B': line})
    (tmp_path / 'review.json').write_text(json.dumps(review))
    buttons_of(panel)['Results'].tap()
    assert html.escape(line) in panel.status.markup
    buttons_of(panel)['Save B'].tap()
    (command, confirm), = panel.sent
    assert '<b>' not in confirm and '{{' not in confirm and line in html.unescape(confirm)
    assert command == 'CHOPPER_SAVE MOTOR=B REVIEW=' + tune_review.warning_id(review)


@pytest.mark.parametrize('name, motors, warning, setting', [
    ('Current', 'A', '100–200 mm/s', 'run_current'),
    ('Current', 'B', 'nozzle contact', 'run_current'),
    ('Current', 'AB', 'higher speeds', 'run_current'),
    ('Extruder', 'E', '200°C', 'extruder registers'),
])
def test_current_and_extruder_ask_before_saving(built_panel, tmp_path, name, motors, warning, setting):
    panel = built_panel(awd_cfg('voron-2209', twins=False))
    buttons_of(panel)['Advanced'].tap()
    buttons_of(panel)[name].tap()
    (command, confirm), = panel.sent
    assert command == 'CHOPPER_' + name.upper()
    assert 'without saving' in confirm and 'Results' in confirm and warning in confirm
    assert 'Stop' in buttons_of(panel)
    review = dict(REVIEW, kind=name.lower(), motors=motors, lines=['Measured ' + motors])
    (tmp_path / 'review.json').write_text(json.dumps(review))
    buttons_of(panel)['Results'].tap()
    assert 'Last ' + name + '\nMeasured ' + motors in panel.status.markup
    assert not any(key.startswith('Verify') for key in buttons_of(panel))
    buttons_of(panel)['Keep settings'].tap()
    assert len(panel.sent) == 1
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['Save ' + motors].tap()
    command, confirm = panel.sent[-1]
    assert command == 'CHOPPER_SAVE MOTOR=%s REVIEW=%s' % (motors, review['id'])
    assert setting in confirm and 'restart Klipper' in confirm


def test_results_distinguish_measured_current_from_the_loaded_setting(built_panel, tmp_path,
                                                                     panel_module, monkeypatch):
    current = tmp_path / 'current.json'
    current.write_text(json.dumps({'A': {'threshold': 0.418, 'recommended': 0.836}}))
    monkeypatch.setattr(panel_module, 'CURRENT_STATE', current)
    panel = built_panel('[tmc2209 stepper_x]\nrun_current: 1.2\n')
    buttons_of(panel)['Results'].tap()
    assert 'run_current: A 1.2A' in panel.status.markup
    assert 'A 0.418A (suggested 0.836A)' in panel.status.markup


@pytest.mark.parametrize('extra', [{}, {'kind': 'current'}, {'kind': 'extruder'}])
def test_a_review_without_eligible_motors_explains_why_with_no_save_button(built_panel, tmp_path, extra):
    panel = built_panel('')
    (tmp_path / 'review.json').write_text(json.dumps(
        dict(REVIEW, motors='', lines=['A kept', 'B skipped'], **extra)))
    buttons_of(panel)['Results'].tap()
    assert 'A kept\nB skipped' in panel.status.markup
    assert not any(key.startswith('Save') for key in buttons_of(panel))
    panel.close_results()
    assert panel.sent == [] and 'Stop' in buttons_of(panel)


@pytest.mark.parametrize('bad', [None, [], {'motors': 'B'}, dict(REVIEW, motors='E'),
                                 dict(REVIEW, kind='current', motors='E'),
                                 dict(REVIEW, kind='extruder'), dict(REVIEW, kind='undo'),
                                 dict(REVIEW, kind=[]), dict(REVIEW, kind=None), dict(REVIEW, kind='tune'),
                                 dict(REVIEW, motors='AB\nCHOPPER_STOP'),
                                 dict(REVIEW, id=REVIEW['id'] + '\nCHOPPER_STOP'),
                                 dict(REVIEW, verify_warnings={}, verify_revision=None),
                                 dict(REVIEW, verify_warnings={}, verify_revision='bad'),
                                 dict(REVIEW, verify_warnings={}, verify_revision='z' * 16),
                                 dict(REVIEW, verify_warnings=[]),
                                 dict(REVIEW, verify_lower={'B': ['50', 'CHOPPER_STOP']}),
                                 dict(REVIEW, verify_lower={'A': [50, 98]}),
                                 dict(REVIEW, verify_lower={'B': [50, 98]}, verify_unfinished='B'),
                                 dict(REVIEW, verify_lower={'B': [50, 98]}, verify_warnings={'B': 'Stop'}),
                                 dict(REVIEW, verify_warnings={'A': 'Verify A'}),
                                 dict(REVIEW, verify_warnings={'B': 1}),
                                 dict(REVIEW, verify_warnings={'B': ' '}),
                                 dict(REVIEW, verify_warnings={'B': 'Verify B\nCHOPPER_STOP'}),
                                 dict(REVIEW, kind='current', verify_warnings={'B': 'Verify B'}),
                                 dict(REVIEW, lines=[]), dict(REVIEW, lines=[None])])
def test_invalid_reviews_never_offer_save(built_panel, tmp_path, bad):
    panel = built_panel('')
    if bad is not None:
        (tmp_path / 'review.json').write_text(json.dumps(bad))
    buttons_of(panel)['Results'].tap()
    assert not any(key.startswith('Save') for key in buttons_of(panel))


def test_a_new_run_cannot_replace_the_result_the_user_read(built_panel, tmp_path):
    panel = built_panel('')
    review = tmp_path / 'review.json'
    review.write_text(json.dumps(REVIEW))
    buttons_of(panel)['Results'].tap()
    review.write_text(json.dumps(dict(REVIEW, id='cba08890df730acd')))
    buttons_of(panel)['Save B'].tap()
    assert panel.sent == [] and 'Reopen Results' in panel.status.markup


@pytest.mark.parametrize('event', ['progress', 'reopen'])
def test_leaving_the_review_hides_save_and_puts_stop_back(built_panel, tmp_path, event):
    panel = built_panel('')
    (tmp_path / 'review.json').write_text(json.dumps(
        dict(REVIEW, motors='AB', lines=['A 60 mm/s', 'B 104 mm/s'])))
    buttons_of(panel)['Results'].tap()
    save = buttons_of(panel)['Save AB']
    if event == 'progress':
        panel.process_update('notify_status_update', {'display_status': {'message': 'Measuring'}})
    else:
        panel.activate()  # KlipperScreen can reuse the panel after reconnecting
    assert 'Stop' in buttons_of(panel) and 'Save AB' not in buttons_of(panel)
    save.tap()  # a queued tap must not apply the old review
    assert panel.sent == []


def test_the_panel_will_not_save_through_a_replaced_macro(built_panel, tmp_path, panel_module):
    panel = built_panel('')
    (tmp_path / 'review.json').write_text(json.dumps(REVIEW))
    replaced = panel_on(panel_module, CFG, another_tool(tmp_path, 'CHOPPER_SAVE'))
    panel.printer.get_config_section = replaced.printer.get_config_section
    buttons_of(panel)['Results'].tap()
    buttons_of(panel)['⚠ Save B'].tap()
    assert panel.sent == [] and 'CHOPPER_SAVE here runs another tool' in panel.status.markup


UNDO = {'id': 'cf0331eb115bea50', 'lines': ['2026-11-18', 'B run_current 1.7 A → 1.4 A']}


def request_undo(panel):
    buttons_of(panel)['Restore'].tap()
    buttons_of(panel)['Undo all'].tap()
    assert panel.sent == [('CHOPPER_RESTORE ALL=1', None)]
    assert 'Stop' in buttons_of(panel)


@pytest.mark.parametrize('channel', ['display', 'console', 'reopen'])
def test_undo_all_previews_the_changes_before_asking_for_confirmation(built_panel, tmp_path, channel):
    panel = built_panel('')
    request_undo(panel)
    (tmp_path / 'restore-preview.json').write_text(json.dumps(UNDO))
    if channel == 'display':
        panel.process_update('notify_status_update', {'display_status': {'message': 'Undo all ready'}})
    elif channel == 'console':
        panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    else:
        buttons_of(panel)['Restore'].tap()
    assert '\n'.join(UNDO['lines']) in panel.status.markup
    panel.process_update('notify_status_update', {'display_status': {'message': 'Undo all ready'}})
    assert set(buttons_of(panel)) == {'Undo all', 'Keep settings', 'Stop'}
    buttons_of(panel)['Undo all'].tap()
    command, confirm = panel.sent[-1]
    assert command == 'CHOPPER_RESTORE ALL=1 REVIEW=' + UNDO['id']
    assert 'restart Klipper' in confirm


def test_a_fresh_preview_of_the_same_settings_can_be_declined(built_panel, tmp_path):
    preview = tmp_path / 'restore-preview.json'
    preview.write_text(json.dumps(UNDO))
    panel = built_panel('')
    request_undo(panel)
    dataset.save_json(preview, UNDO)
    buttons_of(panel)['Restore'].tap()
    buttons_of(panel)['Keep settings'].tap()
    assert len(panel.sent) == 1 and 'Stop' in buttons_of(panel)


@pytest.mark.parametrize('bad', [dict(UNDO, id=UNDO['id'] + '\nCHOPPER_STOP'), dict(UNDO, lines=[])])
def test_invalid_undo_preview_offers_no_changes(built_panel, tmp_path, bad):
    panel = built_panel('')
    request_undo(panel)
    (tmp_path / 'restore-preview.json').write_text(json.dumps(bad))
    panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    assert 'Cannot read the preview' in panel.status.markup
    assert 'Undo all' not in buttons_of(panel) and 'Stop' in buttons_of(panel)


def test_undo_all_never_offers_the_previous_preview_after_an_error(built_panel, tmp_path):
    panel = built_panel('')
    (tmp_path / 'restore-preview.json').write_text(json.dumps(UNDO))
    request_undo(panel)
    panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    assert 'Keep settings' not in buttons_of(panel)
    panel.process_update('notify_gcode_response', 'ERROR: chopper-autotune restore exited')
    buttons_of(panel)['Restore'].tap()
    assert 'Backup' in buttons_of(panel) and 'Keep settings' not in buttons_of(panel)


@pytest.mark.parametrize('event', ['Stop', 'FAIL missing file', 'Already restored',
                                   'echo: restore FAILED: missing file',
                                   'echo: Command {chopper_restore} exited with status 1',
                                   'echo: Command {chopper_restore} timed out',
                                   'Chopper: The series has already been restored.'])
def test_a_late_undo_notification_does_not_replace_the_last_status(built_panel, tmp_path, event):
    panel = built_panel('')
    request_undo(panel)
    if event == 'Stop':
        buttons_of(panel)['Stop'].tap()
        assert panel.sent[-1] == ('CHOPPER_STOP', None)
    elif event.startswith(('echo:', 'Chopper:')):
        panel.process_update('notify_gcode_response', event)
    else:
        panel.process_update('notify_status_update', {'display_status': {'message': event}})
    status = panel.status.markup
    (tmp_path / 'restore-preview.json').write_text(json.dumps(UNDO))
    panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    panel.process_update('notify_status_update', {'display_status': {'message': 'Undo all ready'}})
    assert panel.status.markup == status
    assert 'Stop' in buttons_of(panel) and 'Undo all' not in buttons_of(panel)


def test_undo_all_rechecks_the_values_the_owner_saw(built_panel, tmp_path):
    panel = built_panel('')
    request_undo(panel)
    preview = tmp_path / 'restore-preview.json'
    preview.write_text(json.dumps(UNDO))
    panel.process_update('notify_gcode_response', 'Chopper: Undo all ready')
    preview.write_text(json.dumps(dict(UNDO, lines=['another save'])))
    buttons_of(panel)['Undo all'].tap()
    assert len(panel.sent) == 1 and 'Restore' in panel.status.markup


def test_undo_all_refuses_a_replaced_macro_even_for_the_preview(built_panel, tmp_path, panel_module):
    panel = built_panel('')
    replaced = panel_on(panel_module, CFG, another_tool(tmp_path, 'CHOPPER_RESTORE'))
    panel.printer.get_config_section = replaced.printer.get_config_section
    panel.activate()
    buttons_of(panel)['⚠ Restore'].tap()
    buttons_of(panel)['Undo all'].tap()
    assert panel.sent == [] and 'CHOPPER_RESTORE here runs another tool' in panel.status.markup


PLAN = 'Skip Current. One Tune is enough.'
ENDSTOP = ('%s needs physical X and Y endstops for repeatable homing. '
           'This printer uses sensorless homing (StallGuard). ' + PLAN)
RAIL = '%s does not work yet on an axis with two motors (chopper-autotune issue #129 on GitHub). '
CURRENT_ON_A_RAIL = RAIL % 'Current' + PLAN
MAP_ON_A_RAIL = 'Both axes have multiple motors. Map needs a single motor on the selected axis.'
COMMANDS = {'Tune': 'CHOPPER_TUNE MOTOR=AB', 'Current': 'CHOPPER_CURRENT',
            'Envelope': 'CHOPPER_ENVELOPE', 'Map': 'CHOPPER_MAP MOTOR=A'}


@pytest.mark.parametrize('section', [
    '[homing_override]\ngcode: G28',
    '[gcode_macro G28]\nrename_existing: G28.1\ngcode: G28.1',
    '[gcode_macro g28]\nrename_existing: G28.1\ngcode: G28.1',
    '[ratos_homing]',
    '[dual_carriage]\naxis: x',
    '[beacon]\nhome_xy_position: 20,20',
    '[endstop_phase stepper_x]',
    '[endstop_phase stepper_y]',
])
def test_custom_homing_blocks_current_and_envelope_before_confirmation(built_panel, section):
    panel = built_panel(awd_cfg('voron-2209', twins=False) + '\n' + section)
    buttons_of(panel)['Advanced'].tap()
    for tool in ('Current', 'Envelope'):
        buttons_of(panel)[tool + ' ✗'].tap()
        assert section.splitlines()[0] in panel.status.markup
    assert not panel.sent


def test_endstop_phase_on_z_or_bare_section_leaves_current_and_envelope_available(built_panel):
    panel = built_panel(awd_cfg('voron-2209', twins=False)
                        + '\n[endstop_phase]\n[endstop_phase stepper_z]\n')
    buttons_of(panel)['Advanced'].tap()
    assert {'Current', 'Envelope'} <= buttons_of(panel).keys()


@pytest.mark.parametrize('cfg', [
    awd_cfg('voron-2209', twins=False).replace('corexy', 'corexz'),
    awd_cfg('meijjaa', twins=False).replace('virtual_endstop', 'VIRTUAL_ENDSTOP'),
])
def test_unsupported_xy_homing_marks_both_tools(built_panel, cfg):
    panel = built_panel(cfg)
    buttons_of(panel)['Advanced'].tap()
    assert {'Current ✗', 'Envelope ✗'} <= buttons_of(panel).keys()


def test_beacon_without_homing_leaves_current_and_envelope_available(built_panel):
    panel = built_panel(awd_cfg('voron-2209', twins=False) + '\n[beacon]\n')
    buttons_of(panel)['Advanced'].tap()
    assert {'Current', 'Envelope'} <= buttons_of(panel).keys()


def test_reconnected_panel_rechecks_homing_at_tap_and_refreshes_tools(built_panel):
    cfg = awd_cfg('voron-2209', twins=False)
    panel = built_panel(cfg)
    buttons_of(panel)['Advanced'].tap()
    original = panel.printer
    panel._screen.printer = built_panel(cfg + '\n[homing_override]\ngcode: G28').printer
    buttons_of(panel)['Current'].tap()
    assert not panel.sent and 'homing_override' in panel.status.markup
    panel.activate()
    assert {'Current ✗', 'Envelope ✗'} <= buttons_of(panel).keys()
    panel._screen.printer = original
    panel.activate()
    buttons_of(panel)['Current'].tap()
    assert panel.sent[0][0] == 'CHOPPER_CURRENT'


@pytest.mark.parametrize('cfg, refused', [
    (awd_cfg('voron-2209'), {'Current': CURRENT_ON_A_RAIL, 'Map': MAP_ON_A_RAIL}),
    # A remains available when only Y has an extra driver.
    (dual_y('voron-2209'), {'Current': CURRENT_ON_A_RAIL}),
    # homing sensorless as well: Current and Envelope have no endstop for their referee
    (awd_cfg('meijjaa'), {'Current': ENDSTOP % 'Current', 'Envelope': ENDSTOP % 'Envelope',
                          'Map': MAP_ON_A_RAIL}),
], ids=['awd', 'dual-y', 'awd-sensorless'])
def test_a_two_motor_axis_marks_the_buttons_that_refuse_it_and_a_tap_says_why(built_panel, cfg,
                                                                            refused):
    panel = built_panel(cfg)
    buttons_of(panel)['Advanced'].tap()
    buttons = buttons_of(panel)
    assert {text[:-len(' ✗')] for text in buttons if text.endswith(' ✗')} == set(refused)
    for label, reason in refused.items():
        buttons[label + ' ✗'].tap()
        assert panel.status.markup == "<span size='large'>%s</span>" % reason
    assert panel.sent == []
    tapped = {'Envelope', 'Map'} - set(refused)
    for label in tapped:
        if 'Advanced' in buttons_of(panel):
            buttons_of(panel)['Advanced'].tap()
        buttons_of(panel)[label].tap()
        if label == 'Map':
            buttons_of(panel)['Map A'].tap()
    assert {script for script, confirm in panel.sent} == {COMMANDS[label] for label in tapped}


@pytest.mark.parametrize('cfg', [awd_cfg('voron-2209'), dual_y('voron-2209'), awd_cfg('meijjaa')],
                         ids=['awd', 'dual-y', 'awd-sensorless'])
def test_a_tune_on_a_two_motor_axis_never_prompts_for_current(built_panel, cfg):
    panel = built_panel(cfg)
    buttons_of(panel)['Tune'].tap()
    (command, confirm), = panel.sent
    assert command == 'CHOPPER_TUNE MOTOR=AB'
    assert 'Results' in confirm and 'Current' not in confirm


@pytest.mark.parametrize('printer, refused', [('voron-2209', set()), ('meijjaa', {'Current', 'Envelope'})])
def test_one_motor_per_axis_offers_a_second_tune_only_when_current_is_available(
        built_panel, printer, refused):
    panel = built_panel(awd_cfg(printer, twins=False))
    buttons_of(panel)['Tune'].tap()
    buttons_of(panel)['Advanced'].tap()
    buttons = buttons_of(panel)
    assert {text[:-len(' ✗')] for text in buttons if text.endswith(' ✗')} == refused
    for label in refused:
        buttons[label + ' ✗'].tap()
        assert panel.status.markup == "<span size='large'>%s</span>" % (ENDSTOP % label)
    tapped = set(COMMANDS) - refused
    for label in tapped - {'Tune'}:
        if 'Advanced' in buttons_of(panel):
            buttons_of(panel)['Advanced'].tap()
        buttons_of(panel)[label].tap()
        if label == 'Map':
            buttons_of(panel)['Map A'].tap()
    sent = dict(panel.sent)
    assert set(sent) == {COMMANDS[label] for label in tapped}
    assert ('Current' in sent['CHOPPER_TUNE MOTOR=AB']) == ('Current' not in refused)


def refuses_two_motors(source: str, cfg: str, command: str, monkeypatch) -> bool:
    """Whether the tool behind this macro, dry-run on a printer built from `cfg`, refuses a
    two-motor axis there."""
    front = klipper_front.Front(source, cfg)
    kl = front.connect()
    for module in (belts, current, demo, envelope, extruder, resonance_map, tune):
        for name, value in (('Klippy', lambda path: SimpleNamespace(connect=lambda: kl)),
                            ('find_socket', lambda explicit=None: '<front>')):
            if hasattr(module, name):
                monkeypatch.setattr(module, name, value)
    macro, *params = command.split()
    parser = build_parser()
    args = parser.parse_args(_gcode_args([macro[len('CHOPPER_'):].lower().replace('_', '-')]
                                         + params + ['DRY_RUN=1'], boolean_flags(parser)))
    try:
        dispatch(args)
    except SystemExit as refusal:
        return 'not on two-motor axes yet (#129)' in str(refusal.code)
    return False


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('cfg', [awd_cfg('voron-2209'), dual_y('voron-2209'),
                                 awd_cfg('voron-2209', twins=False)], ids=['awd', 'dual-y', 'one-motor'])
def test_a_button_is_marked_for_two_motors_exactly_where_its_tool_refuses_them(built_panel, source,
                                                                             cfg, monkeypatch):
    # the panel repeats the tools' rule, and a tool that learns a rail (#129) must lose its
    # mark; these printers home on switches, so only that rule marks a button
    require(source)
    commands = built_panel(awd_cfg('voron-2209', twins=False)).commands
    panel = built_panel(cfg)
    buttons_of(panel)['Advanced'].tap()
    marked = {text[:-len(' ✗')] for text in buttons_of(panel) if text.endswith(' ✗')}
    assert marked == {label for label, command in commands.items()
                      if label not in ('Restore', 'Stop')
                      and refuses_two_motors(source, cfg, command, monkeypatch)}
