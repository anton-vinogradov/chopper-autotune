import pytest

from chopper_autotune import tmc
from chopper_autotune import extruder as extruder_mod
from chopper_autotune.extruder import (extruder_context, load_winner_state, oscillation,
                                       resonant_speed, save_winner_state)


def test_resonant_speed_picks_the_peak():
    # the measured E0 curve: 5 mm/s rang 3x above the neighbours
    curve = [(1, 886), (2, 872), (3, 733), (5, 2211), (8, 643), (12, 628)]
    assert resonant_speed(curve) == 5


def test_oscillation_is_net_zero():
    script = oscillation(5.0, 2.5, cycles=3)
    lines = script.splitlines()
    assert len(lines) == 6
    forward = sum(1 for l in lines if 'DISTANCE=2.50' in l)
    back = sum(1 for l in lines if 'DISTANCE=-2.50' in l)
    assert forward == back == 3                     # never a net feed or retract
    assert all('STEPPER=extruder' in l for l in lines)


def test_extruder_context_reads_the_tmc_section():
    settings = {
        'tmc2209 extruder': {'driver_tbl': '2', 'driver_toff': '3', 'driver_hstrt': '5',
                             'driver_hend': '0', 'stealthchop_threshold': '0'},
        'extruder': {'min_extrude_temp': '170', 'rotation_distance': '3.5'},
    }
    driver, name, regs, stealth, min_temp = extruder_context(settings)
    assert name == '2209' and driver is tmc.DRIVERS['2209']
    assert regs == {'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 0}
    assert stealth is None and min_temp == 170


def test_extruder_context_requires_a_driver():
    with pytest.raises(SystemExit, match='extruder'):
        extruder_context({'extruder': {}})


@pytest.mark.parametrize('temp, minimum', [('199', 200), ('nan', 200), ('inf', 200), ('200', 'nan')])
def test_invalid_extruder_temperature_stops_before_heating(stub_printer, temp, minimum):
    from chopper_autotune.cli import build_parser
    stub_printer.settings = {'tmc2209 extruder': {}, 'extruder': {'min_extrude_temp': minimum}}
    args = build_parser().parse_args(['extruder', '--temp', temp, '--yes'])
    with pytest.raises(SystemExit, match='TEMP'):
        extruder_mod.extruder_tune(stub_printer.kl(), args)
    assert not stub_printer.log


def ready_extruder(temperature, report):
    from types import SimpleNamespace
    status = {'extruder': {'temperature': temperature, 'can_extrude': True, 'target': 200.}}

    def output(script):
        assert script == 'M105'
        if isinstance(report, Exception):
            raise report
        return report

    return SimpleNamespace(request=lambda *args: {'status': status}, gcode_output=output)


@pytest.mark.parametrize('report', [
    ['B:60.0 /60.0 T1:205.0 /205.0'], ['T0:200.0 /200.0', 'T0:0.0 /200.0'],
    ['T0:nan /200.0'], ['T0:200.0x /200.0'], ['T0:190.0 /200.0'], OSError('no reply'),
])
def test_missing_ambiguous_or_cold_t0_stops_the_extruder(report):
    from chopper_autotune.collect import RunStopped
    with pytest.raises(RunStopped, match='M105'):
        extruder_mod.hotend_ready(ready_extruder(200., report), 200., 200.)


def test_a_zero_t0_stops_the_extruder_even_with_min_extrude_temp_zero():
    from chopper_autotune.collect import RunStopped
    with pytest.raises(RunStopped, match='M105'):
        extruder_mod.hotend_ready(ready_extruder(200., ['T0:0.0 /200.0']), 0., 200.)


@pytest.mark.parametrize('t0', ['200', '200.0', '200.00'])
def test_m105_rounding_keeps_a_ready_extruder_at_its_configured_minimum(t0):
    report = ['B:60.0 /60.0 T0:%s /201.0 T1:0.0 /0.0' % t0]
    extruder_mod.hotend_ready(ready_extruder(200.04, report), 200.04, 200.)


def test_extruder_macro_args_translate():
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    args = parser.parse_args(_gcode_args(
        ['extruder', 'TEMP=240', 'SPEED=5', 'SAVE=1', 'DRY_RUN=1'], boolean_flags(parser)))
    assert (args.temp == 240 and args.speed == 5 and args.save and args.dry_run
            and args.min_speed == 1 and args.max_speed == 12 and not args.save_last)
    args = parser.parse_args(_gcode_args(['extruder', 'SAVE_LAST=1'], boolean_flags(parser)))
    assert args.save_last


def test_winner_state_round_trips(tmp_path, monkeypatch):
    monkeypatch.setattr(extruder_mod, 'STATE', str(tmp_path / 'extruder.json'))
    assert load_winner_state() is None
    evidence = [{'fields': tmc.DRIVERS['2209'].default.fields(), 'magnitudes': [100.] * 4, 'clicks': [0] * 4}]
    save_winner_state('2209', tmc.Chopper(3, 7, 6, 0), None, tmc.Hearing(),
                      {'tmc2209 extruder': {}}, 5., evidence)
    state = load_winner_state()
    assert state['driver'] == '2209' and state['fields'] == tmc.Chopper(3, 7, 6, 0).fields()
    assert state['comparison'] == evidence and state['speed'] == 5.


def test_extruder_demo_arg_translates():
    from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser
    parser = build_parser()
    # named DEMO (not SHOW): a boolean --show here would collide with belts' SHOW=A/B
    # through the cross-subcommand boolean_flags collection
    args = parser.parse_args(_gcode_args(['extruder', 'DEMO=1'], boolean_flags(parser)))
    assert args.demo and not args.save_last


def test_extruder_descent_rides_the_shared_engine(monkeypatch):
    # the E descent must be the same multi-start engine as the axis tune — a private
    # per-field walk re-created the measured toff x hend blind spot
    from chopper_autotune import extruder as ex
    from chopper_autotune import tmc
    from chopper_autotune.cli import build_parser
    captured = {}

    def fake_engine(driver, space, start, evaluate, rounds=2):
        captured.update(space=space, start=start, rounds=rounds)
        return tmc.Chopper(1, 2, 2, 12)

    monkeypatch.setattr(ex, 'multi_start_descent', fake_engine)
    space = tmc.Space.of(build_parser().parse_args(['extruder']))
    winner, cache = ex.descent(None, None, tmc.DRIVERS['2209'], 5.0, 170, tmc.Hearing(), None, space)
    assert captured['space'] == space and space.tpfd is None
    assert captured['start'] == tmc.KLIPPER_DEFAULT
    assert winner == tmc.Chopper(1, 2, 2, 12)


def test_extruder_plan_estimates_candidates_without_tpfd(stub_printer, capsys):
    from chopper_autotune.cli import build_parser
    stub_printer.settings = {'tmc2240 extruder': {}, 'extruder': {}}
    args = build_parser().parse_args(['extruder', '--dry-run', '--tbl', '2', '--toff', '3:4',
                                      '--hstrt', '4', '--hend', '0'])
    assert extruder_mod.extruder_tune(stub_printer.kl(), args) == 0
    assert 'about 2 candidates' in capsys.readouterr().out
    assert not stub_printer.log


def test_extruder_descent_measures_live_and_caches(monkeypatch):
    from chopper_autotune import extruder as ex
    from chopper_autotune.tmc import Range

    forced = tmc.Space(Range(2, 2), Range(3, 3), Range(4, 5), Range(0, 1))
    measured = []

    def fake_measure(hw, speed, min_temp):
        measured.append(speed)
        return 100.0, 0

    monkeypatch.setattr(ex, 'measure', fake_measure)

    class FakeKl:
        def gcode(self, script):
            pass

    class FakeScreen:
        def update(self, text, force=False, short=None):
            pass

    winner, cache = ex.descent(None, FakeKl(), ex.tmc.DRIVERS['2209'], 5.0, 170, tmc.Hearing(),
                               FakeScreen(), forced)
    assert winner in cache
    assert len(measured) == len(cache)          # every combo measured exactly once (cache)
    assert (winner.tbl, winner.toff) == (2, 3)  # stayed inside the forced ranges


def test_extruder_descent_never_measures_what_the_hearing_skips(monkeypatch):
    import re
    from types import SimpleNamespace

    from chopper_autotune import extruder as ex
    driver, hearing = tmc.DRIVERS['2209'], tmc.Hearing(limit_hz=33000, skip=True)
    sent, measured = [], []

    def fake_measure(hw, speed, min_temp):
        fields = dict(re.findall(r'FIELD=(\w+) VALUE=(\d+)', sent[-1]))
        measured.append(tmc.Chopper(*(int(fields[name]) for name in ('tbl', 'toff', 'hstrt', 'hend'))))
        return 100.0 + abs(measured[-1].toff - 5) * 10, 0     # quietest at an audible toff 5

    monkeypatch.setattr(ex, 'measure', fake_measure)
    winner, _ = ex.descent(None, SimpleNamespace(gcode=sent.append), driver, 5.0, 170, hearing,
                           SimpleNamespace(update=lambda text, force=False, short=None: None),
                           tmc.Space(tmc.Range(0, 3), tmc.Range(1, 8), tmc.Range(0, 7),
                                     tmc.Range(0, 15)))
    assert measured and not any(hearing.audible(combo, driver) for combo in measured)
    assert not hearing.audible(winner, driver)


def test_extruder_context_reads_tpfd_on_tpfd_drivers():
    settings = {'tmc2240 extruder': {'driver_tbl': 2, 'driver_toff': 3, 'driver_hstrt': 5,
                                     'driver_hend': 2, 'driver_tpfd': 4},
                'extruder': {'min_extrude_temp': 170}}
    driver, name, regs, _, _ = extruder_context(settings)
    assert name == '2240' and regs['tpfd'] == 4
    # explicit stock lines read as stock, so the demo guard can refuse honestly
    from chopper_autotune import tmc
    assert tmc.baseline_chopper(regs, default=driver.default) == driver.default


def test_extruder_stealth_resolved_live_before_the_force():
    from chopper_autotune import tmc
    from chopper_autotune.extruder import resolve_extruder_stealth

    class LiveKl:
        def gcode_output(self, script):
            assert script == 'DUMP_TMC STEPPER=extruder REGISTER=GCONF'
            return ['// GCONF:      0000000e en_pwm_mode=1']

        def settings(self):
            return {}
    driver = tmc.DRIVERS['2240']
    # no stealthchop_threshold line, yet en_pwm_mode=1 = stealthChop (autotune's doing)
    assert resolve_extruder_stealth(LiveKl(), driver, None) == ('en_pwm_mode', 0, 1)

    class DeafKl:
        def __init__(self, settings=None):
            self.config = settings or {}

        def gcode_output(self, script):
            return ['// ok']

        def settings(self):
            return self.config
    assert resolve_extruder_stealth(DeafKl(), driver, None) is None
    assert resolve_extruder_stealth(DeafKl(), driver, driver.spreadcycle_switch) == driver.spreadcycle_switch
    # unreadable: klipper_tmc_autotune's silent and autoswitch goals clear en_spreadcycle
    switch = driver.spreadcycle_switch
    for goal, configured, stealth in (('silent', None, switch), ('autoswitch', None, switch),
                                      ('performance', switch, None),
                                      ('auto', switch, switch)):     # the extruder: torque decides
        deaf = DeafKl({'autotune_tmc extruder': {'tuning_goal': goal}})
        assert resolve_extruder_stealth(deaf, driver, configured) == stealth, goal


def test_save_on_an_autotune_extruder_is_refused_before_the_heat_up(monkeypatch):
    from types import SimpleNamespace

    import pytest

    import chopper_autotune.extruder as extruder_mod
    from chopper_autotune.cli import build_parser
    scripts = []
    kl = SimpleNamespace(settings=lambda: {'tmc2209 extruder': {}, 'autotune_tmc extruder': {'motor': 'x'},
                                           'extruder': {}},
                         gcode=scripts.append)
    with pytest.raises(SystemExit, match=r'not saving \[tmc2209 extruder\]'):
        extruder_mod.extruder_tune(kl, build_parser().parse_args(['extruder', '--save']))
    assert scripts == []                                 # no M104: nothing heated
    # SAVE_LAST=1 persists nothing either
    from chopper_autotune import analyze
    from chopper_autotune.dataset import save_json
    state = {'driver': '2209', 'fields': {'tbl': 1, 'toff': 3, 'hstrt': 5, 'hend': 2}}
    save_json(extruder_mod.STATE, state)
    mk = SimpleNamespace(settings=kl.settings, accepted_commands=lambda: None, gcode=scripts.append,
                         list_config_files=lambda: [])
    monkeypatch.setattr(analyze, 'Moonraker', lambda url: mk)
    save_last = build_parser().parse_args(['extruder', '--save-last'])
    with pytest.raises(SystemExit, match=r'not saving \[tmc2209 extruder\]'):
        extruder_mod.extruder_tune(kl, save_last)
    # autotune gone since: a winner measured under it is still not saved
    save_json(extruder_mod.STATE, dict(state, autotune='silent'))
    mk.settings = lambda: {'tmc2209 extruder': {}, 'extruder': {}}
    with pytest.raises(SystemExit, match='measured under autotune; the log says what to do'):
        extruder_mod.extruder_tune(kl, save_last)
    assert 'RESTART' not in scripts


@pytest.mark.parametrize('fault', ['registers', 'heater', None])
def test_extruder_waits_for_cleanup_before_saving(fault, monkeypatch):
    from types import SimpleNamespace

    from chopper_autotune.cli import build_parser
    from chopper_autotune.collect import RunStopped
    from chopper_autotune.klippy import KlippyError

    original = tmc.DRIVERS['2209'].default
    restore = tmc.set_fields_script('extruder', original.fields())
    events = []

    def send(script):
        events.append(script)
        if (fault == 'registers' and script == restore and extruder_mod.heat_script(0) in events
                or fault == 'heater' and script == extruder_mod.heat_script(0)):
            raise KlippyError('write refused')

    kl = SimpleNamespace(settings=lambda: {'tmc2209 extruder': {}, 'extruder': {}},
                         is_printing=lambda: False, gcode=send, gcode_output=lambda script: [],
                         subscribe_accel=lambda chip: None)
    monkeypatch.setattr('chopper_autotune.extruder.wait_for_heat', lambda *args: None)
    monkeypatch.setattr('chopper_autotune.extruder.check_live', lambda *args: None)
    kl.request = lambda *args: {'status': {'extruder': {'target': 0}}}
    monkeypatch.setattr(extruder_mod, 'extruder_hardware', lambda kl, axis: SimpleNamespace(
        accel_chip='adxl345', display=False))
    winner = tmc.Chopper(1, 4, 3, 5)
    monkeypatch.setattr(extruder_mod, 'descent', lambda *args, **kwargs: (winner, {winner: 100.}))
    monkeypatch.setattr(extruder_mod, 'measure', lambda *args: (100. if events[-1] == restore else 50., 0))
    monkeypatch.setattr('chopper_autotune.moonraker.Moonraker', lambda url: kl)
    monkeypatch.setattr('chopper_autotune.analyze._persist', lambda *args: events.append('saved'))
    args = build_parser().parse_args(['extruder', '--speed', '5', '--yes', '--save'])
    if fault:
        with pytest.raises(RunStopped, match='write refused'):
            extruder_mod.extruder_tune(kl, args)
        assert 'saved' not in events and extruder_mod.load_winner_state() is None
    else:
        assert extruder_mod.extruder_tune(kl, args) == 0
        assert events[-1] == 'saved'
    off = 'SET_STEPPER_ENABLE STEPPER=extruder ENABLE=0'
    assert events.index(restore, events.index(extruder_mod.heat_script(0))) < events.index(off)


def test_autotunes_extruder_is_read_live_and_its_spreadcycle_kept():
    from types import SimpleNamespace

    from chopper_autotune import tmc
    from chopper_autotune.extruder import autotune_extruder_baseline, resolve_extruder_stealth
    driver = tmc.DRIVERS['2240']
    answers = {'GCONF': '// GCONF: 00000000', 'CHOPCONF': '// CHOPCONF: 14410153 toff=3 hstrt=5 hend=2 tbl=2 tpfd=4'}
    kl = SimpleNamespace(settings=lambda: {'autotune_tmc extruder': {'tuning_goal': 'performance'}},
                         gcode_output=lambda script: [answers[script.rsplit('=', 1)[1]]])
    # en_pwm_mode clear = spreadCycle, autotune's doing: no stealthChop at the end
    assert resolve_extruder_stealth(kl, driver, driver.spreadcycle_switch) is None
    assert autotune_extruder_baseline(kl, driver, {'tbl': 1}) == {
        'tbl': 2, 'toff': 3, 'hstrt': 5, 'hend': 2, 'tpfd': 4}
    plain = SimpleNamespace(settings=lambda: {}, gcode_output=lambda script: [answers['GCONF']])
    answers['CHOPCONF'] = '// ok'
    with pytest.raises(SystemExit, match='extruder'):
        autotune_extruder_baseline(kl, driver, {'tbl': 1})
    assert resolve_extruder_stealth(plain, driver, driver.spreadcycle_switch) == driver.spreadcycle_switch
    assert autotune_extruder_baseline(plain, driver, {'tbl': 1}) == {'tbl': 1}


def test_an_early_stop_does_not_write_untouched_registers(monkeypatch):
    # a heat target above max_temp fails before wake_stepper: without the enable first, the register
    # write energizes a driver without an enable pin that Klipper counts as off
    from types import SimpleNamespace

    import pytest

    import chopper_autotune.extruder as extruder_mod
    from chopper_autotune.klippy import KlippyError
    sent = []

    def gcode(script):
        sent.append(script)
        if script == 'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=260':
            raise KlippyError("gcode/script failed: Requested temperature (260.0) out of range")
    kl = SimpleNamespace(settings=lambda: {'tmc2209 extruder': {'driver_toff': 3}, 'extruder': {}},
                         gcode=gcode, subscribe_accel=lambda chip: None)
    monkeypatch.setattr('chopper_autotune.extruder.wait_for_heat', lambda *args: None)
    monkeypatch.setattr('chopper_autotune.extruder.check_live', lambda *args: None)
    kl.request = lambda *args: {'status': {'extruder': {'target': 0}}}
    monkeypatch.setattr(extruder_mod, 'extruder_hardware', lambda kl, axis: SimpleNamespace(
        accel_chip='adxl345', display=True))
    monkeypatch.setattr(extruder_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(extruder_mod, 'Screen', lambda kl, display: SimpleNamespace(
        update=lambda *a, **k: None, final=lambda *a: None))
    from chopper_autotune.cli import build_parser
    args = build_parser().parse_args(['extruder', '--temp', '260', '--min-speed', '3',
                                      '--max-speed', '8', '--yes'])
    with pytest.raises(KlippyError):
        extruder_mod.extruder_tune(kl, args)
    assert not any(s.startswith('SET_TMC_FIELD') for s in sent)
    assert 'SET_STEPPER_ENABLE STEPPER=extruder ENABLE=1' not in sent
    # M104 heats the ACTIVE extruder: another hotend on an IDEX or a toolchanger
    assert 'SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0' in sent
    assert not [script for script in sent if script.startswith('M104')]


@pytest.mark.parametrize('tuned, said, shown', [
    (800., 'Extruder, defaults 1000 -> tuned 800: 1.25x less vibration', 'E 1.25x less vib'),
    # two decimals would make 'E 12.50x less vib', a character past the display
    (80., 'Extruder, defaults 1000 -> tuned 80: 12.50x less vibration', 'E 12.5x less vib'),
    (1020., 'Extruder, defaults 1000 -> tuned 1020: 1.02x more vibration', 'E 1.02x more vib')],
    ids=['less', '12.5x less', 'more'])
def test_the_show_ends_with_both_vibrations_and_the_gain_as_the_demo_of_a_motor_does(
        tuned, said, shown, monkeypatch):
    from types import SimpleNamespace
    sent = []
    kl = SimpleNamespace(settings=lambda: {}, gcode=sent.append, gcode_output=lambda script: [],
                         subscribe_accel=lambda chip: None)
    monkeypatch.setattr('chopper_autotune.extruder.wait_for_heat', lambda *args: None)
    monkeypatch.setattr('chopper_autotune.extruder.check_live', lambda *args: None)
    kl.request = lambda *args: {'status': {'extruder': {'target': 0}}}
    monkeypatch.setattr(extruder_mod, 'extruder_hardware', lambda kl, axis: SimpleNamespace(
        accel_chip='adxl345', display=True))
    played = iter([1000., tuned, tuned, 1000.])            # DEFAULTS first, then TUNED first
    monkeypatch.setattr(extruder_mod, 'measure', lambda hw, speed, min_temp: (next(played), 0))
    assert extruder_mod.extruder_show(kl, 5.0, tmc.DRIVERS['2209'],
                                      {'tbl': 1, 'toff': 4, 'hstrt': 2, 'hend': 3}, None,
                                      200.0, 170) == 0
    assert 'M118 ' + said in sent and 'M117 ' + shown in sent


@pytest.mark.parametrize('argv, said', [([], 5.0), (['--speed', '7.5'], 7.5)], ids=['default', 'SPEED='])
def test_the_demo_says_the_filament_speed_it_plays_at(argv, said, monkeypatch, capsys):
    from types import SimpleNamespace

    from chopper_autotune.cli import build_parser
    kl = SimpleNamespace(settings=lambda: {'tmc2209 extruder': {'driver_toff': 4}, 'extruder': {}},
                         gcode=lambda script: None, gcode_output=lambda script: [],
                         subscribe_accel=lambda chip: None)
    monkeypatch.setattr('chopper_autotune.extruder.wait_for_heat', lambda *args: None)
    monkeypatch.setattr('chopper_autotune.extruder.check_live', lambda *args: None)
    kl.request = lambda *args: {'status': {'extruder': {'target': 0}}}
    monkeypatch.setattr(extruder_mod, 'extruder_hardware', lambda kl, axis: SimpleNamespace(
        accel_chip='adxl345', display=True))
    monkeypatch.setattr(extruder_mod, 'refuse_if_printing', lambda kl: None)
    monkeypatch.setattr(extruder_mod, 'Screen', lambda kl, display: SimpleNamespace(
        update=lambda *a, **k: None, final=lambda *a: None))
    played = []

    def play(hw, speed, min_temp):
        played.append(speed)
        return 1000., 0

    monkeypatch.setattr(extruder_mod, 'measure', play)
    args = build_parser().parse_args(['extruder', '--demo', '--yes'] + argv)
    assert extruder_mod.extruder_tune(kl, args) == 0
    assert 'saved registers at %g mm/s of filament.' % said in capsys.readouterr().out
    assert played == [said] * 4


@pytest.mark.parametrize('change', ['tie', 'one worse', 'too close', 'click', 'missing', 'outside grid'])
def test_extruder_only_changes_for_consistent_improvement(change):
    driver = tmc.DRIVERS['2209']
    current = tmc.Chopper(3, 5, 6, 0)
    trial = dict(fields=driver.default.fields(), candidate=True, magnitudes=[80.] * 4, clicks=[0] * 4)
    reference = dict(fields=current.fields(), candidate=False, magnitudes=[100.] * 4, clicks=[0] * 4)
    trials = [reference, trial]
    assert extruder_mod.select_winner(trials, current, driver, tmc.Hearing()) == driver.default
    if change == 'tie':
        trial['magnitudes'] = [100.] * 4
    elif change == 'one worse':
        trial['magnitudes'][1] = 101.
    elif change == 'too close':
        trial['magnitudes'] = [99.99] * 4
    elif change == 'click':
        trial['magnitudes'][2] = 10.
        trial['clicks'][2] = 1
    elif change == 'missing':
        trial['magnitudes'].pop()
    else:
        trial['candidate'] = False
    assert extruder_mod.select_winner(trials, current, driver, tmc.Hearing()) == current


def test_extruder_interleaves_finalists_and_references_without_repeating_stock(monkeypatch):
    from types import SimpleNamespace
    driver = tmc.DRIVERS['2209']
    old = tmc.Chopper(3, 5, 6, 0)
    best = tmc.Chopper(2, 4, 5, 0)
    sent = []
    order = [tmc.set_fields_script('extruder', combo.fields()) for combo in [old, driver.default, best]]
    monkeypatch.setattr(extruder_mod, 'measure', lambda *args: (100., 0))
    extruder_mod.compare(None, SimpleNamespace(gcode=sent.append), driver, 5., 170, tmc.Hearing(), old,
                         {best: 70., driver.default: 80.})
    assert sent == (order + order[::-1]) * 2
