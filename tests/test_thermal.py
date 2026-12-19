"""The thermal guard (#133): a TMC2240 warned of over-temperature twice, then shut itself
down 4 s later (GSTAT drv_err), taking Klipper with it. Runs now stop on the warning."""
from types import SimpleNamespace

import pytest

import chopper_autotune.collect as collect_mod
from chopper_autotune import tmc
from chopper_autotune.cli import build_parser
from chopper_autotune.collect import (DriverTooHot, Hardware, ThermalGuard, make_parker,
                                      rehome_unless_hot, run_restore)
from conftest import motion_status

SETTINGS = {'stepper_x': {}, 'stepper_y': {},
            'tmc2240 stepper_x': {'driver_slope_control': 3, 'run_current': 1.2},
            'tmc2240 stepper_y': {'driver_slope_control': 3, 'run_current': 1.2},
            'tmc2209 extruder': {}}
HOT_X = {'tmc2240 stepper_x': {'drv_status': {'otpw': 1, 'stst': 1, 'cs_actual': 31}}}


@pytest.fixture(autouse=True)
def no_poll_wait(monkeypatch):
    monkeypatch.setattr(collect_mod, 'PREFLIGHT_SEC', 0)


class StatusKl:
    """Keeps the pushed driver status (status_map) and records G-code."""
    path = '<sock>'
    overflows = 0

    def __init__(self, status=None, settings=SETTINGS):
        self.status_map = status or {}
        self._settings = settings
        self.queries = []
        self.scripts = []
        self.amps = {}

    def subscribe_status(self, objects):
        self.queries.append(objects)

    def status(self):
        # the live copy Klipper keeps pushing: whatever the driver reports right now
        return {name: dict(self.status_map.get(name, {})) for name in self.queries[-1]}

    def settings(self):
        return self._settings

    def absolute_coordinates(self):
        return True

    def stepper_states(self):
        return {'stepper_x': True, 'stepper_y': True, 'stepper_z': True, 'extruder': False}

    def homed_axes(self):
        return 'xyz'

    def gcode(self, script):
        self.scripts.append(script)
        if script.startswith('SET_TMC_CURRENT'):
            _, motor, amps = script.split()
            self.amps[motor[-1]] = float(amps.split('=')[1])

    def request(self, method, params=None):
        from chopper_autotune.current import expected_current
        if any('run_current' in (fields or []) for fields in params['objects'].values()):
            status = {}
            for name in params['objects']:
                value = expected_current('2240', self._settings[name], self.amps.get(name[-1]))
                status[name] = {'run_current': value}
            return {'status': status}
        status = motion_status()
        status['toolhead'].update(max_velocity=500.0, max_accel=3000.0, minimum_cruise_ratio=0.5)
        status['gcode_move']['speed_factor'] = 1.0
        return {'status': status}

    def gcode_output(self, script):
        if 'REGISTER=GCONF' in script:
            return ['GCONF: 00000004 en_spreadcycle=1']
        if script in ('DUMP_TMC STEPPER=stepper_x REGISTER=CHOPCONF',
                      'DUMP_TMC STEPPER=stepper_y REGISTER=CHOPCONF'):
            return ['// CHOPCONF: 00400053 toff=3 hstrt=5 tpfd=4']
        return []

    def subscribe_accel(self, chip):
        pass

    def object_list(self):
        return []

    def is_printing(self):
        return False


def gantry_released(script: str, cycle: bool = False) -> bool:
    """X/Y off (after an on-off cycle when asked), Z left holding: no M18, no G28."""
    off = ['SET_STEPPER_ENABLE STEPPER="%s" ENABLE=0' % name for name in ('stepper_x', 'stepper_y')]
    cycled = ['SET_STEPPER_ENABLE STEPPER="%s" ENABLE=1\n%s' % (name, line)
              for name, line in zip(('stepper_x', 'stepper_y'), off)]
    return (all(line in script for line in (cycled if cycle else off))
            and 'M18' not in script and 'G28' not in script
            and 'STEPPER="stepper_z" ENABLE=0' not in script)


def moved(kl):
    return [line for script in kl.scripts for line in script.splitlines()
            if line.lstrip().startswith(('G28', 'G1', 'G0', 'FORCE_MOVE'))]


def test_quiet_drivers_pass_and_only_xy_drivers_are_asked():
    kl = StatusKl({'tmc2240 stepper_x': {'drv_status': {'stst': 1}, 'temperature': 58.0},
                   'tmc2240 stepper_y': {'drv_status': None, 'temperature': None}})   # motor off
    ThermalGuard(kl, SETTINGS).check()
    assert set(kl.queries[0]) == {'tmc2240 stepper_x', 'tmc2240 stepper_y'}


@pytest.mark.parametrize('status, why', [
    ({'drv_status': {'otpw': 1, 'stst': 1, 'cs_actual': 31}}, 'otpw'),     # the #133 log line
    ({'drv_status': {'t120': 1}}, 't120'),                                 # TMC2209 flags
    ({'drv_status': {}, 'temperature': 112.4}, '112 C'),                   # TMC2240 die sensor
])
def test_an_over_temperature_warning_stops_the_run(status, why):
    kl = StatusKl({'tmc2240 stepper_y': status})
    with pytest.raises(DriverTooHot, match='tmc2240 stepper_y overheating \\(%s\\)' % why):
        ThermalGuard(kl, SETTINGS).check()


def test_the_stop_message_fits_the_display_with_its_advice():
    # announce_failure shows '<command> FAILED: <message>' cut at 120 characters
    settings = dict(SETTINGS, **{'tmc2240 stepper_x': {}})              # stock slope_control
    with pytest.raises(DriverTooHot) as stop:
        ThermalGuard(StatusKl(HOT_X, settings), settings).check()
    shown = ('envelope FAILED: %s' % stop.value.code)[:120]
    assert 'motors off' in shown and 'driver_SLOPE_CONTROL: 3' in shown and '#133' in shown


def test_no_driver_sections_means_no_query():
    kl = StatusKl(settings={'stepper_x': {}, 'stepper_y': {}})
    guard = ThermalGuard(kl, kl.settings())
    guard.preflight()
    guard.check()
    assert kl.queries == [] and kl.scripts == []


def test_preflight_refuses_a_driver_still_hot_before_any_move():
    # off motors publish no status: the preflight enables them (no motion) and asks
    kl = StatusKl(HOT_X)
    with pytest.raises(DriverTooHot):
        ThermalGuard(kl, SETTINGS).preflight()
    assert kl.scripts[0] == ('SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1\n'
                             'SET_STEPPER_ENABLE STEPPER=stepper_y ENABLE=1')
    assert gantry_released(kl.scripts[-1]) and moved(kl) == []


def test_every_move_is_checked_before_it_starts_and_before_a_re_home():
    kl = StatusKl(HOT_X)
    before_move = make_parker(kl, SimpleNamespace(center=(60.0, 60.0), axis_span=120.0))
    with pytest.raises(DriverTooHot):
        before_move(1, 60.0)                    # 60 > headroom 50: this move needs a re-home
    assert moved(kl) == []


def test_a_thermal_stop_releases_the_gantry_instead_of_re_homing():
    # X/Y off and their homing forgotten (FORCE_MOVE left the head elsewhere); Z keeps
    # holding and its homing, so the next run needs no full G28 on a z_hop printer; the
    # on-off cycle catches a driver a register restore re-energized behind Klipper's back
    kl = StatusKl()
    with pytest.raises(DriverTooHot):
        try:
            raise DriverTooHot('hot')
        finally:
            run_restore(lambda: rehome_unless_hot(kl))
    assert len(kl.scripts) == 1 and gantry_released(kl.scripts[0], cycle=True)
    kl.scripts.clear()
    rehome_unless_hot(kl)                        # any other ending re-homes as before
    assert kl.scripts == ['G28 X Y']


@pytest.mark.parametrize('extra, advised', [
    ({}, True),                                                    # stock slope 0, no autotune
    ({'autotune_tmc stepper_x': {}, 'autotune_tmc stepper_y': {}}, False),
])
def test_a_tmc2240_on_the_hottest_slope_gets_advice(extra, advised, capsys):
    settings = dict(SETTINGS, **{'tmc2240 stepper_x': {'driver_slope_control': 0},
                                 'tmc2240 stepper_y': {}}, **extra)
    guard = ThermalGuard(StatusKl(settings=settings), settings)
    assert bool(guard.slow) is advised
    assert ('driver_SLOPE_CONTROL: 3' in capsys.readouterr().out) is advised


def hardware(kl, stepper='stepper_x'):
    return Hardware(kl=kl, stepper=stepper, driver=tmc.DRIVERS['2240'], accel_chip='adxl345',
                    kinematics='corexy', axis_span=260, center=(130, 130), max_accel=10000,
                    baseline={'tbl': 0, 'toff': 3, 'hstrt': 5, 'hend': 0})


def test_current_checks_inside_a_rung_and_ends_with_the_motors_off(monkeypatch):
    # a rung is 15-30 s of load: the check runs before every stroke pair, not once per rung
    import chopper_autotune.current as cur
    kl = StatusKl()
    monkeypatch.setattr(cur, 'detect_hardware', lambda kl_, axis, accel=False: hardware(kl_))
    monkeypatch.setattr(cur, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    strokes = []
    real_gcode = kl.gcode

    def gcode(script):
        real_gcode(script)
        if script.count('\nG1 ') == 1 and script.startswith('G1 '):
            strokes.append(script)
            if len(strokes) == 3:                # the driver warns in the middle of the rung
                kl.status_map = HOT_X
    kl.gcode = gcode
    with pytest.raises(DriverTooHot):
        cur.current_tune(kl, build_parser().parse_args(['current', '--motor', 'a', '--yes']))
    assert len(strokes) == 3                     # stopped at the next stroke pair
    assert gantry_released(kl.scripts[-1], cycle=True)
    assert_cruise_ratio_lifted_and_put_back(kl.scripts)
    # the exact current goes back, not a rounded one: 0.566 A as 0.57 set another IRUN
    currents = [script for script in kl.scripts if script.startswith('SET_TMC_CURRENT')]
    assert currents[-1] == 'SET_TMC_CURRENT STEPPER=stepper_x CURRENT=1.2'


def assert_cruise_ratio_lifted_and_put_back(scripts):
    """The strokes brake as hard as they accelerate, and the configured ratio comes back
    even after a stop."""
    lifted = scripts.index('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=0')
    first_stroke = next(i for i, script in enumerate(scripts) if script.count('\nG1 ') == 1)
    assert lifted < first_stroke < scripts.index('SET_VELOCITY_LIMIT MINIMUM_CRUISE_RATIO=0.5')


def test_envelope_lifts_the_cruise_ratio_and_puts_it_back_after_a_stop(monkeypatch):
    import chopper_autotune.envelope as env
    kl = StatusKl()
    monkeypatch.setattr(env, 'detect_hardware', lambda kl_, axis, accel=False: hardware(kl_))
    monkeypatch.setattr(env, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    real_gcode = kl.gcode
    strokes = []

    def gcode(script):
        real_gcode(script)
        if script.count('\nG1 ') == 1 and script.startswith('G1 '):
            strokes.append(script)
            if len(strokes) == 4:                # the driver warns within the speed ladder
                kl.status_map = HOT_X
    kl.gcode = gcode
    with pytest.raises(DriverTooHot):
        env.envelope(kl, build_parser().parse_args(['envelope', '--motor', 'a', '--yes']))
    assert_cruise_ratio_lifted_and_put_back(kl.scripts)


def test_envelope_runs_only_the_rungs_its_strokes_reach(tmp_path, monkeypatch, capsys):
    # cartesian at 1000 mm/s2: a 50 mm stroke peaks at 224 mm/s, the ladder stops at 200
    import re

    import chopper_autotune.envelope as env
    kl = StatusKl()
    monkeypatch.setattr(env, 'detect_hardware', lambda kl_, axis, accel=False: Hardware(
        kl=kl_, stepper='stepper_x', driver=tmc.DRIVERS['2240'], accel_chip='adxl345',
        kinematics='cartesian', axis_span=400, center=(200, 200), max_accel=1000, baseline={}))
    monkeypatch.setattr(env, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    monkeypatch.setattr(env, 'STATE', str(tmp_path / 'envelope.json'))
    env.envelope(kl, build_parser().parse_args(['envelope', '--motor', 'a', '--yes']))
    feeds = {float(feed) / 60 for script in kl.scripts if script.count('\nG1 ') == 1
             for feed in re.findall(r' F(\d+)', script)}
    assert max(feeds) == 200 and 'the speed ladder stops at 200 mm/s' in capsys.readouterr().out


@pytest.mark.parametrize('skip_at, untested', [
    (None, ['A', 'B']),         # no skip, both ladders stop at 250: the test ran out
    (250, None),                # motor A skipped at 250: a measured limit, not a gap
])
def test_the_envelope_calls_a_short_ladder_untested_only_without_a_skip(tmp_path, monkeypatch,
                                                                        capsys, skip_at, untested):
    import json

    import chopper_autotune.envelope as env
    kl = StatusKl()
    request = kl.request

    def limited(method, params=None):
        reply = request(method, params)
        if 'toolhead' in reply['status']:
            reply['status']['toolhead']['max_velocity'] = 200.0
        return reply
    kl.request = limited
    monkeypatch.setattr(env, 'detect_hardware', lambda kl_, axis, accel=False: hardware(kl_))
    burst = {}

    def stress_burst(kl_, board, motor, vec, speed, accel, span, check, per_axis):
        burst.update(motor=motor, speed=speed, accel=accel)
    monkeypatch.setattr(env, 'stress_burst', stress_burst)
    monkeypatch.setattr(env, 'Referee', lambda *a: SimpleNamespace(
        calibrate=lambda: None, slipped=lambda: 2.0 if skip_at and burst['motor'] == 'x'
        and burst['accel'] == 10000 and burst['speed'] >= skip_at else 0.0))
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    monkeypatch.setattr(env, 'STATE', str(tmp_path / 'envelope.json'))
    env.envelope(kl, build_parser().parse_args(['envelope', '--yes']))
    with open(tmp_path / 'envelope.json') as state:
        assert json.load(state)['recommend'].get('untested') == untested
    out = capsys.readouterr().out
    assert ('untested above' in out) is bool(untested)


def test_a_stop_after_a_motor_of_the_envelope_is_not_swallowed(tmp_path, monkeypatch):
    # run_restore swallows a second Stop on the way back: after a motor that finished, the
    # accel restore is a plain command, and a Stop landing there ends the run
    import chopper_autotune.envelope as env
    kl = StatusKl()
    monkeypatch.setattr(env, 'detect_hardware',
                        lambda kl_, axis, accel=False: hardware(kl_, 'stepper_' + axis))
    monkeypatch.setattr(env, 'stress_burst', lambda *a, **k: None)
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    exits = []
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: exits.append(hw.stepper))
    monkeypatch.setattr(env, 'STATE', str(tmp_path / 'envelope.json'))
    real_gcode, motors = kl.gcode, []

    def gcode(script):
        real_gcode(script)
        if script == 'M204 S3000.0' and not motors:
            motors.append('A')
            raise SystemExit(143)                   # CHOPPER_STOP right after motor A
    kl.gcode = gcode
    referees = []
    monkeypatch.setattr(env, 'Referee', lambda *a: referees.append(a) or SimpleNamespace(
        calibrate=lambda: None, slipped=lambda: 0.0))
    with pytest.raises(SystemExit) as stop:
        env.envelope(kl, build_parser().parse_args(['envelope', '--yes']))
    assert stop.value.code == 143 and len(referees) == 1       # motor B never started
    assert exits == ['stepper_x']                               # motor A's mode came back


@pytest.mark.parametrize('fault', ['current-write-error', 'stop', 'z-lost'])
def test_an_interrupted_current_restore_saves_nothing(tmp_path, monkeypatch, fault):
    import chopper_autotune.analyze as analyze_mod
    import chopper_autotune.current as cur
    kl = StatusKl()
    monkeypatch.setattr(cur, 'detect_hardware', lambda kl_, axis, accel=False: hardware(kl_))
    monkeypatch.setattr(cur, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    monkeypatch.setattr(cur, 'STATE', str(tmp_path / 'current.json'))
    saved = []
    monkeypatch.setattr(analyze_mod, 'run_save_currents', lambda mk, items, *rest: saved.append(items))
    if fault == 'z-lost':
        kl._settings = dict(SETTINGS, safe_z_home={'z_hop': 10})
        kl.homed_axes = lambda: '' if 'M204 S3000.0' in kl.scripts else 'xyz'
    real_gcode = kl.gcode

    def gcode(script):
        real_gcode(script)
        if fault == 'stop' and script == 'M204 S3000.0':
            raise SystemExit(143)
        if fault == 'current-write-error' and script.startswith('SET_TMC_CURRENT'):
            raise collect_mod.KlippyError('current write failed')
    kl.gcode = gcode
    monkeypatch.setattr(cur, 'run_rung', lambda *args: None)
    with pytest.raises(SystemExit) as error:
        cur.current_tune(kl, build_parser().parse_args(['current', '--motor', 'a', '--yes',
                                                        '--save']))
    assert saved == [] and not (tmp_path / 'current.json').exists()
    if fault == 'stop':
        assert error.value.code == 143
    elif fault == 'current-write-error':
        assert 'current write failed' in str(error.value)
    else:
        assert 'Z not homed' in str(error.value)
    assert 'M204 S3000.0' in kl.scripts
    assert 'G28 X Y' not in kl.scripts
    assert gantry_released(kl.scripts[-1], cycle=True)


def test_find_speed_ends_with_the_motors_off_after_a_thermal_stop(tmp_path, monkeypatch):
    import chopper_autotune.find_speed as fs
    kl = StatusKl()
    monkeypatch.setattr(fs, 'detect_hardware', lambda kl_, axis: hardware(kl_))
    monkeypatch.setattr(fs, 'measure_baseline', lambda hw_, ds, args, done: None)

    def move(hw_, ds, args, record, speed, cruise, travel, direction, accel, before):
        kl.status_map = HOT_X                        # the driver heats up during the scan
        before(direction, travel)
    monkeypatch.setattr(fs, 'measure_move', move)
    args = build_parser().parse_args(['find-speed', '--motor', 'a', '--yes', '--min-speed', '58',
                                      '--max-speed', '58', '--dataset', str(tmp_path / 'ds'),
                                      '--no-raw'])
    with pytest.raises(DriverTooHot):
        fs.scan(kl, args)
    assert gantry_released(kl.scripts[-1], cycle=True)


def test_envelope_bursts_are_checked_between_passes():
    from chopper_autotune.envelope import stress_burst
    kl = StatusKl()
    checks = []
    board = SimpleNamespace(center=(130.0, 130.0))
    stress_burst(kl, board, 'x', (1.0, 1.0), 100.0, 5000.0, 20.0, lambda: checks.append(1))
    passes = [s for s in kl.scripts if s.startswith('G1 ') and s.count('\nG1 ') == 1]
    assert len(checks) == len(passes) + 1        # before the approach and before every pass


def test_the_demo_show_checks_before_every_sweep_stroke():
    from chopper_autotune.demo import _sweep
    checks = []
    board = SimpleNamespace(kinematics='corexy', center=(130.0, 130.0), kl=StatusKl())
    args = SimpleNamespace(repeats=1)
    with pytest.raises(DriverTooHot):
        def check():
            checks.append(1)
            if len(checks) == 2:
                raise DriverTooHot('hot')
        _sweep(board, {'x': 58, 'y': 34}, 1000, 100.0, args, check)
    assert len(checks) == 2                      # the approach, then the first stroke


def test_demo_does_not_skip_to_the_next_motor_after_a_thermal_stop(monkeypatch):
    from chopper_autotune import demo as demo_module
    played = []

    def hot(kl, args):
        played.append(args.axis)
        raise DriverTooHot('hot')
    kl = type('K', (), {'connect': lambda self: self, 'close': lambda self: None,
                        'settings': lambda self: {}})()
    monkeypatch.setattr(demo_module, 'find_socket', lambda socket: 'sock')
    monkeypatch.setattr(demo_module, 'Klippy', lambda path: kl)
    monkeypatch.setattr(demo_module, 'demo', hot)
    with pytest.raises(DriverTooHot):
        # a dry run: no driver read before the motors, which demo() fakes
        demo_module.run_demo(build_parser().parse_args(['demo', '--report', '--dry-run']))
    assert played == ['x']


def test_an_impossible_die_temperature_is_no_reading(capsys):
    # #133: with autotune on, ADC_TEMP read 0, which Klipper turns into -265 C
    kl = StatusKl({'tmc2240 stepper_x': {'temperature': -264.7, 'drv_status': {}}})
    guard = ThermalGuard(kl, SETTINGS)
    guard.check()
    guard.check()
    assert capsys.readouterr().out.count('cannot have: the guard watches its flags only') == 1
    kl.status_map['tmc2240 stepper_x']['drv_status'] = {'otpw': 1}   # the flags still count
    with pytest.raises(DriverTooHot):
        guard.check()


def test_the_limit_leaves_a_margin_below_the_shutdowns_of_133():
    # the drivers there shut down at an average die temperature of 111.7 C and above
    assert collect_mod.THERMAL_LIMIT_C <= 100
    kl = StatusKl({'tmc2240 stepper_y': {'temperature': 101.0, 'drv_status': {}}})
    with pytest.raises(DriverTooHot, match='stepper_y overheating'):
        ThermalGuard(kl, SETTINGS).check()


def test_a_tmc2240_without_hold_current_is_named(capsys):
    settings = dict(SETTINGS, **{'tmc2240 stepper_y': {'driver_slope_control': 3, 'run_current': 2.0,
                                                       'hold_current': 1.0}})
    ThermalGuard(StatusKl(settings=settings), settings)
    note = [line for line in capsys.readouterr().out.split('\n') if 'full run_current' in line]
    assert note and 'tmc2240 stepper_x' in note[0] and 'stepper_y' not in note[0]
    assert 'cool the drivers' in note[0] and 'not below' not in note[0]   # not "lower hold_current"


def test_capture_checks_before_a_move_script_and_each_second_of_a_dwell():
    from chopper_autotune.collect import capture_stream
    calls = []
    kl = SimpleNamespace(gcode=lambda script: calls.append(script), print_time=lambda: 10.0,
                         wait_for_sample=lambda t: None,
                         samples_between=lambda a, b: [[a + i * 0.001, 0, 0, 0] for i in range(4000)])
    hw = SimpleNamespace(kl=kl)
    capture_stream(hw, 'G4 P2500', 2.3, lambda: calls.append('check'))
    assert calls == ['M400', 'check', 'G4 P1000\nM400', 'check', 'G4 P1000\nM400',
                     'check', 'G4 P500\nM400']
    calls.clear()
    capture_stream(hw, 'FORCE_MOVE STEPPER=stepper_x DISTANCE=10 VELOCITY=50', 0.2,
                   lambda: calls.append('check'))
    assert calls == ['M400', 'check', 'FORCE_MOVE STEPPER=stepper_x DISTANCE=10 VELOCITY=50\nM400']


def test_a_run_stops_at_the_first_move_after_klipper_shut_down():
    # #133: the old run retried 95 moves against a Klipper in shutdown
    from chopper_autotune.collect import KlipperShutdown, measure_move
    from chopper_autotune.klippy import KlippyError
    attempts = []
    shutdown = KlippyError("gcode/script failed: TMC 'stepper_x' reports error: GSTAT:      "
                           "00000002 drv_err=1(ErrorShutdown!)\nOnce the underlying issue is "
                           "corrected, use the\n\"FIRMWARE_RESTART\" command\nPrinter is shutdown")

    def before_move(direction, travel):
        attempts.append(direction)
        raise shutdown
    hw = SimpleNamespace(stepper='stepper_x', kl=None)
    args = SimpleNamespace(csv=False, trim=0.1, raw=False)
    ds = SimpleNamespace(append=lambda record: pytest.fail('no record after a shutdown'))
    with pytest.raises(KlipperShutdown, match=r"Klipper shut down \(TMC 'stepper_x' reports error: "
                                              r"GSTAT: 00000002 drv_err=1\(ErrorShutdown!\)\)"):
        measure_move(hw, ds, args, {'id': 'v026_i0_rev'}, 26.0, 1.0, 50.0, -1, 1000.0, before_move)
    assert attempts == [-1]                                  # no second attempt


def test_disconnection_at_the_first_move_stops_the_run_without_a_retry():
    import socket
    from chopper_autotune.collect import RunStopped, measure_move
    from chopper_autotune.klippy import Klippy
    client, server = socket.socketpair()
    server.close()
    kl = Klippy('<test>')
    kl.sock = client
    attempts = []

    def move(direction, travel):
        attempts.append(direction)
        kl.gcode('G1 X10')

    move.failed = lambda error: pytest.fail('must not prepare a retry after a broken connection')
    try:
        with pytest.raises(RunStopped, match='connection closed'):
            measure_move(None, None, None, {}, 26., 1., 50., -1, 1000., move)
        assert attempts == [-1]
    finally:
        kl.close()


def test_a_capture_that_stalls_in_a_shutdown_names_the_cause():
    # a shutdown lets the running M400 return, then the stream just stops
    from chopper_autotune.collect import KlipperShutdown, capture_stream
    from chopper_autotune.klippy import KlippyError

    def stalled(t):
        raise KlippyError('accelerometer stream stalled, no samples past %.3f' % t)
    state = {'state': 'shutdown', 'state_message': "TMC 'stepper_x' reports error: GSTAT: "
             "00000002 drv_err=1(ErrorShutdown!)\nOnce the underlying issue is corrected, use "
             "the \"FIRMWARE_RESTART\" command to reset the firmware"}
    kl = SimpleNamespace(gcode=lambda script: None, print_time=lambda: 10.0,
                         wait_for_sample=stalled, info=lambda: state)
    with pytest.raises(KlipperShutdown, match=r"\(TMC 'stepper_x' reports error: GSTAT: 00000002 "
                                              r"drv_err=1\(ErrorShutdown!\)\)"):
        capture_stream(SimpleNamespace(kl=kl), 'G4 P2000', 1.8, lambda: None)
    # a stall on a ready Klipper stays what it is
    state = {'state': 'ready', 'state_message': 'Printer is ready'}
    with pytest.raises(KlippyError, match='stream stalled'):
        capture_stream(SimpleNamespace(kl=kl), 'G4 P2000', 1.8, lambda: None)


def test_the_demo_show_stops_at_the_first_stroke_after_klipper_shut_down(monkeypatch):
    import chopper_autotune.demo as demo_mod
    from chopper_autotune.collect import KlipperShutdown
    from chopper_autotune.klippy import KlippyError
    strokes = []

    def capture(board, move, duration):
        strokes.append(move)
        raise KlippyError("gcode/script failed: TMC 'stepper_x' reports error: GSTAT: 00000002 "
                          "drv_err=1(ErrorShutdown!)\nPrinter is shutdown")
    monkeypatch.setattr(demo_mod, 'capture_stream', capture)
    board = SimpleNamespace(kinematics='corexy', center=(130.0, 130.0), kl=StatusKl())
    with pytest.raises(KlipperShutdown):
        demo_mod._sweep(board, {'x': 58, 'y': 34}, 1000, 100.0, SimpleNamespace(repeats=2, trim=None))
    assert len(strokes) == 1


class LimitedKl(StatusKl):
    """A Kalico printer on limited_corexy: SET_KINEMATICS_LIMIT reports its per-axis caps."""

    def gcode_output(self, script):
        if script == 'SET_KINEMATICS_LIMIT':
            return ['// x,y,z max_accels: (3000.0, 2000.0, 100.0)\n'
                    '// Per axis accelerations limits are independent of current acceleration.']
        return []


def assert_axis_limits_lifted_and_put_back(scripts):
    lifted = scripts.index('SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=1000000 Y_ACCEL=1000000')
    first_stroke = next(i for i, script in enumerate(scripts) if script.startswith('G1 '))
    assert lifted < first_stroke < scripts.index(
        'SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=3000.0 Y_ACCEL=2000.0')


@pytest.mark.parametrize('tool', ['current', 'envelope'])
def test_kalicos_per_axis_limits_step_aside_for_the_strokes_and_come_back_after_a_stop(
        monkeypatch, tool):
    # limited_corexy caps each axis whatever M204 asks: a rung above the caps 'held' unrun
    import dataclasses

    import chopper_autotune.current as cur
    import chopper_autotune.envelope as env
    module = cur if tool == 'current' else env
    kl = LimitedKl()
    monkeypatch.setattr(module, 'detect_hardware', lambda kl_, axis, accel=False: dataclasses.replace(
        hardware(kl_), kinematics='limited_corexy'))
    monkeypatch.setattr(module, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                        slipped=lambda: 0.0))
    if tool == 'envelope':
        monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
        monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    real_gcode = kl.gcode
    strokes = []

    def gcode(script):
        real_gcode(script)
        if script.count('\nG1 ') == 1 and script.startswith('G1 '):
            strokes.append(script)
            if len(strokes) == 3:
                kl.status_map = HOT_X
    kl.gcode = gcode
    with pytest.raises(DriverTooHot):
        if tool == 'current':
            cur.current_tune(kl, build_parser().parse_args(['current', '--motor', 'a', '--yes']))
        else:
            env.envelope(kl, build_parser().parse_args(['envelope', '--motor', 'a', '--yes']))
    assert_axis_limits_lifted_and_put_back(kl.scripts)


class HeavyBedKl(StatusKl):
    """A Kalico printer on limited_cartesian with a heavy bed: Y capped at 2000 mm/s2 and
    250 mm/s."""

    def gcode_output(self, script):
        if script == 'SET_KINEMATICS_LIMIT':
            return ['// x,y,z max_velocities: [400.0, 250.0, 15.0]\n'
                    '// x,y,z max_accels: [8000.0, 2000.0, 100.0]\n'
                    '// Per axis accelerations limits are independent of current acceleration.']
        return []


def test_on_limited_cartesian_the_envelope_lifts_the_tested_axis_only_and_advises_per_axis(
        tmp_path, monkeypatch, capsys):
    # the bed's setup moves kept its limit; Kalico refused an advice below max_y_velocity
    import dataclasses
    import json

    import chopper_autotune.envelope as env
    kl = HeavyBedKl()
    monkeypatch.setattr(env, 'detect_hardware', lambda kl_, axis, accel=False: dataclasses.replace(
        hardware(kl_), kinematics='limited_cartesian', max_accel=8000))
    bursts = []

    run_burst = env.stress_burst

    def stress_burst(kl_, board, motor, vec, speed, accel, span, check, per_axis):
        start = len(kl.scripts)
        run_burst(kl_, board, motor, vec, speed, accel, span, check, per_axis)
        limit = next(s for s in kl.scripts[start:] if s.startswith('SET_KINEMATICS_LIMIT'))
        bursts.append((motor, speed, accel, limit))
    monkeypatch.setattr(env, 'stress_burst', stress_burst)
    monkeypatch.setattr(env, 'Referee', lambda *a: SimpleNamespace(
        calibrate=lambda: None, slipped=lambda: 2.0 if bursts[-1][:2] == ('x', 350)
        or bursts[-1][0] == 'y' and bursts[-1][2] >= 6000 else 0.0))
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    monkeypatch.setattr(env, 'STATE', str(tmp_path / 'envelope.json'))
    env.envelope(kl, build_parser().parse_args(['envelope', '--yes']))
    assert {motor: {limit for m, _, _, limit in bursts if m == motor} for motor in 'xy'} == {
        'x': {'SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=1000000 Y_ACCEL=2000.0'},
        'y': {'SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=8000.0 Y_ACCEL=1000000'}}
    # the speed ladder at what the printer gives each motor, up to the velocity limit in force
    assert {motor: (min(accel for m, _, accel, _ in bursts if m == motor),
                    max(speed for m, speed, _, _ in bursts if m == motor)) for motor in 'xy'} \
        == {'x': (8000, 350), 'y': (2000, 250)}
    assert [script for script in kl.scripts if script.startswith('SET_KINEMATICS_LIMIT')][-1] \
        == 'SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=8000.0 Y_ACCEL=2000.0'
    out = capsys.readouterr().out
    assert ('(max_velocity 500, max_y_velocity 250, accel 2000): raise max_y_velocity to 350 '
            'and ACCEL to 2500 to reach 350') in out
    assert 'motor A: speed ladder 150/200/250/300/350 mm/s (accel 8000);' in out
    assert 'motor B: speed ladder 150/200/250 mm/s (accel 2000, what the per-axis limits give ' \
        'it of max_accel 8000);' in out
    assert '[printer] max_x_velocity: 300, max_y_velocity: 250\n' in out
    with open(tmp_path / 'envelope.json') as state:
        recommend = json.load(state)['recommend']
    assert recommend['per_axis'] == {'max_x_velocity': 300, 'max_y_velocity': 250,
                                     'max_x_accel': 24600, 'max_y_accel': 3000}
    assert (recommend['max_velocity'], recommend['max_accel']) == (390, 24700)


@pytest.mark.parametrize('kinematics, why', [
    ('corexy', 'a 45 deg move runs a belt sqrt(2) faster than the head'),
    ('limited_corexy', 'Kalico caps each belt by max_velocity here'),
    ('cartesian', 'an X or Y move runs its belt at head speed'),
])
def test_the_velocity_advice_explains_itself_per_kinematics(tmp_path, monkeypatch, capsys,
                                                            kinematics, why):
    # on limited_corexy the sqrt(2) note read as if its own max_velocity were unsafe
    import dataclasses

    import chopper_autotune.envelope as env
    kl = LimitedKl() if kinematics.startswith('limited') else StatusKl()
    monkeypatch.setattr(env, 'detect_hardware', lambda kl_, axis, accel=False: dataclasses.replace(
        hardware(kl_), kinematics=kinematics))
    monkeypatch.setattr(env, 'stress_burst', lambda *args, **kwargs: None)
    monkeypatch.setattr(env, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    monkeypatch.setattr(env, 'enter_spreadcycle', lambda kl_, hw, restores=False: None)
    monkeypatch.setattr(env, 'exit_spreadcycle', lambda kl_, hw: None)
    monkeypatch.setattr(env, 'STATE', str(tmp_path / 'envelope.json'))
    env.envelope(kl, build_parser().parse_args(['envelope', '--yes']))
    assert 'belt ceiling (%s);' % why in capsys.readouterr().out


def test_current_strokes_load_a_heavy_bed_as_the_printer_does(monkeypatch):
    # M204 at max_accel loaded Y 4x past its max_y_accel: a healthy motor 'skipped'
    import dataclasses

    import chopper_autotune.current as cur
    kl = HeavyBedKl()
    kl._settings = dict(SETTINGS, **{'tmc2240 stepper_y': {'driver_slope_control': 3,
                                                           'run_current': 1.2}})
    monkeypatch.setattr(cur, 'detect_hardware', lambda kl_, axis, accel=False: dataclasses.replace(
        hardware(kl_), kinematics='limited_cartesian', max_accel=8000))
    monkeypatch.setattr(cur, 'Referee', lambda *a: SimpleNamespace(calibrate=lambda: None,
                                                                     slipped=lambda: 0.0))
    cur.current_tune(kl, build_parser().parse_args(['current', '--motor', 'b', '--yes']))
    accels = [script for script in kl.scripts if script.startswith('M204 S')]
    assert set(accels[:-1]) == {'M204 S2000'}
    assert accels[-1] == 'M204 S3000.0'
    assert 'SET_KINEMATICS_LIMIT SCALE=0 X_ACCEL=8000.0 Y_ACCEL=1000000' in kl.scripts
