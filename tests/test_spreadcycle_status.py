import argparse
from datetime import datetime, timedelta, timezone

import pytest

from chopper_autotune import tmc
from chopper_autotune.analyze import newest_dataset, run_status
from chopper_autotune.collect import Screen, detect_hardware
from chopper_autotune.dataset import Dataset
from chopper_autotune.klippy import KlippyError


class FakeKlippy:
    def __init__(self, settings=None, fail=False, objects=()):
        self._settings = settings
        self._objects = list(objects)
        self.fail = fail
        self.scripts = []

    def settings(self):
        return self._settings

    def object_list(self):
        return self._objects

    def gcode(self, script):
        if self.fail:
            raise KlippyError('no display')
        self.scripts.append(script)


def make_settings(driver='2209', extra_tmc=None):
    tmc_section = {'driver_tbl': 2, 'driver_toff': 3, 'driver_hstrt': 5, 'driver_hend': 0}
    tmc_section.update(extra_tmc or {})
    return {
        'printer': {'kinematics': 'corexy', 'max_accel': 10000},
        'stepper_x': {'position_min': 0, 'position_max': 260},
        'stepper_y': {'position_min': 0, 'position_max': 260},
        'tmc%s stepper_x' % driver: tmc_section,
        'resonance_tester': {'accel_chip': 'adxl345'},
    }


def test_stealthchop_detected_and_switch_selected():
    hw = detect_hardware(FakeKlippy(make_settings(extra_tmc={'stealthchop_threshold': 999})), 'x')
    assert hw.stealth == ('en_spreadcycle', 1, 0)


def test_spreadcycle_printer_needs_no_forcing():
    assert detect_hardware(FakeKlippy(make_settings()), 'x').stealth is None
    zero = make_settings(extra_tmc={'stealthchop_threshold': 0})
    assert detect_hardware(FakeKlippy(zero), 'x').stealth is None


def test_switch_polarity_per_driver():
    assert tmc.DRIVERS['5160'].spreadcycle_switch == ('en_pwm_mode', 0, 1)
    assert tmc.DRIVERS['2209'].spreadcycle_switch == ('en_spreadcycle', 1, 0)
    assert tmc.DRIVERS['2660'].spreadcycle_switch is None


def test_display_detected_from_live_objects_not_config():
    # display_status is a runtime object (auto-loaded on Mainsail), not a config section
    settings = make_settings()
    assert detect_hardware(FakeKlippy(settings, objects=['toolhead', 'gcode_move']), 'x').display is False
    assert detect_hardware(FakeKlippy(settings,
                                      objects=['toolhead', 'display_status']), 'x').display is True


def test_screen_sends_display_and_console_throttled():
    kl = FakeKlippy()
    screen = Screen(kl, display=True)
    screen.update('one')
    screen.update('two')                      # throttled away
    screen.update('three', force=True)
    assert kl.scripts == ['M117 one', 'RESPOND PREFIX="Chopper:" MSG="one"',
                          'M117 three', 'RESPOND PREFIX="Chopper:" MSG="three"']


def test_screen_console_only_without_display():
    kl = FakeKlippy()
    Screen(kl, display=False).update('go', force=True)
    assert kl.scripts == ['RESPOND PREFIX="Chopper:" MSG="go"']


def test_screen_channels_self_disable_on_error():
    broken = Screen(FakeKlippy(fail=True), display=True)
    broken.update('boom', force=True)
    assert broken.display is False and broken.console is False


def make_running_dataset(tmp_path, n=20, **manifest):
    ds = Dataset.create(tmp_path / 'ds', dict({
        'driver': '2209', 'stepper': 'stepper_x', 'search': 'grid', 'capture': 'stream',
        'iterations': 1, 'speeds': [58],
        'ranges': {'tbl': [0, 0], 'toff': [3, 4], 'hstrt': [4, 4], 'hend': [0, 15],
                   'tpfd': None},
    }, **manifest))
    start = datetime.now(timezone.utc) - timedelta(seconds=2 * n)
    for i in range(n):
        ds.append({'id': 'm%d' % i, 'kind': 'move', 'status': 'ok', 'tbl': 0, 'toff': 3,
                   'hstrt': 4, 'hend': i % 16, 'score': {'median_magnitude': 1000.0},
                   'ts': (start + timedelta(seconds=2 * i)).isoformat(timespec='seconds')})
    return ds


def test_status_reports_pace_and_eta(tmp_path, capsys):
    ds = make_running_dataset(tmp_path, total_moves=60)     # the plan a register search records
    assert run_status(argparse.Namespace(dataset=str(ds.root))) == 0
    out = capsys.readouterr().out
    assert 'Measurements: 20 ok, 0 failed' in out
    assert 'Pace: 2.0 s/move' in out
    assert 'Progress: 20/60 (33%)' in out


def test_status_counts_a_stored_overflow_as_a_failed_move(tmp_path, capsys):
    ds = Dataset.create(tmp_path, {})
    ds.append(dict(kind='move', status='ok', score={'median_magnitude': 100, 'overflows': 1}))
    run_status(argparse.Namespace(dataset=ds.root))
    assert 'Measurements: 0 ok, 1 failed' in capsys.readouterr().out


def test_last_grid_move_still_has_time_left(tmp_path, capsys):
    ds = make_running_dataset(tmp_path, n=659, total_moves=660, validate=0)
    run_status(argparse.Namespace(dataset=str(ds.root)))
    assert '659/660 (99%), ETA 2s' in capsys.readouterr().out


def test_status_of_a_run_that_recorded_no_plan_has_no_eta(tmp_path, capsys):
    # a speed scan records no total_moves; nor did the datasets of versions before 0.2.0
    ds = make_running_dataset(tmp_path)
    assert run_status(argparse.Namespace(dataset=str(ds.root))) == 0
    out = capsys.readouterr().out
    assert 'Pace: 2.0 s/move' in out and 'Progress' not in out


@pytest.mark.parametrize('moves', [660, 780])
def test_status_does_not_count_down_past_a_descent_estimate(tmp_path, capsys, moves):
    # #180 recorded 780 moves against a plan of 660.
    ds = make_running_dataset(tmp_path, n=moves, total_moves=660, search='descent')
    run_status(argparse.Namespace(dataset=str(ds.root)))
    out = capsys.readouterr().out
    assert '%d ok' % moves in out and 'estimate of 660 moves' in out
    assert '%' not in out and 'ETA' not in out


@pytest.mark.parametrize('finished', [{'cleanup_complete': True},
                                      {'winner': {'tbl': 0, 'toff': 3, 'hstrt': 4, 'hend': 1}}])
def test_status_stops_estimating_when_a_search_finishes_early(tmp_path, capsys, finished):
    ds = make_running_dataset(tmp_path, total_moves=60, validate=3)
    args = argparse.Namespace(dataset=str(ds.root))
    run_status(args)
    assert '20 moves of an estimated 60' in capsys.readouterr().out
    ds.update_manifest(**finished)
    run_status(args)
    out = capsys.readouterr().out
    assert '20 ok' in out and 'ETA' not in out and '33%' not in out


def test_status_pace_ignores_old_pause(tmp_path, capsys):
    ds = Dataset.create(tmp_path / 'ds', {'driver': '2209', 'stepper': 'stepper_x'})
    start = datetime.now(timezone.utc) - timedelta(hours=3)
    for i in range(60):
        # one-hour pause in the middle must not skew the pace of the recent window
        offset = timedelta(seconds=2 * i) + (timedelta(hours=1) if i >= 10 else timedelta())
        ds.append({'id': 'm%d' % i, 'kind': 'move', 'status': 'ok', 'tbl': 0, 'toff': 3,
                   'hstrt': 4, 'hend': 0, 'score': {'median_magnitude': 1000.0},
                   'ts': (start + offset).isoformat(timespec='seconds')})

    run_status(argparse.Namespace(dataset=str(ds.root)))
    assert 'Pace: 2.0 s/move (last 50 moves)' in capsys.readouterr().out


def test_newest_dataset_picks_latest(tmp_path):
    old = Dataset.create(tmp_path / 'a', {})
    old.append({'id': 'x', 'status': 'ok'})
    new = Dataset.create(tmp_path / 'b', {})
    new.append({'id': 'y', 'status': 'ok'})
    assert newest_dataset(bases=(tmp_path,)) == new.root


class LiveKlippy(FakeKlippy):
    """A printer whose DUMP_TMC answers with the given console line (Klipper format)."""

    def __init__(self, settings, gconf_line):
        super().__init__(settings)
        self.gconf_line = gconf_line

    def gcode_output(self, script):
        assert script.startswith('DUMP_TMC STEPPER=stepper_x')
        return [self.gconf_line]


def test_detect_hardware_never_talks_to_the_driver():
    # the live read sends G-code: it must not happen before the dry-run/printing guards
    kl = LiveKlippy(make_settings(), '// GCONF:      00000080 pdn_disable=1')
    assert detect_hardware(kl, 'x').stealth is None
    assert kl.scripts == []


def test_enter_spreadcycle_reads_the_driver_mode_live(capsys):
    from chopper_autotune.collect import enter_spreadcycle, exit_spreadcycle
    # klipper_tmc_autotune style: no stealthchop_threshold in the config, yet the driver
    # runs stealthChop (a 2209 prints no en_spreadcycle=1 when it is 0)
    kl = LiveKlippy(make_settings(), '// GCONF:      00000080 pdn_disable=1')
    hw = detect_hardware(kl, 'x')
    enter_spreadcycle(kl, hw)
    assert hw.stealth == ('en_spreadcycle', 1, 0)
    assert 'reports stealthChop although the config' in capsys.readouterr().out
    # the stepper is enabled BEFORE any register write (enabling resets toff)
    assert kl.scripts[0] == 'SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1'
    assert 'en_spreadcycle VALUE=1' in kl.scripts[1]
    exit_spreadcycle(kl, hw)
    assert 'en_spreadcycle VALUE=0' in kl.scripts[2]
    # the config says stealthChop but the driver already runs spreadCycle (a killed run
    # left it there): still force (a no-op) and still restore stealthChop at the end
    kl = LiveKlippy(make_settings(extra_tmc={'stealthchop_threshold': 999}),
                    '// GCONF:      00000084 en_spreadcycle=1 pdn_disable=1')
    hw = detect_hardware(kl, 'x')
    enter_spreadcycle(kl, hw)
    assert hw.stealth == ('en_spreadcycle', 1, 0)
    # unreadable output (no GCONF line) falls back to the config, loudly
    kl = LiveKlippy(make_settings(extra_tmc={'stealthchop_threshold': 999}), '// ok')
    hw = detect_hardware(kl, 'x')
    enter_spreadcycle(kl, hw)
    assert hw.stealth == ('en_spreadcycle', 1, 0)
    assert 'trusting the config' in capsys.readouterr().out
    # a console error is a fallback too, not a crash
    class DeafKlippy(FakeKlippy):
        def gcode_output(self, script):
            raise KlippyError('no console')
    deaf = DeafKlippy(make_settings())
    hw = detect_hardware(deaf, 'x')
    enter_spreadcycle(deaf, hw)
    assert hw.stealth is None


def test_enter_spreadcycle_end_to_end_over_the_socket():
    """The whole wiring against a fake Klipper speaking the real protocol: subscription,
    ECHO fence (refused unless KEY=VALUE, like Klipper), '// ' prefixed DUMP_TMC line,
    and the mode write that follows."""
    import json
    import socket
    import threading

    import fake_klipper
    from chopper_autotune.collect import enter_spreadcycle
    from chopper_autotune.klippy import Klippy

    client_sock, server = socket.socketpair()
    kl = Klippy(path='<test>', timeout=5.0).connect(sock=client_sock)
    sent = []

    def respond(line):
        return ['// GCONF:      00000080 pdn_disable=1'] if line.startswith('DUMP_TMC') else []

    def serve():
        buffer = b''
        while True:
            chunk = server.recv(4096)
            if not chunk:
                return
            buffer += chunk
            while b'\x03' in buffer:
                raw, buffer = buffer.split(b'\x03', 1)
                request = json.loads(raw)
                if request['method'] == 'gcode/script':
                    sent.append(request['params']['script'])
                    fake_klipper.run_script(server, request, respond)
                else:
                    fake_klipper.send(server, {'id': request['id'], 'result': {}})

    threading.Thread(target=serve, daemon=True).start()
    hw = detect_hardware(FakeKlippy(make_settings()), 'x')
    enter_spreadcycle(kl, hw)
    assert hw.stealth == ('en_spreadcycle', 1, 0)
    assert sent[0] == 'SET_STEPPER_ENABLE STEPPER=stepper_x ENABLE=1'
    assert 'DUMP_TMC STEPPER=stepper_x REGISTER=GCONF' in sent[1]
    assert 'SET_TMC_FIELD STEPPER=stepper_x FIELD=en_spreadcycle VALUE=1' in sent[2]
    kl.close()


def test_an_unreadable_mode_falls_back_to_the_autotune_goal():
    # live GCONF unreadable: klipper_tmc_autotune's silent goal runs X in stealthChop
    from types import SimpleNamespace

    from chopper_autotune import tmc
    from chopper_autotune.collect import resolve_stealth
    driver = tmc.DRIVERS['2209']
    switch = driver.spreadcycle_switch
    # (goal, stepper, the config's own guess) -> the mode the run assumes
    for goal, stepper, configured, expected in (
            ('silent', 'stepper_x', None, switch), ('autoswitch', 'stepper_x', None, switch),
            # performance, and auto on X/Y, keep spreadCycle: a stale stealthchop_threshold
            # must not turn stealthChop on at the end of the run
            ('performance', 'stepper_x', switch, None), ('auto', 'stepper_y', switch, None),
            # auto on another motor: only autotune's motor database knows
            ('auto', 'stepper_z', switch, switch), (None, 'stepper_x', switch, switch),
            (None, 'stepper_x', None, None)):
        settings = {'autotune_tmc ' + stepper: {'tuning_goal': goal}} if goal else {}
        kl = SimpleNamespace(gcode_output=lambda script: ['// ok'], settings=lambda: settings)
        hw = SimpleNamespace(driver=driver, stepper=stepper, stealth=configured, autotune=goal)
        resolve_stealth(kl, hw)
        assert hw.stealth == expected, (goal, stepper)


def test_screen_uses_only_the_commands_klipper_takes():
    # an unknown command is no error: without [respond] every update printed 'Unknown command'
    from types import SimpleNamespace

    from chopper_autotune.collect import Screen
    for commands, sent in (({'M117'}, ['M117 a', 'M117 b']),
                           ({'RESPOND'}, ['RESPOND PREFIX="Chopper:" MSG="a"',
                                          'RESPOND PREFIX="Chopper:" MSG="b"']),
                           (set(), [])):
        scripts = []
        kl = SimpleNamespace(gcode=scripts.append, request=lambda method, params, c=commands: {
            'status': {'gcode': {'commands': {name: {} for name in c}}}})
        screen = Screen(kl, True)
        screen.update('a', force=True)
        screen.final('b')                           # no M118 there: the console line instead
        assert scripts == sent


def test_a_stage_of_a_longer_run_ends_without_a_popup():
    from types import SimpleNamespace

    from chopper_autotune.collect import Screen
    scripts = []
    kl = SimpleNamespace(gcode=scripts.append, request=lambda method, params: {
        'status': {'gcode': {'commands': {'M117': {}, 'M118': {}, 'RESPOND': {}}}}})
    Screen(kl, True, popup=False).final('Chopper: resonance 58 mm/s', 'A peak 58 mm/s')
    assert scripts == ['M117 A peak 58 mm/s',
                       'RESPOND PREFIX="Chopper:" MSG="resonance 58 mm/s"']


def test_console_lines_stay_valid_markup():
    # KlipperScreen's console reads a line as Pango markup and drops one a '<' breaks
    from types import SimpleNamespace

    from chopper_autotune.collect import Screen
    for commands, line in (({'RESPOND'}, 'RESPOND PREFIX="Chopper:" MSG="cand 1 \u2039 9 and \'x\'"'),
                           ({'M118'}, 'M118 Chopper: cand 1 \u2039 9 and "x"')):
        scripts = []
        kl = SimpleNamespace(gcode=scripts.append, request=lambda method, params, c=commands: {
            'status': {'gcode': {'commands': {name: {} for name in c}}}})
        Screen(kl, False).final('Chopper: cand 1 < 9 & "x"', 'A 1/9')
        assert scripts == [line]

