"""A scan or search must not undo the owner's temporary chopper settings."""
import pytest

from chopper_autotune import collect
from chopper_autotune.klippy import KlippyError
from test_apply_demo import sent_since
from test_klipper_front import SOURCES, assert_clean, awd_cfg, printer_cfg, run_tool
from test_rail import RUNS, chips, tune_through
from test_tune_review import COMPARE_TOFF
from test_verify_front import connect_printer


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('case, stepper', [
    ('scan', 'stepper_x'), ('fixed', 'stepper_x'), ('both', 'stepper_y'),
    ('find-speed', 'stepper_x'), ('collect', 'stepper_x'), ('rail', 'stepper_x1')])
def test_temporary_registers_stop_the_whole_run_before_motion(monkeypatch, source, case, stepper):
    cfg = awd_cfg('voron-2209') if case == 'rail' else printer_cfg()
    printer = connect_printer(monkeypatch, source, cfg)
    front = printer.front
    front.run('SET_TMC_FIELD STEPPER=%s FIELD=hend VALUE=3' % stepper)
    before, start = chips(front), len(front.scripts)
    with pytest.raises(SystemExit) as stopped:
        if case in RUNS:
            run_tool(front, *RUNS[case])
        else:
            args = ['--save'] if case == 'both' else ['--motor', 'a']
            if case == 'fixed':
                args += ['--speed', '60']
            tune_through(printer, monkeypatch, COMPARE_TOFF + args)
    assert stepper in str(stopped.value) and 'HEND=3' in str(stopped.value)
    assert 'HEND=0' in str(stopped.value)
    assert not front.moves and not front.homings and chips(front) == before
    assert all(line.startswith('DUMP_TMC ') for line in sent_since(front, start))
    assert not printer.uploads and not printer.restarts
    assert_clean(front)


@pytest.mark.parametrize('reply', ['timeout', 'missing'])
def test_an_unreadable_driver_stops_the_search_before_motion(monkeypatch, reply):
    front = connect_printer(monkeypatch, SOURCES[-1], printer_cfg()).front
    kl = front.connect()

    def unreadable(script):
        assert script == 'DUMP_TMC STEPPER=stepper_x REGISTER=CHOPCONF'
        if reply == 'timeout':
            raise KlippyError('timed out')
        return []

    kl.gcode_output = unreadable
    monkeypatch.setattr(front, 'connect', lambda: kl)
    with pytest.raises(collect.RunStopped, match='DUMP_TMC.*stepper_x'):
        run_tool(front, *RUNS['collect'])
    assert not front.scripts and not front.homings and not front.moves


def test_klipper_disabled_toff_is_not_a_temporary_edit(monkeypatch):
    cfg = printer_cfg().replace('enable_pin: !P20\n', '')
    front = connect_printer(monkeypatch, SOURCES[-1], cfg).front
    front.run('M84')
    assert front.chips['tmc2209 stepper_x'].field('toff') == 0
    assert run_tool(front, *RUNS['collect'])[0] == 0
    assert_clean(front)
    assert front.moves


@pytest.mark.parametrize('driver, field, value', [('2209', 'toff', 0), ('2240', 'tpfd', 6)])
def test_temporary_values_on_a_driver_with_its_own_enable_pin(monkeypatch, driver, field, value):
    front = connect_printer(monkeypatch, SOURCES[-1], printer_cfg(driver=driver)).front
    front.run('SET_TMC_FIELD STEPPER=stepper_x FIELD=%s VALUE=%d' % (field, value))
    before = chips(front)
    with pytest.raises(collect.RunStopped, match='%s=%d' % (field.upper(), value)):
        run_tool(front, *RUNS['find-speed'])
    assert chips(front) == before and not front.moves and not front.homings
