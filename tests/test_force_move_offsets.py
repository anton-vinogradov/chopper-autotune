"""A Cartesian FORCE_MOVE bypasses Klipper's check of the remaining travel."""
import pytest

from chopper_autotune import collect, tmc
from chopper_autotune.cli import main
from chopper_autotune.collect import GantryUnhomed
from chopper_autotune.klippy import Klippy, KlippyError
from test_apply_demo import run_demo, tuned
from test_klipper_front import SOURCES, assert_clean, printer_cfg
from test_rail import chips, dual_y, tune_through
from test_verify_front import connect_printer, preview


@pytest.fixture(params=SOURCES)
def printer(request, monkeypatch):
    cfg = printer_cfg('cartesian').replace('uart_pin: P31', 'uart_pin: P31\ndriver_TOFF: 6')
    return connect_printer(monkeypatch, request.param, cfg)


@pytest.fixture
def tune(printer, monkeypatch):
    def tune():
        tune_through(printer, monkeypatch, ['--motor', 'b', '--speed', '98', '--no-raw',
                                           '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:3'])
    return tune


@pytest.fixture(params=['tune', 'verify'])
def start(request, printer, tune):
    if request.param == 'tune':
        return tune
    tune()
    command = preview(['verify', 'MOTOR=B', 'SPEEDS=50'])
    front = printer.front
    front.moves.clear()
    front.homings.clear()
    front.head_moves.clear()
    return lambda: main(command)


@pytest.mark.parametrize('axis', 'XY')
def test_an_active_offset_stops_before_homing(printer, start, axis):
    # At Y=175 the first 99.764 mm stroke would pass the 250 mm end of the bed.
    printer.gcode('SET_GCODE_OFFSET %s=50' % axis)
    with pytest.raises(GantryUnhomed, match='(?i)offset'):
        start()
    front = printer.front
    assert_clean(front)
    assert not front.homings and not front.head_moves and not front.moves
    origin = front.status({'gcode_move': ['homing_origin']})['gcode_move']['homing_origin']
    assert origin['XY'.index(axis)] == 50


@pytest.mark.parametrize('command', ['tune', 'demo'])
def test_a_mixed_run_checks_the_single_motor_before_moving_the_pair(monkeypatch, command):
    registers = tmc.Chopper(2, 6, 5, 0)
    cfg = tuned(dual_y('meijjaa'), '5160', stepper_y=registers, stepper_y1=registers)
    printer = connect_printer(monkeypatch, SOURCES[-1], cfg)
    printer.gcode('SET_GCODE_OFFSET X=10')
    front = printer.front
    with pytest.raises(GantryUnhomed, match='offset'):
        if command == 'tune':
            tune_through(printer, monkeypatch, ['--no-raw'])
        else:
            run_demo(front, monkeypatch, ['--report', '--speed', '40'])
    assert_clean(front)
    assert not front.homings and not front.head_moves and not front.moves


def append_to_command(front, name, script):
    original = front.gcode.register_command(name, None)

    def macro(gcmd):
        original(gcmd)
        front.gcode.run_script_from_command(script)

    front.gcode.register_command(name, macro)


@pytest.mark.parametrize('change', ['SET_GCODE_OFFSET Y=50', 'G92 Y-50'])
def test_a_homing_macro_that_shifts_the_coordinates_stops_parking(printer, start, change):
    front = printer.front
    append_to_command(front, 'G28', change)
    with pytest.raises(GantryUnhomed, match='(?i)offset|center'):
        start()
    assert_clean(front)
    assert len(front.homings) == 1 and not front.head_moves and not front.moves
    assert front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == ''


def test_parking_away_from_the_center_stops_the_first_stroke_even_without_offsets(printer, start):
    printer.gcode('G28 Z')
    front = printer.front
    append_to_command(front, 'G0', 'G1 Y175\nG91')
    with pytest.raises(GantryUnhomed, match='(?i)center'):
        start()
    assert_clean(front)
    assert front.head_moves[-1]['end'][1] == pytest.approx(175)
    assert not front.moves
    assert front.status({'toolhead': ['homed_axes']})['toolhead']['homed_axes'] == 'z'
    assert front.status({'gcode_move': None})['gcode_move']['absolute_coordinates']


def test_a_parking_macro_cannot_leave_the_printer_in_relative_mode(printer, tune):
    front = printer.front
    append_to_command(front, 'G0', 'G91')
    tune()
    assert_clean(front)
    assert front.moves and front.status({'gcode_move': None})['gcode_move']['absolute_coordinates']


def test_failing_to_read_the_mode_after_g0_restores_relative_moves(monkeypatch, printer, tune):
    printer.gcode('G91')
    read = Klippy.absolute_coordinates

    def lose_reply(client):
        if printer.front.head_moves:
            raise KlippyError('mode unavailable')
        return read(client)

    monkeypatch.setattr(Klippy, 'absolute_coordinates', lose_reply)
    with pytest.raises(KlippyError, match='mode unavailable'):
        tune()
    assert not printer.front.moves
    assert not printer.front.status({'gcode_move': None})['gcode_move']['absolute_coordinates']


@pytest.mark.parametrize('homing', [1, 2])
def test_a_print_can_take_over_between_homing_and_parking(printer, tune, monkeypatch, homing):
    monkeypatch.setattr(collect, 'PARK_INTERVAL_MOVES', 2)
    front = printer.front
    monkeypatch.setattr(Klippy, 'is_printing', lambda client: len(front.homings) >= homing)
    with pytest.raises(collect.PrinterBusy, match='parking'):
        tune()
    assert_clean(front)
    assert len(front.homings) == homing and len(front.moves) == (0 if homing == 1 else 2)
    assert front.scripts[-1] == 'G28 X Y'


def test_rehoming_cannot_resume_on_shifted_coordinates(printer, tune, monkeypatch):
    monkeypatch.setattr(collect, 'PARK_INTERVAL_MOVES', 2)
    printer.gcode('G91\nSET_GCODE_OFFSET Z=0.1')
    front = printer.front
    original = chips(front)
    run = front.run

    def shift_on_second_home(script):
        error = run(script)
        if script == 'G28 X Y' and len(front.homings) == 2:
            return run('G90\nSET_GCODE_OFFSET Y=50')
        return error

    monkeypatch.setattr(front, 'run', shift_on_second_home)
    with pytest.raises(GantryUnhomed, match='offset'):
        tune()
    assert_clean(front)
    assert len(front.moves) == 2 and len(front.homings) == 2
    assert len(front.head_moves) == 1
    assert chips(front) == original
    move = front.status({'gcode_move': None})['gcode_move']
    assert not move['absolute_coordinates'] and move['homing_origin'][1:3] == (50, 0.1)


@pytest.mark.parametrize('failure', ['missing', 'invalid', 'unreadable'])
def test_a_failed_position_check_after_parking_stops_measurement(monkeypatch, failure):
    cfg = tuned(printer_cfg(), stepper_x=tmc.Chopper(2, 6, 5, 0))
    printer = connect_printer(monkeypatch, SOURCES[-1], cfg)
    request = Klippy.request

    def missing_position(client, method, params=None, *args, **kwargs):
        result = request(client, method, params, *args, **kwargs)
        if (method == 'objects/query' and printer.front.head_moves
                and 'homing_origin' in result['status'].get('gcode_move', {})):
            if failure == 'unreadable':
                raise KlippyError('position unavailable')
            if failure == 'invalid':
                result['status']['gcode_move']['homing_origin'][0] = False
            else:
                del result['status']['toolhead']['position']
        return result

    monkeypatch.setattr(Klippy, 'request', missing_position)
    with pytest.raises(GantryUnhomed, match='Cannot confirm X/Y'):
        run_demo(printer.front, monkeypatch, ['--motor', 'a', '--speed', '60'])
    assert_clean(printer.front)
    assert len(printer.front.homings) == 1 and not printer.front.moves
