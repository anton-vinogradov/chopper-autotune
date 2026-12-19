"""Compare the expected DEDGE with each supported firmware's stepper setup."""
from pathlib import Path
from unittest.mock import MagicMock

import pytest

import klipper_front
from chopper_autotune import collect, step_edges
from chopper_autotune.klippy import KlippyError
from test_klipper_front import SOURCES, require


def settings():
    return {'stepper_x': {'step_pin': '!mcu:PA2'}, 'tmc2209 stepper_x': {},
            'stepper_y': {'step_pin': 'PB3'}, 'tmc2240 stepper_y': {}}


def test_each_stepper_uses_the_mcu_that_drives_its_step_pin():
    config = settings()
    config['stepper_y']['step_pin'] = '! Head : PB3'
    kl = MagicMock()
    kl.request.return_value = {'status': {
        'mcu': {'mcu_constants': {'STEPPER_STEP_BOTH_EDGE': '1'}},
        'mcu Head': {'mcu_constants': {'STEPPER_OPTIMIZED_UNSTEP': 1}}}}
    assert step_edges.expected(kl, config) == {'tmc2209 stepper_x': 1, 'tmc2240 stepper_y': 0}
    kl.request.assert_called_once_with('objects/query', {
        'objects': {'mcu': ['mcu_constants'], 'mcu Head': ['mcu_constants']}})


def test_missing_secondary_mcu_cannot_inherit_the_main_mcu_flags():
    config = settings()
    config['stepper_y']['step_pin'] = 'Head:PB3'
    kl = MagicMock()
    kl.request.return_value = {'status': {'mcu': {'mcu_constants': {'STEPPER_STEP_BOTH_EDGE': 1}}}}
    with pytest.raises(collect.RunStopped, match='MCU status'):
        step_edges.expected(kl, config)


@pytest.mark.parametrize('pin', [None, '', '!PA0:PB1:PC2', ':PB2', 'board:'])
def test_an_unknown_step_pin_cannot_fall_back_to_the_main_mcu(pin):
    config = settings()
    config['stepper_y']['step_pin'] = pin
    kl = MagicMock()
    with pytest.raises(collect.RunStopped, match='step_pin'):
        step_edges.expected(kl, config)
    kl.request.assert_not_called()


@pytest.mark.parametrize('duration', [True, -1, .002, float('nan'), '0'])
def test_a_malformed_pulse_duration_cannot_select_single_edge(duration):
    config = settings()
    config['stepper_x']['step_pulse_duration'] = duration
    kl = MagicMock()
    kl.request.return_value = {'status': {'mcu': {'mcu_constants': {'STEPPER_STEP_BOTH_EDGE': 1}}}}
    with pytest.raises(collect.RunStopped, match='step_pulse_duration'):
        step_edges.expected(kl, config)


@pytest.mark.parametrize('constants', [None, {}, {'STEPPER_STEP_BOTH_EDGE': 2},
                                       {'STEPPER_BOTH_EDGE': 'unknown'}, {'STEPPER_OPTIMIZED_UNSTEP': True}])
def test_unreadable_mcu_flags_stop_the_plan(constants):
    kl = MagicMock()
    kl.request.return_value = {'status': {'mcu': {'mcu_constants': constants}}}
    with pytest.raises(collect.RunStopped, match='MCU status'):
        step_edges.expected(kl, settings())


def test_the_plan_stops_if_the_mcu_query_fails():
    kl = MagicMock()
    kl.request.side_effect = KlippyError('disconnected')
    with pytest.raises(collect.RunStopped, match='MCU status'):
        step_edges.expected(kl, settings())


@pytest.mark.parametrize('source', SOURCES)
@pytest.mark.parametrize('constants,duration', [
    ({'CLOCK_FREQ': 16000000}, None),
    ({'STEPPER_STEP_BOTH_EDGE': '1'}, None),
    ({'STEPPER_STEP_BOTH_EDGE': 1, 'STEPPER_OPTIMIZED_UNSTEP': '1'}, None),
    ({'STEPPER_STEP_BOTH_EDGE': 1}, 500e-9),
    ({'STEPPER_STEP_BOTH_EDGE': 1}, 501e-9),
    ({'STEPPER_BOTH_EDGE': 1}, 150e-9),
    ({'STEPPER_BOTH_EDGE': 1}, 151e-9),
])
def test_expected_edges_match_the_step_generator(source, constants, duration):
    require(source)
    with klipper_front.release_modules(source, None) as load:
        # Replace the virtual stepper with the release's own MCU_stepper.
        name = 'klippy.stepper' if source.startswith('kalico') else 'stepper'
        module = klipper_front.load(name, Path(klipper_front.SRC) / source / 'stepper.py')
        tmc = load('extras.tmc')
        mcu = MagicMock()
        mcu.get_constants.return_value = constants
        step = dict(chip=mcu, pin='PA2', invert=False)
        motor = module.MCU_stepper(MagicMock(), step, dict(step, pin='PA3'), 40, 3200, duration)
        helper = MagicMock()
        helper.printer.lookup_object.return_value.lookup_stepper.return_value = motor
        tmc.TMCCommandHelper._handle_mcu_identify(helper)
        motor._build_config()
        both_edges = motor.get_pulse_duration()[1]

    config = settings()
    config['stepper_x']['step_pulse_duration'] = duration
    kl = MagicMock()
    kl.request.return_value = {'status': {'mcu': {'mcu_constants': constants}}}
    assert step_edges.expected(kl, config)['tmc2209 stepper_x'] == both_edges
