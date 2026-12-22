"""Determine the step edges Klipper sends independently of the live TMC registers."""
import re

from . import collect
from .klippy import KlippyError


def _mcu(pin):
    """The STEP pin can be inverted before the MCU or before the pin name."""
    match = re.fullmatch(
        r'\s*(?:!\s*(?:([^:\s!^~]+)\s*:\s*)?|([^:\s!^~]+)\s*:\s*!?\s*)?[^:\s!^~]+\s*',
        pin)
    if not match:
        raise ValueError
    name = match.group(1) or match.group(2)
    return 'mcu ' + name if name and name != 'mcu' else 'mcu'


def _edge(constants, duration):
    # Klipper and Kalico's TMCCommandHelper requests 100 ns by default. MCU_stepper
    # uses a shorter cutoff on older firmware and prefers optimized unstep when available.
    if duration is None:
        duration = 100e-9
    if type(duration) not in (int, float) or not 0 <= duration <= .001:
        raise ValueError
    if not isinstance(constants, dict) or not constants:
        raise ValueError

    def flag(name):
        value = constants.get(name, 0)
        if type(value) not in (str, int) or value not in ('0', '1', 0, 1):
            raise ValueError
        return int(value)

    legacy = flag('STEPPER_BOTH_EDGE')
    supported = flag('STEPPER_STEP_BOTH_EDGE')
    optimized = flag('STEPPER_OPTIMIZED_UNSTEP')
    cutoff = 150e-9 if legacy else 500e-9
    return int((legacy or supported) and not optimized and duration <= cutoff)


def expected(kl, settings) -> dict:
    """Both X and Y must count the right number of steps during homing."""
    try:
        boards = {stepper: _mcu(settings[stepper]['step_pin']) for stepper in ('stepper_x', 'stepper_y')}
        query = {'objects': {name: ['mcu_constants'] for name in boards.values()}}
        status = kl.request('objects/query', query)['status']
        edges = {}
        for stepper, board in boards.items():
            driver = collect.driver_of(settings, stepper)
            if not driver:
                raise ValueError
            duration = settings[stepper].get('step_pulse_duration')
            edges['tmc%s %s' % (driver, stepper)] = _edge(status[board]['mcu_constants'], duration)
        return edges
    except (KeyError, TypeError, ValueError, KlippyError, OSError) as exc:
        raise collect.RunStopped('Cannot determine X/Y DEDGE. Check step_pin, step_pulse_duration '
                                 'and MCU status. Nothing moved.') from exc
