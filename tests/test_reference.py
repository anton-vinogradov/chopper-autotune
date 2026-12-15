"""Check both command references against Klipper and the CLI.

Keep the stop instructions in sync with the macro and shell script. All motion
commands must support stopping and the startup check must cover every macro."""
import argparse
import os
import re

import pytest

from chopper_autotune.cli import build_parser
from klipper_config import CFG, our_macros, read_like_klipper

REPO = os.path.dirname(CFG)
REFERENCES = ('docs/COMMANDS.md', 'docs/COMMANDS_RU.md')
# Script and expert options may be documented outside the individual sections.
EXPERT = {'SOCKET', 'URL', 'TRIM', 'RAW', 'CSV', 'YES'}


def read(name: str) -> str:
    with open(os.path.join(REPO, name)) as source:
        return source.read()


def sections(reference: str) -> 'dict[str, str]':
    """Use only the body of each macro heading, excluding the index and CLI notes."""
    found = {}
    for block in reference.split('\n## ')[1:]:
        name, _, body = block.partition('\n')
        if name.startswith('CHOPPER_'):
            assert name not in found
            found[name] = body.strip()
    return found


@pytest.mark.parametrize('suffix', ('', '_RU'))
def test_quick_start_links_to_the_reference_and_check(suffix):
    readme = read('README%s.md' % suffix)
    assert '](docs/COMMANDS%s.md)' % suffix in readme
    assert '](docs/CHECK%s.md)' % suffix in readme
    for page in (readme, read('docs/CHECK%s.md' % suffix)):
        assert 'python3 ~/chopper-autotune/check.py\n' in page


@pytest.mark.parametrize('suffix', ('', '_RU'))
def test_quick_start_uses_known_macros(suffix):
    readme = read('README%s.md' % suffix)
    assert set(re.findall(r'\bCHOPPER_[A-Z_]+\b', readme)) <= set(our_macros())


def commands() -> 'dict[str, argparse.ArgumentParser]':
    return next(action for action in build_parser()._actions
                if isinstance(action, argparse._SubParsersAction)).choices


def macro(command: str) -> str:
    return 'CHOPPER_' + command.upper().replace('-', '_')


def parameters(command: str) -> 'list[str]':
    """The macro parameters of a command: MEASURE_TIME for --measure-time."""
    return [flags[0][2:].replace('-', '_').upper() for flags in
            ([flag for flag in action.option_strings if flag.startswith('--')]
             for action in commands()[command]._actions
             if not isinstance(action, argparse._HelpAction)) if flags]


MACRO_COMMANDS = [command for command in commands() if macro(command) in our_macros()]


@pytest.mark.parametrize('reference', REFERENCES)
def test_every_macro_has_a_section_in_the_command_reference(reference):
    assert sorted(sections(read(reference))) == sorted(our_macros())


@pytest.mark.parametrize('reference', REFERENCES)
@pytest.mark.parametrize('command', MACRO_COMMANDS)
def test_every_parameter_of_a_macro_is_in_its_section(reference, command):
    section = sections(read(reference))[macro(command)]
    assert [name for name in parameters(command) if name not in EXPERT
            and not re.search(r'`%s[`=]' % name, section)] == []


def test_chopper_stop_reads_the_same_wherever_it_is_described():
    text = read_like_klipper(CFG).get('gcode_macro CHOPPER_STOP', 'description')
    # each place in full, to its end: a text cut short is a prefix of the whole one
    comment = read('stop.sh').split('\n#\n')[0]
    assert ' '.join(line[2:] for line in comment.splitlines() if line.startswith('# ')) == text
    reference = sections(read('docs/COMMANDS.md'))['CHOPPER_STOP'].replace('`', '')
    assert reference == text


def test_chopper_stop_stops_every_command_that_moves_the_printer():
    # such a command drives the printer over the klippy socket: SOCKET= is its parameter
    stopped = re.search(r'pkill -TERM -f "\[c\]hopper-autotune \(([^)]*)\)"', read('stop.sh')).group(1)
    assert sorted(stopped.split('|')) == sorted(command for command in commands()
                                                if 'SOCKET' in parameters(command))


def test_the_self_check_knows_every_macro():
    check = read_like_klipper(CFG).get('delayed_gcode chopper_autotune_selfcheck', 'gcode')
    names = re.search(r'for name in \[([^\]]*)\]', check).group(1)
    assert sorted(re.findall(r"'([A-Z_]+)'", names)) == sorted(
        name[len('CHOPPER_'):] for name in our_macros())


def test_the_command_reference_says_only_not_alone_of_one_motor():
    # on an axis with two motors "the motor alone" is the one without a second motor
    assert [name for name, section in sections(read('docs/COMMANDS.md')).items()
            if re.search(r'\balone\b', section)] == []
