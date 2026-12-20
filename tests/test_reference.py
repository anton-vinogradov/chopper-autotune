"""Check both command references against Klipper and the CLI.

Keep the stop instructions in sync with the macro and shell script. All motion
commands must support stopping and the startup check must cover every macro."""
import argparse
import os
import re
from pathlib import Path

import pytest

from chopper_autotune.cli import build_parser
from klipper_config import CFG, our_macros, read_like_klipper

REPO = os.path.dirname(CFG)
REFERENCES = ('docs/COMMANDS.md', 'docs/COMMANDS_RU.md')
# Script and expert options may be documented outside the individual sections.
EXPERT = {'SOCKET', 'URL', 'YES'}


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
    return ['NO_RAW' if flags[0] == '--raw' else flags[0][2:].replace('-', '_').upper() for flags in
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


@pytest.mark.parametrize('command', MACRO_COMMANDS)
def test_macro_help_uses_parameters_the_command_accepts(command):
    help_text = read_like_klipper(CFG).get('gcode_macro ' + macro(command), 'description')
    assert set(re.findall(r'\b([A-Z_]+)=', help_text)) <= set(parameters(command))
    if command == 'analyze':
        assert 'SAVE=1' in help_text
    if command == 'restore':
        assert 'WHOLE_FILES=' in help_text


@pytest.mark.parametrize('command, names', [
    ('current', 'min_current resolution per_motor'),
    ('envelope', 'step accel_probe_speed'),
    ('demo', 'rounds repeats'),
    ('map', 'min_speed max_speed step iterations measure_time'),
    ('belts', 'plucks tolerance mu min_freq max_freq hz_per_sec'),
    ('extruder', 'temp min_speed max_speed'),
])
def test_command_defaults_match_in_both_languages_and_macro_help(command, names):
    parser = commands()[command]
    help_text = read_like_klipper(CFG).get('gcode_macro ' + macro(command), 'description')
    texts = [sections(read(path))[macro(command)] for path in REFERENCES]
    for name in names.split():
        key = name.upper()
        value = parser.get_default(name)
        for text in [*texts, help_text]:
            matches = re.findall(r'\b%s=(\d+(?:\.\d+)?)\b' % key, text)
            assert matches and float(matches[0]) == value, (command, key, value, matches)


@pytest.mark.parametrize('suffix', ('', '_RU'))
def test_short_show_button_documents_its_own_repeat_count(suffix):
    show = re.search(r'CHOPPER_DEMO MOTOR=AB (ROUNDS=\d+ REPEATS=\d+)', read('klipperscreen/chopper.py'))
    assert show.group(1) in read('docs/WORKFLOW%s.md' % suffix)
    assert show.group(0) in read('README%s.md' % suffix)


def test_extruder_fixed_speed_is_only_the_demo_default():
    from chopper_autotune.extruder import DEMO_SPEED
    assert commands()['extruder'].get_default('speed') is None
    help_text = read_like_klipper(CFG).get('gcode_macro CHOPPER_EXTRUDER', 'description')
    texts = [sections(read(path))['CHOPPER_EXTRUDER'] for path in REFERENCES]
    for text in [*texts, help_text]:
        assert text.index('DEMO=1') < text.index('SPEED=%g' % DEMO_SPEED)


@pytest.mark.parametrize('suffix, anchor', [('', 'installation-and-removal'),
                                           ('_RU', 'установка-и-удаление')])
def test_setup_index_links_to_installation_and_removal(suffix, anchor):
    introduction = read('docs/SETUP%s.md' % suffix).split('\n## ', 1)[0]
    assert '](#%s)' % anchor in introduction


def test_manual_install_uses_the_package_requirements():
    try:
        import tomllib
    except ImportError:
        import tomli as tomllib  # pytest on Python 3.9 and 3.10
    project = tomllib.loads(read('pyproject.toml'))['project']
    assert sorted(read('requirements.txt').splitlines()) == sorted(project['dependencies'])


def test_local_documentation_links_resolve():
    root = Path(REPO)
    for page in [*root.glob('README*.md'), *(root / 'docs').glob('*.md')]:
        for link in re.findall(r'\]\(([^ )]+)', page.read_text()):
            if ':' in link:
                continue
            path, _, anchor = link.partition('#')
            target = page.parent / path if path else page
            assert target.is_file(), (page, link)
            if anchor:
                text = target.read_text()
                headings = re.findall(r'^#+ (.+)$', text, re.M)
                anchors = {re.sub(r'[^\w -]', '', h.lower()).replace(' ', '-') for h in headings}
                anchors.update(re.findall(r'<a (?:name|id)="([^"]+)"', text))
                assert anchor in anchors, (page, link)


def test_chopper_stop_reads_the_same_wherever_it_is_described():
    text = read_like_klipper(CFG).get('gcode_macro CHOPPER_STOP', 'description')
    # each place in full, to its end: a text cut short is a prefix of the whole one
    comment = read('stop.sh').split('\n#\n')[0]
    assert ' '.join(line[2:] for line in comment.splitlines() if line.startswith('# ')) == text
    reference = sections(read('docs/COMMANDS.md'))['CHOPPER_STOP'].replace('`', '')
    assert reference == text


def test_chopper_stop_stops_every_command_that_moves_the_printer():
    # such a command drives the printer over the klippy socket: SOCKET= is its parameter
    from chopper_autotune.jobs import MOTION
    assert sorted(MOTION) == sorted(command for command in commands()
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
