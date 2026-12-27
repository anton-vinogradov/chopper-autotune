"""Tests for Stage 1.3: step-by-step manual guidance in console and Results after adverse Verify (#180)."""
from __future__ import annotations

import html
import json

import pytest

from chopper_autotune import analyze, dataset, review, tmc, verify_save
from chopper_autotune.cli import _gcode_args, boolean_flags, build_parser, main
from test_klipper_front import SOURCES, assert_clean, printer_cfg
from test_macro_conflicts import REVIEW, built_panel, buttons_of, panel_module
from test_next_step import pasted
from test_rail import chips, tune_through
from test_verify_front import connect_printer, preview


def _macro_argv(command_str: str) -> list[str]:
    words = command_str.strip().split()
    assert words[0].startswith('CHOPPER_')
    subcmd = words[0][len('CHOPPER_'):].lower().replace('_', '-')
    return [subcmd, *words[1:]]


def test_issue_180_peaks_26_50_98_end_to_end_guidance_in_console_and_results(
        monkeypatch, built_panel, panel_module, capsys):
    """Reproduce #180 on Motor B with peaks at 26, 50 and 98 mm/s:
    Tune selects a winner at 98 mm/s, Verify finds higher vibration at 50 mm/s,
    prints pasteable manual guidance without running anything automatically,
    displays the same steps in Results, and both suggested commands work when pasted."""
    def vibration(move):
        speed = move['speed']
        is_candidate = move['chips']['tmc2240 stepper_y']['hend'] == 1
        p26 = 120.0 * max(0.0, 1.0 - abs(speed - 26) / 6.0)
        p50 = 260.0 * max(0.0, 1.0 - abs(speed - 50) / 6.0)
        p98 = 1800.0 * max(0.0, 1.0 - abs(speed - 98) / 8.0)
        stock = 80.0 + p26 + p50 + p98
        if not is_candidate:
            return stock
        if abs(speed - 50) <= 4:
            return stock * 1.324
        if abs(speed - 98) <= 6:
            return stock * (4006.0 / 4837.0)
        return stock * 0.92

    cfg = printer_cfg(driver='2240')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    mk.front.vibration = vibration
    original_chips = chips(mk.front)

    front = tune_through(mk, monkeypatch, [
        '--motor', 'b', '--tbl', '2', '--toff', '3', '--hstrt', '5', '--hend', '1:2',
        '--tpfd', '4', '--no-raw',
    ])
    _, tune_run = next(analyze.motor_runs('y'))
    assert tune_run['speeds'] == [98]
    checkpoint_speeds = [pt['speed'] for pt in tune_run['verification']['checkpoints']]
    assert checkpoint_speeds == [26, 50, 98]

    capsys.readouterr()
    front.console.clear()
    start_moves = len(front.moves)
    assert main(preview(['verify', 'MOTOR=B'])) == 0
    assert_clean(front)
    # 3 speeds (26, 50, 98) * 16 moves = 48 moves; nothing extra started automatically.
    assert len(front.moves) - start_moves == 48
    assert chips(front) == original_chips
    assert not mk.uploads and mk.restarts == 0

    out = capsys.readouterr().out
    expected_tune_cmd = 'CHOPPER_TUNE MOTOR=B SPEED=50'
    expected_verify_cmd = 'CHOPPER_VERIFY MOTOR=B SPEEDS=26,98'
    for channel_text in (out, '\n'.join(front.console)):
        assert 'Next steps for motor B (nothing runs automatically):' in channel_text
        assert '1. Safe default: keep your current settings' in channel_text
        assert 'skips the scan' in channel_text and 'replaces the current Tune review' in channel_text
        assert ': ' + expected_tune_cmd in channel_text
        assert ': ' + expected_verify_cmd in channel_text

    # Check KlipperScreen Results layout, Keep settings, and Save anyway confirmation.
    monkeypatch.setattr(panel_module, 'REVIEW', review.path())
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', dataset.RESULTS_HOME / 'verify-plan.json')
    panel = built_panel(mk.files['printer.cfg'])
    buttons_of(panel)['Results'].tap()
    markup = panel.status.markup
    assert 'Verify B. Vibration rose at 50 mm/s' in markup
    summary, rep_tail = markup.split('Latest Verify B. Repeatability')
    assert expected_tune_cmd in summary
    assert expected_verify_cmd in summary
    assert expected_tune_cmd not in rep_tail

    buttons_of(panel)['Keep settings'].tap()
    assert panel.sent == []

    buttons_of(panel)['Results'].tap()
    expected_save_code = review.warning_id(panel.review)
    buttons_of(panel)['Save B'].tap()
    (save_cmd, confirm_text), = panel.sent
    assert save_cmd == 'CHOPPER_SAVE MOTOR=B REVIEW=' + expected_save_code
    assert 'Vibration rose at 50 mm/s' in confirm_text
    assert 'Next steps for motor B' not in confirm_text

    # Verify both pasteable lines parse cleanly and execute the documented manual flow.
    tune_line = next(line for line in out.splitlines() if line.endswith(expected_tune_cmd))
    verify_line = next(line for line in out.splitlines() if line.endswith(expected_verify_cmd))
    parsed_tune = pasted(tune_line)
    parsed_verify = pasted(verify_line)
    assert parsed_tune.axis == 'y' and parsed_tune.speed == 50 and not parsed_tune.save
    assert parsed_verify.axis == 'y' and parsed_verify.speeds == '26,98'

    # Now let hend=1 also win at 50 mm/s when retuned manually, then run the pasted commands.
    def retune_vibration(move):
        if move['chips']['tmc2240 stepper_y']['hend'] == 1:
            return 250.0
        return 350.0

    mk.front.vibration = retune_vibration
    tune_through(mk, monkeypatch, _gcode_args(
        _macro_argv(expected_tune_cmd)[1:], boolean_flags(build_parser())))
    _, retuned = next(analyze.motor_runs('y'))
    assert retuned['speeds'] == [50] and retuned['verification']['scan'] is None

    moves_before_preview = len(front.moves)
    capsys.readouterr()
    assert main(_macro_argv(expected_verify_cmd)) == 0
    preview_out = capsys.readouterr().out
    assert len(front.moves) == moves_before_preview
    stored_plan = dataset.load_json(dataset.RESULTS_HOME / 'verify-plan.json')['plan']
    assert stored_plan['speeds'] == [26, 50, 98]
    assert 'To start, run CHOPPER_VERIFY MOTOR=B SPEEDS=26,98 REVIEW=' in preview_out


def test_passing_and_inconclusive_verify_keep_output_and_results_unchanged(
        monkeypatch, built_panel, panel_module, capsys):
    cfg = printer_cfg().replace('uart_pin: P30', 'uart_pin: P30\ndriver_TOFF: 6')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    tune_through(mk, monkeypatch, [
        '--motor', 'a', '--no-raw', '--tbl', '2', '--toff', '3:6', '--hstrt', '5', '--hend', '0:1'])

    # 1. Passing Verify: zero verify_advice in console, review.json or Results.
    capsys.readouterr()
    mk.front.console.clear()
    assert main(preview(['verify', 'MOTOR=A', 'SPEEDS=25,50'])) == 0
    pass_out = capsys.readouterr().out
    assert 'Lower vibration' in pass_out
    assert 'Next steps for motor' not in pass_out
    assert not any('Next steps for motor' in line for line in mk.front.console)
    assert 'verify_advice' not in dataset.load_json(review.path())

    monkeypatch.setattr(panel_module, 'REVIEW', review.path())
    panel = built_panel(mk.files['printer.cfg'])
    buttons_of(panel)['Results'].tap()
    assert 'Verify A. Lower vibration' in panel.status.markup
    assert 'Next steps for motor' not in panel.status.markup
    buttons_of(panel)['Keep settings'].tap()

    # 2. Inconclusive Verify (mixed rounds, no 4/4 increase): still no retune advice.
    plan = dataset.load_json(dataset.RESULTS_HOME / 'verification.json')
    prev = verify_save.begin(plan, '1234567890abcdef')
    advice = verify_save.finish(plan, {
        'outcome': 'inconclusive',
        'issues': ['inconclusive'],
        'comparisons': [{'speed': 50, 'direction': 'forward', 'trend': 'inconclusive', 'change_pct': 5.0}],
    }, prev)
    assert advice == []
    assert 'verify_advice' not in dataset.load_json(review.path())
    buttons_of(panel)['Results'].tap()
    assert 'Verify A was inconclusive' in panel.status.markup
    assert 'Next steps for motor' not in panel.status.markup


def test_per_motor_verify_advice_lifecycle_and_clear_on_passing_recheck(tmp_path, monkeypatch):
    monkeypatch.setattr(dataset, 'RESULTS_HOME', tmp_path)
    run_a = {
        'driver': '2209', 'stepper': 'stepper_x', 'axis': 'x', 'speeds': [98],
        'winner': {'tbl': 2, 'toff': 4, 'hstrt': 5, 'hend': 0},
        'motor_settings': {'stepper_x': {'run_current': 0.8, 'microsteps': 16, 'interpolate': True}},
        'tune_comparison': {'current': tmc.KLIPPER_DEFAULT.fields(),
                            'selected': [800] * 4, 'yours': [1000] * 4, 'defaults': [1000] * 4},
    }
    run_b = dict(run_a, stepper='stepper_y', axis='y',
                 motor_settings={'stepper_y': {'run_current': 0.8, 'microsteps': 16, 'interpolate': True}})
    token = review.publish(['A 98', 'B 98'], [run_a, run_b])

    plan_a = {'tune': token, 'run': verify_save.run_id(run_a), 'motor': 'A',
              'primary': 98, 'speeds': [26, 50, 98]}
    plan_b = {'tune': token, 'run': verify_save.run_id(run_b), 'motor': 'B',
              'primary': 98, 'speeds': [30, 98]}

    prev_a = verify_save.begin(plan_a, 'aaaa1111aaaa1111')
    steps_a = verify_save.finish(plan_a, {
        'outcome': 'keep', 'issues': ['higher'],
        'comparisons': [{'speed': 50, 'direction': 'reverse', 'trend': 'higher', 'change_pct': 25.0}],
    }, prev_a)
    assert any('CHOPPER_TUNE MOTOR=A SPEED=50' in line for line in steps_a)
    assert any('CHOPPER_VERIFY MOTOR=A SPEEDS=26,98' in line for line in steps_a)

    # Passing Verify on Motor B keeps Motor A's advice intact.
    prev_b = verify_save.begin(plan_b, 'bbbb2222bbbb2222')
    steps_b = verify_save.finish(plan_b, {'outcome': 'lower', 'issues': [], 'comparisons': []}, prev_b)
    assert steps_b == []
    stored = dataset.load_json(review.path())
    assert stored['verify_advice'] == {'A': steps_a}

    # Passing recheck on Motor A across all speeds removes verify_advice completely.
    prev_a2 = verify_save.begin(plan_a, 'aaaa3333aaaa3333')
    verify_save.finish(plan_a, {'outcome': 'lower', 'issues': [], 'comparisons': []}, prev_a2)
    assert 'verify_advice' not in dataset.load_json(review.path())


def test_increase_only_at_primary_speed_suggests_fresh_full_scan():
    plan = {'motor': 'B', 'primary': 98, 'speeds': [50, 98]}
    issues = [{'speed': 98, 'direction': 'forward', 'change_pct': 18.0}]
    steps = verify_save.next_steps_for(plan, issues, set())
    assert any(line.endswith(': CHOPPER_TUNE MOTOR=B') for line in steps)
    assert not any('SPEED=98' in line for line in steps)


def test_omitted_failing_speed_keeps_warning_context_before_next_steps(tmp_path, monkeypatch):
    monkeypatch.setattr(dataset, 'RESULTS_HOME', tmp_path)
    run = {
        'driver': '2209', 'stepper': 'stepper_y', 'axis': 'y', 'speeds': [98],
        'winner': {'tbl': 2, 'toff': 4, 'hstrt': 5, 'hend': 0},
        'motor_settings': {'stepper_y': {'run_current': 0.8, 'microsteps': 16, 'interpolate': True}},
        'tune_comparison': {'current': tmc.KLIPPER_DEFAULT.fields(),
                            'selected': [800] * 4, 'yours': [1000] * 4, 'defaults': [1000] * 4},
    }
    token = review.publish(['B 98'], [run])
    plan1 = {'tune': token, 'run': verify_save.run_id(run), 'motor': 'B',
             'primary': 98, 'speeds': [26, 50, 98, 140]}
    prev1 = verify_save.begin(plan1, '1111aaaa1111aaaa')
    verify_save.finish(plan1, {
        'outcome': 'keep', 'issues': ['higher'],
        'comparisons': [{'speed': 140, 'direction': 'forward', 'trend': 'higher', 'change_pct': 22.0}],
    }, prev1)

    plan2 = {'tune': token, 'run': verify_save.run_id(run), 'motor': 'B',
             'primary': 98, 'speeds': [26, 50, 98]}
    prev2 = verify_save.begin(plan2, '2222bbbb2222bbbb')
    console_lines = verify_save.finish(plan2, {'outcome': 'lower', 'issues': [], 'comparisons': []}, prev2)
    assert console_lines[0].startswith('Earlier warning still active: Verify B. Vibration rose at 140 mm/s')
    assert any('CHOPPER_TUNE MOTOR=B SPEED=140' in line for line in console_lines)
    assert any('CHOPPER_VERIFY MOTOR=B SPEEDS=26,50,98' in line for line in console_lines)
    stored = dataset.load_json(review.path())
    assert stored['verify_advice']['B'] == console_lines[1:]


def test_partial_repeat_verify_preserves_earlier_tested_speeds_isolated_by_motor_and_resets_on_retune(
        monkeypatch, built_panel, panel_module, capsys):
    """After fixed-speed Tune B at 50 mm/s, Verify [26,50,98] lowers 26 and 50 but raises 98.
    A partial repeat Verify [50,98] with the same increase at 98 must still suggest SPEEDS=26,50,
    keep Motor A/B tested speeds isolated, and reset the stored tested-speed context on a new Tune."""
    def vibration(move):
        is_candidate = move['chips']['tmc2240 stepper_y']['hend'] == 1
        if not is_candidate:
            return 220.0
        if move['speed'] == 98:
            return 290.0
        return 170.0

    cfg = printer_cfg(driver='2240')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    mk.front.vibration = vibration
    monkeypatch.setattr(panel_module, 'REVIEW', review.path())
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', dataset.RESULTS_HOME / 'verify-plan.json')

    front = tune_through(mk, monkeypatch, [
        '--motor', 'b', '--speed', '50', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '1:2', '--tpfd', '4', '--no-raw',
    ])

    # First Verify Motor B on [26, 50, 98] -> lower at 26 & 50, higher at 98.
    capsys.readouterr()
    front.console.clear()
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=26,98'])) == 0
    first_out = capsys.readouterr().out
    assert ': CHOPPER_TUNE MOTOR=B SPEED=98' in first_out
    assert ': CHOPPER_VERIFY MOTOR=B SPEEDS=26,50' in first_out

    # Seed an unrelated Motor A entry in verify_tested_speeds to prove strict A/B isolation.
    rec = dataset.load_json(review.path())
    rec['verify_tested_speeds']['A'] = [63, 75]
    review.store(rec)

    # Partial repeat Verify Motor B on [50, 98] -> 26 was omitted, 98 still rises.
    capsys.readouterr()
    front.console.clear()
    before_partial = len(front.moves)
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=98'])) == 0
    # 2 speeds (50, 98) * 16 moves = 32 moves; zero automatic extra motion.
    assert len(front.moves) - before_partial == 32
    partial_out = capsys.readouterr().out
    for channel_text in (partial_out, '\n'.join(front.console)):
        assert ': CHOPPER_TUNE MOTOR=B SPEED=98' in channel_text
        verify_step, = [l for l in channel_text.splitlines() if '3. If that run picks' in l]
        assert verify_step.endswith(': CHOPPER_VERIFY MOTOR=B SPEEDS=26,50')

    assert dataset.load_json(review.path())['verify_tested_speeds'] == {
        'A': [63, 75],
        'B': [26, 50, 98],
    }

    panel = built_panel(mk.files['printer.cfg'])
    buttons_of(panel)['Results'].tap()
    assert 'CHOPPER_VERIFY MOTOR=B SPEEDS=26,50' in panel.status.markup
    assert '63' not in panel.status.markup and '75' not in panel.status.markup
    buttons_of(panel)['Keep settings'].tap()

    # Save protection on the existing Tune result remains unchanged (only 98 mm/s rose).
    _, run_b = next(analyze.motor_runs('y'))
    with pytest.raises(SystemExit, match=r'Vibration rose at 98 mm/s'):
        verify_save.warnings_for([(run_b, tmc.Chopper(**run_b['winner']))])

    # Running a new Tune on Motor B clears verify_tested_speeds from review.json.
    tune_through(mk, monkeypatch, [
        '--motor', 'b', '--speed', '98', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '1:2', '--tpfd', '4', '--no-raw',
    ])
    fresh_review = dataset.load_json(review.path())
    assert 'verify_tested_speeds' not in fresh_review
    assert 'verify_advice' not in fresh_review

    # Real two-motor Tune AB + Verify A (SPEEDS=115) + Verify B (SPEEDS=130 -> partial repeat):
    # Motor A's 115 mm/s never leaks into Motor B's advice, and Motor B's 130 mm/s stays in B.
    def two_motor_vibration(move):
        sp = move['speed']
        peak = 220.0 + 900.0 * max(0.0, 1.0 - abs(sp - 60) / 8.0)
        if move['chips']['tmc2240 stepper_x']['hend'] == 1:
            return peak * 1.25 if sp == 115 else peak * 0.78
        if move['chips']['tmc2240 stepper_y']['hend'] == 1:
            return peak * 1.28 if sp == 95 else peak * 0.78
        return peak

    mk.front.vibration = two_motor_vibration
    tune_through(mk, monkeypatch, [
        '--motor', 'ab', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '1:2', '--tpfd', '4', '--no-raw',
    ])
    assert main(preview(['verify', 'MOTOR=A', 'SPEEDS=115'])) == 0
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=95,118'])) == 0
    capsys.readouterr()
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=95'])) == 0
    b_out = capsys.readouterr().out
    b_verify_line, = [l for l in b_out.splitlines() if '3. If that run picks' in l]
    b_speeds = [int(s) for s in pasted(b_verify_line).speeds.split(',')]
    assert 118 in b_speeds and 115 not in b_speeds


def test_more_than_24_other_speeds_splits_into_valid_sequential_previews_without_dropping_any_speed(
        monkeypatch, built_panel, panel_module, capsys):
    """Cover both 400-move boundary cases:
    1) Primary 98, first check [26..48, 98, 100], second check [50, 98], +30% on all except 98:
       exact +30.0% tie targets 26 mm/s and split previews cover every remaining speed including 100 and 50.
    2) Weak peak 50 without increase alongside an earlier increase at 110 across >24 speeds:
       weak peak 50 is also preserved in the split preview commands."""
    def vibration(move):
        is_candidate = move['chips']['tmc2240 stepper_y']['hend'] == 1
        if not is_candidate:
            return 200.0
        if move['speed'] == 98:
            return 150.0
        if move['speed'] == 26:
            return 270.0  # Clear worst increase at 26 mm/s above noisy +30% peers
        return 260.0

    cfg = printer_cfg(driver='2240')
    mk = connect_printer(monkeypatch, SOURCES[-1], cfg)
    mk.front.vibration = vibration
    monkeypatch.setattr(panel_module, 'REVIEW', review.path())
    monkeypatch.setattr(panel_module, 'VERIFY_PLAN', dataset.RESULTS_HOME / 'verify-plan.json')

    front = tune_through(mk, monkeypatch, [
        '--motor', 'b', '--speed', '98', '--tbl', '2', '--toff', '3', '--hstrt', '5',
        '--hend', '1:2', '--tpfd', '4', '--no-raw',
    ])

    first_extra = ','.join(str(sp) for sp in [*range(26, 49), 100])
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=' + first_extra])) == 0

    capsys.readouterr()
    front.console.clear()
    before_second = len(front.moves)
    assert main(preview(['verify', 'MOTOR=B', 'SPEEDS=50'])) == 0
    assert len(front.moves) - before_second == 32
    out = capsys.readouterr().out

    expected_remaining = {*range(27, 49), 50, 98, 100}
    assert len(expected_remaining) == 25

    for channel_text in (out, '\n'.join(front.console)):
        assert ': CHOPPER_TUNE MOTOR=B SPEED=26' in channel_text
        assert '2 separate Verify runs' in channel_text
        assert 'replaces the previous plan' in channel_text
        assert 'Each run judges only its own speeds' in channel_text
        assert 'if any run raises vibration, keep your current settings' in channel_text

    preview_lines = [line for line in out.splitlines() if 'Preview check ' in line]
    assert len(preview_lines) == 2
    collected_speeds: list[int] = []
    for line in preview_lines:
        parsed = pasted(line)
        assert parsed.axis == 'y' and parsed.review is None
        batch = [int(x) for x in parsed.speeds.split(',')]
        assert 1 <= len(batch) <= 24
        assert batch == sorted(set(batch))
        collected_speeds.extend(batch)
    assert set(collected_speeds) == expected_remaining
    assert 100 in collected_speeds and 50 in collected_speeds

    # Also check exact +30.0% tie across [26..48, 50, 100] -> targets 26 and preserves 100.
    all_bad = [*range(26, 49), 50, 100]
    exact_tie_steps = verify_save.next_steps_for(
        {'motor': 'B', 'primary': 98, 'speeds': [50, 98]},
        [{'speed': sp, 'direction': 'forward', 'change_pct': 30.0} for sp in all_bad],
        set(),
        tested_speeds={*all_bad, 98},
    )
    assert any(line.endswith(': CHOPPER_TUNE MOTOR=B SPEED=26') for line in exact_tie_steps)
    tie_batches = [
        [int(s) for s in pasted(line).speeds.split(',')]
        for line in exact_tie_steps if 'Preview check ' in line
    ]
    assert set().union(*tie_batches) == expected_remaining
    assert 100 in set().union(*tie_batches)

    # Results panel renders both split preview commands cleanly before Repeatability.
    panel = built_panel(mk.files['printer.cfg'])
    buttons_of(panel)['Results'].tap()
    summary, _ = panel.status.markup.split('Latest Verify B. Repeatability')
    for line in preview_lines:
        assert line.strip() in summary
    buttons_of(panel)['Keep settings'].tap()

    # After retuning manually at 26 mm/s with new winning registers, both split preview commands
    # are accepted without hitting the 400-move limit and without moving automatically.
    mk.front.vibration = lambda move: (
        140.0 if move['chips']['tmc2240 stepper_y']['hend'] == 1 else 210.0
    )
    tune_line = next(line for line in out.splitlines() if line.endswith('CHOPPER_TUNE MOTOR=B SPEED=26'))
    tune_through(mk, monkeypatch, _gcode_args(
        _macro_argv(tune_line.split(': ')[-1])[1:], boolean_flags(build_parser())))
    moves_after_retune = len(front.moves)
    for line in preview_lines:
        cmd_str = line.split(': ')[-1]
        assert main(_macro_argv(cmd_str)) == 0
        assert len(front.moves) == moves_after_retune
        plan = dataset.load_json(dataset.RESULTS_HOME / 'verify-plan.json')['plan']
        assert plan['moves'] <= 400

    # Weak non-increasing peak 50 alongside an earlier increase at 110 across >24 speeds is kept too.
    weak_tested = {26, *range(52, 76), 50, 98, 110}
    weak_steps = verify_save.next_steps_for(
        {'motor': 'B', 'primary': 98, 'speeds': [98, 110]},
        [{'speed': 110, 'direction': 'forward', 'change_pct': 19.5}],
        set(),
        tested_speeds=weak_tested,
    )
    weak_batches = [
        [int(s) for s in pasted(line).speeds.split(',')]
        for line in weak_steps if 'Preview check ' in line
    ]
    assert len(weak_batches) == 2
    assert all(1 <= len(b) <= 24 for b in weak_batches)
    assert set().union(*weak_batches) == (weak_tested - {110})
    assert 50 in set().union(*weak_batches)


@pytest.mark.parametrize('bad_advice', [
    'not-a-dict',
    {'B': 'not-a-list'},
    {'B': []},
    {'B': ['valid line', None]},
    {'B': ['inject\nCHOPPER_STOP']},
])
def test_malformed_or_stale_verify_advice_never_hides_warning_or_injects_markup(
        built_panel, panel_module, tmp_path, monkeypatch, bad_advice):
    monkeypatch.setattr(panel_module.GLib, 'markup_escape_text', html.escape)
    warning = 'Verify B. Vibration rose at 50 mm/s reverse (+32.4%). Keep your settings.'
    rec = dict(REVIEW, verify_warnings={'B': warning}, verify_advice=bad_advice)
    (tmp_path / 'review.json').write_text(json.dumps(rec))
    panel = built_panel('')
    buttons_of(panel)['Results'].tap()
    assert warning in panel.status.markup
    assert 'inject' not in panel.status.markup
    assert 'Save B' in buttons_of(panel)

    # Valid advice with HTML/Jinja characters is escaped as plain text and hidden if settings changed.
    rec_escaped = dict(REVIEW, verify_warnings={'B': warning},
                       verify_advice={'B': ['Next: <b>{{7*7}}</b> & CHOPPER_TUNE MOTOR=B SPEED=50']})
    (tmp_path / 'review.json').write_text(json.dumps(rec_escaped))
    panel2 = built_panel('')
    buttons_of(panel2)['Results'].tap()
    assert '&lt;b&gt;{{7*7}}&lt;/b&gt;' in panel2.status.markup
