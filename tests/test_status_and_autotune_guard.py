"""Stage 1.1 guarantees: CHOPPER_STATUS without datasets and pre-start autotune_tmc guards."""
import fcntl
import json
import os
import re
import runpy
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

import klipper_front
from chopper_autotune import (analyze, check_host, cli, collect, dataset, extruder, jobs, tmc,
                              tune)
from test_klipper_front import HOTEND, SOURCES, printer_cfg, require
from test_macro_conflicts import built_panel, buttons_of, panel_module  # noqa: F401


def test_status_works_before_first_measurement_and_separates_accel_config_from_live_query(
        tmp_path, monkeypatch, capsys):
    home = tmp_path / 'chopper-autotune'
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (home / 'datasets',))
    requested = []

    class FakeMoonraker:
        def __init__(self, url, timeout=600.0):
            requested.append((url, timeout))

        def settings(self):
            return {
                'printer': {'kinematics': 'corexy'},
                'adxl345': {},
                'resonance_tester': {'accel_chip': 'adxl345'},
                'stepper_x': {},
                'tmc2240 stepper_x': {'driver_sgt': 0, 'driver_slope_control': 0},
                'autotune_tmc stepper_x': {'sgt': 2, 'sg4_thrs': 50},
                'stepper_y': {},
                'tmc2209 stepper_y': {},
            }

    monkeypatch.setattr(analyze, 'Moonraker', FakeMoonraker)
    assert cli.main(['status', 'URL=http://127.0.0.1:7130']) == 0
    assert requested == [('http://127.0.0.1:7130', 1.5)]
    assert not home.exists()
    out = capsys.readouterr().out
    assert 'Active command: none' in out
    assert 'Free disk space' in out
    assert 'Kinematics: corexy' in out
    assert 'Accelerometer: adxl345 in config (config only — run ACCELEROMETER_QUERY CHIP=adxl345' in out
    assert 'Drivers: A tmc2240 (stepper_x) [autotune_tmc]; B tmc2209 (stepper_y)' in out
    assert ('# In existing [tmc2240 stepper_x] (replace any of these lines already there):\n'
            'driver_SGT: 2\ndriver_SLOPE_CONTROL: 3') in out
    assert 'driver_SG4_THRS' not in out
    assert 'Saved runs: none yet. Preview without moving: CHOPPER_TUNE DRY_RUN=1' in out


@pytest.mark.parametrize('with_config', [True, False])
def test_status_lists_generic_cartesian_drivers_by_section_name(monkeypatch, capsys, with_config):
    config = {
        'printer': {'kinematics': 'generic_cartesian'},
        'tmc5160 stepper motor_yr': {},
        'tmc5160 stepper motor_X': {},
        'tmc5160 stepper motor_w': {},
        'tmc5160 stepper motor_yl': {},
        'tmc2209 extruder': {},
        'tmc2209 manual_stepper latch': {},
    }
    settings = {name.lower(): options for name, options in config.items()}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout: SimpleNamespace(
        config_and_settings=lambda: (config if with_config else {}, settings)))

    assert cli.main(['status']) == 0
    drivers = [line for line in capsys.readouterr().out.splitlines() if line.startswith('Drivers:')]
    motor_x = 'motor_X' if with_config else 'motor_x'
    assert drivers == [
        'Drivers: [tmc5160 stepper motor_w]; [tmc5160 stepper %s]; '
        '[tmc5160 stepper motor_yl]; [tmc5160 stepper motor_yr]; E tmc2209 (extruder)' % motor_x]


def test_status_explains_that_generic_cartesian_only_supports_dry_run_preview(monkeypatch, capsys):
    settings = {'printer': {'kinematics': 'generic_cartesian'}}
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout: SimpleNamespace(
        settings=lambda: settings))

    assert cli.main(['status']) == 0
    out = capsys.readouterr().out
    assert 'X/Y tuning on generic_cartesian uses CARRIAGE=<name>' in out
    assert 'Preview without moving: CHOPPER_TUNE DRY_RUN=1' in out


@pytest.mark.parametrize('source', SOURCES)
def test_printed_tmc2240_carry_over_blocks_parse_on_old_and_new_firmware(
        source, tmp_path, monkeypatch, capsys):
    require(source)
    base_cfg = printer_cfg(driver='2240').replace(
        '[tmc2240 stepper_x]\n',
        '[tmc2240 stepper_x]\ndriver_SGT: 1\ndriver_SLOPE_CONTROL: 0\n',
    )
    managed_cfg = base_cfg + '\n[autotune_tmc stepper_x]\nmotor: ldo-42sth48-2004ac\nsgt: -6\nsg4_thrs: 50\n'
    mk = klipper_front.FrontMoonraker(source, managed_cfg)
    has_sg4 = 'driver_sg4_thrs' in mk.settings()['tmc2240 stepper_x']

    home = tmp_path / 'chopper-autotune'
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (home / 'datasets',))
    monkeypatch.setattr(analyze, 'Moonraker', lambda url, timeout=600.0: mk)
    monkeypatch.setattr(tune, 'Klippy', lambda path: SimpleNamespace(connect=mk.front.connect))
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(check_host, '_get',
                        lambda path: {'status': {'configfile': {'settings': mk.settings()}}})

    assert cli.main(['status']) == 0
    status_out = capsys.readouterr().out
    assert cli.main(['tune', 'DRY_RUN=1']) == 0
    dry_out = capsys.readouterr().out
    show_host = runpy.run_path(
        str(Path(__file__).resolve().parents[1] / 'check.py'))['show_host']
    show_host(check_host.snapshot())
    check_out = capsys.readouterr().out

    for label, text in (('status', status_out), ('dry-run', dry_out), ('check', check_out)):
        lines = text.splitlines()
        idx = lines.index('# In existing [tmc2240 stepper_x] (replace any of these lines already there):')
        copied = [lines[idx]]
        for line in lines[idx + 1:]:
            if line.startswith('driver_'):
                copied.append(line)
            else:
                break
        assert ('driver_SG4_THRS: 50' in copied) is has_sg4, label
        # Apply the literal instruction: replace existing lines in [tmc2240 stepper_x]
        # and remove [autotune_tmc stepper_x], keeping the # comment line too.
        replaced_keys = {entry.split(':', 1)[0].strip().lower()
                         for entry in copied if entry.startswith('driver_')}
        out_lines = []
        in_x = False
        in_auto = False
        inserted = False
        for raw in managed_cfg.splitlines():
            stripped = raw.strip()
            if stripped.startswith('[') and stripped.endswith(']'):
                if in_x and not inserted:
                    out_lines.extend(copied)
                    inserted = True
                sec = stripped[1:-1].strip().lower()
                in_x = (sec == 'tmc2240 stepper_x')
                in_auto = (sec == 'autotune_tmc stepper_x')
            if in_auto:
                continue
            if in_x and ':' in stripped and stripped.split(':', 1)[0].strip().lower() in replaced_keys:
                continue
            out_lines.append(raw)
        if in_x and not inserted:
            out_lines.extend(copied)
        restarted = klipper_front.Front(source, '\n'.join(out_lines) + '\n')
        loaded = restarted.status({'configfile': ['settings']})['configfile']['settings']['tmc2240 stepper_x']
        assert loaded['driver_sgt'] == -6 and loaded['driver_slope_control'] == 3, label
        if has_sg4:
            assert loaded['driver_sg4_thrs'] == 50, label
        else:
            assert 'driver_sg4_thrs' not in loaded, label


def test_status_addresses_named_and_beacon_accelerometers_with_exact_chip_commands(
        monkeypatch, tmp_path, capsys):
    require(SOURCES[-1])
    home = tmp_path / 'chopper-autotune'
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (home / 'datasets',))

    # 1. Dual named sensors + unrelated default [lis2dw]: Status must query hotend and bed by CHIP=.
    dual_cfg = (
        printer_cfg()
        .replace('[adxl345]\ncs_pin: P40\n\n[resonance_tester]\naccel_chip: adxl345\n',
                 '[lis2dw]\ncs_pin: P42\n\n[adxl345 hotend]\ncs_pin: P40\n\n'
                 '[adxl345 bed]\ncs_pin: P41\n\n[resonance_tester]\n'
                 'accel_chip_x: adxl345 hotend\naccel_chip_y: adxl345 bed\n')
    )
    dual_front = klipper_front.Front(SOURCES[-1], dual_cfg)
    monkeypatch.setattr(
        analyze, 'Moonraker',
        lambda url, timeout=600.0: SimpleNamespace(
            config_and_settings=lambda: (
                dual_front.status({'configfile': ['config']})['configfile']['config'],
                dual_front.status({'configfile': ['settings']})['configfile']['settings'],
            )))
    assert cli.main(['status']) == 0
    dual_out = capsys.readouterr().out
    cmds = re.findall(r'ACCELEROMETER_QUERY CHIP=\S+', dual_out)
    assert cmds == ['ACCELEROMETER_QUERY CHIP=hotend', 'ACCELEROMETER_QUERY CHIP=bed']
    for cmd in cmds:
        dual_front.run(cmd)

    # 2. Single mixed-case [adxl345 Hotend] without [resonance_tester]: config preserves case.
    mixed_cfg = (
        printer_cfg()
        .replace('[adxl345]\ncs_pin: P40\n\n[resonance_tester]\naccel_chip: adxl345\n'
                 'probe_points: 125, 125, 20\n\n',
                 '[adxl345 Hotend]\ncs_pin: P40\n\n')
    )
    mixed_front = klipper_front.Front(SOURCES[-1], mixed_cfg)
    monkeypatch.setattr(
        analyze, 'Moonraker',
        lambda url, timeout=600.0: SimpleNamespace(
            config_and_settings=lambda: (
                mixed_front.status({'configfile': ['config']})['configfile']['config'],
                mixed_front.status({'configfile': ['settings']})['configfile']['settings'],
            )))
    assert cli.main(['status']) == 0
    mixed_out = capsys.readouterr().out
    assert 'ACCELEROMETER_QUERY CHIP=Hotend to verify live readings)' in mixed_out
    mixed_front.run('ACCELEROMETER_QUERY CHIP=Hotend')

    # 3. Settings-only fallback without configfile.config warns about CHIP= case on named sensors,
    #    and Beacon sections resolve to their registered CHIP= name.
    assert ('ACCELEROMETER_QUERY CHIP=hotend to verify live readings; match CHIP= case to printer.cfg'
            in analyze._status_accel_line({'adxl345 hotend': {}}))
    assert ('ACCELEROMETER_QUERY CHIP=beacon_tool to verify live readings)'
            in analyze._status_accel_line({
                'beacon sensor tool': {},
                'resonance_tester': {'accel_chip': 'beacon sensor tool'},
            }))
    assert ('ACCELEROMETER_QUERY CHIP=head_probe to verify live readings)'
            in analyze._status_accel_line({
                'beacon': {'accel_name': 'head_probe'},
                'resonance_tester': {'accel_chip': 'beacon'},
            }))


def test_status_detects_real_directory_lock_and_ignores_stale_running_file(
        tmp_path, monkeypatch, capsys):
    home = tmp_path / 'chopper-autotune'
    home.mkdir()
    (home / '.running').write_text('tune')
    monkeypatch.setattr(dataset, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'RESULTS_HOME', home)
    monkeypatch.setattr(analyze, 'dataset_bases', lambda: (home / 'datasets',))
    monkeypatch.setattr(analyze, 'Moonraker',
                        lambda url, timeout=600.0: SimpleNamespace(
                            settings=lambda: (_ for _ in ()).throw(OSError('offline'))))

    assert jobs.active_job(home) is None
    assert cli.main(['status']) == 0
    out_unlocked = capsys.readouterr().out
    assert 'Active command: none' in out_unlocked
    assert 'Moonraker: unavailable at http://127.0.0.1:7125' in out_unlocked

    holder = subprocess.Popen(
        [sys.executable, '-c',
         'import fcntl, os, sys; fd = os.open(sys.argv[1], os.O_RDONLY | os.O_DIRECTORY); '
         'fcntl.flock(fd, fcntl.LOCK_EX); sys.stdout.write("1\\n"); sys.stdout.flush(); '
         'sys.stdin.read(1)',
         str(home)],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
    )
    try:
        assert holder.stdout.readline().strip() == '1'
        assert jobs.active_job(home) == 'tune'
        assert cli.main(['status']) == 0
        assert 'Active command: tune' in capsys.readouterr().out
    finally:
        holder.stdin.write('q')
        holder.stdin.close()
        holder.stdout.close()
        holder.wait(timeout=5)


def test_status_with_explicit_dataset_stays_offline(tmp_path, monkeypatch, capsys):
    ds = dataset.Dataset.create(tmp_path / 'run', {'mode': 'find-speed', 'stepper': 'stepper_x'})
    ds.append({'kind': 'speed', 'status': 'ok', 'score': {'median_magnitude': 100.0}})
    monkeypatch.setattr(analyze, 'Moonraker',
                        lambda *a, **kw: pytest.fail('DATASET= status must stay offline'))
    assert cli.main(['status', 'DATASET=' + str(ds.root)]) == 0
    assert 'Measurements: 1 ok, 0 failed' in capsys.readouterr().out


def test_tune_refuses_managed_motor_before_motion_and_guides_through_dry_run_first(
        monkeypatch):
    monkeypatch.setattr(tune.Klippy, 'settings', lambda self: {
        'tmc2209 stepper_x': {},
        'autotune_tmc stepper_x': {'sg4_thrs': 75},
        'tmc2209 stepper_y': {},
    })
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<sock>')
    monkeypatch.setattr(tune.Klippy, 'connect', lambda self, sock=None: self)
    monkeypatch.setattr(tune.Klippy, 'close', lambda self: None)
    monkeypatch.setattr(tune, 'scan', lambda kl, args, popup: pytest.fail('must not scan'))

    with pytest.raises(SystemExit) as refused:
        tune.run_tune(cli.build_parser().parse_args(['tune']))
    message = str(refused.value.code)
    shown = collect.failure_display('tune FAILED: ' + message)
    assert 'the log says what to do' in shown and 'remove' not in shown
    # Even when announce_failure collapses newlines for M118, the first 120 chars stay safe.
    collapsed = collect.failure_display('tune FAILED: ' + message.replace('\n', ' '))
    assert 'the log says what to do' in collapsed and 'remove' not in collapsed
    assert 'driver_SGTHRS: 75' in message
    assert 'driver_SLOPE_CONTROL' not in message
    assert 'preview first with CHOPPER_TUNE MOTOR=B DRY_RUN=1' in message
    assert 'Tune homes and moves immediately; clear the bed and stay with the printer' in message
    assert 'preview first with CHOPPER_TUNE ALLOW_AUTOTUNE=1 DRY_RUN=1' in message


def test_tune_runs_unmanaged_axis_when_selected_alone_and_prints_plan_on_dry_run(
        monkeypatch, capsys):
    monkeypatch.setattr(tune.Klippy, 'settings', lambda self: {
        'tmc2240 stepper_x': {'driver_sgt': 0, 'driver_sg4_thrs': 0, 'driver_slope_control': 0},
        'autotune_tmc stepper_x': {'sgt': 1, 'sg4_thrs': 60},
        'tmc2209 stepper_y': {},
    })
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<sock>')
    monkeypatch.setattr(tune.Klippy, 'connect', lambda self, sock=None: self)
    monkeypatch.setattr(tune.Klippy, 'close', lambda self: None)
    ran = []
    monkeypatch.setattr(tune, 'scan', lambda kl, args, popup: (ran.append(args.axis) or 0, 60, 60))
    monkeypatch.setattr(tune, 'collect', lambda kl, args, popup: (0, None))

    assert tune.run_tune(cli.build_parser().parse_args(['tune', '--motor', 'b'])) == 0
    assert ran == ['y']

    ran.clear()
    assert tune.run_tune(cli.build_parser().parse_args(['tune', '--dry-run'])) == 0
    out = capsys.readouterr().out
    assert 'Note (motor A):' in out
    assert ('# In existing [tmc2240 stepper_x] (replace any of these lines already there):\n'
            'driver_SGT: 1\ndriver_SG4_THRS: 60\ndriver_SLOPE_CONTROL: 3') in out
    assert 'Preview only motor B: CHOPPER_TUNE MOTOR=B DRY_RUN=1' in out
    assert 'Preview unsaved measurement: CHOPPER_TUNE ALLOW_AUTOTUNE=1 DRY_RUN=1' in out
    assert 'Tune homes and moves immediately; clear the bed and stay with the printer' in out


def test_extruder_refuses_autotune_before_heating_and_keeps_dry_run_and_demo(
        monkeypatch, capsys):
    sent = []
    kl = SimpleNamespace(
        settings=lambda: {
            'tmc2209 extruder': {'driver_toff': 4},
            'autotune_tmc extruder': {'sg4_thrs': 40},
            'extruder': {'min_extrude_temp': 170},
        },
        gcode=sent.append,
    )
    with pytest.raises(SystemExit) as refused:
        extruder.extruder_tune(kl, cli.build_parser().parse_args(['extruder']))
    assert sent == []
    message = str(refused.value.code)
    shown = collect.failure_display('extruder FAILED: ' + message)
    assert 'the log says what to do' in shown and 'remove' not in shown
    assert 'preview first with CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1' in message
    assert 'heats the hotend to 200C and moves loaded filament immediately' in message

    assert extruder.extruder_tune(kl, cli.build_parser().parse_args(['extruder', '--dry-run'])) == 0
    dry_out = capsys.readouterr().out
    assert 'Note: klipper_tmc_autotune ([autotune_tmc extruder])' in dry_out
    assert 'Preview unsaved measurement: CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1' in dry_out
    assert 'heats the hotend to 200C and moves loaded filament immediately' in dry_out

    assert extruder.extruder_tune(
        kl, cli.build_parser().parse_args(['extruder', '--demo', '--dry-run'])) == 0
    demo_out = capsys.readouterr().out
    assert 'Extruder demo:' in demo_out and 'ALLOW_AUTOTUNE' not in demo_out


def test_owner_path_from_blocked_panel_taps_runs_dry_run_previews_without_motion_or_heat(
        built_panel, monkeypatch, capsys):
    require(SOURCES[-1])
    cfg = (
        printer_cfg(extra=HOTEND)
        + '\n[autotune_tmc stepper_y]\nmotor: ldo-42sth48-2004mah\n'
          '[autotune_tmc extruder]\nmotor: ldo-36sth20-1004ahg\n'
    )
    front = klipper_front.Front(SOURCES[-1], cfg)
    monkeypatch.setattr(tune, 'Klippy', lambda path: SimpleNamespace(connect=front.connect))
    monkeypatch.setattr(tune, 'find_socket', lambda explicit=None: '<front>')
    monkeypatch.setattr(extruder, 'Klippy', lambda path: SimpleNamespace(connect=front.connect))
    monkeypatch.setattr(extruder, 'find_socket', lambda explicit=None: '<front>')

    panel = built_panel(cfg)
    assert 'Tune ✗' in buttons_of(panel)
    buttons_of(panel)['Tune ✗'].tap()
    assert panel.sent == []
    tune_msg = panel.status.markup
    assert '[autotune_tmc stepper_y]' in tune_msg
    assert 'CHOPPER_STATUS' in tune_msg
    assert 'CHOPPER_TUNE MOTOR=A DRY_RUN=1' in tune_msg
    assert 'CHOPPER_TUNE ALLOW_AUTOTUNE=1 DRY_RUN=1' in tune_msg
    assert 'homes and moves immediately' in tune_msg

    # Owner copies both suggested DRY_RUN=1 commands from the Tune explanation: zero motion!
    assert cli.main(['tune', 'MOTOR=A', 'DRY_RUN=1']) == 0
    assert cli.main(['tune', 'ALLOW_AUTOTUNE=1', 'DRY_RUN=1']) == 0
    tune_preview = capsys.readouterr().out
    assert 'homes and moves immediately' in tune_preview
    assert front.moves == [] and front.homings == [] and front.scripts == []

    buttons_of(panel)['Advanced'].tap()
    assert 'Extruder ✗' in buttons_of(panel)
    buttons_of(panel)['Extruder ✗'].tap()
    assert panel.sent == []
    ext_msg = panel.status.markup
    assert '[autotune_tmc extruder]' in ext_msg
    assert 'CHOPPER_EXTRUDER ALLOW_AUTOTUNE=1 DRY_RUN=1' in ext_msg
    assert '200°C' in ext_msg and 'heater turns off' in ext_msg

    # Owner copies the suggested Extruder DRY_RUN=1 command: zero heating and zero filament motion!
    assert cli.main(['extruder', 'ALLOW_AUTOTUNE=1', 'DRY_RUN=1']) == 0
    ext_preview = capsys.readouterr().out
    assert 'heats the hotend to 200C and moves loaded filament immediately' in ext_preview
    assert front.moves == [] and front.printer.objects['extruder'].target_temp == 0


@pytest.mark.parametrize('argv', [
    ['tune', 'SAVE=1', 'ALLOW_AUTOTUNE=1'],
    ['extruder', 'SAVE=1', 'ALLOW_AUTOTUNE=1'],
    ['extruder', 'SAVE_LAST=1', 'ALLOW_AUTOTUNE=1'],
    ['extruder', 'DEMO=1', 'ALLOW_AUTOTUNE=1'],
])
def test_allow_autotune_rejects_incompatible_save_and_demo_flags(monkeypatch, argv):
    monkeypatch.setattr(cli, 'announce_failure', lambda *args: None)
    with pytest.raises(SystemExit, match='ALLOW_AUTOTUNE=1'):
        cli.main(argv)


def test_panel_marks_tune_and_extruder_unavailable_under_autotune_alongside_sensorless(
        built_panel):
    cfg = (
        '[stepper_x]\nendstop_pin: tmc2209_stepper_x:virtual_endstop\n'
        '[tmc2209 stepper_x]\nrun_current: 0.8\n'
        '[stepper_y]\nmicrosteps: 16\n'
        '[tmc2209 stepper_y]\nrun_current: 0.8\n'
        '[autotune_tmc stepper_y]\nmotor: ldo-42sth48-2004mah\n'
        '[tmc2209 extruder]\nrun_current: 0.6\n'
        '[autotune_tmc extruder]\nmotor: ldo-36sth20-1004ahg\n'
    )
    panel = built_panel(cfg)
    assert 'Tune ✗' in buttons_of(panel)
    buttons_of(panel)['Advanced'].tap()
    assert {'Current ✗', 'Envelope ✗', 'Extruder ✗'} <= buttons_of(panel).keys()


def test_check_host_sanitizes_autotune_carry_over_and_check_prints_separate_lines(
        monkeypatch, capsys):
    settings = {
        'printer': {'kinematics': 'corexy'},
        'stepper_x': {'microsteps': 16},
        'tmc2240 stepper_x': {'run_current': 1.0, 'driver_sgt': 0, 'driver_slope_control': 0},
        'autotune_tmc stepper_x': {'motor': 'secret', 'sgt': True, 'sg4_thrs': 'secret'},
        'stepper_y': {'microsteps': 16},
        'tmc2208 stepper_y': {'run_current': 0.8},
        'autotune_tmc stepper_y': {'motor': 'secret'},
    }
    monkeypatch.setattr(check_host, '_get',
                        lambda path: {'status': {'configfile': {'settings': settings}}})
    snap = check_host.snapshot()
    assert 'secret' not in json.dumps(snap)
    x, y = snap['motors']
    assert x['autotune_carry_over'] == ['driver_SGT: 1', 'driver_SLOPE_CONTROL: 3']
    assert y['autotune_carry_over'] == []

    show_host = runpy.run_path(
        str(Path(__file__).resolve().parents[1] / 'check.py'))['show_host']
    show_host(snap)
    out = capsys.readouterr().out
    assert ('# In existing [tmc2240 stepper_x] (replace any of these lines already there):\n'
            'driver_SGT: 1\ndriver_SLOPE_CONTROL: 3') in out
    assert 'No driver_* lines to carry over before removing [autotune_tmc stepper_y]' in out
