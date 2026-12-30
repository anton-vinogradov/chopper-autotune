"""Read local printer settings and replay saved runs. No installation required."""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

if __name__ == '__main__':
    sys.dont_write_bytecode = True

from chopper_autotune import (__version__, check_host, check_results, repeatability_report,
                              repeats, tmc, verification_report)
from chopper_autotune.dataset import (RESULTS_HOME, generic_run_parts, standard_run_parts,
                                      valid_move, written)


def tool_version(root=Path(__file__).resolve().parent):
    if not (root / '.git').exists():
        return __version__
    try:
        raw = subprocess.check_output(
            ['git', '--no-optional-locks', '-C', str(root), 'describe', '--tags', '--long',
             '--dirty', '--match', 'v' + __version__],
            stderr=subprocess.DEVNULL, text=True, timeout=2).strip()
    except (OSError, subprocess.SubprocessError, UnicodeError):
        return __version__
    version = check_host._version(raw)
    return version if version != check_host.UNKNOWN else __version__


def latest_runs(directory):
    """Use the same write time as SAVE, limited to the tool's standard folder names."""
    latest = {}
    try:
        for path in directory.iterdir():
            parts = standard_run_parts(path.name)
            if parts is not None:
                prefix, mode, axis, order = parts
                key = (mode, axis)
                try:
                    stamp = path.lstat().st_mtime if path.is_symlink() else written(path)
                except OSError:
                    # Keep damaged datasets visible even if both files are missing.
                    stamp = path.lstat().st_mtime
                candidate = (stamp, prefix, order, path)
                if key not in latest or candidate > latest[key]:
                    latest[key] = candidate
                continue
            gparts = generic_run_parts(path.name)
            if gparts is not None:
                prefix, mode, slug, order = gparts
                group_key = None
                try:
                    manifest = check_results.read_manifest(path)
                except ValueError:
                    if ((path / 'manifest.json').exists()
                            or (path / 'measurements.jsonl').exists()):
                        group_key = 'generic:' + slug
                else:
                    if (manifest.get('kinematics') == 'generic_cartesian'
                            or manifest.get('motion') == 'generic_carriage'
                            or isinstance(manifest.get('carriage'), str)):
                        raw_gk = manifest.get('group_key')
                        group_key = (
                            raw_gk if isinstance(raw_gk, str) and raw_gk
                            else ('carriage:' + slug)
                        )
                if group_key is None:
                    continue
                key = (mode, group_key)
                try:
                    stamp = path.lstat().st_mtime if path.is_symlink() else written(path)
                except OSError:
                    stamp = path.lstat().st_mtime
                candidate = (stamp, prefix, order, path)
                if key not in latest or candidate > latest[key]:
                    latest[key] = candidate
    except FileNotFoundError:
        return []
    return [path for *_, path in sorted(latest.values())]


def _public_reading_label(path: Path) -> str:
    """Describe a run path on stdout without exposing custom carriage slugs or host paths."""
    if path.name in ('verification.json', 'repeatability.json'):
        return path.name
    if standard_run_parts(path.name) is not None:
        return 'datasets/' + path.name
    gparts = generic_run_parts(path.name)
    if gparts is not None:
        prefix, mode, _slug, order = gparts
        mid = (mode + '_') if mode else ''
        tail = ('_%d' % order) if order > 1 else ''
        return 'datasets/%s_%s<carriage>%s' % (prefix, mid, tail)
    return '<dataset>'


def show_host(host):
    os_info = host['os']
    print('Host: {id} {version} ({arch})'.format(**os_info))
    print('Moonraker %s, firmware %s, MCU %s' %
          (host['moonraker'], host['firmware'], ', '.join(host['mcu_versions'])))
    if host['motors'] == check_host.UNKNOWN:
        print('No X/Y settings available. Check local Moonraker access and Klipper status.')
        return
    print('Kinematics: %(kinematics)s. Accelerometer configured: %(accelerometer_configured)s' % host,
          ', '.join(host['accelerometer_models']))
    if host['accelerometer_configured'] is False:
        print('  Check the accelerometer setup before tuning.')
    print('Loaded settings (* explicitly configured). Register values on the chip may differ.')
    for motor in host['motors']:
        explicit = motor['explicit']
        if explicit == check_host.UNKNOWN:
            print('  Explicit options unknown for', motor['stepper'])
            explicit = []
        values = ' '.join('%s=%s%s' % (key, value, '*' if key in explicit else '')
                          for key, value in motor['settings'].items())
        print('  %(stepper)s %(driver)s: ' % motor + values)
        if motor['driver'] == check_host.UNKNOWN:
            print('    No supported driver found for this motor.')
        if motor['autotune_tmc']:
            print('    klipper_tmc_autotune can override these settings at startup.')
            carry = motor.get('autotune_carry_over')
            if isinstance(carry, list):
                if carry:
                    print('    Before removing [autotune_tmc %(stepper)s], set in existing '
                          '[%(driver)s %(stepper)s] (replace any of these lines already there), '
                          'then RESTART (if homing sensorless, re-tune StallGuard before G28):'
                          % motor)
                    print('# In existing [%(driver)s %(stepper)s] '
                          '(replace any of these lines already there):' % motor)
                    for line in carry:
                        print(line)
                else:
                    print('    No driver_* lines to carry over before removing [autotune_tmc %(stepper)s] '
                          'and running RESTART.' % motor)
        print('    Current reported by driver: %s' % motor['status_run_current'])
        defaults = motor['different_from_tuner_defaults']
        if isinstance(defaults, dict) and defaults:
            print('    Differs from the tuner reference: ' +
                  ', '.join('%s (reference %s)' % item for item in defaults.items()))


def show_run(run):
    print('Motor %(motor)s, TMC%(driver)s, %(mode)s' % run)
    if run['mode'] in ('verify', 'repeatability'):
        if 'motor_settings' in run:
            print('  Loaded current %(run_current)s A, microsteps %(microsteps)s, '
                  'interpolate %(interpolate)s' % run['motor_settings'])
        if 'live_run_current' in run:
            print('  Current reported by driver: %s' % run['live_run_current'])
        if 'setup' in run:
            print('  Slope control: %s' % run['setup']['slope_control'])
        for line in run['lines']:
            print('  ' + line)
        if run['mode'] == 'verify':
            print('  ' + run['verdict'])
        else:
            good = sum(valid_move(row) for row in run['records'] if row['kind'] == 'move')
            print('  %d of %d valid moves at %d mm/s.' % (good, run['moves'], run['speed']))
        return
    q = run['quality']
    for stepper, settings in run['recorded'].get('motor_settings', {}).items():
        print('  %s at the time of this run: ' % stepper +
              ' '.join('%s=%s' % (key, settings[key])
                       for key in ('run_current', 'microsteps', 'interpolate', 'slope_control')
                       if key in settings))
    print('  %(ok)d recorded, %(failed)d failed, %(invalid)d invalid, %(duplicates)d duplicate, '
          '%(overflow_flags)d with overflow flags' % q)
    if q['missing'] is not None:
        print('  Missing from plan:', q['missing'])
    if run['issues']:
        print('  Check:', ', '.join(run['issues']))
    if 'replay' in run:
        if run['replay'] == 'incomplete':
            print('  Incomplete scan. No speed recommendation.')
        else:
            label = 'Map peaks' if run['mode'] == 'resonance-map' else 'Peaks in the tuning filter'
            print('  %s (mm/s):' % label, ', '.join(map(str, run['peaks'])) or 'none')
            if run.get('recommended_speed'):
                print('  Replayed tuning speed: %d mm/s' % run['recommended_speed'])
            points = run['checkpoints']
            if points:
                print('  Suggested verification speeds (no comparison performed):')
                for point in points:
                    flag = ' [uncertain]' if point['uncertain'] else ''
                    print('    %(speed)d mm/s: %(reason)s' % point + flag)
            if len(points) == 1:
                print('  One speed cannot show whether the result holds at other speeds.')
            elif not points:
                print('  No verification speeds found.')
    else:
        if run['speeds']:
            print('  Speeds (mm/s):', ', '.join(map(str, run['speeds'])))
        if run.get('winner'):
            print('  Recorded winner:', ' '.join('%s=%d' % (key.upper(), value)
                                                  for key, value in run['winner'].items()))
            if run['issues']:
                print('  Review the original log before using this result.')
        for label, sides in run['directions'].items():
            print('  %s moves: %d forward, %d reverse' %
                  (label, sides['forward']['count'], sides['reverse']['count']))
        if not run['final_comparisons']:
            print('  No verified final pairs by speed and direction.')
        for row in run['final_comparisons']:
            reference = row['reference']
            if reference == 'default':
                stock = tmc.DRIVERS[run['driver']].default.fields()
                reference = ('Klipper defaults' if run['compared']['default'] == stock
                             else 'custom Demo baseline')
            print('  %(speed)d mm/s %(direction)s vs %(reference)s: %(change_pct)+.1f%% mean '
                  '(%(pairs)d pairs)' % dict(row, reference=reference))
            if 'repeatability' in row:
                print('    Range vs %s %s' % (reference, repeats.describe(row['repeatability'])))
        if run.get('whine_risk'):
            print('  Estimated whine risk:', ', '.join(
                name for name, risk in run['whine_risk'].items() if risk) or 'none flagged')


def read_runs(path, history):
    if path.suffix != '.json':
        return [check_results.summarize(path)]
    run = check_results.read_run(path)
    if run.get('mode') == 'repeatability':
        earlier = run.get('history', []) if history else []
        if not isinstance(earlier, list) or len(earlier) >= repeatability_report.HISTORY_LIMIT:
            raise ValueError('Invalid repeatability history')
        runs = []
        for item in [*earlier, run]:
            try:
                runs.append(repeatability_report.public_run(item))
            except ValueError:
                runs.append({'error': 'unreadable_dataset'})
        return runs
    if history:
        raise ValueError('Expected repeatability.json')
    return [verification_report.public_run(run)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--offline', action='store_true', help='skip the local Moonraker query')
    choice = parser.add_mutually_exclusive_group()
    choice.add_argument('--host-only', action='store_true', help='show the current host without reading saved runs')
    choice.add_argument('--dataset', type=Path, help='inspect one run directory or one saved JSON run offline')
    choice.add_argument('--repeatability-history', action='store_true',
                        help='inspect only the last %d repeatability runs offline' % repeatability_report.HISTORY_LIMIT)
    parser.add_argument('--printer', type=int, help='optional numeric label, e.g. 1 or 2')
    parser.add_argument('--report', action='store_true', help='write a new private JSON file in ~')
    args = parser.parse_args(argv)
    if args.host_only and (args.offline or args.report or args.printer is not None):
        parser.error('--host-only cannot be combined with --offline, --printer or --report')
    if args.printer is not None and not 1 <= args.printer <= 99:
        parser.error('--printer takes a number from 1 to 99')
    report = dict(schema=1, check_version=tool_version(), runs=[])
    if args.printer is not None:
        report['printer'] = args.printer
        print('Printer label:', args.printer)
    print('Read-only check. No printer commands or uploads.')
    if not (args.offline or args.dataset or args.repeatability_history):
        report['host'] = check_host.snapshot(warn=print)
        show_host(report['host'])
        if args.host_only:
            return 0
    print('Saved runs have their own settings. These results cannot verify print quality.')
    try:
        if args.dataset:
            paths = [args.dataset.expanduser()]
        elif args.repeatability_history:
            paths = [RESULTS_HOME / 'repeatability.json']
        else:
            paths = latest_runs(RESULTS_HOME / 'datasets')
            for name in ('verification.json', 'repeatability.json'):
                path = RESULTS_HOME / name
                if path.exists() or path.is_symlink():
                    paths.append(path)
    except (OSError, RuntimeError):
        print('Cannot list saved runs. Check access or use --dataset.', file=sys.stderr)
        return 1
    if not paths:
        print('No saved runs found. This is normal before the first measurement.')
    for path in paths:
        print('Reading', _public_reading_label(path))
        try:
            runs = read_runs(path, args.repeatability_history)
        except ValueError as exc:
            print('  Cannot check run:', exc)
            report['runs'].append({'error': 'unreadable_dataset'})
            continue
        for run in runs:
            report['runs'].append(run)
            if 'error' in run:
                print('  Cannot check run %d. Invalid repeatability series.' % len(report['runs']))
            else:
                show_run(run)
    if args.report:
        prefix = 'chopper-check-' + ('%d-' % args.printer if args.printer else '')
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=Path.home(), prefix=prefix,
                                             suffix='.json', delete=False) as out:
                json.dump(report, out, indent=2, allow_nan=False)
                out.write('\n')
        except OSError:
            print('Cannot write the report. Check home directory permissions and free space.',
                  file=sys.stderr)
            return 1
        print('Review before sharing:', out.name)
    return int(any('error' in run for run in report['runs']))


if __name__ == '__main__':
    sys.exit(main())
