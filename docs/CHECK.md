# Check a printer or replay saved measurements

[Quick start](../README.md) · [Русский](CHECK_RU.md)

Connect to the printer host over SSH as the user who runs the tuner. If you have no checkout yet, [clone the project](../README.md#check-before-installing). You need Python 3.9 or later. Run this in the SSH terminal.

```sh
python3 ~/chopper-autotune/check.py
```

The check reads settings and saved measurements. It sends no G-code, moves no motors, uses no heaters and leaves the configuration alone. You can run it without stopping a print, homing or reinstalling. It never uploads anything.

## Before the first measurement

- `No saved runs found` is normal on a new setup.
- Check the kinematics, drivers for `stepper_x` and `stepper_y` (or anonymized `generic_x_stepper_1`, `generic_y_stepper_1`, … on `generic_cartesian`, so custom carriage, folder and `[stepper <name>]` identifiers never enter terminal output or `--report` JSON), microsteps, interpolation and current. `Accelerometer configured: True` means the configuration mentions a sensor. [Check its mounting and readings separately](../README.md#prerequisites).
- `unknown` means the information is unavailable. For `No X/Y settings available`, check Klipper status in Mainsail or Fluidd and local Moonraker access. The script only makes GET requests to `127.0.0.1:7125`. A different port or required authentication can prevent access. Keep authentication enabled. You can still check saved runs.

When you use `--report`, the JSON field `host.warnings` lists codes for these two terminal warnings.

| Code | What to check |
| --- | --- |
| `unsupported_corexz` | The X motors also move Z. Do not run X/Y tuning on this printer. |
| `ambiguous_accelerometer` | The tuner cannot choose between sensors. Check `accel_chip_x` and `accel_chip_y` in `[resonance_tester]`. |

An empty list can also mean the settings were unavailable. Older reports may omit `warnings`. With `--offline` or `--dataset`, the report omits `host` entirely.

Beacon appears in the sensor list only when selected in `[resonance_tester]`. If two section names differ only in case, the check leaves `explicit` as `unknown`.

For example, `toff=5*` and `toff (reference 3)` mean the configuration specifies 5 and the tuner's reference for this driver is 3. An explicit setting can match the default and still have a star. The check cannot identify who edited a file. There is no common default for `microsteps` or `run_current`.

`settings` shows what Klipper loaded at startup. `explicit` lists options present in the configuration. `different_from_tuner_defaults` gives the **reference** values for registers and interpolation where these differ. `status_run_current` comes from driver status when available. It is not a meter reading. Macros and klipper_tmc_autotune can change registers after startup. The check does not read them from the chip. On a supported X/Y driver with `[autotune_tmc …]`, `autotune_carry_over` lists the `[tmc…]` lines to copy before removing `[autotune_tmc …]`. After `RESTART`, re-tune sensorless StallGuard homing before `G28`.

Once you understand the settings, continue with [installation](../README.md#install) or [a dry run](../README.md#usage). The check cannot establish safe travel.

## Check a particular run

By default the script looks in `~/printer_data/config/chopper-autotune/datasets`. It checks the most recently written run with a standard folder name for each motor and run type. A resumed run keeps its old folder name. It covers speed scans, resonance maps, register searches and single-motor demos. Match the `Reading` line to your log. If a folder is unreadable, the check reports the error and never substitutes an older result.

Add `--offline` to skip Moonraker. For one run, copy the folder path containing `manifest.json` and `measurements.jsonl` from your log. Replace the last folder name in this motor B example.

```sh
python3 ~/chopper-autotune/check.py --dataset ~/printer_data/config/chopper-autotune/datasets/20261215_155650_speed_y
```

`--dataset` always skips the printer connection. You can copy just these two files to a Linux or macOS computer running the check. It needs neither `raw.sqlite3` nor CSV files.

The check also recalculates the most recent [Verify comparison](COMMANDS.md#chopper_verify) from the recorded moves. To inspect just that file offline, run `python3 ~/chopper-autotune/check.py --dataset ~/printer_data/config/chopper-autotune/verification.json`. The next confirmed verification replaces it. Use `--report` for a summary you can review before sharing.

| Output | Meaning |
| --- | --- |
| `Replayed tuning speed: 104 mm/s` | The saved scores yield 104 as the speed to tune at. You can print at other speeds. |
| `Peaks in the tuning filter (mm/s): none` | No clear peak meets the [selection rules](COMMANDS.md#chopper_find_speed). |
| `Suggested verification speeds` | The tuning speed and peaks worth checking, including peaks that rise at least 15% of their own height above the higher surrounding valley. A coarse scan can miss a peak. No comparison runs here. |
| `Incomplete scan` | Check for missing, failed, duplicate or invalid moves, overflow warnings and deviations from the plan. There is no recommendation. An extended scan may exceed its original plan. |
| `Recorded winner` | The search recorded this combination. Check the comparison in `tune.log` before [saving](../README.md#review). |
| `validation_incomplete` | The final check did not finish. [How to resume the search](COMMANDS.md#chopper_analyze). |
| `cleanup_incomplete` | The run stopped before it could confirm cleanup. Check [the log and printer settings](SETUP.md#homing-and-driver-temperature) before homing. You can inspect the run. Saving and applying it are blocked. |

For TMC2240, `slope_control=2*` means the configuration explicitly sets `driver_SLOPE_CONTROL` to 2. Klipper defaults to 0. If this setting changed, repeat Tune before saving.

In the JSON file, `host` describes the machine at check time and `runs[].recorded` describes the original run. Check `runs[].recorded.motor_settings` or the run log for the loaded `run_current`, `microsteps`, `interpolate` and, on TMC2240, `slope_control`. An older run may show `unknown` or omit a setting. Do not fill the gap with today’s values from `host`.

`overflow_flags` counts moves with reported sensor losses, including buffer overflows and decoding errors. The check excludes these readings. If a valid retry replaced every flagged move, `all_overflows_retried` is true. `curve` lists speed and median vibration pairs. `directions` gives counts and mean vibration for each direction. It pools repeats and speeds, so it cannot establish a gain in the final rounds.

### Did one direction get worse?

Look for a line like `60 mm/s reverse vs yours: +100.0% mean (4 pairs)`. At 60 mm/s the return stroke averaged twice the vibration on your original registers. A negative percentage means less vibration. These are measurements without scoring penalties. A lower mean can still include a round that got worse.

The check pairs the selected settings with your original settings (`yours`), Klipper defaults (`defaults`) or the rechecked candidate (`candidate`) if it lost. Identical sets appear once. `defaults (TPFD unchanged)` keeps the configured TPFD. A single-motor DEMO compares the tuned settings with its own reference, which can come from `DEFAULT=`.

In the JSON report, `final_comparisons` separates speeds and directions. Check `round_pct` for each round and `change_pct` for the percentage change between the two overall means. `pairs` counts matched moves. `clicks` gives counts for the two sets, or `null` if missing. For searches, `final_sets` identifies the registers. `whine_risk` flags a frequency estimate below the recorded threshold. The check cannot measure sound.

`No verified final pairs` means the check cannot establish a full comparison. Look for issues above it. Older searches lack the final round markers. Keep the original result separate from the pooled averages.

### Verify example

In [#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7788203828), motor B vibrated less at 98 mm/s but more at 50 mm/s. Readings at 26 mm/s were close to the noise floor. Here is how the current version shows the increase on the return stroke at 50 mm/s.

| Where | What to look for |
| --- | --- |
| Klipper console | `Verify B. Keep your settings. Vibration was higher in all rounds at 50 mm/s reverse (mean +32.4%).` |
| KlipperScreen → **Results** | `Verify B. Vibration rose at 50 mm/s reverse (+32.4%). Keep your settings.` |
| `check.py --report` | Find `"mode": "verify"` and `"motor": "B"` in the same `runs` entry. It shows `"outcome": "keep"`. Under `comparisons`, look for `"speed": 50`, `"direction": "reverse"` and `"change_pct": 32.4`. |

On the panel, tap **Keep settings** to exit without saving. The [Verify](COMMANDS.md#chopper_verify) comparison leaves the configuration unchanged. Beneath the verdict and in **Results**, Verify also lists manual commands to check the second peak. Nothing starts on its own. You can run `CHOPPER_TUNE MOTOR=B SPEED=50` without `SAVE=1`; manual `SPEED=` skips the scan and replaces the current Tune review. If that run picks different registers, preview the other peaks with `CHOPPER_VERIFY MOTOR=B SPEEDS=26,98` before saving.

## Repeatability

A range describes repeated readings with the same registers, speed and direction. In the final rounds of Tune, `forward 1.73% vs 3.91%` means the selected settings varied less on the forward stroke than the reference. Check the reference label. Verify compares the candidate with your original settings.

Subtract the lowest reading from the highest and divide by the median of those readings. Each reading is the vibration magnitude for one move. The reported gain uses means. A range of 3% does not imply a sensor accuracy of ±3%.

- `mean change within range` means the difference between the two means fits inside the larger observed range, in the original units. Inspect the individual rounds before trusting a small improvement.
- `near noise floor` means at least one reading in either set was at or below the 95th percentile at rest. Treat the percentages with caution. `noise floor unknown` means the rest reading was missing or unreliable.
- A single pair cannot establish a range. Without complete final rounds, the check skips the comparison. Earlier search moves cannot fill the gaps.

The JSON field `repeatability` is part of each Tune `final_comparisons` entry and each Verify `comparisons` entry. It gives the count, median, minimum, maximum, `range_pct` and `near_floor` for `selected` and `reference`. The two sets share one `within_range` flag. These observations do not change the winner, the Verify verdict or the Save checks.

### Share a fixed-settings series

After [CHOPPER_REPEATABILITY](COMMANDS.md#chopper_repeatability), the normal check includes the latest series. To share only that series, run

```sh
python3 ~/chopper-autotune/check.py --dataset ~/printer_data/config/chopper-autotune/repeatability.json --report
```

The printer keeps up to eight recent series in that single file, including interrupted tests. To include all eight if available, run `python3 ~/chopper-autotune/check.py --repeatability-history --report`. Both commands work offline and leave out the host and other tests. Review the new `chopper-check-…json` file before sharing. Keep the original `repeatability.json` local. It can contain a sensor name and error messages.

The report lists each series separately, oldest first. It includes the motor settings, sensor model, speed, acceleration, stroke length and measurement window. In `records` the rest reading comes first. Each move gives its direction, seconds from the start of capture (`elapsed_s`), vibration and available sample and loss counts. A failed or incomplete series has no range. The check recomputes the numbers from the recorded moves.

A maintainer can [replay the series offline](../tests/REPLAY.md) to see whether two labels on identical settings would appear to differ in Tune's final rounds. One series cannot establish how often that happens.

## Share a report

1. Run the command below on printer 1. On the second host replace `1` with `2`. This labels the file and never switches hosts. You can omit `--printer 1` for a single printer.
2. Open the file named after `Review before sharing`. Each `--report` creates a new owner-only file `~/chopper-check-…json`. For one saved run, add `--report` to the `--dataset` command.
3. Review the file, copy it to your computer via SFTP and attach it to the issue if you are comfortable publishing it. You can delete the copy in your home directory.

```sh
python3 ~/chopper-autotune/check.py --printer 1 --report
```

The report includes OS, software and firmware versions, architecture, motor settings and measurement summaries. It excludes hostnames, addresses, paths, serial numbers, macros and raw sensor samples. The terminal does show paths, so share the reviewed JSON. Keep `printer.cfg` private.

Mention the motor, what you expected and what happened. If you already printed the same model with both settings, describe any difference in noise and surface finish. There is no need to run new moves, change current or save settings for an issue.
