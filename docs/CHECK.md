# Check a printer or replay saved measurements

[Quick start](../README.md) · [Русский](CHECK_RU.md)

Connect to the printer host over SSH as the user who runs the tuner. If you have no checkout yet, [clone the project](../README.md#check-before-installing). You need Python 3.9 or later. Run this in the SSH terminal.

```sh
python3 ~/chopper-autotune/check.py
```

The check reads settings and saved measurements. It sends no G-code, moves no motors, uses no heaters and leaves the configuration alone. You can run it without stopping a print, homing or reinstalling. It never uploads anything.

## Before the first measurement

- `No saved runs found` is normal on a new setup.
- Check the kinematics, drivers for `stepper_x` and `stepper_y`, microsteps, interpolation and current. `Accelerometer configured: True` means the configuration mentions a sensor. [Check its mounting and readings separately](../README.md#prerequisites).
- `unknown` means the information is unavailable. For `No X/Y settings available`, check Klipper status in Mainsail or Fluidd and local Moonraker access. The script only makes GET requests to `127.0.0.1:7125`. A different port or required authentication can prevent access. Keep authentication enabled. You can still check saved runs.

For example, `toff=5*` and `toff (reference 3)` mean the configuration specifies 5 and the tuner's reference for this driver is 3. An explicit setting can match the default and still have a star. The check cannot identify who edited a file. There is no common default for `microsteps` or `run_current`.

`settings` shows what Klipper loaded at startup. `explicit` lists options present in the configuration. `different_from_tuner_defaults` gives the **reference** values for registers and interpolation where these differ. `status_run_current` comes from driver status when available. It is not a meter reading. Macros and klipper_tmc_autotune can change registers after startup. The check does not read them from the chip.

Once you understand the settings, continue with [installation](../README.md#install) or [a dry run](../README.md#usage). The check cannot establish safe travel.

## Check a particular run

By default the script looks in `~/printer_data/config/chopper-autotune/datasets`. It checks the most recently written run with a standard folder name for each motor and run type. A resumed run keeps its old folder name. It covers speed scans, resonance maps, register searches and single-motor demos. Match the `Reading` line to your log. If a folder is unreadable, the check reports the error and never substitutes an older result.

Add `--offline` to skip Moonraker. For one run, copy the folder path containing `manifest.json` and `measurements.jsonl` from your log. Replace the last folder name in this motor B example.

```sh
python3 ~/chopper-autotune/check.py --dataset ~/printer_data/config/chopper-autotune/datasets/20261215_155650_speed_y
```

`--dataset` always skips the printer connection. You can copy just these two files to a Linux or macOS computer running the check. It needs neither `raw.sqlite3` nor CSV files.

| Output | Meaning |
| --- | --- |
| `Replayed tuning speed: 104 mm/s` | The saved scores yield 104 as the speed to tune at. You can print at other speeds. |
| `Peaks (mm/s): none` | No clear peak meets the [selection rules](COMMANDS.md#chopper_find_speed). |
| `Incomplete scan` | Check for missing, failed, duplicate or invalid moves, overflow warnings and deviations from the plan. There is no recommendation. An extended scan may exceed its original plan. |
| `Recorded winner` | The search recorded this combination. Check the comparison in `tune.log` before [saving](../README.md#review). |
| `validation_incomplete` | The final check did not finish. [How to resume the search](COMMANDS.md#chopper_analyze). |
| `cleanup_incomplete` | The run stopped before it could confirm cleanup. Check [the log and printer settings](SETUP.md#homing-and-driver-temperature) before homing. You can inspect the run. Saving and applying it are blocked. |

In the JSON file, `host` describes the machine at check time and `runs[].recorded` describes each original plan. For new runs, `runs[].recorded.motor_settings` and the run log show the `run_current`, `microsteps` and `interpolate` settings Klipper had loaded. Older datasets lack this field. Do not fill the gap with today’s values from `host`. `curve` lists speed and median vibration pairs. `directions` gives counts and mean vibration for each direction. It pools repeats and speeds, so it cannot establish a gain in the final rounds.

## Share a report

1. Run the command below on printer 1. On the second host replace `1` with `2`. This labels the file and never switches hosts. You can omit `--printer 1` for a single printer.
2. Open the file named after `Review before sharing`. Each `--report` creates a new owner-only file `~/chopper-check-…json`. For one saved run, add `--report` to the `--dataset` command.
3. Review the file, copy it to your computer via SFTP and attach it to the issue if you are comfortable publishing it. You can delete the copy in your home directory.

```sh
python3 ~/chopper-autotune/check.py --printer 1 --report
```

The report includes OS, software and firmware versions, architecture, motor settings and measurement summaries. It excludes hostnames, addresses, paths, serial numbers, macros and raw sensor samples. The terminal does show paths, so share the reviewed JSON. Keep `printer.cfg` private.

Mention the motor, what you expected and what happened. If you already printed the same model with both settings, describe any difference in noise and surface finish. There is no need to run new moves, change current or save settings for an issue.
