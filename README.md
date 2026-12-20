# chopper-autotune

[Русский](README_RU.md) · [Install](#install) · [Tune and verify](#usage) · [Check a printer or run](docs/CHECK.md) · [Commands](docs/COMMANDS.md) · [![tests](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

Chopper Autotune measures toolhead vibration to tune TMC spreadCycle settings on your Klipper printer. Compare them with yours at the speeds you use before deciding what to save. **Less vibration doesn't guarantee quieter motors or a better print.**

| KlipperScreen → More → Chopper | Speed scan and selected peak |
| --- | --- |
| [![Chopper controls for tuning and reviewing results](docs/images/panel-main.png)](docs/images/panel-main.png) | [![Vibration by belt speed, with the tuning speed marked](docs/images/report-speed.png)](docs/images/report-speed.png) |

*The screenshots use [simulated measurements](docs/IMAGES.md). Select an image to enlarge it.*

| Method | How you choose |
| --- | --- |
| [Klipper TMC Autotune](docs/SETUP.md#with-klipper_tmc_autotune) | The module calculates settings from the motor specifications. |
| Manual tuning | You compare plots of your measurements and pick settings. |
| Chopper Autotune | Tune uses vibration at one speed. Verify compares the result with your settings at several speeds. |

## Prerequisites

- One instance of Klipper v0.13+ or Kalico v2026.08.00+, Moonraker, Python 3.9+ and config files in `~/printer_data/config`. CoreXZ is unsupported.
- TMC2130, 2208, 2209, 2240, 2660 or 5160 drivers. Verify and Repeatability can't run with a TMC2660 on X or Y.
- A [rigidly mounted toolhead accelerometer](docs/SETUP.md#prerequisites). In the Klipper console, check that `ACCELEROMETER_QUERY` returns readings. Aim for around 100 or less with `MEASURE_AXES_NOISE`.

Before moving the printer, check the notes for [custom `G28`](docs/SETUP.md#homing-and-driver-temperature) and [X/Y offsets](docs/COMMANDS.md). Verify needs one motor on the selected axis. See [AWD](docs/AWD.md) for paired motors. [klipper_tmc_autotune](docs/SETUP.md#with-klipper_tmc_autotune) prevents Verify and Save on motors it controls.

## Install

Already running this version? [Check the macros](#usage). Otherwise, review the [prerequisites](#prerequisites) and wait for prints and measurements to finish. A paused print still counts as busy. Keep the print queue empty until setup finishes. Connect over SSH as the printer user. You need Git and a working local Moonraker.

**Older installation?** Update through Moonraker while idle before running the commands below. Earlier installers may restart Klipper without asking. Moonraker can also restart services during updates.

<a name="check-before-installing"></a>

<details>
<summary>Optional check before installation</summary>

Clone once if `~/chopper-autotune` doesn't exist.

```sh
git clone https://github.com/anton-vinogradov/chopper-autotune.git ~/chopper-autotune
```

Run the read-only check over SSH. It queries Moonraker at `127.0.0.1:7125` and reads saved runs without sending printer commands.

```sh
python3 ~/chopper-autotune/check.py
```

[Read the report](docs/CHECK.md). Before your first run, `No saved runs found` is normal. If X/Y settings are missing, check Klipper and Moonraker. Continue with **Existing clone** below.

</details>

**Choose one command.** The installer adds the macros to `printer.cfg` and enables `FORCE_MOVE` unless you've overridden it. It may ask for `sudo` to install packages. Restarting services requires separate consent.

**First install** if you don't have `~/chopper-autotune` yet

```sh
git clone https://github.com/anton-vinogradov/chopper-autotune.git ~/chopper-autotune && bash ~/chopper-autotune/install.sh
```

**Existing clone** after the optional check, for repair or after a [Moonraker update](docs/SETUP.md#updates)

```sh
bash ~/chopper-autotune/install.sh
```

**Update a clean main branch and reinstall** if you already have this script

```sh
bash ~/chopper-autotune/scripts/get.sh
```

On older versions, update through Moonraker while idle, then run `install.sh`. Moonraker may restart services independently.

Read the messages before agreeing to a restart. Press Enter to decline. To skip the question and leave services running, add `--no-restart`. [Resolve warnings](docs/SETUP.md#repair-an-interrupted-setup) first. If you postponed the restart, [restart only the active services](docs/SETUP.md#restart-services) when idle.

## Usage

After Klipper starts, wait ten seconds **before any Chopper command**. Check the console and display for name conflicts or `Clash`. [Fix conflicting macro includes](docs/SETUP.md#macro-name-conflicts) first. Another tool can move the printer even with `DRY_RUN=1`.

### 1. Preview the plan

Open the Klipper console in Mainsail or Fluidd. This preview covers both motors without moving the printer.

```gcode
CHOPPER_TUNE DRY_RUN=1
```

Check travel and warnings. Read both `Plan` lines per motor. The first `ETA` covers the speed scan, the second the register search. The search estimate assumes 60 mm/s until the scan finds a peak. To test just one motor, add `MOTOR=A` (`stepper_x`) or `MOTOR=B` (`stepper_y`) to both the preview and the console command in step 2.

### 2. Tune without saving

Tune without saving and Verify change registers temporarily. They leave the config untouched and Klipper running. Keep a sample print and its G-code for comparison. Clear the bed. Check that X/Y offsets are zero for single-motor moves. Home all axes with `G28` and check nozzle clearance along the entire path. Stay with the printer.

- **KlipperScreen** — **More → Chopper → Tune** asks you to confirm both motors.
- **Console** — `CHOPPER_TUNE` **starts motion immediately** for both motors.

Check progress with `CHOPPER_STATUS`. After `started`, the tool still needs to check the printer and drivers. Wait for the final result.

After **Stop** or `CHOPPER_STOP`, the printer can still move to park. **Use the printer’s emergency stop if there’s immediate danger.** After a failure, [check the log, drivers with `DUMP_TMC`, cooling and axis positions](docs/SETUP.md#homing-and-driver-temperature). After a thermal stop, let the drivers cool. Confirm the original registers are back before homing or testing again.

<a name="review"></a>
<a name="check-the-result-before-saving"></a>

### 3. Compare at several speeds

Open **Results** or read `vs yours` in the console. Minus means less vibration, plus means more. Under `Mean vs yours by direction`, compare `forward` and `reverse` separately. [A good average](docs/COMMANDS.md#chopper_tune) can hide a worse return stroke.

If Tune says `unchanged`, skip Verify for that motor. You don't need to repeat Tune. Keep your settings if there was no clear peak or no comparison with yours.

1. For each proposed change, tap **Verify A** or **Verify B**, or preview with [`CHOPPER_VERIFY MOTOR=A`](docs/COMMANDS.md#chopper_verify) in the console. Use `MOTOR=B` for B.
2. Check the speeds and move count. With just one speed the panel hides Verify. To add speeds, use the console, for example `CHOPPER_VERIFY MOTOR=A SPEEDS=25,50`. Enter your belt speeds in whole mm/s within the scan range.
3. Check the sensor mount and clearance. **Confirming starts motion.** Accept the plan on screen or send the entire Verify command with its `REVIEW` code. Reopen **Results** or read the console after each check.

**Keep your settings** if either direction gets worse at a speed you use. Do the same for unclear or missing results. **Keep settings** closes Results without saving or invalidating the confirmation code.

If [readings vary](docs/CHECK.md#repeatability), [`CHOPPER_REPEATABILITY`](docs/COMMANDS.md#chopper_repeatability) tests one speed with fixed settings. Motion starts only after you confirm the plan.

| Results after Tune and Verify | Register map for a saved run |
| --- | --- |
| [![Results with the verdict and available actions](docs/images/panel-results.png)](docs/images/panel-results.png) | [![Vibration by TBL and TOFF for motor A](docs/images/report-registers.png)](docs/images/report-registers.png) |

[`CHOPPER_ANALYZE MOTOR=A`](docs/COMMANDS.md#chopper_analyze) builds the map from a saved set of measurements for A. In Mainsail or Fluidd, download `report.html` from that run’s folder under `config/chopper-autotune/datasets/`. The speed scan has its own [report](docs/COMMANDS.md#chopper_find_speed).

### 4. Save only the result you checked

To keep your settings, stop here. **Save backs up the config, writes the changes and restarts Klipper.** Use the motors exactly as offered. A new Tune changes the confirmation code.

- **Results** — check the motors on **Save A**, **Save B** or **Save AB**. Confirm only if there are no warnings.
- **Console** — copy the full [`CHOPPER_SAVE`](docs/COMMANDS.md#chopper_save) command from Tune with its `MOTOR` and `REVIEW`. Add `DRY_RUN=1` to preview. If the run and registers match and there are no warnings, send the original command. Never substitute `AB` or drop `REVIEW`. You could save another result.

After the restart, home again with `G28`. Print the same G-code at the same motor current and compare the parts. If the print gets worse, undo the change before saving anything else.

**To compare sound**, clear the bed and check [Show requirements for X/Y offsets and bed mesh](docs/COMMANDS.md#chopper_demo). **Show** (`CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2`) moves both motors and compares loaded registers with Klipper defaults.

Restore restarts Klipper if it changes the config. To undo the **last save** for every motor it changed, use **Restore → Backup** or [`CHOPPER_RESTORE BACKUP=1`](docs/COMMANDS.md#chopper_restore). For several saves, **Restore → Undo all** or [`CHOPPER_RESTORE ALL=1`](docs/COMMANDS.md#chopper_restore) shows a preview. Check the date, files and values before confirming. If recovery fails, stop and compare the save journal with the backups.

### Advanced

[![Advanced tools on KlipperScreen](docs/images/panel-advanced.png)](docs/images/panel-advanced.png)

[Advanced](docs/WORKFLOW.md#advanced) includes **Belts**, **Current**, **Envelope**, **Motor A**, **Motor B** and **Map**. **Extruder heats the hotend to 200 °C and feeds filament.** Stay with the printer and check that the heater turns off.

<details>
<summary>Sensor limits, motor whine and diagnostics</summary>

The [reference printer](docs/SCIENCE.md) uses CoreXY, TMC2209 drivers and an ADXL345. The accelerometer can't tell how loud the motor sounds. [`AUDIBLE_KHZ` and `SKIP_AUDIBLE=1`](docs/COMMANDS.md#chopper_tune) use an estimated switching frequency. Listen to the result yourself.

For diagnostics over SSH, run [`python3 ~/chopper-autotune/check.py --offline`](docs/CHECK.md). Match the run directory to `tune.log`. To share a report, add `--report` and inspect the file before sending it.

</details>

## Contents

- <a name="command-reference"></a>[Command reference](docs/COMMANDS.md) · [Stop](docs/COMMANDS.md#chopper_stop) · [Restore](docs/COMMANDS.md#chopper_restore)
- <a name="macro-name-conflicts"></a><a name="with-klipper_tmc_autotune"></a>[Macro name conflicts](docs/SETUP.md#macro-name-conflicts) · [With klipper_tmc_autotune](docs/SETUP.md#with-klipper_tmc_autotune)
- <a name="two-motors-on-one-axis-awd"></a>[Two motors on one axis (AWD)](docs/AWD.md)
- <a name="the-plan--getting-the-most-out-of-your-printer"></a><a name="the-simple-way--one-command"></a><a name="from-the-touchscreen--klipperscreen"></a><a name="the-manual-way--step-by-step"></a>[Tuning order and current](docs/WORKFLOW.md) · [KlipperScreen](docs/WORKFLOW.md#from-the-touchscreen--klipperscreen) · [Manual tuning](docs/WORKFLOW.md#the-manual-way--step-by-step)
- <a name="if-mainsail-is-slow-to-start"></a><a name="which-runs-keep-raw-samples"></a><a name="two-runs-by-design"></a>[Slow Mainsail startup](docs/WORKFLOW.md#if-mainsail-is-slow-to-start) · [Raw samples](docs/WORKFLOW.md#which-runs-keep-raw-samples)
- <a name="why"></a><a name="the-problem"></a><a name="the-approach"></a><a name="how-it-works-today"></a><a name="datasheet-driven-scoring-not-just-measurement"></a><a name="the-science"></a>[How tuning works](docs/METHOD.md) · [Experiments](docs/SCIENCE.md) · [Research log](docs/CHRONICLE.md)
- <a name="stack"></a><a name="roadmap"></a><a name="prior-art--credits"></a><a name="datasheets"></a>[Stack](docs/METHOD.md#stack) · [Roadmap](docs/METHOD.md#roadmap) · [Prior art & credits](docs/METHOD.md#prior-art--credits) · [Datasheets](docs/METHOD.md#datasheets)

## License

[MIT](LICENSE.TXT)
