# chopper-autotune

[Русский](README_RU.md) · [Check your printer or a saved run](docs/CHECK.md) · [Command reference](docs/COMMANDS.md)

chopper-autotune helps reduce motor vibration on a Klipper printer. It tries different TMC spreadCycle settings and measures the vibration at the toolhead. The reference printer uses CoreXY, TMC2209 drivers and an ADXL345. A motor can sound louder even when vibration drops.

[![tests](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

## Prerequisites

- One Klipper instance (v0.13+ or Kalico v2026.08.00+), Moonraker, Python 3.9+ and config files in `~/printer_data/config`.
- TMC2130, 2208, 2209, 2240, 2660 or 5160 and a firmly mounted toolhead accelerometer. Check that `ACCELEROMETER_QUERY` returns readings and `MEASURE_AXES_NOISE` is around 100 or lower. See [supported setups](docs/SETUP.md#prerequisites). CoreXZ is unsupported.
- For [two motors on one axis](docs/AWD.md), [klipper_tmc_autotune](docs/SETUP.md#with-klipper_tmc_autotune) or [custom homing](docs/SETUP.md#homing-and-driver-temperature), read the linked notes before moving the printer.

## Check before installing

Connect to the printer host over SSH as your regular user. If the tool is installed, skip the clone. If `check.py` is missing, update through Moonraker while the printer is idle.

```sh
git clone https://github.com/anton-vinogradov/chopper-autotune ~/chopper-autotune
```

Run the check over SSH. It needs no package installation, reads saved runs and queries Moonraker at `127.0.0.1:7125`. It sends no printer commands.

```sh
python3 ~/chopper-autotune/check.py
```

[Read the results or check a saved run offline](docs/CHECK.md). Before the first run, `No saved runs found` is normal. If X/Y settings are missing, check Klipper and Moonraker before continuing. To share a report, add `--report` and inspect the new file in your home directory before attaching it.

Already installed? [Check the macros before the first run](#usage).

## Install

Wait until the printer is idle. The installer adds an include to `printer.cfg`, enables `FORCE_MOVE` unless overridden and restarts Klipper. Run over SSH.

```sh
bash ~/chopper-autotune/install.sh
```

## Usage

After Klipper starts, wait ten seconds and check for [Macro name conflicts](docs/SETUP.md#macro-name-conflicts). A conflicting macro can launch another tool even if you pass `DRY_RUN=1`.

Use the **Klipper console** in Mainsail or Fluidd. Start with A (`stepper_x`). B is `stepper_y`. Run one command at a time. A `started` message means the job is still running.

1. Preview the plan with `CHOPPER_TUNE MOTOR=A DRY_RUN=1`. This does not move the printer. Check the planned travel and warnings in `~/printer_data/config/chopper-autotune/tune.log` before continuing. The plan assumes 60 mm/s until the scan finds a peak. Each run replaces that log.
2. Clear the bed, home all axes with `G28` and check nozzle clearance across the whole path. Stay with the printer. Use `CHOPPER_STOP` for a normal stop. The printer can still move to home X/Y. For immediate danger use your printer’s emergency stop.
3. Run `CHOPPER_TUNE MOTOR=A`. **Motion starts without confirmation.** This measures vibration and leaves the config unchanged. Use `CHOPPER_STATUS` for progress and wait for the final message.

If a run fails, check the log and driver state (`DUMP_TMC STEPPER=stepper_x` for A) before homing. After a thermal stop, let the drivers cool and check cooling first. [Stop and recovery](docs/SETUP.md#homing-and-driver-temperature)

<a name="review"></a>

## Check the result before saving

Read `tune.log`. Over SSH, [check the saved runs](docs/CHECK.md) with `python3 ~/chopper-autotune/check.py --offline`. Match the directory to the one in the log. The check summarizes recorded moves. Print quality needs a test print.

If there was no clear peak, a move failed or the comparison against your current settings was skipped, leave the config as it is. The KlipperScreen Tune button uses `SAVE=1`, so use the console to review results before saving. [How the four rounds work](docs/COMMANDS.md#chopper_tune)

- If the result warrants a change, run `CHOPPER_SAVE MOTOR=A DRY_RUN=1` for a preview. Check the run and registers shown. An interrupted run with no measurements can leave an older result selected.
- If they match, run `CHOPPER_SAVE MOTOR=A`. When it changes the config, it makes a backup and restarts Klipper. Home again after the restart. Check a typical print. Repeat for B with `MOTOR=B`.
- To undo the **last save** use `CHOPPER_RESTORE BACKUP=1`. It covers every motor in that save. Older backups can replace entire files and discard later edits. Read the [restore instructions](docs/COMMANDS.md#chopper_restore) first.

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
