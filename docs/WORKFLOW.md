# Tuning, touchscreen and data files

[Quick start](../README.md) · [Check](CHECK.md) · [Command reference](COMMANDS.md) · [Русский](WORKFLOW_RU.md)

[The manual way — step by step](#the-manual-way--step-by-step) · [From the touchscreen — KlipperScreen](#from-the-touchscreen--klipperscreen) · [If Mainsail is slow to start](#if-mainsail-is-slow-to-start) · [Which runs keep raw samples?](#which-runs-keep-raw-samples)

<a name="the-plan--getting-the-most-out-of-your-printer"></a><a name="the-simple-way--one-command"></a>

## Tuning order

The first run in the [quick start](../README.md) leaves your config unchanged. Use these steps if you also want to tune the current or the extruder. Run one command at a time and wait for the final message. After each restart, clear the bed and home all axes with `G28`.

1. **Belts.** Check for binding and match the belts with `CHOPPER_BELTS` before measuring.
2. **Tune.** Run `CHOPPER_TUNE` for both motors. The second motor starts from the first one's result. A goes first unless only B has a second motor. Check each result and preview `CHOPPER_SAVE MOTOR=AB DRY_RUN=1`. Save only the motors you verified.
3. **Current.** Record your working `run_current` settings. [CHOPPER_CURRENT](COMMANDS.md#chopper_current) estimates the current from free-air moves. On the reference rig, the skip threshold changed from 1.0–1.2 A to 0.42 A after tuning. Your printer may need more current in a print. Review the limits before using `CHOPPER_CURRENT SAVE=1`, which repeats the test and saves the result.
4. **Tune again** if the current changed. Repeat step 2 at the new current and check a representative print. If you lose steps, restore the previous currents manually, restart and retune. A later save replaces the backup.
5. **Extruder.** [CHOPPER_EXTRUDER](COMMANDS.md#chopper_extruder) heats the hotend with filament loaded and tunes the extruder motor.
6. **Input shaper.** Use Klipper's `SHAPER_CALIBRATE` and then `SAVE_CONFIG` or the Input Shaper panel in KlipperScreen.

On an axis with multiple motors, [skip the current test](AWD.md).

## Other checks

- **Envelope** (`CHOPPER_ENVELOPE`) — verify the speed/acceleration headroom with the endstop referee: on a healthy tuned rig the verdict is "the motor is not the limit", and your practical ceilings are hotend flow (speed) and ringing (acceleration).
- **Map** (`CHOPPER_MAP PRINT_SPEED=<yours>`) — check your cruise speed isn't parked on a motor resonance (the cause of VFAs) and see the quieter neighbours.
- **Show** (`CHOPPER_DEMO`) — hear the before/after any time.

**Stopping and restoring**

- **Stop** (`CHOPPER_STOP`) — stop the running job that moves the printer. See `CHOPPER_STOP` in the [command reference](COMMANDS.md#command-reference) for what the job undoes and switches off before it exits.
- **Undo** — the panel's **Restore** button (or `CHOPPER_RESTORE DEFAULTS=1` / `BACKUP=1`): stock chopper registers, or the old values of the registers and currents that the last save changed.

## The manual way — step by step

The [console example](../README.md#usage) uses automatic speed selection. To supply a speed yourself, run each step separately and wait for it to finish.

1. Run `CHOPPER_FIND_SPEED MOTOR=A`. To scan every 1 mm/s, use `CHOPPER_FIND_SPEED MOTOR=A STEP=1`. The default step is 2 mm/s. Check the peak in `find-speed.log`. Without a clear peak, the suggestion is the speed where vibration was highest.
2. Replace `58` with your speed in `CHOPPER_TUNE MOTOR=A SPEED=58 DRY_RUN=1`. Check the plan. Then run `CHOPPER_TUNE MOTOR=A SPEED=58` with that speed. Use `CHOPPER_STATUS` to follow progress.
3. Check `tune.log` and the report from `CHOPPER_ANALYZE MOTOR=A`. See the [checks before saving](../README.md#review) and [limits of live changes](COMMANDS.md#chopper_analyze) if you use `APPLY=1`. After saving and homing, `CHOPPER_DEMO MOTOR=A` plays defaults and saved settings in turn.
4. Repeat for `MOTOR=B` using its own resonance speed.

## From the touchscreen — KlipperScreen

If you run [KlipperScreen](https://github.com/KlipperScreen/KlipperScreen), `install.sh` adds a **Chopper** button to its **More** menu (it merges with your existing menu, nothing is rewritten). One tap opens a panel whose **numbered buttons are the plan, in order**:

- **1 Belts** → **2,4 Tune** → **3 Current** → **5 Extruder** — the sequence from [the plan](#tuning-order) above: the Tune button is deliberately numbered twice, steps 2 AND 4, because after Current you run it again (finish with Klipper's own Input Shaper panel afterwards). The Tune, Current and Extruder steps **save their result themselves** (backup first, one restart);
- **Envelope** — the optional speed/acceleration headroom check;
- **Restore** — the undo: choose **Klipper defaults** (stock chopper registers, tuning off; `run_current` stays) or **Backup** (the old values of the registers and currents that the last save changed; see `CHOPPER_RESTORE` in the [command reference](COMMANDS.md#command-reference)). Either way, an undo of motor A or B clears the measurements of motors A and B from Results. The 1 Belts, 3 Current, Envelope and Map buttons lose their ✓ marks. The 3 Current, Envelope and Map steps took their measurements on the registers that the undo takes away. An undo of the extruder alone keeps the measurements. So does a repeated Backup that finds nothing to put back;
- **Show** — set the defaults and the tuned registers in turn on **both** motors and do coordinated moves so you can *hear* the whole printer change; it reports the drop in vibration of both motors together, not of each motor;
- **Motor A** / **Motor B** — jog just that motor for a moment so you can see which physical motor and belt it is, then release the motors so you can reach in;
- **Results** — an on-demand summary of everything measured so far: default → tuned registers per motor (A/B/E) with the vibration drop, run currents with the measured skip thresholds behind them, the last belt-tension plucks, the achieved envelope ceilings (speed/acceleration; `350+` = held the whole tested range), and the resonance-map peaks/dips;
- **Map** — the resonance map for motor A (~2 min): which speeds ring (VFAs) vs stay quiet;
- **Stop** — the same as `CHOPPER_STOP` in the [command reference](COMMANDS.md#command-reference): stop the running job that moves the printer.

Every action confirms before it moves (or heats) the printer. While a job runs the panel shows live progress and finishes with a popup verdict; when idle it shows, per motor, the **default → tuned** registers and how much **less it vibrates**. That figure comes from the latest run that measured that motor on its own. For motor A or B, that run is `CHOPPER_TUNE`, `CHOPPER_COLLECT`, `CHOPPER_DEMO MOTOR=A` (or `B`) or `CHOPPER_DEMO REPORT=1`. For the extruder, it is `CHOPPER_EXTRUDER DEMO=1`. **Show** does not change the figure. The buttons run the same `CHOPPER_*` macros as the console, with fixed parameters. `CHOPPER_COLLECT`, `CHOPPER_ANALYZE`, `CHOPPER_FIND_SPEED`, `CHOPPER_STATUS` and `CHOPPER_SAVE` have no button: run them in the console.

On a printer that homes X or Y sensorless (`virtual_endstop` in `endstop_pin`), the **3 Current** and **Envelope** buttons show ✗. Both commands detect lost motor steps by moving the head slowly into the endstop, so they need a physical switch. With a second motor on X or Y, **3 Current** shows ✗. **Map** maps motor A (`stepper_x`), so it shows ✗ only with a second motor on X. Neither command works yet on an axis with two motors ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)). Tapping such a button shows why and sends nothing to the printer. On such a printer the plan is 1 Belts, one Tune, then 5 Extruder: without Current there is no second Tune.

![The Chopper panel on KlipperScreen](klipperscreen-panel.png)

## SSH

The same over SSH: `chopper-autotune tune|collect|analyze|…`. Every macro parameter maps 1:1 to a CLI flag (`MEASURE_TIME=1.5` → `--measure-time 1.5`); boolean flags take `1`/`0`. Run in a terminal, `collect`, `find-speed`, `map`, `belts --sweep`, `current`, `envelope` and `extruder` ask `Proceed? [y/N]` before they move or heat the printer. `--yes` skips the question. Without a terminal the command goes ahead without asking. A macro has no terminal. A command that `ssh` runs without `-t` has no terminal either, for example `ssh pi@printer chopper-autotune collect …`. Progress is reported two ways: `M117` sets `display_status.message` (the Mainsail/Fluidd header, LCDs, and the KlipperScreen status line) to a short form that fits a 16-character LCD row, the main part first and in ASCII (`A 42% ETA 1:05`, `A 0/2/4/7 -42%`; a 12864 shows 16 characters, a 2004 shows 20), and a prefixed `RESPOND` echoes each update in full to the console (Mainsail/Fluidd/KlipperScreen console) — with a `Chopper:` prefix rather than `echo:`, so KlipperScreen does not raise a dismissable notification for every line and swallow taps on the panel. Each channel is used only where Klipper has its command (`[respond]` for the console, `[display_status]` for the display): an unknown command is no error in Klipper, only an `Unknown command` line. The verdict of a run stays in the display message and reaches the console once, as `echo:`: one KlipperScreen notification, at the end of the run. The stages inside `CHOPPER_TUNE` report to the console without one, since the motors still have work.

Datasets and HTML reports land in `~/printer_data/config/chopper-autotune/datasets/` — visible in the web file manager. `collect`/`tune` must run on the printer host (they talk to the klippy unix socket); `analyze` runs anywhere. `uninstall.sh` removes the integration and keeps the datasets.

## If Mainsail is slow to start

Moonraker scans the files under `config`. Thousands of captures in older runs can slow down this scan ([#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180)). New captures share one `raw.sqlite3` file per dataset. The update leaves existing `raw/*.csv.gz` files in place. `CHOPPER_ANALYZE RECOMPUTE=1` reads both formats, even if you resume an older run.

For each completed run that has a `datasets/<run>/raw/` folder, move just that folder outside `config`, for example to `~/chopper-archive/<run>/raw/`. Leave the scores, reports and `chopper-autotune/backups/` in place. Reload Mainsail to check startup. Normal analysis uses the saved scores. To recompute them, return the folder to its original location first.

## Which runs keep raw samples?

By default, `CHOPPER_TUNE` and `CHOPPER_COLLECT` keep raw accelerometer samples for the register search so `CHOPPER_ANALYZE RECOMPUTE=1` can recalculate scores. Speed scans in `CHOPPER_TUNE`, `CHOPPER_FIND_SPEED` and `CHOPPER_MAP` use the saved scores for their plots and skip raw storage.

Use `NO_RAW=0` (`RAW=1` or `--raw` over SSH) to keep samples throughout the run. Use `NO_RAW=1` (`RAW=0` or `--no-raw`) to save space. When you resume a dataset, the setting applies only to new measurements. To recompute scores, you need samples for every successful move in the register search.
