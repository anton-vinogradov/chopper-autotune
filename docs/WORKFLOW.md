# Tuning, touchscreen and data files

[Quick start](../README.md) · [Check](CHECK.md) · [Command reference](COMMANDS.md) · [Русский](WORKFLOW_RU.md)

[The manual way — step by step](#the-manual-way--step-by-step) · [Viewing results without SSH](#viewing-results-in-mainsail-or-fluidd-without-ssh) · [From the touchscreen — KlipperScreen](#from-the-touchscreen--klipperscreen) · [If Mainsail is slow to start](#if-mainsail-is-slow-to-start) · [Which runs keep raw samples?](#which-runs-keep-raw-samples)

<a name="the-plan--getting-the-most-out-of-your-printer"></a><a name="the-simple-way--one-command"></a>

## Tuning order

The first run in the [quick start](../README.md) leaves your config unchanged. Use these steps if you also want to tune the current or the extruder. Run one command at a time and wait for the final message. After each restart, clear the bed and home all axes with `G28`.

1. **Belts.** Check for binding. On CoreXY or H-bot, [compare pluck frequencies](COMMANDS.md#chopper_belts) on equal spans. Verify the harmonic before changing tension.
2. **Tune.** Run `CHOPPER_TUNE` for both motors. The second motor starts from the first one's result. A goes first unless only B has a second motor. [Review both results](../README.md#review). To preview the change, add `DRY_RUN=1` to the suggested save command. Keep its `MOTOR` and `REVIEW` values.
3. **Current.** Record your working `run_current` values. [CHOPPER_CURRENT](COMMANDS.md#chopper_current) estimates current during free-air moves. Printing may require more current. Review the limits and the proposed values. To use them, copy the complete `CHOPPER_SAVE` command from the result.
4. **Tune again** if the current changed. Repeat step 2 and check a representative print. If you lose steps, run [`CHOPPER_RESTORE CURRENT=1`](COMMANDS.md#chopper_restore) to preview restoring the previous `run_current` while keeping later registers. Use `CHOPPER_RESTORE ALL=1` if you want to undo the whole series instead.
5. **Extruder.** [CHOPPER_EXTRUDER](COMMANDS.md#chopper_extruder) heats the hotend with filament loaded and tunes the extruder motor.
6. **Input shaper.** Use Klipper's `SHAPER_CALIBRATE` and then `SAVE_CONFIG` or the Input Shaper panel in KlipperScreen.

If an axis has [multiple motors](AWD.md), skip the current test for that axis. You can still measure a single motor on the other axis. Use `CHOPPER_CURRENT MOTOR=A` for X or `CHOPPER_CURRENT MOTOR=B` for Y.

## Other checks

- **Envelope** (`CHOPPER_ENVELOPE`) — verify the speed/acceleration headroom with the endstop referee: on a healthy tuned rig the verdict is "the motor is not the limit", and your practical ceilings are hotend flow (speed) and ringing (acceleration).
- **Map** (`CHOPPER_MAP MOTOR=B PRINT_SPEED=<yours>`) shows the nearest measured speed and quieter alternatives for one motor. Use a straight X or Y speed for this comparison on CoreXY.
- **Show** (`CHOPPER_DEMO`) — hear the before/after any time.

**Stopping and restoring**

- **Stop** (`CHOPPER_STOP`) — stop the running job that moves the printer. See `CHOPPER_STOP` in the [command reference](COMMANDS.md#chopper_stop) for what the job undoes and switches off before it exits.
- [**Restore**](COMMANDS.md#chopper_restore) can undo the last save, restore the latest saved `run_current`, preview a whole series or reset the chopper registers to Klipper defaults.

## The manual way — step by step

The [console example](../README.md#usage) uses automatic speed selection. To supply a speed yourself, run each step separately and wait for it to finish.

1. Run `CHOPPER_FIND_SPEED MOTOR=A`. To scan every 1 mm/s, use `CHOPPER_FIND_SPEED MOTOR=A STEP=1`. The default step is 2 mm/s. Check the peak in `find-speed.log`. Without a clear peak, the suggestion is the speed where vibration was highest.
2. Replace `58` with your speed in `CHOPPER_TUNE MOTOR=A SPEED=58 DRY_RUN=1`. Check the plan. Then run `CHOPPER_TUNE MOTOR=A SPEED=58` with that speed. Use `CHOPPER_STATUS` to follow progress.
3. Check `tune.log` and the report from `CHOPPER_ANALYZE MOTOR=A`. See the [checks before saving](../README.md#review) and [limits of live changes](COMMANDS.md#chopper_analyze) if you use `APPLY=1`. After saving and homing, `CHOPPER_DEMO MOTOR=A` plays defaults and saved settings in turn.
4. Repeat for `MOTOR=B` using its own resonance speed.

To [check other speeds before saving](COMMANDS.md#chopper_verify), preview `CHOPPER_VERIFY MOTOR=A SPEEDS=25,50` with your own speeds. Over SSH use `chopper-autotune verify --motor a --speeds 25,50`. Add `--review` with the displayed code to start.

## Viewing results in Mainsail or Fluidd without SSH

Completed measurements, `Save`, `Restore`, `CHOPPER_ANALYZE`, and confirmed `CHOPPER_CLEAN` write `~/printer_data/config/chopper-autotune/summary.html`. Read-only checks such as `CHOPPER_STATUS`, `DRY_RUN=1`, and unconfirmed previews leave `summary.html` unchanged.

1. Open `chopper-autotune/` in the `Config` tab of Mainsail or Fluidd.
2. Download `summary.html` to your phone or computer and open it in any browser. The file uses pure HTML, CSS, and inline SVG charts without JavaScript or network requests.
3. Check the UTC generation time at the top and the status badge on each section:
   - `Saved to config` — active in `printer.cfg` with recorded conditions confirmed and no `klipper_tmc_autotune` override. In `Current`, each motor has its own status, and `Saved to config` confirms only matching `run_current`.
   - `Pending review` — candidate waiting for `CHOPPER_VERIFY` or `CHOPPER_SAVE`.
   - `Measured` — diagnostic reading, legacy run without recorded `motor_settings`, `Current` under `klipper_tmc_autotune`, or an update that did not query running `printer.cfg`.
   - `Stale` — superseded by `CHOPPER_RESTORE`, changed driver settings, or an incomplete run.

Re-download `summary.html` after running a new command or restarting Klipper. Active `REVIEW=` and `WHOLE_FILES=` codes, custom folder names, private host paths, and local addresses are omitted from `summary.html`. Copy confirmation commands from the Klipper console or `<command>.log`, or confirm in KlipperScreen **Results**.

If a config write stops before `RESTART` or disk space runs out while writing `summary.html`, the tool removes any older `summary.html` so outdated numbers never remain on disk. Driver restoration and completed `RESTART` commands still finish normally. Free space with [`CHOPPER_CLEAN`](COMMANDS.md#chopper_clean) if needed and run `CHOPPER_ANALYZE` or your next command to rebuild `summary.html`.

## From the touchscreen — KlipperScreen

With [KlipperScreen](https://github.com/KlipperScreen/KlipperScreen) installed, `install.sh` adds **More → Chopper**. After an update, cancel if Tune, Current or Extruder still offers to save and restart Klipper. Restart KlipperScreen to load the updated panel. On `generic_cartesian` printers, the panel displays loaded X/Y and extruder registers, runs **Extruder** / **Save E**, **Restore** and **Stop**, and shows **Last Tune** and **Verify** summaries with the manual console `CHOPPER_SAVE CARRIAGE=… REVIEW=…` command in **Results**, while X/Y motion buttons point to the console `CARRIAGE=` commands ([details](SETUP.md#generic_cartesian-and-idex)).

### Tune and check before saving

1. Clear the bed, home all axes and [check nozzle clearance](../README.md#usage). Tap **Tune**. Confirm to start both motors' tests. Stay with the printer. Wait for the final message. Tune leaves the config unchanged.
2. Open **Results**. Under **Last Tune**, check the speed and vibration for each motor. **Loaded settings** shows the registers Klipper loaded.
3. Tap **Verify A** or **Verify B** to preview a comparison without moving. Check the registers, motor speeds, move count and room for XY homing and parking. With only one speed, Results explains why the Verify button is hidden. Use [`SPEEDS` in the console](COMMANDS.md#chopper_verify) to add another. Cancel if a speed you care about is missing.
4. Check the sensor mount and clear the bed. **Accept starts motion** for the selected motor. Verify switches registers temporarily. It leaves the config unchanged and keeps Klipper running. To stop the job, tap [**Stop**](COMMANDS.md#chopper_stop). Before moving again, follow the [recovery instructions](COMMANDS.md#chopper_verify).
5. After Verify, reopen **Results**. A successful check lists the motor and speeds where vibration fell in both directions. Check the other motor separately. If vibration rose or the result was unclear, choose **Keep settings**. Save repeats the warning. Confirming it saves the Tune result despite the warning. If Verify stopped without a result, check `verify.log` and follow the recovery instructions before repeating it.
6. To leave without saving, tap the text or **Keep settings**. To [save](../README.md#review), check the motors on the button (**Save A**, **Save B**, **Save AB** or **Save E**) and confirm. The tool backs up the config, writes the displayed changes and restarts Klipper. Home again after the restart. If a result or warning changed, reopen **Results**.

In **Loaded settings**, an asterisk means Klipper filled in omitted registers with driver defaults. **✓ Tune** means both motors finished the comparison, even if the defaults won. Check the loaded values separately. After restart the Tune mark disappears if the current, autotune profile or number of drivers on either axis has changed. **✓ Extruder** requires the recorded winner and its measurement settings to match the loaded config.

**Results** checks each motor against the settings Klipper has loaded. For example, if you change A’s current or registers and restart Klipper, **Save AB** and **Verify A** disappear. You can still use **Verify B** if B’s settings match. Repeat **Tune** before saving. For older results without a settings snapshot, the panel leaves the buttons visible. The commands still check the settings.

While a command runs, the panel blocks another start. **Stop** stays available. If settings changed after Current or Extruder, review the loaded values and repeat that measurement before saving.

Verify is available for a changed, unsaved Tune result on a supported motor with at least two speeds. The panel needs the original `CHOPPER_VERIFY` macro and `verify.sh` for the preview. If the dialog does not open, tap **Results** again or check the console. Use the console to set your own speeds.

### Advanced

Tap **Advanced** to open the other tools. **Back** returns to the main buttons. **Stop** stays in reach when you scroll.

- **Belts** compares the vibration peaks from plucking each belt. **Motor A** and **Motor B** briefly jog the selected motor to identify its belt, then release the motors.
- **Current** runs a [free-air test](COMMANDS.md#chopper_current). In **Results → Last Current**, compare the suggested current with the loaded value for each motor. A ✓ means the test ran. After saving a change, repeat **Tune** and check a print.
- **Extruder** heats the hotend to **200 °C** and moves loaded filament. Stay with the printer and check that the heater turns off. If 200 °C is unsuitable, cancel and use [CHOPPER_EXTRUDER](COMMANDS.md#chopper_extruder) with a suitable `TEMP`. Check the speed and registers in **Results → Last Extruder**.
- **Envelope** checks speed and acceleration headroom.
- **Map** opens a choice. Tap **Map A** (`stepper_x`) or **Map B** (`stepper_y`) and confirm the motor. The printer homes and scans that motor for about two minutes. **Back** leaves the choice without moving. In **Results**, read the peaks and dips for each motor separately.

If **⚠ Map** appears, [check for a macro conflict](SETUP.md#macro-name-conflicts). The panel requires the original `CHOPPER_MAP` and `map.sh`. A custom macro that drops `MOTOR=B` would run motor A.

**Current** and **Extruder** leave the config unchanged. Saving in **Results** requires a separate confirmation and no further moves or heating.

**Current** and **Envelope** need repeatable homing with physical switches on X and Y. Both show ✗ for sensorless homing, a custom `G28`, `homing_override`, `ratos_homing`, `dual_carriage`, Beacon homing or `endstop_phase` on X/Y steppers.

With multiple motors on X or Y, **Current** shows ✗. If one axis has multiple motors, ✗ marks only that choice in **Map**. With multiple motors on both axes, ✗ marks **Map** itself ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)). Tap a marked button for the reason. No command runs. If you skip Current, one Tune is enough.

### Other controls

- **Restore → Restore current** opens a preview for the latest `run_current` save in the open series. It keeps later `driver_*` registers intact, edits the listed config files on confirmation and restarts Klipper. Repeat **Tune** afterwards and check a test print.
- **Restore → Undo all** opens a preview. If it does not appear, tap **Restore** again or check the console. Check the date, files and values. Tap **Keep settings** to cancel or **Undo all** and confirm to restore the series. [What each restore option changes](COMMANDS.md#chopper_restore)
- **Restore → Backup** undoes only the last save, even if you tap it twice. If a value has changed since the save, check the console. Only confirm there if you want to discard the edit. **Klipper defaults** resets the chopper registers and keeps `run_current`. Restoring A or B clears the measurements for both and the ✓ marks for Belts, Current, Envelope and Map. Restoring E clears the extruder result and leaves A and B alone.
- **Show** (`ROUNDS=2 REPEATS=2`) plays Klipper defaults and saved settings on both motors in turn. Listen for a difference. Its vibration result covers both motors together.
- **Results** also lists run currents and measured skip thresholds, belt measurements, speed and acceleration limits (`350+` means the whole tested range held), and resonance peaks and dips.

The idle table compares the loaded registers to Klipper defaults. For A and B a percentage appears only for an individual test against Klipper defaults at a known speed. The measured registers must match the loaded ones. A minus sign means less vibration, a plus sign more. The figure comes from the latest individual test with `CHOPPER_TUNE`, `CHOPPER_COLLECT`, a single-motor `CHOPPER_DEMO` or `CHOPPER_DEMO REPORT=1`. **Show** measures both motors together and leaves these figures unchanged. The extruder figure comes from `CHOPPER_EXTRUDER DEMO=1`.

Use the console for `CHOPPER_COLLECT`, `CHOPPER_ANALYZE`, `CHOPPER_FIND_SPEED`, `CHOPPER_STATUS`, `CHOPPER_CLEAN` and custom parameters.

## SSH

The same over SSH: `chopper-autotune tune|collect|analyze|…`. Every macro parameter maps 1:1 to a CLI flag (`MEASURE_TIME=1.5` → `--measure-time 1.5`); boolean flags take `1`/`0`. Run in a terminal, `collect`, `find-speed`, `map`, `belts --sweep`, `current`, `envelope` and `extruder` ask `Proceed? [y/N]` before they move or heat the printer. `--yes` skips the question. Without a terminal the command goes ahead without asking. A macro has no terminal. A command that `ssh` runs without `-t` has no terminal either, for example `ssh pi@printer chopper-autotune collect …`. Progress is reported two ways: `M117` sets `display_status.message` (the Mainsail/Fluidd header, LCDs, and the KlipperScreen status line) to a short form that fits a 16-character LCD row, the main part first and in ASCII (`A 42% ETA 1:05`, `A 0/2/4/7 -42%`; a 12864 shows 16 characters, a 2004 shows 20), and a prefixed `RESPOND` echoes each update in full to the console (Mainsail/Fluidd/KlipperScreen console) — with a `Chopper:` prefix rather than `echo:`, so KlipperScreen does not raise a dismissable notification for every line and swallow taps on the panel. Each channel is used only where Klipper has its command (`[respond]` for the console, `[display_status]` for the display): an unknown command is no error in Klipper, only an `Unknown command` line. The verdict of a run stays in the display message and reaches the console once, as `echo:`: one KlipperScreen notification, at the end of the run. The stages inside `CHOPPER_TUNE` report to the console without one, since the motors still have work.

Datasets and HTML reports land in `~/printer_data/config/chopper-autotune/datasets/` — visible in the web file manager. `collect`/`tune` must run on the printer host (they talk to the klippy unix socket); `analyze` runs anywhere. `uninstall.sh` removes the integration and keeps the datasets.

## If Mainsail is slow to start

Moonraker scans the files under `config`. Thousands of captures in older runs can slow down this scan ([#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180)). New captures share one `raw.sqlite3` file per dataset. The update leaves existing `raw/*.csv.gz` files in place. `CHOPPER_ANALYZE RECOMPUTE=1` reads both formats, even if you resume an older run.

For each completed run that has a `datasets/<run>/raw/` folder, move just that folder outside `config`, for example to `~/chopper-archive/<run>/raw/`. Leave the scores, reports and `chopper-autotune/backups/` in place. Reload Mainsail to check startup. Normal analysis uses the saved scores. To recompute them, return the folder to its original location first. If you no longer need `RECOMPUTE=1` for older archives, run [`CHOPPER_CLEAN`](COMMANDS.md#chopper_clean) to preview and delete old `raw/` folders and `raw.sqlite3` files in two steps.

## Which runs keep raw samples?

By default, `CHOPPER_TUNE`, `CHOPPER_FIND_SPEED` and `CHOPPER_MAP` skip raw accelerometer storage (`NO_RAW=1`) and use the recorded scores for rankings and plots. Before moving, `CHOPPER_TUNE` prints a plan notice in the console and log that `CHOPPER_ANALYZE RECOMPUTE=1` will be unavailable without `NO_RAW=0`. `CHOPPER_COLLECT` keeps raw samples by default (`NO_RAW=0`) so `CHOPPER_ANALYZE RECOMPUTE=1` can recalculate scores.

Pass `NO_RAW=0` (`RAW=1` or `--raw` over SSH) to `CHOPPER_TUNE` to record `raw.sqlite3` on both the speed scan and register search. Pass `NO_RAW=1` (`RAW=0` or `--no-raw`) to `CHOPPER_COLLECT` to save space. Before motion, `Tune`, `Collect`, `Find Speed` and `Map` check free bytes and inodes and stop rather than silently disabling an explicit `NO_RAW=0`. To free space from older runs while keeping reports and `Verify` checks, use [`CHOPPER_CLEAN`](COMMANDS.md#chopper_clean). When you resume a dataset, the raw setting applies only to new measurements. To recompute scores, you need samples for every successful move in the register search.
