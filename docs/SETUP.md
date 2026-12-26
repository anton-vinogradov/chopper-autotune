# Printer setup and troubleshooting

[Quick start](../README.md) · [Check](CHECK.md) · [Command reference](COMMANDS.md) · [Русский](SETUP_RU.md)

[Prerequisites](#prerequisites) · [Installation and removal](#installation-and-removal) · [Usage](#usage) · [Macro name conflicts](#macro-name-conflicts) · [With klipper_tmc_autotune](#with-klipper_tmc_autotune) · [Homing and driver temperature](#homing-and-driver-temperature)

## Prerequisites

- Klipper v0.13 or later + Moonraker (Mainsail, Fluidd or any other frontend). [Kalico](https://github.com/KalicoCrew/kalico) v2026.08.00 or later works too (its bleeding-edge-v2 branch, on v2026.07.00, does not yet), including `[resonance_tester] accel_chips` and the `limited_corexy` kinematics. On an older Klipper or Kalico the tools refuse to start: they would measure the standstill after each move there, or mark Z homed. On Kalico's `limited_*` kinematics the per-axis limits count like `max_velocity` and `max_accel`. `CHOPPER_CURRENT` loads a motor as the printer does: by default at the acceleration the per-axis limits give its stroke, and below the 200 mm/s it needs it refuses, naming `max_x_velocity`/`max_y_velocity` on `limited_cartesian`. `CHOPPER_ENVELOPE` runs its speed ladder at that acceleration, up to the velocity limits in force; for the strokes it lifts `max_x_accel`/`max_y_accel` of the tested motor's axis (both on `limited_corexy`, whose strokes run diagonals) with `SET_KINEMATICS_LIMIT`, and restores and checks the live limits before each home. An `ACCEL=` given runs as asked. On `limited_corexy` `max_velocity` caps a belt itself, not the head: the ladders and the `max_velocity` advice count it so. On `limited_cartesian` the advice names each axis (`max_x_velocity`, `max_y_accel`, ...) and gives `max_velocity`/`max_accel` as their hypotenuse: Kalico refuses a per-axis value above those.
- A supported TMC driver on the motor being tuned (see the [datasheets](METHOD.md#datasheets)).
- **Explicit `[include]` paths for Save and Restore:** Klipper expands `**` across one folder level, whereas Kalico matches zero or more levels. For example, `[include motors/**/*.cfg]` loads `motors/x.cfg` on Kalico, while Klipper skips it. When `**` selects different files with config sections under these two rules, `Save` and `Restore` stop before writing. A firmware restart does not resolve that ambiguity. `CHOPPER_TUNE` without `SAVE=1` still moves the motors and changes live registers during the run, without writing config files. Replace `**` with explicit `[include]` paths such as `[include motors/*.cfg]`, restart the firmware, and retry.
- One or more motors per X/Y axis. More than one (`stepper_x1`, `stepper_y1`: AWD, a gantry driven from both ends, dual Y) work on cartesian and CoreXY, Kalico's `limited_*` included. See [Two motors on one axis](AWD.md#two-motors-on-one-axis-awd). `CHOPPER_MAP` and `CHOPPER_CURRENT` refuse such an axis for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)); the other axis still runs (`CHOPPER_MAP MOTOR=A` where only Y has two motors). `CHOPPER_ENVELOPE` runs, but forces spreadCycle on `stepper_x`/`stepper_y` only, so it marks its verdict as approximate. On other kinematics (`hybrid_corexy` and the rest) and on a printer with `[dual_carriage]` (IDEX), where a `G1` moves the active carriage alone, `CHOPPER_FIND_SPEED`, `CHOPPER_COLLECT`, `CHOPPER_TUNE` and `CHOPPER_DEMO` refuse an axis with two motors. Several Z motors are fine: the tool does not tune Z. CoreXZ is not supported: its X motors carry Z too.
- **An accelerometer on the toolhead** — the measuring instrument of the whole tool:
  - these chips work: ADXL345 (the classic), LIS2DW, LIS3DH, the MPU-9250 family, ICM-20948, BMI160 (Klipper master only), and the accelerometer built into a Beacon probe (RevH, set `accel_chip: beacon` in `[resonance_tester]`). USB sticks (KUSBA, FYSETC PIS) and CAN toolhead boards with an onboard chip (EBB36/42, SB2209, …) count too;
  - mount it **rigidly on the printhead** (screwed down, not taped) — exactly as for input-shaper calibration;
  - wiring and configuration (`[adxl345]` + `[resonance_tester]`) are covered by Klipper's [Measuring Resonances](https://www.klipper3d.org/Measuring_Resonances.html) guide; config reference: [adxl345](https://www.klipper3d.org/Config_Reference.html#adxl345), [resonance_tester](https://www.klipper3d.org/Config_Reference.html#resonance_tester). The tool picks the chip [resonance_tester] names: `accel_chip`, the per-motor `accel_chip_x`/`accel_chip_y`, or a single Kalico `accel_chips` entry. Without them it takes the single accelerometer section. When Kalico's `accel_chips` lists several chips, add `accel_chip_x` and `accel_chip_y` to say which chip each motor moves;
  - sanity check before tuning: `ACCELEROMETER_QUERY` returns readings and `MEASURE_AXES_NOISE` stays around or below ~100;
  - unlike Klipper's own shaper tools, chopper-autotune does **not** need numpy inside klippy-env — samples are streamed out and processed in the tool's own venv.

## Installation and removal

Wait for prints and measurements to finish. A paused print still counts as busy. Don't queue jobs or start prints during setup. The scripts check again before changing files or restarting services, but they can't block a print from another program.

Connect over SSH as the printer user. Run the scripts without `sudo`. They need Git, Python 3.9+, one printer in `~/printer_data/config` and a working local Moonraker. On Debian, the installer may request `sudo` to install `python3-venv` and `libopenblas-dev`. Restarting services also needs `sudo`.

The macros use `~/chopper-autotune`. If the project lives elsewhere, make that path a symlink to its root. If both `~/klipper/klippy` and `~/kalico/klippy` exist, specify the active one for each command. For Kalico, prefix the command with `KLIPPY_DIR="$HOME/kalico/klippy"`.

To try the Chopper extension in a **separate KIAUH v6 checkout**, follow the [extension guide](../contrib/kiauh/README.md). The stock menu entry for Klipper TMC Autotune installs a different tool.

### Choose a command

**Check an existing clone first.** If `scripts/get.sh` is missing, [update through Moonraker](#updates) while idle. Old install and removal scripts may restart services even with `--no-restart`.

The installer builds `.venv` and checks the imports and command line before editing the config. It adds `[include chopper_autotune.cfg]` at the top of `printer.cfg`. This enables `FORCE_MOVE` unless you override it in your own `[force_move]` section. The script needs your consent to [restart services](#restart-services). If KlipperScreen is installed, look for **More → Chopper** after restarting.

- **First install** — follow the [quick start](../README.md#install).
- **Local install or repair** — `bash ~/chopper-autotune/install.sh`.
- **[Update](#updates) and install** — `bash ~/chopper-autotune/scripts/get.sh`.
- **[Remove Chopper](#remove-chopper)** — `bash ~/chopper-autotune/uninstall.sh`.

If Klipper loads a different main file and `printer.cfg` exists alongside it, setup stops. Check which file belongs to this printer. With no `printer.cfg`, review your main file and every file it loads. Include `chopper_autotune.cfg` exactly once. Check any old `chopper_force_move.cfg` and your own `[force_move]` before restarting.

After installation the script runs `check.py --host-only`. It skips saved measurements, creates no report file and uploads nothing. A diagnostic warning doesn't undo the installation. Klipper may still report its previous settings until you restart it.

### Updates

- **From SSH**, `scripts/get.sh` checks the printer and your checkout before updating. It needs a clean `main` branch with `https://github.com/anton-vinogradov/chopper-autotune.git` as `origin`. It only updates by fast-forward, then runs `install.sh`. Local commits, untracked files or unfinished Git operations stop the update.
- **From Moonraker**, update only while idle. Use this route if your copy has no `scripts/get.sh`. Updates in Mainsail or Fluidd follow Moonraker's own rules and may restart services. The command-line flags here don't apply. **Run `install.sh` afterwards** to refresh the CLI, `.venv/chopper-klippy` and the shared `gcode_shell_command.py`.

The SSH updater needs a confirmed active firmware and Moonraker service. It refuses to run when Git hides files with `skip-worktree` or `assume-unchanged`, including sparse checkouts. Inspect `git -C ~/chopper-autotune ls-files -v` for `S` or lowercase markers before updating.

The installer adds or updates the standard `[update_manager chopper-autotune]` section in `moonraker.conf`. Moonraker can then use `.venv`, `requirements.txt` and `scripts/system-dependencies.json` for dependencies. The standard section lists `managed_services: klipper`. Check the service name before updating Kalico through Moonraker.

If you customized the section, the installer keeps it. Check the `Expected` and `Check option` messages. To manage dependencies through Moonraker, add any missing dependency options by hand, using the paths shown.

If you see `diff -u`, the installer kept your shell module. Run that comparison first. The installer only replaces known, unchanged copies from earlier Chopper releases. Other macros may depend on how your module expands `$HOME`. Older modules may truncate long plans.

### Restart services

Read the output and resolve warnings first. A restart interrupts Klipper. Choose at most one flag.

- With no flag, the script can ask for confirmation in the terminal. Type `y` to agree. Press Enter or wait 30 seconds to leave services running.
- `--no-restart` skips the prompt and the restart. It still checks that the printer is idle.
- `--restart` gives consent in advance. It skips only the question.

Before restarting, the script rechecks printer state and service names. It uses `systemctl try-restart` on active services only. CI runs skip restarts.

If you see `No services restarted`, check the updated files and wait for an idle printer. Use the printed command if the active services still match. Otherwise, check the service names and restart only the active firmware, Moonraker and any running KlipperScreen. If a restart failed, run the suggested `systemctl status` command and check each service before retrying.

After installing or updating, let Klipper start and wait ten seconds. Check the console and display for `Clash` or other [macro name conflicts](#macro-name-conflicts) before any Chopper command, even a dry run. Then check `CHOPPER_STATUS` and the **More** menu.

### Repair an interrupted setup

Use the flags below only with a [current installer](#choose-a-command). If setup stopped, read the first error and check which files changed. The update may have changed the Git revision, packages or individual config files. Don't restart until you know which steps finished.

- **Local changes or commits** — review `git -C ~/chopper-autotune status`, `git -C ~/chopper-autotune diff HEAD` and `git -C ~/chopper-autotune log -5 --oneline`. Keep a copy of your edits outside the project, including untracked files. Finish any Git operation and resolve the differences before updating.
- **Failed Python setup**, `ModuleNotFoundError` or `ERROR: chopper-autotune is not installed` — fix the reported error. When idle, run `bash ~/chopper-autotune/install.sh --no-restart` from the copy you intend to use. Check the final output before restarting.
- **Printer status unavailable** — check Moonraker, the active firmware and config paths.

If Moonraker is unreachable and the firmware is already stopped, you can repair a local installation. Confirm the printer is idle and the paths are correct. Use `systemctl status klipper kalico` to verify that just one firmware service exists and it is `inactive`. Only then run `CHOPPER_CONFIRM_STOPPED=1 bash ~/chopper-autotune/install.sh --no-restart`. This leaves the project revision and services as they are. Check the config before starting the firmware yourself.

### Remove Chopper

With a [current installer](#choose-a-command), run `bash ~/chopper-autotune/uninstall.sh` while idle. If you customized the menu or update section, save a copy and remove only the Chopper section it names before retrying. Find and remove any remaining includes of `chopper_autotune.cfg` and `chopper_force_move.cfg` before deleting files or the checkout. Check your `[force_move]` settings before [restarting](#restart-services). The script leaves the shared shell module in place. Your measurements, save journal and backups remain in `~/printer_data/config/chopper-autotune/`.

## Usage

Wait for the print to finish. A paused print still counts as busy. The tools check job state before moving, heating, applying registers or writing the config. They re-check after queue waits, homing, parking, `GET_POSITION` endstop reads and baseline noise capture, and before each setup or restore command that changes motion limits, coordinate mode, `bed_mesh` profile or motor current. If a check fails, they stop before sending new moves or overwriting print-owned settings, untouched drivers and motor currents. Another client can still start a print or change a setting in the window between the last check and command dispatch. For `cannot check print state`, check Klipper and Moonraker, then retry when the printer is idle.

Without `[virtual_sdcard]`, the tools check for a pause and wait for `idle_timeout` to report `Ready` or `Idle`. Gaps in an external stream of commands can look idle. Stop the sender first. Keep other jobs off the printer until the run ends.

Only one Chopper command can control the printer or change the config at a time. If you see `Another chopper command is running`, wait for it to finish, including recovery. You can still check `CHOPPER_STATUS` or preview a plan with `DRY_RUN=1`. A preview prints in the console and leaves the previous log intact. On Kalico the plan uses the configured per-axis limits. The run checks the live limits.

The launcher checks parameters before it opens a new log. For example, `CHOPPER_TUNE SPEED=60` needs `MOTOR=A` or `MOTOR=B`. The console explains the error. The previous log and `REVIEW` code stay available. After `started`, the tool still needs to check the printer and its drivers. A new measurement attempt in Tune, Collect, Current or Extruder cancels the previous code even if the run fails. If `review.json` cannot be removed, the command stops before moving or writing; free disk space or delete `review.json` first.

`CHOPPER_STOP` requests a stop of the active measurement, including one started over SSH by the same user, right up to the start of config writing. The reply `stop requested.` guarantees that automatic `SAVE=1` uploads and `RESTART` will not start. Once the job closes the stop channel to write the config or exit, `CHOPPER_STOP` reports `no active measurement`, and any upload or `RESTART` already in progress finishes. Wait for recovery and check the log before moving. This guard does not block a print or commands from other software.

Long commands run in the background and write their full output to `~/printer_data/config/chopper-autotune/<command>.log` (for example `tune.log`, `find-speed.log`). `CHOPPER_STATUS`, `CHOPPER_SAVE DRY_RUN=1` and `CHOPPER_ANALYZE` without `APPLY`/`SAVE` print straight to the console.

Logs, datasets and HTML reports are stored under `~/printer_data/config/chopper-autotune/`. Check free disk space and available inodes with `df -h` and `df -i` on that folder. Optional raw accelerometer captures in `raw.sqlite3` stop queueing when free space drops below 8 MiB or SQLite reports a full disk, while recorded vibration scores remain usable in `CHOPPER_ANALYZE` without `RECOMPUTE=1`. Add `NO_RAW=1` to skip raw sample storage on the next run; `--no-raw` and `RAW=0` also work on the CLI. Disk space is still required for `manifest.json`, `measurements.jsonl` and command logs. When a mandatory write fails because the partition is full, the run restores temporary driver and motion settings even if writing to `<command>.log` also fails, publishes no new `REVIEW` save code, leaves `printer.cfg` unchanged and never deletes your datasets, SQLite journals or backup copies. Independent Demo and Map runs leave an existing Tune `REVIEW` code in place, while Tune, Collect, Current, Extruder, Save and Restore warn if emergency cleanup could not remove an older `review.json`.

## Macro name conflicts

Klipper keeps one macro per name. When two config files define the same section, Klipper merges them without a warning: for each option, the file it reads last wins. So a macro or a shell command of our name in a file read after `chopper_autotune.cfg` replaces ours. All our macro names start with `CHOPPER_`. Other tools use some of them too: [chopper-resonance-tuner](https://github.com/MRX8024/chopper-resonance-tuner) and [Chopper-tuning-guide](https://github.com/altzbox/Chopper-tuning-guide) define `CHOPPER_TUNE`, and the [gschpoozi](https://github.com/gm-tc-collaborators/gschpoozi) config generator defines `CHOPPER_ANALYZE` with a `chopper_analyze` shell command.

- `install.sh` checks `*.cfg` files for matching macro and shell command names. Check any other files your config includes, such as `*.conf`. A replacement macro can move the printer even with `DRY_RUN=1`.
- Both scripts check `printer-YYYYMMDD_HHMMSS.cfg` and `*.chopper-backup.cfg` backups only when another config includes them. If a pattern uses `**` as a directory, check the includes manually. The scripts keep the macro link and any old `chopper_force_move.cfg` in that case.
- Ten seconds after every Klipper start, our self-check names each replaced macro on the display and in the console. That name then runs the other tool, not ours.
- The KlipperScreen panel marks such a button with ⚠. Tapping it explains the conflict and sends nothing.

To fix a conflict, keep one of the two tools. In `printer.cfg`, comment out the `[include ...]` line of the other tool, or ours, then run `RESTART`.

## With klipper_tmc_autotune

[klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune) writes its own chopper registers (`tbl`, `toff`, `tpfd`, `hstrt`, `hend`) at every Klipper start, over the `driver_*` values of the `[tmc…]` section. It also writes its StallGuard threshold, CoolStep and, on a TMC2240, a fast `slope_control`. So on a motor with an `[autotune_tmc …]` section, registers saved by this tool would never reach the driver.

- `CHOPPER_TUNE SAVE=1` and `CHOPPER_EXTRUDER SAVE=1` refuse such a motor before they start, and `CHOPPER_SAVE` skips it. Without `SAVE=1` the tuning still runs. The refusal, on the display and in the console, says the log has the details, and the log names the exact lines for that motor.
- You can keep autotune. To use tuned registers on that motor instead:
  1. In its `[tmc…]` section, set what autotune sets there, replacing any such line already present. That is the StallGuard threshold: `driver_SGTHRS` on a TMC2209 (autotune's `sg4_thrs`), `driver_SGT` on a TMC2130, TMC2240, TMC2660 or TMC5160, and on a TMC2240 also `driver_SG4_THRS` (autotune's `sg4_thrs`, 0 included; Klipper v0.13.0 has no such option and would not start with it) and `driver_SLOPE_CONTROL: 3`, which keeps the driver cooler. A TMC2208 has no StallGuard.
  2. Remove the `[autotune_tmc …]` section and restart Klipper.
  3. If the motor homes sensorless, re-tune the StallGuard threshold it homes on before anything else ([Klipper's guide](https://www.klipper3d.org/TMC_Drivers.html#sensorless-homing); on a TMC2240 homing on SG4 that is `driver_SG4_THRS`). The value comes from the autotune section, or its default, and ran under autotune's CoolStep and PWM, which go with the section, so the carried value is only a starting point.
  4. Tune again. A run under autotune measured with its CoolStep on, which lowers the current under load, and the chopper optimum depends on the current. Such results are not saved, not even after autotune is gone, and a dataset is not resumed across the change. A TMC2208 has no CoolStep, so its results remain usable. On an extruder with TMC2208, `CHOPPER_EXTRUDER` can include valid `driver_*` settings from the config as a sixth set in the final rounds. After you remove `[autotune_tmc extruder]` and restart Klipper, Save still requires that the registers now active took part in that comparison; otherwise run `CHOPPER_EXTRUDER` again.
- On motors managed by autotune, a run that changes the chopper registers first reads `CHOPCONF` with `DUMP_TMC`. If it cannot read the values to restore, it stops before changing that driver. `CHOPPER_ENVELOPE` can proceed without this reading because it leaves the chopper registers in place.
- The tool checks whether the driver is running in spreadCycle or stealthChop. If the mode is unreadable, Tune uses the autotune goal. `silent` and `autoswitch` mean stealthChop. `performance` and `auto` on X and Y mean spreadCycle.
- [`CHOPPER_MAP`](COMMANDS.md#chopper_map) needs the live registers and mode to compare speeds under the same conditions. If it cannot confirm them, it stops before the next XY homing. Check `DUMP_TMC` for the driver named in the log before moving.
- The KlipperScreen panel shows such a motor as `autotune`, not with the `driver_*` lines of its config.

## Homing and driver temperature

- The tools leave Z powered and preserve its homing state. They switch off X, Y and extruder motors individually, without `M18` or `M84`. A run on an axis with two motors keeps them enabled during measurements. When idle, `CHOPPER_BELTS` without `SWEEP=1` switches X/Y off and clears their homing on exit, including after `SHOW=` or `CHOPPER_STOP`, so you can move the head by hand. When idle, a thermal stop also disables X/Y and clears their homing; if a print is active or print state is unavailable, it keeps the overheat warning first and leaves the motors to the print.
- Each XY homing can lift an unhomed Z again on printers with `[safe_z_home] z_hop`, RatOS `[ratos_homing] z_hop` or Beacon `home_z_hop` with `home_xy_position`. The tool refuses to start in this case. Clear the bed, home all axes with `G28` and retry.
- A `[homing_override]` with `set_position_z`, as on a stock Voron 0.2, resets Z at each XY homing and may move it. Watch the available Z travel during the run and home all axes afterwards.
- Check the console even with `SAVE=1`. [Tune](COMMANDS.md#chopper_tune) can finish without saving or restarting, and [Current](COMMANDS.md#chopper_current) requires separate confirmation. After saving the configuration, the tool restarts Klipper. Home all axes again after the restart.

- driver temperature is watched: before a run starts, before and after every move (each stroke pair in `CHOPPER_CURRENT` and `CHOPPER_ENVELOPE`, each sweep in `CHOPPER_BELTS SWEEP=1`) and right before final homing, the tools read the X/Y drivers' over-temperature flags and the TMC2240 die temperature (stop at 100 °C: in [#133](https://github.com/anton-vinogradov/chopper-autotune/issues/133) drivers shut down at 112–121 °C, five of six with no over-temperature warning first). Waits at standstill with the motors under current, like the pluck windows of `CHOPPER_BELTS`, are checked at least once a second. At the first warning the tools stop with the overheat message, driver name and reason (`otpw`, `ot` or die temperature) kept first. While idle, they switch the X/Y motors off, forget their homing without re-homing and verify via `stepper_enable` that X and Y are off before reporting `motors off`; if disabling cannot be confirmed, they warn explicitly in the console and log. If a print is active or print status is unavailable, they skip disabling the motors and warn that the motors remain under print control, aiming not to drop a running print silently. Z keeps holding. A die temperature the sensor cannot report (below −40 °C or above 165 °C) counts as no reading, with a warning. When Klipper shuts down anyway, a run stops at once instead of retrying every move. A TMC2240 left at Klipper's default `slope_control` 0 without `klipper_tmc_autotune`, or holding its full run current at standstill, gets a note. For the second the cure is cooling the driver, not a lower `hold_current`: Klipper advises against it, because a change of current can move a motor.

If a job fails or stops, check `~/printer_data/config/chopper-autotune/<command>.log`. Before the first move while idle, cleanup disables only the motors enabled for the temperature check and skips `G28`. Even if a print starts during that preflight temperature wait or together with an overheat flag on a measurement move, the overheat warning keeps priority with the driver name and reason while leaving the motors to the print. Parking prepares the full G-code script, including motor-off commands, before its final print-state check. Before sending an approach move, clearing a bed mesh or disabling X/Y motors, the tools re-check print state right after preparatory Klipper status queries, though another client can still act in the window between separate status queries and command dispatch. On multi-motor rails, Chopper separates G-code preparation, command dispatch and confirmed `M400` completion: an unsent move leaves the expected head position unchanged, whereas a lost reply leaves the move outcome unknown, attributes motion to neither the print nor Chopper, warns in the console and blocks saving. If a print starts or print status cannot be confirmed, cleanup skips `G28`, axis moves and motor disable, including when a print starts midway through overheat recovery. Before each restore step, cleanup checks print state and live values so it restores only what Chopper changed and the print has not replaced. That covers `bed_mesh` including deferred profile reload, `G90`/`G91`, `M204` acceleration, `M220` speed factor, temporary velocity or shaper limits, modified `run_current` values and every modified driver, verifying via `DUMP_TMC` right before each write — including on the first driver after reading twin drivers — that the chip still holds Chopper's trial registers. Untouched motor currents and untouched X/Y drivers stay as they are. If the print already set its own parameters, changed a driver register such as `TOFF`, loaded its own `bed_mesh` profile or moved, cleanup does not overwrite the active print. When any modified setting or `DUMP_TMC` register remains unconfirmed, the Klipper console names what stayed changed and what to check. Any unconfirmed driver or motion restore skips the closing `G28` and blocks saving that run. While idle after an incomplete restore, the tool still tries to release X and Y while keeping Z powered. A lost connection or Klipper shutdown can prevent cleanup commands from reaching the printer.

After an interrupted extruder test or a Klipper shutdown, verify at once that the hotend target is zero, especially if the console warns that heater turn-off was not confirmed. Check each affected driver with `DUMP_TMC STEPPER=stepper_x`, using its actual name. Restore known settings before homing, especially with sensorless homing. After a thermal stop check cooling before another run. For paired motors, [check synchronization](AWD.md).
