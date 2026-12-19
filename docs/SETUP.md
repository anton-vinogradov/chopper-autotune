# Printer setup and troubleshooting

[Quick start](../README.md) · [Check](CHECK.md) · [Command reference](COMMANDS.md) · [Русский](SETUP_RU.md)

[Prerequisites](#prerequisites) · [Installation and removal](#installation-and-removal) · [Usage](#usage) · [Macro name conflicts](#macro-name-conflicts) · [With klipper_tmc_autotune](#with-klipper_tmc_autotune) · [Homing and driver temperature](#homing-and-driver-temperature)

## Prerequisites

- Klipper v0.13 or later + Moonraker (Mainsail, Fluidd or any other frontend). [Kalico](https://github.com/KalicoCrew/kalico) v2026.08.00 or later works too (its bleeding-edge-v2 branch, on v2026.07.00, does not yet), including `[resonance_tester] accel_chips` and the `limited_corexy` kinematics. On an older Klipper or Kalico the tools refuse to start: they would measure the standstill after each move there, or mark Z homed. On Kalico's `limited_*` kinematics the per-axis limits count like `max_velocity` and `max_accel`. `CHOPPER_CURRENT` loads a motor as the printer does: by default at the acceleration the per-axis limits give its stroke, and below the 200 mm/s it needs it refuses, naming `max_x_velocity`/`max_y_velocity` on `limited_cartesian`. `CHOPPER_ENVELOPE` runs its speed ladder at that acceleration, up to the velocity limits in force; for the strokes it lifts `max_x_accel`/`max_y_accel` of the tested motor's axis (both on `limited_corexy`, whose strokes run diagonals) with `SET_KINEMATICS_LIMIT`, and restores and checks the live limits before each home. An `ACCEL=` given runs as asked. On `limited_corexy` `max_velocity` caps a belt itself, not the head: the ladders and the `max_velocity` advice count it so. On `limited_cartesian` the advice names each axis (`max_x_velocity`, `max_y_accel`, ...) and gives `max_velocity`/`max_accel` as their hypotenuse: Kalico refuses a per-axis value above those.
- A supported TMC driver on the motor being tuned (see the [datasheets](METHOD.md#datasheets)).
- One or more motors per X/Y axis. More than one (`stepper_x1`, `stepper_y1`: AWD, a gantry driven from both ends, dual Y) work on cartesian and CoreXY, Kalico's `limited_*` included. See [Two motors on one axis](AWD.md#two-motors-on-one-axis-awd). `CHOPPER_MAP` and `CHOPPER_CURRENT` refuse such an axis for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)); the other axis still runs (`CHOPPER_MAP MOTOR=A` where only Y has two motors). `CHOPPER_ENVELOPE` runs, but forces spreadCycle on `stepper_x`/`stepper_y` only, so it marks its verdict as approximate. On other kinematics (`hybrid_corexy` and the rest) and on a printer with `[dual_carriage]` (IDEX), where a `G1` moves the active carriage alone, `CHOPPER_FIND_SPEED`, `CHOPPER_COLLECT`, `CHOPPER_TUNE` and `CHOPPER_DEMO` refuse an axis with two motors. Several Z motors are fine: the tool does not tune Z. CoreXZ is not supported: its X motors carry Z too.
- **An accelerometer on the toolhead** — the measuring instrument of the whole tool:
  - these chips work: ADXL345 (the classic), LIS2DW, LIS3DH, the MPU-9250 family, ICM-20948, BMI160 (Klipper master only), and the accelerometer built into a Beacon probe (RevH, set `accel_chip: beacon` in `[resonance_tester]`). USB sticks (KUSBA, FYSETC PIS) and CAN toolhead boards with an onboard chip (EBB36/42, SB2209, …) count too;
  - mount it **rigidly on the printhead** (screwed down, not taped) — exactly as for input-shaper calibration;
  - wiring and configuration (`[adxl345]` + `[resonance_tester]`) are covered by Klipper's [Measuring Resonances](https://www.klipper3d.org/Measuring_Resonances.html) guide; config reference: [adxl345](https://www.klipper3d.org/Config_Reference.html#adxl345), [resonance_tester](https://www.klipper3d.org/Config_Reference.html#resonance_tester). The tool picks the chip [resonance_tester] names: `accel_chip`, the per-motor `accel_chip_x`/`accel_chip_y`, or a single Kalico `accel_chips` entry. Without them it takes the single accelerometer section. When Kalico's `accel_chips` lists several chips, add `accel_chip_x` and `accel_chip_y` to say which chip each motor moves;
  - sanity check before tuning: `ACCELEROMETER_QUERY` returns readings and `MEASURE_AXES_NOISE` stays around or below ~100;
  - unlike Klipper's own shaper tools, chopper-autotune does **not** need numpy inside klippy-env — samples are streamed out and processed in the tool's own venv.

## Installation and removal

Install and update only while idle. The macros use `~/chopper-autotune`. If you cloned elsewhere, make that path a symlink to your checkout. The installer looks for `~/klipper/klippy` or `~/kalico/klippy`. If both exist, select the active one. For example, for Kalico run `KLIPPY_DIR="$HOME/kalico/klippy" bash ~/chopper-autotune/install.sh`.

After updating, run the installer again to refresh the bundled `gcode_shell_command.py`. It updates the original unmodified copy. If it prints a `diff -u` command, your version stays in place. Compare it before making any manual changes. Other macros may depend on it. Keeping an older module may cut off long plans in the console.

To uninstall, run `bash ~/chopper-autotune/uninstall.sh`. Keep the repo until you have checked all remaining includes. Datasets and the shared shell module stay in place. If you customized the Chopper menu or update section, save a copy and remove that section yourself before retrying.

If there is no `printer.cfg`, the scripts keep both `chopper_autotune.cfg` and any old `chopper_force_move.cfg`. Check the includes in your main config and any files it loads. For installation, include `chopper_autotune.cfg` once. For removal, remove both includes before deleting the files or the checkout. Check your own `[force_move]` settings before restarting.

Read the messages before restarting. Neither script restarts services. When idle, restart Klipper, Moonraker and KlipperScreen if installed. On a standard systemd host run `sudo systemctl restart klipper moonraker` and, if applicable, `sudo systemctl restart KlipperScreen`. After Klipper starts, wait ten seconds. Check for [macro name conflicts](#macro-name-conflicts) before using any Chopper command. Then check `CHOPPER_STATUS` and the More menu on the screen.

## Usage

Wait for the print to finish. A paused print still counts as busy. Before moving, heating, applying registers or writing the config, the tools check the job state. If the check fails, they stop. For `cannot check print state`, check Klipper and Moonraker, then retry when the printer is idle.

Without `[virtual_sdcard]`, the tools check for a pause and wait for `idle_timeout` to report `Ready` or `Idle`. Gaps in an external stream of commands can look idle. Stop the sender first. Keep other jobs off the printer until the run ends.

Follow the [quick start](../README.md) to check the printer and install the macros.

The installer builds the Python environment first and changes the Klipper config only after that works. It expects one Klipper instance with its config in `~/printer_data/config`. It includes `chopper_autotune.cfg` on the first line of `printer.cfg`. That file also enables `FORCE_MOVE` (`[force_move]`): Klipper reads a `[force_move]` section of your own later, so yours still decides. CI runs it on clean Debian bookworm and trixie (amd64, and trixie on arm64).

Only one Chopper command can control the printer or change the config at a time. If you see `Another chopper command is running`, wait for it to finish, including recovery. You can still check `CHOPPER_STATUS` or preview a plan with `DRY_RUN=1`. A preview prints in the console and leaves the previous log intact. On Kalico the plan uses the configured per-axis limits. The run checks the live limits.

The launcher checks parameters before it opens a new log. For example, `CHOPPER_TUNE SPEED=60` needs `MOTOR=A` or `MOTOR=B`. The console explains the error. The previous log and `REVIEW` code stay available. After `started`, the tool still needs to check the printer and its drivers. A new measurement attempt in Tune, Collect, Current or Extruder cancels the previous code even if the run fails.

`CHOPPER_STOP` requests a stop of the active measurement, including one started over SSH by the same user. It cannot interrupt a config upload or restart. Wait for recovery and check the log before moving. This guard does not block a print or commands from other software.

Long commands run in the background and write their full output to `~/printer_data/config/chopper-autotune/<command>.log` (for example `tune.log`, `find-speed.log`). `CHOPPER_STATUS`, `CHOPPER_SAVE DRY_RUN=1` and `CHOPPER_ANALYZE` without `APPLY`/`SAVE` print straight to the console. If a macro prints `ERROR: chopper-autotune is not installed`, or a run fails with `ModuleNotFoundError` after an OS upgrade, run `bash ~/chopper-autotune/install.sh` again and read its last lines. Do not edit `install.sh` itself: Moonraker refuses to update a modified repo. If you already did, restore it with `git -C ~/chopper-autotune checkout -- install.sh`, then update and run `install.sh` again.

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
  4. Tune again. A run under autotune measured with its CoolStep on, which lowers the current under load, and the chopper optimum depends on the current. Such results are not saved, not even after autotune is gone, and a dataset is not resumed across the change. A TMC2208 has no CoolStep, so its results are not held back.
- On motors managed by autotune, a run that changes the chopper registers first reads `CHOPCONF` with `DUMP_TMC`. If it cannot read the values to restore, it stops before changing that driver. `CHOPPER_ENVELOPE` can proceed without this reading because it leaves the chopper registers in place.
- The tool checks whether the driver is running in spreadCycle or stealthChop. If the mode is unreadable, Tune uses the autotune goal. `silent` and `autoswitch` mean stealthChop. `performance` and `auto` on X and Y mean spreadCycle.
- [`CHOPPER_MAP`](COMMANDS.md#chopper_map) needs the live registers and mode to compare speeds under the same conditions. If it cannot confirm them, it stops before the next XY homing. Check `DUMP_TMC` for the driver named in the log before moving.
- The KlipperScreen panel shows such a motor as `autotune`, not with the `driver_*` lines of its config.

## Homing and driver temperature

- The tools leave Z powered and preserve its homing state. They switch off the gantry and head motors (X/Y and extruders) individually, without `M18` or `M84`. A run on an axis with two motors keeps them enabled. A thermal stop disables X/Y and clears their homing.
- Each XY homing can lift an unhomed Z again on printers with `[safe_z_home] z_hop`, RatOS `[ratos_homing] z_hop` or Beacon `home_z_hop` with `home_xy_position`. The tool refuses to start in this case. Clear the bed, home all axes with `G28` and retry.
- A `[homing_override]` with `set_position_z`, as on a stock Voron 0.2, resets Z at each XY homing and may move it. Watch the available Z travel during the run and home all axes afterwards.
- Check the console even with `SAVE=1`. [Tune](COMMANDS.md#chopper_tune) can finish without saving or restarting, and [Current](COMMANDS.md#chopper_current) requires separate confirmation. After saving the configuration, the tool restarts Klipper. Home all axes again after the restart.

- driver temperature is watched: before a run starts and before every move (every stroke pair in `CHOPPER_CURRENT` / `CHOPPER_ENVELOPE`, every sweep in `CHOPPER_BELTS SWEEP=1`) the tools read the X/Y drivers' over-temperature flags and the TMC2240 die temperature (stop at 100 °C: in [#133](https://github.com/anton-vinogradov/chopper-autotune/issues/133) drivers shut down at 112–121 °C, five of six with no over-temperature warning first). Waits at standstill with the motors under current, like the pluck windows of `CHOPPER_BELTS`, are checked at least once a second. At the first warning the tools stop, switch the X/Y motors off and forget their homing, with no re-home, aiming to stop before the driver shuts itself down. Z keeps holding. A die temperature the sensor cannot report (below −40 °C or above 165 °C) counts as no reading, with a warning. When Klipper shuts down anyway, a run stops at once instead of retrying every move. A TMC2240 left at Klipper's default `slope_control` 0 without `klipper_tmc_autotune`, or holding its full run current at standstill, gets a note. For the second the cure is cooling the driver, not a lower `hold_current`: Klipper advises against it, because a change of current can move a motor.

If a job fails, check `~/printer_data/config/chopper-autotune/<command>.log`. The tool tries the remaining cleanup steps even if one fails. A failed driver or motion restore blocks the closing X/Y homing and automatic saving. The tool tries to release X and Y while keeping Z powered. A lost connection can prevent these commands from reaching the printer.

Check the hotend target after an interrupted extruder test. Check each affected driver with `DUMP_TMC STEPPER=stepper_x`, using its actual name. Restore known settings before homing, especially with sensorless homing. After a thermal stop check cooling before another run. For paired motors, [check synchronization](AWD.md).
