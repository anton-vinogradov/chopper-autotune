# Command reference

[Quick start](../README.md) · [Check](CHECK.md) · [Русский](COMMANDS_RU.md)

- [`CHOPPER_TUNE`](#chopper_tune) · [`CHOPPER_FIND_SPEED`](#chopper_find_speed) · [`CHOPPER_COLLECT`](#chopper_collect) · [`CHOPPER_ANALYZE`](#chopper_analyze)
- [`CHOPPER_VERIFY`](#chopper_verify) · [`CHOPPER_REPEATABILITY`](#chopper_repeatability) · [`CHOPPER_DEMO`](#chopper_demo) · [`CHOPPER_SAVE`](#chopper_save)
- [`CHOPPER_RESTORE`](#chopper_restore) · [`CHOPPER_CURRENT`](#chopper_current) · [`CHOPPER_ENVELOPE`](#chopper_envelope) · [`CHOPPER_MAP`](#chopper_map)
- [`CHOPPER_BELTS`](#chopper_belts) · [`CHOPPER_EXTRUDER`](#chopper_extruder) · [`CHOPPER_STOP`](#chopper_stop) · [`CHOPPER_STATUS`](#chopper_status) · [`CHOPPER_CLEAN`](#chopper_clean)

At the start of a speed scan, register search, map or demo, the log shows the `run_current`, `microsteps` and `interpolate` settings Klipper loaded for each motor involved. For TMC2240 drivers it also shows the configured `slope_control` (SC). If a recorded value has changed since a run you want to resume, start a new run without `DATASET=`. For older runs without these fields, check the conditions yourself. [Check the settings in a report](CHECK.md).

**Speeds in mm/s.** For A and B the scan, Tune, Collect, Verify, Repeatability, Current and Envelope use belt speed. Map uses the same scale for measurements. Its `PRINT_SPEED` is toolhead speed. For E, `SPEED` is filament feed speed.

For commands that move the printer, use positive, finite values for `ACCEL` and `MEASURE_TIME`. If you set `TRIM`, use a fraction from 0 up to but excluding 0.5. The tool trims this fraction from each end of the measurement window.

**Registers.** Klipper defaults depend on the driver model. The loaded configuration includes your overrides. The live registers are what the chip uses now and can differ after `APPLY=1` or another tool’s changes. A candidate is a set under test. Selecting it in a report leaves the loaded configuration unchanged.

**Temporary TOFF.** A single-motor test with `FORCE_MOVE` can switch both X and Y off. Without a dedicated `enable_pin`, Klipper restores the configured `TOFF` the next time it enables the motor. Verify, Repeatability, Tune, Collect, Find Speed, Demo and Map check both axes before enabling the motors for these tests. If the run stops because a temporary `TOFF` would be lost, check the named stepper. To keep the value, update the config before restarting Klipper. To discard it, restart without saving. Leave the registers unchanged throughout the test.

**X/Y offsets.** Tune, Collect, Find Speed, Demo, Map, Verify and Repeatability need unshifted X/Y coordinates when they use `FORCE_MOVE` for a single motor. An offset can move the parking point too close to the end of the axis. Each time the tool parks, it checks X/Y before and after `G28`. It then checks that Klipper reports the head at the planned center. The tool leaves offsets unchanged. Z and E offsets do not trigger this check.

If the run stops, check `SET_GCODE_OFFSET` and `G92` in your macros. If the head missed the center, also check your homing and parking macros. Wait until the printer is idle, restore unshifted X/Y coordinates and home X/Y before retrying.

**Bed mesh.** Single-motor Tune, Collect, Find Speed, Verify, Map and single-motor Demo do not read `[bed_mesh]`. In the modes below, a `[bed_mesh]` section with no active mesh can stay configured. In those modes, an unconfirmed `[bed_mesh]` status stops the command before motion. Current, Envelope, Repeatability and the two-motor Demo show on single-motor axes refuse any active mesh before motion. Envelope applies that refusal on multi-motor axes as well. Tune, Collect, Find Speed and Demo on multi-motor axes ([AWD](AWD.md)), and X/Y carriage runs on `generic_cartesian`, clear an active mesh with `BED_MESH_CLEAR`. They reload it automatically afterward only when the active `profile_name` matches a saved profile. `BED_MESH_PROFILE SAVE=<name>` stores a copy without naming an unnamed active mesh, so reload it manually with `BED_MESH_PROFILE LOAD=<name>` while idle afterward.

## CHOPPER_TUNE

> **First run.** Leave `SAVE=1` out so you can [review the result](../README.md#review) first. If the speed scan or search fails, or final validation is incomplete, `CHOPPER_TUNE SAVE=1` saves no motors from that run.

**Temporary registers.** Before moving, Tune, Find Speed and Collect check the selected drivers against the settings Klipper loaded. With `MOTOR=AB`, Tune checks both motors before moving either one. If you used `APPLY=1` or `SET_TMC_FIELD`, a mismatch stops the run and shows the values. The run would otherwise undo your changes. To keep them, put them in the config before restarting Klipper. To discard them, restart Klipper without saving. If a read fails, check `DUMP_TMC` for the named stepper. Drivers managed by klipper_tmc_autotune use their own restore procedure. A dry run skips live reads.

By default the command finds a resonance speed and tunes the registers for each motor. The summary shows the motor, speed and configured current when known. Each result applies only to the speed shown.

Read `vs yours` for the change from your settings and `vs Klipper` for the change from Klipper defaults. If you use the defaults, the two share one result. For example, `-16.7% (4/4)` means 16.7% less vibration on average, lower in all four rounds. With `inconclusive` or `no clear change`, there is no clear vibration gain. A candidate may still win on clicks or the risk of a whine. `not compared` means that reference was missing.

The four wins refer to the mean of both directions in each round. With different registers, `Mean vs yours by direction` compares each direction to the same direction on your original settings. For example, `forward -40.0%, reverse +100.0%` means vibration doubled on the return stroke. This candidate can still win on average.

**How much did the readings vary?** `Range vs yours: forward 1.73% vs 3.91%` gives the range across the four final rounds for the selected settings, then for yours. The return stroke has its own range. See [how to read the ranges](CHECK.md#repeatability). Tune adds no moves and uses the same Save checks.

**Automatic saving (`SAVE=1`).** Tune checks every motor whose registers would change. It holds the entire batch for review if any of these checks fails.

- `vs yours` must show a clear vibration gain. A winner marked `no clear change` needs your decision.
- Vibration must fall in both directions in all four final rounds. Tune compares the readings before rounding or adding penalties. A tie on one stroke is enough to stop automatic saving.
- If Tune scanned for peaks, the scan must show a clear tuning peak and no other peaks to check. A peak marked `uncertain` or even a weak second peak stops automatic saving. In [#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7788203828), the winner at 98 mm/s increased vibration at 50 mm/s. With an explicit `SPEED`, Tune skips the scan and checks only that speed.

**If you see `No motors saved` after a completed Tune**, the config stays unchanged and Klipper keeps running. Check the motor and reason in **Results** or `tune.log`. For example, `forward 4/4, reverse 3/4` means the return stroke improved in only three rounds. Keep your settings and [check the rounds](CHECK.md). To accept the result anyway, use the complete [Save command](#chopper_save) from the summary or confirm in **Results**.

Tune compares the candidate only at the tuning speed. Other peaks indicate untested speeds. On supported axes, use the suggested `CHOPPER_VERIFY MOTOR=…` command to preview them. [Verify](#chopper_verify) needs a separate confirmation to move. To check your own speeds before any write, omit `SAVE=1`. A macro that requests `SAVE=1` must allow for Tune to finish without a restart.

`Invalid measurement` or `Invalid final measurement` means the sensor lost samples or reported an invalid vibration reading. Tune and Collect with validation withhold the result. Check the sensor and its connection before repeating the run.

**How many moves to expect.** `about` in the plan marks an estimate. The move count includes multiple starting points, rechecks and the final comparison. On the display, `est` gives the expected number of candidates. Searches that reach the same settings reuse measurements. Tied scores can send searches down different paths and push the count past the estimate. On resume, the plan covers the full run. The display counts only candidates measured in this session.

**Why the first row can differ from the recommendation.** Look for `Selected rank` and the `n` column in `tune.log`. The best rechecked candidate enters the final comparison. The tuner then ranks all candidates again, including the extra moves. In [#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7740991362) the first row had just two moves. The selected row at rank 55 had 14. Two came from the search, four from rechecks and eight from the final comparison.

The final comparison measures the candidate, Klipper defaults and your current registers in turn. Each of four rounds uses fresh measurements with penalties for audible chopper frequencies and clicks. The table also applies a small penalty for frequencies just above the audible threshold and for high hysteresis. The final rounds omit that penalty ([why](SCIENCE.md#practical-rules-distilled-so-far)). When your registers take part, Tune recommends a change only if another set scores lower in every round. Check the sound separately.

The run claims a gain over Klipper defaults only when its recommendation vibrates less than them in each round, with the penalties left out. The gain, printed with two decimals, must also be 1.01x or more, for example `1.04x less vibration`. Otherwise the run claims no gain and says why.

If a final move fails, check `tune.log` and repeat the run. Even with all moves complete, the tuner can skip your original registers. They may fall outside the search ranges, fail a driver limit or be excluded by `SKIP_AUDIBLE`. On an axis with two drivers, their original registers can differ. In these cases `CHOPPER_TUNE SAVE=1` and `CHOPPER_SAVE` skip that motor and explain why. Another motor that passed its comparison can still be saved.

The run tries and recommends only registers inside the ranges of the table below. By default the ranges leave out `TBL` 0 and effective hysteresis 16 ([why](METHOD.md#datasheet-driven-scoring-not-just-measurement)). To let the run try `TBL` 0 or effective hysteresis 16, widen the `TBL` range or raise `MAX_HYSTERESIS`, for example `CHOPPER_TUNE MOTOR=A TBL=0:3 MAX_HYSTERESIS=16`. When your registers are outside the ranges, the register search starts from the nearest combination inside them. When Klipper defaults are outside the ranges or `SKIP_AUDIBLE` skips them, the run leaves them out of the rounds. So the run prints no line about a gain over Klipper defaults.

For a manual save, copy the [`CHOPPER_SAVE`](#chopper_save) command from the final message or `tune.log`. Keep both `MOTOR` and `REVIEW`.

If a motor has no clear peak, tuning skips it and continues with the next motor. The console suggests a command for the speed with the highest vibration, for example `CHOPPER_TUNE MOTOR=A SPEED=64`. It shows this after the result or before an error on the next motor. If neither motor has a clear peak, the run ends with an error and suggests a command for each motor.

| parameter | default | meaning |
|---|---|---|
| `MOTOR` | `AB` | classic kinematics: `A`, `B`, or `AB` = both (A = `stepper_x`, B = `stepper_y`), the second seeded with the first one's winner; `x`/`y`/`xy` also accepted |
| `CARRIAGE` | — | `generic_cartesian` only: explicit carriage name (or `xc,ylc` across distinct X/Y axes); `MOTOR=A` and `MOTOR=B` are rejected |
| `CHIP` | auto | `generic_cartesian` only: accelerometer section name (required on multi-carriage axes, e.g. `CHIP="adxl345 Tool0"`) |
| `SPEED` | auto | skip the resonance scan and tune at this speed, mm/s. Needs `MOTOR=A` or `MOTOR=B`, since each motor has its own resonance speed |
| `SAVE` | `0` | `1` requests automatic saving. If all changes pass the checks above, Tune backs up the config, writes the changes and restarts Klipper |
| `ALLOW_AUTOTUNE` | `0` | `1` runs an inspection measurement on a motor managed by `klipper_tmc_autotune` without saving; incompatible with `SAVE=1` |
| `ITERATIONS` | `1` | repeats per candidate, at least 1. Increase on noisy machines |
| `TBL` / `TOFF` / `HSTRT` / `HEND` | `1:3` / `1:8` / `0:7` / `0:15` | register ranges (`lo:hi` or a single value) |
| `TPFD` | `0:15` | TPFD range, TMC2240/5160 only |
| `MAX_HYSTERESIS` | `15` | the highest effective hysteresis the run tries; `16` is the datasheet maximum |
| `AUDIBLE_KHZ` | `30` | estimated chopper frequency, kHz, below which a combo counts as audible; raise it if the winner still whines ([why](METHOD.md#datasheet-driven-scoring-not-just-measurement)) |
| `AUDIBLE_WEIGHT` | `0.25` | score penalty for an audible combo |
| `SKIP_AUDIBLE` | `0` | never try or recommend an audible combo, instead of just penalizing it |
| `ACCEL` | `max_accel/10` | acceleration of the speed scan and the register search moves; on an axis with two motors the default can be higher ([why](AWD.md#two-motors-on-one-axis-awd)) |
| `CSV` | `0` | `CSV=1` uses Klipper CSV capture for both stages. [Multi-motor axes](AWD.md) require streaming |
| `NO_RAW` | `1` | raw samples are off by default (`RECOMPUTE=1` unavailable); set `0` to record `raw.sqlite3` on both the speed scan and register search |
| `DRY_RUN` | `0` | print the plan, its ranges and the ETA, do not move anything |

**`generic_cartesian` and IDEX (`CARRIAGE=`).** On `generic_cartesian` ([setup guide](SETUP.md#generic_cartesian-and-idex)), `CHOPPER_TUNE DRY_RUN=1` without `CARRIAGE=` maps every carriage group, coupled rail, `[tmcXXXX stepper …]` section, travel range and sensor without moving or sending G-code. Select the carriage explicitly with `CARRIAGE=<name>` across `CHOPPER_TUNE`, `CHOPPER_FIND_SPEED`, `CHOPPER_COLLECT`, `CHOPPER_VERIFY`, `CHOPPER_DEMO`, `CHOPPER_ANALYZE`, `CHOPPER_SAVE` and `CHOPPER_RESTORE DEFAULTS=1` (for example `CARRIAGE=xc,ylc` in `Tune` or `Save`; pass `CHIP=<sensor>` on multi-carriage axes for measurement commands `Tune`, `Find Speed`, `Collect`, `Verify` and `Demo`, whereas `Analyze`, `Save` and `Restore` do not take `CHIP=`; `MOTOR=A`, `MOTOR=B` and `CSV=1` are rejected). Automatic `SAVE=1` (`CHOPPER_TUNE SAVE=1` and `CHOPPER_ANALYZE SAVE=1`) and `WHOLE_FILES=` replacement are disabled on `generic_cartesian`: review results, run `CHOPPER_VERIFY CARRIAGE=<name>`, and confirm writes manually with `CHOPPER_SAVE CARRIAGE=<name> REVIEW=<code>` using the exact `CARRIAGE=` list printed by `Tune`. In `CHOPPER_ANALYZE CARRIAGE=<name> APPLY=1`, `chopper_autotune_guard` verifies live `CHOPCONF` fields on every member driver of a coupled rail and rolls every driver back to baseline if any write disagrees. `CHOPPER_CLEAN` protects the latest save-eligible dataset of each carriage group independently.

**Disk space and raw samples.** Before moving, Tune, Collect, Find Speed and Map check free bytes and inodes across target partitions. With `MOTOR=AB`, Tune checks the combined budget of both motors upfront. Writes repeat the check during the run because other host processes can consume free space. New `CHOPPER_TUNE` runs default to `NO_RAW=1` and warn before motion that `RECOMPUTE=1` will be unavailable. The tool never disables an explicit `NO_RAW=0` silently; if space is short, it stops before motion.

## CHOPPER_FIND_SPEED

To repeat a scan at 1 mm/s intervals, use `CHOPPER_FIND_SPEED MOTOR=A STEP=1`. This takes roughly twice as many speed points as `STEP=2` over the same range. `CHOPPER_TUNE` uses the default step. To use a peak from this scan, pass its speed with `SPEED` and the same `MOTOR` to `CHOPPER_TUNE`.

The scan finds peaks on a three-point moving average. Their prominence must reach 15% of the smoothed range. The scan compares the original readings at those peaks and at both ends of the range. It recommends the slowest interior peak that reaches half the largest of those readings. A plateau that reaches the first or last speed can appear as an uncertain point to check.

**How far the scan can go.** `MAX_SPEED` sets the initial upper bound. With no interior peak and two successive rises to a new maximum, a complete scan can continue above that bound. Before the run, `DRY_RUN=1` shows how many extra moves are possible and the highest speed they can reach. The plan includes any extension that has already started.

To finish an interrupted scan, repeat the original command with `DATASET=` set to the scan directory. Keep the original bounds, step, repeats and measurement settings. The scan fills the gaps in the saved plan before deciding whether to extend it. If the motion limits no longer fit, or an older scan lacks the original bounds for an extension, start a new run without `DATASET=`.

The scan uses Klipper defaults and attempts to restore the previous registers afterwards. If it fails, [check the drivers](SETUP.md#homing-and-driver-temperature).

The scan offers no speed if a move lacks a measurement or the sensor reports lost samples. Check the first error in the log.

After a successful scan, the console and `find-speed.log` show the command that tunes the motor at the speed found, for example `CHOPPER_TUNE MOTOR=A SPEED=58`. Without a clear resonance peak, that speed is the one where the motor vibrates most.

Open `report.html` in the scan folder shown in `find-speed.log`. It lists the tuning speed and additional peaks to check. A weak peak can matter even if Tune chose a different speed. When you [preview Verify](#chopper_verify), check that the speeds you use are listed.

| parameter | default | meaning |
|---|---|---|
| `MOTOR` | `A` | classic kinematics: motor to scan, one per run: `a`/`b` (a = `stepper_x`, b = `stepper_y`); `x`/`y` also accepted |
| `CARRIAGE` | — | `generic_cartesian` only: single X/Y carriage to scan (for example `CARRIAGE=xc`) |
| `CHIP` | auto | `generic_cartesian` only: accelerometer section mounted on `CARRIAGE` (required on multi-carriage axes) |
| `MIN_SPEED` / `MAX_SPEED` | `20` / `120` | scan range, mm/s |
| `STEP` | `2` | speed increment, mm/s |
| `ITERATIONS` | `1` | repeats per speed |
| `MEASURE_TIME` | `1.0` | target cruise seconds per move (shrinks at high speeds to fit the axis) |
| `ACCEL` | `max_accel/10` | move acceleration; on an axis with two motors the default can be higher ([why](AWD.md#two-motors-on-one-axis-awd)) |
| `DATASET` | new | pass an existing directory to resume it |
| `CSV` | `0` | `CSV=1` uses Klipper CSV capture instead of streaming |
| `TRIM` | `0.1` | fraction excluded at each end of the cruise window. CSV defaults to `0.25` of the full capture at each end |
| `NO_RAW` | `1` | set `0` to keep raw accelerometer samples alongside the scores and plot |
| `DRY_RUN` | `0` | plan and ETA only |

A `peak` is an interior maximum whose prominence reaches 15% of the smoothed scan’s range. Verify also checks smaller local maxima (`weak peak`) that stand out by at least 15% of their own height. A `scan-edge maximum` lacks data on one side. Its true peak may lie outside the scan.

## CHOPPER_COLLECT

Search for registers at a given speed. The ranking uses pairs of forward and return moves with the same registers, speed and iteration. If the sensor loses samples, the log keeps the reading and the ranking excludes the whole pair.

To resume under the same conditions, repeat the command with the run directory in `DATASET=`. On TMC2240 and TMC5160 with fixed `TPFD`, Collect confirms live `TPFD` on every driver of the axis after homing and enabling the motors. Before moving or editing `manifest.json`, Collect checks `TPFD` mode, that post-homing `TPFD` confirmation and saved validation rounds. Under `klipper_tmc_autotune`, it also reads live `TPFD` before motion. If an older dataset with moves lacks post-homing `TPFD` confirmation or a condition changed, Collect stops before motion. The dataset stays readable in `CHOPPER_ANALYZE`; start a new run without `DATASET=`. The search repeats only the missing or invalid stroke of an incomplete pair. Extending a grid folder to wider ranges starts fresh validation rounds. New archives record the phase of each move (`search`, `recheck` or `final`), so repeated grid expansions and raised `ITERATIONS` retire only prior final-comparison slots while keeping search and recheck repeats intact. Candidate rechecks, finalist selection, ranking and new move IDs exclude prior final-comparison iteration slots in both continuous and resumed runs. If an older pre-upgrade archive lacks move phases and its earlier final-comparison slots cannot be separated from search repeats — including when a widened search was interrupted before upgrading — Collect stops before homing, moving or editing the archive and asks for a new run without `DATASET=`. An older archive without prior final-comparison slots — whether interrupted before upgrading or widened and interrupted after upgrading — resumes normally. Earlier records remain in the archive for inspection in `CHOPPER_ANALYZE`. The final comparison always uses fresh moves. An interrupted descent reuses its recorded starting registers, even if the seed dataset has moved. Keep the search ranges and scoring settings unchanged for an interrupted run.

After a successful search with a new result to save, the console and `collect.log` suggest two commands. `CHOPPER_ANALYZE MOTOR=A APPLY=1` sets the registers this run found, so you can hear them. `CHOPPER_SAVE MOTOR=A` saves them. After a run on motor B, both commands have `MOTOR=B`. `CHOPPER_ANALYZE` needs it: without `MOTOR`, it takes the newest run of any motor. The commands are missing when the run's winner matches the registers that Klipper runs now and reads again at its next start. Then there is nothing to hear or save, and `CHOPPER_SAVE` skips this motor. When klipper_tmc_autotune manages the motor, the commands are missing too, and `collect.log` ends with the steps to switch autotune off for this motor.

| parameter | default | meaning |
|---|---|---|
| `SPEED` | required | resonance speed, mm/s (or a `lo:hi` range) |
| `MOTOR` | `A` | classic kinematics: motor to tune, one per run: `a`/`b` (a = `stepper_x`, b = `stepper_y`); `x`/`y` also accepted |
| `CARRIAGE` | — | `generic_cartesian` only: single X/Y carriage to measure (for example `CARRIAGE=ylc`) |
| `CHIP` | auto | `generic_cartesian` only: accelerometer section mounted on `CARRIAGE` (required on multi-carriage axes) |
| `SEARCH` | `grid` | `grid` = full sweep (hours), `descent` = multi-start coordinate descent (minutes) |
| `TBL` / `TOFF` / `HSTRT` / `HEND` | `1:3` / `1:8` / `0:7` / `0:15` | register ranges (`lo:hi` or a single value), as in `CHOPPER_TUNE` |
| `TPFD` | off | TPFD range, TMC2240/5160 only |
| `MAX_HYSTERESIS` | `15` | the highest effective hysteresis the run tries, as in `CHOPPER_TUNE` |
| `SEED_FROM` | — | start the descent from another dataset's winner (fast second motor); when that winner is outside the ranges, the descent starts from the nearest combination inside them |
| `AUDIBLE_KHZ` / `AUDIBLE_WEIGHT` / `SKIP_AUDIBLE` | `30` / `0.25` / `0` | the audible limit, its penalty, and skipping instead, as in `CHOPPER_TUNE` |
| `ITERATIONS` | `1` | repeats per combination, at least 1 |
| `VALIDATE` | `3` | recheck the top N candidates until the top N holds, for up to four rounds. The best rechecked candidate enters the final comparison as in [`CHOPPER_TUNE`](#chopper_tune). With `0` the run skips rechecks and the comparison and claims no gain |
| `MEASURE_TIME` | `1.25` | cruise seconds per move |
| `ACCEL` | `max_accel/10` | move acceleration; on an axis with two motors the default can be higher ([why](AWD.md#two-motors-on-one-axis-awd)) |
| `TRIM` | `0.1` | guard fraction of the cruise window (with `CSV=1`: `0.25` of the whole capture) |
| `DATASET` | new | pass an existing directory to resume it |
| `NO_RAW` | `0` | do not keep raw samples (saves space, disables `RECOMPUTE`) |
| `CSV` | `0` | classic `ACCELEROMETER_MEASURE` CSV capture instead of streaming |
| `DRY_RUN` | `0` | plan, its ranges and ETA only |

## CHOPPER_ANALYZE

Register searches use the same pairs as [Collect](#chopper_collect). Recomputing from raw data cannot recover lost samples. `CHOPPER_ANALYZE` verifies committed captures in `raw.sqlite3` and raw files rather than trusting unconfirmed log references, including after a retried move or a restart. When raw storage stopped early because disk space ran low or SQLite filled up, `CHOPPER_ANALYZE` without `RECOMPUTE=1` warns that raw captures are incomplete and ranks configurations from the recorded scores, whereas `RECOMPUTE=1` stops and tells you to omit `RECOMPUTE=1`. If disk space is too low to write `report.html`, free space first or add `NO_HTML=1`. If the dataset contains two successful readings for the same move, start a new run without `DATASET=`. When the dataset records a final comparison plan, confirming the winner requires every move in that plan.

After `SEARCH=grid VALIDATE=0` the top-ranked result has no final check. Review it first with `CHOPPER_ANALYZE DATASET=<folder>`. Without `APPLY=1` or `SAVE=1` this leaves the printer and its configuration unchanged.

If `manifest.json` specifies a positive `validate` and has no `winner`, validation is incomplete. You can inspect the ranking. The tool blocks `APPLY=1` and `SAVE=1`. Resume the register search with a positive `VALIDATE` value or start a new run. Older datasets without `validate` and grid searches with `VALIDATE=0` still allow saving from the ranking. Check the original log first. An older version could record a winner even when the final comparison failed. On TMC2240 and TMC5160, fixed-`TPFD` archives from older versions without post-homing `TPFD` confirmation and legacy archives that mix fixed and swept `TPFD` modes across search ranges, winner fields or move records stay viewable in `CHOPPER_ANALYZE`, while `SAVE=1` refuses them before editing files or restarting Klipper and asks for a new run.

If `cleanup_complete` is `false`, the run did not confirm that the printer settings were restored. Saving and applying this result are blocked even with `VALIDATE=0`. [Check the printer](SETUP.md#homing-and-driver-temperature) before resuming. If Klipper rejects a live `APPLY=1` partway through, the tool tries to put back the loaded registers. If that fails or autotune manages the driver, follow the restart instructions in the log before moving.

Run `CHOPPER_ANALYZE MOTOR=A` for the latest search on A. Download `report.html` from the run folder under `config/chopper-autotune/datasets/` in Mainsail or Fluidd. Analyze and Find Speed reports open offline. The summary works without JavaScript. Enable it for the charts. When `config/chopper-autotune/` exists and `NO_HTML=1` is omitted, `CHOPPER_ANALYZE` also updates [`chopper-autotune/summary.html`](WORKFLOW.md#viewing-results-in-mainsail-or-fluidd-without-ssh) with SVG charts that work without JavaScript. Offline analysis does not read live `printer.cfg`, so unconfirmed runs appear there as `Measured`.

Read the selection at the top first. Rank 1 can differ from the final choice because the ranking includes search moves and repeats within the run's ranges. The report covers that run only. Check later [Verify results](#chopper_verify) before saving.

| parameter | default | meaning |
|---|---|---|
| `DATASET` | latest | dataset directory to analyze |
| `MOTOR` | any | classic kinematics: `a`/`b`, the newest run of this motor, the same run `CHOPPER_SAVE` takes. With a `DATASET` of another motor the command refuses |
| `CARRIAGE` | any | `generic_cartesian` only: newest run of this X/Y carriage (`CARRIAGE=xc`) |
| `TOP` | `15` | rows in the console table |
| `AUDIBLE_KHZ` / `AUDIBLE_WEIGHT` / `SKIP_AUDIBLE` | as collected | the audible limit, its penalty, and skipping instead, as in `CHOPPER_TUNE`; by default the dataset is ranked the way its run ranked it, and `SKIP_AUDIBLE=0` lifts the run's skip |
| `RECOMPUTE` | `0` | recalculate vibration from raw samples and count clicks over the entire capture, including acceleration and braking |
| `TRIM` | as collected | with `RECOMPUTE=1`, remove this fraction from each end of the constant-speed part of a streamed move or of the whole CSV capture. Omit it to keep the original window. If the old run lacks the cruise duration and original trim, you cannot change the window |
| `HTML` / `NO_HTML` | `<dataset>/report.html` | report path / skip the report |
| `APPLY` | `0` | apply the winner live via `SET_TMC_FIELD`, until Klipper restarts. The console names the command that saves the winner. It names none when Klipper loaded the winner from the config at its last start and reads it again at its next start. On a motor with klipper_tmc_autotune, the console names no such command (see [With klipper_tmc_autotune](SETUP.md#with-klipper_tmc_autotune)). While temporary chopper registers differ from the loaded settings, Tune, Collect, Find Speed and Demo stop [before motion](#chopper_tune). On a driver without a dedicated enable pin, Klipper restores the configured TOFF the next time it enables the motor |
| `SAVE` | `0` | write the winner of the analyzed run into the config (backup first) and restart Klipper. Before the restart the console names the registers and the run, as with `CHOPPER_SAVE` |

## CHOPPER_VERIFY

Before saving, check whether Tune helped at other speeds. In [#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180), tuning at 98–99 mm/s reduced vibration there but increased it by nearly 60% at 25 mm/s.

1. Check the unsaved `CHOPPER_TUNE` result. If it says `unchanged`, Tune kept your registers. You can skip Verify for that motor without repeating Tune. If Tune compared a different winner with your settings, enter `CHOPPER_VERIFY MOTOR=A` for motor A (`MOTOR=B` for motor B), or pass `CARRIAGE=<name>` on `generic_cartesian` (adding `CHIP=<sensor>` on multi-carriage axes).
2. **While the printer is stationary**, check the registers, speeds and move count. The plan includes the tuning speed and peaks from this motor's Tune scan, including weak peaks. An `uncertain` peak lies near the scan edge, looks like a single spike or lacks support in one or both directions.
3. If a speed you care about is missing, preview again with `CHOPPER_VERIFY MOTOR=A SPEEDS=25,50`, for example. In `SPEEDS`, list whole **motor speeds** in mm/s within the scan range. On CoreXY, motor speed matches toolhead speed along X or Y. It can differ on diagonals. If you specified `SPEED` in Tune, there was no scan. Add at least one other speed.
4. Check that the sensor mount is unchanged, the printer is idle, the bed is clear and the nozzle has clearance. **Copy the entire command with `REVIEW` to start motion.** The code works once for this plan. Use `DRY_RUN=1` to preview without issuing a code.

Tune reads the X and Y step modes before the register search so Verify can detect a change before homing. Results from versions that didn't record these modes can't be verified. A new preview replaces the previous confirmation code. Finish other chopper commands first.

At each speed Verify compares your registers with the Tune result in spreadCycle. Four rounds with two register sets in both directions take 16 moves per speed. Three speeds take 48 moves plus XY homing and parking. The limit is 25 speeds to avoid homing on the test registers. Your registers go first in rounds 1 and 4, the Tune result in rounds 2 and 3. Speed order reverses each round.

**Read the result** in the console or `verify.log`. Positive values mean more vibration. Check each direction separately. Parentheses show changes by round.

- `Keep your settings` means vibration rose in all four rounds in at least one direction at one speed. The console, `verify.log` and **Results** then print manual next steps; nothing runs automatically. Keep your current settings as the safe default. Copy any commands you need before starting a new `Tune`, because `Tune` replaces **Results**. For a worse secondary peak, you can run `CHOPPER_TUNE MOTOR=… SPEED=…` without `SAVE=1`. Manual `SPEED=` skips the speed scan, moves right away and replaces the current Tune review. If that run picks different registers, preview the other speeds with `CHOPPER_VERIFY MOTOR=… SPEEDS=…` before saving. If more than 24 other speeds were tested, preview and finish each listed `Verify` check one by one.
- `Inconclusive` or `Insufficient data` means the result is unclear. Check for missing moves, buffer overflows, clicks, mixed results or original readings close to the noise floor at rest.
- `Lower vibration` means vibration fell in every round in both directions at every tested speed. Compare prints or sound separately. Other speeds remain untested.

Verify flags a direction if any reading with your registers is at or below the 95th percentile of vibration at rest. This is a conservative check for a weak signal. Four rounds describe this run and cannot establish how often it will repeat.

Each line also gives the range for the candidate and the original settings. See [repeatability](CHECK.md#repeatability). In **Results**, the ranges refer to the latest Verify for that motor. A warning can still cover an earlier speed omitted from this check.

**Stopping and recovery.** Use [`CHOPPER_STOP`](#chopper_stop). Verify tries to restore your original registers and driver mode even on a stop. If it cannot confirm the restore, check the driver with `DUMP_TMC` and [recover axis positions](SETUP.md#homing-and-driver-temperature) before continuing. A mismatch with the loaded settings blocks motion before the test. On classic kinematics Verify requires one motor on the selected axis; on `generic_cartesian`, `CARRIAGE=<name>` verifies single-motor carriages and coupled single-axis rails such as `ylc`. Selected drivers must be free of klipper_tmc_autotune control. Verify checks both axes before homing, so a TMC2660 on either X or Y rules out Verify.

Verify checks for an unhomed Z with Z hop enabled and for hot drivers. If either check fails, the previous report and Save warnings stay in place. Follow the [recovery steps](SETUP.md#homing-and-driver-temperature), then preview a new plan. An interruption during XY homing already blocks Save.

Verify leaves the config untouched and Klipper running. The read-only check can replay the latest `verification.json`. See the [example in the console, Results and JSON](CHECK.md#verify-example). [Save](#chopper_save) tracks warnings for each motor and Tune result separately. Checking B or previewing a plan leaves A’s warning in place. A repeat with `Lower vibration` clears warnings only at the speeds it tested. A new Tune starts without the old warnings. Keep the `verify/` folder beside `review.json`. It holds the warnings for each run. For checks made before this update, read the original Verify result before saving.

## CHOPPER_REPEATABILITY

Check how much vibration readings vary at one speed with the same motor settings. You can run this check without Tune. It leaves the config, Tune results, Verify warnings and Save decisions unchanged.

Use a Cartesian, CoreXY or H-Bot printer with one carriage, one motor per X/Y axis, an accelerometer and `FORCE_MOVE`. Kalico’s `limited_*` modes have separate axis limits and are unsupported. The selected motor must already use spreadCycle. Both drivers must support register readback. A TMC2660 or klipper_tmc_autotune on either axis rules out this check.

1. **Preview without motion.** Wait for the printer to finish other jobs. Enter `CHOPPER_REPEATABILITY MOTOR=B SPEED=98`. Choose `MOTOR=A` or `MOTOR=B`. Set `SPEED` to the belt speed in whole mm/s, above zero and within the printer limits. Lower it if the stroke won't fit. Use `SOCKET` only to specify a custom Klipper socket path.
2. Check the motor, current, speed, travel and acceleration. Secure the sensor, clear the bed and check nozzle clearance. If you added `DRY_RUN=1` to preview without a code, repeat the command without that option to get one.
3. **Copy the entire command with `REVIEW` to start.** Each new code replaces the previous one and works once for the exact plan. If the code is rejected, preview again without `REVIEW`.

The tool checks the active motion limits and how the controller and each driver count steps. If it cannot confirm the step settings or detects an X/Y offset or an active bed mesh, it stops before motion and leaves the settings untouched.

After these checks, the tool homes X/Y, parks at the center and measures vibration at rest. It makes 16 measurement moves in eight forward and return pairs, then homes X/Y again.

**Stopping and recovery.** Use [`CHOPPER_STOP`](#chopper_stop) and wait. X/Y may still move to home. If a print starts during the check, stop the print and rehome X/Y before moving. A driver warning or failed readback can also leave X/Y unhomed. Check the drivers with `DUMP_TMC` and check cooling after a thermal stop. Then [recover axis positions](SETUP.md#homing-and-driver-temperature) before continuing.

**Read the result** in the console or `~/printer_data/config/chopper-autotune/repeatability.log`. Read `forward` and `reverse` separately. Each line shows the median, minimum, maximum, [range](CHECK.md#repeatability) and click count for eight moves. A range of 5% means the highest and lowest readings differ by 5% of the median. With `Near noise floor`, percentages may be misleading.

The same folder holds one `repeatability.json`. A failed run can leave the previous report or an incomplete series. Use the result only if `id` matches your `REVIEW` code and `complete` is `true`. A lost reading ends the series. Check the sensor and log before requesting a fresh plan. [How to share a series](CHECK.md#share-a-fixed-settings-series).

## CHOPPER_DEMO

Use a `TRIM` fraction of at least 0 and less than 0.5. Set `ROUNDS`, `REPEATS` and `ITERATIONS` to positive integers.

The default `TRIM` is `0.25` for both motors together and `0.1` for a single motor. For example, `TRIM=0.1` drops the first and last 10% of each sample window. The joint show temporarily sets `M220 S100` and `minimum_cruise_ratio=0`, disables input shaping and restores the previous settings afterward. With one motor per axis, clear any X/Y offset and active bed mesh first. Save the mesh before clearing it if you need it again. If the stroke is too short to reach the recorded speeds, check the estimated peak speeds in the log.

A missing measurement prevents a verdict for that comparison. If the two values tie at two decimal places, the display says `same vib`. A demo dataset is for inspection only. To apply or save settings, use a completed register search.

Listen to the two settings in each round. The order reverses after every round. Use an even number of rounds so a steady change in vibration, for example as the driver warms up, affects both settings equally.

After each complete round, the console shows the mean vibration on DEFAULTS and on TUNED. It also shows the gain: `motor A, defaults 1040 -> tuned 1000: 1.04x less vibration`. Where TUNED vibrates more, the line ends with `1.02x more vibration`.

The show of both motors gives one result for both motors together, not the gain of each motor. After that result, the console names `CHOPPER_DEMO MOTOR=A` and `CHOPPER_DEMO MOTOR=B`, with the other parameters of the show. Each plays only its motor and measures the gain of that motor.

By default `MOTOR=AB` plays both motors together, using the last tuning speed of each motor when available. Omit `SPEED` for this show. Set a belt speed only with `MOTOR=A` or `MOTOR=B`. On `generic_cartesian`, pass `CARRIAGE=<name>` (or `CARRIAGE=xc,ylc` across X and Y) and include `CHIP=<sensor>` whenever a selected carriage shares an axis with another carriage, in both the audible show and `REPORT=1`; `MOTOR=A` and `MOTOR=B` are rejected. Only [Map](#chopper_map) accepts `PRINT_SPEED`.

The audible show uses `ROUNDS=4` and `REPEATS=4` per setting in each round. The **Show** button requests `ROUNDS=2 REPEATS=2`. `TRIM` excludes a fraction of each end of the sample window for both joint and single-motor shows. DEFAULTS means the baseline you chose with `DEFAULT` or, if omitted, Klipper defaults. TUNED normally means the loaded registers. Demo does not select an unsaved Tune candidate.

If you set `SPEED` for both motors, Demo stops before moving. Add `DRY_RUN=1` to see which motor can play at that speed. If both motors already use DEFAULTS and neither is managed by klipper_tmc_autotune, the preview lists their registers.

Without `SPEED`, a motor with no tune gets a resonance scan first. Only the show of both motors together refuses to start in that case. For a motor with tuned registers, it names the command that plays only that motor; otherwise, the command that tunes the motor. When a scan finds no clear resonance, that motor does not play. The demo names the command that plays it at the speed where it vibrates most.

`REPORT=1` prints the measured numbers (how much less vibration, per motor, with bars) one motor at a time instead of the audible show; `DEFAULT=tbl,toff,hstrt,hend` replaces the driver's stock registers in DEFAULTS (the show and the report; a TMC2240/5160 keeps its stock TPFD, and values the driver cannot take are refused before anything moves); `ITERATIONS` sets the rounds of the report (default `4`).

When the motors play one at a time (one motor, or `REPORT=1`), `MEASURE_TIME` sets the target cruise seconds per move (default `1.0`, shorter where the axis is too short). `ACCEL` sets the move acceleration (default `max_accel/10`). On an axis with two motors the default can be higher ([why](AWD.md#two-motors-on-one-axis-awd)). On such an axis, a longer `MEASURE_TIME` can raise the default `ACCEL` in the show of both motors. `DRY_RUN=1` prints what would play and moves nothing. For an axis with two motors, see [Two motors on one axis](AWD.md#two-motors-on-one-axis-awd).

The demo refuses to start when a driver runs registers set live by `CHOPPER_ANALYZE APPLY=1` or `SET_TMC_FIELD` instead of the registers from the config. The console names these registers. The demo reads each driver with `DUMP_TMC` before anything moves, even before a resonance scan. If the demo cannot check the current registers, it stops before moving. Check the output of `DUMP_TMC STEPPER=stepper_x REGISTER=CHOPCONF` for the stepper named in the log. The demo plays the registers that Klipper loaded from its config when it last started. At the end, the demo puts them back on the drivers. Putting them back would undo the registers set live. To keep them, run that `CHOPPER_ANALYZE` again with `MOTOR=` of that motor added and `SAVE=1` in place of `APPLY=1`. Or write them into the config and restart Klipper. To drop them, restart Klipper. `DRY_RUN=1` sends no G-code, so it does not check for registers set live.

When the config gives a motor the same registers as DEFAULTS, the demo of that motor refuses.

The refusal names these registers and says that they come from the config Klipper loaded. If you edited the config after Klipper started, restart Klipper: it reads the edit only when it restarts.

The show of both motors refuses only when the config gives both motors the same registers as DEFAULTS. When it gives them to only one motor, that motor plays the same registers in DEFAULTS and TUNED. The console says so before the show and in its result. It names no command that plays only that motor. A motor that klipper_tmc_autotune manages plays the registers the demo reads from its driver after the first homing.

## CHOPPER_SAVE

**After Tune, Current or Extruder**, copy the complete `CHOPPER_SAVE` command from the result. Keep `MOTOR` and all 16 characters of `REVIEW`. Add `DRY_RUN=1` to preview the proposed currents or registers. Send the original command to save exactly that result without another measurement, move or heating cycle.

`REVIEW` works once. A preview keeps it valid. A new measurement with Tune, Collect, Current or Extruder cancels the previous review, even on another motor. The command checks the results, driver registers, `run_current`, `microsteps` and `interpolate` against both the loaded settings and the files for the next restart. On TMC2240 it also checks `driver_SLOPE_CONTROL`. Omitting the option is equivalent to setting it to zero. A mismatch stops the entire save. If an older Tune did not record SC, repeat Tune for a new confirmation. Check the latest result or repeat the test. For Current and Extruder, leave hearing options out of the save command.

**If Verify found higher vibration**, the original Save command stops the entire batch before writing or restarting Klipper. Check the motor, speed, direction and percentage with `DRY_RUN=1` or in **Results**. Keep your settings unless you have a reason to accept the increase.

- To save anyway, use the complete new command from the refusal or confirm the warning in **Results**. The new `REVIEW` code covers those motors, that Tune result and the warnings shown. Previewing keeps the code valid. Starting another Verify expires it. If there is no confirmation command, check **Results** or repeat Tune. Removing `REVIEW` or using `CHOPPER_ANALYZE SAVE=1` cannot bypass the stop for that candidate.
- **An inconclusive Verify warns but allows saving.** Check the preview first. A previous increase still blocks the original Save command.
- **If Save reports `Verify A did not finish` or `Verify B did not finish`, it blocks the write.** Check `verify.log`, the driver settings and available disk space. Follow the [recovery steps](#chopper_verify) before repeating the check at the listed speeds.
- [Automatic saving in Tune](#chopper_tune) checks both directions at one speed. It never starts Verify on its own.

**`CHOPPER_SAVE` without parameters previews A, B and E** (or every `generic_cartesian` X/Y carriage and `E`). It leaves the files untouched and Klipper running. If a macro uses this command to save, add `MOTOR` on classic kinematics: use `CHOPPER_SAVE MOTOR=AB` for both gantry motors, `MOTOR=E` for the extruder or `MOTOR=ABE` to include all three (for one gantry motor, `MOTOR=A` or `MOTOR=B`). With `REVIEW`, always include the matching `MOTOR` or, on `generic_cartesian`, `CARRIAGE=<name>` (for example `CHOPPER_SAVE CARRIAGE=xc,ylc REVIEW=<code>`; `CHOPPER_SAVE CARRIAGE=<name>` without `REVIEW=` previews and prints the required `REVIEW=` command without editing files, and `MOTOR=E` saves `[extruder]`).

**Without `REVIEW`**, the command selects the latest **registers** for each requested motor when you run it. An interrupted run can leave an older result selected. Check the run names with `DRY_RUN=1` before writing. To save a current from a measurement, include `REVIEW`.

Save backs up each config file it edits and reuses matching copies. After saving, it restarts Klipper once. The console lists the saved registers and runs and explains any skipped motors.

**If Save loses contact with Moonraker**, wait for the connection to return.

- If you see `You can retry the same Save command`, preview the original command with `DRY_RUN=1`. Check the result before retrying. Save checks the settings again.
- If Save cannot rule out a write to Moonraker, the code expires. Compare the config, `chopper-autotune/backups/` and `chopper-autotune/last-save.json` before restarting Klipper or repeating the measurement.

**When a motor is skipped**

- The Tune result says the comparison with your original registers was skipped. This check applies to `CHOPPER_TUNE` results. A separate `CHOPPER_COLLECT` run and an explicit `CHOPPER_ANALYZE SAVE=1` do not require this comparison.
- Klipper already uses the selected registers and will load them again at its next start. If you have edited the files without restarting, the files may differ. In that case a save without `REVIEW` can still write the registers.
- The run recorded no winner. See [incomplete validation and grid searches](#chopper_analyze).
- The run predates the last `CHOPPER_RESTORE` for this motor. Saving it would undo the rollback. For A and B the console names the run and the override command `CHOPPER_ANALYZE DATASET=… SAVE=1`.
- [klipper_tmc_autotune](SETUP.md#with-klipper_tmc_autotune) manages the motor or was active during the run.
- [The drivers on the axis](AWD.md#two-motors-on-one-axis-awd) have changed since the run.

Manual `CHOPPER_SAVE` without `REVIEW` and `CHOPPER_ANALYZE SAVE=1` skip the SC check. Repeat Tune if SC has changed. On TMC2240 and TMC5160, saving any fixed-`TPFD` run requires post-homing `TPFD` confirmation in `manifest.json` and matching `driver_TPFD` on every motor of that axis in both loaded Klipper settings and on-disk config files. Pre-homing archive fields from older versions do not confirm what `TPFD` ran after homing macros. Completed older fixed-`TPFD` archives and legacy archives that mix fixed and swept `TPFD` modes across ranges, winner metadata or move records — including archives created before `ranges` was recorded — remain viewable in `CHOPPER_ANALYZE`, while `CHOPPER_SAVE` with or without `REVIEW` and `CHOPPER_ANALYZE SAVE=1` refuse them before editing files or restarting Klipper and ask for a new tuning run or a consistent `TPFD=` sweep. Clean swept-`TPFD` archives from before `ranges` still save normally. If `driver_TPFD` changed after a confirmed run, Save refuses before writing and leaves your `driver_TPFD` untouched; run a new search, sweep `TPFD=` or restore the measured `driver_TPFD` first. When all requested motors are refused, Save leaves config files, legacy `.chopper-backup.cfg` copies and `REVIEW` confirmations untouched, so the next restart loads the same configuration. Without `REVIEW`, a partial or single-motor save, its `DRY_RUN=1` preview and an empty save for selected motors migrate only `.chopper-backup.cfg` copies permitted for those motors, keeping explicit `MOTOR=ABE` migration when safe while leaving an independent copy on an unselected motor untouched and stopping before editing files if migrating a shared copy would change an unselected or rejected motor's effective settings. If there is nothing to write, Klipper keeps running.

The hearing options `AUDIBLE_KHZ`, `AUDIBLE_WEIGHT` and `SKIP_AUDIBLE` default to the values used in each run.

A run of an older version of the tool, or one with `TBL=0:3` or `MAX_HYSTERESIS=16`, can record a winner with `TBL` 0 or effective hysteresis 16. By default the search leaves out these edges ([why](METHOD.md#datasheet-driven-scoring-not-just-measurement)). When `CHOPPER_SAVE` saves such registers, the motor's line in the console warns about it. The line also names the command that searches again without these edges, for example `CHOPPER_TUNE MOTOR=A`, or `CHOPPER_EXTRUDER` for the extruder. The save still goes ahead. `CHOPPER_TUNE SAVE=1` and `CHOPPER_ANALYZE SAVE=1` warn the same way.

The preview and Save check the same target files before uploading anything. Keep each TMC section in one file. After an `[include]`, start a new section before adding options. Klipper and Kalico expand `**` differently in `[include]` paths. When `**` matches different files with sections under those two rules, Save and Restore stop even after a restart. Replace `**` with explicit `[include]` paths such as `[include motors/*.cfg]` and restart the firmware first. If the error names a file that cannot be read as UTF-8, keep a copy and check its encoding before retrying.

If Save cannot identify a run because its `manifest.json` is missing or damaged, it stops before selecting an older result. Check the folder named in the error. To inspect a different run, use `CHOPPER_ANALYZE DATASET=/path/to/run` with the full path to its folder.

## CHOPPER_RESTORE

**`DEFAULTS=1`** resets chopper registers in tuned TMC sections and keeps `run_current`. Use `MOTOR=A`, `B`, `E` or a combination such as `AB` on classic kinematics; on `generic_cartesian`, use `CARRIAGE=<name>` (such as `CARRIAGE=xc,ylc`) for X/Y carriages, `MOTOR=E` for the extruder, or omit both to reset all tuned X/Y carriages and `E` while leaving Z-axis `[tmcXXXX stepper …]` sections untouched (`WHOLE_FILES=` is disabled on `generic_cartesian`). Without `MOTOR` or `CARRIAGE` the command covers all supported tuned sections. On an axis with multiple motors it resets all drivers on that axis. Defaults are `2/3/5/0` for TMC2208/2209, `2/3/5/2` with TPFD 4 for TMC2240/5160, `1/4/0/7` for TMC2130 and `2/4/3/3` for TMC2660.

**`BACKUP=1`** undoes only the last save. It restores the previous `driver_*` and `run_current` lines and removes any it added. Other lines and `SAVE_CONFIG` calibrations stay in place. If the original values are already back, Klipper keeps running. Repeating Backup never undoes an earlier save.

If a value differs from both the saved and original values, Backup stops before writing. This also covers a deleted line that existed before the save. Compare the saved, current and proposed values in the console. To keep your edits, stop here. To discard them and undo the last save, copy the displayed `CHOPPER_RESTORE BACKUP=1 REVIEW=…` command. Over SSH use `chopper-autotune restore --backup --review CODE`. A further change invalidates that code.

**`CURRENT=1` previews restoring the latest `run_current` save.** Use it when you saved a lower current, then saved `Tune` registers and later lost steps. Unlike `BACKUP=1` or `ALL=1`, it restores `run_current` and keeps later `driver_*` registers intact.

1. Run `CHOPPER_RESTORE CURRENT=1` while the printer is idle. Check the save date, motors, config files and `run_current` values before and after. The preview warns that confirmation edits those config files and runs `RESTART`.
2. To apply it, copy the complete `CHOPPER_RESTORE CURRENT=1 REVIEW=…` command from the preview. Over SSH run `chopper-autotune restore --current`, then `chopper-autotune restore --current --review CODE`.
3. Confirmation clears older `REVIEW` codes, updates the config files and restarts Klipper once. Restoring the previous value does not prove that value is suitable for printing. After the restart, repeat `CHOPPER_TUNE` on the restored current and check a test print.

Restore current stops on external edits to the recorded `run_current` or changes to config files and sections. Both `BACKUP=1` and `ALL=1` remain available for the open series afterwards.

**`ALL=1` previews a series of saves.** For example, if you saved a lower current and then saved new registers, Backup undoes only the registers. Undo all can also restore the original current. It leaves other options and `SAVE_CONFIG` calibrations in place.

1. Run `CHOPPER_RESTORE ALL=1`. Check the first save date, files, motors and values. A return to a default removes the line the tool added. Stop here to keep your settings.
2. To proceed, copy the complete `CHOPPER_RESTORE ALL=1 REVIEW=…` command with the `REVIEW` code from the preview. Over SSH, run `chopper-autotune restore --all`, then `chopper-autotune restore --all --review CODE` on the same host. A change to the files or journal requires a new preview.
3. Klipper restarts once after a change. If every line is already back, confirmation just closes the series. The next save starts a new series. Neither Backup nor a repeated confirmation can reapply an intermediate value.

Undo all stops on a change to the set of config files or motor sections, or a conflicting edit to a recorded line. Matching the value from before the last write counts as a rollback. Comments and line endings do not affect that comparison. Check the proposed values before confirming. To keep an edit, cancel and restore only the lines you need by hand.

Restoring A or B clears the panel's measurements for both motors. [Touchscreen controls](WORKFLOW.md#from-the-touchscreen--klipperscreen)

In the config folder, `chopper-autotune/last-save.json` records the series. Independent `.chopper-backup.cfg` copies left in place for other untouched motors stay separate from the recorded backups. A later `DEFAULTS=1` or `CHOPPER_SAVE` migration of such an independent copy drops both that copy and any nested `[include]` files reachable only through it from the recorded layout, so `BACKUP=1`, `DEFAULTS=1` and `ALL=1` remain available while conflicting copies or external edits on recorded files or sections still block restore. After an upgrade, the previous version's last recorded save can be the first step. Earlier saves cannot be reconstructed. Each `chopper-autotune/backups/<file>.bak` holds the file before its latest save. Before replacing a recorded copy for the first time, the tool preserves it in `chopper-autotune/originals/` for manual recovery. Undo all never replaces a whole file with a copy.

Omit `MOTOR` for `BACKUP=1`, `CURRENT=1` and `ALL=1`. All restore modes require an idle printer. `DEFAULTS=1` counts as a save, so `BACKUP=1` can undo it.

**If a save or restore was interrupted**, check which files changed before you retry. Keep a separate copy of the current config, the backups and `last-save.json` if present.

Each file is checked again just before upload. A concurrent edit can still land after that check. If an upload fails, other files may already have changed. Check both the confirmed uploads and the file that failed. Save can reuse a `REVIEW` code after a failed first backup only if it can verify that the files stayed unchanged. It checks the result again on retry.

- **Undo all was interrupted.** Run `CHOPPER_RESTORE ALL=1` again. Check the remaining changes before confirming. If the series is already closed, check the loaded settings and run `RESTART` while idle if needed.
- **The record matches the copies.** To undo the save, run `CHOPPER_RESTORE BACKUP=1`. It skips lines that already have their original values. If the files are correct but you lost the restart confirmation, check which settings Klipper loaded. Restart Klipper while idle if it still uses the previous settings.
- **The record is damaged or disagrees with the copies.** Restore stops before moving copies, editing files or restarting Klipper. Compare the affected TMC sections with the backups. Recover only the values you can verify. Keep the record even if it is damaged. Deleting it would hide the conflict.
- **There is no record.** This can happen with older versions or after an interrupted first save. With copies available, `CHOPPER_RESTORE BACKUP=1` lists the files it would replace and stops. Check the list against the backups. To keep later edits, copy only the needed lines by hand.

**Replacing whole files discards all later changes, including `SAVE_CONFIG` calibrations.** Only if you want to replace every listed file, copy the full command with `WHOLE_FILES` from the preview. Over SSH use `chopper-autotune restore --backup --whole-files CODE` with the displayed code. A change to a file or its copy invalidates the code. Review a new preview before trying again. The touchscreen never confirms replacement for you.

Older versions may leave `config/steppers.chopper-backup.cfg` beside `config/steppers.cfg`. An `[include config/*.cfg]` can load the copy and override your settings. Before moving these copies into `chopper-autotune/backups`, uploading edits or consuming a `REVIEW` code, Save and Restore compare the effective configuration before and after migration across direct and nested `[include]` chains. This check also covers restored backup contents in `BACKUP=1` and `WHOLE_FILES`, including plain `.bak` copies and unincluded `.chopper-backup.cfg` copies before a `WHOLE_FILES` code is issued and again before files are replaced. The command stops before modifying or deleting any file when it detects any of these configuration errors:

- **Unsafe or ambiguous `[include]` paths:** an absolute `[include /...]` path, a `..` segment, or a `**` wildcard that matches different files with sections in Klipper and Kalico.
- **Direct include of a migrated copy or missing target:** a direct `[include ...chopper-backup.cfg]` line that would fail to open the moved file on restart, or a direct `[include ...]` target missing from the configuration that `WHOLE_FILES` would put back.
- **Missing section or option after migration or `WHOLE_FILES` replacement:** a section or any required option — such as `run_current`, `cs_pin` or `uart_pin` (`tmc2240` accepts either `uart_pin` or SPI `cs_pin`), paired `chain_length` and `chain_position` on SPI chains, step settings or `[extruder] max_temp` — missing from the resulting configuration, including when `WHOLE_FILES` restores a different TMC driver model such as `tmc2209` replaced by `tmc2208` or `tmc5160` replaced by `tmc2240`. On `tmc2240`, `rref` must stay within `12000..60000`. Optional defaults omitted in a backup copy, such as `interpolate: True` or `position_min: 0` in `[stepper_*]`, match the firmware default and do not block `WHOLE_FILES`. Where Klipper provides a default `sense_resistor` or `rref` and Kalico requires an explicit line, `WHOLE_FILES` checks the active firmware flavor and stops with an explanation if the firmware flavor cannot be confirmed. Missing required options report the actual file where the option is missing.
- **Unparseable driver current or `sense_resistor` on restart:** an invalid `run_current`, `hold_current`, `sense_resistor` or `interpolate` in the remaining active file, such as `0,8` or `0,11` with a comma, non-numeric text or a value at or below zero, which the old copy previously masked and Klipper cannot parse on restart.
- **Unintended driver setting change on restart:** a different effective `run_current`, `hold_current`, `sense_resistor`, `interpolate` or unselected motor's `driver_*` in the remaining active file, such as `0.8` changing to `1.6`, `hold_current` changing from `0.4` to `0.8` or `sense_resistor` changing from `0.11` to `0.22` during `DEFAULTS=1` or a register save. Numerically equal forms such as `0.8` and `0.80`, `0.40` and `0.4`, or `0.11` and `0.110` are accepted, and explicit current writes via `CHOPPER_SAVE REVIEW=…` or full-file `WHOLE_FILES` restores remain allowed without overwriting owner settings automatically.

Each refusal names the affected motor or section, the file paths and the values so you can fix the active config file first. When migration proceeds, the console lists the sections that used values from old copies, and `DEFAULTS=1` reports `run_current untouched` only when the effective post-restart `run_current` stays the same. Klipper stops reading moved copies after the next restart. A preview or a migration error leaves all copies, files and `REVIEW` codes in place. When `DEFAULTS=1` finds no tuned sections in active config files for the requested motors, it surfaces the exact migration refusal if a legacy copy for a selected motor has a current or option mismatch, tells you to run `RESTART` when moving a legacy copy changes effective registers toward defaults without restarting, and leaves independent copies on unselected motors and active `REVIEW` codes untouched.

## CHOPPER_CURRENT

Estimate `run_current` for each motor with free-air moves at belt speeds up to 200 mm/s. By default the test uses `max_accel`, subject to Kalico’s per-axis limits on `limited_*` kinematics.

**Current and Envelope use an experimental check for lost steps.** Both axes need physical endstops and standard XY homing. Clear any X/Y offset and active bed mesh first. Save the mesh before clearing it if needed. A `[bed_mesh]` section with no active mesh can stay configured. The test refuses sensorless homing, `[homing_override]`, `[gcode_macro G28]`, `[ratos_homing]`, `[dual_carriage]` and Beacon XY homing. It also refuses `[endstop_phase]` on X/Y steppers. Clear the bed, check toolhead and dock clearance, and watch the printer. At the start and after each set of strokes the tool runs `G28 Y` and then `G28 X` to compare step counters. A normal exit finishes with `G28 X Y`. If `G28 Y`, `G28 X` or `GET_POSITION` fails or leaves step counts unconfirmed, cleanup skips that closing `G28 X Y`. Treat X and Y as unconfirmed: wait until the printer is idle, inspect both axes and home X/Y manually before moving. On a restore warning, check `DUMP_TMC`, motion limits and, when `[bed_mesh]` is configured, `BED_MESH_OUTPUT` while idle before moving. Only residual position loss is detectable. Skips in opposite directions can cancel. Stop and check the endstops if homing is inconsistent. [How the check works](SCIENCE.md).

`DRY_RUN=1` checks homing compatibility, XY offsets and the bed mesh without moving. On Kalico the tool lifts axis acceleration limits only during stress strokes. It restores and checks them before homing. If that check fails, inspect `SET_KINEMATICS_LIMIT` before moving. Envelope tests the selected drivers in spreadCycle. Allow for different torque in stealthChop.

Both tests check `run_current` for all X/Y drivers before moving. Even with `MOTOR=A`, homing moves both axes. If Klipper reports a different value, check for temporary overrides such as `SET_TMC_CURRENT`. Restore the configured current before retrying. To keep a temporary setting, update your config first and restart Klipper. Current also checks each test setting and its restoration before homing. Current tracks test current writes per motor from the moment `SET_TMC_CURRENT` is sent, so an interrupted run never resets a motor whose current it has not yet changed. If a print starts while a lowered test current is active, Current checks live state before each restore write. It restores the configured current only when the driver still holds that test current. Another client can still act between a status check and command dispatch. The check accounts for driver rounding. It uses Klipper’s reported values and cannot measure electrical current.

The test requires enough acceleration and travel to reach 200 mm/s. Otherwise it stops before motion and reports the limiting setting. It finds the skip threshold by bisection and recommends `threshold × MARGIN` (default `2.0`). Use `MARGIN` of at least 1, `RESOLUTION` of at least 0.001 A and a positive `MIN_CURRENT` no higher than the lowest selected motor's configured current. A rounded recommendation below the measured threshold blocks saving.

To save the proposed currents without repeating the test, use the [CHOPPER_SAVE](#chopper_save) command with `REVIEW` from the result. Even `CHOPPER_CURRENT SAVE=1` now stops for review. Update any macros that expect an automatic write and restart. After changing the current, repeat `CHOPPER_TUNE` and review the result. Skip that step for motors managed by klipper_tmc_autotune, which writes its own registers on startup.

Defaults are `MIN_CURRENT=0.3` A, `RESOLUTION=0.05` A and `PER_MOTOR=0`.

On coupled-XY both motors are written the **max** of the two recommendations, though never above each motor's own configured `run_current` (the config is each motor's rating boundary — A/B are not guaranteed identical parts): they share one kinematics and the threshold gap is mechanical drag that drifts (measured: a per-motor 0.60 A hit a speed ceiling its 0.95 A twin did not). `PER_MOTOR=1` keeps the measured split. An axis with two motors is refused for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)).

Parameters: `MOTOR`, `MARGIN`, `MIN_CURRENT`, `RESOLUTION`, `PER_MOTOR`, `ACCEL`, `SAVE`, `DRY_RUN`.

**Limits of the current test.** It moves without printing at belt speeds of 100, 150 and 200 mm/s. On CoreXY, 200 mm/s of belt speed in these diagonals is about 141 mm/s of toolhead speed. Nozzle contact with curled plastic or infill, and higher belt speeds, are outside the test. `MARGIN` multiplies the measured current threshold; it does not measure torque reserve against those loads. `MIN_CURRENT` sets the search floor before the margin is applied, not a separate floor on the recommendation. The recommendation never exceeds the configured current, even with a larger margin. Record your working `run_current` values before lowering them. After saving and re-tuning, verify with representative prints. If steps are lost, preview returning the previous current with `CHOPPER_RESTORE CURRENT=1`, restart and re-tune. To undo a current change and subsequent register saves together, [preview the series](#chopper_restore).

## CHOPPER_ENVELOPE

Estimate how fast each motor can run at its configured current. The [Current requirements and limitations](#chopper_current) apply. The test increases belt speed from 150 to 350 mm/s at full acceleration, then tests accelerations from 1 to 4 times `max_accel` at a moderate speed by default. The recommendation includes a 1.3× margin.

Each stroke runs ±25 mm around the center on each axis it moves (a diagonal on CoreXY; less on a small printer), from standstill to standstill. For the strokes the tools set Klipper's `minimum_cruise_ratio` to 0, so a stroke brakes as hard as it accelerates, undo an `M220` speed factor left from a print, and switch input shaping off (it smooths what the motors get below the planned move; unshaped is the harder load); afterwards all three go back to what they were, and so does the acceleration in force (an `M204` left from a print).

The rungs are belt speeds. A rung a stroke still cannot reach at that acceleration, or past what the velocity limits in force let the belt run (√2 times `max_velocity` on CoreXY, where the head runs a diagonal; once on Kalico's `limited_corexy`), is dropped with a note naming what would reach it: a rung never reached would pass as held, and a speed ceiling the test stopped short of is reported as untested, not as a limit. This is the *motor* limit only — which speeds are quiet vs ringy is `CHOPPER_MAP`, and the real top-speed limit is usually hotend flow, not the motor.

**Why the ladder tops out at 350:** at 256 microsteps that is already ~450k steps/s on one motor — near the step-generation budget of common 32-bit boards; past it the failure mode is a Klipper "step rate" shutdown mid-test (which aborts and proves nothing about the motor), and printing never cruises there anyway. Raise `MAX_SPEED=` if your microstepping/MCU allows.

This test moves the printer and temporarily changes motion settings. It does not save them to the configuration.

The default speed ladder uses `MIN_SPEED=150`, `MAX_SPEED=350` and `STEP=50` mm/s. The acceleration test uses `ACCEL_PROBE_SPEED=150` mm/s. You can also set `MOTOR`, `ACCEL` and `DRY_RUN`.

## CHOPPER_MAP

Map shows how vibration changes with belt speed on one motor. It identifies peaks and dips directly from the median at each measured speed. Repeat the measurement before acting on an isolated peak. It uses spreadCycle and the chip’s live chopper registers, which may differ from the loaded configuration after a temporary change. Check print quality on a test print. The map cannot establish a top print speed.

The defaults are `MOTOR=A`, `MIN_SPEED=20`, `MAX_SPEED=250`, `STEP=10` mm/s, `ITERATIONS=1`, `MEASURE_TIME=1.0` s and `ACCEL=max_accel/4`. Run `CHOPPER_MAP MOTOR=B` to measure the other motor.

Use `PRINT_SPEED` for toolhead speed along an axis this motor drives. On CoreXY a straight X or Y move at 150 mm/s drives both belts at 150 mm/s. At the same toolhead speed on a 45° diagonal, one belt runs at 212 mm/s and the other stops. The active belt depends on the diagonal. For speeds between samples, Map shows the requested speed and the nearest measured speed. It offers no speed advice outside the measured range.

Only a complete map shows peaks, dips and `PRINT_SPEED` advice in **Results**. Starting a new measurement clears this motor’s previous result.

**If Results says “Repeat Map A” or “Repeat Map B”**, the panel and `CHOPPER_ENVELOPE` have skipped an older summary. Smoothing could swap peaks and dips even on a complete scan. Use [`check.py --dataset <folder>`](CHECK.md) to recalculate peaks from saved readings without moving the printer. To refresh the panel, choose **Advanced → Map** and repeat only the indicated motor’s scan.

Map switches off both X and Y when parking. If a temporary `TOFF` would be lost, Map names the driver and stops before moving.

**Register checks.** Map checks the registers Klipper reports for the selected driver before each home and after each park. Keep the settings unchanged throughout the run. A change between checks can go unnoticed. If Map cannot confirm the registers, it stops without another home and tries to release X/Y. Check the driver with `DUMP_TMC` and [check the printer](SETUP.md#homing-and-driver-temperature) before moving again.

**Resume.** If a move is missing, check the log. Repeat `CHOPPER_MAP` with the same motor and settings and pass the run folder as `DATASET=`. Map checks the live registers against the saved values before moving. It measures only missing moves. Wait for the run to finish before reading `report.html`. An interrupted run can leave the previous report in that folder.

Start a new map without `DATASET=` if the settings changed or the run has duplicates, overflow warnings or invalid readings. Do the same if `manifest.json` lacks `scan_registers` or shows `cleanup_complete: false`. `CHOPPER_FIND_SPEED` uses stock registers and needs its own folder.

The scan moves the printer without editing the configuration. An axis with two motors is refused for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)).

Use `DRY_RUN=1` to preview the plan. The preview skips live register checks.

Map saves scores and a plot by default (`NO_RAW=1`). Use `NO_RAW=0` to keep accelerometer samples. Streaming trims `TRIM=0.1` from each end of the cruise window. With `CSV=1` the default is `TRIM=0.25` at each end of the full capture.

## CHOPPER_BELTS

**Compare repeatable pluck frequencies on CoreXY or H-bot.** The head parks at the rear. Two short jogs identify the sensor’s X and Y directions. Wait for the cue and pluck the middle of the longest free span on each belt. Use equal lengths on identical belts. `PLUCKS=6` allows six attempts per belt. Two plucks must show a peak within 3% of each other.

`TOLERANCE=5` compares the absolute frequency difference with 5% of the mean. For example, 100 and 105 Hz differ by 4.88% in either order. The display and `belts.json` report the measured peaks. The tool cannot tell which harmonic produced them. **Check the peaks independently before adjusting a belt.**

The relative tension estimate assumes the same harmonic on both belts. With `SPAN` in cm the log shows two estimates in newtons, one assuming the fundamental and another assuming the second harmonic. Other harmonics are possible. `MU=7.7` sets the linear density in g/m for a typical 6 mm GT2 belt.

Use `SHOW=A` or `SHOW=B` to identify a belt by motion. When idle, a pluck test or `SHOW=` jog switches X/Y off and clears their homing on exit, including on `CHOPPER_STOP` and on multi-motor axes. Z stays enabled. If a print starts or print status is unavailable, the tool stops further jogs and leaves the motors untouched.

`CHOPPER_BELTS SWEEP=1` compares the two diagonal responses using Klipper’s `TEST_RESONANCES`. It needs `[resonance_tester]`. The gap can come from the frame. Use changes between runs to track the response after mechanical work.

Sweep defaults are `MIN_FREQ=30`, `MAX_FREQ=200` Hz and `HZ_PER_SEC=2` Hz/s.


KlipperScreen marks **✓ Belts** only for a pluck test with measured peaks. Older versions sometimes halved the frequencies before saving. If **Results** asks you to repeat Belts, run `CHOPPER_BELTS` without `SWEEP=1`. A sweep writes `belts_sweep.json` and keeps the previous pluck result.

Parameters: `SPAN`, `MU`, `PLUCKS`, `TOLERANCE`, `SHOW`, `SWEEP`, `MIN_FREQ`, `MAX_FREQ`, `HZ_PER_SEC`, `DRY_RUN`.

## CHOPPER_EXTRUDER

`CHOPPER_EXTRUDER` tunes the extruder motor. **Both tuning and `DEMO=1` heat the hotend and move filament.** The default is `TEMP=200` °C. Choose a temperature suitable for the loaded filament and hotend. The motor feeds a few millimetres and retracts the same length. At the 3 mm stroke limit the motor cannot reach 49 mm/s. Use a lower filament speed.

The tool waits up to five minutes for the hotend to reach `TEMP` within 3 °C. It also waits for `min_extrude_temp` and Klipper’s permission to extrude. You can request `CHOPPER_STOP` while it heats or cools. If the heater target changes, or the temperature leaves this range during measurement, the tool stops before the next series of moves.

[`FORCE_MOVE`](https://www.klipper3d.org/G-Codes.html#force_move) bypasses Klipper’s normal extrusion checks. Before sending each series of moves, the tool checks the [temperature and `can_extrude`](https://www.klipper3d.org/Status_Reference.html#heater) of `[extruder]`. It stops if the reported temperature is below `min_extrude_temp`, Klipper refuses extrusion or either reading is unavailable.

If sensor updates stop, Klipper can still show the last temperature. The tool also checks `T0` in the `M105` reply. Once the firmware marks the reading stale, it returns zero and the tool stops. A missing or ambiguous `T0` also stops the run. If you have a custom `M105` macro, check that it reports the temperature of `[extruder]` once as `T0`.

These checks cannot interrupt moves already sent. The tool asks Klipper to turn the heater off on exit, even if it was on at the start. After a failure, verify that the heater target is zero. Check the sensor and temperature settings before retrying.

Before heating and again after enabling the motor, the tool checks `run_current` and the chopper registers. If you changed the current temporarily, restore the configured value before retrying. For `klipper_tmc_autotune`, the tool still checks the current but takes the register values from the enabled motor. It validates those live registers before switching the driver to spreadCycle or moving filament.

Before disabling the motor, the tool checks the restored registers, driver mode and current. If it cannot confirm them, the run stops without saving. Check `DUMP_TMC STEPPER=extruder` and the heater target before retrying.

Tuning scans filament speeds on Klipper defaults unless you set `SPEED`. It searches at that speed or the strongest peak. The search uses the same register ranges as `CHOPPER_TUNE` and keeps `TPFD` unchanged. In four final rounds the tool alternates up to three finalists with your active settings and, when allowed, Klipper defaults. On TMC2208 under `klipper_tmc_autotune`, it also adds distinct valid `driver_*` settings from the config as a sixth set. It reverses the order each round. The log shows vibration, clicks and the search penalty for edge settings separately.

**The tool keeps your settings unless a finalist lowers both vibration and the hearing score in every round without adding clicks.** A mean vibration ratio that rounds to 1.00× counts as a tie. A sensor overflow stops the run without retrying the move. The result applies only to the tested speed.

To save the displayed result without heating again, use the `CHOPPER_SAVE MOTOR=E REVIEW=…` command from Results. With `SAVE=1`, the tool backs up the config and writes a confirmed improvement after cleanup. The same comparison is required for `SAVE_LAST=1`, `CHOPPER_SAVE MOTOR=E` and the E part of `MOTOR=ABE`. After you remove `[autotune_tmc extruder]` on a TMC2208 and restart Klipper, Save requires that the registers now active took part in those rounds. If you changed the motor settings, skipped the config registers during tuning or lack this comparison, tune E again. Starting another E tune retires the previous result even if you stop the new run.

`DEMO=1` compares Klipper defaults with the tuned registers so you can hear the difference.

Tuning scans filament feed speeds from `MIN_SPEED=1` to `MAX_SPEED=12` mm/s. Setting `SPEED` skips the scan. Only the demo defaults to `SPEED=5`. For a demo at the speed you tuned, use the value from `Resonant filament speed`. Two rounds play the settings in opposite order. The console reports their mean vibration and the change.

Parameters: `TEMP`, `SPEED`, `MIN_SPEED`, `MAX_SPEED`, `TBL`, `TOFF`, `HSTRT`, `HEND`, `MAX_HYSTERESIS`, `AUDIBLE_KHZ`, `AUDIBLE_WEIGHT`, `SKIP_AUDIBLE`, `SAVE`, `SAVE_LAST`, `DEMO`, `ALLOW_AUTOTUNE`, `DRY_RUN`.

## CHOPPER_STOP

Request a stop before config writing starts. The reply `stop requested.` cancels future automatic `SAVE=1` uploads and `RESTART`; it does not by itself confirm register recovery. Once the job closes the stop channel to write the config or exit, `CHOPPER_STOP` replies `no active measurement`. Any upload or `RESTART` already in progress then finishes. While idle, the job restores settings and re-homes X/Y. `CHOPPER_BELTS` without `SWEEP=1` switches X/Y off when idle so you can move the head by hand. If a print is active or print status is unavailable, cleanup skips `G28`, axis moves and motor disable. It checks print state before each restore step and restores only motion settings, mesh profile, currents and drivers that the run modified and the print has not replaced. If the print already changed parameters or moved, cleanup leaves the active print untouched. On a thermal stop, the overheat warning keeps priority and reports `motors off` only after verifying X/Y disable while idle. When any modified setting or `DUMP_TMC` register remains unconfirmed, the console names what to check and blocks saving. `CHOPPER_EXTRUDER` asks Klipper to turn the hotend off even if it was on at the start. After an unconfirmed restore or shutdown, check the drivers and hotend target before moving.

## CHOPPER_STATUS

Works right after installation, even before the first measurement. Without `DATASET=`, it checks the directory lock on `~/printer_data/config/chopper-autotune` and reports free bytes and inodes. It reads loaded settings from Moonraker without sending G-code; `URL=` overrides `http://127.0.0.1:7125`. The output shows kinematics, configured TMC drivers, one-option-per-line `[autotune_tmc …]` carry-over blocks and sensor config presence. It prints the `ACCELEROMETER_QUERY CHIP=…` command for each selected sensor so you can verify live readings separately. Before any measurement exists, the command prints `Saved runs: none yet` and exits cleanly.

On `generic_cartesian`, `CHOPPER_STATUS` lists `[tmcXXXX stepper …]` sections and groups recognized carriages, coupled rails, bounds and sensors. When `dual_carriage` status is available, the summary also shows current IDEX modes such as `PRIMARY`, `COPY` or `MIRROR`. Run `CHOPPER_TUNE DRY_RUN=1` to inspect per-group readiness, or pass `CARRIAGE=<name>` (plus `CHIP=<sensor>` on multi-carriage axes) to preview and tune individual X/Y carriages; `MOTOR=A` and `MOTOR=B` are not accepted. If `[extruder]` uses a supported TMC driver, preview it without heating via `CHOPPER_EXTRUDER DRY_RUN=1`.

When saved runs exist or `DATASET=` names a run folder, `CHOPPER_STATUS` shows measurement counts and pace. With `DATASET=`, the command stays offline. Register searches with multiple starts or rechecks have an estimated move count. Once the count reaches that estimate, `CHOPPER_STATUS` stops showing time remaining. Wait for the result in the log.

## CHOPPER_CLEAN

Previews and deletes old raw sample archives (`raw.sqlite3` and `raw/`) in `~/printer_data/config/chopper-autotune/datasets/`. The command locks the results directory without following symbolic links and verifies Chopper dataset manifests, the SQLite `captures` schema in `raw.sqlite3` without modifying database files or journals, and pre-`#181` `raw/*.csv.gz` headers and links. It keeps run folders, `manifest.json`, `measurements.jsonl`, `report.html`, config backups and `Verify` warnings intact. Because `manifest.json` never changes, pending `REVIEW` codes and adverse `Verify` save blocks remain valid.

`CHOPPER_CLEAN` stops while another Chopper command holds the lock. It protects the latest save-eligible dataset of each motor (applying offline `Save` checks, including post-homing fixed-`TPFD` confirmation), the current `REVIEW` datasets and their speed scans. Protected folders and folders without raw archives are left untouched. Any unverified folder or top-level file in `datasets/`, or any unverified archive, unfamiliar file or symbolic link inside a candidate folder, stops the command before the first deletion.

Without `REVIEW=`, `CHOPPER_CLEAN` deletes nothing and shows the reclaimable bytes. It warns that `CHOPPER_ANALYZE RECOMPUTE=1` is lost permanently for those runs; a later `NO_RAW=0` run will not restore them. `CHOPPER_CLEAN REVIEW=<code>` re-computes the plan under the lock and checks each file's device, inode, size, modification and status-change timestamps and content digest before unlinking. It refuses files changed after the preview, prints a per-run summary on completion and lists exact deleted files if an error stops cleanup partway. At zero free bytes or inodes before a preview exists, `CHOPPER_CLEAN` deletes nothing automatically and prints a shell-escaped manual SSH command; if free space drops to zero after a valid `REVIEW=` code was created, `CHOPPER_CLEAN REVIEW=<code>` still verifies and deletes the previewed files.

| parameter | default | meaning |
|---|---|---|
| `REVIEW` | preview | pass the code printed by `CHOPPER_CLEAN` to delete the exact previewed raw sample files |
| `DRY_RUN` | `0` | preview reclaimable raw sample files without storing a confirmation code |

## Command line

CLI-only extras: `chopper-autotune simulate <grid-dataset>` (replay the descent offline, report the gap to the best measured grid point) and `chopper-autotune compare <A> <B>` (winners, rank correlation, top overlap). Macro commands disable raw sample storage with `NO_RAW=1`; on the CLI `--no-raw` and `RAW=0` work as well. Expert flags `SOCKET=`/`URL=` override the klippy socket path and the Moonraker URL.
