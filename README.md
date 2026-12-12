# chopper-autotune

**Closed-loop, measurement-driven auto-tuning of TMC stepper driver chopper registers for Klipper.**

[Русская версия](README_RU.md)

[![tests](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

> **Status: hardware-validated.** The full pipeline — chopper tuning with click-aware scoring plus measured run-current tuning — runs on a real printer (CoreXY, TMC2209, ADXL345); broader driver and printer coverage is still early.

## Contents

- [Why](#why)
- [The problem](#the-problem)
- [The approach](#the-approach) · [how it works](#how-it-works-today) · [datasheet-driven scoring](#datasheet-driven-scoring-not-just-measurement)
- [The science](#the-science)
- [Two runs by design](#two-runs-by-design)
- [Usage](#usage) · [macro name conflicts](#macro-name-conflicts) · [klipper_tmc_autotune](#with-klipper_tmc_autotune) · [two motors on one axis](#two-motors-on-one-axis-awd) · [one command](#the-simple-way--one-command) · [touchscreen](#from-the-touchscreen--klipperscreen) · [step by step](#the-manual-way--step-by-step) · [command reference](#command-reference)
- [Stack](#stack) · [Prerequisites](#prerequisites) · [Roadmap](#roadmap)
- [Prior art](#prior-art--credits) · [Datasheets](#datasheets) · [License](#license)

## Why

- **One command.** `CHOPPER_TUNE SAVE=1` finds each motor's resonance speed, searches the register space and writes the winner into `printer.cfg` in ~20 minutes — no graphs to read, no numbers to copy.
- **Measured on *your* hardware, not guessed.** Every candidate is scored from real toolhead-accelerometer data on your motors, belts and supply voltage — not computed from a database.
- **Real numbers.** On the reference printer (CoreXY, TMC2209): ~2× less measured vibration than Klipper defaults at the resonance speed, zero audible clicks — and the tuned chopper survives the worst-case torque test at **2.5× less current** than the default one. That margin let us drop `run_current` 1.8 → 1.0 A: motors 3.2× cooler, at the quietest state the rig has ever measured.
- **What tuning spreadCycle is for.** Lower measured vibration and — the part nobody advertises — **torque margin**: on the reference rig the tuned chopper holds the worst-case stress at 0.42 A where the default needs ~1.1 A. Margin you can spend on a lower, cooler run current; `CHOPPER_CURRENT` estimates a lower current from free-air motion tests. It targets *vibration*, not perceived loudness — see the [caveat](#datasheet-driven-scoring-not-just-measurement).
- **Won't trade silence for a whine — or for clicks.** The chopper frequency is derived from the registers, so configs that would slip into the audible band are penalised automatically, or with `SKIP_AUDIBLE=1` never tried; if the winner still whines for you, raise the limit (`AUDIBLE_KHZ`, see below). And every measurement counts transient clicks, so a "quiet on average, clicking in fact" config cannot win either.
- **Built for a real printer.** Resumable runs, live progress on the KlipperScreen, a config backup before anything is written, and a `--csv` fallback if streaming misbehaves.

## The problem

Chopper register values (`TBL`, `TOFF`, `HSTRT`, `HEND`, `TPFD`) dramatically affect stepper motor behavior: up to ~30% torque difference, up to 10x vibration difference, plus audible noise. The optimal values depend on the specific motor, driver, supply voltage and mechanics — datasheet defaults are a compromise.

Existing tools leave a gap:

- [chopper-resonance-tuner](https://github.com/MRX8024/chopper-resonance-tuner) and [tmc-chopper-tune](https://github.com/anton-vinogradov/tmc-chopper-tune) — brute-force sweep over the full register grid (~7000 combinations, ~2 hours, ~700 MB of CSV), after which a **human** reads an interactive plot and picks the best point. Semi-automatic at best.
- [klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune) — computes registers analytically from a motor database, **without any feedback from the actual hardware**.

## The approach

Close the loop on real hardware: *apply registers → move the motor → measure vibrations with the toolhead accelerometer → score → pick the next candidate*. Fully automatic, from "run one command" to "paste this block into `printer.cfg`".

### How it works today

`tune` chains everything below into a single command; each piece is also available separately:

1. **`find-speed`** sweeps the speed range on stock (Klipper default) registers — a well-tuned chopper suppresses the very resonance peak the scan is looking for, so the tuned registers are set aside and restored afterwards — builds the magnitude(speed) curve, finds resonance peaks (prominence-based) and recommends the speed for the main run.
2. **`collect`** reads everything it needs from the printer config over the klippy API socket (driver type, current registers, accelerometer, kinematics, axis limits), builds a register/speed plan pruned by datasheet constraints, checks the travel length against the axis span, prints an ETA and, run from a terminal, asks for confirmation.
3. The printer homes XY, parks at the bed center and switches the gantry and head motors off (Z keeps holding). For every combination the tool applies registers via `SET_TMC_FIELD`, runs `FORCE_MOVE` back and forth, and streams accelerometer samples straight from the klippy socket. The end of each move is taken from `toolhead.print_time`, so the metric sees exactly the cruise phase — acceleration and deceleration transients are cut analytically, not by guesswork. On an axis with two motors every X/Y motor stays on, and the head itself moves by `G1` instead: see [Two motors on one axis](#two-motors-on-one-axis-awd).
4. Every measurement is appended to an on-disk dataset immediately; an interrupted run resumes from where it stopped.
5. **`analyze`** aggregates the dataset (mean across directions/iterations/speeds — the fwd/rev difference is real, so a config must be quiet *both* ways to win), penalizes configurations whose chopper frequency falls into the audible range and configurations that produced transient clicks, prints a ranking table (with a clicks column), writes an interactive plotly report and a ready-to-paste `printer.cfg` snippet; `--apply` sets the winner live without restarting Klipper.

Besides the default full-grid sweep, `--search descent` (`SEARCH=descent`) runs a **multi-start** coordinate descent in the AN-001 tuning order — `TBL`+`TOFF` jointly, then `HSTRT`, `HEND`, then `TPFD` — evaluating a few percent of the grid (minutes instead of hours), re-measuring the top candidates before recommending. Several seeds spread across the `TOFF`×`HEND` plane keep the greedy search from getting trapped: phase A sweeps `TOFF` at a fixed `HEND`, so a single low-`HEND` start hides the low-`TOFF`/high-`HEND` valley — starting from a few `HEND` levels lets some run find it. The objective includes the audible-chopper penalty, so the descent does not trade a barely lower vibration for a 15 kHz whine. For the second motor, `SEED_FROM=<dataset>` starts the descent from the winner of the first one — the seed only positions the search, every candidate is still measured on the target motor, so belt tension and mechanics differences are accounted for; a good seed converges in a couple of minutes, a bad one just costs the usual descent time. Any recorded grid dataset doubles as an offline benchmark: `simulate <dataset>` replays the descent against it and reports the gap to the true optimum.

### Datasheet-driven scoring, not just measurement

The accelerometer cannot hear the chopper (ADXL345 samples at 3.2 kHz), but the chopper frequency is *computable* from the registers and the driver clock. That makes the classic "low vibration but nasty audible whine" trade-off automatic: a candidate whose chopper frequency is below the audible limit gets a penalty (`AUDIBLE_WEIGHT`, 25% by default), and with `SKIP_AUDIBLE=1` it is never tried or recommended.

The frequency is an upper bound. A spreadCycle cycle has two slow decays, an on phase and a fast decay. The estimate counts the slow decays in full (24 + 32·`TOFF` clocks each by the datasheets, 12 + 32·`TOFF` on a TMC2660), but the on phase and the fast decay only at their shortest, one blank time each. On a real motor both last longer, the more so the higher the hysteresis, so the real chopper runs lower: the datasheets put the slow decays at 30–70% of the cycle. The default limit is 30 kHz of the estimate. It comes from [#157](https://github.com/anton-vinogradov/chopper-autotune/issues/157): a TMC2209 with 17HS16-2004S1 motors still whined at 26.8 kHz of the estimate and was quiet at 31.3 kHz. Below the limit a combo only gets the penalty, and one that measures enough less vibration still wins: in #157 the quiet combo measured 30% more vibration than the whining one, and the penalty adds only 25%. If the winner whines for you, skip what is below the limit (`SKIP_AUDIBLE=1`) and raise the limit if you need to: `CHOPPER_TUNE AUDIBLE_KHZ=31 SKIP_AUDIBLE=1` tunes the printer of #157. That limit was found with `HSTRT` and `HEND` at 0, and a winner with more hysteresis runs lower, so listen to the winner too.

**It optimises vibration, not perceived loudness.** Sampling at 3.2 kHz, the accelerometer only sees vibration up to ~1.6 kHz — the low-frequency growl/resonance that causes ringing in prints, shakes the frame and tracks motor efficiency and heat. Your ear hears much higher (peak sensitivity ~2–5 kHz), a band the sensor is blind to. So "−N% vibration" means less *measured* low-frequency vibration; it usually but not always sounds quieter — a config can shake the toolhead less yet emit a higher-pitched hiss the ear reads as louder (not the chopper's whine: the chopper frequency above covers that). Optimising true acoustic loudness would need a microphone.

**It refuses clicky winners.** The per-move median is blind to rare transients: a config can win the median while audibly clicking (measured — the datasheet-edge winner clicked ~2× per one-second move at ~65× the median). Every capture therefore also counts clicks over the whole move, with a hardware-calibrated threshold (15× the move median: real clicks measure 22–69×, threshold noise stays under ~13×), and one click per move costs as much as doubling the vibration.

**It leaves out the edges unless you ask.** By default a register search does not try or recommend `TBL` 0 or effective hysteresis 16, the datasheet maximum. The effective hysteresis is (`HSTRT`+1)+(`HEND`−3). In the runs of two testers, the winner had both `TBL` 0 and hysteresis 16. At the resonance those winners vibrated least. But they were noisy at 5 and 10 mm/s. One tester prints overhangs at these speeds. The tool does not measure such low speeds. We do not know which of the two edges makes the noise, so the defaults leave out both. To let a run try an edge, widen the `TBL` range or raise `MAX_HYSTERESIS` (see the [command reference](#command-reference)).

Also datasheet-driven:

- search space constraints (effective `HSTRT`+`HEND` ≤ 16 per datasheet, raw sum ≤ 15 on TMC2660 where Klipper refuses a larger one at config load, `TOFF` = 0 forbidden, `TOFF` = 1 blank-time restrictions) — pruned before any motion;
- per-driver capability matrix: `TPFD` enters the grid only on TMC2240/5160, clock frequencies and blank-time tables match the driver datasheets;
- when the driver runs stealthChop, spreadCycle is forced for the duration of the test and restored afterwards — chopper registers only act in spreadCycle, stealthChop would measure noise. The mode is read from the live driver (`DUMP_TMC`), not only from the config: `klipper_tmc_autotune` with a `silent` or `autoswitch` goal turns stealthChop on at runtime without `stealthchop_threshold` (its default `auto` goal keeps X/Y in spreadCycle and picks stealthChop for Z and the extruder when the motor holds more than 0.3 Nm). Enabling a stepper re-sends its driver registers, and on a stepper without a dedicated enable pin it also resets `toff`, so the tool enables the stepper before writing any register;
- run current is measured too: `CHOPPER_CURRENT` stresses one motor at a time and bisects to the skip threshold with an endstop referee — see the [command reference](#command-reference);
- Z keeps its homing: the tools switch off the gantry and head motors (X/Y, extruders; a run on an axis with two motors switches none of them off), never `M18` or `M84` during a run. A thermal stop switches X/Y off and forgets their homing while Z keeps holding and its homing. A printer whose `G28` lifts an unhomed Z (`[safe_z_home] z_hop`, RatOS `[ratos_homing] z_hop`, Beacon `home_z_hop`) would lift it again on every X/Y homing, and a run re-homes X/Y many times. So on such a printer a job refuses to start with Z unhomed, like Klipper's own tools: clear the bed, run `G28`, start again. Every `SAVE=1` restarts Klipper, which forgets all homing: there, home all axes before the next step. Not covered: `[homing_override]` with `set_position_z` (the stock Voron 0.2) resets and moves Z on every X/Y homing; home all axes after a run and watch the Z travel;
- driver temperature is watched: before a run starts and before every move (every stroke pair in `CHOPPER_CURRENT` / `CHOPPER_ENVELOPE`, every sweep in `CHOPPER_BELTS SWEEP=1`) the tools read the X/Y drivers' over-temperature flags and the TMC2240 die temperature (stop at 100 °C: in [#133](https://github.com/anton-vinogradov/chopper-autotune/issues/133) drivers shut down at 112–121 °C, five of six with no over-temperature warning first). Waits at standstill with the motors under current, like the pluck windows of `CHOPPER_BELTS`, are checked at least once a second. At the first warning the tools stop, switch the X/Y motors off and forget their homing, with no re-home, aiming to stop before the driver shuts itself down. Z keeps holding. A die temperature the sensor cannot report (below −40 °C or above 165 °C) counts as no reading, with a warning. When Klipper shuts down anyway, a run stops at once instead of retrying every move. A TMC2240 left at Klipper's default `slope_control` 0 without `klipper_tmc_autotune`, or holding its full run current at standstill, gets a note. For the second the cure is cooling the driver, not a lower `hold_current`: Klipper advises against it, because a change of current can move a motor.

## The science

Tuning is an experiment, and we keep the lab notebook public:
[docs/SCIENCE.md](docs/SCIENCE.md) explains what each register physically does
(the spreadCycle cycle, coil RL physics, why the optimum is per-motor), what the
accelerometer can and cannot see, and hosts the investigations *with their
outcomes*: the clicks case (resolved — the click penalty came out of it, and the
hysteresis **split** turned out to govern clicking), the cross-check against
klipper_tmc_autotune's analytic model (bugs found on both sides, coil saturation
≈2× measured in-situ, ongoing discussion in
[their issue #339](https://github.com/andrewmcgr/klipper_tmc_autotune/issues/339)),
and the run-current campaign (chopper tuning buys ~2.5× of torque margin —
spend it on a lower current). Negative results included; updated as the
investigation moves.

For the story rather than the physics, [docs/CHRONICLE.md](docs/CHRONICLE.md) is
the same research as a dated log — three directions, each with a spoiler that
walks from the first symptom to the shipped result.

## Two runs by design

The two commands share a dataset on disk. Each run stores its settings in `manifest.json` and scores in `measurements.jsonl`. Runs that keep raw accelerometer readings store them compressed in `raw.sqlite3`.

1. **`collect`** — the slow hardware part. Streams samples from the klippy API socket (no CSV churn in `/tmp`, no SD-card wear; `--csv` falls back to the classic `ACCELEROMETER_MEASURE` path). Interrupted or extended runs resume from the same dataset directory: finished measurements are skipped.
2. **`analyze`** — offline and instant. Raw data is kept in the dataset, so scoring can be reworked and replayed (`--recompute`) without touching the printer.

The multi-start descent already picks its next point online, and the dataset stays append-only and complete — analysis remains replayable offline.

## Usage

Install on the printer host (Klipper restarts at the end):

```
cd ~ && git clone https://github.com/anton-vinogradov/chopper-autotune && bash ./chopper-autotune/install.sh
```

The installer builds the Python environment first and changes the Klipper config only after that works. It expects one Klipper instance with its config in `~/printer_data/config`. It includes `chopper_autotune.cfg` on the first line of `printer.cfg`. That file also enables `FORCE_MOVE` (`[force_move]`): Klipper reads a `[force_move]` section of your own later, so yours still decides. CI runs it on clean Debian bookworm and trixie (amd64, and trixie on arm64).

Long commands run in the background and write their full output to `~/printer_data/config/chopper-autotune/<command>.log` (for example `tune.log`, `find-speed.log`). `CHOPPER_STATUS`, `CHOPPER_SAVE DRY_RUN=1` and `CHOPPER_ANALYZE` without `APPLY`/`SAVE` print straight to the console. If a macro prints `ERROR: chopper-autotune is not installed`, or a run fails with `ModuleNotFoundError` after an OS upgrade, run `bash ~/chopper-autotune/install.sh` again and read its last lines. Do not edit `install.sh` itself: Moonraker refuses to update a modified repo. If you already did, restore it with `git -C ~/chopper-autotune checkout -- install.sh`, then update and run `install.sh` again.

### Macro name conflicts

Klipper keeps one macro per name. When two config files define the same section, Klipper merges them without a warning: for each option, the file it reads last wins. So a macro or a shell command of our name in a file read after `chopper_autotune.cfg` replaces ours. All our macro names start with `CHOPPER_`. Other tools use some of them too: [chopper-resonance-tuner](https://github.com/MRX8024/chopper-resonance-tuner) and [Chopper-tuning-guide](https://github.com/altzbox/Chopper-tuning-guide) define `CHOPPER_TUNE`, and the [gschpoozi](https://github.com/gm-tc-collaborators/gschpoozi) config generator defines `CHOPPER_ANALYZE` with a `chopper_analyze` shell command.

- `install.sh` lists the other config files that define one of our macro or shell command names.
- Ten seconds after every Klipper start, our self-check names each replaced macro on the display and in the console. That name then runs the other tool, not ours.
- The KlipperScreen panel marks such a button with ⚠. Tapping it explains the conflict and sends nothing.

To fix a conflict, keep one of the two tools. In `printer.cfg`, comment out the `[include ...]` line of the other tool, or ours, then run `RESTART`.

### With klipper_tmc_autotune

[klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune) writes its own chopper registers (`tbl`, `toff`, `tpfd`, `hstrt`, `hend`) at every Klipper start, over the `driver_*` values of the `[tmc…]` section. It also writes its StallGuard threshold, CoolStep and, on a TMC2240, a fast `slope_control`. So on a motor with an `[autotune_tmc …]` section, registers saved by this tool would never reach the driver.

- `CHOPPER_TUNE SAVE=1` and `CHOPPER_EXTRUDER SAVE=1` refuse such a motor before they start, and `CHOPPER_SAVE` skips it. Without `SAVE=1` the tuning still runs. The refusal, on the display and in the console, says the log has the details, and the log names the exact lines for that motor.
- You can keep autotune. To use tuned registers on that motor instead:
  1. In its `[tmc…]` section, set what autotune sets there, replacing any such line already present. That is the StallGuard threshold: `driver_SGTHRS` on a TMC2209 (autotune's `sg4_thrs`), `driver_SGT` on a TMC2130, TMC2240, TMC2660 or TMC5160, and on a TMC2240 also `driver_SG4_THRS` (autotune's `sg4_thrs`, 0 included; Klipper v0.13.0 has no such option and would not start with it) and `driver_SLOPE_CONTROL: 3`, which keeps the driver cooler. A TMC2208 has no StallGuard.
  2. Remove the `[autotune_tmc …]` section and restart Klipper.
  3. If the motor homes sensorless, re-tune the StallGuard threshold it homes on before anything else ([Klipper's guide](https://www.klipper3d.org/TMC_Drivers.html#sensorless-homing); on a TMC2240 homing on SG4 that is `driver_SG4_THRS`). The value comes from the autotune section, or its default, and ran under autotune's CoolStep and PWM, which go with the section, so the carried value is only a starting point.
  4. Tune again. A run under autotune measured with its CoolStep on, which lowers the current under load, and the chopper optimum depends on the current. Such results are not saved, not even after autotune is gone, and a dataset is not resumed across the change. A TMC2208 has no CoolStep, so its results are not held back.
- At the end of a run the tool puts back the registers and the mode the driver ran before it. On autotune's motors it reads them live from the driver, and the live mode wins over a `stealthchop_threshold` in the config, since autotune sets the mode itself. If the register read fails, it puts back the config registers, and autotune's return at the next Klipper restart. A run stopped before that read has written nothing and puts nothing back there.
- The tool reads the driver mode, spreadCycle or stealthChop, from the live driver. If that read fails, it follows autotune's goal: `silent` and `autoswitch` mean stealthChop, `performance` means spreadCycle, and so does `auto` on X and Y.
- The KlipperScreen panel shows such a motor as `autotune`, not with the `driver_*` lines of its config.

### Two motors on one axis (AWD)

With a second motor on X or Y (`stepper_x1`, `stepper_y1`: AWD, a gantry driven from both ends, dual Y), Klipper steps both motors of the axis together. `CHOPPER_FIND_SPEED`, `CHOPPER_COLLECT`, `CHOPPER_TUNE` and `CHOPPER_DEMO` then treat the pair as one motor. There is nothing to set. A third motor (`stepper_x2`) joins the same way. Start with `CHOPPER_TUNE DRY_RUN=1`: it moves nothing and prints, for each axis, its drivers, the moves and how near they come to the bed edges, what the run changes while it runs, and the notes below. The Current and Map steps of [the plan](#the-plan--getting-the-most-out-of-your-printer) refuse such an axis for now ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)).

- **The move.** Each measured move is one `G1` of the head through the bed center: along the axis on cartesian, on a diagonal on CoreXY (`X+Y` for motor A, `X-Y` for motor B), where the other motor's belt holds still. There is no `FORCE_MOVE`: it would turn one motor and leave the other holding against the belt.
- **One register set.** Every driver of the axis gets the same candidate in one script, so they all switch at once, and a driver that ran stealthChop runs spreadCycle for the run. At the end each driver gets its own registers and mode back, even when they differed.
- **Belt units.** `SPEED=`, `ACCEL=` and the speeds in the dataset are belt mm/s and mm/s², as on one motor. On cartesian the head runs as fast as the belt. On the CoreXY diagonal the head runs √2 times slower than the belt; the plan shows the `F` and `M204 S` the head gets.
- **Changed for the run, put back after it.** As in `CHOPPER_ENVELOPE`: Klipper's `minimum_cruise_ratio` goes to 0 (it would cut the peak of a short move, and the window would measure a slower belt than the dataset says), an `M220` speed factor goes to 100%, input shaping goes off, and the acceleration to the run's own `M204`. A loaded bed mesh is cleared (`BED_MESH_CLEAR`) and its profile loaded again after the final homing. An adaptive mesh, with no saved profile, stays cleared: the next print makes its own. `[skew_correction]`, `[z_thermal_adjust]` and `[bed_tilt]` stay on; the plan notes them.
- **Acceleration.** `ACCEL=` runs as given. By default the run takes `max_accel/10`, as on one motor, when the fastest move then fits between the edges with the cruise time asked. If it does not, the run takes the lowest multiple of 100 mm/s² that fits, up to what `max_accel` lets the belt have (√2 × `max_accel` on CoreXY); past that the cruise shrinks, as on one motor. This is for printers with a low `max_accel`, where `max_accel/10` would cut the scan short. On Kalico's `limited_*` kinematics the per-axis limits may cut the acceleration; the plan says what the moves get.
- **Room at the edges.** Each move stays clear of both ends of every axis it runs along by 25 mm, or by a tenth of the axis when that is more, with `SET_GCODE_OFFSET` counted in, even one sent mid-run. That is most of the bed: on a 300 mm X of a cartesian printer a move runs up to 240 mm, where a motor alone on its axis gets 120. A speed above what `max_velocity` lets the belt run (√2 × `max_velocity` on CoreXY, `max_velocity` itself on Kalico's `limited_corexy`) is refused before anything moves, naming the limit to raise. `CHOPPER_FIND_SPEED` extends its scan only as far as both that limit and the travel allow.
- **Homing.** The run homes X and Y at its start, again after a failed move, and at its end. Klipper keeps track of the head's position through every `G1`, so the run needs no other homing. A homing can also leave the two motors of a belt apart. If it does mid-run, the run compares candidates measured with the pair in two different states. Every homing runs on the registers and mode the drivers had before the run, never on a candidate's, and on the limits in force before it, not the run's: its acceleration, `minimum_cruise_ratio`, speed factor and input shaper. A sensorless homing was set up on those, and one run with the shaper off stopped early on the second touch. The candidate goes back in after it. Four failed moves in a row stop the run with what failed last, rather than homing before every next one.
- **The motors stay on.** Every X/Y motor holds from the first homing to the end of the run: two motors of one axis switched off and on again may settle apart. So the noise floor is measured with the motors holding, and the dataset records that. The motors go off only when the run stops and hands you the gantry (X/Y off and their homing forgotten, Z keeps holding):
  - a driver got too hot;
  - X or Y lost its homing mid-run (`M84`, a failed `G28`): home them again;
  - a move needs Z homed (a bed mesh loaded or `[z_thermal_adjust]` with Z unhomed): home all axes (`G28`);
  - the registers or the mode of a driver could not be put back: check each driver with `DUMP_TMC` and home by hand, since a `G28` on a candidate's registers can home wrong.
- **Heat.** Every X/Y motor is under current for the whole run, so the ones that wait heat too. The dry run prints the current each driver holds and warns when it holds its full `run_current`, which is Klipper's default: a waiting driver then heats like a moving one ([#133](https://github.com/anton-vinogradov/chopper-autotune/issues/133)). Cool the drivers. Do not lower `hold_current` for this: Klipper advises against it, because a change of current can move a motor. The temperature watch covers every X/Y driver, also while the noise floor is measured.
- **Z height.** The head crosses most of the bed at the Z it finds. With Z homed below 5 mm the run refuses before anything moves: raise it (`G1 Z10`). With Z not homed the plan says so: clear clips, a brush or a purge bucket from the head's way, or home Z and raise it.
- **`[motors_sync]`.** Run `G28` and `SYNC_MOTORS` before the run: the motors stay on, so the sync holds to its end. After a stop that switched them off, run `SYNC_MOTORS` by hand. The stop switches them off with `SET_STEPPER_ENABLE`, and motors_sync does not see that: its `applied` flag stays true, so a macro that syncs only when the flag is false skips the sync. A motor alone on its axis moves by `FORCE_MOVE`, with every X/Y motor off. So where only one axis has two motors, `CHOPPER_TUNE` and `CHOPPER_DEMO REPORT=1` on both motors run the pair first and the motor alone last. Run `G28` and `SYNC_MOTORS` again after such a run. If you run one motor at a time, run the motor alone first, then `G28` and `SYNC_MOTORS`, then the pair. The tool sends no `motors_sync` command itself.
- **Saving.** `CHOPPER_TUNE SAVE=1`, `CHOPPER_ANALYZE SAVE=1` and `CHOPPER_SAVE` write the winner into the TMC section of every motor of the axis (`[tmc5160 stepper_x]` and `[tmc5160 stepper_x1]`): backups first, one restart. Before the restart, the console names each of these sections. `APPLY=1` sets it live on every driver in one script; if Klipper refuses it partway, each driver gets the registers of its config back. The console line after `APPLY=1` names every driver of the axis. Every driver of the axis may already run the winner and get it again at Klipper's next start. Only then does the run name no command to hear or save it, and `CHOPPER_SAVE` skips the axis. "Recommended for printer.cfg" prints a section for each. A dataset that measured the motor alone, from before its second motor, is not saved to the pair: tune again (`CHOPPER_SAVE` skips that axis and saves the rest). Neither is a pair's dataset after a driver of the axis changed model. A dataset of the motor alone does not resume as a pair either, and its "Recommended for printer.cfg" names that motor alone: do not paste it for the pair. `klipper_tmc_autotune` on any driver of the axis stops `CHOPPER_TUNE SAVE=1` and `CHOPPER_ANALYZE SAVE=1`, and `CHOPPER_SAVE` skips that axis, as on one motor. `CHOPPER_RESTORE DEFAULTS=1` resets every driver of the axis, even with `MOTOR=A` or `MOTOR=B`. If the drivers of the axis had different registers before the last save, `BACKUP=1` gives those registers back. Then `CHOPPER_DEMO` refuses the axis (see Show). When `BACKUP=1` puts back whole files (see `CHOPPER_RESTORE`), each file gets what it had before the last save that changed it. So if the sections of an axis are in two files, its drivers may get different registers. The console then names each driver and its registers.
- **Show.** `CHOPPER_DEMO` moves the pair as the runs above do (see The move, Changed for the run, Acceleration, Room at the edges and Homing). At any moment, every driver of the axis plays the same registers: Klipper defaults (or `DEFAULT=`) or the tuned ones. If the config sets different registers for the drivers of the axis, the demo refuses before anything moves. To give every driver of the axis the same registers, copy the `driver_*` lines of one section into the others and restart Klipper. Or run `CHOPPER_SAVE MOTOR=A` for X or `CHOPPER_SAVE MOTOR=B` for Y. It writes the result of the latest tune of that motor (see Saving). `CHOPPER_SAVE` skips a tune older than the last `CHOPPER_RESTORE` that rolled this motor back (see `CHOPPER_SAVE`). The demo checks every driver of the axis for registers set live (see `CHOPPER_DEMO`). Under `klipper_tmc_autotune` the demo reads the registers from the drivers after the first homing. When they differ, it refuses at that point. `MOTOR=AB`, the default, moves the head by one `G1` that runs each belt at its own speed. `ACCEL=` is then the head's acceleration, as in the show on one motor per axis. On a two-motor axis, `REPORT=1` does not print the "less vibration above the noise floor" line. Its noise floor includes the noise of the holding motors (see The motors stay on), so the number on that line would come out too high.
- **Refused before anything moves, the dry run too:** a second motor without a TMC section the tool can set; two driver models on one axis; `klipper_tmc_autotune` on only some motors of an axis; motors of one axis that step differently (`rotation_distance`, `gear_ratio`, `full_steps_per_rotation`, `microsteps`); `CSV=1` (these runs need the stream, the default); `[bed_tilt]` tilting the bed with Z not homed (every move would move Z: home all axes, `G28`). What else differs between the drivers of an axis the plan only names: their `driver_*` lines, currents, `stealthchop_threshold`, CoolStep and high-velocity settings, `interpolate`, a motor that shares its enable pin. The plan warns when the motors of one axis home at different currents (Kalico's `home_current`). A change of current can move a motor, so a `G28` can leave them apart.

### The plan — getting the most out of your printer

The touchscreen panel's numbered buttons *are* this plan; each step is one button (or one console command).

**The core sequence (do these, in order):**

1. **Belts** (`CHOPPER_BELTS`) — mechanics before electronics: measure the belt tension by plucking and match the two belts. A binding or badly mismatched drive would poison every measurement after it.
2. **Tune** (`CHOPPER_TUNE SAVE=1`) — both gantry motors: resonance speed per motor, register descent, the second motor seeded from the first one's winner (A first; a two-motor axis goes first when only one axis has two). Separate per-motor runs aren't needed — the combined run covers it (console `MOTOR=A/B` remains for experiments).
3. **Current** (`CHOPPER_CURRENT SAVE=1`) — spend the torque margin step 2 just bought on a lower, cooler `run_current` — the single biggest win on the reference rig (motors 3.2× cooler). *Why current isn't first:* the skip threshold is a property of the chopper — measured, the stock chopper skips at 1.0–1.2 A where the tuned one holds to 0.42 A — so measuring current before tuning would conclude "no reduction possible". Tune buys the margin, Current spends it, step 4 adapts. Verify the result in prints; see the limits under `CHOPPER_CURRENT` in the [command reference](#command-reference).
4. **Tune again** (`CHOPPER_TUNE SAVE=1`) — the same button/command as step 2: the chopper optimum depends on the run current, so the registers are re-derived at the current step 3 just set.
5. **Extruder** (`CHOPPER_EXTRUDER SAVE=1`) — the third motor: heats the hotend (filament stays in), finds the E resonance, tunes, saves.
6. **Input shaper** — acceleration ringing is Klipper's own domain: run `SHAPER_CALIBRATE` + `SAVE_CONFIG` (or KlipperScreen's built-in *Input Shaper* panel). We deliberately don't wrap it — it already measures *and applies*.

**Optional (worth it, not required):**

- **Envelope** (`CHOPPER_ENVELOPE`) — verify the speed/acceleration headroom with the endstop referee: on a healthy tuned rig the verdict is "the motor is not the limit", and your practical ceilings are hotend flow (speed) and ringing (acceleration).
- **Map** (`CHOPPER_MAP PRINT_SPEED=<yours>`) — check your cruise speed isn't parked on a motor resonance (the cause of VFAs) and see the quieter neighbours.
- **Show** (`CHOPPER_DEMO`) — hear the before/after any time.

**At any point:**

- **Stop** (`CHOPPER_STOP`) — stop the running job that moves the printer. See `CHOPPER_STOP` in the [command reference](#command-reference) for what the job undoes and switches off before it exits.
- **Undo** — the panel's **Restore** button (or `CHOPPER_RESTORE DEFAULTS=1` / `BACKUP=1`): stock chopper registers, or the old values of the registers and currents that the last save changed.

### The simple way — one command

```
G28                     ; home all axes first (each SAVE=1 restarts Klipper: home again after it)
CHOPPER_TUNE SAVE=1     ; both motors: resonance speed + register descent, ~20 min
G28
CHOPPER_CURRENT SAVE=1  ; estimate run_current: free-air skip threshold x 2
G28
CHOPPER_TUNE SAVE=1     ; re-tune the chopper at the new current (its optimum depends on it)
```

If your config has a `[stepper_x1]` or `[stepper_y1]` section (a second motor on an axis: AWD, dual Y), skip `CHOPPER_CURRENT` and the second tune. `CHOPPER_CURRENT` does not work on such an axis yet ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)).

The first tune finds the resonance speed of each motor, runs the register descent at it, seeds the second motor with the first one's winner and persists the winners (with a backup). It also buys **torque margin** — which `CHOPPER_CURRENT` then converts into a lower, cooler `run_current` (measured free-air skip threshold × current factor). The final tune adapts the registers to the new current. Progress shows on the printer display; `CHOPPER_STATUS` prints it in the console. Just `CHOPPER_TUNE SAVE=1` alone is still a fine day one.

### From the touchscreen — KlipperScreen

If you run [KlipperScreen](https://github.com/KlipperScreen/KlipperScreen), `install.sh` adds a **Chopper** button to its **More** menu (it merges with your existing menu, nothing is rewritten). One tap opens a panel whose **numbered buttons are the plan, in order**:

- **1 Belts** → **2,4 Tune** → **3 Current** → **5 Extruder** — the required sequence from [the plan](#the-plan--getting-the-most-out-of-your-printer) above: the Tune button is deliberately numbered twice, steps 2 AND 4, because after Current you run it again (finish with Klipper's own Input Shaper panel afterwards). The Tune, Current and Extruder steps **save their result themselves** (backup first, one restart);
- **Envelope** — the optional speed/acceleration headroom check;
- **Restore** — the undo: choose **Klipper defaults** (stock chopper registers, tuning off; `run_current` stays) or **Backup** (the old values of the registers and currents that the last save changed; see `CHOPPER_RESTORE` in the [command reference](#command-reference)). Either way, an undo of motor A or B clears the measurements of motors A and B from Results. The 1 Belts, 3 Current, Envelope and Map buttons lose their ✓ marks. The 3 Current, Envelope and Map steps took their measurements on the registers that the undo takes away. An undo of the extruder alone keeps the measurements. So does a repeated Backup that finds nothing to put back;
- **Show** — set the defaults and the tuned registers in turn on **both** motors and do coordinated moves so you can *hear* the whole printer change; it reports the drop in vibration of both motors together, not of each motor;
- **Motor A** / **Motor B** — jog just that motor for a moment so you can see which physical motor and belt it is, then release the motors so you can reach in;
- **Results** — an on-demand summary of everything measured so far: default → tuned registers per motor (A/B/E) with the vibration drop, run currents with the measured skip thresholds behind them, the last belt-tension plucks, the achieved envelope ceilings (speed/acceleration; `350+` = held the whole tested range), and the resonance-map peaks/dips;
- **Map** — the resonance map for motor A (~2 min): which speeds ring (VFAs) vs stay quiet;
- **Stop** — the same as `CHOPPER_STOP` in the [command reference](#command-reference): stop the running job that moves the printer.

Every action confirms before it moves (or heats) the printer. While a job runs the panel shows live progress and finishes with a popup verdict; when idle it shows, per motor, the **default → tuned** registers and how much **less it vibrates**. That figure comes from the latest run that measured that motor on its own. For motor A or B, that run is `CHOPPER_TUNE`, `CHOPPER_COLLECT`, `CHOPPER_DEMO MOTOR=A` (or `B`) or `CHOPPER_DEMO REPORT=1`. For the extruder, it is `CHOPPER_EXTRUDER DEMO=1`. **Show** does not change the figure. The buttons run the same `CHOPPER_*` macros as the console, with fixed parameters. `CHOPPER_COLLECT`, `CHOPPER_ANALYZE`, `CHOPPER_FIND_SPEED`, `CHOPPER_STATUS` and `CHOPPER_SAVE` have no button: run them in the console.

On a printer that homes X or Y sensorless (`virtual_endstop` in `endstop_pin`), the **3 Current** and **Envelope** buttons show ✗. Both commands detect lost motor steps by moving the head slowly into the endstop, so they need a physical switch. With a second motor on X or Y, **3 Current** shows ✗. **Map** maps motor A (`stepper_x`), so it shows ✗ only with a second motor on X. Neither command works yet on an axis with two motors ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)). Tapping such a button shows why and sends nothing to the printer. On such a printer the plan is 1 Belts, one Tune, then 5 Extruder: without Current there is no second Tune.

![The Chopper panel on KlipperScreen](docs/klipperscreen-panel.png)

### The manual way — step by step

```
CHOPPER_FIND_SPEED MOTOR=A               ; 1. find motor A's resonance speed, for example 58 mm/s
CHOPPER_TUNE MOTOR=A SPEED=58 DRY_RUN=1  ; check the plan and ETA without moving anything
CHOPPER_TUNE MOTOR=A SPEED=58            ; 2. search motor A's registers at that speed (minutes)
CHOPPER_STATUS                           ; progress and ETA of the running search
CHOPPER_ANALYZE                          ; 3. rank the latest run, write the report
CHOPPER_ANALYZE MOTOR=A APPLY=1          ; set motor A's latest winner live via SET_TMC_FIELD, to hear it
CHOPPER_SAVE MOTOR=A                     ; write motor A's result into the config, restart Klipper
CHOPPER_DEMO                             ; play defaults vs the tuned registers so you can hear it
CHOPPER_CURRENT SAVE=1                   ; 4. measured run-current: skip threshold x 2.0 margin
```

For motor B, repeat steps 1 and 2 and the `APPLY=1` and `CHOPPER_SAVE` lines with `MOTOR=B`. `CHOPPER_FIND_SPEED`, `CHOPPER_TUNE` and `CHOPPER_CURRENT` end by naming the command to run next, when there is one.

The same over SSH: `chopper-autotune tune|collect|analyze|…`. Every macro parameter maps 1:1 to a CLI flag (`MEASURE_TIME=1.5` → `--measure-time 1.5`); boolean flags take `1`/`0`. Run in a terminal, `collect`, `find-speed`, `map`, `belts --sweep`, `current`, `envelope` and `extruder` ask `Proceed? [y/N]` before they move or heat the printer. `--yes` skips the question. Without a terminal the command goes ahead without asking. A macro has no terminal. A command that `ssh` runs without `-t` has no terminal either, for example `ssh pi@printer chopper-autotune collect …`. Progress is reported two ways: `M117` sets `display_status.message` (the Mainsail/Fluidd header, LCDs, and the KlipperScreen status line) to a short form that fits a 16-character LCD row, the main part first and in ASCII (`A 42% ETA 1:05`, `A 0/2/4/7 -42%`; a 12864 shows 16 characters, a 2004 shows 20), and a prefixed `RESPOND` echoes each update in full to the console (Mainsail/Fluidd/KlipperScreen console) — with a `Chopper:` prefix rather than `echo:`, so KlipperScreen does not raise a dismissable notification for every line and swallow taps on the panel. Each channel is used only where Klipper has its command (`[respond]` for the console, `[display_status]` for the display): an unknown command is no error in Klipper, only an `Unknown command` line. The verdict of a run stays in the display message and reaches the console once, as `echo:`: one KlipperScreen notification, at the end of the run. The stages inside `CHOPPER_TUNE` report to the console without one, since the motors still have work.

Datasets and HTML reports land in `~/printer_data/config/chopper-autotune/datasets/` — visible in the web file manager. `collect`/`tune` must run on the printer host (they talk to the klippy unix socket); `analyze` runs anywhere. `uninstall.sh` removes the integration and keeps the datasets.

### If Mainsail is slow to start

Moonraker scans the files under `config`. Thousands of captures in older runs can slow down this scan ([#180](https://github.com/anton-vinogradov/chopper-autotune/issues/180)). New captures share one `raw.sqlite3` file per dataset. The update leaves existing `raw/*.csv.gz` files in place. `CHOPPER_ANALYZE RECOMPUTE=1` reads both formats, even if you resume an older run.

For each completed run that has a `datasets/<run>/raw/` folder, move just that folder outside `config`, for example to `~/chopper-archive/<run>/raw/`. Leave the scores, reports and `chopper-autotune/backups/` in place. Reload Mainsail to check startup. Normal analysis uses the saved scores. To recompute them, return the folder to its original location first.

### Which runs keep raw samples?

By default, `CHOPPER_TUNE` and `CHOPPER_COLLECT` keep raw accelerometer samples for the register search so `CHOPPER_ANALYZE RECOMPUTE=1` can recalculate scores. Speed scans in `CHOPPER_TUNE`, `CHOPPER_FIND_SPEED` and `CHOPPER_MAP` use the saved scores for their plots and skip raw storage.

Use `NO_RAW=0` (`RAW=1` or `--raw` over SSH) to keep samples throughout the run. Use `NO_RAW=1` (`RAW=0` or `--no-raw`) to save space. When you resume a dataset, the setting applies only to new measurements. To recompute scores, you need samples for every successful move in the register search.

### Command reference

**CHOPPER_TUNE** — the whole pipeline; no parameters needed.

Each motor's run ends with its winner, Klipper defaults and the motor's current registers measured in turns, 4 rounds of fresh moves. The rounds compare vibration with the audible and click penalties added. The ranking also adds a small penalty for a chopper frequency just above the audible limit and for high hysteresis. The rounds leave this penalty out ([why](docs/SCIENCE.md#practical-rules-distilled-so-far)). Your registers stay unless the winner or Klipper defaults is quieter than them in each of the 4 rounds. So when all of them vibrate alike, your registers stay if they get neither the audible nor the click penalty. The run claims a gain over Klipper defaults only when its recommendation vibrates less than them in each round, with the penalties left out. The gain, printed with two decimals, must also be 1.01x or more, for example `1.04x less vibration`. Otherwise the run claims no gain and says why. When a move of these rounds fails, the run says so and recommends the winner unchecked against your registers. It does the same when your registers are outside the ranges below, `SKIP_AUDIBLE` skips them or the driver cannot take them.

The run tries and recommends only registers inside the ranges of the table below. By default the ranges leave out `TBL` 0 and effective hysteresis 16 ([why](#datasheet-driven-scoring-not-just-measurement)). To let the run try `TBL` 0 or effective hysteresis 16, widen the `TBL` range or raise `MAX_HYSTERESIS`, for example `CHOPPER_TUNE MOTOR=A TBL=0:3 MAX_HYSTERESIS=16`. When your registers are outside the ranges, the register search starts from the nearest combination inside them. When Klipper defaults are outside the ranges or `SKIP_AUDIBLE` skips them, the run leaves them out of the rounds. So the run prints no line about a gain over Klipper defaults.

When a run without `SAVE=1` has registers to write, its final message and `tune.log` name the command that saves them, for example `CHOPPER_SAVE MOTOR=AB`. When the speed scan finds no clear resonance peak on a motor, the run leaves that motor untuned and goes on to the next one. After the final message, the console names the command that tunes the untuned motor at the speed where it vibrates most, for example `CHOPPER_TUNE MOTOR=A SPEED=64`. When the run then fails on another motor, the console still names this command, before the error. The final message, the save command it names and `SAVE=1` cover only the motors the run tuned. When no motor has a clear peak, the run ends with an error, and the console names such a command for each motor.

| parameter | default | meaning |
|---|---|---|
| `MOTOR` | `AB` | `A`, `B`, or `AB` = both (A = `stepper_x`, B = `stepper_y`), the second seeded with the first one's winner; `x`/`y`/`xy` also accepted |
| `SPEED` | auto | skip the resonance scan and tune at this speed, mm/s. Needs `MOTOR=A` or `MOTOR=B`, since each motor has its own resonance speed |
| `SAVE` | `0` | save this run's results as `CHOPPER_SAVE MOTOR=…` does (backup first) and restart Klipper |
| `ITERATIONS` | `1` | repeats per candidate — raise on noisy mechanics |
| `TBL` / `TOFF` / `HSTRT` / `HEND` | `1:3` / `1:8` / `0:7` / `0:15` | register ranges (`lo:hi` or a single value) |
| `TPFD` | `0:15` | TPFD range, TMC2240/5160 only |
| `MAX_HYSTERESIS` | `15` | the highest effective hysteresis the run tries; `16` is the datasheet maximum |
| `AUDIBLE_KHZ` | `30` | estimated chopper frequency, kHz, below which a combo counts as audible; raise it if the winner still whines ([why](#datasheet-driven-scoring-not-just-measurement)) |
| `AUDIBLE_WEIGHT` | `0.25` | score penalty for an audible combo |
| `SKIP_AUDIBLE` | `0` | never try or recommend an audible combo, instead of just penalizing it |
| `ACCEL` | `max_accel/10` | acceleration of the speed scan and the register search moves; on an axis with two motors the default can be higher ([why](#two-motors-on-one-axis-awd)) |
| `NO_RAW` | register search only | set `0` to keep raw samples for both stages or `1` to disable raw storage throughout the run |
| `DRY_RUN` | `0` | print the plan, its ranges and the ETA, do not move anything |

**CHOPPER_FIND_SPEED** — resonance speed scan on stock registers (the tuned ones are set aside for the sweep and restored afterwards).

The console and `find-speed.log` end with the command that tunes the motor at the speed found, for example `CHOPPER_TUNE MOTOR=A SPEED=58`. Without a clear resonance peak, that speed is the one where the motor vibrates most.

| parameter | default | meaning |
|---|---|---|
| `MOTOR` | `A` | motor to scan, one per run: `a`/`b` (a = `stepper_x`, b = `stepper_y`); `x`/`y` also accepted |
| `MIN_SPEED` / `MAX_SPEED` | `20` / `120` | scan range, mm/s |
| `STEP` | `2` | speed increment, mm/s |
| `ITERATIONS` | `1` | repeats per speed |
| `MEASURE_TIME` | `1.0` | target cruise seconds per move (shrinks at high speeds to fit the axis) |
| `ACCEL` | `max_accel/10` | move acceleration; on an axis with two motors the default can be higher ([why](#two-motors-on-one-axis-awd)) |
| `DATASET` | new | pass an existing directory to resume it |
| `NO_RAW` | `1` | set `0` to keep raw accelerometer samples alongside the scores and plot |
| `DRY_RUN` | `0` | plan and ETA only |

**CHOPPER_COLLECT** — register search at a given speed.

The console and `collect.log` end with two commands. `CHOPPER_ANALYZE MOTOR=A APPLY=1` sets the registers this run found, so you can hear them. `CHOPPER_SAVE MOTOR=A` saves them. After a run on motor B, both commands have `MOTOR=B`. `CHOPPER_ANALYZE` needs it: without `MOTOR`, it takes the newest run of any motor. The commands are missing when the run's winner matches the registers that Klipper runs now and reads again at its next start. Then there is nothing to hear or save, and `CHOPPER_SAVE` skips this motor. When klipper_tmc_autotune manages the motor, the commands are missing too, and `collect.log` ends with the steps to switch autotune off for this motor.

| parameter | default | meaning |
|---|---|---|
| `SPEED` | required | resonance speed, mm/s (or a `lo:hi` range) |
| `MOTOR` | `A` | motor to tune, one per run: `a`/`b` (a = `stepper_x`, b = `stepper_y`); `x`/`y` also accepted |
| `SEARCH` | `grid` | `grid` = full sweep (hours), `descent` = multi-start coordinate descent (minutes) |
| `TBL` / `TOFF` / `HSTRT` / `HEND` | `1:3` / `1:8` / `0:7` / `0:15` | register ranges (`lo:hi` or a single value), as in `CHOPPER_TUNE` |
| `TPFD` | off | TPFD range, TMC2240/5160 only |
| `MAX_HYSTERESIS` | `15` | the highest effective hysteresis the run tries, as in `CHOPPER_TUNE` |
| `SEED_FROM` | — | start the descent from another dataset's winner (fast second motor); when that winner is outside the ranges, the descent starts from the nearest combination inside them |
| `AUDIBLE_KHZ` / `AUDIBLE_WEIGHT` / `SKIP_AUDIBLE` | `30` / `0.25` / `0` | the audible limit, its penalty, and skipping instead, as in `CHOPPER_TUNE` |
| `ITERATIONS` | `1` | repeats per combination |
| `VALIDATE` | `3` | re-measure the top N candidates with extra runs, round after round until the top N holds, recommend from them, then measure the winner, Klipper defaults and your registers in turns, as in `CHOPPER_TUNE` (`0` = off: the rank 1, with no claim of a gain) |
| `MEASURE_TIME` | `1.25` | cruise seconds per move |
| `ACCEL` | `max_accel/10` | move acceleration; on an axis with two motors the default can be higher ([why](#two-motors-on-one-axis-awd)) |
| `TRIM` | `0.1` | guard fraction of the cruise window (with `CSV=1`: `0.25` of the whole capture) |
| `DATASET` | new | pass an existing directory to resume it |
| `NO_RAW` | `0` | do not keep raw samples (saves space, disables `RECOMPUTE`) |
| `CSV` | `0` | classic `ACCELEROMETER_MEASURE` CSV capture instead of streaming |
| `DRY_RUN` | `0` | plan, its ranges and ETA only |

**CHOPPER_ANALYZE** — offline ranking of a dataset. It ranks only the combinations inside the ranges of the dataset's run.

| parameter | default | meaning |
|---|---|---|
| `DATASET` | latest | dataset directory to analyze |
| `MOTOR` | any | `a`/`b`: the newest run of this motor, the same run `CHOPPER_SAVE` takes. With a `DATASET` of another motor the command refuses |
| `TOP` | `15` | rows in the console table |
| `AUDIBLE_KHZ` / `AUDIBLE_WEIGHT` / `SKIP_AUDIBLE` | as collected | the audible limit, its penalty, and skipping instead, as in `CHOPPER_TUNE`; by default the dataset is ranked the way its run ranked it, and `SKIP_AUDIBLE=0` lifts the run's skip |
| `RECOMPUTE` | `0` | recompute metrics from raw samples instead of stored scores |
| `HTML` / `NO_HTML` | `<dataset>/report.html` | report path / skip the report |
| `APPLY` | `0` | apply the winner live via `SET_TMC_FIELD`, until Klipper restarts. The console names the command that saves the winner. It names none when Klipper loaded the winner from the config at its last start and reads it again at its next start. On a motor with klipper_tmc_autotune, the console names no such command (see [With klipper_tmc_autotune](#with-klipper_tmc_autotune)). On a motor without klipper_tmc_autotune, a later `CHOPPER_TUNE`, `CHOPPER_COLLECT` or `CHOPPER_FIND_SPEED` puts the config registers back when it ends, so the applied winner is lost. `CHOPPER_DEMO` refuses while the driver runs the applied winner (see `CHOPPER_DEMO`). On a motor without an enable pin of its own, toff returns to the config value at the next motors off and on |
| `SAVE` | `0` | write the winner of the analyzed run into the config (backup first) and restart Klipper. Before the restart the console names the registers and the run, as with `CHOPPER_SAVE` |

**CHOPPER_DEMO** — plays the driver defaults against the saved/tuned registers, alternating so you can *hear* the difference. The display and console show which registers play: DEFAULTS or TUNED. Each round plays DEFAULTS and TUNED one after the other, and every other round TUNED goes first. The vibration can rise or fall during the show, for example from heat. With an even number of rounds, a steady rise or fall shifts the vibration of DEFAULTS and TUNED by the same amount. With an odd number, a rise makes TUNED look worse than it is, and a fall makes it look better. So keep `ROUNDS` even; with `REPORT=1`, keep `ITERATIONS` even. After each round, the console shows the mean vibration on DEFAULTS and on TUNED. It also shows the gain: `motor A, defaults 1040 -> tuned 1000: 1.04x less vibration`. Where TUNED vibrates more, the line ends with `1.02x more vibration`. The show of both motors gives one result for both motors together, not the gain of each motor. After that result, the console names `CHOPPER_DEMO MOTOR=A` and `CHOPPER_DEMO MOTOR=B`, with the other parameters of the show. Each plays only its motor and measures the gain of that motor. `MOTOR` (a/b, or **ab** = the default: **both motors together** in coordinated moves, like printing — a whole-printer before/after), `SPEED` (speed in mm/s; without it each motor takes the speed of its last tune), `ROUNDS` (default `4`), `REPEATS`. `SPEED` needs `MOTOR=A` or `MOTOR=B`: each motor has its own resonance speed, so with both motors the command refuses before anything moves. The refusal names the command that plays one motor at that speed. It names no command when klipper_tmc_autotune manages neither motor and the config gives both motors the same registers as DEFAULTS. Then it names these registers instead (see below). Without `SPEED`, a motor with no tune gets a resonance scan first. Only the show of both motors together refuses to start in that case. For a motor with tuned registers, it names the command that plays only that motor; otherwise, the command that tunes the motor. When a scan finds no clear resonance, that motor does not play. The demo names the command that plays it at the speed where it vibrates most. `REPORT=1` prints the measured numbers (how much less vibration, per motor, with bars) one motor at a time instead of the audible show; `DEFAULT=tbl,toff,hstrt,hend` replaces the driver's stock registers in DEFAULTS (the show and the report; a TMC2240/5160 keeps its stock TPFD, and values the driver cannot take are refused before anything moves); `ITERATIONS` sets the rounds of the report (default `4`). When the motors play one at a time (one motor, or `REPORT=1`), `MEASURE_TIME` sets the target cruise seconds per move (default `1.0`, shorter where the axis is too short). `ACCEL` sets the move acceleration (default `max_accel/10`). On an axis with two motors the default can be higher ([why](#two-motors-on-one-axis-awd)). On such an axis, a longer `MEASURE_TIME` can raise the default `ACCEL` in the show of both motors. `DRY_RUN=1` prints what would play and moves nothing. For an axis with two motors, see [Two motors on one axis](#two-motors-on-one-axis-awd).

The demo refuses to start when a driver runs registers set live by `CHOPPER_ANALYZE APPLY=1` or `SET_TMC_FIELD` instead of the registers from the config. The console names these registers. The demo reads each driver with `DUMP_TMC` before anything moves, even before a resonance scan. The demo plays the registers that Klipper loaded from its config when it last started. At the end, the demo puts them back on the drivers. Putting them back would undo the registers set live. To keep them, run that `CHOPPER_ANALYZE` again with `MOTOR=` of that motor added and `SAVE=1` in place of `APPLY=1`. Or write them into the config and restart Klipper. To drop them, restart Klipper. `DRY_RUN=1` sends no G-code, so it does not check for registers set live.

When the config gives a motor the same registers as DEFAULTS, the demo of that motor refuses. The refusal names these registers and says that they come from the config Klipper loaded. If you edited the config after Klipper started, restart Klipper: it reads the edit only when it restarts. The show of both motors refuses only when the config gives both motors the same registers as DEFAULTS. When it gives them to only one motor, that motor plays the same registers in DEFAULTS and TUNED. The console says so before the show and in its result. It names no command that plays only that motor. A motor that klipper_tmc_autotune manages plays the registers the demo reads from its driver after the first homing.

**CHOPPER_SAVE** — write the latest result of each motor into the config (backup first) and restart Klipper once. `MOTOR=A` saves motor A only; `B`, `E` (the extruder) and combinations like `AB` work the same way. Without `MOTOR` the command saves A, B and E. For an axis with two motors, see [Two motors on one axis](#two-motors-on-one-axis-awd). Before the restart the console shows one line per motor: the registers and the run they come from, or why the motor is not saved. `DRY_RUN=1` shows the same lines, writes nothing and does not restart Klipper. A motor is not saved when:

- Klipper runs the registers of the motor's last run and reads them again from the config files at its next start. Then there is nothing to write. This covers a run that kept your registers, and a run whose winner is already in the config. If the config files give other registers now, for example after an edit without a restart, the save writes the registers and restarts Klipper;
- its last run recorded no winner: it was stopped before the end, or it was a full sweep (`SEARCH=grid`) with `VALIDATE=0`. Repeat measurements have not confirmed its first place. The line names the run and the command that saves its first-place combo anyway: `CHOPPER_ANALYZE DATASET=… SAVE=1`;
- its last run is older than the last `CHOPPER_RESTORE` that rolled this motor back: otherwise the next save would undo the rollback. For motors A and B the line names the run and the command that saves it anyway: `CHOPPER_ANALYZE DATASET=… SAVE=1`;
- klipper_tmc_autotune manages it, or its result was measured under autotune (see [With klipper_tmc_autotune](#with-klipper_tmc_autotune));
- its last run measured other drivers than the axis has now (see [Two motors on one axis](#two-motors-on-one-axis-awd)).

A run stopped before its first measurement does not count: the command takes the motor's previous run instead. When nothing is left to save, the command says so and Klipper keeps running. The panel's numbered buttons pass `SAVE=1` themselves, so `CHOPPER_SAVE` is a console command. Parameters: `MOTOR`, `DRY_RUN`, and `AUDIBLE_KHZ`, `AUDIBLE_WEIGHT`, `SKIP_AUDIBLE` (by default, the values each motor's run used).

A run of an older version of the tool, or one with `TBL=0:3` or `MAX_HYSTERESIS=16`, can record a winner with `TBL` 0 or effective hysteresis 16. By default the search leaves out these edges ([why](#datasheet-driven-scoring-not-just-measurement)). When `CHOPPER_SAVE` saves such registers, the motor's line in the console warns about it. The line also names the command that searches again without these edges, for example `CHOPPER_TUNE MOTOR=A`, or `CHOPPER_EXTRUDER` for the extruder. The save still goes ahead. `CHOPPER_TUNE SAVE=1` and `CHOPPER_ANALYZE SAVE=1` warn the same way.

**CHOPPER_RESTORE** — the undo. `DEFAULTS=1` writes each driver's own stock chopper registers (`2/3/5/0` on TMC2208/2209, `2/3/5/2` + TPFD 4 on TMC2240/5160, `1/4/0/7` on TMC2130, `2/4/3/3` on TMC2660) into every tuned TMC section — tuning off, `run_current` untouched. `MOTOR=B` resets only motor B. On an axis with two motors, it resets every driver of that axis. `MOTOR` takes `A`, `B`, `E` and combinations like `AB`, as in `CHOPPER_SAVE`; without it every motor is reset. `BACKUP=1` undoes the last save: the `driver_*` and `run_current` lines it wrote get back the values they had before it. A line the save added goes away, and Klipper uses its default again. The rest of the config stays as it is, including what `SAVE_CONFIG` wrote after the save, such as the input shaper, bed mesh and Z offset. If you or another tool changed a line the save wrote, the rollback still puts back the value from before the save. The console says so for each such line. Before Klipper restarts, the console lists the sections and lines that go back. When every line of the last save already has the value it had before the save, `BACKUP=1` says so in the console and Klipper keeps running. When `DEFAULTS=1` or `BACKUP=1` rolls back motor A or B, the command clears the panel's measurements of motors A and B: see **Restore** in [From the touchscreen](#from-the-touchscreen--klipperscreen). `DEFAULTS=1` is a save too: `BACKUP=1` after it puts back the registers it replaced. Each save writes the lines it changes to `chopper-autotune/last-save.json` in the config folder. Before it writes, each save also copies every file it changes into `chopper-autotune/backups`: `printer.cfg` to `chopper-autotune/backups/printer.cfg.bak`, `config/steppers.cfg` to `chopper-autotune/backups/config/steppers.cfg.bak`. The names of the copies do not end in `.cfg`, so Klipper does not read them through any `[include]` whose pattern ends in `.cfg`, not even `[include **/*.cfg]`. Some older versions of the tool write no `last-save.json`. When a save by such a version is the last one, `BACKUP=1` puts back whole files from the copies. This also undoes anything written to these files after the tool copied them, including what `SAVE_CONFIG` wrote. The console says so as the files go back. `BACKUP=1` takes no `MOTOR`: it always puts back the whole last save. Each mode restarts Klipper once when it changes the config; both refuse while printing.

Older versions of the tool copy each file they change next to it: `config/steppers.cfg` to `config/steppers.chopper-backup.cfg`. Through `[include config/*.cfg]`, Klipper reads such a copy too, after the file, and uses the old values from it. Each save moves such copies into `chopper-autotune/backups` before it writes. `CHOPPER_SAVE` and `CHOPPER_RESTORE` move them even when they have nothing to write. `CHOPPER_SAVE DRY_RUN=1` only names them. If Klipper reads one of them through an `[include]`, the console names the sections where Klipper uses old values from it. After the copies move, Klipper stops using their old values at its next restart.

**CHOPPER_CURRENT** — estimate `run_current` per motor from a free-air single-motor stress pattern (the printer's own accel: `max_accel`, on Kalico's `limited_*` kinematics what the per-axis limits give the stroke; belt speeds through 200 mm/s) with an **endstop referee** — skipped steps land as a position offset that an endstop creep measures deterministically, because a stall can be nearly silent (measured; see [docs/SCIENCE.md](docs/SCIENCE.md)). The strokes run as in `CHOPPER_ENVELOPE`; when they cannot reach 200 mm/s at that accel or under the velocity limits in force, the run refuses before anything moves and names the `ACCEL=` or the velocity limit it needs. Bisects to the skip threshold and recommends `threshold × MARGIN` (default `2.0`); `SAVE=1` writes `run_current` (backup first) and restarts. Re-run `CHOPPER_TUNE` afterwards — the chopper optimum depends on the current. When the recommendation differs from the configured current, the run names the next command. Without `SAVE=1`, the final message names the command that repeats this measurement and saves, for example `CHOPPER_CURRENT SAVE=1`. With `SAVE=1`, before Klipper restarts, the console names the command that tunes again at the new current, for example `CHOPPER_TUNE SAVE=1`. A motor that klipper_tmc_autotune manages gets no second tune: autotune writes its own chopper registers at every Klipper start. On coupled-XY both motors are written the **max** of the two recommendations, though never above each motor's own configured `run_current` (the config is each motor's rating boundary — A/B are not guaranteed identical parts): they share one kinematics and the threshold gap is mechanical drag that drifts (measured: a per-motor 0.60 A hit a speed ceiling its 0.95 A twin did not). `PER_MOTOR=1` keeps the measured split. An axis with two motors is refused for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)). Parameters: `MOTOR`, `MARGIN`, `MIN_CURRENT`, `RESOLUTION`, `ACCEL`, `SAVE`, `DRY_RUN`.

**Limits of the current test.** It moves without printing at belt speeds of 100, 150 and 200 mm/s. On CoreXY, 200 mm/s of belt speed in these diagonals is about 141 mm/s of toolhead speed. Nozzle contact with curled plastic or infill, and higher belt speeds, are outside the test. `MARGIN` multiplies the measured current threshold; it does not measure torque reserve against those loads. `MIN_CURRENT` sets the search floor before the margin is applied, not a separate floor on the recommendation. The recommendation never exceeds the configured current, even with a larger margin. Record your working `run_current` values before lowering them. After saving and re-tuning, verify with representative prints. If steps are lost, put those values back in the TMC sections, restart Klipper and re-tune. `CHOPPER_RESTORE BACKUP=1` undoes only the last save; a later chopper tune may have replaced the current backup.

**CHOPPER_ENVELOPE** — the motor's **torque ceiling** at the configured current: how fast and how hard each motor can be pushed before it skips a step. Climbs a speed ladder (default `150→350` mm/s at full accel) and an acceleration ladder (`1–4×` `max_accel` at a moderate speed), same single-motor stress and **endstop referee** as `CHOPPER_CURRENT`; the safe ceiling is the last rung before the first skip, reported with a `1.3×` margin. Each stroke runs ±25 mm around the center on each axis it moves (a diagonal on CoreXY; less on a small printer), from standstill to standstill. For the strokes the tools set Klipper's `minimum_cruise_ratio` to 0, so a stroke brakes as hard as it accelerates, undo an `M220` speed factor left from a print, and switch input shaping off (it smooths what the motors get below the planned move; unshaped is the harder load); afterwards all three go back to what they were, and so does the acceleration in force (an `M204` left from a print). The rungs are belt speeds. A rung a stroke still cannot reach at that acceleration, or past what the velocity limits in force let the belt run (√2 times `max_velocity` on CoreXY, where the head runs a diagonal; once on Kalico's `limited_corexy`), is dropped with a note naming what would reach it: a rung never reached would pass as held, and a speed ceiling the test stopped short of is reported as untested, not as a limit. This is the *motor* limit only — which speeds are quiet vs ringy is `CHOPPER_MAP`, and the real top-speed limit is usually hotend flow, not the motor. **Why the ladder tops out at 350:** at 256 microsteps that is already ~450k steps/s on one motor — near the step-generation budget of common 32-bit boards; past it the failure mode is a Klipper "step rate" shutdown mid-test (which aborts and proves nothing about the motor), and printing never cruises there anyway. Raise `MAX_SPEED=` if your microstepping/MCU allows. Read-only (nothing to save). Parameters: `MOTOR`, `MIN_SPEED`, `MAX_SPEED`, `STEP`, `ACCEL_PROBE_SPEED`, `ACCEL`, `DRY_RUN`.

**CHOPPER_MAP** — the **resonance map**: vibration vs speed on the registers you actually print with, over a wide range (default `20→250` mm/s). Where `CHOPPER_FIND_SPEED` scans on *stock* registers to expose the peak it needs for tuning, this scans on the *current* (tuned) ones — the vibration you actually feel — and reports the **resonance peaks** (cruising there causes **VFAs**, the fine vertical banding) and the **quiet dips** between them, as a bar table plus an HTML plot. Pass `PRINT_SPEED=` and it tells you whether your speed sits on a resonance and names the quieter speeds nearby. Honest scope: a constant-velocity sweep measures the motor/chopper vibration signature, **not** your top print speed — the motor holds torque far past any commanded speed (`CHOPPER_ENVELOPE`), the real ceiling is hotend flow, and corner ringing is the input shaper's job (`SHAPER_CALIBRATE`). The peaks/dips (and the `PRINT_SPEED` advice) persist and show in the panel's **Results**. Read-only. An axis with two motors is refused for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)). Parameters: `MOTOR` (`A` or `B`, one per run), `MIN_SPEED`, `MAX_SPEED`, `STEP`, `PRINT_SPEED`, `ITERATIONS`, `MEASURE_TIME` (target cruise seconds per move, default `1.0`), `ACCEL`, `DATASET` (pass an existing directory to resume it), `DRY_RUN`.

The map saves scores and a plot by default. Use `CHOPPER_MAP NO_RAW=0` to keep the raw accelerometer samples too.

**CHOPPER_BELTS** — **belt tension by guided pluck**: you pluck belt spans like guitar strings on the display's cue, and the toolhead accelerometer listens. The pluck excites the **transverse string mode** — the one that *is* tension (f ∝ √T). The ringing span shakes its anchor across the belt at f and along it at 2f (the string's tension pulses twice per cycle). Two short jogs before the plucks show the tool how the accelerometer is mounted relative to the X and Y axes. Here a line is one sharp peak in the vibration spectrum. The tool compares one line per belt, the same mode on both. If either line's vibration runs clearly along X or Y, the tool treats both as 2f and halves their frequencies. With `SPAN=` given, it does not halve them if the halved frequency would mean a tension below 2.5 N. Pluck the **longest free span** of each belt mid-span, hard. The head parks at the rear, so that is a side span on a small printer and the front span on a big one. Near-head spans are too short and stiff to ring usefully (field-tested). A belt is accepted once **two plucks agree**: the same line shows in both, within 3 % — repeatability is the control. Verdict: tension ratio (f²) between the same mode of the two belts; with `SPAN=` (plucked span length, cm) also **absolute newtons**, T = μ·(2·L·f)²; `MU=` overrides the belt's linear density (default 7.7 g/m, GT2 6 mm). `SHOW=A`/`SHOW=B` just jogs that belt — on CoreXY that diagonal moves only that belt's loop — so you can see which one is which (also the **Motor A**/**Motor B** touchscreen buttons). Both end with the gantry handed to your hands: the gantry and head motors off and the X/Y homing forgotten, since you move the head next. Z keeps holding and its homing. Parameters: `SPAN`, `MU`, `PLUCKS`, `TOLERANCE`, `SHOW`, `SWEEP`, `DRY_RUN`.

**CHOPPER_BELTS SWEEP=1** — the **diagonal response comparison**, kept as a *structural-change diagnostic*, not a tension gauge: it excites each belt's diagonal with Klipper's swept-sine `TEST_RESONANCES` and reports the response frequencies, the gap, and the per-belt change since the previous run. **Measured caveat:** a persistent gap can be structural asymmetry — on the reference rig a heavy overtension moved the response by 0 Hz — so it never orders "tighten belt X", and if nothing moved since the last run it says so. Use it to notice mechanics drifting over time; use the pluck (default) for tension. Needs `[resonance_tester]`; CoreXY/H-bot only. Parameters: `MIN_FREQ`, `MAX_FREQ`, `HZ_PER_SEC`, `TOLERANCE`.

**CHOPPER_EXTRUDER** — tune the **extruder's** chopper. On a direct-drive head the E motor sits right next to the accelerometer, and its chopper matters exactly where the A/B motors' does: at the mid-band resonance (measured: filament 5 mm/s rang 3× above the neighbours and separated register configs by 27 %; off-resonance the field is flat). **Heats the hotend first** (default `TEMP=200` — right for PLA and its composites, workable for PETG; ABS owners pass `TEMP=240`) so the loaded filament can move — no unloading. The motion is a net-zero oscillation of a few mm of filament (never chews one spot, never drags melt into the cold zone; `FORCE_MOVE` bypasses Klipper's cold-extrusion guard, so the tool enforces its own). Flow: resonance scan over filament speeds on stock registers → the same multi-start register descent the axis tune uses, at the peak, over the same ranges as `CHOPPER_TUNE` except `TPFD` → top-3 validation → `SAVE=1` writes `[tmcXXXX extruder]` (backup first); the winner is also remembered, so `SAVE_LAST=1` saves it later **without re-running the heated tune**. `SAVE_LAST=1` does the same as `CHOPPER_SAVE MOTOR=E`. The heater is switched off on every exit path. `DEMO=1` plays Klipper defaults against the saved registers so you can hear the difference (heats too). It plays at `SPEED=`, or at 5 mm/s of filament without it: the speed where the E motor of the reference rig vibrated most. To hear the resonance of your printer, pass the speed from the tune's `Resonant filament speed` line as `SPEED=`. The show plays 2 rounds and swaps the order as `CHOPPER_DEMO` does: DEFAULTS and TUNED, then TUNED and DEFAULTS. At the end, `DEMO=1` prints the mean vibration on both and the gain, as `CHOPPER_DEMO` does: `Extruder, defaults 1040 -> tuned 1000: 1.04x less vibration`. Parameters: `TEMP`, `SPEED`, `MIN_SPEED`, `MAX_SPEED`, `TBL`, `TOFF`, `HSTRT`, `HEND`, `MAX_HYSTERESIS`, `AUDIBLE_KHZ`, `AUDIBLE_WEIGHT`, `SKIP_AUDIBLE`, `SAVE`, `SAVE_LAST`, `DEMO`, `DRY_RUN`.

**CHOPPER_STOP** — stop the running job that moves the printer. Before it exits, the job undoes its changes to the driver registers and printer settings. `CHOPPER_EXTRUDER` also switches the hotend heater off, even if it was on before the run. A job that moved X and Y then homes them again. `CHOPPER_BELTS` without `SWEEP=1` switches the X and Y motors off instead of homing: you move the head by hand next.

**CHOPPER_STATUS** — progress of the most recent run, or of the one `DATASET=` names: measurements done and failed, seconds per move and, for a register search, the share done and the time left.

CLI-only extras: `chopper-autotune simulate <grid-dataset>` (replay the descent offline, report the gap to the true optimum) and `chopper-autotune compare <A> <B>` (winners, rank correlation, top overlap). Expert flags `SOCKET=`/`URL=` override the klippy socket path and the Moonraker URL.

## Stack

Python 3.9+ on the printer host. The klippy API socket for orchestration and sample streaming (no Jinja macro loops; Moonraker HTTP only for applying/saving configs), `numpy` for metrics, plotly for reports; peak picking and the search are self-contained — no scipy.

## Prerequisites

- Klipper v0.13 or later + Moonraker (Mainsail, Fluidd or any other frontend). [Kalico](https://github.com/KalicoCrew/kalico) v2026.08.00 or later works too (its bleeding-edge-v2 branch, on v2026.07.00, does not yet), including `[resonance_tester] accel_chips` and the `limited_corexy` kinematics. On an older Klipper or Kalico the tools refuse to start: they would measure the standstill after each move there, or mark Z homed. On Kalico's `limited_*` kinematics the per-axis limits count like `max_velocity` and `max_accel`. `CHOPPER_CURRENT` loads a motor as the printer does: by default at the acceleration the per-axis limits give its stroke, and below the 200 mm/s it needs it refuses, naming `max_x_velocity`/`max_y_velocity` on `limited_cartesian`. `CHOPPER_ENVELOPE` runs its speed ladder at that acceleration, up to the velocity limits in force; for the strokes it lifts `max_x_accel`/`max_y_accel` of the tested motor's axis (both on `limited_corexy`, whose strokes run diagonals) with `SET_KINEMATICS_LIMIT`, and puts the values in force back after. An `ACCEL=` given runs as asked. On `limited_corexy` `max_velocity` caps a belt itself, not the head: the ladders and the `max_velocity` advice count it so. On `limited_cartesian` the advice names each axis (`max_x_velocity`, `max_y_accel`, ...) and gives `max_velocity`/`max_accel` as their hypotenuse: Kalico refuses a per-axis value above those.
- A supported TMC driver on the motor being tuned (see the datasheet list below).
- One or more motors per X/Y axis. More than one (`stepper_x1`, `stepper_y1`: AWD, a gantry driven from both ends, dual Y) work on cartesian and CoreXY, Kalico's `limited_*` included. See [Two motors on one axis](#two-motors-on-one-axis-awd). `CHOPPER_MAP` and `CHOPPER_CURRENT` refuse such an axis for now, before anything moves ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)); the other axis still runs (`CHOPPER_MAP MOTOR=A` where only Y has two motors). `CHOPPER_ENVELOPE` runs, but forces spreadCycle on `stepper_x`/`stepper_y` only, so it marks its verdict as approximate. On other kinematics (`hybrid_corexy` and the rest) and on a printer with `[dual_carriage]` (IDEX), where a `G1` moves the active carriage alone, `CHOPPER_FIND_SPEED`, `CHOPPER_COLLECT`, `CHOPPER_TUNE` and `CHOPPER_DEMO` refuse an axis with two motors. Several Z motors are fine: the tool does not tune Z. CoreXZ is not supported: its X motors carry Z too.
- **An accelerometer on the toolhead** — the measuring instrument of the whole tool:
  - these chips work: ADXL345 (the classic), LIS2DW, LIS3DH, the MPU-9250 family, ICM-20948, BMI160 (Klipper master only), and the accelerometer built into a Beacon probe (RevH, set `accel_chip: beacon` in `[resonance_tester]`). USB sticks (KUSBA, FYSETC PIS) and CAN toolhead boards with an onboard chip (EBB36/42, SB2209, …) count too;
  - mount it **rigidly on the printhead** (screwed down, not taped) — exactly as for input-shaper calibration;
  - wiring and configuration (`[adxl345]` + `[resonance_tester]`) are covered by Klipper's [Measuring Resonances](https://www.klipper3d.org/Measuring_Resonances.html) guide; config reference: [adxl345](https://www.klipper3d.org/Config_Reference.html#adxl345), [resonance_tester](https://www.klipper3d.org/Config_Reference.html#resonance_tester). The tool picks the chip [resonance_tester] names: `accel_chip`, the per-motor `accel_chip_x`/`accel_chip_y`, or a single Kalico `accel_chips` entry. Without them it takes the single accelerometer section. When Kalico's `accel_chips` lists several chips, add `accel_chip_x` and `accel_chip_y` to say which chip each motor moves;
  - sanity check before tuning: `ACCELEROMETER_QUERY` returns readings and `MEASURE_AXES_NOISE` stays around or below ~100;
  - unlike Klipper's own shaper tools, chopper-autotune does **not** need numpy inside klippy-env — samples are streamed out and processed in the tool's own venv.

## Roadmap

- [x] Two-run design: `collect` (hardware, resumable dataset) / `analyze` (offline, replayable)
- [x] Measurement primitive over the klippy API socket (registers → `FORCE_MOVE` → streamed samples)
- [x] Grid sweep with datasheet constraints, TPFD included on TMC2240/5160
- [x] Chopper-frequency model (an upper bound) and audible-range penalty, with a user-set limit
- [x] Web-console macros (`CHOPPER_COLLECT`/`CHOPPER_ANALYZE`), installer, Moonraker update_manager
- [x] Streaming capture with exact cruise-phase slicing (`--csv` fallback)
- [x] Hardware validation on a real printer (CoreXY, TMC2209, ADXL345: streaming and CSV paths agree)
- [x] Automatic resonance speed detection (`find-speed`, prominence-based peak picking)
- [x] Forcing spreadCycle during the test when `stealthchop_threshold` is configured; `CHOPPER_STATUS` progress/ETA
- [x] One-command `CHOPPER_TUNE` pipeline (speed scan → descent per motor → batched `SAVE=1`)
- [x] Multi-start coordinate-descent search (`--search descent`: AN-001 order, TOFF×HEND-spread seeds to escape the non-separable blind spot, audible-penalty objective, offline `simulate` replay; measured within ~1% of the full-grid optimum, which retired the Optuna idea)
- [x] Validation phase: top candidates re-measured with extra runs before recommending (grid and descent)
- [x] Click-aware scoring: transient clicks counted per move and penalized — the median alone is blind to them (measured)
- [x] Resonance scan on stock registers — a well-tuned chopper masks the very peak the scan needs
- [x] Measured run-current tuning (`CHOPPER_CURRENT`): worst-case single-motor stress + endstop referee, bisection to the skip threshold — chosen over StallGuard, which on TMC2209 only works in stealthChop and would miss the (measured) silent slips
- [x] Motor torque envelope (`CHOPPER_ENVELOPE`): speed and acceleration ceilings before skipped steps, same endstop referee — caps the top of the resonance map and separates the motor limit from the (usually binding) hotend-flow limit
- [x] Resonance map (`CHOPPER_MAP`): wide vibration-vs-speed sweep on the current registers — which speeds ring vs stay quiet, framed honestly as the motor's vibration signature rather than a print-speed limit (flow and the shaper set that)
- [x] Belt-diagonal response comparison (`CHOPPER_BELTS SWEEP=1`): swept-sine per diagonal, PSD in the tool's own venv, per-belt deltas between runs — reframed after a measured falsification: on the reference rig the response does not track tension (a heavy overtension moved it 0 Hz), so it diagnoses response asymmetry and never orders a tighten (see docs/SCIENCE.md)
- [x] Belt tension proper (`CHOPPER_BELTS`): display-cued finger plucks heard by the toolhead accelerometer — the transverse string mode that *is* tension, its 2f line told apart by the direction it shakes the head; tension ratio from f², absolute newtons with a span length
- [ ] Ringing-vs-acceleration ceiling: the surface-quality accel limit the envelope defers to the shaper, measured as residual vibration vs acceleration — pairs with the torque ceiling
- [x] Extruder chopper tuning (`CHOPPER_EXTRUDER`): heated, filament-in, net-zero oscillation — the E motor resonates in the same mid-band as A/B (measured at 5 mm/s filament) and its registers separate there
- [ ] The split question: why hend-heavy hysteresis splits stay click-free where hstrt-first splits click (open science, see docs/SCIENCE.md)
- [ ] Motors beyond `stepper_x`/`stepper_y`: two motors on one axis (AWD, dual Y) are tuned, saved and shown as a pair ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)); `CHOPPER_MAP`, `CHOPPER_CURRENT` and an exact `CHOPPER_ENVELOPE` there, and IDEX, are still to come

## Prior art & credits

- [MRX8024/chopper-resonance-tuner](https://github.com/MRX8024/chopper-resonance-tuner) — the original measurement methodology
- [anton-vinogradov/tmc-chopper-tune](https://github.com/anton-vinogradov/tmc-chopper-tune) — simplified fork, direct predecessor
- [andrewmcgr/klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune) — the analytic (no-measurement) approach; our measured cross-check of its model (and the resulting exchange of bug reports and data) lives in [their issue #339](https://github.com/andrewmcgr/klipper_tmc_autotune/issues/339) and [docs/SCIENCE.md](docs/SCIENCE.md)
- Trinamic [AN-001: Parameterization of spreadCycle](https://www.analog.com/en/app-notes/AN-001.html)

## Datasheets

- TMC2130 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2130_datasheet_rev1.15.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2130)
- TMC2208 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2202_TMC2208_TMC2224_datasheet_rev1.14.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2208)
- TMC2209 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.09.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2209)
- TMC2660 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2660C_Datasheet_Rev1.01.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2660)
- TMC2240 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2240)
- TMC5160 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC5160A_datasheet_rev1.17.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc5160)

## License

[MIT](LICENSE.TXT)
