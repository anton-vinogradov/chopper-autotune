# How tuning works

[Quick start](../README.md) · [Check](CHECK.md) · [Command reference](COMMANDS.md) · [Русский](METHOD_RU.md)

[The approach](#the-approach) · [Datasheet-driven scoring, not just measurement](#datasheet-driven-scoring-not-just-measurement) · [The science](#the-science) · [Two runs by design](#two-runs-by-design) · [Roadmap](#roadmap) · [Datasheets](#datasheets)

## Why

On the reference CoreXY printer with TMC2209 drivers, tuning roughly halved the measured vibration at resonance. The motors held a test move at 0.42 A with tuned registers and needed about 1.1 A on the defaults. Reducing `run_current` from 1.8 to 1.0 A cuts calculated winding losses by a factor of 3.2 at fixed resistance (`I²R`). The actual temperature depends on cooling and load. See the [measurements](SCIENCE.md).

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
3. The printer homes XY, parks at the bed center and switches the gantry and head motors off (Z keeps holding). For every combination the tool applies registers via `SET_TMC_FIELD`, runs `FORCE_MOVE` back and forth, and streams accelerometer samples straight from the klippy socket. The end of each move is taken from `toolhead.print_time`, so the metric sees exactly the cruise phase — acceleration and deceleration transients are cut analytically, not by guesswork. On an axis with two motors every X/Y motor stays on, and the head itself moves by `G1` instead: see [Two motors on one axis](AWD.md#two-motors-on-one-axis-awd).
4. Every measurement is appended to an on-disk dataset immediately; an interrupted run resumes from where it stopped.
5. `analyze` averages vibration across directions, repeats and speeds. It penalizes audible chopper frequencies and clicks. A lower average can hide an increase in one direction. [Check both directions](CHECK.md) and read the [analysis limits](COMMANDS.md#chopper_analyze) before applying settings.

By default `CHOPPER_COLLECT` measures a full grid. `CHOPPER_TUNE` uses multi-start coordinate descent. Set `SEARCH=descent` to use it with `CHOPPER_COLLECT`. The search tries `TBL` and `TOFF` together, then `HSTRT`, `HEND` and, where available, `TPFD` in turn. Starting at several `HEND` values helps find combinations with low `TOFF` that a single pass can miss. `SEED_FROM=<dataset>` sets a starting point for the second motor. The search measures every candidate again on that motor.

[Trinamic AN-001](https://www.analog.com/en/resources/app-notes/AN-001.html) describes how to adjust spreadCycle by observing the motor or measuring current. In the behavioral procedure you increase `HEND` first and only raise `HSTRT` if you reach the `HEND` limit. Chopper Autotune tests `HSTRT` first. The search order, starting points and click penalty are project choices.

### What simulation checks

Run `chopper-autotune simulate <dataset>` offline. `Grid coverage` counts the combinations with complete measurements in the allowed grid. `Descent evaluated` counts the ones the search visited. With a recorded plan, each combination needs both directions at every planned speed and active search iteration slot, skipping retired iteration slots from earlier narrow-grid final rounds. Rechecks and final rounds cannot fill gaps. Clicks count per move. An old score without `clicks` counts as zero clicks.

Only a complete grid gets a gap to its global minimum. With 5 of 9 combinations recorded, visiting all five establishes only the best recorded score. If ranges, speeds or iteration counts are missing, coverage is unknown. A zero gap on a full grid still says nothing about untested speeds or the outcome of fresh final rounds.

In the [report from #180](https://github.com/anton-vinogradov/chopper-autotune/issues/180#issuecomment-7739020451), motor B has two visible rises. At 52 mm/s the smoothed peak has a prominence of 332 against a threshold of 626. At 104 mm/s it reaches 2662. These data let us verify the choice of tuning speed. Comparing print quality requires prints under matching conditions.

### Datasheet-driven scoring, not just measurement

The accelerometer cannot hear the chopper (ADXL345 samples at 3.2 kHz), but the chopper frequency is *computable* from the registers and the driver clock. That makes the classic "low vibration but nasty audible whine" trade-off automatic: a candidate whose chopper frequency is below the audible limit gets a penalty (`AUDIBLE_WEIGHT`, 25% by default), and with `SKIP_AUDIBLE=1` it is never tried or recommended.

The frequency is an upper bound. A spreadCycle cycle has two slow decays, an on phase and a fast decay. The estimate counts the slow decays in full (24 + 32·`TOFF` clocks each by the datasheets, 12 + 32·`TOFF` on a TMC2660), but the on phase and the fast decay only at their shortest, one blank time each. On a real motor both last longer, the more so the higher the hysteresis, so the real chopper runs lower: the datasheets put the slow decays at 30–70% of the cycle. The default limit is 30 kHz of the estimate. It comes from [#157](https://github.com/anton-vinogradov/chopper-autotune/issues/157): a TMC2209 with 17HS16-2004S1 motors still whined at 26.8 kHz of the estimate and was quiet at 31.3 kHz. Below the limit a combo only gets the penalty, and one that measures enough less vibration still wins: in #157 the quiet combo measured 30% more vibration than the whining one, and the penalty adds only 25%. If the winner whines for you, skip what is below the limit (`SKIP_AUDIBLE=1`) and raise the limit if you need to: `CHOPPER_TUNE AUDIBLE_KHZ=31 SKIP_AUDIBLE=1` tunes the printer of #157. That limit was found with `HSTRT` and `HEND` at 0, and a winner with more hysteresis runs lower, so listen to the winner too.

**It optimises vibration, not perceived loudness.** Sampling at 3.2 kHz, the accelerometer only sees vibration up to ~1.6 kHz — the low-frequency growl/resonance that causes ringing in prints, shakes the frame and tracks motor efficiency and heat. Your ear hears much higher (peak sensitivity ~2–5 kHz), a band the sensor is blind to. So "−N% vibration" means less *measured* low-frequency vibration; it usually but not always sounds quieter — a config can shake the toolhead less yet emit a higher-pitched hiss the ear reads as louder (not the chopper's whine: the chopper frequency above covers that). Optimising true acoustic loudness would need a microphone.

**Click penalty.** A low median can hide short spikes. The tool checks the full capture for spikes over 15× the move median. One click per move costs as much as doubling vibration. On the [Ender-6 CoreXY test printer](SCIENCE.md) with a TMC2209, clicks reached 22–69× the median and background spikes stayed below about 13×. The threshold may behave differently on another printer.

**It leaves out the edges unless you ask.** By default a register search does not try or recommend `TBL` 0 or effective hysteresis 16, the datasheet maximum. The effective hysteresis is (`HSTRT`+1)+(`HEND`−3). In the runs of two testers, the winner had both `TBL` 0 and hysteresis 16. At the resonance those winners vibrated least. But they were noisy at 5 and 10 mm/s. One tester prints overhangs at these speeds. The tool does not measure such low speeds. We do not know which of the two edges makes the noise, so the defaults leave out both. To let a run try an edge, widen the `TBL` range or raise `MAX_HYSTERESIS` (see the [command reference](COMMANDS.md#chopper_tune)).

Also datasheet-driven:

- search space constraints (effective `HSTRT`+`HEND` ≤ 16 per datasheet, raw sum ≤ 15 on TMC2660 where Klipper refuses a larger one at config load, `TOFF` = 0 forbidden, `TOFF` = 1 blank-time restrictions) — pruned before any motion;
- per-driver capability matrix: `TPFD` enters the grid only on TMC2240/5160, clock frequencies and blank-time tables match the driver datasheets;
- when the driver runs stealthChop, spreadCycle is forced for the duration of the test and restored afterwards — chopper registers only act in spreadCycle, stealthChop would measure noise. The mode is read from the live driver (`DUMP_TMC`), not only from the config: `klipper_tmc_autotune` with a `silent` or `autoswitch` goal turns stealthChop on at runtime without `stealthchop_threshold` (its default `auto` goal keeps X/Y in spreadCycle and picks stealthChop for Z and the extruder when the motor holds more than 0.3 Nm). Enabling a stepper re-sends its driver registers, and on a stepper without a dedicated enable pin it also resets `toff`, so the tool enables the stepper before writing any register;
- run current is measured too: `CHOPPER_CURRENT` stresses one motor at a time and bisects to the skip threshold with an endstop referee — see the [command reference](COMMANDS.md#chopper_current);

## The science

[The lab notes](SCIENCE.md) cover motor physics, the limits of the accelerometer, click detection, changes in the skip threshold and a comparison with klipper_tmc_autotune’s model ([discussion](https://github.com/andrewmcgr/klipper_tmc_autotune/issues/339)). The [chronicle](CHRONICLE.md) follows each experiment from its first symptom to the resulting changes.

## Two runs by design

The two commands share a dataset on disk. Each run stores its settings in `manifest.json` and scores in `measurements.jsonl`. Runs that keep raw accelerometer readings store them compressed in `raw.sqlite3`.

1. `collect` streams data from the klippy socket. `--csv` uses `ACCELEROMETER_MEASURE` instead. Resume from the same directory to skip completed moves.
2. `analyze` ranks the stored results offline. To use `--recompute`, keep the [raw samples](WORKFLOW.md#which-runs-keep-raw-samples) for every successful move in the register search.

## Stack

Python 3.9+ runs on the printer host. The tool uses the klippy API socket for commands and sample streaming, Moonraker HTTP for reading and writing configuration, NumPy for metrics and Plotly for reports. Peak detection and search run without SciPy.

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
- [x] Multi-start coordinate descent (`--search descent`). In [one offline replay](https://github.com/anton-vinogradov/chopper-autotune/pull/22), the mean vibration score was 1191.9 against 1179.6 for the full grid, about 1% higher. Single and multiple starts tied on that grid. The gap can change with the printer, speed and scoring rules.
- [x] Validation phase: top candidates re-measured with extra runs before recommending (grid and descent)
- [x] Click-aware scoring: transient clicks counted per move and penalized — the median alone is blind to them (measured)
- [x] Resonance scan on stock registers — a well-tuned chopper masks the very peak the scan needs
- [x] Measured run-current tuning (`CHOPPER_CURRENT`): worst-case single-motor stress + endstop referee, bisection to the skip threshold — chosen over StallGuard, which on TMC2209 only works in stealthChop and would miss the (measured) silent slips
- [x] Motor torque envelope (`CHOPPER_ENVELOPE`): speed and acceleration ceilings before skipped steps, same endstop referee — caps the top of the resonance map and separates the motor limit from the (usually binding) hotend-flow limit
- [x] Resonance map (`CHOPPER_MAP`): wide vibration-vs-speed sweep on the current registers — which speeds ring vs stay quiet, framed honestly as the motor's vibration signature rather than a print-speed limit (flow and the shaper set that)
- [x] Belt-diagonal response comparison (`CHOPPER_BELTS SWEEP=1`): swept-sine per diagonal, PSD in the tool's own venv, per-belt deltas between runs — reframed after a measured falsification: on the reference rig the response does not track tension (a heavy overtension moved it 0 Hz), so it diagnoses response asymmetry and never orders a tighten (see SCIENCE.md)
- [x] Guided belt plucks (`CHOPPER_BELTS`) compare repeatable frequency peaks. Tension estimates depend on span length, belt density and harmonic order.
- [ ] Ringing-vs-acceleration ceiling: the surface-quality accel limit the envelope defers to the shaper, measured as residual vibration vs acceleration — pairs with the torque ceiling
- [x] Extruder chopper tuning (`CHOPPER_EXTRUDER`): heated, filament-in, net-zero oscillation — the E motor resonates in the same mid-band as A/B (measured at 5 mm/s filament) and its registers separate there
- [ ] The split question: why hend-heavy hysteresis splits stay click-free where hstrt-first splits click (open science, see SCIENCE.md)
- [ ] Motors beyond `stepper_x`/`stepper_y`: two motors on one axis (AWD, dual Y) are tuned, saved and shown as a pair ([#129](https://github.com/anton-vinogradov/chopper-autotune/issues/129)); `CHOPPER_MAP`, `CHOPPER_CURRENT` and an exact `CHOPPER_ENVELOPE` there, and IDEX, are still to come

## Prior art & credits

- [MRX8024/chopper-resonance-tuner](https://github.com/MRX8024/chopper-resonance-tuner) — the original measurement methodology
- [anton-vinogradov/tmc-chopper-tune](https://github.com/anton-vinogradov/tmc-chopper-tune) — simplified fork, direct predecessor
- [andrewmcgr/klipper_tmc_autotune](https://github.com/andrewmcgr/klipper_tmc_autotune) — the analytic (no-measurement) approach; our measured cross-check of its model (and the resulting exchange of bug reports and data) lives in [their issue #339](https://github.com/andrewmcgr/klipper_tmc_autotune/issues/339) and [SCIENCE.md](SCIENCE.md)
- Trinamic [AN-001: Parameterization of spreadCycle](https://www.analog.com/en/resources/app-notes/AN-001.html)

## Datasheets

- TMC2130 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2130_datasheet_rev1.15.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2130)
- TMC2208 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2202_TMC2208_TMC2224_datasheet_rev1.14.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2208)
- TMC2209 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2209_datasheet_rev1.09.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2209)
- TMC2660 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC2660C_Datasheet_Rev1.01.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2660)
- TMC2240 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/tmc2240_datasheet.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc2240)
- TMC5160 [datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/TMC5160A_datasheet_rev1.17.pdf) · Klipper [config](https://www.klipper3d.org/Config_Reference.html#tmc5160)
