# Chopper Autotune

[Русский](README_RU.md) · [Install](#install) · [Quick start](#usage) · [Step-by-step tune-up](#advanced-tools) · [Diagnostics](docs/CHECK.md) · [Commands](docs/COMMANDS.md) · [![tests](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

Cut stepper noise and motor heat while unlocking higher acceleration on your 3D printer — with zero hardware upgrades. Chopper Autotune unlocks hidden headroom in your stock motors and TMC drivers on Klipper or Kalico using your Input Shaper accelerometer:

- **Quieter prints without hum or whine:** damps mid-band gantry and extruder shake while filtering out clicks and high-pitched chopper whine. On the [CoreXY test rig](docs/SCIENCE.md#the-clicks-the-split-governs-them-not-the-total), gantry vibration dropped **1.86×** and extruder shake dropped **26%**.
- **Cooler motors with zero skipped steps:** recovers torque lost to resonance and checks against physical endstops how far you can lower current. On the [test rig](docs/SCIENCE.md#run-current-the-master-knob), `run_current` dropped from `1.8` to `1.0 A` — **3.2× less winding heat**.
- **Higher acceleration and cleaner walls:** verifies your step-free travel ceiling against endstops and maps quiet slicer speeds free of VFA ripples. Even at `1.0 A`, the [test rig](docs/SCIENCE.md#the-motor-envelope-where-the-torque-ceiling-actually-is) holds **`350+ mm/s` and `40,000 mm/s²`**.
- **Zero risk to your config:** tests run in driver memory first and leave `printer.cfg` untouched until you confirm. Every save backs up your files for one-step rollback.

| KlipperScreen (`More → Chopper`) | Resonance scan and selected peak |
| --- | --- |
| [![KlipperScreen Chopper panel showing tuned registers and vibration reduction](docs/images/panel-main.png)](docs/images/panel-main.png) | [![Speed scan report showing vibration peaks by belt speed](docs/images/report-speed.png)](docs/images/report-speed.png) |

*Screenshots come from the [deterministic CoreXY simulator](docs/IMAGES.md). Select any image to enlarge it.*

## Why measure on the printer

Two motors with the same part number behave differently once belt tension, frame stiffness, and power-supply voltage enter the picture. Static motor tables miss machine-specific resonances, while a full register grid sweep takes hours. Chopper Autotune finds a quiet setup directly from live sensor data in 20–30 minutes.

| Approach | How registers are chosen | Time and effort | Safety and verification |
| --- | --- | --- | --- |
| [`klipper_tmc_autotune`](docs/SETUP.md#with-klipper_tmc_autotune) | ❌ **No printer measurement**<br>Calculated from a static motor datasheet table | ✅ **Zero effort**<br>Runs automatically on every Klipper start | ❌ **No printer feedback**<br>Ignores frame resonance, belt tension, and supply voltage |
| Full CSV grid sweep | ✅ **Measured on printer**<br>Accelerometer sweep across ~7000 combinations | ❌ **Slow and manual**<br>~2 hours of motion plus manual plot inspection | ❌ **Whine and click risk**<br>No automatic penalty or multi-speed check |
| **Chopper Autotune** | ✅ **Measured on printer**<br>Multi-start descent on live accelerometer stream | ✅ **Fast and automatic**<br>~20–30 minutes from touchscreen or console | ✅ **Verified before saving**<br>Filters clicks and whine, runs 4 paired rounds, checks speeds in `Verify`, and supports 1-step rollback |

<a name="prerequisites"></a>

## Supported hardware

No hardware modifications are needed: packages install into an isolated `.venv` without touching `klippy-env`.

- **Firmware and host:** One instance of Klipper `v0.13+` or Kalico `v2026.08.00+`, Moonraker, Python `3.9+`, Git, and configuration in `~/printer_data/config`.
- **TMC drivers:** `TMC2209`, `TMC2240`, `TMC5160`, `TMC2130`, `TMC2208`, and `TMC2660` (`Verify` and `Repeatability` are unavailable when X or Y uses `TMC2660`).
- **Toolhead accelerometer:** A [rigidly mounted](docs/SETUP.md#prerequisites) `ADXL345`, `LIS2DW`, `LIS3DH`, `MPU-9250`, `ICM-20948`, `BMI160`, `Beacon RevH`, or onboard USB/CAN sensor (`EBB36/42`, `SB2209`, `KUSBA`). `ACCELEROMETER_QUERY` must return data and `MEASURE_AXES_NOISE` should stay around `100` or lower.
- **Kinematics:** `CoreXY`, `Cartesian`, Kalico `limited_*`, and dual-motor [AWD axes](docs/AWD.md). `CoreXZ` is not supported.

## Install

Run one command over SSH as the printer user while the printer is idle (a paused print still counts as busy), or use the [**KIAUH v6** menu extension](contrib/kiauh/README.md):

```sh
curl -fsSL https://raw.githubusercontent.com/anton-vinogradov/chopper-autotune/main/scripts/get.sh | bash
```

The installer builds `~/chopper-autotune/.venv` and wires the Klipper macros, **KlipperScreen** panel, and **Mainsail / Fluidd** Update Manager. It runs host checks and asks before restarting active services, after which **More → Chopper** appears. Add ` -s -- --no-restart` after `bash` to restart manually later, or see [setup troubleshooting](docs/SETUP.md#repair-an-interrupted-setup) if a check stops.

<a name="check-before-installing"></a>

<details>
<summary>Manual git clone, KIAUH v6 menu, pre-install check without changes, updates, and removal</summary>

- **Install from a git clone:**
  ```sh
  git clone https://github.com/anton-vinogradov/chopper-autotune.git ~/chopper-autotune && bash ~/chopper-autotune/install.sh
  ```
- **KIAUH v6 menu extension:** Follow [`contrib/kiauh/README.md`](contrib/kiauh/README.md) in a separate KIAUH v6 checkout.
- **Read-only check before installing:** Clone the repository first. Then inspect your printer over SSH without editing files or moving motors:
  ```sh
  python3 ~/chopper-autotune/check.py
  ```
  See [how to read the diagnostic report](docs/CHECK.md). `No saved runs found` is normal before your first run.
- **Update an existing installation:** Run `bash ~/chopper-autotune/scripts/get.sh` over SSH or re-run the `curl | bash` command above. After updating through [Moonraker Update Manager](docs/SETUP.md#updates) in Mainsail or Fluidd, run `bash ~/chopper-autotune/install.sh` once while idle.
- **Uninstall:** Run `bash ~/chopper-autotune/uninstall.sh` while idle. Saved datasets and config backups stay in `~/printer_data/config/chopper-autotune/`.

</details>

## Usage

[![Two ways to use Chopper Autotune: 25-minute Easy Mode or full 5-step printer tune-up](docs/images/guide-overview.svg)](docs/images/guide-overview.svg)

Want quieter, smoother X/Y motion without studying motor theory? Run the basic **Tune → Verify → Save** flow below (~25 minutes). The tool checks the result and prints the next command for you.

> [!IMPORTANT]
> Wait 10 seconds after Klipper starts before running any Chopper command. If you see a `Clash` warning, [fix conflicting macro names](docs/SETUP.md#macro-name-conflicts) first. Clear the bed, keep X/Y offsets at zero, home with `G28`, and stay nearby. `Tune` and `Verify` test registers in driver memory without editing `printer.cfg`. **Stop** / `CHOPPER_STOP` restores settings and parks; use Emergency Stop for immediate danger.

<a name="review"></a>
<a name="check-the-result-before-saving"></a>

### Easy Mode: tune, verify, and save in 4 steps

| Step | KlipperScreen (`More → Chopper`) | Mainsail / Fluidd Console |
| --- | --- | --- |
| **1. Preview** | Tap **Tune** to read the confirmation prompt before anything moves. | Run `CHOPPER_TUNE DRY_RUN=1` to inspect travel and time estimates without moving (`MOTOR=A` or `MOTOR=B` selects one motor). |
| **2. Measure** | Confirm **Tune** so the printer scans speeds and finds quiet registers for motors A and B. | Run `CHOPPER_TUNE` (**starts motion immediately**). Check progress anytime with `CHOPPER_STATUS`. |
| **3. Verify** | Open **Results**, then tap **Verify A** and **Verify B** to check adjacent speeds. | Run [`CHOPPER_VERIFY MOTOR=A`](docs/COMMANDS.md#chopper_verify) (add `SPEEDS=25,50` if needed), send the printed command with `REVIEW=…` to start motion, and repeat for `MOTOR=B`. |
| **4. Save** | Tap **Save AB** (backs up config and restarts Klipper), or **Keep settings** to leave `printer.cfg` unchanged. | Run the printed [`CHOPPER_SAVE`](docs/COMMANDS.md#chopper_save) command with its exact `MOTOR` and `REVIEW` code (`DRY_RUN=1` previews; saving restarts Klipper). Undo in one step via **Restore → Backup** or [`CHOPPER_RESTORE BACKUP=1`](docs/COMMANDS.md#chopper_restore). |

How to read the result in **Results** or the Klipper console in two seconds:

```text
Chopper: A 1/4/5/0 at 96 mm/s only, 1.1 A. Vibration vs yours (Klipper defaults) -41.7% (4/4).
Chopper:   Mean vs yours by direction: forward -42.0%, reverse -41.4%.
Chopper: Preview multi-speed check: CHOPPER_VERIFY MOTOR=A
Chopper: Save reviewed settings:    CHOPPER_SAVE MOTOR=AB REVIEW=97afb399df35fb14
```

Negative percentages are good: vibration went down. Check `forward` and `reverse`: if both are negative and `Verify` shows no warnings, go ahead and save. If a speed you print at got worse or `Tune` says `unchanged`, simply keep your settings.

| Results after Tune and Verify | Register landscape in `report.html` |
| --- | --- |
| [![Results screen showing Verify verdicts and Save AB button](docs/images/panel-results.png)](docs/images/panel-results.png) | [![Heatmap of median vibration across TBL and TOFF registers](docs/images/report-registers.png)](docs/images/report-registers.png) |

You can also run [`CHOPPER_ANALYZE MOTOR=A`](docs/COMMANDS.md#chopper_analyze) anytime to build an interactive `report.html` inside `config/chopper-autotune/datasets/` and download it from Mainsail or Fluidd.

Without a touchscreen or SSH, download `chopper-autotune/summary.html` from the `Config` tab in Mainsail or Fluidd. The page opens offline without JavaScript and shows each block's status, SVG charts, and dataset report paths. Confirmation codes and private host details stay out of `summary.html`.

> [!NOTE]
> **Hear the difference yourself:** The accelerometer measures mechanical shake up to ~1.6 kHz, while high-pitched whine sits higher. After saving, run `G28` and tap **Show** (`CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2`) — the printer alternates between stock and tuned settings so you can compare the sound live. Print a familiar test G-code at the same current. If a motor whines, re-run with [`SKIP_AUDIBLE=1` or a higher `AUDIBLE_KHZ`](docs/COMMANDS.md#chopper_tune). Preview multi-save rollback via **Restore → Undo all** (`CHOPPER_RESTORE ALL=1`).

<a name="advanced-tools"></a>

## Step-by-step full printer tune-up (Advanced menu)

Basic `Tune` already removes the main X and Y resonance shake. Open **Advanced** to balance CoreXY belts, cool hot motors, verify travel acceleration headroom, and remove fine wall ripples (VFA).

[<img src="docs/images/panel-advanced.png" alt="KlipperScreen Advanced menu showing Belts, Current, Extruder, Envelope, and Map" width="430">](docs/images/panel-advanced.png)

Follow the steps in order or pick just one. Open the illustrated guides below the table for plain-language instructions:

| Step in order | Button or command | What it improves on your printer |
| --- | --- | --- |
| **1. Balanced belts** | **Belts** ([`CHOPPER_BELTS`](docs/COMMANDS.md#chopper_belts)), **Motor A / B** | Checks CoreXY belt balance in two minutes by plucking each belt with a finger — no phone microphone app needed. |
| **2. Quiet X/Y drivers** | **Tune → Verify → Save** ([`CHOPPER_TUNE`](docs/COMMANDS.md#chopper_tune)) | Suppresses mid-band gantry shake and recovers motor torque margin (the 4-step Easy Mode above). |
| **3. Cooler motors** | **Current** ([`CHOPPER_CURRENT`](docs/COMMANDS.md#chopper_current)), then repeat **Tune** | Checks against physical X/Y endstops how far you can lower `run_current` without losing steps. Motors run much cooler and quieter. |
| **4. Smooth feeding** | **Extruder** ([`CHOPPER_EXTRUDER`](docs/COMMANDS.md#chopper_extruder)) | Heats the nozzle to 200 °C and moves loaded filament forward and back. Quiets the direct-drive stepper right above the nozzle. |
| **5. Accel & clean walls** | **Envelope** ([`CHOPPER_ENVELOPE`](docs/COMMANDS.md#chopper_envelope)) and **Map** ([`CHOPPER_MAP`](docs/COMMANDS.md#chopper_map)) | **Envelope** proves your step-free speed and acceleration ceiling. **Map** finds quiet outer-wall slicer speeds free of VFA ripples. |
| **Diagnostics** | [`check.py --offline`](docs/CHECK.md) | Audits saved runs over SSH and packs a shareable `--report` archive when you want a second look. |

<details>
<summary>Step 1 illustrated: how to check CoreXY belt balance in 4 taps (Belts)</summary>

[![Four-step CoreXY belt check in the Belts menu](docs/images/guide-belts.svg)](docs/images/guide-belts.svg)

1. **See which belt is A and which is B:** Not sure which stepper drives which belt? Tap **Motor A** or **Motor B** in `Advanced`. The printer briefly nudges that motor and releases it.
2. **Free equal belt spans:** Tap **Belts** (`CHOPPER_BELTS`). The toolhead parks at the rear so two equal, long belt spans open up in front of you.
3. **Pluck each belt like a guitar string:** When prompted, gently pluck mid-span A, then matching mid-span B. Each belt needs two consistent plucks; the toolhead accelerometer reads the frequency directly.
4. **Compare the two numbers:** A gap within `5%` means your belts match. Never crank belt tension blindly: verify that both spans have equal length and the gantry glides freely. If you adjust belt tension, run **Tune** afterwards.

</details>

<details>
<summary>Steps 3 & 5 illustrated: how lowering current cools motors and unlocks acceleration headroom (Current + Envelope)</summary>

[![How Tune, Current, and Envelope cut motor heating and verify acceleration caps](docs/images/guide-current-accel.svg)](docs/images/guide-current-accel.svg)

On stock driver settings, resonance steals motor torque, so printer configs often inflate `run_current` against layer shifts. On the reference CoreXY (`Ender-6, TMC2209, 24 V`), `Tune` dropped the step-skipping threshold **2.5×** — from `1.0–1.2 A` down to `~0.42 A`. That allowed lowering `run_current` from `1.8 A` to `1.0 A`, cutting winding heat **3.2×**. At `1.0 A`, `Envelope` still confirmed **`350+ mm/s` and `40,000 mm/s²`** with zero skipped steps.

**How to run this safely** (requires physical X/Y endstops with standard `G28` and no active bed mesh):

1. **Write down your current `run_current`** from `printer.cfg` so you can revert to it anytime.
2. **Run Current** (`CHOPPER_CURRENT`): the printer checks diagonal load strokes against endstops and recommends a `2×` safety margin. If the recommended current is lower than yours, save it in **Results** or via the printed `CHOPPER_SAVE` command.
3. **Run Tune again** at the new current and verify on a real print. `Current` runs in free air without nozzle drag on curled plastic.
4. **Calibrate Input Shaper** (`SHAPER_CALIBRATE`), then run **Envelope** (`CHOPPER_ENVELOPE`). **Results** prints two limits: `[printer] max_accel` for fast non-printing travels and slicer `print_accel` for ring-free walls.

</details>

<details>
<summary>Steps 4 & 5 illustrated: how to remove VFA wall ripples (Map) and quiet the extruder (Extruder)</summary>

[![Speed Map against VFA wall ripples and direct-drive Extruder tuning](docs/images/guide-vfa-extruder.svg)](docs/images/guide-vfa-extruder.svg)

- **Remove fine vertical ripples (VFA) with `Map` (~2 minutes):** Fine vertical banding appears when your outer-wall speed lands on a stepper resonance peak. Open **Advanced → Map** and run **Map A**, then **Map B** (in console: `CHOPPER_MAP MOTOR=A PRINT_SPEED=200` with your wall speed). **Results** lists the loud peaks and quiet valleys — put a quiet valley speed into your slicer's outer-wall setting.
- **Quiet the direct-drive motor with `Extruder` (~10 minutes):** On a direct-drive head, the extruder stepper sits right above the nozzle and rings during fast flow. Tap **Advanced → Extruder** (`CHOPPER_EXTRUDER`): the hotend heats to `200 °C` (set higher temperatures in the console, e.g. `CHOPPER_EXTRUDER TEMP=240`). It moves loaded filament `0.8–3 mm` forward and back without extruding a puddle, then requests heater shutdown. Stay nearby, confirm the nozzle cools down, and save in **Results**.

</details>

<details>
<summary>Special printer setups, measurement scatter, and thermal protection</summary>

- **Two motors on one axis (AWD) or sensorless homing:** `Tune` drives paired motors together ([AWD guide](docs/AWD.md)). `Current` and `Envelope` require physical endstops on single-motor X/Y axes and otherwise show `✗`. On those printers, a single `Tune` is all you need.
- **`generic_cartesian` and IDEX (`[carriage …]`, `[dual_carriage …]`, `[stepper …]`):** Preview carriage groups with `CHOPPER_STATUS` or `CHOPPER_TUNE DRY_RUN=1`, select each X/Y carriage explicitly with `CARRIAGE=<name>` (plus `CHIP=<sensor>` on multi-carriage axes), check secondary speeds with `CHOPPER_VERIFY`, and confirm writes manually with `CHOPPER_SAVE CARRIAGE=<name> REVIEW=<code>` ([setup guide](docs/SETUP.md#generic_cartesian-and-idex)).
- **Using `klipper_tmc_autotune`:** Because `klipper_tmc_autotune` overwrites registers at every Klipper startup, `Verify` and `Save` are blocked on motors it controls. Follow [how to migrate or coexist](docs/SETUP.md#with-klipper_tmc_autotune).
- **Custom `G28`, offsets, and repeatability:** Check [custom homing macros and driver thermal guards](docs/SETUP.md#homing-and-driver-temperature) and [zero X/Y offset rules](docs/COMMANDS.md#chopper_demo). If readings vary across rounds, test one speed with [`CHOPPER_REPEATABILITY`](docs/COMMANDS.md#chopper_repeatability).
- **Interrupted runs or overheating:** After a failure or thermal stop, let drivers cool first. Check `~/printer_data/config/chopper-autotune/<command>.log`, `DUMP_TMC`, and axis positions before homing again.

</details>

## Documentation

<a name="command-reference"></a>
<a name="macro-name-conflicts"></a>
<a name="with-klipper_tmc_autotune"></a>
<a name="two-motors-on-one-axis-awd"></a>
<a name="the-plan--getting-the-most-out-of-your-printer"></a>
<a name="the-simple-way--one-command"></a>
<a name="from-the-touchscreen--klipperscreen"></a>
<a name="the-manual-way--step-by-step"></a>
<a name="if-mainsail-is-slow-to-start"></a>
<a name="which-runs-keep-raw-samples"></a>
<a name="two-runs-by-design"></a>
<a name="why"></a>
<a name="the-problem"></a>
<a name="the-approach"></a>
<a name="how-it-works-today"></a>
<a name="datasheet-driven-scoring-not-just-measurement"></a>
<a name="the-science"></a>
<a name="stack"></a>
<a name="roadmap"></a>
<a name="prior-art--credits"></a>
<a name="datasheets"></a>

| Guide | What it covers |
| --- | --- |
| [Tuning workflow](docs/WORKFLOW.md) | Full tuning order (`Belts → Tune → Current → Extruder → Input Shaper`), [KlipperScreen controls](docs/WORKFLOW.md#from-the-touchscreen--klipperscreen), [manual step-by-step tuning](docs/WORKFLOW.md#the-manual-way--step-by-step), [slow Mainsail startup](docs/WORKFLOW.md#if-mainsail-is-slow-to-start), and [raw samples](docs/WORKFLOW.md#which-runs-keep-raw-samples) |
| [Command reference](docs/COMMANDS.md) | Every `CHOPPER_*` macro, parameter defaults, [`CHOPPER_STOP`](docs/COMMANDS.md#chopper_stop), and [`CHOPPER_RESTORE`](docs/COMMANDS.md#chopper_restore) |
| [Printer setup & special rigs](docs/SETUP.md) | [Macro name conflicts](docs/SETUP.md#macro-name-conflicts), [`klipper_tmc_autotune` migration](docs/SETUP.md#with-klipper_tmc_autotune), [AWD dual-motor axes](docs/AWD.md), and [diagnostics (`check.py`)](docs/CHECK.md) |
| [Method & experiments](docs/METHOD.md) | [Search algorithm and scoring](docs/METHOD.md), [driver datasheets](docs/METHOD.md#datasheets), [CoreXY benchmark data](docs/SCIENCE.md), and [research chronicle](docs/CHRONICLE.md) |

## License

[MIT](LICENSE.TXT)
