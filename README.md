# Chopper Autotune

[Русский](README_RU.md) · [Install](#install) · [Quick start](#usage) · [Advanced tools](#advanced-tools) · [Diagnostics](docs/CHECK.md) · [Commands](docs/COMMANDS.md) · [![tests](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml/badge.svg)](https://github.com/anton-vinogradov/chopper-autotune/actions/workflows/ci.yml)

Chopper Autotune tunes TMC `spreadCycle` chopper registers on your Klipper or Kalico printer from live toolhead accelerometer readings. It finds each motor's resonance peak and penalizes clicks and audible chopper whine. Your `printer.cfg` stays untouched until you verify and confirm the result.

| KlipperScreen (`More → Chopper`) | Resonance scan and selected peak |
| --- | --- |
| [![KlipperScreen Chopper panel showing tuned registers and vibration reduction](docs/images/panel-main.png)](docs/images/panel-main.png) | [![Speed scan report showing vibration peaks by belt speed](docs/images/report-speed.png)](docs/images/report-speed.png) |

*Screenshots come from the [deterministic CoreXY simulator](docs/IMAGES.md). Select any image to enlarge it.*

## Why measure on the printer

Motor datasheets do not describe belt tension, gantry resonances, or power-supply ripple on your machine. Chopper Autotune measures vibration directly on the printhead and checks candidate registers at real speeds before you save anything.

| Approach | How registers are chosen | Time and effort | Safety and verification |
| --- | --- | --- | --- |
| [`klipper_tmc_autotune`](docs/SETUP.md#with-klipper_tmc_autotune) | ❌ **No printer measurement**<br>Calculated from a static motor datasheet table | ✅ **Zero effort**<br>Runs automatically on every Klipper start | ❌ **No printer feedback**<br>Ignores frame resonance, belt tension, and supply voltage |
| Full CSV grid sweep | ✅ **Measured on printer**<br>Accelerometer sweep across ~7000 combinations | ❌ **Slow and manual**<br>~2 hours of motion plus manual plot inspection | ❌ **Whine and click risk**<br>No automatic penalty or multi-speed check |
| **Chopper Autotune** | ✅ **Measured on printer**<br>Multi-start descent on live accelerometer stream | ✅ **Fast and automatic**<br>~20–30 minutes from touchscreen or console | ✅ **Verified before saving**<br>Filters clicks and whine, runs 4 paired rounds, checks speeds in `Verify`, and supports 1-step rollback |

<a name="prerequisites"></a>

## Supported hardware

Chopper Autotune works with your existing Klipper resonance setup and installs its dependencies into an isolated `.venv` without modifying `klippy-env`.

- **Firmware and host:** One instance of Klipper `v0.13+` or Kalico `v2026.08.00+`, Moonraker, Python `3.9+`, Git, and configuration in `~/printer_data/config`.
- **TMC drivers:** `TMC2209`, `TMC2240`, `TMC5160`, `TMC2130`, `TMC2208`, and `TMC2660` (`Verify` and `Repeatability` are unavailable when X or Y uses `TMC2660`).
- **Toolhead accelerometer:** A [rigidly mounted](docs/SETUP.md#prerequisites) `ADXL345`, `LIS2DW`, `LIS3DH`, `MPU-9250`, `ICM-20948`, `BMI160`, `Beacon RevH`, or onboard USB/CAN sensor (`EBB36/42`, `SB2209`, `KUSBA`). `ACCELEROMETER_QUERY` must return data and `MEASURE_AXES_NOISE` should stay around `100` or lower.
- **Kinematics:** `CoreXY`, `Cartesian`, Kalico `limited_*`, and dual-motor [AWD axes](docs/AWD.md). `CoreXZ` is not supported.

## Install

Run one command over SSH as the printer user while the printer is idle (a paused print still counts as busy):

```sh
curl -fsSL https://raw.githubusercontent.com/anton-vinogradov/chopper-autotune/main/scripts/get.sh | bash
```

The installer builds `~/chopper-autotune/.venv` and wires the Klipper macros, **KlipperScreen** panel, and **Mainsail / Fluidd** Update Manager. It runs host checks and asks before restarting active services, when the integration takes effect. Add ` -s -- --no-restart` after `bash` to restart manually later, or see [setup troubleshooting](docs/SETUP.md#repair-an-interrupted-setup) if a check stops.

<a name="check-before-installing"></a>

<details>
<summary>Manual git clone, pre-install check without changes, updates, KIAUH v6, and removal</summary>

- **Install from a git clone:**
  ```sh
  git clone https://github.com/anton-vinogradov/chopper-autotune.git ~/chopper-autotune && bash ~/chopper-autotune/install.sh
  ```
- **Read-only check before installing:** Clone the repository first. Then inspect your printer over SSH without editing files or moving motors:
  ```sh
  python3 ~/chopper-autotune/check.py
  ```
  See [how to read the diagnostic report](docs/CHECK.md). `No saved runs found` is normal before your first run.
- **Update an existing installation:** Run `bash ~/chopper-autotune/scripts/get.sh` over SSH (or re-run the `curl | bash` command above). After updating through [Moonraker Update Manager](docs/SETUP.md#updates) in Mainsail or Fluidd, run `bash ~/chopper-autotune/install.sh` once while idle. Older clones without `scripts/get.sh` can update via the `curl | bash` command or Moonraker.
- **KIAUH v6 menu extension:** Follow [`contrib/kiauh/README.md`](contrib/kiauh/README.md) in a separate KIAUH v6 checkout.
- **Uninstall:** Run `bash ~/chopper-autotune/uninstall.sh` while idle. Saved datasets and config backups stay in `~/printer_data/config/chopper-autotune/`.

</details>

## Usage

> [!IMPORTANT]
> Wait 10 seconds after Klipper starts before running any Chopper command. If you see a `Clash` warning, [fix conflicting macro names](docs/SETUP.md#macro-name-conflicts) first. Clear the bed, keep X/Y offsets at zero, home with `G28`, and stay nearby. `Tune` and `Verify` test registers in memory without editing `printer.cfg`. **Stop** / `CHOPPER_STOP` restores settings and parks; use Emergency Stop for immediate danger.

<a name="review"></a>
<a name="check-the-result-before-saving"></a>

### Tune, verify, and save in 4 steps

| Step | KlipperScreen (`More → Chopper`) | Mainsail / Fluidd Console |
| --- | --- | --- |
| **1. Preview** | Tap **Tune** to inspect the confirmation prompt before motion starts. | Run `CHOPPER_TUNE DRY_RUN=1` to inspect travel and time estimates without moving (`MOTOR=A` or `MOTOR=B` selects one motor). |
| **2. Measure** | Confirm **Tune** to scan resonance speeds and search registers on motors A and B. | Run `CHOPPER_TUNE` (**starts motion immediately**). Check progress anytime with `CHOPPER_STATUS`. |
| **3. Verify** | Open **Results**, then tap **Verify A** and **Verify B** to compare against your settings across speeds. | Run [`CHOPPER_VERIFY MOTOR=A`](docs/COMMANDS.md#chopper_verify) (add `SPEEDS=25,50` if needed), send the printed command with `REVIEW=…` to start motion, and repeat for `MOTOR=B`. |
| **4. Save or roll back** | Tap **Save AB** (backs up config and restarts Klipper), or **Keep settings** to leave `printer.cfg` unchanged. | Run the printed [`CHOPPER_SAVE`](docs/COMMANDS.md#chopper_save) command with its exact `MOTOR` and `REVIEW` code (`DRY_RUN=1` previews; saving restarts Klipper). Undo via **Restore → Backup** or [`CHOPPER_RESTORE BACKUP=1`](docs/COMMANDS.md#chopper_restore). |

When `Tune` finishes, check the `vs yours` summary in **Results** or in the Klipper console:

```text
Chopper: A 1/4/5/0 at 96 mm/s only, 1.1 A. Vibration vs yours (Klipper defaults) -41.7% (4/4).
Chopper:   Mean vs yours by direction: forward -42.0%, reverse -41.4%.
Chopper: Preview multi-speed check: CHOPPER_VERIFY MOTOR=A
Chopper: Save reviewed settings:    CHOPPER_SAVE MOTOR=AB REVIEW=97afb399df35fb14
```

Negative percentages mean lower vibration. Check `forward` and `reverse` separately. Keep your settings if either direction worsens at a speed you use, or if `Tune` says `unchanged`.

| Results after Tune and Verify | Register landscape in `report.html` |
| --- | --- |
| [![Results screen showing Verify verdicts and Save AB button](docs/images/panel-results.png)](docs/images/panel-results.png) | [![Heatmap of median vibration across TBL and TOFF registers](docs/images/report-registers.png)](docs/images/report-registers.png) |

Run [`CHOPPER_ANALYZE MOTOR=A`](docs/COMMANDS.md#chopper_analyze) to generate an interactive HTML report from a saved dataset. Download `report.html` in Mainsail or Fluidd from `config/chopper-autotune/datasets/`.

> [!NOTE]
> **Sound and print quality:** The accelerometer measures mechanical vibration up to ~1.6 kHz, while audible whine sits higher. After saving, run `G28` and compare motor sound with **Show** (`CHOPPER_DEMO MOTOR=AB ROUNDS=2 REPEATS=2`). Print the same test G-code at the same motor current to compare surfaces. If a motor whines, re-run with [`SKIP_AUDIBLE=1` or a higher `AUDIBLE_KHZ`](docs/COMMANDS.md#chopper_tune). Preview multi-save rollback via **Restore → Undo all** or `CHOPPER_RESTORE ALL=1`.

<a name="advanced-tools"></a>

## Advanced tools

Open **Advanced** on KlipperScreen or run the corresponding macros from the console for full mechanical diagnostics.

[<img src="docs/images/panel-advanced.png" alt="KlipperScreen Advanced menu showing Belts, Current, Extruder, Envelope, and Map" width="430">](docs/images/panel-advanced.png)

| Tool | Macro / Command | Purpose |
| --- | --- | --- |
| **Belts** | [`CHOPPER_BELTS`](docs/COMMANDS.md#chopper_belts) | Measure and compare belt pluck frequencies on motors A and B. |
| **Current** | [`CHOPPER_CURRENT`](docs/COMMANDS.md#chopper_current) | Find minimum skip-free `run_current` between physical X/Y endstops before tuning registers. |
| **Extruder** | [`CHOPPER_EXTRUDER`](docs/COMMANDS.md#chopper_extruder) | Heat the hotend to 200 °C, move loaded filament back and forth, and tune extruder registers. Stay nearby and confirm the heater turns off. |
| **Envelope** | [`CHOPPER_ENVELOPE`](docs/COMMANDS.md#chopper_envelope) | Stress-test maximum speed and acceleration headroom against physical endstops. |
| **Map** | [`CHOPPER_MAP`](docs/COMMANDS.md#chopper_map) | Map quiet and resonant belt speeds on motor A or B with your loaded registers. |
| **Check** | [`check.py --offline`](docs/CHECK.md) | Audit saved runs over SSH and build a shareable `--report` bundle. |

<details>
<summary>Special printer setups, troubleshooting, and thermal stops</summary>

- **Two motors on one axis (AWD):** `Tune` and `Find Speed` drive paired motors together. `Verify` requires a single motor on the tested axis. See [AWD setup](docs/AWD.md).
- **Using `klipper_tmc_autotune`:** `klipper_tmc_autotune` overwrites chopper registers on every Klipper start, so `Verify` and `Save` are blocked on motors it controls. Follow [how to migrate or coexist](docs/SETUP.md#with-klipper_tmc_autotune).
- **Custom `G28`, offsets, and repeatability:** Review [custom homing macros and driver temperature guards](docs/SETUP.md#homing-and-driver-temperature) and [X/Y offset rules](docs/COMMANDS.md#chopper_demo). If readings scatter across rounds, test one speed with [`CHOPPER_REPEATABILITY`](docs/COMMANDS.md#chopper_repeatability).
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
| [Tuning workflow](docs/WORKFLOW.md) | Recommended tuning order (`Belts → Current → Tune → Extruder → Input Shaper`), [KlipperScreen controls](docs/WORKFLOW.md#from-the-touchscreen--klipperscreen), [manual step-by-step tuning](docs/WORKFLOW.md#the-manual-way--step-by-step), [slow Mainsail startup](docs/WORKFLOW.md#if-mainsail-is-slow-to-start), and [raw samples](docs/WORKFLOW.md#which-runs-keep-raw-samples) |
| [Command reference](docs/COMMANDS.md) | Every `CHOPPER_*` macro, parameter defaults, [`CHOPPER_STOP`](docs/COMMANDS.md#chopper_stop), and [`CHOPPER_RESTORE`](docs/COMMANDS.md#chopper_restore) |
| [Printer setup & special rigs](docs/SETUP.md) | [Macro name conflicts](docs/SETUP.md#macro-name-conflicts), [`klipper_tmc_autotune` migration](docs/SETUP.md#with-klipper_tmc_autotune), [AWD dual-motor axes](docs/AWD.md), and [diagnostics (`check.py`)](docs/CHECK.md) |
| [Method & experiments](docs/METHOD.md) | [Search algorithm and scoring](docs/METHOD.md), [driver datasheets](docs/METHOD.md#datasheets), [CoreXY benchmark data](docs/SCIENCE.md), and [research chronicle](docs/CHRONICLE.md) |

## License

[MIT](LICENSE.TXT)
