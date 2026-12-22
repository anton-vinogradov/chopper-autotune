# Project Rules

Guidelines for maintainers and coding agents working on `chopper-autotune`.

## Versioning and releases

- **Single source of version:** [`chopper_autotune/__init__.py`](chopper_autotune/__init__.py) holds `__version__ = 'X.Y.Z'`. [`pyproject.toml`](pyproject.toml) reads it dynamically, and [`chopper_autotune/check_results.py`](chopper_autotune/check_results.py) requires a strict three-part `X.Y.Z` string.
- **Keep `__version__` unchanged on ordinary PRs:** Moonraker's default `dev` channel and [`scripts/get.sh`](scripts/get.sh) update directly from `main`. Bump `__version__` only for a release milestone, and never set it below an existing `vX.Y.Z` tag.
- **Automatic release from `main`:** bump `__version__` in [`chopper_autotune/__init__.py`](chopper_autotune/__init__.py) and merge the pull request into `main`. After `tests` passes on `main`, [`.github/workflows/release.yml`](.github/workflows/release.yml) and [`scripts/release.py`](scripts/release.py) create tag `vX.Y.Z` and publish the GitHub Release.
- **Custom release notes:** push an annotated tag on `main` (`git tag -a --cleanup=verbatim vX.Y.Z -F notes.md && git push origin refs/tags/vX.Y.Z`) or edit the published GitHub Release.
- **Post-release diagnostics:** [`check.py`](check.py) reports `git describe --tags --long --dirty` against `v<__version__>` through `check_host._version()`. Shared `--report` files identify the exact commit between releases without leaking private tag suffixes.

## Documentation and screenshots

- **Keep English and Russian docs in sync:** user documentation ships in paired files ([`README.md`](README.md) / [`README_RU.md`](README_RU.md) and `docs/*.md` / `docs/*_RU.md`). Update both languages together whenever commands, defaults, limits, or workflows change.
- **Refresh simulated screenshots when UI changes:** if [`klipperscreen/chopper.py`](klipperscreen/chopper.py) or [`chopper_autotune/html_report.py`](chopper_autotune/html_report.py) changes visually, rebuild the five PNGs via [`.github/workflows/images.yml`](.github/workflows/images.yml) per [`docs/IMAGES.md`](docs/IMAGES.md).

## Printer safety and privacy invariants

- **Review before writing config:** measurement commands test settings in driver memory and leave `printer.cfg` untouched until confirmed via `Save` / `REVIEW`. Every exit and abort path restores live driver state and turns off `[extruder]` heating.
- **Preserve custom host configs:** [`chopper_autotune/host_setup.py`](chopper_autotune/host_setup.py) must keep user-customized sections in `moonraker.conf`, `KlipperScreen.conf`, and `gcode_shell_command.py` rather than overwriting them.
- **Keep diagnostic reports private:** [`check.py`](check.py) `--report` exports only allowlisted versions, motor settings, and run summaries. Never include hostnames, file paths, IP addresses, serial numbers, macros, or raw sensor samples.

## Verification and landing changes

- **Single-guarantee regression tests:** add a dedicated test for every bug fix or behavior change. Confirm the test fails before the fix and passes after it.
- **Deterministic logic and tests:** sort tie-breakers, file walks, and set iterations explicitly. Verify order independence in [`tests/test_determinism.py`](tests/test_determinism.py) across CI `PYTHONHASHSEED` values.
- **Shell scripts:** run `shellcheck *.sh scripts/*.sh tests/*.sh` after editing any `.sh` file.
- **Contract test suite:** fetch pinned Klipper, Kalico, and Beacon modules once with `bash tests/fetch_klipper_sources.sh`. Run `CHOPPER_CONTRACT=1 pytest -q tests`, including [`tests/test_reference.py`](tests/test_reference.py), [`tests/test_docs_images.py`](tests/test_docs_images.py), and [`tests/test_release.py`](tests/test_release.py).
- **Single-motor golden references:** [`tests/test_single_motor_scripts.py`](tests/test_single_motor_scripts.py) normalizes `__version__` as `<version>`, so version bumps do not need re-recording. When intentionally changing single-motor G-code or output, commit first, verify `python3 tests/record_single_motor_scripts.py --check $(git merge-base HEAD origin/main)`, then run `python3 tests/record_single_motor_scripts.py HEAD`.
- **Protected `main` branch:** land changes via pull requests after all five jobs in [`.github/workflows/ci.yml`](.github/workflows/ci.yml) pass (`tests 3.9`, `tests 3.13`, and three Debian `install` containers).
