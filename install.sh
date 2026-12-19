#!/bin/bash
# Install chopper-autotune on the printer host. The Python environment is built and
# checked first; the Klipper/Moonraker config is touched only after that succeeded,
# so a failed install never leaves macros that have nothing to run.
set -e
cfg_name=chopper_autotune.cfg
repo_path=$(dirname "$(realpath "$0")")
config_dir=~/printer_data/config
printer_cfg=$config_dir/printer.cfg
venv=$repo_path/.venv

fail() {
    echo "ERROR: $*"
    echo "install.sh stopped: this run did not change your Klipper config."
    exit 1
}

if [ "$(id -u)" = "0" ]; then
    echo "Script must run from non-root !!!"
    exit 1
fi

[ -d "$config_dir" ] || fail "$config_dir not found: chopper-autotune supports one Klipper instance with its config in ~/printer_data/config"
setup=$repo_path/chopper_autotune/host_setup.py
python3 "$setup" check || fail "Check the installation paths above."

# numpy wheels for 32-bit Raspberry Pi OS (piwheels) link against OpenBLAS, 64-bit
# wheels carry their own. A failed apt step is not fatal: pip may still succeed.
if command -v apt-get > /dev/null; then
    sudo apt-get update || echo "WARNING: apt-get update failed, continuing"
    sudo apt-get install -y python3-venv libopenblas-dev \
        || echo "WARNING: could not install python3-venv libopenblas-dev, continuing"
fi

python3 -m venv --system-site-packages "$venv" \
    || fail "python3 -m venv failed (on Debian or Raspberry Pi OS: sudo apt-get install python3-venv)"
"$venv/bin/pip" install -q --upgrade pip setuptools || fail "pip could not upgrade itself (no network?)"
"$venv/bin/pip" install -e "$repo_path" || fail "pip could not install chopper-autotune (see the error above)"
# from / so the check sees the installed package, not the source tree in the cwd
(cd / && "$venv/bin/python" -c 'import numpy, plotly, chopper_autotune.cli') \
    || fail "the Python environment in $venv does not work (see the error above)"
[ -x "$venv/bin/chopper-autotune" ] || fail "$venv/bin/chopper-autotune was not created"
echo "Python environment ready in $venv"

"$venv/bin/python" "$setup" install

# Klipper keeps the definition it reads last, without a word: another tool that
# defines one of our macro or shell command names replaces ours, or ours replaces its
# one (#132). -R follows the symlinks tools put into the config folder; backups are
# skipped, Klipper does not read them; any letter case counts, since a macro name in
# another case stops Klipper from starting instead.
names=$(sed -n 's/^\[gcode_macro \(CHOPPER_[A-Z_]*\)\]$/\1/p' "$repo_path/$cfg_name" | paste -sd'|' -)
conflicts=$(grep -RniE --include='*.cfg' --exclude="$cfg_name" \
    --exclude='printer-[0-9]*.cfg' --exclude='*.chopper-backup.cfg' \
    "^\[(gcode_macro|gcode_shell_command)[[:space:]]+($names)[[:space:]]*\]" "$config_dir" 2>/dev/null || true)
if [ -n "$conflicts" ]; then
    echo "WARNING: other config files define chopper-autotune macro or shell command names:"
    echo "$conflicts"
    echo "If Klipper reads both, it keeps one definition per name, and one of the two tools will not run."
    echo "Resolve conflicts before using any macro, even a dry run. See docs/SETUP.md#macro-name-conflicts."
fi
if [ ! -f "$printer_cfg" ]; then
    echo "If your main config does not already load $cfg_name, add [include $cfg_name] at the top."
fi
echo "After restarting Klipper, wait ten seconds and check for macro conflicts before running any command."
echo "Check custom includes too. See docs/SETUP.md#macro-name-conflicts and the quick start in README.md."
