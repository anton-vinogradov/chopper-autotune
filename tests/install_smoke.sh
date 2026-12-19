#!/bin/bash
# CI smoke test of install.sh in a clean Debian container, run as root: installs as a
# normal user against fake Klipper/Moonraker directories. A failed install must
# leave the config untouched; a good one must give a working environment, wired
# config and a clean git tree (Moonraker refuses to update a modified repo).
set -euo pipefail
[ "${CHOPPER_SMOKE_THROWAWAY:-}" = 1 ] || {
    echo "ERROR: this test wipes /home/pi and edits sudoers: run it only in a throwaway container (CI sets CHOPPER_SMOKE_THROWAWAY=1)" >&2
    exit 1
}
src=$(realpath "$(dirname "$0")/..")
cd /                    # no check may import the package from the source tree

apt-get update
apt-get install -y --no-install-recommends sudo git python3 ca-certificates
id pi > /dev/null 2>&1 || useradd -m pi
echo 'pi ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/pi
# no init system in a container: the restarts only have to succeed
printf '#!/bin/sh\necho "service $*"\n' > /usr/local/sbin/service
chmod +x /usr/local/sbin/service

home=/home/pi
repo=$home/chopper-autotune
config=$home/printer_data/config
rm -rf "$repo" "$home/klipper" "$home/printer_data"
cp -a "$src" "$repo"
rm -rf "$repo/.venv" "$repo/tests/.klipper-src"
mkdir -p "$home/klipper/klippy/extras" "$config"
printf '[printer]\nkinematics: corexy\n' > "$config/printer.cfg"
printf '[server]\nhost: 0.0.0.0\n' > "$config/moonraker.conf"
chown -R pi:pi "$home"
as_pi() { sudo -u pi -H env "$@"; }

echo "=== 1. no package index: install.sh must fail and leave the config alone"
before=$(sha256sum "$config/printer.cfg" "$config/moonraker.conf")
if as_pi PIP_INDEX_URL=http://127.0.0.1:9/simple PIP_RETRIES=0 PIP_TIMEOUT=2 \
        bash "$repo/install.sh" > /tmp/fail.log 2>&1; then
    cat /tmp/fail.log
    echo "FAIL: install.sh succeeded without a package index"
    exit 1
fi
tail -n 5 /tmp/fail.log
grep -q '^install.sh stopped: ' /tmp/fail.log \
    || { cat /tmp/fail.log; echo "FAIL: install.sh did not stop through its own error path"; exit 1; }
[ "$before" = "$(sha256sum "$config/printer.cfg" "$config/moonraker.conf")" ] \
    || { echo "FAIL: config changed by a failed install"; exit 1; }
[ ! -e "$config/chopper_autotune.cfg" ] || { echo "FAIL: cfg linked by a failed install"; exit 1; }

echo "=== 2. normal install, next to another tuner and an older install of ours"
# another tuner links its cfg into the config folder, as chopper-resonance-tuner does (#132)
mkdir -p "$home/other-tuner"
printf '[gcode_macro CHOPPER_TUNE]\ngcode:\n    _chop_workflow\n' > "$home/other-tuner/chopper_tune.cfg"
ln -s "$home/other-tuner/chopper_tune.cfg" "$config/chopper_tune.cfg"
# older installs generated [force_move] in a file of its own
printf '[force_move]\nenable_force_move: True\n' > "$config/chopper_force_move.cfg"
sed -i '1i\[include chopper_force_move.cfg]' "$config/printer.cfg"
chown -R pi:pi "$home"
install_out=$(as_pi bash "$repo/install.sh" 2>&1) || { echo "$install_out"; echo "FAIL: install.sh failed"; exit 1; }
echo "$install_out" | tail -n 8
grep -q "^WARNING: other config files define chopper-autotune macro or shell command names" <<< "$install_out" \
    || { echo "FAIL: no warning about the other tuner's CHOPPER_TUNE"; exit 1; }
grep -q "chopper_tune.cfg:1:\[gcode_macro CHOPPER_TUNE\]" <<< "$install_out" \
    || { echo "FAIL: the warning does not name the other tuner's file"; exit 1; }
if grep -q 'try CHOPPER_TUNE' <<< "$install_out"; then
    echo "FAIL: suggested a macro that another tuner may replace"
    exit 1
fi
as_pi "$repo/.venv/bin/python" -c 'import numpy, plotly, chopper_autotune.cli, chopper_autotune.repeatability'
as_pi "$repo/repeatability.sh" --help | grep -- '--speed'
grep -qx '\[include chopper_autotune.cfg\]' "$config/printer.cfg"
! grep -q 'chopper_force_move' "$config/printer.cfg" || { echo "FAIL: old [force_move] include left"; exit 1; }
[ ! -e "$config/chopper_force_move.cfg" ] || { echo "FAIL: old [force_move] file left"; exit 1; }
grep -qx '\[update_manager chopper-autotune\]' "$config/moonraker.conf"
[ -L "$config/chopper_autotune.cfg" ]
[ -f "$home/klipper/klippy/extras/gcode_shell_command.py" ]
dirty=$(as_pi git -C "$repo" status --porcelain)
[ -z "$dirty" ] || { echo "FAIL: install left the repo modified: $dirty"; exit 1; }
# no dataset yet: the installed program must answer, not crash or say "not installed"
status_out=$(as_pi bash "$repo/status.sh" 2>&1 || true)
grep -q 'no datasets found' <<< "$status_out" \
    || { echo "FAIL: status did not run the installed program: $status_out"; exit 1; }

echo "=== 3. a second run changes nothing, and keeps an old [force_move] file still included"
# the old installer told a user without printer.cfg to include it in their main file
printf '[force_move]\nenable_force_move: True\n' > "$config/chopper_force_move.cfg"
printf '[include chopper_force_move.cfg]\n' > "$config/main.cfg"
chown pi:pi "$config/chopper_force_move.cfg" "$config/main.cfg"
mv "$config/chopper_tune.cfg" "$config/chopper_tune.conf"
printf '[include chopper_tune.conf]\n' >> "$config/printer.cfg"
install_out=$(as_pi bash "$repo/install.sh" 2>&1) || { echo "$install_out"; exit 1; }
grep -q 'wait ten seconds' <<< "$install_out"
! grep -q 'try CHOPPER_TUNE' <<< "$install_out" || { echo "FAIL: skipped custom include"; exit 1; }
[ -e "$config/chopper_force_move.cfg" ] || { echo "FAIL: removed a [force_move] file main.cfg includes"; exit 1; }
[ "$(grep -cx '\[include chopper_autotune.cfg\]' "$config/printer.cfg")" = 1 ]
[ "$(grep -cx '\[update_manager chopper-autotune\]' "$config/moonraker.conf")" = 1 ]
printf '[another_service]\nkey: keep\n' >> "$config/moonraker.conf"
as_pi bash "$repo/uninstall.sh"
as_pi bash "$repo/uninstall.sh"
grep -qx 'key: keep' "$config/moonraker.conf"
grep -qx 'kinematics: corexy' "$config/printer.cfg"
[ ! -L "$config/chopper_autotune.cfg" ]
[ -f "$config/chopper_force_move.cfg" ]
[ -f "$home/klipper/klippy/extras/gcode_shell_command.py" ]
[ -d "$config/chopper-autotune/datasets" ]

echo "install smoke test passed: $(grep ^PRETTY_NAME= /etc/os-release) $(uname -m)"
