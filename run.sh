#!/bin/bash
# Shared launcher for the CHOPPER_* macros. RUN_SHELL_COMMAND must return at once:
# it holds Klipper's gcode processor, and the tool both drives the axis and streams
# the accelerometer over that same connection (a synchronous run starves the reactor
# and hangs; save/analyze additionally send gcode back through Moonraker).
# Progress goes to the display (M117) and console; full output to the log.
# `run.sh --sync CMD ...` runs in the foreground instead (status, plain analyze, a dry-run save).
# gcode_shell_command ignores exit codes: a failure only reaches the user as a
# printed line, so every failure here prints one.
sync=
if [ "$1" = "--sync" ]; then
    sync=1
    shift
fi
cmd=$1
shift
here=$(dirname "$(realpath "$0")")
bin=$here/.venv/bin/chopper-autotune
if [ ! -x "$bin" ]; then
    echo "ERROR: chopper-autotune is not installed ($bin is missing). Run: bash $here/install.sh"
    exit 1
fi
# A plan can print more than the tail of a log. The foreground must never send
# G-code, since RUN_SHELL_COMMAND holds the queue until the tool exits.
shopt -s nocasematch
review=
for arg in "$@"; do
    case $arg in
        --dry-run|DRY_RUN=1|DRY_RUN=true|DRY_RUN=yes|DRY_RUN=on|DRY_RUN=y) sync=1 ;;
        REVIEW=*|--review|--review=*) review=1 ;;
    esac
done
# Keep the preview in the console. Only a confirmed run needs Klipper's G-code queue.
if [[ ( $cmd == verify || $cmd == repeatability ) && -z $review ]]; then
    sync=1
fi
if [ -n "$sync" ]; then
    CHOPPER_SYNC=1 exec "$bin" "$cmd" "$@"
fi
dir=~/printer_data/config/chopper-autotune
mkdir -p "$dir" || exit 1
stage=$(mktemp "$dir/.launch.XXXXXXXX") || exit 1
# Python renames the open file only after parsing and acquiring the printer.
exec 3>"$stage" || exit 1
CHOPPER_STAGE="$stage" setsid -w "$bin" "$cmd" "$@" >&3 2>&1 3>&- < /dev/null &
pid=$!
exec 3>&-
log=$dir/$cmd.log
deadline=$((SECONDS + 15))
while [ -e "$stage" ] && kill -0 "$pid" 2>/dev/null; do
    if (( SECONDS >= deadline )); then
        # If the rename already won, the command has started. Otherwise removing
        # its staging file makes the rename fail before dispatch.
        if unlink "$stage" 2>/dev/null; then
            kill "$pid" 2>/dev/null
            echo "ERROR: chopper-autotune $cmd did not start in time. Check the installation."
            exit 1
        fi
        break
    fi
    sleep .05
done
if [ ! -e "$stage" ] && kill -0 "$pid" 2>/dev/null; then
    echo "chopper-autotune $cmd started (PID $pid). Progress on the display and console. Log: $log"
    exit 0
fi
wait "$pid"
status=$?
if [ -e "$stage" ]; then
    log=$stage
fi
if [ "$status" -eq 0 ]; then
    echo "chopper-autotune $cmd finished"
else
    echo "ERROR: chopper-autotune $cmd exited with status $status"
    if grep -qE '^(ModuleNotFoundError|ImportError)' "$log"; then
        echo "The Python environment is broken (e.g. after an OS upgrade). Run: bash $here/install.sh"
    fi
fi
tail -n 5 "$log"
if [ "$log" = "$stage" ]; then
    unlink "$stage"
fi
exit "$status"
