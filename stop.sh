#!/bin/bash
# Request a stop. The job still tries to restore the settings and may move to home
# X/Y. CHOPPER_BELTS without SWEEP=1 releases X/Y for manual movement.
# CHOPPER_EXTRUDER asks Klipper to turn the hotend off even if it was on at the
# start. After a failure, check the drivers and hotend target before moving.
#
exec python3 "$(dirname "$(realpath "$0")")/chopper_autotune/jobs.py"
