#!/bin/bash
# Request a stop before config writing starts. The reply stop requested.
# cancels future automatic SAVE=1 uploads and RESTART; it does not by itself
# confirm register recovery. Once the job closes the stop channel to write the
# config or exit, CHOPPER_STOP replies no active measurement. Any upload or
# RESTART already in progress then finishes. While idle, the job restores
# settings and re-homes X/Y. CHOPPER_BELTS without SWEEP=1 switches X/Y off
# when idle so you can move the head by hand. If a print is active or print
# status is unavailable, cleanup skips G28, axis moves and motor disable. It
# checks print state before each restore step and restores only motion
# settings, mesh profile, currents and drivers that the run modified and the
# print has not replaced. If the print already changed parameters or moved,
# cleanup leaves the active print untouched. On a thermal stop, the overheat
# warning keeps priority and reports motors off only after verifying X/Y
# disable while idle. When any modified setting or DUMP_TMC register remains
# unconfirmed, the console names what to check and blocks saving.
# CHOPPER_EXTRUDER asks Klipper to turn the hotend off even if it was on at the
# start. After an unconfirmed restore or shutdown, check the drivers and hotend
# target before moving.
#
exec python3 "$(dirname "$(realpath "$0")")/chopper_autotune/jobs.py"
