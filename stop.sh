#!/bin/bash
# Request a stop. The job still tries to restore the settings and may move to home
# X/Y. CHOPPER_BELTS without SWEEP=1 releases X/Y for manual movement.
# CHOPPER_EXTRUDER asks Klipper to turn the hotend off even if it was on at the
# start. After a failure, check the drivers and hotend target before moving.
#
# SIGTERM: the tool's handler turns it into an exit that runs these steps. The [c]
# bracket keeps the pattern from matching this script.
if pkill -TERM -f "[c]hopper-autotune (tune|collect|find-speed|map|belts|demo|verify|current|envelope|extruder)"; then
    echo "chopper-autotune: stop signal sent"
else
    echo "chopper-autotune: nothing to stop"
fi
