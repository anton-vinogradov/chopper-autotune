#!/bin/bash
set -e
here=$(dirname "$(realpath "$0")")
exec python3 "$here/chopper_autotune/host_setup.py" uninstall
