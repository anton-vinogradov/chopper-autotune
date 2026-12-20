#!/bin/bash
set -e
here=$(dirname "$(realpath "$0")")
exec python3 -IB "$here/scripts/installer.py" uninstall "$@"
