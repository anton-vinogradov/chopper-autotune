#!/bin/bash
# Keep the preview in the console. A confirmed run needs Klipper's G-code queue.
here=$(dirname "$(realpath "$0")")
shopt -s nocasematch
for arg in "$@"; do
    case $arg in
        REVIEW=*|--review|--review=*) exec "$here/run.sh" verify "$@" ;;
    esac
done
exec "$here/run.sh" --sync verify "$@"
