#!/bin/bash
set -euo pipefail

BOOTSTRAP_TMP=""
HELP_ONLY=0

cleanup() {
    local rc=$?
    if [ -n "$BOOTSTRAP_TMP" ]; then
        rm -rf "$BOOTSTRAP_TMP"
    fi
    exit "$rc"
}

stop() {
    echo "get.sh stopped: $1" >&2
    exit "$2"
}

parse_flags() {
    local mode=""
    local arg
    HELP_ONLY=0
    for arg in "$@"; do
        case "$arg" in
            --restart|--no-restart)
                if [ -n "$mode" ] && [ "$mode" != "$arg" ]; then
                    stop "argument $arg: not allowed with argument $mode" 2
                fi
                mode="$arg"
                ;;
            -h|--help)
                HELP_ONLY=1
                ;;
            *)
                stop "unrecognized arguments: $arg" 2
                ;;
        esac
    done
}

main() {
    local source_file="${BASH_SOURCE[0]:-}"
    if [ -n "$source_file" ] && [ -f "$source_file" ]; then
        local here
        here=$(dirname "$(realpath "$source_file")")
        if [ -f "$here/installer.py" ]; then
            exec python3 -IB "$here/installer.py" update "$@"
        fi
    fi

    parse_flags "$@"
    command -v git >/dev/null 2>&1 || stop "Install Git first." 1
    command -v python3 >/dev/null 2>&1 || stop "Chopper requires Python 3.9 or newer." 1
    if [ "$HELP_ONLY" -eq 0 ]; then
        [ "$(id -u)" -ne 0 ] || stop "Run as the printer user without sudo." 1
        [ -d "${HOME:?}/printer_data/config" ] || stop "Expected a single printer in ~/printer_data/config." 1
    fi

    local url="https://github.com/anton-vinogradov/chopper-autotune.git"
    BOOTSTRAP_TMP=$(mktemp -d "${TMPDIR:-/tmp}/chopper-get.XXXXXX")
    trap cleanup EXIT

    local checkout="$BOOTSTRAP_TMP/source"
    GIT_TERMINAL_PROMPT=0 git clone --branch main --single-branch --depth 1 --no-tags "$url" "$checkout" </dev/null
    if [ "$(realpath "$(git -C "$checkout" rev-parse --show-toplevel)")" != "$(realpath "$checkout")" ] \
        || [ "$(git -C "$checkout" remote get-url --all origin)" != "$url" ] \
        || [ "$(git -C "$checkout" rev-parse --verify HEAD)" != "$(git -C "$checkout" rev-parse --verify refs/remotes/origin/main)" ] \
        || [ -n "$(git -C "$checkout" status --porcelain --untracked-files=all)" ]; then
        stop "Could not verify the downloaded Chopper main branch." 1
    fi

    python3 -IB "$checkout/scripts/installer.py" update "$@" </dev/null
}

main "$@"
