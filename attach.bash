#!/bin/bash
# Usage: ./attach.bash [-t|-c] [-- command...]
#
# Opens a shell (or runs the command after --) in a running container. Never starts anything.
#
# Options:
#   -t            the terminal container thunder_dynamics_dev (./run.bash -p)
#   -c            the VS Code container thunder_dynamics_code
#   (none)        the one that is running; error if both or none are running
#   -- command    run the command instead of a shell (e.g. ./attach.bash -t -- make | tee log)
#   -h, --help    show this help
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

NAME=
while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help) print_help "$0"; exit 0 ;;
        -t) NAME=$NAME_TERMINAL ;;
        -c) NAME=$NAME_CODE ;;
        --) shift; break ;;
        *) error "unknown option '$1' (see --help)" ;;
    esac
    shift
done

if [ -z "$NAME" ]; then
    running "$NAME_TERMINAL" && T=1 || T=0
    running "$NAME_CODE" && C=1 || C=0
    if [ $T = 1 ] && [ $C = 1 ]; then
        error "both $NAME_TERMINAL and $NAME_CODE are running: choose with -t or -c"
    elif [ $T = 1 ]; then NAME=$NAME_TERMINAL
    elif [ $C = 1 ]; then NAME=$NAME_CODE
    else error "no container running: start one with ./run.bash -p or VS Code"
    fi
fi
running "$NAME" || error "$NAME is not running: start it with ./run.bash -p or VS Code"

echo "container: $NAME" >&2
exec docker exec $TTY_FLAGS "$NAME" /entrypoint.sh "${@:-bash}"
