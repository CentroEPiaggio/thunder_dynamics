#!/bin/bash
# Usage: ./stop.bash [-c] [-d]
#
# Stops the terminal container thunder_dynamics_dev; background processes in it end too.
#
# Options:
#   -c              the VS Code container thunder_dynamics_code instead
#   -d, --delete    also remove the container (the next ./run.bash -p creates a new one)
#   -h, --help      show this help
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

NAME=$NAME_TERMINAL; DELETE=0
for arg in "$@"; do
    case "$arg" in
        -h|--help) print_help "$0"; exit 0 ;;
        -c) NAME=$NAME_CODE ;;
        -d|--delete) DELETE=1 ;;
        *) error "unknown option '$arg' (see --help)" ;;
    esac
done

exists "$NAME" || error "$NAME does not exist"
docker stop "$NAME" >/dev/null && echo "stopped $NAME"
if [ $DELETE = 1 ]; then
    docker rm "$NAME" >/dev/null && echo "removed $NAME"
fi
