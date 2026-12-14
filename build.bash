#!/bin/bash
# Usage: ./build.bash [-h]
#
# Builds the image thunder_dynamics:latest (docker/Dockerfile), including thunder compiled and
# installed from the current sources: this is the version the host command `thunder` runs.
# Writes docker/.env first. Running containers keep the old image: recreate them with
# ./run.bash -r (terminal) or "Rebuild Container" (VS Code).
#
# Options:
#   -h, --help   show this help
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

for arg in "$@"; do
    case "$arg" in
        -h|--help) print_help "$0"; exit 0 ;;
        *) error "unknown option '$arg' (see --help)" ;;
    esac
done

"$DOCKER_DIR/env.bash" || exit 1
dc build dev
