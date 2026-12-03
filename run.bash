#!/bin/bash
# Usage: ./run.bash [-p|-r] [service] [-- command...]
#
# Starts a container from the image thunder_dynamics:latest (build it with ./build.bash) with the
# workspace mounted at /workspace/<folder name>, and opens a shell (or runs the command after --).
#
# Options:
#   (none)        throw-away container, removed on exit
#   -p            permanent container thunder_dynamics_dev: created if missing, reused otherwise;
#                 it keeps running after exit (stop it with ./stop.bash)
#   -r            recreate thunder_dynamics_dev (implies -p), e.g. after ./build.bash
#   service       compose service (default: dev); -p/-r only work with dev
#   -- command    run the command instead of a shell (e.g. ./run.bash -- thunder plugin list)
#   -h, --help    show this help
#
# Writes docker/.env. Never builds the image and never touches the VS Code container.
source "$(dirname "$(readlink -f "$0")")/docker/utils.bash"

PERMANENT=0; REFRESH=0; SERVICE=
while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help) print_help "$0"; exit 0 ;;
        -p) PERMANENT=1 ;;
        -r) REFRESH=1 ;;
        --) shift; break ;;
        -*) error "unknown option '$1' (see --help)" ;;
        *) [ -n "$SERVICE" ] && error "unexpected argument '$1': put the command after -- (see --help)"
           SERVICE=$1 ;;
    esac
    shift
done
SERVICE=${SERVICE:-dev}
if [ $REFRESH = 1 ] && [ $PERMANENT = 0 ]; then
    warn "-r implies -p: $NAME_TERMINAL becomes a permanent container"
    PERMANENT=1
fi

image_exists || error "image $IMAGE not found: run ./build.bash first"
"$DOCKER_DIR/env.bash" || exit 1

if [ $PERMANENT = 0 ]; then
    [ "$TTY_FLAGS" = -it ] && NO_TTY=() || NO_TTY=(-T)
    dc run --rm "${NO_TTY[@]}" "$SERVICE" "$@"
    exit $?
fi

[ "$SERVICE" = dev ] || error "-p/-r only work with the service dev (got '$SERVICE')"
if [ $REFRESH = 1 ]; then
    dc --profile permanent up -d --force-recreate dev-permanent || exit 1
else
    dc --profile permanent up -d --no-recreate dev-permanent || exit 1
fi
# warn, never force: old image or changed compose config
[ "$(docker inspect -f '{{.Image}}' "$NAME_TERMINAL")" != "$(docker image inspect -f '{{.Id}}' "$IMAGE")" ] \
    && warn "$NAME_TERMINAL uses an older image: ./run.bash -r to recreate it"
[ "$(docker inspect -f '{{index .Config.Labels "com.docker.compose.config-hash"}}' "$NAME_TERMINAL")" \
    != "$(dc --profile permanent config --hash dev-permanent | awk '{print $2}')" ] \
    && warn "compose config changed: ./run.bash -r to recreate $NAME_TERMINAL"
echo "container: $NAME_TERMINAL" >&2
exec docker exec $TTY_FLAGS "$NAME_TERMINAL" /entrypoint.sh "${@:-bash}"
