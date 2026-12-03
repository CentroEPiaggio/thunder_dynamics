# Shared by build.bash, run.bash, attach.bash, stop.bash, install.sh (sourced, not executed).
# install.sh copies IMAGE and CMD_NAME into the generated command: re-run it if they change.
PROJ=thunder_dynamics; IMAGE=thunder_dynamics:latest; CMD_NAME=thunder
NAME_TERMINAL=${PROJ}_dev; NAME_CODE=${PROJ}_code
DOCKER_DIR=$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")           # works through symlinks
ROOT_DIR=$(dirname "$DOCKER_DIR")
export WS_DIR=${WS_DIR:-$ROOT_DIR}                                    # caller may override WS_DIR
export MYUID=$(id -u) MYGID=$(id -g)
YELLOW='\e[33m'; RED='\e[31m'; RESET='\e[0m'
# -h/--help: print the comment block at the top of the script given ($0).
print_help() { awk 'NR > 1 && /^#/ { sub(/^# ?/, ""); print; next } NR > 1 { exit }' "$1"; }
warn()  { echo -e "${YELLOW}warning: $1${RESET}" >&2; }
error() { echo -e "${RED}error: $1${RESET}" >&2; exit 1; }
running() { [ "$(docker inspect -f '{{.State.Running}}' "$1" 2>/dev/null)" = true ]; }
exists()  { docker inspect "$1" >/dev/null 2>&1; }
image_exists() { docker image inspect "$IMAGE" >/dev/null 2>&1; }
# decided once at source time: inside $(...) stdout is a pipe, so a function would always answer "no terminal"
if [ -t 0 ] && [ -t 1 ]; then TTY_FLAGS=-it; else TTY_FLAGS=-i; fi
dc() {   # compose with the project's file
    docker compose --project-name "$PROJ" --project-directory "$DOCKER_DIR" -f "$DOCKER_DIR/docker-compose.yml" "$@"
}
