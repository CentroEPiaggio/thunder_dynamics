#!/bin/bash
# Writes docker/.env (read automatically by compose) and creates docker/commandhistory as the host user.
# Run by build.bash, run.bash and VS Code (initializeCommand).
DIR=$(cd "$(dirname "$0")" && pwd); ROOT=$(dirname "$DIR")
mkdir -p "$DIR/commandhistory"
printf 'MYUID=%s\nMYGID=%s\nWS_DIR=%s\nWS_NAME=%s\n' "$(id -u)" "$(id -g)" "$ROOT" "$(basename "$ROOT")" > "$DIR/.env"
