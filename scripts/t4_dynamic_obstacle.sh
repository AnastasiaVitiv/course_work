#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
MARGIN="${1:-0.7}"
shift
SPAWN_ARGS=("$@")
if [ ${#SPAWN_ARGS[@]} -eq 0 ]; then
    SPAWN_ARGS=(--on-path 2.0)
fi
setup_env
start_sim || exit 1
run_with_dynamic T4 "$MARGIN" "${T4_WAIT_SEC:-300}" "${SPAWN_ARGS[@]}"
