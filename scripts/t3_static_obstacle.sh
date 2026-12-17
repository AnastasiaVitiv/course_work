#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
MARGIN="${1:-0.7}"
shift
SPAWN_ARGS=("$@")
if [ ${#SPAWN_ARGS[@]} -eq 0 ]; then
    SPAWN_ARGS=(--on-route --leg 1)
fi
setup_env
start_sim || exit 1
ros2 run uav_nav obstacle_spawner static "${SPAWN_ARGS[@]}" --safety-margin "$MARGIN" --name T3_static || exit 1
run_mission T3 "$MARGIN"
