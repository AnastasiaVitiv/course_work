#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
MARGIN="${1:-0.7}"
STATIC_LEG="${STATIC_LEG:-1}"
DYNAMIC_LEG="${DYNAMIC_LEG:-3}"
DYNAMIC_AT="${DYNAMIC_AT:--6.1 5.6}"
DYNAMIC_TRIGGER="${DYNAMIC_TRIGGER:-3.0}"
setup_env
start_sim || exit 1
ros2 run uav_nav obstacle_spawner static --on-route --leg "$STATIC_LEG" --safety-margin "$MARGIN" \
    --name T6_static || exit 1
run_with_dynamic T6 "$MARGIN" "${T6_WAIT_SEC:-600}" \
    --at $DYNAMIC_AT --trigger-distance "$DYNAMIC_TRIGGER" --leg "$DYNAMIC_LEG"
