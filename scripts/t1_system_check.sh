#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
setup_env
start_sim || exit 1
mkdir -p "$LOG_DIR"
NAV_LOG="$LOG_DIR/t1_navigation_$(date +%Y%m%d_%H%M%S).log"
setsid ros2 launch uav_nav navigation.launch.py start_mission:=false >"$NAV_LOG" 2>&1 < /dev/null &
NAV_PID=$!
trap 'kill -INT -- -"$NAV_PID" 2>/dev/null' EXIT
ros2 run uav_nav system_check --timeout "${T1_TIMEOUT_SEC:-90}" --results-dir "$RESULTS_DIR"
