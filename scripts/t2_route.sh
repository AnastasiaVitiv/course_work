#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
MARGIN="${1:-0.7}"
setup_env
start_sim || exit 1
run_mission T2 "$MARGIN"
