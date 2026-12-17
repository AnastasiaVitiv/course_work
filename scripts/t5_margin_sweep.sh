#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
MARGINS=("$@")
if [ ${#MARGINS[@]} -eq 0 ]; then
    MARGINS=(0.6 0.7 0.8)
fi
setup_env
FAILED=()
for m in "${MARGINS[@]}"; do
    echo "===== T5: safety_margin = $m ====="
    start_sim --fresh || exit 1
    run_mission T5 "$m" || FAILED+=("$m")
done
stop_sim
echo "===== T5 finished: ${#MARGINS[@]} runs, failed: ${FAILED[*]:-none} ====="
[ ${#FAILED[@]} -eq 0 ]
