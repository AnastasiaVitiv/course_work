ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RESULTS_DIR="${RESULTS_DIR:-$ROOT/results}"
LOG_DIR="${LOG_DIR:-$ROOT/logs}"
SIM_TIMEOUT_SEC="${SIM_TIMEOUT_SEC:-180}"
SIM_SETTLE_SEC="${SIM_SETTLE_SEC:-20}"
cd "$ROOT" || exit 1

setup_env() {
    source /opt/ros/humble/setup.bash
    source "$HOME/ardu_ws/install/setup.bash"
    if [ ! -f "$ROOT/install/setup.bash" ]; then
        echo "uav_nav is not built: run 'colcon build --packages-select uav_nav' in $ROOT" >&2
        exit 1
    fi
    source "$ROOT/install/setup.bash"
}

stop_sim() {
    "$ROOT/scripts/stop_all.sh" >/dev/null 2>&1
    sleep 3
}

wait_for_sim() {
    local deadline=$((SECONDS + SIM_TIMEOUT_SEC))
    echo "Waiting for ArduPilot status (up to ${SIM_TIMEOUT_SEC} s)..."
    until timeout 5 ros2 topic echo --once --qos-reliability best_effort /ap/v1/status >/dev/null 2>&1; do
        if [ "$SECONDS" -ge "$deadline" ]; then
            echo "Simulator did not start in ${SIM_TIMEOUT_SEC} s, see $SIM_LOG" >&2
            return 1
        fi
        sleep 2
    done
    echo "Simulator is up, letting ArduPilot settle for ${SIM_SETTLE_SEC} s"
    sleep "$SIM_SETTLE_SEC"
}

start_sim() {
    if [ "${KEEP_SIM:-0}" = "1" ] && [ "${1:-}" != "--fresh" ]; then
        echo "KEEP_SIM=1: using the simulator that is already running"
        return 0
    fi
    stop_sim
    mkdir -p "$LOG_DIR"
    SIM_LOG="$LOG_DIR/sim_$(date +%Y%m%d_%H%M%S).log"
    echo "Starting simulator, log: $SIM_LOG"
    setsid "$ROOT/scripts/start_sim.sh" >"$SIM_LOG" 2>&1 < /dev/null &
    wait_for_sim
}

new_marker() {
    mkdir -p "$RESULTS_DIR"
    local marker="$RESULTS_DIR/.run_marker_$$"
    touch "$marker"
    sleep 1
    echo "$marker"
}

launch_mission() {
    local scenario="$1" margin="$2"
    shift 2
    ros2 launch uav_nav navigation.launch.py \
        scenario:="$scenario" safety_margin:="$margin" results_dir:="$RESULTS_DIR" "$@" $MISSION_ARGS
}

report_result() {
    local scenario="$1" marker="$2" csv
    csv="$(find "$RESULTS_DIR" -maxdepth 1 -name "experiment_${scenario}_*.csv" -newer "$marker" -print \
        | sort | tail -n 1)"
    rm -f "$marker"
    if [ -z "$csv" ]; then
        echo "$scenario: no result file was written" >&2
        return 1
    fi
    python3 - "$csv" <<'PY'
import csv
import sys

with open(sys.argv[1], encoding="utf-8") as f:
    row = next(csv.DictReader(f))
keys = ("scenario", "safety_margin_m", "success", "failure_reason", "planned_length_m", "actual_distance_m",
        "mission_duration_sec", "min_lidar_distance_m", "max_waypoint_error_m", "replans_count")
print(f"Result file: {sys.argv[1]}")
for k in keys:
    print(f"  {k:<22} {row.get(k, '')}")
sys.exit(0 if row.get("success") == "Так" else 1)
PY
}

run_mission() {
    local scenario="$1" margin="$2" marker
    shift 2
    marker="$(new_marker)"
    launch_mission "$scenario" "$margin" "$@"
    report_result "$scenario" "$marker"
}

run_with_dynamic() {
    local scenario="$1" margin="$2" wait_sec="$3" marker pid
    shift 3
    marker="$(new_marker)"
    launch_mission "$scenario" "$margin" &
    pid=$!
    trap 'kill -INT "$pid" 2>/dev/null; wait "$pid"' INT TERM
    if ! ros2 run uav_nav obstacle_spawner dynamic "$@" --safety-margin "$margin" \
            --timeout "$wait_sec" --name "${scenario}_dynamic"; then
        echo "WARNING: dynamic obstacle was not spawned, this run is not a valid $scenario" >&2
    fi
    wait "$pid"
    report_result "$scenario" "$marker"
}
