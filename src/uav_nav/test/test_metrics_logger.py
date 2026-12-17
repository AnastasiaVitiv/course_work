import csv
import math

import pytest

from uav_nav.metrics_logger import MetricsLogger


def make_logger(tmp_path):
    return MetricsLogger(str(tmp_path), "T2_test", {"scenario": "T2", "safety_margin_m": 0.7}, 3)


def test_replans_do_not_change_planned_length(tmp_path):
    log = make_logger(tmp_path)
    log.record_plan([(0, 0), (3, 4)], 10.0, 100, 3, 2, 1)
    log.record_plan([(0, 0), (30, 40)], 20.0, 50, 9, 9, 9, cause="lidar_stop")
    log.record_plan([(0, 0), (30, 40)], 30.0, 50, 9, 9, 9, cause="map_block")
    row = log.summary(60.0, 0.75, True, "")
    log.close()
    assert row["planned_length_m"] == 5.0
    assert row["expanded_cells"] == 200
    assert row["avg_planning_time_ms"] == 20.0
    assert (row["replans_count"], row["replans_lidar_stop"], row["replans_map_block"]) == (2, 1, 1)
    assert (row["cardinal_steps"], row["diagonal_steps"], row["turns_count"]) == (3, 2, 1)


def test_actual_distance_is_summed_from_odometry(tmp_path):
    log = make_logger(tmp_path)
    for x, y in [(0, 0), (3, 4), (3, 0)]:
        log.record_odometry(x, y)
    assert log.summary(1.0, 1.0, True, "")["actual_distance_m"] == 9.0
    log.close()


def test_waypoint_errors_and_missing_waypoint(tmp_path):
    log = make_logger(tmp_path)
    log.record_waypoint(0, 0.1)
    log.record_waypoint(1, 0.19)
    row = log.summary(1.0, math.inf, False, "No path to WP#3")
    log.close()
    assert row["waypoints_reached"] == 2
    assert row["avg_waypoint_error_m"] == pytest.approx(0.145)
    assert row["max_waypoint_error_m"] == 0.19
    assert (row["wp1_error_m"], row["wp3_error_m"]) == (0.1, "")
    assert row["min_lidar_distance_m"] == -1.0
    assert (row["success"], row["failure_reason"]) == ("Ні", "No path to WP#3")


def test_csv_is_written(tmp_path):
    log = make_logger(tmp_path)
    log.save(12.5, 0.8, True, "")
    log.close()
    with open(tmp_path / "experiment_T2_test.csv", encoding="utf-8") as f:
        row = next(csv.DictReader(f))
    assert row["scenario"] == "T2" and row["success"] == "Так"
    assert (tmp_path / "events_T2_test.jsonl").exists()
