import csv
import json
import math
import os
import time
from datetime import datetime

from uav_nav.planner import path_length


class MetricsLogger:

    def __init__(self, results_dir, run_id, run_info, waypoint_count, command_period_sec=1.0):
        os.makedirs(results_dir, exist_ok=True)
        self.csv_path = os.path.join(results_dir, f"experiment_{run_id}.csv")
        self.events_path = os.path.join(results_dir, f"events_{run_id}.jsonl")
        self.events = open(self.events_path, "a", encoding="utf-8", buffering=1)
        self.run_info = dict(run_info)
        self.waypoint_count = waypoint_count
        self.command_period_sec = command_period_sec
        self.t0 = time.monotonic()
        self.last_command = -math.inf

        self.planned_length = 0.0
        self.distance = 0.0
        self.last_xy = None
        self.planning_ms = []
        self.expanded_cells = 0
        self.replans = {"map_block": 0, "lidar_stop": 0}
        self.cardinal_steps = 0
        self.diagonal_steps = 0
        self.turns = 0
        self.errors = {}

    def event(self, kind, message, **fields):
        if self.events.closed:
            return
        record = {"t": round(time.monotonic() - self.t0, 3), "time": datetime.now().isoformat(timespec="milliseconds"),
                  "kind": kind, "message": message, **fields}
        self.events.write(json.dumps(record, ensure_ascii=False, default=str) + "\n")

    def command(self, name, force=False, **fields):
        now = time.monotonic()
        if force or now - self.last_command >= self.command_period_sec:
            self.last_command = now
            self.event("command", name, **fields)

    def record_odometry(self, x, y):
        if self.last_xy is not None:
            self.distance += math.dist((x, y), self.last_xy)
        self.last_xy = (x, y)

    def record_plan(self, path, planning_ms, expanded_cells, cardinal_steps, diagonal_steps, turns, cause=None):
        self.planning_ms.append(planning_ms)
        self.expanded_cells += expanded_cells
        if cause:
            self.replans[cause] += 1
            return
        self.planned_length += path_length(path)
        self.cardinal_steps += cardinal_steps
        self.diagonal_steps += diagonal_steps
        self.turns += turns

    def record_waypoint(self, index, error):
        self.errors[index] = error

    def summary(self, duration_sec, min_lidar, success, reason):
        errors = list(self.errors.values())
        row = dict(self.run_info)
        row.update({
            "planned_length_m": round(self.planned_length, 3),
            "actual_distance_m": round(self.distance, 3),
            "plans_count": len(self.planning_ms),
            "avg_planning_time_ms": round(sum(self.planning_ms) / max(len(self.planning_ms), 1), 3),
            "max_planning_time_ms": round(max(self.planning_ms, default=0.0), 3),
            "expanded_cells": self.expanded_cells,
            "replans_count": sum(self.replans.values()),
            "replans_map_block": self.replans["map_block"],
            "replans_lidar_stop": self.replans["lidar_stop"],
            "cardinal_steps": self.cardinal_steps,
            "diagonal_steps": self.diagonal_steps,
            "turns_count": self.turns,
            "mission_duration_sec": round(duration_sec, 2),
            "min_lidar_distance_m": round(min_lidar, 3) if math.isfinite(min_lidar) else -1.0,
            "waypoints_reached": len(errors),
            "avg_waypoint_error_m": round(sum(errors) / max(len(errors), 1), 4),
            "max_waypoint_error_m": round(max(errors, default=0.0), 4),
        })
        for i in range(self.waypoint_count):
            row[f"wp{i + 1}_error_m"] = round(self.errors[i], 4) if i in self.errors else ""
        row["success"] = "Так" if success else "Ні"
        row["failure_reason"] = reason
        return row

    def save(self, duration_sec, min_lidar, success, reason):
        row = self.summary(duration_sec, min_lidar, success, reason)
        with open(self.csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            writer.writeheader()
            writer.writerow(row)
        return row

    def close(self):
        self.events.close()
