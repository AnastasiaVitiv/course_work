import os
from dataclasses import dataclass


@dataclass
class MissionConfig:
    waypoints_flat: list
    sign_x: float
    sign_y: float

    takeoff_altitude: float
    takeoff_alt_tolerance: float

    heuristic_weight: float
    allow_diagonal: bool
    unknown_cell_cost: float
    nearest_free_radius_m: float
    map_pad_m: float

    safety_margin: float
    max_speed: float
    goal_tolerance: float
    smoothing_mode: str
    turn_threshold_deg: float

    control_rate_hz: float
    kp: float
    min_speed: float
    altitude_gain: float
    max_vertical_speed: float

    repulsion_zone_m: float
    wall_backoff_speed: float
    emergency_stop_distance: float
    stop_sector_half_angle_deg: float
    replan_cooldown_sec: float
    hold_time_sec: float
    lidar_lookahead_m: float

    ready_timeout_sec: float
    data_timeout_sec: float
    map_timeout_sec: float
    service_max_retries: int
    service_timeout_sec: float
    service_retry_interval_sec: float
    takeoff_timeout_sec: float
    landing_timeout_sec: float
    plan_retry_sec: float
    plan_timeout_sec: float
    replan_timeout_sec: float
    segment_timeout_sec: float
    mission_timeout_sec: float

    results_dir: str
    scenario: str
    command_log_period_sec: float

    @property
    def waypoints(self):
        wp = self.waypoints_flat
        return [(wp[i], wp[i + 1]) for i in range(0, len(wp), 2)]

    @property
    def results_path(self):
        return os.path.abspath(os.path.expanduser(self.results_dir))

    @property
    def soft_distance(self):
        return self.safety_margin + self.repulsion_zone_m

    def validate(self):
        if len(self.waypoints_flat) % 2 or len(self.waypoints_flat) < 8:
            raise ValueError("waypoints_flat must contain at least 4 (x, y) pairs")
        if self.safety_margin < 0.3:
            raise ValueError("safety_margin must be >= 0.3 m")
        if not 0.3 <= self.max_speed <= 1.0:
            raise ValueError("max_speed must be within [0.3, 1.0] m/s")
        if not 0.0 < self.emergency_stop_distance < self.safety_margin:
            raise ValueError("emergency_stop_distance must be > 0 and < safety_margin")
