import math
import time
from dataclasses import fields
from datetime import datetime
from enum import Enum

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import LaserScan

from uav_nav import interfaces as itf
from uav_nav.ardupilot_interface import ArduPilotInterface
from uav_nav.cell_map import OccupancyGridMap
from uav_nav.config import MissionConfig
from uav_nav.metrics_logger import MetricsLogger
from uav_nav.mission_manager import MissionManager
from uav_nav.path_follower import PathFollower
from uav_nav.planner import WeightedAStarPlanner, path_length
from uav_nav.safety_monitor import SafetyMonitor, path_ahead
from uav_nav.smoother import count_turns, smooth_path


class State(Enum):
    WAITING_FOR_SYSTEM = 0
    SETTING_GUIDED = 1
    ARMING = 2
    TAKING_OFF = 3
    WAITING_TAKEOFF = 4
    PLANNING = 5
    FOLLOWING_PATH = 6
    HOLDING = 7
    REPLANNING = 8
    LANDING = 9
    WAITING_FOR_LANDING = 10
    COMPLETED = 11
    FAILED = 12


MOVING = (State.FOLLOWING_PATH, State.HOLDING, State.REPLANNING)
NAVIGATING = (State.PLANNING,) + MOVING
FLYING = (State.WAITING_TAKEOFF,) + NAVIGATING
ARMED = (State.TAKING_OFF,) + FLYING


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MissionNode(Node):

    def __init__(self):
        super().__init__("mission_node")
        self.cfg = cfg = self.load_config()

        self.planner = WeightedAStarPlanner(cfg.heuristic_weight, cfg.allow_diagonal, cfg.nearest_free_radius_m)
        self.mission = MissionManager(cfg.waypoints, cfg.goal_tolerance, cfg.sign_x, cfg.sign_y)
        self.follower = PathFollower(cfg.max_speed, cfg.goal_tolerance, cfg.kp, cfg.min_speed,
                                     cfg.altitude_gain, cfg.max_vertical_speed)
        self.safety = SafetyMonitor(cfg.emergency_stop_distance, cfg.soft_distance,
                                    cfg.stop_sector_half_angle_deg, cfg.wall_backoff_speed)
        run_id = f"{cfg.scenario}_margin_{cfg.safety_margin:.2f}_{datetime.now():%Y%m%d_%H%M%S}"
        self.metrics = MetricsLogger(cfg.results_path, run_id, self.run_info(), len(cfg.waypoints),
                                     cfg.command_log_period_sec)

        self.timeouts = {"odometry": cfg.data_timeout_sec, "scan": cfg.data_timeout_sec,
                         "tf": cfg.data_timeout_sec, "map": cfg.map_timeout_sec}
        self.last_seen = {}

        now = time.monotonic()
        self.state = State.WAITING_FOR_SYSTEM
        self.state_since = now
        self.created_at = now
        self.takeoff_at = None
        self.segment_at = None
        self.failure_reason = None
        self.finished = False
        self.seen_armed = False
        self.last_wait_log = -math.inf
        self.last_close_log = -math.inf

        self.status = None
        self.odometry = None
        self.grid = None
        self.pose = None
        self.tf_stamp = None

        self.path = []
        self.segment = 0
        self.goal_snapped = False
        self.heading = None
        self.replan_cause = None
        self.hold_since = 0.0
        self.last_plan_at = -math.inf
        self.last_plan_try = -math.inf

        self.create_subscription(Status, itf.STATUS_TOPIC, self.on_status, itf.LATCHED_QOS)
        self.create_subscription(Odometry, itf.ODOMETRY_TOPIC, self.on_odometry, itf.SENSOR_QOS)
        self.create_subscription(LaserScan, itf.SCAN_TOPIC, self.on_scan, itf.SENSOR_QOS)
        self.create_subscription(OccupancyGrid, itf.MAP_TOPIC, self.on_map, itf.LATCHED_QOS)
        self.vel_pub = self.create_publisher(TwistStamped, itf.CMD_VEL_TOPIC, itf.COMMAND_QOS)
        self.path_pub = self.create_publisher(Path, itf.PLANNED_PATH_TOPIC, itf.LATCHED_QOS)
        self.ap = ArduPilotInterface(self, cfg.takeoff_altitude, cfg.service_max_retries,
                                     cfg.service_timeout_sec, cfg.service_retry_interval_sec)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.timer = self.create_timer(1.0 / cfg.control_rate_hz, self.control_loop)

        self.log("info", f"Mission node started: Weighted A* w={cfg.heuristic_weight}, "
                         f"margin {cfg.safety_margin} m, v_max {cfg.max_speed} m/s, tolerance {cfg.goal_tolerance} m, "
                         f"results in {cfg.results_path}")

    def load_config(self):
        values = {}
        for f in fields(MissionConfig):
            value = self.declare_parameter(f.name, descriptor=ParameterDescriptor(dynamic_typing=True)).value
            values[f.name] = [float(v) for v in value] if f.type is list else f.type(value)
        cfg = MissionConfig(**values)
        cfg.validate()
        return cfg

    def run_info(self):
        c = self.cfg
        return {
            "scenario": c.scenario,
            "planner": "weighted_astar",
            "heuristic_weight": c.heuristic_weight,
            "neighbors": 8 if c.allow_diagonal else 4,
            "safety_margin_m": c.safety_margin,
            "max_speed_mps": c.max_speed,
            "goal_tolerance_m": c.goal_tolerance,
            "smoothing_mode": c.smoothing_mode,
            "waypoints": " ".join(f"({dx:g};{dy:g})" for dx, dy in c.waypoints),
        }

    def log(self, kind, message, level=None, **fields):
        level = level or {"error": "error", "warning": "warn"}.get(kind, "info")
        logger = self.get_logger()
        if level == "error":
            logger.error(message)
        elif level == "warn":
            logger.warning(message)
        else:
            logger.info(message)
        self.metrics.event(kind, message, state=self.state.name, **fields)

    def set_state(self, state):
        if state == self.state:
            return
        self.log("state", f"State {self.state.name} -> {state.name}", to_state=state.name)
        self.state = state
        self.state_since = time.monotonic()
        if state != State.FOLLOWING_PATH:
            self.heading = None

    def on_status(self, msg):
        self.status = msg
        if msg.armed and self.state in ARMED:
            self.seen_armed = True

    def on_odometry(self, msg):
        self.odometry = msg
        self.last_seen["odometry"] = time.monotonic()
        if self.state in MOVING:
            self.metrics.record_odometry(msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_map(self, msg):
        now = time.monotonic()
        self.last_seen["map"] = now
        info = msg.info
        self.grid = OccupancyGridMap(msg.data, info.width, info.height, info.resolution,
                                     info.origin.position.x, info.origin.position.y,
                                     self.cfg.safety_margin, self.cfg.unknown_cell_cost)
        if (self.state == State.FOLLOWING_PATH and now - self.last_plan_at >= self.cfg.replan_cooldown_sec
                and self.grid.path_blocked(self.path[max(self.segment - 1, 0):])):
            self.hold_and_replan("map_block")

    def on_scan(self, msg):
        now = time.monotonic()
        self.last_seen["scan"] = now
        self.safety.update_scan(msg.ranges, msg.range_min, msg.range_max, msg.angle_min, msg.angle_increment,
                                in_flight=self.state in NAVIGATING)
        if self.state in NAVIGATING and self.safety.points and now - self.last_close_log >= 1.0:
            distance, angle = min(self.safety.points)
            if distance < self.cfg.safety_margin:
                self.last_close_log = now
                self.log("warning", f"LiDAR {distance:.2f} m is below safety margin {self.cfg.safety_margin} m",
                         distance=round(distance, 3), angle_deg=round(math.degrees(angle), 1), pose=self.pose,
                         waypoint=self.mission.number)
        if self.state == State.FOLLOWING_PATH and (self.safety.obstacle_ahead(self.heading) or self.scan_blocks_path()):
            self.hold_and_replan("lidar_stop")

    def scan_blocks_path(self):
        ahead = path_ahead([self.pose[:2]] + self.path[self.segment:], self.cfg.lidar_lookahead_m)
        new = [p for p in self.safety.world_points(self.pose) if not self.grid.near_obstacle(*p)]
        return self.safety.path_too_close(ahead, new, self.cfg.safety_margin)

    def update_pose(self, now):
        try:
            t = self.tf_buffer.lookup_transform(itf.MAP_FRAME, itf.BASE_FRAME, Time())
        except TransformException:
            return
        if t.header.stamp != self.tf_stamp:
            self.tf_stamp = t.header.stamp
            self.last_seen["tf"] = now
        tr = t.transform
        self.pose = (tr.translation.x, tr.translation.y, yaw_from_quaternion(tr.rotation))

    def stale_data(self, now):
        return [name for name, timeout in self.timeouts.items()
                if now - self.last_seen.get(name, -math.inf) > timeout]

    @property
    def altitude(self):
        return self.odometry.pose.pose.position.z

    def publish_velocity(self, vx, vy, vz, force_log=False):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = float(vx)
        msg.twist.linear.y = float(vy)
        msg.twist.linear.z = float(vz)
        self.vel_pub.publish(msg)
        self.metrics.command("cmd_vel", force=force_log, vx=vx, vy=vy, vz=vz)

    def stop(self):
        self.publish_velocity(0.0, 0.0, 0.0, force_log=True)

    def hold_position(self):
        bx, by = self.safety.repulsion()
        self.publish_velocity(bx, -by, self.follower.altitude_command(self.altitude, self.cfg.takeoff_altitude))

    def publish_path(self, points):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = itf.MAP_FRAME
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = self.cfg.takeoff_altitude
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def cancel_path(self):
        self.path = []
        self.segment = 0
        self.publish_path([])

    def hold_and_replan(self, cause):
        self.stop()
        self.cancel_path()
        self.replan_cause = cause
        self.hold_since = time.monotonic()
        self.log("warning", f"Obstacle on path ({cause}, LiDAR min {self.safety.nearest:.2f} m): "
                            f"holding and replanning to WP#{self.mission.number}")
        self.set_state(State.HOLDING)

    def plan_path(self, cause=None):
        now = time.monotonic()
        if self.grid is None or self.pose is None or now - self.last_plan_try < self.cfg.plan_retry_sec:
            return False
        self.last_plan_try = now
        t0 = time.perf_counter()
        start = (self.pose[0], self.pose[1])
        goal = self.mission.current_target
        self.grid.extend_to_cover([start, goal], self.cfg.map_pad_m)
        self.grid.add_obstacles(p for p in self.safety.world_points(self.pose)
                                if math.dist(p, start) < self.cfg.lidar_lookahead_m)
        result = self.planner.plan(self.grid, start, goal)
        if result is None:
            return False
        path = smooth_path(result.path, self.grid, self.cfg.smoothing_mode)
        if self.grid.path_blocked(path):
            self.log("warning", f"Path to WP#{self.mission.number} rejected: too close to obstacles")
            return False
        if result.goal_snapped:
            self.log("warning", f"WP#{self.mission.number} is inside the safety zone, path ends at nearest free cell")

        self.path = path
        self.segment = 1 if len(path) > 1 else 0
        self.goal_snapped = result.goal_snapped
        self.last_plan_at = time.monotonic()
        self.publish_path(path)
        planning_ms = (time.perf_counter() - t0) * 1000.0

        turns = count_turns(path, self.cfg.turn_threshold_deg)
        self.metrics.record_plan(path, planning_ms, result.expanded_cells, result.cardinal_steps,
                                 result.diagonal_steps, turns, cause)
        tag = f"Re-planned ({cause})" if cause else "Planned"
        self.log("replan" if cause else "plan",
                 f"{tag} path to WP#{self.mission.number}: {len(path)} pts, "
                 f"{result.expanded_cells} expanded, {planning_ms:.1f} ms",
                 waypoint=self.mission.number, cause=cause, start=start, goal=goal, path=path,
                 length_m=round(path_length(path), 3), expanded_cells=result.expanded_cells,
                 planning_ms=round(planning_ms, 2),
                 cardinal_steps=result.cardinal_steps, diagonal_steps=result.diagonal_steps,
                 turns=turns, goal_snapped=result.goal_snapped)
        return True

    def control_loop(self):
        if self.finished:
            return
        now = time.monotonic()
        self.update_pose(now)
        if self.check_failsafes(now):
            return
        handler = {
            State.WAITING_FOR_SYSTEM: self.wait_for_system,
            State.SETTING_GUIDED: lambda t: self.service_step("guided", t, State.ARMING, "GUIDED mode"),
            State.ARMING: lambda t: self.service_step("arm", t, State.TAKING_OFF, "Arming"),
            State.TAKING_OFF: self.take_off,
            State.WAITING_TAKEOFF: self.wait_takeoff,
            State.PLANNING: self.plan_next,
            State.FOLLOWING_PATH: self.follow_path,
            State.HOLDING: self.hold,
            State.REPLANNING: self.replan,
            State.LANDING: self.land,
            State.WAITING_FOR_LANDING: self.wait_landing,
        }[self.state]
        handler(now)

    def check_failsafes(self, now):
        if self.state in ARMED and self.seen_armed and not self.status.armed:
            self.finish(False, f"Unexpected disarm in state {self.state.name}")
            return True
        if self.state not in FLYING:
            return False
        stale = self.stale_data(now)
        if stale:
            self.abort(f"Lost critical data: {', '.join(stale)}")
        elif self.takeoff_at is not None and now - self.takeoff_at > self.cfg.mission_timeout_sec:
            self.abort(f"Mission timeout ({self.cfg.mission_timeout_sec:g} s)")
        elif self.state in NAVIGATING and now - self.segment_at > self.cfg.segment_timeout_sec:
            self.abort(f"Segment timeout at waypoint {self.mission.number}")
        else:
            return False
        return True

    def wait_for_system(self, now):
        missing = self.stale_data(now) + self.ap.missing_services()
        if self.status is None:
            missing.append("status")
        if self.pose is None and "tf" not in missing:
            missing.append("pose")
        if not missing:
            x, y, _ = self.pose
            targets = self.mission.set_home(x, y)
            self.log("info", f"System ready. Home ({x:.2f}, {y:.2f}), targets "
                             f"{[(round(tx, 2), round(ty, 2)) for tx, ty in targets]}")
            self.set_state(State.SETTING_GUIDED)
        elif now - self.created_at > self.cfg.ready_timeout_sec:
            self.finish(False, f"System not ready after {self.cfg.ready_timeout_sec:g} s: missing {missing}")
        elif now - self.last_wait_log >= 5.0:
            self.last_wait_log = now
            self.log("info", f"Waiting for: {', '.join(missing)}")

    def service_step(self, name, now, next_state, description):
        call = self.ap.calls[name]
        attempts = call.attempts
        result = self.ap.call(name, now)
        if call.attempts > attempts:
            self.metrics.command(f"service:{name}", force=True, attempt=call.attempts)
        if result is True:
            self.log("info", f"{description}: accepted")
            self.set_state(next_state)
        elif result is False:
            self.finish(False, f"{description} failed after {call.attempts} attempts ({call.error})")

    def take_off(self, now):
        if self.takeoff_at is None:
            self.takeoff_at = now
        self.service_step("takeoff", now, State.WAITING_TAKEOFF, f"Takeoff to {self.cfg.takeoff_altitude} m")

    def wait_takeoff(self, now):
        if self.altitude >= self.cfg.takeoff_altitude - self.cfg.takeoff_alt_tolerance:
            self.log("info", f"Target altitude reached ({self.altitude:.2f} m)")
            self.segment_at = now
            self.set_state(State.PLANNING)
        elif now - self.state_since > self.cfg.takeoff_timeout_sec:
            self.abort("Takeoff timeout")

    def plan_next(self, now):
        if self.mission.is_complete():
            self.set_state(State.LANDING)
            return
        self.hold_position()
        if self.plan_path():
            self.set_state(State.FOLLOWING_PATH)
        elif now - self.state_since > self.cfg.plan_timeout_sec:
            self.abort(f"No valid path to waypoint {self.mission.number}")

    def hold(self, now):
        self.hold_position()
        if now - self.hold_since >= self.cfg.hold_time_sec:
            self.set_state(State.REPLANNING)

    def replan(self, now):
        self.hold_position()
        if self.plan_path(self.replan_cause):
            self.log("info", f"New path after {self.replan_cause}, resuming mission")
            self.set_state(State.FOLLOWING_PATH)
        elif now - self.hold_since > self.cfg.hold_time_sec + self.cfg.replan_timeout_sec:
            self.abort(f"No safe path to WP#{self.mission.number} within {self.cfg.replan_timeout_sec:g} s "
                       f"after {self.replan_cause}")

    def follow_path(self, now):
        x, y, yaw = self.pose
        target = self.path[self.segment]
        vx, vy, vz, dist = self.follower.compute_velocity(
            (x, y, self.altitude), (target[0], target[1], self.cfg.takeoff_altitude), yaw)
        last = self.segment >= len(self.path) - 1
        if not last and dist <= self.cfg.goal_tolerance:
            self.segment += 1
        elif last and (self.mission.is_reached((x, y)) or (self.goal_snapped and dist <= self.cfg.goal_tolerance)):
            self.stop()
            number, wp = self.mission.number, self.mission.current_target
            err = self.mission.complete_current((x, y))
            self.metrics.record_waypoint(number - 1, err)
            self.log("waypoint", f"Reached WP#{number} ({wp[0]:.2f}, {wp[1]:.2f}), error={err:.3f} m",
                     waypoint=number, target=wp, actual=(x, y), error_m=round(err, 4),
                     within_tolerance=err <= self.cfg.goal_tolerance)
            self.segment_at = now
            self.set_state(State.PLANNING)
        else:
            self.heading = math.atan2(-vy, vx)
            rx, ry = self.safety.repulsion()
            vx, vy = vx + rx, vy - ry
            speed = math.hypot(vx, vy)
            if speed > self.cfg.max_speed:
                vx, vy = vx * self.cfg.max_speed / speed, vy * self.cfg.max_speed / speed
            self.publish_velocity(vx, vy, vz)

    def landed(self):
        return self.status is not None and (not self.status.flying or not self.status.armed)

    def land(self, now):
        if self.landed():
            self.finish_after_landing()
            return
        self.stop()
        self.service_step("land", now, State.WAITING_FOR_LANDING, "LAND mode")

    def wait_landing(self, now):
        if self.landed():
            self.finish_after_landing()
        elif now - self.state_since > self.cfg.landing_timeout_sec:
            self.finish(False, self.failure_reason or "Landing not confirmed within timeout")

    def finish_after_landing(self):
        success = self.failure_reason is None and self.mission.is_complete()
        self.finish(success, self.failure_reason or ("" if success else "Mission not completed"))

    def abort(self, reason):
        self.log("error", f"Aborting mission: {reason}")
        if self.failure_reason is None:
            self.failure_reason = reason
        self.stop()
        self.cancel_path()
        self.set_state(State.LANDING)

    def finish(self, success, reason=""):
        if self.finished:
            return
        self.finished = True
        if not success and self.failure_reason is None:
            self.failure_reason = reason
        duration = time.monotonic() - self.takeoff_at if self.takeoff_at is not None else 0.0
        row = self.metrics.save(duration, self.safety.min_distance, success, reason)
        self.timer.cancel()
        self.set_state(State.COMPLETED if success else State.FAILED)
        message = (f"Mission completed successfully. Metrics saved: {self.metrics.csv_path}" if success
                   else f"Mission failed: {reason}. Metrics saved: {self.metrics.csv_path}")
        self.log("result", message, level="info" if success else "error", **row)
        self.metrics.close()


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    if not node.finished:
        node.finish(False, "Interrupted before mission end")
    exit_code = 0 if node.state == State.COMPLETED else 1
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
