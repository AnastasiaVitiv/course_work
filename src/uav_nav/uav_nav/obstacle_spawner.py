import argparse
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path

from uav_nav import interfaces as itf
from uav_nav.cell_map import OccupancyGridMap
from uav_nav.config import MissionConfig
from uav_nav.planner import WeightedAStarPlanner
from uav_nav.safety_monitor import path_ahead, project_on_segment
from uav_nav.smoother import smooth_path

MIN_DRONE_DISTANCE = 1.5
MIN_GOAL_DISTANCE = 1.0
SEARCH_SPAN = 3.0
SEARCH_STEP = 0.25


def read_pose(element):
    pose = element.find("pose")
    if pose is None or not pose.text.strip():
        return 0.0, 0.0, 0.0
    v = [float(t) for t in pose.text.split()]
    yaw = math.radians(v[5]) if pose.get("degrees") == "true" else v[5]
    return v[0], v[1], yaw


def compose(parent, child):
    c, s = math.cos(parent[2]), math.sin(parent[2])
    return parent[0] + child[0] * c - child[1] * s, parent[1] + child[0] * s + child[1] * c, parent[2] + child[2]


def load_walls(sdf_text):
    walls = []
    for model in ET.fromstring(sdf_text).iter("model"):
        for link in model.findall("link"):
            link_pose = compose(read_pose(model), read_pose(link))
            for col in link.findall("collision"):
                size = col.findtext("geometry/box/size")
                if size:
                    sx, sy, _ = (float(t) for t in size.split())
                    walls.append((*compose(link_pose, read_pose(col)), sx, sy))
    return walls


def wall_distance(x, y, walls):
    best = math.inf
    for cx, cy, yaw, sx, sy in walls:
        c, s = math.cos(yaw), math.sin(yaw)
        lx = (x - cx) * c + (y - cy) * s
        ly = -(x - cx) * s + (y - cy) * c
        best = min(best, math.hypot(max(abs(lx) - sx / 2, 0.0), max(abs(ly) - sy / 2, 0.0)))
    return best


def world_grid(walls, inflation_radius, obstacles=(), resolution=0.1, pad=1.0):
    corners = [(cx + ux * sx / 2 * math.cos(yaw) - uy * sy / 2 * math.sin(yaw),
                cy + ux * sx / 2 * math.sin(yaw) + uy * sy / 2 * math.cos(yaw))
               for cx, cy, yaw, sx, sy in walls for ux in (-1, 1) for uy in (-1, 1)]
    xs = [p[0] for p in corners] + [o[0] for o in obstacles] + [0.0]
    ys = [p[1] for p in corners] + [o[1] for o in obstacles] + [0.0]
    x0, y0 = min(xs) - pad, min(ys) - pad
    w = math.ceil((max(xs) + pad - x0) / resolution)
    h = math.ceil((max(ys) + pad - y0) / resolution)
    rows, cols = np.mgrid[0:h, 0:w]
    px = x0 + (cols + 0.5) * resolution
    py = y0 + (rows + 0.5) * resolution
    data = np.zeros((h, w), dtype=np.int16)
    for cx, cy, yaw, sx, sy in walls:
        c, s = math.cos(yaw), math.sin(yaw)
        lx = (px - cx) * c + (py - cy) * s
        ly = -(px - cx) * s + (py - cy) * c
        data[(np.abs(lx) <= sx / 2) & (np.abs(ly) <= sy / 2)] = 100
    for ox, oy, r in obstacles:
        data[np.hypot(px - ox, py - oy) <= r] = 100
    return OccupancyGridMap(data, w, h, resolution, x0, y0, inflation_radius)


def plan_on_world(cfg, walls, start, goal, obstacles=()):
    grid = world_grid(walls, cfg.safety_margin, obstacles)
    planner = WeightedAStarPlanner(cfg.heuristic_weight, cfg.allow_diagonal, cfg.nearest_free_radius_m)
    result = planner.plan(grid, start, goal)
    if result is None or result.goal_snapped:
        return None
    return smooth_path(result.path, grid, cfg.smoothing_mode)


def distance_along(path, point):
    best, best_s, walked = math.inf, 0.0, 0.0
    for a, b in zip(path, path[1:]):
        seg = math.dist(a, b)
        t, d = project_on_segment(point, a, b)
        if d < best:
            best, best_s = d, walked + t * seg
        walked += seg
    return best_s


def placement_problems(obstacle, drone, goal, walls, cfg):
    x, y, r = obstacle
    problems = []
    if math.dist((x, y), drone) - r < MIN_DRONE_DISTANCE:
        problems.append("too close to the drone")
    if math.dist((x, y), goal) - r < MIN_GOAL_DISTANCE:
        problems.append("too close to the target")
    if wall_distance(x, y, walls) < r:
        problems.append("intersects a wall")
    if not problems and plan_on_world(cfg, walls, drone, goal, [obstacle]) is None:
        problems.append("blocks every passage to the target")
    return problems


def place_on_path(path, drone, goal, walls, cfg, ahead, radius):
    s0 = distance_along(path, drone)
    offsets = [0.0]
    for k in range(1, int(SEARCH_SPAN / SEARCH_STEP) + 1):
        offsets += [k * SEARCH_STEP, -k * SEARCH_STEP]
    for off in offsets:
        if ahead + off > 0.0:
            p = path_ahead(path, s0 + ahead + off)[-1]
            obstacle = (p[0], p[1], radius)
            if not placement_problems(obstacle, drone, goal, walls, cfg):
                return obstacle
    return None


def wait_for_path(timeout, goal=None, near=None):
    rclpy.init()
    node = rclpy.create_node("obstacle_spawner")
    data = {}

    def ready():
        if len(data) < 2:
            return False
        return near is None or math.dist(data["pose"], near[:2]) <= near[2]

    def on_path(msg):
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(points) > 1 and (goal is None or math.dist(points[-1], goal) < 0.5):
            data["path"] = points

    node.create_subscription(Path, itf.PLANNED_PATH_TOPIC, on_path, itf.LATCHED_QOS)
    node.create_subscription(Odometry, itf.ODOMETRY_TOPIC, lambda m: data.__setitem__(
        "pose", (m.pose.pose.position.x, m.pose.pose.position.y)), itf.SENSOR_QOS)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and not ready():
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if not ready():
        return None, None
    return data["path"], data["pose"]


def model_sdf(name, x, y, geometry, height=2.0):
    return (f"<sdf version='1.8'><model name='{name}'><static>true</static>"
            f"<pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose><link name='link'>"
            f"<collision name='col'><geometry>{geometry}</geometry></collision>"
            f"<visual name='vis'><geometry>{geometry}</geometry>"
            f"<material><diffuse>0.05 0.25 0.85 1</diffuse></material></visual></link></model></sdf>")


def spawn(world, sdf):
    escaped = sdf.replace('"', '\\"')
    result = subprocess.run(["gz", "service", "-s", f"/world/{world}/create", "--reqtype", "gz.msgs.EntityFactory",
                             "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", f'sdf: "{escaped}"'],
                            capture_output=True, text=True)
    return "data: true" in result.stdout


def main():
    parser = argparse.ArgumentParser(description="Spawn an obstacle for T3 (static) or T4 (dynamic)")
    parser.add_argument("mode", choices=("static", "dynamic"))
    where = parser.add_mutually_exclusive_group(required=True)
    where.add_argument("--at", nargs=2, type=float, metavar=("X", "Y"))
    where.add_argument("--on-route", action="store_true", help="static: on the reference route of --leg")
    where.add_argument("--on-path", type=float, metavar="DIST", help="dynamic: DIST m ahead on the current path")
    parser.add_argument("--leg", type=int, help="route leg (default: 1 for static, current for dynamic)")
    parser.add_argument("--trigger-distance", type=float,
                        help="dynamic with --at: spawn when the drone is this close to the point")
    parser.add_argument("--radius", type=float, default=0.25)
    parser.add_argument("--size", nargs=2, type=float, default=(0.55, 0.35))
    parser.add_argument("--world", default="maze")
    parser.add_argument("--safety-margin", type=float)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("--name", default="")
    args = parser.parse_args()

    world_file = os.path.join(get_package_share_directory("ardupilot_gz_gazebo"), "worlds", f"{args.world}.sdf")
    params_file = os.path.join(get_package_share_directory("uav_nav"), "config", "mission_params.yaml")
    with open(world_file, encoding="utf-8") as f:
        walls = load_walls(f.read())
    with open(params_file, encoding="utf-8") as f:
        params = yaml.safe_load(f)["mission_node"]["ros__parameters"]
    if args.safety_margin is not None:
        params["safety_margin"] = args.safety_margin
    cfg = MissionConfig(**params)
    radius = math.hypot(*args.size) / 2 if args.mode == "static" else args.radius

    targets = [(cfg.sign_x * dx, cfg.sign_y * dy) for dx, dy in cfg.waypoints]
    if args.mode == "static":
        leg = args.leg or 1
        drone = targets[leg - 2] if leg > 1 else (0.0, 0.0)
        goal = targets[leg - 1]
        path = plan_on_world(cfg, walls, drone, goal) if args.on_route else None
    else:
        near = (*args.at, args.trigger_distance) if args.at and args.trigger_distance else None
        path, drone = wait_for_path(args.timeout, targets[args.leg - 1] if args.leg else None, near)
        if path is None:
            print("No /planned_path or /odometry received, or the drone did not come close enough",
                  file=sys.stderr)
            return 1
        goal = path[-1]

    if args.at:
        obstacle = (args.at[0], args.at[1], radius)
    else:
        ahead = args.on_path if args.mode == "dynamic" else distance_along(path, path[-1]) / 2
        obstacle = place_on_path(path, drone, goal, walls, cfg, ahead, radius)
        if obstacle is None:
            print("No valid obstacle position on the path", file=sys.stderr)
            return 1

    print(f"{args.mode} obstacle at ({obstacle[0]:.2f}, {obstacle[1]:.2f}), radius {radius:.2f} m; "
          f"drone ({drone[0]:.2f}, {drone[1]:.2f}), target ({goal[0]:.2f}, {goal[1]:.2f})")
    problems = placement_problems(obstacle, drone, goal, walls, cfg)
    if problems:
        print("Rejected: " + "; ".join(problems), file=sys.stderr)
        return 1
    print("Placement OK: away from drone and target, a passage remains")
    name = args.name or f"{args.mode}_obstacle_{int(time.time())}"
    if args.mode == "static":
        geometry = f"<box><size>{args.size[0]} {args.size[1]} 2.0</size></box>"
    else:
        geometry = f"<cylinder><radius>{args.radius}</radius><length>2.0</length></cylinder>"
    if not spawn(args.world, model_sdf(name, obstacle[0], obstacle[1], geometry)):
        print("Gazebo did not create the obstacle", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
