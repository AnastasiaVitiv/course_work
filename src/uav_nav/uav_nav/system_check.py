import argparse
import json
import os
import time
from datetime import datetime

import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan

from uav_nav import interfaces as itf

TOPICS = [
    (itf.STATUS_TOPIC, Status, itf.LATCHED_QOS),
    (itf.ODOMETRY_TOPIC, Odometry, itf.SENSOR_QOS),
    (itf.SCAN_TOPIC, LaserScan, itf.SENSOR_QOS),
    (itf.MAP_TOPIC, OccupancyGrid, itf.LATCHED_QOS),
]
TF_NAME = f"{itf.MAP_FRAME} -> {itf.BASE_FRAME}"
SERVICES = [(itf.MODE_SERVICE, ModeSwitch), (itf.ARM_SERVICE, ArmMotors), (itf.TAKEOFF_SERVICE, Takeoff)]


def run_checks(node, counts, clients, tf_buffer):
    checks = [("topic", topic, counts[topic] > 0, f"{counts[topic]} msgs") for topic, _, _ in TOPICS]
    checks += [("service", c.srv_name, c.service_is_ready(), "") for c in clients]
    try:
        tf_buffer.lookup_transform(itf.MAP_FRAME, itf.BASE_FRAME, Time())
        checks.append(("tf", TF_NAME, True, ""))
    except TransformException as exc:
        checks.append(("tf", TF_NAME, False, type(exc).__name__))
    subscribers = node.count_subscribers(itf.CMD_VEL_TOPIC)
    checks.append(("subscriber", itf.CMD_VEL_TOPIC, subscribers > 0, f"{subscribers} subscriber(s)"))
    return checks


def print_table(checks):
    width = max(len(name) for _, name, _, _ in checks)
    print(f"{'KIND':<10} {'NAME':<{width}}  STATUS  DETAIL")
    for kind, name, ok, detail in checks:
        print(f"{kind:<10} {name:<{width}}  {'OK' if ok else 'FAIL':<6}  {detail}")
    print(f"T1 result: {'READY' if all(c[2] for c in checks) else 'NOT READY'}")


def save_report(checks, results_dir, elapsed):
    os.makedirs(results_dir, exist_ok=True)
    path = os.path.join(results_dir, f"T1_system_check_{datetime.now():%Y%m%d_%H%M%S}.json")
    report = {
        "scenario": "T1",
        "ready": all(c[2] for c in checks),
        "elapsed_sec": round(elapsed, 2),
        "checks": [{"kind": k, "name": n, "ok": ok, "detail": d} for k, n, ok, d in checks],
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)
    return path


def main():
    parser = argparse.ArgumentParser(description="T1: check topics, services and TF")
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--results-dir", default="results")
    args = parser.parse_args()

    rclpy.init()
    node = rclpy.create_node("system_check")
    counts = {topic: 0 for topic, _, _ in TOPICS}
    for topic, msg_type, qos in TOPICS:
        node.create_subscription(msg_type, topic, lambda _msg, t=topic: counts.__setitem__(t, counts[t] + 1), qos)
    clients = [node.create_client(srv_type, name) for name, srv_type in SERVICES]
    tf_buffer = Buffer()
    node.tf_listener = TransformListener(tf_buffer, node)

    start = time.monotonic()
    last_print = start
    while True:
        rclpy.spin_once(node, timeout_sec=0.1)
        checks = run_checks(node, counts, clients, tf_buffer)
        now = time.monotonic()
        if all(c[2] for c in checks) or now - start > args.timeout:
            break
        if now - last_print >= 5.0:
            last_print = now
            print(f"[{now - start:5.1f} s] waiting for: {', '.join(c[1] for c in checks if not c[2])}", flush=True)
    node.destroy_node()
    rclpy.shutdown()

    print_table(checks)
    print(f"Report: {save_report(checks, os.path.abspath(args.results_dir), now - start)}")
    return 0 if all(c[2] for c in checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())
