import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MISSION_ARGUMENTS = (
    ("scenario", "Test scenario code written to the results (T1..T6)"),
    ("safety_margin", "Safety margin around obstacles, m"),
    ("results_dir", "Directory for CSV and JSONL results"),
    ("ready_timeout_sec", "Time to wait for topics, services and TF before failing"),
    ("data_timeout_sec", "Max gap between odometry, scan or TF messages, s"),
    ("map_timeout_sec", "Max gap between map messages, s"),
    ("takeoff_timeout_sec", "Time allowed to reach takeoff altitude, s"),
)


def yaml_defaults(params_file):
    with open(params_file, encoding="utf-8") as f:
        values = yaml.safe_load(f)["mission_node"]["ros__parameters"]
    return {name: str(values[name]) for name, _ in MISSION_ARGUMENTS}


def generate_launch_description():
    pkg_dir = get_package_share_directory("uav_nav")
    params_file = os.path.join(pkg_dir, "config", "mission_params.yaml")
    defaults = yaml_defaults(params_file)
    arguments = [
        DeclareLaunchArgument("params_file", default_value=params_file,
                              description="Mission parameters YAML"),
        DeclareLaunchArgument("start_mission", default_value="true",
                              description="Start mission_node (false: only SLAM, used by T1)"),
    ] + [DeclareLaunchArgument(name, default_value=defaults[name], description=desc)
         for name, desc in MISSION_ARGUMENTS]

    slam_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[os.path.join(pkg_dir, "config", "slam_params.yaml")],
    )

    mission_node = Node(
        package="uav_nav",
        executable="mission_node",
        name="mission_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_mission")),
        parameters=[
            LaunchConfiguration("params_file"),
            {name: LaunchConfiguration(name) for name, _ in MISSION_ARGUMENTS},
        ],
    )

    shutdown_after_mission = RegisterEventHandler(
        OnProcessExit(target_action=mission_node, on_exit=[EmitEvent(event=Shutdown(reason="mission finished"))]),
        condition=IfCondition(LaunchConfiguration("start_mission")),
    )

    return LaunchDescription(arguments + [slam_node, mission_node, shutdown_after_mission])
