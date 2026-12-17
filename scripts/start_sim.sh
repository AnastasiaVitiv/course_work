#!/usr/bin/env bash
export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
source ~/ardu_ws/install/setup.bash
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/ardu_ws/install/ardupilot_gz_description/share/ardupilot_gz_description/models:$HOME/ardu_ws/install/ardupilot_gazebo/share/ardupilot_gazebo/models

if [ "${HEADLESS:-0}" = "1" ]; then
    exec ros2 launch ardupilot_gz_bringup iris_maze.launch.py lidar_dim:=2 rviz:=false use_gz_sim_gui:=false
fi

(
  sleep 10
  gz service -s /gui/move_to/pose \
    --reqtype gz.msgs.GUICamera \
    --reptype gz.msgs.Boolean \
    --timeout 3000 \
    --req 'pose: {position: {x: -4.2, y: 0.0, z: 13.0}, orientation: {x: 0.0, y: 0.7071068, z: 0.0, w: 0.7071068}}' >/dev/null 2>&1
) &

ros2 launch ardupilot_gz_bringup iris_maze.launch.py lidar_dim:=2 rviz:=false
