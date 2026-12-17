#!/usr/bin/env bash
pkill -9 -f "ros2|gz|arducopter|mavproxy|ruby|parameter_bridge|rviz2|micro_ros_agent|robot_state_publisher|slam_toolbox|mission_node|obstacle_spawner"
sleep 1
rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
