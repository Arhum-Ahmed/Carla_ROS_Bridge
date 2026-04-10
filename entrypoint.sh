#!/bin/bash
set -e

source /opt/ros/humble/setup.bash
source /root/carla_ros2_ws/install/setup.bash

export CARLA_HOST=${CARLA_HOST:-localhost}

echo "========================================="
echo "ROS2 Humble + CARLA 0.9.16 Bridge Ready"
echo "========================================="
echo ""
echo "CARLA server: ${CARLA_HOST}:2000"
echo ""
echo "Quick commands:"
echo "  ros2 launch carla_ros_bridge carla_ros_bridge.launch.py"
echo "  ros2 launch carla_spawn_objects carla_example_ego_vehicle.launch.py"
echo "  ros2 topic list"
echo ""

exec "$@"
