#!/bin/bash
# Source this on the LAPTOP in every terminal that should see the robot's ROS topics
# (RViz, ros2 topic list, record_route.py, set_dock.py ...):
#   source ~/turtlebot4-autonomous-patrol/laptop_ros_env.sh [robot-ip]
# The robot runs in Discovery Server mode (turtlebot4-setup), so the laptop must ask the
# robot's discovery server who is out there, as a "super client" that sees every topic.
ROBOT_IP=${1:-${ROBOT_IP:-192.168.2.25}}
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0
export ROS_DISCOVERY_SERVER="${ROBOT_IP}:11811"
export ROS_SUPER_CLIENT=True
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 daemon stop >/dev/null 2>&1   # the daemon must restart with these settings
echo "ROS on this terminal now uses the robot's discovery server at $ROBOT_IP:11811"
