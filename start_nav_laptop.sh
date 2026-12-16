#!/bin/bash
# Run localization + Nav2 on the LAPTOP with the CIE map (robot only runs its base software).
# Assumes the robot is ON THE DOCK: its start position is taken from dock.yaml.
source /opt/ros/jazzy/setup.bash
DIR=$(cd "$(dirname "$0")" && pwd)   # this folder, wherever it is
cd "$DIR"
# Ctrl+C must stop the background launches too (otherwise old copies keep running)
trap 'echo ">>> stopping navigation..."; kill -INT $(jobs -p) 2>/dev/null; wait; exit' INT TERM
# refuse to start a second copy
if pgrep -x controller_serv >/dev/null || pgrep -x amcl >/dev/null; then
  echo ">>> Navigation is already running. Stop it first (Ctrl+C in its terminal)."; exit 1
fi
MAP="$DIR/maps/cie_map.yaml"
# nav2_laptop.yaml needs an absolute path to the behaviour tree: fill in this folder
NAV2_PARAMS=$(mktemp --suffix=.yaml)
sed "s|__TB4_DIR__|$DIR|g" "$DIR/nav2_laptop.yaml" > "$NAV2_PARAMS"
ros2 launch turtlebot4_navigation localization.launch.py map:="$MAP" params:="$DIR/localization_laptop.yaml" &
sleep 10
# the LIDAR is switched off while docked, but localization needs scans: start it
timeout 20 ros2 service call /start_motor std_srvs/srv/Empty > /dev/null && echo '>>> LIDAR started'
# tell localization the robot is on the dock
python3 - <<'EOF'
import math, time, yaml, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
d = yaml.safe_load(open('dock.yaml'))['docked_pose']
yaw = math.radians(d['yaw_deg'])
rclpy.init(); n = rclpy.create_node('set_start_pose')
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = d['x'], d['y']
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
c = [0.0] * 36; c[0] = c[7] = 0.02; c[35] = 0.01; m.pose.covariance = c
for _ in range(5):
    m.header.stamp = n.get_clock().now().to_msg(); pub.publish(m)
    rclpy.spin_once(n, timeout_sec=0.5)
print('>>> Start position set to the dock')
EOF
ros2 launch turtlebot4_navigation nav2.launch.py params_file:="$NAV2_PARAMS" &
wait
