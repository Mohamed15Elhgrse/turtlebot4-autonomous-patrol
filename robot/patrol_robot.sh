#!/bin/bash
# Runs ON THE ROBOT (started at boot by tb4-patrol.service): localization + Nav2 on the robot,
# then patrol_manager.py, which waits for button 3 (hold 2 s). No laptop needed.
# Needs the robot in Discovery Server mode (turtlebot4-setup) and robot/slim_robot.sh applied.
# Usage: bash patrol_robot.sh [--nav-only]     (--nav-only: don't start the patrol program)
# Log:   journalctl -u tb4-patrol -f      (or ~/turtlebot4/robot_logs/ for the launch output)
source /etc/turtlebot4/setup.bash
DIR=$(cd "$(dirname "$0")/.." && pwd)   # project folder (this script is in robot/)
cd "$DIR"
LOGS="$DIR/robot_logs"
mkdir -p "$LOGS"

# pause switch (no sudo needed): touch ~/turtlebot4/PAUSE -> start nothing; rm it to resume
if [ -f "$DIR/PAUSE" ]; then echo ">>> PAUSE file present - not starting"; sleep 60; exit 0; fi

if pgrep -x controller_serv >/dev/null || pgrep -x amcl >/dev/null \
   || pgrep -f "__node:=nav2_container" >/dev/null; then
  echo ">>> Navigation is already running (laptop start_nav or another copy). Not starting."; exit 1
fi

# wait for the base: no /battery_state = base software not ready (see README troubleshooting).
# The base is NOT restarted automatically: every base software restart nudges the robot
# backwards and can push it off the dock.
echo ">>> waiting for base data..."
waited=0
# (message types are given because in Discovery Server mode a normal program can't look them up)
until timeout 10 ros2 topic echo --once /battery_state sensor_msgs/msg/BatteryState \
      --qos-reliability best_effort >/dev/null 2>&1; do
  sleep 5; waited=$((waited + 15))
  [ $((waited % 300)) -lt 15 ] && echo ">>> still no base data after $((waited / 60)) min (see README: base light ring)"
done
echo ">>> base OK"
# Discovery Server mode (turtlebot4-setup): the base only learns about programs it exchanges
# data with, so it never sees the Nav2 programs (that used to overload its CPU)

NAV2_PARAMS=$(mktemp --suffix=.yaml)
sed "s|__TB4_DIR__|$DIR|g" "$DIR/nav2_laptop.yaml" > "$NAV2_PARAMS"
# localization + Nav2 in one light process; navigation starts paused (see nav_robot.launch.py)
ros2 launch "$DIR/robot/nav_robot.launch.py" map:="$DIR/maps/cie_map.yaml" \
  loc_params:="$DIR/localization_laptop.yaml" nav_params:="$NAV2_PARAMS" \
  robot_params:="$DIR/robot/nav2_robot.yaml" > "$LOGS/nav.log" 2>&1 &
stop_all() {  # stop our programs gently (no kill -9: it can break local communication)
  kill -INT $(jobs -p) 2>/dev/null
  for _ in $(seq 15); do [ -z "$(jobs -rp)" ] && break; sleep 1; done
  kill -TERM $(jobs -rp) 2>/dev/null          # the launcher can ignore the interrupt
  pkill -TERM -f "__node:=nav2_container"; sleep 3
}
trap 'echo ">>> stopping..."; stop_all; exit' INT TERM
fail() {      # systemd restarts us
  echo ">>> $1 - restarting everything"; stop_all; exit 1
}
waitfor() {   # waitfor <log pattern> <what> : wait (max 3 min) until the launch log shows it
  for _ in $(seq 60); do
    grep -q "$1" "$LOGS/nav.log" && return
    grep -q "Aborting bringup\|process has died\|failed to send response" "$LOGS/nav.log" && break
    sleep 3
  done
  fail "$2 did not start"
}
waitfor "lifecycle_manager_localization.*Managed nodes are active" "localization"
echo ">>> localization active"
# localization needs scans. The LIDAR keeps running on the dock (power_saver off, see
# slim_robot.sh); if it is off anyway, ask ONCE - repeated /start_motor calls lock up its driver
lidar_ok() { timeout 60 ros2 topic echo --once /scan sensor_msgs/msg/LaserScan --qos-reliability best_effort >/dev/null 2>&1; }
if ! lidar_ok; then
  echo ">>> no scans: starting the LIDAR"
  timeout 60 ros2 service call /start_motor std_srvs/srv/Empty > /dev/null
  lidar_ok || fail "LIDAR"
fi
echo '>>> LIDAR running'
# start position = the dock (the patrol also re-sends it before every undock)
python3 - <<'EOF'
import math, yaml, rclpy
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
sleep 5   # let localization publish the robot's place on the map
timeout 120 ros2 service call /lifecycle_manager_navigation/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes "{command: 0}" | grep -q "success=True" || fail "Nav2 start"
waitfor "lifecycle_manager_navigation.*Managed nodes are active" "Nav2"
echo ">>> Nav2 active"

if [ "$1" != "--nav-only" ]; then
  # waits for button 3; if it ever exits (e.g. no base data yet), start it again
  while true; do python3 -u patrol_manager.py; sleep 10; done &
fi
wait
