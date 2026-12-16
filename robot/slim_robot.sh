#!/bin/bash
# Run ON THE ROBOT with sudo: free CPU on the Raspberry Pi so Nav2 can run there.
#   - diagnostics off (TURTLEBOT4_DIAGNOSTICS=0, the official switch, ~24 % CPU)
#   - OAK-D camera not started (~10 % CPU + USB traffic): the robot startup file is replaced
#     by robot/standard_no_camera.launch.py
#   - LIDAR keeps running on the dock (power_saver off, robot/turtlebot4_patrol.yaml)
#   - ROS programs talk over UDP only: Fast DDS shared memory stays broken after a program
#     crashes (the base bridge can), and local programs then receive nothing until a reboot
# Takes effect at the next boot (sudo reboot).
# Usage: ssh -t ubuntu@<robot-ip> "sudo bash ~/turtlebot4/robot/slim_robot.sh"
# Undo:  ssh -t ubuntu@<robot-ip> "sudo bash ~/turtlebot4/robot/slim_robot.sh --undo"
set -e
DIR=$(cd "$(dirname "$0")/.." && pwd)
SETUP=/etc/turtlebot4/setup.bash
LAUNCH=/etc/ros/jazzy/turtlebot4.d/standard.launch.py
ORIG=/opt/ros/jazzy/share/turtlebot4_bringup/launch/standard.launch.py

if [ "$1" == "--undo" ]; then
  sed -i 's/^export TURTLEBOT4_DIAGNOSTICS=.*/export TURTLEBOT4_DIAGNOSTICS="1"/' $SETUP
  ln -sf $ORIG $LAUNCH
  rm -f /etc/turtlebot4/turtlebot4_patrol.yaml
  sed -i '/^export FASTDDS_BUILTIN_TRANSPORTS=/d' $SETUP
  echo "Diagnostics, camera and power saver back on at the next boot."
  exit 0
fi

sed -i 's/^export TURTLEBOT4_DIAGNOSTICS=.*/export TURTLEBOT4_DIAGNOSTICS="0"/' $SETUP
rm -f $LAUNCH
cp "$DIR/robot/standard_no_camera.launch.py" $LAUNCH
chmod 644 $LAUNCH
install -m 644 "$DIR/robot/turtlebot4_patrol.yaml" /etc/turtlebot4/turtlebot4_patrol.yaml
grep -q '^export FASTDDS_BUILTIN_TRANSPORTS=' $SETUP || sed -i '1i export FASTDDS_BUILTIN_TRANSPORTS=UDPv4' $SETUP
grep -E 'TURTLEBOT4_DIAGNOSTICS|FASTDDS_BUILTIN' $SETUP
echo "Camera and diagnostics off, LIDAR always on, at the next boot: sudo reboot"
