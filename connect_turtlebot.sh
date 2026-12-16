#!/usr/bin/env bash
# Connect the LAPTOP to the TurtleBot 4 (optional: the patrol itself runs without a laptop).
# Joins the Wi-Fi, finds the robot, and checks that its ROS data reaches the laptop.
# Usage: bash connect_turtlebot.sh
# Change these two lines for your own robot and Wi-Fi:
WIFI_NAME=Quanser_UVS-5G      # router Wi-Fi (5 GHz) that the robot and the laptop both join
ROBOT_MAC=d8:3a:dd:08:5b:dc   # robot Raspberry Pi Wi-Fi MAC (on the robot: ip link show wlan0)
DIR=$(cd "$(dirname "$0")" && pwd)
WIFI_IF=$(nmcli -t -f DEVICE,TYPE dev | awk -F: '$2=="wifi"{print $1; exit}')

echo "1) Joining Wi-Fi '$WIFI_NAME'..."
nmcli radio wifi on
if nmcli -t -f NAME con show | grep -qx "$WIFI_NAME"; then
  nmcli con up "$WIFI_NAME" >/dev/null || { echo "Could not join $WIFI_NAME"; exit 1; }
else
  nmcli --ask dev wifi connect "$WIFI_NAME" ifname "$WIFI_IF" || { echo "Could not join $WIFI_NAME"; exit 1; }
fi
SUBNET=$(ip -4 -o addr show dev "$WIFI_IF" | awk '{print $4; exit}')   # e.g. 192.168.2.24/24
LAPTOP_IP=${SUBNET%/*}
echo "   laptop is at $LAPTOP_IP"

echo "2) Looking for the robot on $SUBNET (power it on now if it's off)..."
ROBOT_IP=""
until [ -n "$ROBOT_IP" ] && ping -c1 -W1 "$ROBOT_IP" >/dev/null 2>&1; do
  ROBOT_IP=$(ip neigh show dev "$WIFI_IF" | awk -v m="$ROBOT_MAC" 'tolower($3)==m {print $1; exit}')
  if [ -z "$ROBOT_IP" ]; then
    # ping every address once so the robot shows up in the neighbour table
    base=${LAPTOP_IP%.*}
    for i in $(seq 1 254); do ping -c1 -W1 "$base.$i" >/dev/null 2>&1 & done; wait
  fi
  printf .
done
echo " robot is at $ROBOT_IP   (ssh ubuntu@$ROBOT_IP)"

echo "3) Checking ROS 2 data through the robot's discovery server..."
source "$DIR/laptop_ros_env.sh" "$ROBOT_IP" >/dev/null
timeout 15 ros2 topic echo --once /battery_state sensor_msgs/msg/BatteryState \
    --qos-reliability best_effort 2>/dev/null | grep -E "^percentage" \
  && echo "Connected! Battery shown above (1.0 = 100%)." \
  || echo "Robot is on Wi-Fi but no ROS data yet - wait 1-2 min after power-on and run this again."
echo
echo "In every new terminal that needs the robot's topics run:"
echo "  source $DIR/laptop_ros_env.sh $ROBOT_IP"
