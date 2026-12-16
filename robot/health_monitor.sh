#!/bin/bash
# Runs ON THE ROBOT: every 2 min, check that programs on the robot still receive /battery_state.
# Log: ~/maps/health.log  (look for "BROKEN" to see when internal communication failed)
source /etc/turtlebot4/setup.bash
while true; do
  R=$(timeout 30 python3 ~/maps/batt_listen.py robot 2>/dev/null)
  N=$(echo "$R" | grep -oE "[0-9]+ battery" | grep -oE "[0-9]+")
  if [ "${N:-0}" -gt 0 ]; then S=OK; else S=BROKEN; fi
  echo "$(date '+%F %T') $S $R load=$(cut -d' ' -f1 /proc/loadavg)" >> ~/maps/health.log
  sleep 120
done
