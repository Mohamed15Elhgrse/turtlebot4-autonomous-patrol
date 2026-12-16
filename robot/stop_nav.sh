#!/bin/bash
# Stop localization + Nav2 on the robot (gracefully, then force leftovers).
pkill -f "maps/start_nav.sh"
pkill -f "robot/patrol_robot.sh"
pkill -INT -f "patrol_manager.py"
pkill -INT -f "turtlebot4_navigation (nav2|localization).launch.py"
pkill -INT -f "nav_robot.launch.py"
sleep 8
for p in controller_server planner_server bt_navigator velocity_smoother collision_monitor \
         behavior_server smoother_server waypoint_follower opennav_docking route_server \
         amcl map_server lifecycle_manager; do
  pkill -9 -x "${p:0:15}" 2>/dev/null
done
# the single Nav2 process (matched by name, not the camera's): force-kill only as a last resort,
# a kill -9 can leave Fast DDS shared memory behind and break local communication
pkill -TERM -f "__node:=nav2_container" 2>/dev/null
for _ in 1 2 3 4 5 6 7 8 9 10; do pgrep -f "__node:=nav2_container" >/dev/null || break; sleep 1; done
pkill -9 -f "__node:=nav2_container" 2>/dev/null && fastdds shm clean >/dev/null 2>&1
sleep 1
echo "navigation processes left: $(ps -eo comm | grep -cE 'controller_serv|amcl|map_server|bt_navigator|lifecycle_mana') + $(pgrep -fc '__node:=nav2_container')"
