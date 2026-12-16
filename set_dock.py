#!/usr/bin/env python3
"""Record the dock's position on the map.
Robot must be ON the dock. Click the dock's spot in RViz with "Publish Point";
the click gives the position along the corridor, the LIDAR refines the rest.
Saves dock.yaml (docked pose) used by run_route.py.

Run:  source /opt/ros/jazzy/setup.bash && python3 set_dock.py
"""
import importlib.util
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped

HERE = os.path.dirname(os.path.abspath(__file__))
sys.argv = sys.argv[:1]
spec = importlib.util.spec_from_file_location('loc', os.path.join(HERE, 'localize.py'))
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)

rclpy.init()
n = L.Localizer()
click = []
n.create_subscription(PointStamped, '/clicked_point', lambda m: click.append(m.point), 10)
print('Waiting for your click on the dock in RViz ("Publish Point")...')
while not click:
    rclpy.spin_once(n, timeout_sec=0.2)
cx, cy = click[0].x, click[0].y
print(f'Clicked x={cx:.2f} y={cy:.2f}. Matching LIDAR scan...')

n.scan = None
t0 = time.time()
while n.scan is None and time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
if n.scan is None:
    sys.exit('No /scan - LIDAR not running? (it stops on the dock; run: ros2 service call /start_motor std_srvs/srv/Empty)')
m = n.scan
r = np.array(m.ranges)
a = m.angle_min + np.arange(len(r)) * m.angle_increment + L.LIDAR_YAW
g = np.isfinite(r) & (r > 0.25) & (r < 12)
pts = np.stack([L.LIDAR_X + r[g] * np.cos(a[g]), r[g] * np.sin(a[g])], 1)

# the corridor looks the same along its length, so stay close to the click
# (+-0.4 m) and let the LIDAR fix the fine position and the heading
best = (9, cx, cy, 0.0)
for dx in np.arange(-0.4, 0.41, 0.05):
    for dy in np.arange(-0.4, 0.41, 0.05):
        for yw in np.radians(np.arange(0, 360, 3)):
            s = L.score(pts, cx + dx, cy + dy, yw)
            if s < best[0]:
                best = (s, cx + dx, cy + dy, yw)
s, x, y, yaw = best
print(f'Dock (robot docked) pose: x={x:.2f} y={y:.2f} heading={math.degrees(yaw) % 360:.0f} deg  fit {s * 100:.1f} cm')
yaml.safe_dump({'docked_pose': {'x': round(float(x), 3), 'y': round(float(y), 3),
                                'yaw_deg': round(math.degrees(yaw), 1)}},
               open(os.path.join(HERE, 'dock.yaml'), 'w'))
print('Saved dock.yaml')

# also tell AMCL where the robot is right now
from geometry_msgs.msg import PoseWithCovarianceStamped
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
cov = [0.0] * 36
cov[0] = cov[7] = 0.02
cov[35] = 0.01
msg.pose.covariance = cov
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
for _ in range(3):
    msg.header.stamp = n.get_clock().now().to_msg()
    pub.publish(msg)
    rclpy.spin_once(n, timeout_sec=0.3)
print('AMCL updated to the docked pose.')
rclpy.try_shutdown()
