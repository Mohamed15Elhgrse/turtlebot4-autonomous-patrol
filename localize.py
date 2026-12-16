#!/usr/bin/env python3
"""Find the robot's true position on the map by matching the live LIDAR scan
against the saved map, then send it to AMCL as the initial pose.

Run:  source /opt/ros/jazzy/setup.bash && python3 localize.py [x y yaw_deg] [radius_m]
      (defaults: search around x=0 y=0 yaw=0, within 2 m and +-45 deg)
"""
import math
import os
import sys
import time

import numpy as np
import rclpy
import yaml
from PIL import Image
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan

MAP_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'maps', 'cie_map.yaml')
LIDAR_X, LIDAR_YAW = -0.04, math.pi / 2   # rplidar_link pose in base_link (TB4)

cx, cy, cyaw = (float(v) for v in sys.argv[1:4]) if len(sys.argv) >= 4 else (0.0, 0.0, 0.0)
cyaw = math.radians(cyaw)
RADIUS = float(sys.argv[4]) if len(sys.argv) >= 5 else 2.0

# --- map: distance (in m) from each cell to the nearest wall ---
meta = yaml.safe_load(open(MAP_YAML))
img = np.array(Image.open(os.path.join(os.path.dirname(MAP_YAML), meta['image'])))
res = meta['resolution']
ox, oy = meta['origin'][:2]
occ = img < 100                         # black = wall
dist = distance_transform_edt(~occ) * res
H, W = img.shape


def score(points_robot, x, y, yaw):
    """Mean distance from transformed scan points to nearest wall (lower = better)."""
    c, s = math.cos(yaw), math.sin(yaw)
    px = x + c * points_robot[:, 0] - s * points_robot[:, 1]
    py = y + s * points_robot[:, 0] + c * points_robot[:, 1]
    col = ((px - ox) / res).astype(int)
    row = (H - 1 - (py - oy) / res).astype(int)
    ok = (col >= 0) & (col < W) & (row >= 0) & (row < H)
    d = np.full(len(px), 1.0)
    d[ok] = np.minimum(dist[row[ok], col[ok]], 1.0)
    return d.mean()


class Localizer(Node):
    def __init__(self):
        super().__init__('scan_localizer')
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def on_scan(self, m):
        self.scan = m


def main():
    rclpy.init()
    n = Localizer()
    t0 = time.time()
    while n.scan is None and time.time() - t0 < 15:
        rclpy.spin_once(n, timeout_sec=0.2)
    if n.scan is None:
        print('No /scan received - is the LIDAR spinning?')
        return
    m = n.scan
    r = np.array(m.ranges)
    a = m.angle_min + np.arange(len(r)) * m.angle_increment + LIDAR_YAW
    good = np.isfinite(r) & (r > 0.25) & (r < 12.0)
    pts = np.stack([LIDAR_X + r[good] * np.cos(a[good]), r[good] * np.sin(a[good])], axis=1)
    pts = pts[:: max(1, len(pts) // 300)]

    # coarse search, then fine search around the best
    best = (score(pts, cx, cy, cyaw), cx, cy, cyaw)
    for step, span, astep, aspan in ((0.2, RADIUS, math.radians(5), math.radians(45)),
                                     (0.05, 0.3, math.radians(1), math.radians(6))):
        bx, by, byaw = best[1:]
        for dx in np.arange(-span, span + 1e-9, step):
            for dy in np.arange(-span, span + 1e-9, step):
                for da in np.arange(-aspan, aspan + 1e-9, astep):
                    s = score(pts, bx + dx, by + dy, byaw + da)
                    if s < best[0]:
                        best = (s, bx + dx, by + dy, byaw + da)
    s, x, y, yaw = best
    quality = 'GOOD' if s < 0.10 else 'OK' if s < 0.2 else 'POOR'
    print(f'Best match: x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} deg  '
          f'(avg error {s*100:.0f} cm -> {quality})')

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.02
    cov[35] = 0.01
    msg.pose.covariance = cov
    for _ in range(3):
        msg.header.stamp = n.get_clock().now().to_msg()
        n.pub.publish(msg)
        rclpy.spin_once(n, timeout_sec=0.3)
    print('Sent to AMCL as the robot\'s position.')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
