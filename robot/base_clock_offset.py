#!/usr/bin/env python3
"""Print how far the Create 3 base clock is ahead of this computer's clock (seconds, median of
the /odom timestamps; negative = base behind). Exit code 1 if no /odom arrives within 30 s."""
import statistics
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
n = rclpy.create_node('base_clock_offset')
d = []
n.create_subscription(Odometry, '/odom', lambda m: d.append(
    m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - time.time()), qos_profile_sensor_data)
t0 = time.time()
while len(d) < 40 and time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.1)
if not d:
    sys.exit(1)
print(f'{statistics.median(d):.3f}')
