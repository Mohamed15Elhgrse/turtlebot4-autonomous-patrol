#!/usr/bin/env python3
"""TurtleBot 4 (ROS 2 Jazzy): save dock location -> undock -> wander the room
avoiding obstacles for N seconds -> drive back near the dock -> dock.

Run:  source /opt/ros/jazzy/setup.bash && python3 explore_and_return.py [seconds]
Stop: Ctrl+C (robot stops immediately).
"""
import json
import math
import os
import random
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from geometry_msgs.msg import TwistStamped
from irobot_create_msgs.action import Dock, Undock
from irobot_create_msgs.msg import DockStatus, HazardDetection, HazardDetectionVector
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty

EXPLORE_SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 180.0
POSE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dock_pose.json')

# LIDAR is mounted rotated +90 deg on the TB4 (base_link -> rplidar_link yaw = pi/2)
LIDAR_YAW = math.pi / 2
SELF_HIT = 0.20          # readings closer than this are robot's own posts / noise

CRUISE = 0.20            # m/s forward speed while exploring
TURN = 0.8               # rad/s turning speed
STOP_DIST = 0.45         # obstacle this close in front -> stop and turn
SLOW_DIST = 0.90         # start slowing down below this
SIDE_DIST = 0.30         # keep this much space on the sides


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Explorer(Node):
    def __init__(self):
        super().__init__('explore_and_return')
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(DockStatus, '/dock_status', self.on_dock, qos_profile_sensor_data)
        self.create_subscription(HazardDetectionVector, '/hazard_detection', self.on_hazard,
                                 qos_profile_sensor_data)
        self.undock_ac = ActionClient(self, Undock, '/undock')
        self.dock_ac = ActionClient(self, Dock, '/dock')
        self.start_lidar = self.create_client(Empty, '/start_motor')

        self.scan = None
        self.scan_time = 0.0
        self.pose = None          # (x, y, yaw)
        self.docked = None
        self.dock_visible = False
        self.bumped = False
        self.active_goal = None   # running undock/dock goal, cancelled on Ctrl+C
        self.self_mask = set()    # scan indices blocked by the robot's own posts

    # ---------- callbacks ----------
    def on_scan(self, m):
        self.scan, self.scan_time = m, time.time()

    def on_odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_dock(self, m):
        self.docked, self.dock_visible = m.is_docked, m.dock_visible

    def on_hazard(self, m):
        if any(h.type == HazardDetection.BUMP for h in m.detections):
            self.bumped = True

    # ---------- helpers ----------
    def drive(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.cmd_pub.publish(msg)

    def stop(self):
        for _ in range(3):
            self.drive(0, 0)
            time.sleep(0.05)

    def min_range(self, a0, a1):
        """Closest obstacle between robot-frame angles a0..a1 (deg, 0 = front, + = left)."""
        m = self.scan
        if m is None or time.time() - self.scan_time > 1.0:
            return 0.0  # no fresh data -> treat as blocked (safe)
        best = float('inf')
        for i, r in enumerate(m.ranges):
            if not math.isfinite(r) or r < SELF_HIT or i in self.self_mask:
                continue
            a = math.degrees(wrap(m.angle_min + i * m.angle_increment + LIDAR_YAW))
            if a0 <= a <= a1:
                best = min(best, r)
        return best

    def wait_for(self, cond, timeout, what):
        t0 = time.time()
        while not cond():
            if time.time() - t0 > timeout:
                raise RuntimeError(f'timed out waiting for {what}')
            time.sleep(0.1)

    def run_action(self, client, goal, name, timeout=120):
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError(f'/{name} action not available')
        gh_future = client.send_goal_async(goal)
        self.wait_for(gh_future.done, 10, f'{name} goal acceptance')
        gh = gh_future.result()
        if not gh.accepted:
            raise RuntimeError(f'{name} goal rejected')
        self.active_goal = gh
        res_future = gh.get_result_async()
        self.wait_for(res_future.done, timeout, f'{name} result')
        self.active_goal = None
        return res_future.result().result

    def avoid_step(self, stop_dist=STOP_DIST):
        """One control step of reactive avoidance. Returns (v, w) or None if path is clear."""
        front = self.min_range(-25, 25)
        left = self.min_range(25, 70)
        right = self.min_range(-70, -25)
        if front < stop_dist or left < SIDE_DIST * 0.7 or right < SIDE_DIST * 0.7:
            # blocked: rotate in place toward the side with more room
            turn_dir = 1 if self.min_range(20, 110) > self.min_range(-110, -20) else -1
            return 0.0, TURN * turn_dir
        return None

    def escape_bump(self):
        self.get_logger().warn('Bump! backing up')
        self.bumped = False
        t0 = time.time()
        while time.time() - t0 < 1.0:
            self.drive(-0.10, 0)
            time.sleep(0.05)
        w = random.choice([-1, 1]) * TURN
        t0 = time.time()
        while time.time() - t0 < random.uniform(1.0, 2.0):
            self.drive(0, w)
            time.sleep(0.05)

    # ---------- phases ----------
    def save_location(self):
        self.wait_for(lambda: self.pose is not None and self.docked is not None, 15, 'odometry')
        x, y, yaw = self.pose
        data = {'x': x, 'y': y, 'yaw': yaw, 'docked': self.docked, 'saved_at': time.ctime()}
        with open(POSE_FILE, 'w') as f:
            json.dump(data, f, indent=2)
        self.get_logger().info(f'Saved location x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f}deg '
                               f'(docked={self.docked}) -> {POSE_FILE}')
        return data

    def undock(self):
        if not self.docked:
            self.get_logger().info('Not on dock, skipping undock')
            return
        self.get_logger().info('Undocking...')
        self.run_action(self.undock_ac, Undock.Goal(), 'undock')
        self.get_logger().info('Undocked')

    def ensure_lidar(self):
        t0 = time.time()
        while time.time() - self.scan_time > 1.0:
            if time.time() - t0 > 4 and self.start_lidar.service_is_ready():
                self.get_logger().info('Starting LIDAR motor')
                self.start_lidar.call_async(Empty.Request())
                t0 = time.time()
            time.sleep(0.2)
        self.get_logger().info('LIDAR running')
        # learn which beams always hit the robot's own posts (closer than 0.30 m)
        hits = {}
        for _ in range(10):
            time.sleep(0.2)
            for i, r in enumerate(self.scan.ranges):
                if math.isfinite(r) and r < 0.30:
                    hits[i] = hits.get(i, 0) + 1
        self.self_mask = {j for i, c in hits.items() if c >= 7 for j in range(i - 2, i + 3)}
        self.get_logger().info(f'Ignoring {len(self.self_mask)} beams that see the robot itself')

    def explore(self, seconds):
        self.get_logger().info(f'Exploring for {seconds:.0f} s...')
        end = time.time() + seconds
        bias, next_bias = 0.0, 0.0
        while time.time() < end:
            if self.bumped:
                self.escape_bump()
                continue
            cmd = self.avoid_step()
            if cmd is None:
                # free: cruise forward, slow near obstacles, steer away from closer side,
                # plus a slowly-changing random curve so it covers the room
                if time.time() > next_bias:
                    bias = random.uniform(-0.4, 0.4)
                    next_bias = time.time() + random.uniform(3, 6)
                front = self.min_range(-25, 25)
                v = CRUISE * max(0.3, min(1.0, (front - STOP_DIST) / (SLOW_DIST - STOP_DIST)))
                left, right = self.min_range(20, 90), self.min_range(-90, -20)
                w = bias + 0.6 * (min(left, 1.5) - min(right, 1.5))
                cmd = (v, max(-TURN, min(TURN, w)))
            self.drive(*cmd)
            time.sleep(0.05)
        self.stop()
        self.get_logger().info('Exploration time is up')

    def go_to(self, gx, gy, tol=0.15, timeout=150):
        """Drive to (gx, gy) using odometry, detouring around obstacles."""
        self.get_logger().info(f'Returning to ({gx:.2f}, {gy:.2f})...')
        t0 = time.time()
        detour_until = 0.0
        detour_w = 0.0
        while True:
            x, y, yaw = self.pose
            dist = math.hypot(gx - x, gy - y)
            if dist < tol:
                break
            if time.time() - t0 > timeout:
                self.get_logger().warn('Return timed out, docking from here')
                break
            if self.bumped:
                self.escape_bump()
                detour_until = time.time() + 2.0
                continue
            # near the goal the dock itself is ahead, so allow getting closer
            blocked = self.avoid_step(0.25 if dist < 0.7 else STOP_DIST)
            if blocked is not None:
                # turn away, then drive a bit before re-aiming at the goal
                self.drive(*blocked)
                detour_w = blocked[1]
                detour_until = time.time() + 2.0
            elif time.time() < detour_until:
                self.drive(CRUISE * 0.7, -0.3 * detour_w)  # skirt the obstacle
            else:
                err = wrap(math.atan2(gy - y, gx - x) - yaw)
                w = max(-TURN, min(TURN, 1.5 * err))
                v = 0.0 if abs(err) > 0.6 else min(CRUISE, 0.5 * dist + 0.05)
                if self.min_range(-25, 25) < dist + 0.1:  # obstacle before goal: slow down
                    v = min(v, 0.10)
                self.drive(v, w)
            time.sleep(0.05)
        self.stop()

    def face(self, target_yaw, tol=0.08):
        while abs(err := wrap(target_yaw - self.pose[2])) > tol:
            w = max(-0.6, min(0.6, 1.5 * err))
            self.drive(0, w if abs(w) > 0.15 else math.copysign(0.15, w))
            time.sleep(0.05)
        self.stop()

    def dock(self):
        if not self.dock_visible:
            self.get_logger().info('Dock not visible yet, scanning around...')
            start = self.pose[2]
            for off in (0.3, -0.6, 0.9, -1.2):
                self.face(wrap(self.pose[2] + off))
                time.sleep(0.5)
                if self.dock_visible:
                    break
            if not self.dock_visible:
                self.face(start)
        self.get_logger().info(f'Dock visible: {self.dock_visible}')
        for attempt in (1, 2):
            self.get_logger().info(f'Docking (attempt {attempt})...')
            res = self.run_action(self.dock_ac, Dock.Goal(), 'dock', timeout=180)
            if res.is_docked:
                self.get_logger().info('Docked and charging. Done!')
                return True
        self.get_logger().error('Could not dock - please place the robot near the dock')
        return False


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Explorer()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        dock_pose = node.save_location()
        node.undock()
        time.sleep(1.0)
        node.wait_for(lambda: node.pose is not None, 5, 'odometry')
        # Spot right after undocking = staging point in front of the dock
        sx, sy, _ = node.pose
        if dock_pose['docked']:
            # extend the dock -> undocked direction to 0.6 m so the dock is easy to see
            dx, dy = sx - dock_pose['x'], sy - dock_pose['y']
            d = math.hypot(dx, dy) or 1.0
            if math.hypot(dx, dy) < 0.05:  # barely moved: use the docked heading instead
                dx, dy, d = -math.cos(dock_pose['yaw']), -math.sin(dock_pose['yaw']), 1.0
            sx, sy = dock_pose['x'] + 0.6 * dx / d, dock_pose['y'] + 0.6 * dy / d
        else:
            sx, sy = dock_pose['x'], dock_pose['y']
        node.ensure_lidar()
        node.explore(EXPLORE_SECONDS)
        node.go_to(sx, sy)
        # face the dock (direction from staging point toward saved dock location)
        if dock_pose['docked']:
            node.face(math.atan2(dock_pose['y'] - sy, dock_pose['x'] - sx))
        else:
            node.face(dock_pose['yaw'])
        node.dock()
    except KeyboardInterrupt:
        node.get_logger().warn('Ctrl+C - stopping robot')
        if node.active_goal is not None:
            node.active_goal.cancel_goal_async()
            time.sleep(0.5)
    except Exception as e:
        node.get_logger().error(str(e))
    finally:
        node.stop()
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
