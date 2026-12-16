#!/usr/bin/env python3
"""TurtleBot 4 patrol: start on the dock -> undock -> visit the points in route.yaml
(Nav2 avoids people/obstacles) -> return to the dock and dock.

Run:  source /opt/ros/jazzy/setup.bash && python3 run_route.py [route.yaml] [loops]
Stop: Ctrl+C (cancels navigation; robot stops)

Needs dock.yaml (made by set_dock.py) for the start position and docking.
"""
import math
import os
import re
import sys
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock, Undock
from builtin_interfaces.msg import Duration
from irobot_create_msgs.msg import AudioNote, AudioNoteVector, DockStatus
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# /dock_status is only published when it changes (reliable + transient local)
DOCK_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTE = sys.argv[1] if len(sys.argv) > 1 else 'route.yaml'
if not os.path.exists(ROUTE):
    ROUTE = os.path.join(HERE, ROUTE)   # also accept names relative to this folder
LOOPS = int(sys.argv[2]) if len(sys.argv) > 2 else 1
DOCK_FILE = os.path.join(HERE, 'dock.yaml')
MAP_YAML = os.path.join(HERE, 'maps', 'cie_map.yaml')
RETRIES = 6          # when blocked (e.g. people standing in the way)
RETRY_WAIT = 10.0    # seconds to wait before retrying
STAGING_DIST = 0.6   # m in front of the dock before docking
SEARCH_SHIFTS = (0.0, 1.0, -1.0, 2.0, -2.0, 3.0, -3.0)  # m along the corridor


def _read_pgm(path):
    """Binary PGM (P5) as a numpy array (numpy only: the robot has no Pillow/scipy)."""
    data = open(path, 'rb').read()
    m = re.match(rb'P5(?:\s+(?:#[^\n]*\n)?)+?(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s', data)
    w, h = int(m.group(1)), int(m.group(2))
    return np.frombuffer(data, np.uint8, w * h, m.end()).reshape(h, w)


def _load_map():
    meta = yaml.safe_load(open(MAP_YAML))
    img = _read_pgm(os.path.join(os.path.dirname(MAP_YAML), meta['image']))
    return meta, img


MAP_META, MAP_IMG = _load_map()


def free_on_map(x, y, clearance=0.3):
    """True if (x, y) is open floor at least `clearance` m from walls/unknown."""
    res = MAP_META['resolution']
    ox, oy = MAP_META['origin'][:2]
    col = int((x - ox) / res)
    row = int(MAP_IMG.shape[0] - 1 - (y - oy) / res)
    r = math.ceil(clearance / res)
    if not (r <= row < MAP_IMG.shape[0] - r and r <= col < MAP_IMG.shape[1] - r):
        return False
    dy, dx = np.mgrid[-r:r + 1, -r:r + 1]
    near = dy ** 2 + dx ** 2 < (clearance / res) ** 2          # cells within `clearance`
    return bool((MAP_IMG[row - r:row + r + 1, col - r:col + r + 1][near] > 250).all())


class Patrol(BasicNavigator):
    def __init__(self):
        super().__init__('patrol')
        self.docked = None
        self.dock_visible = False
        self.create_subscription(DockStatus, '/dock_status', self._dock_cb, DOCK_QOS)
        self.dock_ac = ActionClient(self, Dock, '/dock')
        self.undock_ac = ActionClient(self, Undock, '/undock')
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.audio_pub = self.create_publisher(AudioNoteVector, '/cmd_audio', 10)
        # heading on the map from localization (much lighter than a Python TF listener)
        self.map_yaw = None
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._amcl_cb, 10)
        self.abort = False   # set True (e.g. by a stop button) to interrupt driving

    def _dock_cb(self, m):
        self.docked, self.dock_visible = m.is_docked, m.dock_visible

    def poll(self):
        """Called ~10x/s from every waiting loop; subclasses check inputs here."""

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            self.poll()

    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def set_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose = self.pose(x, y, yaw).pose
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.02
        cov[35] = 0.01
        m.pose.covariance = cov
        for _ in range(3):
            m.header.stamp = self.get_clock().now().to_msg()
            self.init_pub.publish(m)
            self.spin_for(0.3)

    def run_action(self, client, goal, name, timeout=120):
        if not client.wait_for_server(timeout_sec=10):
            print(f'    /{name} not available')
            return None
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f, timeout_sec=10)
        gh = f.result()
        if gh is None or not gh.accepted:
            print(f'    {name} rejected')
            return None
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=timeout)
        return rf.result().result if rf.result() else None

    def go(self, x, y, yaw, label, retries=RETRIES):
        """Navigate to a pose; if blocked, wait and retry."""
        for attempt in range(1, retries + 1):
            if self.abort:
                return False
            self.goToPose(self.pose(x, y, yaw))
            last = 0
            while not self.isTaskComplete():
                if self.abort:
                    self.cancelTask()
                    return False
                fb = self.getFeedback()
                if fb and time.time() - last > 3:
                    print(f'    {label}: {fb.distance_remaining:5.1f} m left')
                    last = time.time()
                self.poll()
                time.sleep(0.1)
            if self.getResult() == TaskResult.SUCCEEDED:
                print(f'    reached {label}')
                return True
            print(f'    {label}: blocked/failed (try {attempt}/{retries}), '
                  f'waiting {RETRY_WAIT:.0f} s for the way to clear...')
            self.spin_for(RETRY_WAIT)
            self.clearAllCostmaps()
        return False

    def _amcl_cb(self, m):
        q = m.pose.pose.orientation
        self.map_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def current_yaw(self):
        if self.map_yaw is None:
            raise RuntimeError('no /amcl_pose yet')
        return self.map_yaw

    def turn_by(self, angle):
        """Rotate in place by angle (rad) using Nav2's spin behavior."""
        if abs(angle) < 0.05:
            return
        self.spin(spin_dist=float(angle), time_allowance=20)
        while not self.isTaskComplete():
            self.poll()
            time.sleep(0.1)

    def turn_to(self, yaw):
        for _ in range(20):            # wait for a pose
            try:
                cur = self.current_yaw()
                break
            except Exception:
                self.spin_for(0.2)
        else:
            return
        self.turn_by(math.atan2(math.sin(yaw - cur), math.cos(yaw - cur)))

    def dock_now(self, dock):
        yaw = math.radians(dock['yaw_deg'])
        sx = dock['x'] - STAGING_DIST * math.cos(yaw)
        sy = dock['y'] - STAGING_DIST * math.sin(yaw)
        print('Returning to the dock...')
        # The position estimate can drift ALONG the corridor (it looks the same),
        # so if the dock isn't visible, search spots up and down the corridor.
        ax, ay = -math.sin(yaw), math.cos(yaw)       # corridor direction
        for shift in SEARCH_SHIFTS:
            px, py = sx + shift * ax, sy + shift * ay
            if shift != 0 and not free_on_map(px, py):
                continue                     # search spot is inside a wall here
            label = 'dock approach' if shift == 0 else f'dock search {shift:+.1f} m'
            if not self.go(px, py, yaw, label, retries=6 if shift == 0 else 2):
                continue
            self.turn_to(yaw)                # face the dock
            self.spin_for(1.5)
            for offset in (0.3, -0.6):       # small look left/right
                if self.dock_visible:
                    break
                self.turn_by(offset)
                self.spin_for(1.0)
            print(f'    dock visible: {self.dock_visible}')
            if self.dock_visible:
                for attempt in (1, 2):
                    res = self.run_action(self.dock_ac, Dock.Goal(), 'dock', timeout=180)
                    if res and res.is_docked:
                        print('Docked. Charging.')
                        return True
                    print(f'    docking attempt {attempt} failed')
        print('Could not find the dock - please dock the robot by hand (controller: Home).')
        self.beep()
        return False

    def beep(self):
        """Play a short 'help' tune on the robot's speaker."""
        m = AudioNoteVector()
        for freq, ms in ((880, 300), (660, 300), (880, 300), (660, 600)):
            n = AudioNote()
            n.frequency = freq
            n.max_runtime = Duration(sec=0, nanosec=ms * 1_000_000)
            m.notes.append(n)
        for _ in range(3):
            self.audio_pub.publish(m)
            self.spin_for(2.5)


def main():
    route = yaml.safe_load(open(ROUTE))['waypoints']
    dock = yaml.safe_load(open(DOCK_FILE))['docked_pose']
    rclpy.init()
    nav = Patrol()
    try:
        t0 = time.time()
        while nav.docked is None and time.time() - t0 < 10:
            nav.spin_for(0.5)
        if nav.docked is None:
            print('No dock status from the robot - not starting (safety).')
            return
        if nav.docked:
            print('On the dock: setting known start position and undocking...')
            nav.set_initial_pose(dock['x'], dock['y'], math.radians(dock['yaw_deg']))
            nav.spin_for(1.0)
            res = nav.run_action(nav.undock_ac, Undock.Goal(), 'undock')
            if res is None or res.is_docked:
                print('Undock failed - stopping')
                return
            nav.spin_for(2.0)
        else:
            print('Not on the dock - using the current position estimate.')

        for loop in range(1, LOOPS + 1):
            for i, wp in enumerate(route):
                nxt = route[i + 1] if i + 1 < len(route) else dock
                yaw = (math.radians(wp['yaw_deg']) if 'yaw_deg' in wp
                       else math.atan2(nxt['y'] - wp['y'], nxt['x'] - wp['x']))
                print(f'[loop {loop}/{LOOPS}] point {i + 1}/{len(route)}: x={wp["x"]} y={wp["y"]}')
                if not nav.go(wp['x'], wp['y'], yaw, f'point {i + 1}'):
                    print('    giving up on this point, continuing')
        nav.dock_now(dock)
        print('Route finished.')
    except KeyboardInterrupt:
        print('\nCtrl+C - cancelling, robot stops')
        nav.cancelTask()
        time.sleep(0.5)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
