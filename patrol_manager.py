#!/usr/bin/env python3
"""TurtleBot 4 non-stop patrol, driven by the battery level.

Cycle:  (on the dock with battery <= CHARGE_BELOW: charge until full)
        -> undock -> repeat route.yaml while battery >= LOW_BATT -> dock -> repeat ... until stopped.
On the dock with battery above CHARGE_BELOW it leaves straight away.
Battery dropping below LOW_BATT interrupts the drive at once and sends the robot to the dock.
No battery data (Wi-Fi lost) -> it doesn't undock until the data is back.

Robot buttons (next to the screen), HOLD for 2 seconds (needs ros-jazzy-turtlebot4-msgs):
  button 3 = START patrol (doesn't skip charging)
  button 4 = STOP -> go back and dock, then wait for START

Run:  source /opt/ros/jazzy/setup.bash && python3 patrol_manager.py [--auto]
      --auto  start immediately (no button press needed)
Stop the program: Ctrl+C (robot stops where it is).
"""
import math
import os
import sys
import time

import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from irobot_create_msgs.action import Undock
from run_route import DOCK_FILE, HERE, Patrol

try:
    from turtlebot4_msgs.msg import UserButton
except ImportError:
    UserButton = None

ROUTE_FILE = os.path.join(HERE, 'route.yaml')
LOW_BATT = 0.20       # patrol while the battery is at least this, then go dock
CHARGE_BELOW = 0.60   # docked at or below this -> stay on the dock until full
FULL_BATT = 0.98      # counts as full (the Create 3 can stop charging just under 100%)
BATT_STALE = 30.0     # s without a battery message -> treat the level as unknown
HOLD_SEC = 2.0        # how long to hold a button
START_BTN, STOP_BTN = 2, 3   # index in UserButton.button[] -> hmi buttons 3 and 4


class Manager(Patrol):
    def __init__(self):
        super().__init__()
        self.battery = None
        self.batt_full = False      # charger reports "full"
        self.batt_t = 0.0
        self.patrolling = False     # True while driving the route (low battery may interrupt)
        self.low_req = False
        self.start_req = False
        self.stop_req = False
        self._pressed_at = [None] * 4
        self._fired = [False] * 4
        self.create_subscription(BatteryState, '/battery_state', self._batt_cb,
                                 qos_profile_sensor_data)
        self.screen_pub = self.create_publisher(String, '/hmi/display/message', 10)
        if UserButton is not None:
            # /hmi/buttons comes ~100x/s: waking Python for every message cost >50 % CPU.
            # The subscription sits on a node that is never spun; poll() reads it ~10x/s.
            self._btn_node = rclpy.create_node('patrol_buttons')
            self._btn_sub = self._btn_node.create_subscription(
                UserButton, '/hmi/buttons', lambda m: None, qos_profile_sensor_data)
        else:
            print('!! turtlebot4_msgs not installed - robot buttons disabled '
                  '(sudo apt install ros-jazzy-turtlebot4-msgs). Use --auto to start.')

    # ---------- inputs ----------
    def _batt_cb(self, m):
        self.battery, self.batt_t = m.percentage, time.time()
        self.batt_full = m.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_FULL
        if self.patrolling and m.percentage < LOW_BATT and not self.low_req:
            self.low_req = True
            self.abort = True          # interrupt the drive in progress

    def poll(self):
        if UserButton is None:
            return
        sub = self._btn_sub
        with sub.handle:
            for _ in range(10):          # drain what arrived since the last poll
                taken = sub.handle.take_message(sub.msg_type, sub.raw)
                if taken is None:
                    break
                self._btn_cb(taken[0])

    def _btn_cb(self, m):
        now = time.time()
        for i, down in enumerate(m.button):
            if down:
                if self._pressed_at[i] is None:
                    self._pressed_at[i], self._fired[i] = now, False
                elif not self._fired[i] and now - self._pressed_at[i] >= HOLD_SEC:
                    self._fired[i] = True
                    if i == START_BTN:
                        self.start_req = True
                        self.say('START pressed')
                    elif i == STOP_BTN:
                        self.stop_req = True
                        self.abort = True          # interrupt any drive in progress
                        self.say('STOP pressed')
            else:
                self._pressed_at[i] = None

    # ---------- helpers ----------
    def say(self, text):
        print(f'[{time.strftime("%H:%M:%S")}] {text}')
        self.screen_pub.publish(String(data=text[:20]))

    def batt_known(self):
        return self.battery is not None and time.time() - self.batt_t < BATT_STALE

    def batt_txt(self):
        return f'{self.battery * 100:.0f}%' if self.batt_known() else '?%'

    def wait_for_status(self):
        t0 = time.time()
        while (self.docked is None or self.battery is None) and time.time() - t0 < 15:
            self.spin_for(0.5)
        return self.docked is not None and self.battery is not None

    def undock_if_needed(self):
        if not self.docked:
            return True
        dock = yaml.safe_load(open(DOCK_FILE))['docked_pose']
        self.set_initial_pose(dock['x'], dock['y'], math.radians(dock['yaw_deg']))
        self.spin_for(1.0)
        res = self.run_action(self.undock_ac, Undock.Goal(), 'undock')
        self.spin_for(2.0)
        return res is not None and not res.is_docked

    # ---------- on the dock ----------
    def ready_to_leave(self):
        """On the dock: wait while the battery is unknown, and charge to full if it is
        <= CHARGE_BELOW. Off the dock: go now. False if STOP was pressed."""
        charging = False
        last = 0
        while True:
            if self.stop_req:
                return False
            self.start_req = False             # START doesn't skip charging
            if not self.docked:
                return True
            if self.batt_known():
                if not charging and self.battery > CHARGE_BELOW:
                    return True
                charging = True                # once charging, stay until full
                if self.battery >= FULL_BATT or self.batt_full:
                    self.say(f'Charged {self.batt_txt()}')
                    return True
            if time.time() - last > 30:
                self.say(f'CHARGING {self.batt_txt()}' if self.batt_known()
                         else 'NO BATTERY DATA')
                last = time.time()
            self.spin_for(1.0)

    # ---------- one patrol: undock -> route until low battery -> dock ----------
    def patrol_cycle(self, cycle):
        route = yaml.safe_load(open(ROUTE_FILE))['waypoints']
        dock = yaml.safe_load(open(DOCK_FILE))['docked_pose']
        self.abort = self.low_req = False
        self.say(f'Cycle {cycle} undock')
        if not self.undock_if_needed():
            self.say('UNDOCK FAILED')
            return False
        self.patrolling = True
        r = 0
        while route and not (self.stop_req or self.low_req):
            r += 1
            for i, wp in enumerate(route):
                if self.batt_known() and self.battery < LOW_BATT:
                    self.low_req = True
                if self.stop_req or self.low_req:
                    break
                nxt = route[(i + 1) % len(route)]
                yaw = math.atan2(nxt['y'] - wp['y'], nxt['x'] - wp['x'])
                self.say(f'R{r} P{i + 1}/{len(route)} {self.batt_txt()}')
                if not self.go(wp['x'], wp['y'], yaw, f'round {r} point {i + 1}'):
                    if self.stop_req or self.low_req:
                        break
                    print('    giving up on this point, continuing')
        self.patrolling = False
        if self.low_req:
            self.say(f'LOW BATT {self.batt_txt()} dock')
        self.abort = False          # allow driving back to the dock even after STOP/low battery
        self.say('Going to dock')
        ok = self.dock_now(dock)
        if ok:
            self.docked = True      # don't wait for /dock_status before deciding to charge
        self.say('Docked' if ok else 'HELP: dock me')
        return ok

    def wait_for_start(self):
        self.say('READY hold btn3')
        last = time.time()
        while not self.start_req:
            if time.time() - last > 60:
                self.say(f'READY {self.batt_txt()} btn3')
                last = time.time()
            self.spin_for(0.5)
        self.start_req = False

    def run(self, auto):
        if not self.wait_for_status():
            print('No dock/battery status from the robot - not starting (safety).')
            return
        if not auto:
            self.wait_for_start()
        cycle = 0
        while True:
            self.stop_req = False
            if not self.ready_to_leave():      # STOP while charging
                self.wait_for_start()
                continue
            cycle += 1
            ok = self.patrol_cycle(cycle)
            if self.stop_req or not ok:
                if not ok:
                    self.beep()
                self.wait_for_start()


def main():
    rclpy.init()
    m = Manager()
    print(f'Patrol manager: patrol while battery >= {LOW_BATT * 100:.0f}%, then dock; '
          f'on the dock at <= {CHARGE_BELOW * 100:.0f}% charge until full')
    try:
        m.run('--auto' in sys.argv)
    except KeyboardInterrupt:
        print('\nCtrl+C - stopping, robot stops where it is')
        m.cancelTask()
        time.sleep(0.5)
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
