#!/usr/bin/env python3
"""Watch the robot's screen: log what it shows vs. the real battery, and flag when it freezes.

Run:  source /opt/ros/jazzy/setup.bash && python3 screen_watchdog.py
Log:  screen_watchdog.log (next to this script)
"""
import os
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState
from turtlebot4_msgs.msg import UserDisplay

LOG = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'screen_watchdog.log')

rclpy.init()
n = rclpy.create_node('screen_watchdog')
state = {'screen': None, 'screen_t': 0.0, 'batt': None}


def on_display(m):
    try:
        b = float(str(m.battery).strip().rstrip('%'))
    except ValueError:
        b = -1.0
    state['screen'], state['screen_t'] = (m.ip.strip(), b), time.time()


def on_batt(m):
    state['batt'] = m.percentage * 100


n.create_subscription(UserDisplay, '/hmi/display', on_display, qos_profile_sensor_data)
n.create_subscription(BatteryState, '/battery_state', on_batt, qos_profile_sensor_data)

last_log = 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.5)
    if time.time() - last_log < 60:
        continue
    last_log = time.time()
    scr, real = state['screen'], state['batt']
    age = time.time() - state['screen_t']
    if scr is None or age > 30:
        status = 'NO SCREEN DATA'
    elif scr[0] in ('', 'unknown') or (real is not None and abs(scr[1] - real) > 3):
        status = 'SCREEN WRONG'
    else:
        status = 'OK'
    line = (f'{time.strftime("%F %T")} {status:14s} screen={scr} '
            f'real={real:.0f}%' if real is not None else
            f'{time.strftime("%F %T")} {status:14s} screen={scr} real=?')
    print(line, flush=True)
    with open(LOG, 'a') as f:
        f.write(line + '\n')
