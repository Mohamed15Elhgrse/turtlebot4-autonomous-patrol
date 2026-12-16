#!/usr/bin/env python3
"""Record route points clicked in RViz ("Publish Point" tool) into route.yaml.

Run:  source /opt/ros/jazzy/setup.bash && python3 record_route.py
In RViz: click "Publish Point" in the toolbar, then click a spot on the map.
Repeat for each point, in the order the robot should visit them.
Ctrl+C when finished -> saves route.yaml
"""
import math
import os

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'route.yaml')


class Recorder(Node):
    def __init__(self):
        super().__init__('route_recorder')
        self.points = []
        self.create_subscription(PointStamped, '/clicked_point', self.on_point, 10)
        print('Ready. In RViz: "Publish Point" -> click the map. Ctrl+C to save.\n')

    def on_point(self, m):
        x, y = round(m.point.x, 2), round(m.point.y, 2)
        if self.points:
            px, py = self.points[-1]['x'], self.points[-1]['y']
            print(f'  ({math.hypot(x - px, y - py):.1f} m from previous)')
        self.points.append({'x': x, 'y': y})
        print(f'Point {len(self.points)}: x={x}  y={y}')
        self.save()

    def save(self):
        with open(OUT, 'w') as f:
            yaml.safe_dump({'frame': 'map', 'waypoints': self.points}, f, sort_keys=False)


def main():
    rclpy.init()
    node = Recorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.save()
    print(f'\nSaved {len(node.points)} points to {OUT}')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
