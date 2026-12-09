#!/usr/bin/env python3
import json
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

OUT = '/home/sugar/live_map.json'
TMP = OUT + '.tmp'


class Live(Node):
    def __init__(self):
        super().__init__('live_map')
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(PointCloud2, '/cloud_map', self.cb, qos)

    def cb(self, msg):
        try:
            pts = [[round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2)]
                   for p in point_cloud2.read_points(
                       msg, field_names=('x', 'y', 'z'), skip_nans=True)]
            payload = json.dumps({'n': len(pts), 'points': pts})
            tmp = f'{OUT}.{os.getpid()}.tmp'
            with open(tmp, 'w') as f:
                f.write(payload)
            os.replace(tmp, OUT)
            print(f'updated {len(pts)} points', flush=True)
        except Exception as e:
            print(f'ERR {type(e).__name__}: {e}', flush=True)


def main():
    rclpy.init()
    node = Live()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
