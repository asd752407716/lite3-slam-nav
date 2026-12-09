#!/usr/bin/env python3
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class Saver(Node):
    def __init__(self):
        super().__init__('cloud_saver')
        qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(PointCloud2, '/cloud_map', self.cb, qos)
        self.done = False

    def cb(self, msg):
        pts = list(point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True))
        with open('/home/sugar/lite3_map.pcd', 'w') as f:
            f.write('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n')
            f.write('FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
            f.write(f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n')
            f.write(f'POINTS {len(pts)}\nDATA ascii\n')
            for p in pts:
                f.write(f'{float(p[0]):.4f} {float(p[1]):.4f} {float(p[2]):.4f}\n')
        print(f'SAVED {len(pts)} points -> /home/sugar/lite3_map.pcd')
        self.done = True


def main():
    rclpy.init()
    node = Saver()
    t0 = time.time()
    while rclpy.ok() and not node.done and time.time() - t0 < 25:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not node.done:
        print('TIMEOUT: no cloud_map received')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
