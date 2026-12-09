#!/usr/bin/env python3
"""激光斑点滤波：/scan_raw -> /scan

思路来自 Robonix 的 scan_filter_core：某个角度上的距离如果和左右各 2 个
邻域都不接近（差值 > 0.20m），就认为是被自身腿/机身/反光造成的孤立点，
把它置为 inf。配合 costmap 的 inf_is_valid=true，这些点会被当作"这里没
有障碍"用于清除，避免地图里出现一团假墙。

参数（环境变量）：
  SCAN_FILTER_WINDOW_BINS   邻域半宽（默认 2）
  SCAN_FILTER_MAX_DELTA     邻域距离差阈值，米（默认 0.20）
  SCAN_FILTER_MIN_NEIGHBORS 至少几个邻居才保留（默认 2）
"""
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

WINDOW_BINS = int(os.getenv('SCAN_FILTER_WINDOW_BINS', '2'))
MAX_DELTA = float(os.getenv('SCAN_FILTER_MAX_DELTA', '0.20'))
MIN_NEIGHBORS = int(os.getenv('SCAN_FILTER_MIN_NEIGHBORS', '2'))


def filter_ranges(ranges, range_min, range_max, window_bins, max_delta, min_neighbors):
    valid = [math.isfinite(v) and range_min <= v <= range_max for v in ranges]
    output = list(ranges)
    removed = 0
    size = len(ranges)
    for i, v in enumerate(ranges):
        if not valid[i]:
            continue
        neighbors = 0
        for off in range(-window_bins, window_bins + 1):
            j = i + off
            if off == 0 or j < 0 or j >= size:
                continue
            if valid[j] and abs(ranges[j] - v) <= max_delta:
                neighbors += 1
        if neighbors < min_neighbors:
            output[i] = math.inf
            removed += 1
    return output, removed


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_speckle_filter')
        self.pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.sub = self.create_subscription(
            LaserScan, '/scan_raw', self.cb, qos_profile_sensor_data)
        self.get_logger().info(
            f'scan filter: window={WINDOW_BINS} delta={MAX_DELTA} '
            f'min_neighbors={MIN_NEIGHBORS}')

    def cb(self, msg):
        out, removed = filter_ranges(
            msg.ranges, msg.range_min, msg.range_max,
            WINDOW_BINS, MAX_DELTA, MIN_NEIGHBORS)
        msg.ranges = out
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
