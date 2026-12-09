#!/usr/bin/env python3
"""激光 vs 地图 全局匹配，定位后发布 /initialpose。

用于：Nav2 启动后不知道狗在地图里的位置时，自动算出初始位姿。

用法：
  python3 ~/lite3_ws/tools/global_localize.py
  python3 ~/lite3_ws/tools/global_localize.py --map ~/lite3_ws/maps/lite3_grid
"""
import argparse
import math
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy import ndimage
from sensor_msgs.msg import LaserScan


def read_pgm(path):
    raw = open(path, 'rb').read()
    parts = []
    i = 0
    while len(parts) < 4:
        while raw[i:i + 1] == b'#':
            i = raw.index(b'\n', i) + 1
        j = i
        while raw[j:j + 1] not in b' \n\t':
            j += 1
        parts.append(raw[i:j])
        i = j + 1
    w, h = int(parts[1]), int(parts[2])
    img = np.frombuffer(raw[i:i + w * h], dtype=np.uint8).reshape(h, w).astype(np.float32)
    # PGM 第 0 行是图像顶部（地图最大 y），翻转让 row 0 对应最小 y
    return np.flipud(img), w, h


def get_scan(node):
    data = {}
    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(LaserScan, '/scan', lambda m: data.setdefault('m', m), qos)
    t0 = time.time()
    while time.time() - t0 < 10 and 'm' not in data:
        rclpy.spin_once(node, timeout_sec=0.1)
    return data.get('m')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', default='/home/sugar/lite3_ws/maps/lite3_grid')
    parser.add_argument('--sigma', type=float, default=0.20)
    args = parser.parse_args()

    meta = yaml.safe_load(open(args.map + '.yaml'))
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'][:2]]
    img, w, h = read_pgm(args.map + '.pgm')
    if meta.get('negate', 0):
        img = 255 - img
    occ = img < 100
    free = img > 200

    dist = ndimage.distance_transform_edt(~occ) * res
    like = np.exp(-(dist / args.sigma) ** 2).astype(np.float32).ravel()

    rclpy.init()
    node = rclpy.create_node('global_localize')
    scan = get_scan(node)
    if scan is None:
        raise SystemExit('10 秒内没有收到 /scan，检查雷达与 pointcloud_to_laserscan')

    ranges = np.array(scan.ranges)
    ang = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    good = np.isfinite(ranges) & (ranges > 0.35) & (ranges < 12.0)
    pts = np.stack([ranges[good] * np.cos(ang[good]), ranges[good] * np.sin(ang[good])], axis=1)
    pts = pts[::max(1, len(pts) // 80)]
    print('使用激光点: %d' % len(pts))

    ys, xs = np.mgrid[0:h:4, 0:w:4]
    m = free[ys, xs]
    cy = ys[m].ravel().astype(np.int32)
    cx = xs[m].ravel().astype(np.int32)

    best = (-1.0, 0, 0, 0)
    for deg in range(-180, 180, 5):
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        rp = np.stack([pts[:, 0] * c - pts[:, 1] * s, pts[:, 0] * s + pts[:, 1] * c], axis=1)
        px = np.round(rp[:, 0] / res).astype(np.int32)
        py = np.round(rp[:, 1] / res).astype(np.int32)
        score = np.zeros(len(cy), dtype=np.float32)
        for k in range(len(px)):
            X = cx + px[k]
            Y = cy + py[k]
            ok = (X >= 0) & (X < w) & (Y >= 0) & (Y < h)
            score += np.where(ok, like[np.where(ok, Y * w + X, 0)], 0.0)
        j = int(np.argmax(score))
        if score[j] > best[0]:
            best = (float(score[j]), int(cx[j]), int(cy[j]), deg)

    sc, bx, by, bdeg = best
    fine = (-1.0, bx, by, bdeg)
    for deg in np.arange(bdeg - 5, bdeg + 5.01, 1.0):
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        rp = np.stack([pts[:, 0] * c - pts[:, 1] * s, pts[:, 0] * s + pts[:, 1] * c], axis=1)
        px = rp[:, 0] / res
        py = rp[:, 1] / res
        for dx in np.arange(bx - 4, bx + 4.01, 1):
            for dy in np.arange(by - 4, by + 4.01, 1):
                X = np.round(px + dx).astype(np.int32)
                Y = np.round(py + dy).astype(np.int32)
                if not ((X >= 0) & (X < w) & (Y >= 0) & (Y < h)).all():
                    continue
                v = float(like[Y * w + X].sum())
                if v > fine[0]:
                    fine = (v, dx, dy, deg)

    sc, fx, fy, fdeg = fine
    x = ox + fx * res
    y = oy + fy * res
    yaw = math.radians(fdeg)
    print('匹配结果: x=%.2f y=%.2f yaw=%.1fdeg 得分=%.1f/%d' % (x, y, fdeg, sc, len(pts)))

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.25
    cov[14] = cov[21] = cov[28] = 0.05
    cov[35] = 0.05
    msg.pose.covariance = cov

    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    for _ in range(20):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.25)
    print('已发布 /initialpose')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
