#!/usr/bin/env python3
"""Lite3 自动巡航：按航点顺序导航，支持到点停留与循环。

依赖：Nav2 已启动（nav2_lite3.launch.py），AMCL 已定位。

用法：
  source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
  python3 ~/lite3_ws/tools/patrol.py
  python3 ~/lite3_ws/tools/patrol.py --loop
  python3 ~/lite3_ws/tools/patrol.py --file ~/lite3_ws/config/patrol_waypoints.yaml

航点文件格式：
  waypoints:
    - {x: 0.0, y: 0.0, yaw: 0.0, wait: 2.0}
"""
import argparse
import math
import time

import yaml
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def run_once(nav, waypoints):
    for i, wp in enumerate(waypoints, 1):
        goal = make_pose(nav, wp['x'], wp['y'], wp.get('yaw', 0.0))
        print('[patrol] -> #%d (%.2f, %.2f, %.2f)' % (i, wp['x'], wp['y'], wp.get('yaw', 0.0)))
        nav.goToPose(goal)

        last = None
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb is not None:
                left = fb.distance_remaining
                if last is None or abs(left - last) > 0.2:
                    print('[patrol]    剩余 %.2f m' % left)
                    last = left
            time.sleep(0.2)

        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            print('[patrol] 到达 #%d' % i)
        else:
            print('[patrol] #%d 失败: %s' % (i, result))
            return False

        wait = float(wp.get('wait', 0.0))
        if wait > 0:
            print('[patrol] 停留 %.1f s' % wait)
            time.sleep(wait)
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--file', default='/home/sugar/lite3_ws/config/patrol_waypoints.yaml')
    parser.add_argument('--loop', action='store_true', help='无限循环')
    args = parser.parse_args()

    waypoints = yaml.safe_load(open(args.file))['waypoints']
    if not waypoints:
        raise SystemExit('航点为空: ' + args.file)

    rclpy.init()
    nav = BasicNavigator()
    # 注意：不要用 nav.waitUntilNav2Active()——它会反复发布 (0,0,0) 初始位姿，
    # 把已经定位好的 AMCL 冲掉，而且它等 /amcl_pose 的 QoS 与 AMCL 不兼容。
    print('[patrol] 等待 Nav2 导航服务 ...')
    while not nav.nav_to_pose_client.wait_for_server(timeout_sec=1.0):
        print('[patrol]   等待 navigate_to_pose 就绪 ...')
    print('[patrol] Nav2 就绪，共 %d 个航点' % len(waypoints))

    while True:
        if not run_once(nav, waypoints):
            print('[patrol] 中止')
            break
        if not args.loop:
            print('[patrol] 全部完成')
            break
        print('[patrol] 一轮完成，重新开始')


if __name__ == '__main__':
    main()
