#!/usr/bin/env python3
"""给 AMCL 设置初始位姿（map 坐标系）。

用法：
  python3 ~/lite3_ws/tools/set_initial_pose.py -0.62 3.63 -1.38
  参数：x  y  yaw(弧度)
"""
import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped

x = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
yaw = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0

rclpy.init()
node = rclpy.create_node('set_initial_pose')
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.pose.pose.position.x = x
msg.pose.pose.position.y = y
msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
cov = [0.0] * 36
cov[0] = cov[7] = 0.25
cov[14] = cov[21] = cov[28] = 0.05
cov[35] = 0.05
msg.pose.covariance = cov

for _ in range(20):
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.25)

print('初始位姿已设置: x=%.2f y=%.2f yaw=%.2f' % (x, y, yaw))
node.destroy_node()
rclpy.shutdown()
