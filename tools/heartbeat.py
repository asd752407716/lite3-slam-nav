#!/usr/bin/env python3
"""Lite3 控制心跳。

高层协议要求上位机以约 10Hz 持续发送 0x21040001 心跳，
否则运动主机忽略 /cmd_vel 转发的速度指令（狗站着不动）。

用法：
  source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
  python3 ~/lite3_ws/tools/heartbeat.py
"""
import rclpy
from rclpy.node import Node
from transfer_interfaces.msg import MotionSimpleCMD


class Heartbeat(Node):
    def __init__(self):
        super().__init__('lite3_heartbeat')
        self.pub = self.create_publisher(MotionSimpleCMD, '/simple_cmd', 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.ticks = 0
        self.inited = False
        self.get_logger().info(
            'Lite3 heartbeat started (0x21040001 @10Hz, init 0x21010C03 after 2s)')

    def _send(self, code):
        msg = MotionSimpleCMD()
        msg.cmd_code = code
        msg.size = 0
        msg.type = 0
        self.pub.publish(msg)

    def tick(self):
        self.ticks += 1
        # 前 2 秒先发心跳，确保 motion_sender 已订阅；再发一次 init 切到 SDK 模式
        if not self.inited and self.ticks >= 20:
            self._send(0x21010C03)
            self.inited = True
            self.get_logger().info('sent init 0x21010C03 (SDK control mode)')
        self._send(0x21040001)


def main():
    rclpy.init()
    node = Heartbeat()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
