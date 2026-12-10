#!/usr/bin/env python3
"""Lite3 姿态控制：站立 <-> 趴下。

协议来源（Robonix Lite3 运动原语）：
  robonix-deployments/.../lite3_quadruped/backends/hardware.py
    stand / sit -> UDP 0x21010202（同一个包，切换语义）
    init        -> 0x21010C03
    heartbeat   -> 0x21040001（10Hz）

注意：0x21010202 是「切换」指令，不是「趴下」专用。
  站着发一次 -> 趴下；趴着再发一次 -> 站起来。
  所以下发前请确认狗当前姿态，脚本会打印 basic_state 并留 3 秒可 Ctrl-C 取消。

用法：
  python3 tools/posture.py --status      # 只读状态，不发送
  python3 tools/posture.py lie           # 切换姿态（当前站着 -> 趴下）
  python3 tools/posture.py stand         # 切换姿态（当前趴着 -> 站立）
  python3 tools/posture.py stand --hold  # 站起来并保持心跳（不退出）
  python3 tools/posture.py --force lie   # 跳过确认倒计时

重要：狗在 SDK 模式下需要持续 10Hz 心跳，心跳一停就会自动趴下。
  只用本脚本时加 --hold 才能保持站立；跑导航栈时由 heartbeat.py 持续心跳。
"""
from __future__ import annotations

import argparse
import socket
import struct
import sys
import threading
import time

DEFAULT_IP = "192.168.1.120"
DEFAULT_PORT = 43893

CMD_POSTURE = 0x21010202   # 站立 <-> 趴下（切换）
CMD_INIT = 0x21010C03      # 切到 SDK 控制模式
CMD_HEARTBEAT = 0x21040001 # 心跳

BASIC_STATE_HINT = {
    0: "未知/初始",
    1: "趴下/阻尼（推测）",
    6: "站立（推测）",
}


def pack_cmd(cmd_code: int, size: int = 0, typ: int = 0) -> bytes:
    """MotionSimpleCMD 的 UDP 载荷：三个 int32，共 12 字节。"""
    return struct.pack("<III", cmd_code, size, typ)


class Link:
    def __init__(self, ip: str, port: int):
        self.addr = (ip, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._hb_stop = threading.Event()
        self._hb_thread: threading.Thread | None = None

    def send(self, code: int) -> None:
        self.sock.sendto(pack_cmd(code), self.addr)

    def start_heartbeat(self) -> None:
        def loop():
            while not self._hb_stop.is_set():
                try:
                    self.send(CMD_HEARTBEAT)
                except OSError:
                    pass
                time.sleep(0.1)

        self._hb_thread = threading.Thread(target=loop, daemon=True)
        self._hb_thread.start()

    def stop(self) -> None:
        self._hb_stop.set()
        if self._hb_thread is not None:
            self._hb_thread.join(timeout=0.5)
        self.sock.close()


def read_status(timeout: float = 3.0):
    """可选：通过 /chassis/status 读电量与 basic_state。ROS 不可用时返回 None。"""
    try:
        import rclpy
        from transfer_interfaces.msg import RobotStatus
    except Exception:
        return None

    box = {}
    try:
        rclpy.init()
        node = rclpy.create_node("posture_status_reader")

        def cb(msg):
            box.setdefault("msg", msg)

        node.create_subscription(RobotStatus, "/chassis/status", cb, 10)
        end = time.time() + timeout
        while time.time() < end and "msg" not in box:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
    except Exception:
        return None
    return box.get("msg")


def print_status(msg) -> None:
    if msg is None:
        print("状态：未读到 /chassis/status（导航栈没起或 ROS 环境没 source）")
        return
    hint = BASIC_STATE_HINT.get(msg.basic_state, "未知")
    print(
        "状态：battery=%.0f%%  basic_state=%d (%s)  motion_state=%d  error_state=%d"
        % (msg.battery_level, msg.basic_state, hint, msg.motion_state, msg.error_state)
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Lite3 站立/趴下姿态控制")
    ap.add_argument("posture", nargs="?", choices=["lie", "stand", "toggle"], default="toggle",
                    help="lie=趴下, stand=站立（两者都是发送同一个切换指令）")
    ap.add_argument("--status", action="store_true", help="只读状态，不发送指令")
    ap.add_argument("--force", action="store_true", help="跳过 3 秒确认倒计时")
    ap.add_argument("--ip", default=DEFAULT_IP)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--no-init", action="store_true", help="不先发 init（狗已在 SDK 模式时可省）")
    ap.add_argument("--hold", action="store_true",
                    help="发完姿态后保持 10Hz 心跳不退出（Ctrl-C 结束），否则狗会因心跳超时自动趴下")
    args = ap.parse_args()

    msg = read_status()
    print_status(msg)
    if args.status:
        return 0

    print("指令：0x21010202 是姿态切换（站立 <-> 趴下），发送一次只切换一次。")
    if not args.force:
        print("3 秒后发送，按 Ctrl-C 取消 ...")
        for i in (3, 2, 1):
            print("  %d" % i, flush=True)
            time.sleep(1)

    link = Link(args.ip, args.port)
    link.start_heartbeat()
    try:
        if not args.no_init:
            link.send(CMD_INIT)
            time.sleep(0.2)
        link.send(CMD_POSTURE)
        print("已发送姿态切换指令 -> %s:%d" % (args.ip, args.port))
        time.sleep(2.5)
        if args.hold:
            print("保持心跳中（10Hz），按 Ctrl-C 结束。结束后狗会在几秒内自动趴下。")
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                print("\n已停止心跳。")
    finally:
        link.stop()

    after = read_status()
    print_status(after)
    print("完成。如果姿态没变化，确认：狗在站立位、没有导航目标在执行、手机 App 未占用控制。")
    if not args.hold:
        print("提示：脚本退出后心跳停止，狗会因心跳超时自动趴下；需要保持站立请加 --hold。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
