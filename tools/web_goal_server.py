#!/usr/bin/env python3
"""网页点击导航服务器。

替代 `python3 -m http.server`：除了静态文件，还提供三个接口：

  GET  /mapinfo.json   -> 地图尺寸/分辨率/原点（读 lite3_grid.yaml）
  GET  /pose           -> 当前 AMCL 位姿 {x,y,yaw}
  POST /goal  {"x":1.2,"y":0.5}  -> 发送 NavigateToPose 目标

用法（必须先 source ROS 环境）：
  source /opt/ros/humble/setup.bash && source ~/lite3_ws/install/setup.bash
  python3 ~/lite3_ws/tools/web_goal_server.py

然后浏览器打开 http://<Jetson-IP>:8080/lite3_map_live.html
点击右下角小地图即可让狗导航到该点。
"""
import json
import math
import os
import queue
import socket
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import yaml
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import Twist

ROOT = '/home/sugar'
PORT = 8080
MAP_YAML = '/home/sugar/lite3_ws/maps/lite3_grid.yaml'
PGM_URL = '/lite3_ws/maps/lite3_grid.pgm'


def read_map_info():
    with open(MAP_YAML) as f:
        cfg = yaml.safe_load(f)
    info = {
        'resolution': float(cfg['resolution']),
        'origin': [float(v) for v in cfg['origin'][:2]],
        'pgm': PGM_URL,
        'image': os.path.basename(cfg['image']),
    }
    # 从 PGM 头读宽高
    with open(os.path.join(ROOT, PGM_URL.lstrip('/')), 'rb') as f:
        tokens = []
        while len(tokens) < 4:
            line = f.readline()
            if not line:
                break
            line = line.split(b'#')[0]
            tokens += line.split()
        # P5, w, h, maxval
        info['width'] = int(tokens[1])
        info['height'] = int(tokens[2])
    return info


class NavNode(Node):
    def __init__(self):
        super().__init__('web_goal_server')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.goal_queue = queue.Queue()
        self.last_status = 'idle'
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # 巡逻状态：busy=当前是否有一个目标在执行
        self.busy = False
        self.gh = None
        self.mode = 'idle'            # idle | single | patrol
        self.patrol_active = False
        self.patrol_points = []
        self.patrol_idx = 0
        self.patrol_loop = True
        self.patrol_dwell = 1.5
        self.wait_until = 0.0
        self.pending_cmd = None
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.estop_until = 0.0
        self.create_timer(0.2, self._tick)
        self.create_timer(0.05, self._estop_pub)

    def get_pose(self):
        """从 TF 取 map→base_link，返回 (x, y, yaw)，失败返回 None。"""
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', Time())
        except Exception:  # noqa: BLE001
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return t.x, t.y, yaw

    def submit(self, x, y):
        self.goal_queue.put(('single', float(x), float(y)))

    def start_patrol(self, points, loop=True, dwell=1.5):
        self.goal_queue.put(('patrol', points, bool(loop), float(dwell)))

    def stop(self):
        self.goal_queue.put(('stop',))

    def emergency_stop(self):
        """紧急停止：取消当前目标 + 连续发布零速度。"""
        self.goal_queue.put(('estop',))

    def _estop_pub(self):
        now = self.get_clock().now().nanoseconds / 1e9
        if now < self.estop_until:
            self.cmd_pub.publish(Twist())

    def patrol_state(self):
        return {
            'active': self.patrol_active,
            'index': min(self.patrol_idx + 1, len(self.patrol_points)) if self.patrol_active else 0,
            'total': len(self.patrol_points),
            'loop': self.patrol_loop,
            'mode': self.mode,
            'status': self.last_status,
        }

    # ---------- 命令处理（ROS 线程内） ----------
    def _tick(self):
        try:
            cmd = self.goal_queue.get_nowait()
        except queue.Empty:
            cmd = None
        if cmd is not None:
            self._handle_cmd(cmd)
        # 巡逻：上一个点已完成，等待停留时间后发下一个
        if (self.patrol_active and not self.busy
                and self.get_clock().now().nanoseconds / 1e9 >= self.wait_until):
            self._send_next_patrol()

    def _handle_cmd(self, cmd):
        kind = cmd[0]
        if self.busy and kind not in ('stop', 'estop'):
            # 有目标在执行：先取消，等结果回调后再执行新命令
            self.pending_cmd = cmd
            if self.gh is not None:
                self.gh.cancel_goal_async()
            return
        if kind == 'estop':
            self.patrol_active = False
            self.mode = 'idle'
            self.pending_cmd = None
            self.last_status = '紧急停止'
            self.estop_until = self.get_clock().now().nanoseconds / 1e9 + 1.5
            self.cmd_pub.publish(Twist())
            if self.gh is not None:
                self.gh.cancel_goal_async()
            self.get_logger().warn('EMERGENCY STOP')
            return
        if kind == 'stop':
            self.patrol_active = False
            self.mode = 'idle'
            self.pending_cmd = None
            self.last_status = 'stopped'
            if self.gh is not None:
                self.gh.cancel_goal_async()
            return
        if kind == 'single':
            self.patrol_active = False
            self.mode = 'single'
            self._send_goal(cmd[1], cmd[2], 0.0)
            return
        if kind == 'patrol':
            _, points, loop, dwell = cmd
            if not points:
                self.last_status = 'patrol: no points'
                return
            self.patrol_points = [{'x': float(p['x']), 'y': float(p['y'])} for p in points]
            self.patrol_loop = loop
            self.patrol_dwell = dwell
            self.patrol_idx = 0
            self.patrol_active = True
            self.mode = 'patrol'
            self.wait_until = 0.0
            self._send_next_patrol()

    def _send_next_patrol(self):
        if not self.patrol_active:
            return
        n = len(self.patrol_points)
        if self.patrol_idx >= n:
            if not self.patrol_loop:
                self.patrol_active = False
                self.mode = 'idle'
                self.last_status = 'patrol 完成'
                return
            self.patrol_idx = 0
        p = self.patrol_points[self.patrol_idx]
        nxt = self.patrol_points[(self.patrol_idx + 1) % n]
        yaw = math.atan2(nxt['y'] - p['y'], nxt['x'] - p['x'])
        self._send_goal(p['x'], p['y'], yaw)

    def _send_goal(self, x, y, yaw):
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.last_status = 'no action server (Nav2 未启动?)'
            self.patrol_active = False
            self.mode = 'idle'
            self.get_logger().warn(self.last_status)
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.busy = True
        send = self.client.send_goal_async(goal)
        send.add_done_callback(self._on_accepted)
        if self.mode == 'patrol':
            self.last_status = f"patrol {self.patrol_idx + 1}/{len(self.patrol_points)} 发送"
        else:
            self.last_status = f'sent ({x:.2f}, {y:.2f})'
        self.get_logger().info(f'goal sent: {x:.2f}, {y:.2f} yaw={yaw:.2f}')

    def _on_accepted(self, future):
        try:
            gh = future.result()
        except Exception as exc:  # noqa: BLE001
            self.busy = False
            self.last_status = f'error: {exc}'
            return
        if not gh.accepted:
            self.busy = False
            self.last_status = 'rejected'
            self.get_logger().info('goal rejected')
            if self.pending_cmd is not None:
                cmd = self.pending_cmd
                self.pending_cmd = None
                self._handle_cmd(cmd)
                return
            if self.mode == 'patrol':
                self.patrol_active = False
                self.mode = 'idle'
            return
        self.gh = gh
        gh.get_result_async().add_done_callback(self._on_result)

    def _on_result(self, future):
        try:
            status = future.result().status
        except Exception as exc:  # noqa: BLE001
            self.busy = False
            self.last_status = f'error: {exc}'
            return
        self.busy = False
        self.gh = None
        if self.pending_cmd is not None:
            cmd = self.pending_cmd
            self.pending_cmd = None
            self._handle_cmd(cmd)
            return
        if self.mode == 'patrol' and self.patrol_active:
            if status == 4:
                self.patrol_idx += 1
                if self.patrol_idx >= len(self.patrol_points):
                    if self.patrol_loop:
                        self.patrol_idx = 0
                        self.last_status = 'patrol 一轮完成，继续'
                    else:
                        self.patrol_active = False
                        self.mode = 'idle'
                        self.last_status = 'patrol 完成'
                        return
                else:
                    self.last_status = f'patrol {self.patrol_idx}/{len(self.patrol_points)} 到达'
                self.wait_until = self.get_clock().now().nanoseconds / 1e9 + self.patrol_dwell
            else:
                self.patrol_active = False
                self.mode = 'idle'
                self.last_status = f'patrol 中止 code={status}'
            return
        if self.mode == 'idle':
            return
        self.last_status = 'succeeded' if status == 4 else f'finished(code={status})'
        self.get_logger().info(f'goal {self.last_status}')


class Handler(SimpleHTTPRequestHandler):
    node = None
    info = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=ROOT, **kwargs)

    def log_message(self, fmt, *args):
        pass

    def _json(self, payload, code=200):
        body = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith('/mapinfo.json'):
            return self._json(self.info)
        if self.path.startswith('/patrol'):
            return self._json(self.node.patrol_state())
        if self.path.startswith('/pose'):
            p = self.node.get_pose()
            if p is None:
                return self._json({'ok': False})
            x, y, yaw = p
            return self._json({'ok': True, 'x': x, 'y': y, 'yaw': yaw,
                               'status': self.node.last_status})
        return super().do_GET()

    def do_POST(self):
        if self.path.split('?')[0] == '/stop':
            self.node.emergency_stop()
            return self._json({'ok': True, 'estop': True})
        if self.path.startswith('/patrol/stop'):
            self.node.stop()
            return self._json({'ok': True})
        if self.path.startswith('/patrol'):
            try:
                n = int(self.headers.get('Content-Length', 0))
                data = json.loads(self.rfile.read(n) or b'{}')
                points = data.get('points') or []
                pts = []
                for p in points:
                    pts.append({'x': float(p['x']), 'y': float(p['y'])})
                if not pts:
                    raise ValueError('points 为空')
                loop = bool(data.get('loop', True))
                dwell = float(data.get('dwell', 1.5))
            except Exception as exc:  # noqa: BLE001
                return self._json({'ok': False, 'error': str(exc)}, 400)
            self.node.start_patrol(pts, loop, dwell)
            return self._json({'ok': True, 'count': len(pts), 'loop': loop})
        if not self.path.startswith('/goal'):
            return self._json({'ok': False, 'error': 'not found'}, 404)
        try:
            n = int(self.headers.get('Content-Length', 0))
            data = json.loads(self.rfile.read(n) or b'{}')
            x, y = float(data['x']), float(data['y'])
        except Exception as exc:  # noqa: BLE001
            return self._json({'ok': False, 'error': str(exc)}, 400)
        self.node.submit(x, y)
        return self._json({'ok': True, 'x': x, 'y': y})


class DualStackServer(ThreadingHTTPServer):
    address_family = socket.AF_INET6
    daemon_threads = True

    def server_bind(self):
        try:
            self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        except OSError:
            pass
        return super().server_bind()


def main():
    rclpy.init()
    node = NavNode()
    info = read_map_info()
    Handler.node = node
    Handler.info = info

    srv = DualStackServer(('::', PORT), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'http://0.0.0.0:{PORT}/lite3_map_live.html  (map {info["width"]}x'
          f'{info["height"]} @ {info["resolution"]}m)')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        srv.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
