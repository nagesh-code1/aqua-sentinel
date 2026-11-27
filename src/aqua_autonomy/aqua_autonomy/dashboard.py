"""Live web dashboard: http://localhost:8080  (map + path + hazards, camera, telemetry, decision).

Serves from a background thread; ROS callbacks keep the latest state, map PNG and camera JPEG.
"""
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

HTML = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dashboard.html')


class Dashboard(Node):
    def __init__(self):
        super().__init__('dashboard')
        self.declare_parameter('port', 8080)
        self.state = b'{}'
        self.map_png = None
        self.cam_jpg = None
        self.map_info = None
        self.lock = threading.Lock()
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.create_subscription(OccupancyGrid, '/map', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image, '/camera/image', self.on_cam, qos_profile_sensor_data)
        port = self.get_parameter('port').value
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, body, ctype):
                self.send_response(200)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                with node.lock:
                    routes = {'/api/state': (node.state, 'application/json'),
                              '/api/map.png': (node.map_png, 'image/png'),
                              '/api/camera.jpg': (node.cam_jpg, 'image/jpeg'),
                              '/api/map_info': (json.dumps(node.map_info or {}).encode(), 'application/json')}
                path = self.path.split('?')[0]
                if path in ('/', '/index.html'):
                    with open(HTML, 'rb') as fh:
                        return self._send(fh.read(), 'text/html; charset=utf-8')
                if path in routes and routes[path][0] is not None:
                    return self._send(*routes[path])
                self.send_response(404)
                self.end_headers()

        self.server = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.get_logger().info(f'dashboard on http://localhost:{port}')

    def on_state(self, m):
        with self.lock:
            self.state = m.data.encode()

    def on_map(self, m):
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.full(g.shape, 60, np.uint8)
        img[g == 0] = 225
        img[g > 50] = 15
        ok, png = cv2.imencode('.png', cv2.flip(img, 0))
        with self.lock:
            self.map_png = png.tobytes() if ok else None
            self.map_info = {'res': m.info.resolution, 'ox': m.info.origin.position.x,
                             'oy': m.info.origin.position.y, 'w': m.info.width, 'h': m.info.height}

    def on_cam(self, m):
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
        ok, jpg = cv2.imencode('.jpg', cv2.cvtColor(img, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 70])
        with self.lock:
            self.cam_jpg = jpg.tobytes() if ok else None


def main():
    rclpy.init()
    n = Dashboard()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.server.shutdown()
        n.destroy_node()
        rclpy.try_shutdown()
