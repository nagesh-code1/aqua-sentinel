#!/usr/bin/env python3
"""Compose a demo video while a mission runs (sim time, so it is smooth on any laptop).

Frame (1920x1080): overview camera | front camera + live SLAM map | telemetry & hazards panel.
One frame per 0.2 s of sim time, written at 15 fps (3x speed-up).
Usage: python3 record_demo.py <out.mp4> [max_sim_seconds]
"""
import json
import sys
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

W, H = 1920, 1080
BG = (22, 17, 14)
PANEL = (34, 27, 22)
LINE = (60, 49, 42)
TEXT = (243, 237, 230)
DIM = (158, 148, 139)
LEVEL_COL = [(80, 185, 63), (34, 153, 210), (62, 136, 240), (73, 81, 248)]   # BGR ok/caution/warning/danger
LEVELS = ['OK', 'CAUTION', 'WARNING', 'DANGER']


def to_bgr(msg):
    img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, -1)
    return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)


def put(img, text, org, scale=0.7, col=TEXT, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, thick, cv2.LINE_AA)


class Recorder(Node):
    def __init__(self, out, max_s):
        super().__init__('demo_recorder', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.overview = self.cam = self.map = None
        self.state = {}
        self.create_subscription(Image, '/overview/image', lambda m: setattr(self, 'overview', m), qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', lambda m: setattr(self, 'cam', m), qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/mission/state', self.on_state, 10)
        self.writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), 15, (W, H))
        self.max_s = max_s
        self.last_frame_t = None
        self.frames = 0
        self.done_frames = 0

    def on_state(self, m):
        self.state = json.loads(m.data)

    def map_panel(self, w, h):
        out = np.full((h, w, 3), (48, 48, 48), np.uint8)
        if self.map is None:
            put(out, 'waiting for SLAM map...', (20, h // 2), 0.7, DIM)
            return out
        m = self.map
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.full(g.shape + (3,), 60, np.uint8)
        img[g == 0] = (225, 225, 225)
        img[g > 50] = (20, 20, 20)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        sc = min(w / g.shape[1], h / g.shape[0])
        img = cv2.resize(img, (int(g.shape[1] * sc), int(g.shape[0] * sc)), interpolation=cv2.INTER_NEAREST)

        def px(x, y):
            return int((x - ox) / res * sc), int((y - oy) / res * sc)
        pts = self.state.get('path') or []
        for a, b in zip(pts, pts[1:]):
            cv2.line(img, px(*a), px(*b), (247, 129, 47), 2, cv2.LINE_AA)
        for hz in self.state.get('hazards', []):
            c = px(hz['x'], hz['y'])
            r = max(6, int(1.2 / res * sc))
            ov = img.copy()
            cv2.circle(ov, c, r, LEVEL_COL[hz['level']], -1)
            img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
            cv2.circle(img, c, r, LEVEL_COL[hz['level']], 2, cv2.LINE_AA)
        if self.state.get('pose'):
            cv2.circle(img, px(*self.state['pose']), 7, (255, 255, 255), -1, cv2.LINE_AA)
        img = cv2.flip(img, 0)
        y0, x0 = (h - img.shape[0]) // 2, (w - img.shape[1]) // 2
        out[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
        return out

    def telemetry_panel(self, w, h):
        p = np.full((h, w, 3), PANEL, np.uint8)
        s = self.state
        r = s.get('readings', {})
        lv = {f['metric']: LEVELS.index(f['level']) for f in s.get('findings', [])}
        items = [('H2S', 'h2s_ppm', '{:.1f} ppm'), ('CH4', 'ch4_lel_pct', '{:.1f} %LEL'), ('CO', 'co_ppm', '{:.1f} ppm'),
                 ('O2', 'o2_pct', '{:.2f} %'), ('Water', 'water_depth_m', '{:.0f} cm'), ('Air temp', 'temperature_c', '{:.1f} C')]
        for k, (name, key, fmt) in enumerate(items):
            x, y = 30 + (k % 3) * 300, 50 + (k // 3) * 95
            cv2.rectangle(p, (x, y - 30), (x + 280, y + 50), BG, -1)
            cv2.circle(p, (x + 18, y - 8), 7, LEVEL_COL[lv.get(key, 0)], -1, cv2.LINE_AA)
            put(p, name, (x + 34, y - 2), 0.6, DIM)
            val = r.get(key)
            if key == 'water_depth_m' and val is not None:
                val *= 100
            put(p, fmt.format(val) if val is not None else '-', (x + 14, y + 36), 1.0, TEXT, 2)
        # mission column
        x = 960
        put(p, 'MISSION', (x, 30), 0.6, DIM)
        dec = s.get('decision', '-')
        col = (63, 140, 31) if dec == 'CONTINUE' else (18, 58, 138)
        cv2.rectangle(p, (x, 45), (x + 330, 95), col, -1)
        put(p, dec, (x + 14, 80), 0.9, TEXT, 2)
        put(p, f"{s.get('state', '-')}   t = {s.get('elapsed_s', 0):.0f} s   driven {s.get('distance_m', 0):.0f} m   "
               f"battery {100 * s.get('battery', 1):.1f} %", (x, 130), 0.62, TEXT)
        risk = s.get('risk', 0) or 0
        put(p, f'RISK {risk:.0f}/100', (x, 170), 0.62, DIM)
        cv2.rectangle(p, (x + 130, 156), (x + 910, 174), BG, -1)
        cv2.rectangle(p, (x + 130, 156), (x + 130 + int(7.8 * risk), 174), LEVEL_COL[min(3, int(risk // 34))], -1)
        put(p, 'DETECTED HAZARDS', (x, 215), 0.6, DIM)
        for k, hz in enumerate(s.get('hazards', [])[-4:]):
            y = 245 + k * 28
            put(p, f"{hz['type']:<14} {LEVELS[hz['level']]:<8} peak {hz['peak']:.2f}  at ({hz['x']:.1f}, {hz['y']:.1f})",
                (x, y), 0.6, LEVEL_COL[hz['level']])
        if not s.get('hazards'):
            put(p, 'none yet', (x, 245), 0.6, DIM)
        return p

    def compose(self):
        f = np.full((H, W, 3), BG, np.uint8)
        put(f, 'AQUA-SENTINEL  |  autonomous underground drain inspection  |  ROS 2 Jazzy + Gazebo Harmonic',
            (24, 38), 0.85, TEXT, 2)
        put(f, 'sim playback 3x', (W - 230, 38), 0.65, DIM)
        if self.overview is not None:
            f[60:780, 0:1280] = cv2.resize(to_bgr(self.overview), (1280, 720))
        put(f, 'OVERVIEW CAMERA', (16, 88), 0.6, (255, 255, 255), 2)
        if self.cam is not None:
            f[60:420, 1280:1920] = cv2.resize(to_bgr(self.cam), (640, 360))
        put(f, 'ROVER FRONT CAMERA', (1296, 88), 0.6, (255, 255, 255), 2)
        f[420:780, 1280:1920] = self.map_panel(640, 360)
        put(f, 'LIVE SLAM MAP + HAZARDS', (1296, 446), 0.6, (255, 255, 255), 2)
        cv2.line(f, (1280, 60), (1280, 780), LINE, 2)
        cv2.line(f, (1280, 420), (1920, 420), LINE, 2)
        f[780:1080, :] = self.telemetry_panel(W, 300)
        return f

    def run(self):
        wall_end = time.time() + 30 * 60
        while time.time() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.05)
            t = self.get_clock().now().nanoseconds * 1e-9
            if t <= 0 or self.overview is None:
                continue
            if self.last_frame_t is None or t - self.last_frame_t >= 0.2:
                self.last_frame_t = t
                self.writer.write(self.compose())
                self.frames += 1
            if self.state.get('state') == 'COMPLETE':
                self.done_frames += 1
                if self.done_frames > 400:      # hold the final screen a few seconds
                    break
            if t > self.max_s:
                break
        self.writer.release()
        print(f'wrote {self.frames} frames')


def main():
    rclpy.init()
    r = Recorder(sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 400.0)
    r.run()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
