"""Mission control: fuses sensors -> hazard findings -> risk -> decision; logs hazards on the map;
ends the mission after `duration_s` (or low battery) and writes an inspection report.

Publishes /mission/command (to explorer), /mission/state (JSON for the dashboard).
Report: <report_dir>/<timestamp>/report.md + map.png + hazards.json
"""
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from aqua_interfaces.msg import GasReading, WaterLevel
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, Temperature
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from aqua_autonomy.risk import LEVELS, classify, decide, risk_score

MERGE_RADIUS = 2.0   # findings of the same hazard type within this distance are one hazard


class MissionControl(Node):
    def __init__(self):
        super().__init__('mission_control')
        self.declare_parameter('duration_s', 240.0)
        self.declare_parameter('report_dir', os.path.expanduser('~/aqua_reports'))
        self.duration = self.get_parameter('duration_s').value
        self.report_root = self.get_parameter('report_dir').value
        self.r = {}
        self.pose = None
        self.battery = 1.0
        self.map = None
        self.hazards = []            # dicts: type, metric, level, peak, x, y, first_t
        self.path = []
        self.decision = 'CONTINUE'
        self.state = 'EXPLORING'
        self.t0 = None
        self.last_avoid = -1e9
        self.distance = 0.0

        self.create_subscription(GasReading, '/gas', self.on_gas, 10)
        self.create_subscription(WaterLevel, '/water_level', lambda m: self.r.__setitem__('water_depth_m', m.depth_m), 10)
        self.create_subscription(Temperature, '/environment/temperature',
                                 lambda m: self.r.__setitem__('temperature_c', m.temperature), 10)
        self.create_subscription(BatteryState, '/battery', lambda m: setattr(self, 'battery', m.percentage), 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), map_qos)
        self.cmd = self.create_publisher(String, '/mission/command', 10)
        self.state_pub = self.create_publisher(String, '/mission/state', 10)
        self.create_timer(0.5, self.tick)

    def on_gas(self, m):
        self.r.update(h2s_ppm=m.h2s_ppm, ch4_lel_pct=m.ch4_lel_pct, co_ppm=m.co_ppm, o2_pct=m.o2_pct)

    def on_odom(self, m):
        # Hazard locations use the SLAM-corrected pose (map frame); wheel odometry drifts on skid-steer.
        p = m.pose.pose.position
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            p = t.transform.translation
        except Exception:  # map not available yet: fall back to odometry
            pass
        if self.pose is not None:
            self.distance += math.hypot(p.x - self.pose[0], p.y - self.pose[1])
        self.pose = (p.x, p.y)
        if not self.path or math.hypot(p.x - self.path[-1][0], p.y - self.path[-1][1]) > 0.2:
            self.path.append((p.x, p.y))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def record(self, findings, t):
        for f in findings:
            if f.level < 2 or self.pose is None:
                continue
            same = [h for h in self.hazards if h['type'] == f.hazard and
                    math.hypot(h['x'] - self.pose[0], h['y'] - self.pose[1]) < MERGE_RADIUS]
            if same:
                h = same[0]
                if f.level > h['level'] or (f.level == h['level'] and self._worse(f, h['peak'])):
                    h.update(level=f.level, peak=f.value, x=self.pose[0], y=self.pose[1])
            else:
                self.hazards.append({'type': f.hazard, 'metric': f.metric, 'level': f.level, 'peak': f.value,
                                     'x': self.pose[0], 'y': self.pose[1], 'first_t': round(t, 1)})
                self.get_logger().warn(f'HAZARD {LEVELS[f.level]} {f.hazard}: {f.metric}={f.value:.2f} '
                                       f'at ({self.pose[0]:.1f}, {self.pose[1]:.1f})')

    @staticmethod
    def _worse(f, peak):
        return f.value < peak if f.metric == 'o2_pct' else f.value > peak

    def tick(self):
        t = self.now()
        if t <= 0:
            return
        if self.t0 is None:
            self.t0 = t
        elapsed = t - self.t0
        findings = classify(self.r)
        risk = risk_score(findings)
        if self.state == 'EXPLORING':
            self.record(findings, elapsed)
            self.decision = decide(findings, self.battery)
            if self.decision in ('AVOID_AREA', 'REPORT_EMERGENCY') and t - self.last_avoid > 15.0:
                self.last_avoid = t
                self.cmd.publish(String(data='AVOID'))
            elif self.decision == 'RETURN_TO_BASE' or elapsed >= self.duration:
                self.state = 'COMPLETE'
                self.cmd.publish(String(data='STOP'))
                self.write_report(elapsed, reason='battery low' if self.decision == 'RETURN_TO_BASE' else 'time limit reached')
            else:
                self.cmd.publish(String(data='EXPLORE'))
        else:
            self.cmd.publish(String(data='STOP'))
        state = {'state': self.state, 'decision': self.decision, 'risk': risk, 'elapsed_s': round(elapsed, 1),
                 'duration_s': self.duration, 'battery': round(self.battery, 4), 'pose': self.pose,
                 'distance_m': round(self.distance, 1), 'readings': {k: round(v, 3) for k, v in self.r.items()},
                 'findings': [{'metric': f.metric, 'value': round(f.value, 2), 'level': f.label} for f in findings],
                 'hazards': self.hazards, 'path': self.path[-400:]}
        self.state_pub.publish(String(data=json.dumps(state)))

    # ------------------------------------------------------------ report
    def map_image(self, path):
        if self.map is None:
            return False
        m = self.map
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        img = np.full(g.shape + (3,), 205, np.uint8)
        img[g == 0] = (245, 245, 245)
        img[g > 50] = (40, 40, 40)
        res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y

        def px(x, y):
            return int((x - ox) / res), int((y - oy) / res)
        for a, b in zip(self.path, self.path[1:]):
            cv2.line(img, px(*a), px(*b), (200, 120, 30), 1)
        colours = {1: (0, 200, 255), 2: (0, 140, 255), 3: (0, 0, 230)}
        for h in self.hazards:
            cv2.circle(img, px(h['x'], h['y']), max(3, int(0.6 / res)), colours[h['level']], 2)
        img = cv2.flip(img, 0)
        img = cv2.resize(img, None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST)
        cv2.imwrite(path, img)
        return True

    def write_report(self, elapsed, reason):
        d = os.path.join(self.get_parameter('report_dir').value, time.strftime('%Y%m%d_%H%M%S'))
        os.makedirs(d, exist_ok=True)
        has_map = self.map_image(os.path.join(d, 'map.png'))
        with open(os.path.join(d, 'hazards.json'), 'w', encoding='utf-8') as fh:
            json.dump(self.hazards, fh, indent=2)
        known = 0
        if self.map is not None:
            known = sum(1 for v in self.map.data if v >= 0) * self.map.info.resolution ** 2
        lines = ['# AQUA-SENTINEL Inspection Report', '',
                 f'- Mission ended: {reason} after {elapsed:.0f} s (sim time)',
                 f'- Distance driven: {self.distance:.1f} m',
                 f'- Area mapped: {known:.0f} m²',
                 f'- Battery remaining: {100 * self.battery:.1f} %',
                 f'- Hazards found: {len(self.hazards)}', '',
                 '| # | Hazard | Severity | Peak | Location (x, y) | First seen (s) |', '|---|---|---|---|---|---|']
        for k, h in enumerate(sorted(self.hazards, key=lambda h: -h['level']), start=1):
            lines.append(f"| {k} | {h['type']} ({h['metric']}) | {LEVELS[h['level']]} | {h['peak']:.2f} | "
                         f"({h['x']:.1f}, {h['y']:.1f}) | {h['first_t']} |")
        if not self.hazards:
            lines.append('| - | none | - | - | - | - |')
        lines += ['', '## Recommendations']
        for h in self.hazards:
            if h['level'] >= 3:
                lines.append(f"- **{h['type']}** at ({h['x']:.1f}, {h['y']:.1f}): no human entry without "
                             'ventilation / breathing apparatus; schedule remediation.')
        if not any(h['level'] >= 3 for h in self.hazards):
            lines.append('- No DANGER-level hazards; routine inspection interval applies.')
        if has_map:
            lines += ['', '## Map (grey = unknown, dark = walls, blue = path, circles = hazards)', '', '![map](map.png)']
        with open(os.path.join(d, 'report.md'), 'w', encoding='utf-8') as fh:
            fh.write('\n'.join(lines) + '\n')
        self.report_dir = d
        self.get_logger().info(f'MISSION COMPLETE - report written to {d}')


def main():
    rclpy.init()
    n = MissionControl()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
