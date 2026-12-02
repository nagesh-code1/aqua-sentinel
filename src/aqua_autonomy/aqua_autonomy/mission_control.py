"""Mission control: fuses sensors -> hazard findings -> risk -> decision; logs hazards on the map;
after `duration_s` (or low battery) drives back to the start with Nav2 and writes an inspection report.
Send a PoseStamped (map frame) to /mission/goto to drive to a point; exploring resumes afterwards.

States: EXPLORING <-> GOTO, then RETURNING -> COMPLETE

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
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import BatteryState, Temperature
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from aqua_autonomy.navigator import FAILED, SUCCEEDED, Navigator
from aqua_autonomy.risk import LEVELS, classify, decide, risk_score

MERGE_RADIUS = 2.0   # findings of the same hazard type within this distance are one hazard


class MissionControl(Node):
    def __init__(self):
        super().__init__('mission_control')
        self.declare_parameter('duration_s', 240.0)
        self.declare_parameter('report_dir', os.path.expanduser('~/aqua_reports'))
        self.declare_parameter('nav_timeout_s', 300.0)
        self.duration = self.get_parameter('duration_s').value
        self.nav_timeout = self.get_parameter('nav_timeout_s').value
        self.nav = Navigator(self)
        self.home = None             # (x, y, yaw) in the map frame, the odom origin when SLAM first answers
        self.end_reason = ''
        self.returned = False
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
        self.create_subscription(PoseStamped, '/mission/goto', self.on_goto, 10)
        self.create_timer(0.5, self.tick)

    def on_gas(self, m):
        self.r.update(h2s_ppm=m.h2s_ppm, ch4_lel_pct=m.ch4_lel_pct, co_ppm=m.co_ppm, o2_pct=m.o2_pct)

    def on_odom(self, m):
        # Hazard locations use the SLAM-corrected pose (map frame); wheel odometry drifts on skid-steer.
        p = m.pose.pose.position
        try:
            t = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            p = t.transform.translation
            if self.home is None:        # the odom origin is the start point, even if we are already moving
                o = self.tf.lookup_transform('map', 'odom', rclpy.time.Time()).transform
                q = o.rotation
                self.home = (o.translation.x, o.translation.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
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

    def on_goto(self, m):
        if self.state not in ('EXPLORING', 'GOTO'):
            self.get_logger().warn(f'goto ignored: mission is {self.state}')
            return
        if m.header.frame_id != 'map':
            self.get_logger().warn(f"goto ignored: frame must be 'map', got '{m.header.frame_id}'")
            return
        p, q = m.pose.position, m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.state = 'GOTO'
        self.cmd.publish(String(data='NAV'))
        self.nav.go(p.x, p.y, yaw, self.now(), self.nav_timeout)

    def start_return(self, t, reason):
        self.end_reason = reason
        self.get_logger().info(f'returning to base: {reason}')
        self.state = 'RETURNING'
        if self.home is None:            # SLAM never gave a pose: there is nowhere to navigate to
            self.finish(t - self.t0)
            return
        self.cmd.publish(String(data='NAV'))
        self.nav.go(*self.home, t, self.nav_timeout)

    def finish(self, elapsed):
        self.state = 'COMPLETE'
        self.cmd.publish(String(data='STOP'))
        self.write_report(elapsed, self.end_reason)

    def step_navigation(self, t, elapsed):
        status = self.nav.update(t)
        self.cmd.publish(String(data='EXPLORE' if self.nav.wants_explorer() else 'NAV'))
        if status not in (SUCCEEDED, FAILED):
            return
        self.get_logger().info(f'{self.state} {status}')
        if self.state == 'GOTO':
            self.state = 'EXPLORING'
        else:
            self.returned = status == SUCCEEDED
            self.finish(elapsed)

    def tick(self):
        t = self.now()
        if t <= 0:
            return
        if self.t0 is None:
            self.t0 = t
        elapsed = t - self.t0
        findings = classify(self.r)
        risk = risk_score(findings)
        if self.state != 'COMPLETE':
            self.record(findings, elapsed)
            self.decision = decide(findings, self.battery)
        must_return = self.decision == 'RETURN_TO_BASE' or elapsed >= self.duration
        if self.state in ('EXPLORING', 'GOTO') and must_return:
            self.start_return(t, 'battery low' if self.decision == 'RETURN_TO_BASE' else 'time limit reached')
        elif self.state in ('GOTO', 'RETURNING'):
            self.step_navigation(t, elapsed)
        elif self.state == 'EXPLORING':
            if self.decision in ('AVOID_AREA', 'REPORT_EMERGENCY') and t - self.last_avoid > 15.0:
                self.last_avoid = t
                self.cmd.publish(String(data='AVOID'))
            else:
                self.cmd.publish(String(data='EXPLORE'))
        else:
            self.cmd.publish(String(data='STOP'))
        state = {'state': self.state, 'decision': self.decision, 'risk': risk, 'elapsed_s': round(elapsed, 1),
                 'duration_s': self.duration, 'battery': round(self.battery, 4), 'pose': self.pose,
                 'distance_m': round(self.distance, 1), 'readings': {k: round(v, 3) for k, v in self.r.items()},
                 'findings': [{'metric': f.metric, 'value': round(f.value, 2), 'level': f.label} for f in findings],
                 'hazards': self.hazards, 'returned': self.returned, 'home': self.home, 'path': self.path[-400:]}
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
                 f"- Returned to base: {'yes' if self.returned else 'NO'}",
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
