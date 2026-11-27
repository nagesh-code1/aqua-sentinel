#!/usr/bin/env python3
"""Milestone 3 live check in sensor_lab.sdf: rates, frames, TF and values vs known geometry.

Robot spawns at the origin facing +X. Walls: front x=3.0, rear x=-2.5, left y=1.5, right y=-2.0.
Expected values below are derived from those walls and the sensor mounts in the URDF.
"""
import math
import sys
import time

import numpy as np
import rclpy
from aqua_interfaces.msg import GasReading, WaterLevel
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import (BatteryState, CameraInfo, Image, Imu, LaserScan, PointCloud2, Range,
                             RelativeHumidity, Temperature)
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

# topic: (type, min rate Hz in sim time, expected frame or None)
TOPICS = {
    '/scan': (LaserScan, 7, 'lidar_link'),
    '/lidar/points': (PointCloud2, 7, 'lidar_link'),
    '/camera/image': (Image, 7, 'camera_optical_link'),
    '/camera/depth_image': (Image, 7, 'camera_optical_link'),
    '/camera/camera_info': (CameraInfo, 7, 'camera_optical_link'),
    '/thermal/image': (Image, 3.5, 'thermal_optical_link'),
    '/imu': (Imu, 70, 'imu_link'),
    '/sonar/front': (Range, 7, 'sonar_front_link'),
    '/sonar/rear': (Range, 7, 'sonar_rear_link'),
    '/sonar/left': (Range, 7, 'sonar_left_link'),
    '/sonar/right': (Range, 7, 'sonar_right_link'),
    '/gas': (GasReading, 1.5, 'gas_sensor_link'),
    '/water_level': (WaterLevel, 4, 'water_level_link'),
    '/environment/temperature': (Temperature, 0.7, 'env_sensor_link'),
    '/environment/humidity': (RelativeHumidity, 0.7, 'env_sensor_link'),
    '/battery': (BatteryState, 0.7, None),
}
TF_FRAMES = ['lidar_link', 'camera_optical_link', 'thermal_optical_link', 'imu_link', 'gas_sensor_link',
             'water_level_link', 'env_sensor_link', 'sonar_front_link', 'sonar_rear_link', 'sonar_left_link',
             'sonar_right_link', 'front_left_wheel', 'rear_right_wheel']

# lidar at base x=-0.12; sonars at x=+-0.445 (front/rear), y=+-0.24 (sides); camera x=0.42
EXPECT = {
    'scan_front': 3.0 + 0.12, 'scan_left': 1.5, 'scan_right': 2.0, 'scan_rear': 2.5 - 0.12,
    'sonar_front': 3.0 - 0.445, 'sonar_rear': 2.5 - 0.445, 'sonar_left': 1.5 - 0.24, 'sonar_right': 2.0 - 0.24,
    'depth_centre': 3.0 - 0.42,
}


class SensorCheck(Node):
    def __init__(self):
        super().__init__('m3_sensor_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.last, self.stamps = {}, {t: [] for t in TOPICS}
        for topic, (typ, _, _) in TOPICS.items():
            self.create_subscription(typ, topic, self._cb(topic), qos_profile_sensor_data)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.results = []

    def _cb(self, topic):
        def cb(msg):
            self.last[topic] = msg
            self.stamps[topic].append(self.get_clock().now().nanoseconds * 1e-9)
        return cb

    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_sim(self, secs, cmd=None):
        end, wall_end = self.sim_now() + secs, time.time() + secs * 10 + 20
        while self.sim_now() < end and time.time() < wall_end:
            if cmd:
                m = TwistStamped()
                m.header.stamp = self.get_clock().now().to_msg()
                m.twist.linear.x, m.twist.angular.z = cmd
                self.cmd.publish(m)
            rclpy.spin_once(self, timeout_sec=0.05)

    def check(self, name, ok, detail):
        self.results.append((name, bool(ok), detail))
        print(f"  [{'OK' if ok else 'FAIL'}]   {name}: {detail}", flush=True)

    def near(self, name, value, expected, tol):
        self.check(name, abs(value - expected) <= tol, f'{value:.3f} (expected {expected:.3f} +- {tol})')

    # ------------------------------------------------------------------
    def run(self):
        deadline = time.time() + 120
        while time.time() < deadline and len(self.last) < len(TOPICS):
            rclpy.spin_once(self, timeout_sec=0.2)
        missing = sorted(set(TOPICS) - set(self.last))
        self.check('all 16 sensor topics publish', not missing, f'missing: {missing}' if missing else 'all live')
        if missing:
            return False

        # let gas lag (tau 3 s) settle, then measure rates over 6 s of sim time
        self.spin_sim(10.0)
        t0 = self.sim_now()
        for k in self.stamps:
            self.stamps[k] = []
        wall0 = time.time()
        self.spin_sim(6.0)
        rtf = (self.sim_now() - t0) / max(1e-3, time.time() - wall0)
        print(f'  info: real-time factor with all sensors = {rtf:.2f}', flush=True)
        slow = []
        for topic, (_, min_hz, _) in TOPICS.items():
            hz = len(self.stamps[topic]) / 6.0
            if hz < min_hz:
                slow.append(f'{topic} {hz:.1f}<{min_hz}')
        self.check('publish rates (sim time)', not slow, ', '.join(slow) if slow else 'all at or above minimum')

        bad = [f'{t}={self.last[t].header.frame_id}' for t, (_, _, f) in TOPICS.items()
               if f and self.last[t].header.frame_id != f]
        self.check('message frame_ids', not bad, ', '.join(bad) if bad else 'all correct')
        tf_missing = [f for f in TF_FRAMES if not self.tf.can_transform('odom', f, rclpy.time.Time())]
        self.check('TF odom -> every sensor frame', not tf_missing, f'missing {tf_missing}' if tf_missing else f'{len(TF_FRAMES)} frames resolve')

        self.check_geometry()
        self.check_imu_thermal()
        self.check_environment()
        self.check_motion_response()
        return all(ok for _, ok, _ in self.results)

    def check_geometry(self):
        s = self.last['/scan']

        def ray(angle):
            i = int(round((angle - s.angle_min) / s.angle_increment)) % len(s.ranges)
            window = [r for r in s.ranges[max(0, i - 1):i + 2] if math.isfinite(r)]
            return float(np.median(window)) if window else float('inf')
        self.near('2D lidar front', ray(0.0), EXPECT['scan_front'], 0.06)
        self.near('2D lidar left', ray(math.pi / 2), EXPECT['scan_left'], 0.06)
        self.near('2D lidar right', ray(-math.pi / 2), EXPECT['scan_right'], 0.06)
        self.near('2D lidar rear', ray(math.pi - 1e-6), EXPECT['scan_rear'], 0.06)

        pts = np.array([[p[0], p[1], p[2]] for p in point_cloud2.read_points(
            self.last['/lidar/points'], field_names=('x', 'y', 'z'), skip_nans=True)])
        pts = pts[np.isfinite(pts).all(axis=1)]
        fwd = pts[(np.abs(pts[:, 1]) < 0.1) & (pts[:, 0] > 0)]
        self.check('3D lidar cloud dense', len(pts) > 4000, f'{len(pts)} finite points of 8192')
        self.near('3D lidar front wall x', float(np.median(fwd[:, 0])) if len(fwd) else -1, EXPECT['scan_front'], 0.08)

        for name in ('front', 'rear', 'left', 'right'):
            self.near(f'sonar {name}', self.last[f'/sonar/{name}'].range, EXPECT[f'sonar_{name}'], 0.06)

        d = self.last['/camera/depth_image']
        depth = np.frombuffer(bytes(d.data), dtype=np.float32).reshape(d.height, d.width)
        c = depth[d.height // 2 - 2:d.height // 2 + 3, d.width // 2 - 2:d.width // 2 + 3]
        self.near('depth camera centre', float(np.nanmedian(c)), EXPECT['depth_centre'], 0.06)
        im = self.last['/camera/image']
        rgb = np.frombuffer(bytes(im.data), dtype=np.uint8)
        self.check('RGB image has content', rgb.std() > 5 and im.width == 424 and im.height == 240,
                   f'{im.width}x{im.height} {im.encoding}, pixel std {rgb.std():.1f}')
        info = self.last['/camera/camera_info']
        fx_expected = 424 / 2 / math.tan(1.5 / 2)
        self.near('camera_info fx', info.k[0], fx_expected, 2.0)

    def check_imu_thermal(self):
        imu = self.last['/imu']
        a = imu.linear_acceleration
        g = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
        w = imu.angular_velocity
        self.near('IMU gravity magnitude', g, 9.81, 0.3)
        self.check('IMU at rest', math.sqrt(w.x ** 2 + w.y ** 2 + w.z ** 2) < 0.03, f'|gyro| = {math.sqrt(w.x**2 + w.y**2 + w.z**2):.4f} rad/s')

        th = self.last['/thermal/image']
        raw = np.frombuffer(bytes(th.data), dtype=np.uint16).reshape(th.height, th.width)
        kelvin = raw.astype(np.float64) * 0.01
        hot = float(kelvin.max())
        med = float(np.median(kelvin))
        print(f'  info: thermal {th.width}x{th.height} {th.encoding}, max {hot:.1f} K, median {med:.1f} K', flush=True)
        self.near('thermal sees 70 C pipe (K)', hot, 343.15, 3.0)
        self.check('thermal background near ambient', 280.0 < med < 300.0, f'median {med:.1f} K (ambient 289 K)')
        ys, xs = np.nonzero(kelvin > 330)
        self.check('hot pixels on the left side of image (pipe at +22 deg)', len(xs) > 0 and xs.mean() < th.width / 2,
                   f'{len(xs)} hot pixels, mean column {xs.mean() if len(xs) else -1:.0f} of {th.width}')

    def check_environment(self):
        gas = self.last['/gas']
        self.near('H2S at pocket centre (ppm)', gas.h2s_ppm, 25.0, 2.0)
        self.near('CH4 at pocket centre (%LEL)', gas.ch4_lel_pct, 8.0, 1.2)
        self.near('O2 depleted (%)', gas.o2_pct, 20.1, 0.2)
        wl = self.last['/water_level']
        t = self.sim_now()
        expected = min(0.15, 0.06 + 0.03 * t / 60.0)
        self.near(f'water depth at t={t:.0f}s (m)', wl.depth_m, expected, 0.012)
        self.near('water rising rate (m/min)', wl.rate_m_per_min, 0.03, 0.015)
        self.near('air temperature (C)', self.last['/environment/temperature'].temperature, 16.0, 0.5)
        self.near('humidity in puddle (fraction)', self.last['/environment/humidity'].relative_humidity, 0.90, 0.02)
        b = self.last['/battery']
        self.check('battery sane', 0.0 < b.percentage <= 1.0 and 20.0 < b.voltage < 30.0,
                   f'{100 * b.percentage:.3f}% at {b.voltage:.2f} V, {b.current:.2f} A')

    def check_motion_response(self):
        b0 = self.last['/battery'].percentage
        self.spin_sim(5.0, cmd=(0.3, 0.0))     # ~1.4 m forward, out of the gas pocket and puddle
        self.spin_sim(10.0, cmd=(0.0, 0.0))    # 3+ gas time constants
        gas = self.last['/gas']
        self.check('H2S falls after leaving pocket', gas.h2s_ppm < 12.0, f'{gas.h2s_ppm:.1f} ppm (was ~25)')
        self.check('water reads dry outside puddle', self.last['/water_level'].depth_m < 0.01,
                   f'{self.last["/water_level"].depth_m:.3f} m')
        self.near('front sonar after driving ~1.4 m', self.last['/sonar/front'].range, EXPECT['sonar_front'] - 1.4, 0.25)
        b1 = self.last['/battery'].percentage
        self.check('battery drains', b1 < b0, f'{100 * b0:.4f}% -> {100 * b1:.4f}%')
        self.spin_sim(1.0)


def main():
    rclpy.init()
    node = SensorCheck()
    ok = node.run()
    print('\nSENSOR CHECK: ' + ('PASS' if ok else 'FAIL'), flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
