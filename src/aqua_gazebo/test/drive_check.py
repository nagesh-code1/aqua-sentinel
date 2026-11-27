#!/usr/bin/env python3
"""Milestone 2 live check: spawn, settle, drive straight, cross the pipe bump, turn in place.

Run while sim.launch.py is up. Compares controller odometry (/odom) with Gazebo ground truth.
Exit code 0 only if every check passes.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

GT_TOPIC = '/model/aqua_sentinel/ground_truth'
SUSPENSION = ('rocker_left_joint', 'rocker_right_joint', 'bogie_left_joint', 'bogie_right_joint')


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class DriveCheck(Node):
    def __init__(self):
        super().__init__('m2_drive_check', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.gt = self.odom = self.js = None
        self.create_subscription(Odometry, GT_TOPIC, lambda m: setattr(self, 'gt', m), 20)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 20)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'js', m), 20)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.results = []

    # ---- helpers -------------------------------------------------------
    def sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, sim_seconds, on_tick=None, cmd=None):
        end = self.sim_now() + sim_seconds
        wall_deadline = time.time() + sim_seconds * 8 + 20  # tolerate slow real-time factor
        while self.sim_now() < end and time.time() < wall_deadline:
            if cmd is not None:
                msg = TwistStamped()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.header.frame_id = 'base_link'
                msg.twist.linear.x, msg.twist.angular.z = cmd
                self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            if on_tick:
                on_tick()
        return self.sim_now() >= end

    def check(self, name, ok, detail):
        self.results.append((name, ok, detail))
        print(f"  [{'OK' if ok else 'FAIL'}]   {name}: {detail}", flush=True)

    def gt_pose(self):
        p = self.gt.pose.pose
        return p.position.x, p.position.y, p.position.z, *rpy(p.orientation)

    def odom_pose(self):
        p = self.odom.pose.pose
        return p.position.x, p.position.y, rpy(p.orientation)[2]

    def joint(self, name):
        return self.js.position[self.js.name.index(name)]

    # ---- test sequence -------------------------------------------------
    def run(self):
        deadline = time.time() + 90
        while time.time() < deadline and (self.gt is None or self.odom is None or self.js is None):
            rclpy.spin_once(self, timeout_sec=0.2)
        self.check('topics live', all(x is not None for x in (self.gt, self.odom, self.js)),
                   f'ground_truth={self.gt is not None} odom={self.odom is not None} joint_states={self.js is not None}')
        if not self.results[-1][1]:
            return False
        self.check('joint_states has 10 joints', len(self.js.name) == 10, f'{len(self.js.name)}: {sorted(self.js.name)}')

        # 1. settle
        self.spin_for(3.0, cmd=(0.0, 0.0))
        x0, y0, z0, r0, p0, yaw0 = self.gt_pose()
        self.check('settled upright', abs(r0) < 0.05 and abs(p0) < 0.05,
                   f'roll={math.degrees(r0):.2f} deg pitch={math.degrees(p0):.2f} deg')
        susp0 = {j: self.joint(j) for j in SUSPENSION}
        self.check('suspension rests near centre', all(abs(v) < 0.15 for v in susp0.values()),
                   ', '.join(f'{k.split("_joint")[0]}={v:+.3f}' for k, v in susp0.items()))

        # 2. straight 0.4 m/s for 5 s
        ox0, oy0, oyaw0 = self.odom_pose()
        t_start = time.time()
        self.spin_for(5.0, cmd=(0.4, 0.0))
        self.spin_for(1.5, cmd=(0.0, 0.0))
        rtf = 6.5 / max(1e-3, time.time() - t_start)
        x1, y1, _, _, _, yaw1 = self.gt_pose()
        ox1, oy1, _ = self.odom_pose()
        gt_d = math.hypot(x1 - x0, y1 - y0)
        od_d = math.hypot(ox1 - ox0, oy1 - oy0)
        self.check('drives forward ~1.9 m', 1.6 < gt_d < 2.2, f'ground truth {gt_d:.3f} m (expected ~1.9 m with accel limit)')
        self.check('odometry matches ground truth (<8%)', abs(od_d - gt_d) / gt_d < 0.08,
                   f'odom {od_d:.3f} m vs truth {gt_d:.3f} m ({100 * (od_d - gt_d) / gt_d:+.1f}%)')
        self.check('holds heading (<3 deg)', abs(wrap(yaw1 - yaw0)) < math.radians(3),
                   f'yaw drift {math.degrees(wrap(yaw1 - yaw0)):+.2f} deg, lateral {y1 - y0:+.3f} m')
        print(f'  info: real-time factor ~{rtf:.2f}', flush=True)

        # 3. cross the pipe bump at x = 4 m
        peaks = {'susp': 0.0, 'pitch': 0.0, 'roll': 0.0}

        def track():
            for j in SUSPENSION:
                peaks['susp'] = max(peaks['susp'], abs(self.joint(j) - susp0[j]))
            _, _, _, r, p, _ = self.gt_pose()
            peaks['pitch'] = max(peaks['pitch'], abs(p - p0))
            peaks['roll'] = max(peaks['roll'], abs(r - r0))
        self.spin_for(10.0, on_tick=track, cmd=(0.35, 0.0))
        self.spin_for(1.5, cmd=(0.0, 0.0))
        x2 = self.gt_pose()[0]
        self.check('climbs over 8 cm pipe', x2 - x0 > 5.3, f'reached x={x2 - x0:.2f} m (pipe at 4.0 m, need >5.3)')
        self.check('suspension articulates on bump', peaks['susp'] > 0.05,
                   f'max joint deflection {math.degrees(peaks["susp"]):.1f} deg')
        self.check('hull stays stable on bump (<12 deg)', peaks['pitch'] < math.radians(12) and peaks['roll'] < math.radians(6),
                   f'max pitch {math.degrees(peaks["pitch"]):.1f} deg, roll {math.degrees(peaks["roll"]):.1f} deg')

        # 4. turn in place 0.8 rad/s for 4 s
        yaw_a = self.gt_pose()[5]
        oyaw_a = self.odom_pose()[2]
        acc = {'gt': 0.0, 'od': 0.0, 'gy': yaw_a, 'oy': oyaw_a}

        def integrate():
            g, o = self.gt_pose()[5], self.odom_pose()[2]
            acc['gt'] += wrap(g - acc['gy']); acc['gy'] = g
            acc['od'] += wrap(o - acc['oy']); acc['oy'] = o
        self.spin_for(4.0, on_tick=integrate, cmd=(0.0, 0.8))
        self.spin_for(1.5, on_tick=integrate, cmd=(0.0, 0.0))
        self.check('turns in place', abs(acc['gt']) > math.radians(90),
                   f'truth {math.degrees(acc["gt"]):.1f} deg, odom {math.degrees(acc["od"]):.1f} deg')
        ratio = acc['od'] / acc['gt'] if abs(acc['gt']) > 1e-3 else float('inf')
        self.check('turn odometry matches truth (<10%)', abs(ratio - 1.0) < 0.10,
                   f'odom/truth = {ratio:.2f} (if off, scale wheel_separation_multiplier by this)')
        _, _, z_end, r_end, p_end, _ = self.gt_pose()
        self.check('ends upright', abs(r_end) < 0.08 and abs(p_end) < 0.08,
                   f'roll={math.degrees(r_end):.1f} pitch={math.degrees(p_end):.1f}')
        return all(ok for _, ok, _ in self.results)


def main():
    rclpy.init()
    node = DriveCheck()
    ok = node.run()
    print('\nDRIVE CHECK: ' + ('PASS' if ok else 'FAIL'), flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
