"""Reactive tunnel explorer using "follow the gap": steer toward the widest safe opening.

Subscribes /scan; publishes /cmd_vel (TwistStamped). Obeys /mission/command (std_msgs/String):
  EXPLORE (default), AVOID (turn ~180 deg away from a hazard, then explore), STOP,
  NAV (stay silent: Nav2 owns /cmd_vel).
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String

CRUISE = 0.35
TURN = 0.7
HALF_WIDTH = 0.5         # robot half-width 0.42 m + margin
FOV = 1.7                # candidate headings within +-97 deg of straight ahead
MIN_FREE = 0.9           # a heading must be clear for at least this far
RANGE_CAP = 6.0
HEADINGS = np.linspace(-FOV, FOV, 69)
LIDAR_HEIGHT = 0.725     # 3D lidar above the floor (base 0.32 + mast 0.405)
LIDAR_X = -0.12          # lidar is 12 cm behind base_link
MEMORY_S = 15.0
MEMORY_RADIUS = 6.0
STUCK_WINDOW_S = 3.0
RECOVER_BACK_S = 2.5
RECOVER_TURN_S = 2.0


def free_distance(px, py, headings=HEADINGS):
    """For each heading: distance a robot-wide corridor can travel before touching a scan point."""
    ux, uy = np.cos(headings)[:, None], np.sin(headings)[:, None]
    fwd = px[None, :] * ux + py[None, :] * uy
    lat = np.abs(px[None, :] * uy - py[None, :] * ux)
    hit = (lat < HALF_WIDTH) & (fwd > 0)
    d = np.where(hit, fwd, RANGE_CAP)
    return np.minimum(d.min(axis=1), RANGE_CAP)


def choose(ranges, angles, prev_angle=0.0, extra_xy=None):
    """Pick the heading with the longest robot-wide free corridor. Returns (v, w, heading or None).
    extra_xy: additional obstacle points (robot frame), e.g. remembered low debris."""
    r = np.asarray(ranges, float)
    ok_pts = np.isfinite(r) & (r < RANGE_CAP * 1.5)
    px, py = r[ok_pts] * np.cos(angles[ok_pts]), r[ok_pts] * np.sin(angles[ok_pts])
    if extra_xy is not None and len(extra_xy[0]):
        px, py = np.concatenate([px, extra_xy[0]]), np.concatenate([py, extra_xy[1]])
    free = free_distance(px, py)
    valid = free >= MIN_FREE
    if not valid.any():
        return 0.0, None, None
    score = free - 0.5 * np.abs(HEADINGS) - 0.4 * np.abs(HEADINGS - prev_angle)
    score[~valid] = -1e9
    k = int(np.argmax(score))
    a = float(HEADINGS[k])
    w = float(np.clip(1.3 * a, -TURN, TURN))
    v = CRUISE * float(np.clip((free[HEADINGS.size // 2] - 0.6) / 1.5, 0.0, 1.0)) * max(0.0, math.cos(a)) ** 2
    if abs(a) < 0.35:   # heading roughly ahead: keep moving even if dead-ahead is shorter
        v = max(v, CRUISE * 0.5 * float(np.clip((free[k] - 0.6) / 1.5, 0.0, 1.0)))
    return v, w, a


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.mode = 'EXPLORE'
        self.turn_left = 0.0
        self.prev = 0.0
        self.spin_dir = 1.0
        self.scan = None
        self.pos = None
        self.yaw = 0.0
        self.watch = None          # (time, x, y) when we last checked progress
        self.recover_until = 0.0
        self.recover_turn = 1.0
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(PointCloud2, '/lidar/points', self.on_cloud, qos_profile_sensor_data)
        self.memory = np.zeros((0, 3))      # low obstacles in odom frame: x, y, time seen
        self.create_subscription(String, '/mission/command', self.on_cmd, 10)
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_timer(0.1, self.tick)

    def on_cmd(self, msg):
        if msg.data != self.mode:
            self.get_logger().info(f'mode {self.mode} -> {msg.data}')
            if msg.data == 'AVOID':
                self.turn_left = math.pi
            elif msg.data == 'NAV':      # drop any half-finished manoeuvre
                self.turn_left = self.recover_until = 0.0
                self.watch, self.prev = None, 0.0
            self.mode = msg.data

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.pos = (p.x, p.y)
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_cloud(self, msg):
        """Remember low obstacles (debris the 2D scan plane passes over) from the 3D lidar."""
        if self.pos is None:
            return
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = pts[np.isfinite(pts).all(axis=1)]
        zg = pts[:, 2] + LIDAR_HEIGHT
        rng = np.hypot(pts[:, 0], pts[:, 1])
        # 0.2 m floor threshold: hull rests ~2 deg nose-up, so far floor returns look a few cm high
        low = pts[(zg > 0.2) & (zg < 1.2) & (rng < 4.0)]
        if low.size == 0:
            return
        bx, by = low[:, 0] + LIDAR_X, low[:, 1]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ox, oy = self.pos[0] + c * bx - s * by, self.pos[1] + s * bx + c * by
        grid = np.unique(np.round(np.c_[ox, oy] / 0.1).astype(int), axis=0) * 0.1
        t = self.get_clock().now().nanoseconds * 1e-9
        new = np.c_[grid, np.full(len(grid), t)]
        mem = np.vstack([self.memory, new])
        keep = (t - mem[:, 2] < MEMORY_S) & (np.hypot(mem[:, 0] - self.pos[0], mem[:, 1] - self.pos[1]) < MEMORY_RADIUS)
        mem = mem[keep]
        # de-duplicate cells, keeping the latest time
        _, idx = np.unique(np.round(mem[:, :2] / 0.1).astype(int), axis=0, return_index=True)
        self.memory = mem[idx]

    def memory_in_robot_frame(self):
        if self.pos is None or len(self.memory) == 0:
            return np.zeros(0), np.zeros(0)
        dx, dy = self.memory[:, 0] - self.pos[0], self.memory[:, 1] - self.pos[1]
        c, s = math.cos(-self.yaw), math.sin(-self.yaw)
        return c * dx - s * dy, s * dx + c * dy

    def stuck(self, t, commanded_v):
        """True when we have been commanding forward motion but moved < 5 cm in 3 s."""
        if self.pos is None or commanded_v <= 0.05:
            self.watch = None
            return False
        if self.watch is None:
            self.watch = (t, *self.pos)
            return False
        if t - self.watch[0] < STUCK_WINDOW_S:
            return False
        moved = math.hypot(self.pos[0] - self.watch[1], self.pos[1] - self.watch[2])
        self.watch = (t, *self.pos)
        return moved < 0.05

    def tick(self):
        if self.mode == 'NAV':
            return
        v = w = 0.0
        t = self.get_clock().now().nanoseconds * 1e-9
        if self.scan is not None and self.mode != 'STOP' and t < self.recover_until:
            # recovery: reverse for the first part, then rotate toward open space
            v, w = (-0.2, 0.0) if self.recover_until - t > RECOVER_TURN_S else (0.0, TURN * self.recover_turn)
        elif self.scan is not None and self.mode != 'STOP':
            if self.turn_left > 0:
                w = TURN
                self.turn_left -= TURN * 0.1
                if self.turn_left <= 0:
                    self.mode, self.prev = 'EXPLORE', 0.0
            else:
                s = self.scan
                r = np.asarray(s.ranges, float)
                ang = s.angle_min + np.arange(len(r)) * s.angle_increment
                ang = np.arctan2(np.sin(ang), np.cos(ang))
                mx, my = self.memory_in_robot_frame()
                v, w, a = choose(r, ang, self.prev, extra_xy=(mx, my))
                if a is None:          # boxed in: rotate on the spot until a gap appears
                    w = TURN * self.spin_dir
                else:
                    self.prev = a
                    self.spin_dir = 1.0 if a >= 0 else -1.0
                if self.stuck(t, v):
                    self.get_logger().warn('stuck - backing up and turning')
                    left = float(np.nanmin(np.where(ang > 0.3, r, np.inf)))
                    right = float(np.nanmin(np.where(ang < -0.3, r, np.inf)))
                    self.recover_turn = 1.0 if left > right else -1.0
                    self.recover_until = t + RECOVER_BACK_S + RECOVER_TURN_S
                    self.prev = 0.0
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)


def main():
    rclpy.init()
    n = Explorer()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
