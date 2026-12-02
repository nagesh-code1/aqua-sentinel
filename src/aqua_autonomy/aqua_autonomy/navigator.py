"""Drive to one point with Nav2, retrying on failure. Poll `update(t)` from a timer.

Status: IDLE -> ACTIVE -> SUCCEEDED | FAILED
"""
import math

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient

IDLE, ACTIVE, SUCCEEDED, FAILED = 'IDLE', 'ACTIVE', 'SUCCEEDED', 'FAILED'
RETRY_DELAY_S = 8.0     # time for the explorer to work the rover free of a wall


def make_goal(x, y, yaw, stamp, frame='map'):
    p = PoseStamped()
    p.header.frame_id, p.header.stamp = frame, stamp
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Navigator:
    def __init__(self, node, max_attempts=4, client=None):
        self.node = node
        self.client = client or ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.max_attempts = max_attempts
        self.status = IDLE
        self.token = 0          # callbacks from older goals carry an older token and are ignored
        self.handle = None

    def wants_explorer(self):
        """True between attempts: let the explorer move the rover off whatever blocked it."""
        return self.status == ACTIVE and not self.in_flight and self.attempt > 0

    def go(self, x, y, yaw, t, timeout_s):
        self.cancel()
        self.target = (x, y, yaw)
        self.deadline = t + timeout_s
        self.attempt = 0
        self.next_try = t
        self.in_flight = False
        self.status = ACTIVE

    def cancel(self):
        self.token += 1
        if self.handle is not None:
            self.handle.cancel_goal_async()
            self.handle = None
        self.status = IDLE

    def update(self, t):
        if self.status != ACTIVE:
            return self.status
        if t > self.deadline:
            self.node.get_logger().error('navigation timed out')
            self.cancel()
            self.status = FAILED
        elif not self.in_flight and t >= self.next_try and self.client.server_is_ready():
            self._send()
        return self.status

    def _send(self):
        self.attempt += 1
        self.token += 1
        token = self.token
        self.in_flight = True
        stamp = self.node.get_clock().now().to_msg()
        goal = NavigateToPose.Goal(pose=make_goal(*self.target, stamp))
        self.node.get_logger().info(f'navigating to ({self.target[0]:.1f}, {self.target[1]:.1f}), attempt {self.attempt}')
        self.client.send_goal_async(goal).add_done_callback(lambda f: self._accepted(f, token))

    def _accepted(self, future, token):
        handle = future.result()
        if token != self.token:          # cancelled before Nav2 answered: do not leave it driving
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._attempt_failed('goal rejected')
            return
        self.handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._finished(f, token))

    def _finished(self, future, token):
        if token != self.token:
            return
        self.handle = None
        res = future.result()
        if res.status == GoalStatus.STATUS_SUCCEEDED:
            self.status = SUCCEEDED
        else:
            self._attempt_failed(f'nav2 status {res.status}, error {res.result.error_code}')

    def _attempt_failed(self, why):
        self.in_flight = False
        self.node.get_logger().warn(f'navigation attempt {self.attempt} failed: {why}')
        if self.attempt >= self.max_attempts:
            self.status = FAILED
        else:
            self.next_try = self.node.get_clock().now().nanoseconds * 1e-9 + RETRY_DELAY_S
