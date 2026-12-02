import math
from types import SimpleNamespace as NS
from unittest.mock import MagicMock

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time

from aqua_autonomy.navigator import ACTIVE, FAILED, IDLE, SUCCEEDED, Navigator, make_goal


class Fut:
    def __init__(self):
        self.cb = None

    def add_done_callback(self, cb):
        self.cb = cb

    def finish(self, value):
        self.cb(NS(result=lambda: value))


class FakeHandle:
    def __init__(self, accepted=True):
        self.accepted, self.cancelled, self.res = accepted, False, Fut()

    def get_result_async(self):
        return self.res

    def cancel_goal_async(self):
        self.cancelled = True


class FakeClient:
    def __init__(self):
        self.sent, self.ready = [], True

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        self.sent.append(Fut())
        return self.sent[-1]


def make():
    node = MagicMock()
    node.get_clock().now().nanoseconds = 0
    node.get_clock().now().to_msg.return_value = Time()
    c = FakeClient()
    return Navigator(node, max_attempts=2, client=c), c


def result(status):
    return NS(status=status, result=NS(error_code=0))


def test_make_goal_heading():
    p = make_goal(1, 2, math.pi, Time())
    assert (p.header.frame_id, p.pose.position.x, p.pose.position.y) == ('map', 1.0, 2.0)
    assert abs(p.pose.orientation.z - 1) < 1e-9


def test_success():
    n, c = make()
    n.go(0, 0, 0, 0, 60)
    assert n.update(0) == ACTIVE
    h = FakeHandle()
    c.sent[0].finish(h)
    h.res.finish(result(GoalStatus.STATUS_SUCCEEDED))
    assert n.update(1) == SUCCEEDED


def test_retries_then_fails():
    n, c = make()
    n.go(0, 0, 0, 0, 60)
    for k in range(2):
        n.update(10 * k)
        assert not n.wants_explorer()
        h = FakeHandle()
        c.sent[k].finish(h)
        h.res.finish(result(GoalStatus.STATUS_ABORTED))
    assert n.update(30) == FAILED and len(c.sent) == 2


def test_rejected_goal_is_retried():
    n, c = make()
    n.go(0, 0, 0, 0, 60)
    n.update(0)
    c.sent[0].finish(FakeHandle(accepted=False))
    assert n.update(1) == ACTIVE and len(c.sent) == 1
    assert n.wants_explorer()
    n.update(9)
    assert len(c.sent) == 2


def test_waits_for_server_then_times_out():
    n, c = make()
    c.ready = False
    n.go(0, 0, 0, 0, 60)
    assert n.update(30) == ACTIVE and not c.sent
    assert n.update(61) == FAILED


def test_cancel_before_accept_cancels_late_goal():
    n, c = make()
    n.go(0, 0, 0, 0, 60)
    n.update(0)
    n.cancel()
    h = FakeHandle()
    c.sent[0].finish(h)
    assert h.cancelled and n.status == IDLE


def test_new_goal_ignores_old_result():
    n, c = make()
    n.go(0, 0, 0, 0, 60)
    n.update(0)
    h = FakeHandle()
    c.sent[0].finish(h)
    n.go(5, 5, 0, 1, 60)
    assert h.cancelled
    h.res.finish(result(GoalStatus.STATUS_SUCCEEDED))
    assert n.status == ACTIVE
