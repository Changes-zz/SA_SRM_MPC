"""ROS-independent, fail-closed state and first-segment supervisor."""
from dataclasses import dataclass
import math


def finite(*values):
    return all(math.isfinite(x) for x in values)


@dataclass(frozen=True)
class State:
    stamp: float
    received: float
    x: float
    y: float
    yaw: float
    v: float


@dataclass(frozen=True)
class Request:
    plan_id: int
    epoch: int
    goal_revision: int
    state: State
    goal: tuple
    previous: tuple
    submitted: float


@dataclass(frozen=True)
class Result:
    request: Request
    accepted: bool
    success: bool
    a: float
    omega: float
    elapsed: float
    status: int = 0
    message: str = ''
    predicted: tuple = ()


class StateAdapter:
    def __init__(self, frame='world', child='base_link', speed_limit=1.0):
        self.frame, self.child, self.speed_limit = frame, child, speed_limit
        self.previous = None
        self.yaw = None

    def reset(self):
        self.previous = self.yaw = None

    def update(self, stamp, received, frame, child, x, y, qx, qy, qz, qw):
        if frame != self.frame or child != self.child or not finite(stamp, received, x, y, qx, qy, qz, qw) or stamp <= 0:
            self.reset()
            raise ValueError('invalid odometry frame, timestamp or pose')
        norm = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
        if not math.isfinite(norm) or norm < 1e-8:
            self.reset()
            raise ValueError('invalid quaternion')
        qx, qy, qz, qw = (q / norm for q in (qx, qy, qz, qw))
        yaw = math.atan2(2*(qw*qz + qx*qy), 1-2*(qy*qy+qz*qz))
        if self.yaw is not None:
            yaw = self.yaw + math.atan2(math.sin(yaw-self.yaw), math.cos(yaw-self.yaw))
        previous = self.previous
        self.previous, self.yaw = (stamp, x, y), yaw
        if previous is None:
            return None
        dt = stamp - previous[0]
        if dt <= 0 or dt > 0.2:
            self.reset()
            raise ValueError('invalid odometry time interval')
        vx, vy = (x-previous[1])/dt, (y-previous[2])/dt
        v = math.cos(yaw)*vx + math.sin(yaw)*vy
        if not finite(v) or not 0 <= v <= self.speed_limit:
            self.reset()
            raise ValueError('measured forward speed outside model bounds')
        return State(stamp, received, x, y, yaw, v)


class Supervisor:
    def __init__(self, dt=0.1, speed=(0., 1.), acceleration=(-1., 1.), yaw_rate=(-1.5, 1.5),
                 state_age=0.1, odom_steady=0.3, solve_budget=0.1, clock_stall=0.2,
                 position_error=0.15, yaw_error=0.3, speed_error=0.3):
        self.dt, self.speed, self.acceleration, self.yaw_rate = dt, speed, acceleration, yaw_rate
        self.state_age, self.odom_steady, self.solve_budget, self.clock_stall = state_age, odom_steady, solve_budget, clock_stall
        self.position_error, self.yaw_error, self.speed_error = position_error, yaw_error, speed_error
        self.epoch = 0
        self.goal_revision = 0
        self.last_ros = None
        self.clock_progress = None
        self.state = None
        self.plan = None
        self.last_id = 0
        self.last_request = 0
        self.revoked = 0
        self.last_tick = None
        self.v_cmd = 0.
        self.previous = (0., 0.)
        self.sent_v = 0.
        self.sent_ros = None
        self.reason = 'initializing'

    def invalidate(self, reason, reset_state=False):
        self.plan = None
        self.v_cmd = 0.
        self.reason = reason
        if reset_state:
            self.revoked = self.last_request
            self.state = None

    def observe_clock(self, ros, steady):
        if not finite(ros, steady) or ros <= 0:
            self.invalidate('clock unavailable', True)
            return False
        if self.last_ros is not None and ros < self.last_ros - 1e-9:
            self.epoch += 1
            self.invalidate('clock reset', True)
            self.last_tick = None
            self.sent_ros = None
            self.previous = (0., 0.)
            self.last_ros, self.clock_progress = ros, steady
            return False
        if self.last_ros is None or ros > self.last_ros + 1e-9:
            if self.clock_progress is not None and steady - self.clock_progress > self.clock_stall:
                self.epoch += 1
                self.invalidate('clock resumed', True)
                self.last_tick = None
                self.sent_ros = None
                self.previous = (0., 0.)
            self.clock_progress = steady
        self.last_ros = ros
        if self.clock_progress is None or steady-self.clock_progress > self.clock_stall:
            self.invalidate('clock stalled', True)
            return False
        return True

    def set_state(self, state):
        self.state = state

    def fresh(self, ros, steady):
        s = self.state
        return (s is not None and finite(s.stamp, s.received, s.x, s.y, s.yaw, s.v) and
                0 <= ros-s.stamp < self.state_age and 0 <= steady-s.received < self.odom_steady)

    def request(self, ros, steady, goal):
        if not self.fresh(ros, steady) or not finite(*goal):
            return None
        self.last_request += 1
        return Request(self.last_request, self.epoch, self.goal_revision, self.state, tuple(goal), self.previous, steady)

    def accept(self, result, ros, steady):
        r = result.request
        s = self.state
        checks = {
            'solver_failed': result.accepted and result.success,
            'nonfinite_result': finite(result.a, result.omega, result.elapsed, r.submitted),
            'solve_timeout': result.elapsed >= 0 and 0 <= steady-r.submitted <= self.solve_budget and result.elapsed <= self.solve_budget,
            'epoch_or_goal_changed': r.epoch == self.epoch and r.goal_revision == self.goal_revision,
            'superseded_or_revoked': r.plan_id == self.last_request and r.plan_id > max(self.last_id, self.revoked),
            'state_stale': self.fresh(ros, steady),
            'plan_expired': 0 <= ros-r.state.stamp < self.dt,
            'control_bounds': (self.acceleration[0] <= result.a <= self.acceleration[1] and
                               self.yaw_rate[0] <= result.omega <= self.yaw_rate[1]),
            'nonfinite_prediction': all(finite(*row) for row in result.predicted),
            'state_mismatch': (s is not None and
                math.hypot(s.x-r.state.x, s.y-r.state.y) <= self.position_error and
                abs(math.atan2(math.sin(s.yaw-r.state.yaw), math.cos(s.yaw-r.state.yaw))) <= self.yaw_error and
                abs(s.v-r.state.v) <= self.speed_error),
        }
        if not all(checks.values()):
            self.revoked = max(self.revoked, r.plan_id)
            self.invalidate('result rejected: ' + ','.join(name for name, ok in checks.items() if not ok))
            return False
        self.last_id = r.plan_id
        self.plan = result
        self.v_cmd = s.v
        # New control only acts after its reception, never over an earlier interval.
        self.last_tick = ros
        self.reason = 'active'
        return True

    def _command(self, ros, v, omega):
        dt = None if self.sent_ros is None else ros-self.sent_ros
        self.previous = ((v-self.sent_v)/dt if dt is not None and dt > 0 else 0., omega)
        self.sent_v, self.sent_ros = v, ros
        return v, omega

    def tick(self, ros, steady, exclusive=True):
        if not self.observe_clock(ros, steady):
            return self._command(ros, 0., 0.)
        if not exclusive:
            self.invalidate('another command publisher detected', True)
        if not self.fresh(ros, steady):
            self.invalidate('state stale', True)
        plan = self.plan
        if plan is None or ros < plan.request.state.stamp or ros >= plan.request.state.stamp+self.dt:
            self.invalidate('no valid plan')
            self.last_tick = ros
            return self._command(ros, 0., 0.)
        elapsed = 0. if self.last_tick is None else max(0., ros-self.last_tick)
        elapsed = min(elapsed, self.dt)
        before = self.v_cmd
        self.v_cmd = max(self.speed[0], min(self.speed[1], before + plan.a*elapsed))
        omega = max(self.yaw_rate[0], min(self.yaw_rate[1], plan.omega))
        self.last_tick = ros
        return self._command(ros, self.v_cmd, omega)


class OdomBuffer:
    """Bounded ordered odometry mailbox; never admit samples ahead of /clock."""
    def __init__(self, capacity=8):
        from collections import deque
        self.items = deque(maxlen=capacity)
        self.last_stamp = None

    def clear(self):
        self.items.clear()
        self.last_stamp = None

    def put(self, stamp, value):
        if not finite(stamp) or stamp <= 0 or (self.last_stamp is not None and stamp <= self.last_stamp):
            self.clear()
            raise ValueError('non-monotonic odometry stamp')
        self.last_stamp = stamp
        self.items.append((stamp, value))

    def ready(self, ros):
        while self.items and self.items[0][0] <= ros + 1e-9:
            yield self.items.popleft()[1]
