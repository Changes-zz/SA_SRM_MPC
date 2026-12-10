"""ROS-independent, fail-closed state and first-segment supervisor."""
from dataclasses import dataclass
import math


def finite(*values):
    return all(math.isfinite(x) for x in values)


def prediction_solve_budget(maximum, deadline, ros):
    """Leave the mandatory 100 ms lease plus dispatch time after solving.

    Called for lidar requests only; None means wait for a fresher prediction.
    The supervisor's independent acceptance/expiry checks are unchanged.
    """
    if not finite(maximum, deadline, ros) or maximum <= 0:
        raise ValueError('invalid prediction solve budget')
    available = deadline-ros-.1-.02
    return min(maximum, .085, available) if available >= .005 else None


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
    obstacles: tuple = ()
    prediction_deadline: float = None
    speed_limit: float = None
    integration_digest: str = ''
    solve_budget: float = None
    static_obstacles: tuple = None
    stamp_basis: str = 'gazebo_world_update'
    expected_acceleration_std: float = None
    fixed_frame: str = 'world'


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
    nfev: int = 0
    njev: int = 0
    worker_started: float = None
    worker_finished: float = None
    parent_received: float = None
    controls: tuple = ()
    risk_cost: float = None
    theta: tuple = ()
    sigma: tuple = ()
    fallback_reason: str = ''
    raw_violation: float = None
    first_step_slack: float = None
    iterations: int = 0
    warm_started: bool = None
    decision_variables: int = None
    solver_success: bool = None
    solver_elapsed: float = None
    cost_terms: tuple = ()
    sigma_end: tuple = ()
    clearance_end: tuple = ()
    theta_end: tuple = ()
    homotopy: dict = None
    costs: tuple = ()


def velocity_in_fixed_frame(vx, vy, qx, qy, qz, qw, velocity_frame):
    """Rotate child-frame odometry twist using a normalized pose quaternion."""
    if velocity_frame not in ('world', 'child') or not finite(vx, vy, qx, qy, qz, qw):
        raise ValueError('invalid odometry velocity or frame')
    norm = math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
    if norm < 1e-8:
        raise ValueError('invalid odometry quaternion')
    qx, qy, qz, qw = (q/norm for q in (qx,qy,qz,qw))
    if velocity_frame == 'world':
        return vx, vy
    yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
    return vx*math.cos(yaw)-vy*math.sin(yaw), vx*math.sin(yaw)+vy*math.cos(yaw)


class StateAdapter:
    def __init__(self, frame='world', child='base_link', speed_limit=1.0):
        self.frame, self.child, self.speed_limit = frame, child, speed_limit
        self.previous = None
        self.yaw = None

    def reset(self):
        self.previous = self.yaw = None

    def update(self, stamp, received, frame, child, x, y, qx, qy, qz, qw, world_vx=None, world_vy=None):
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
        direct = world_vx is not None or world_vy is not None
        if direct and (world_vx is None or world_vy is None or not finite(world_vx, world_vy)):
            self.reset()
            raise ValueError('invalid world velocity')
        if previous is None and not direct:
            return None
        dt = stamp - previous[0] if previous is not None else None
        if dt is not None and (dt <= 0 or dt > 0.2):
            self.reset()
            raise ValueError('invalid odometry time interval')
        vx, vy = (world_vx, world_vy) if direct else ((x-previous[1])/dt, (y-previous[2])/dt)
        v = math.cos(yaw)*vx + math.sin(yaw)*vy
        # Reverse observations remain measurements; recovery feasibility is
        # handled by the supervisor, not by discarding the entire state.
        if not finite(v) or v > self.speed_limit:
            self.reset()
            raise ValueError('measured forward speed outside model bounds')
        return State(stamp, received, x, y, yaw, v)


class Supervisor:
    def __init__(self, dt=0.1, speed=(0., 1.), acceleration=(-1., 1.), yaw_rate=(-1.5, 1.5),
                 state_age=0.1, odom_steady=0.3, solve_budget=0.1, clock_stall=0.2,
                 position_error=0.15, yaw_error=0.3, speed_error=0.3, expiry_margin=0.015,
                 command_step=None, plan_steps=1):
        self.dt, self.speed, self.acceleration, self.yaw_rate = dt, speed, acceleration, yaw_rate
        self.state_age, self.odom_steady, self.solve_budget, self.clock_stall = state_age, odom_steady, solve_budget, clock_stall
        self.position_error, self.yaw_error, self.speed_error = position_error, yaw_error, speed_error
        self.expiry_margin = expiry_margin
        if command_step is not None and (not finite(command_step) or not 0 < command_step <= dt):
            raise ValueError('invalid command update interval')
        self.command_step = command_step
        if not isinstance(plan_steps, int) or not 1 <= plan_steps <= 3:
            raise ValueError('invalid plan length')
        self.plan_steps = plan_steps
        self.epoch = 0
        self.goal_revision = 0
        self.last_ros = None
        self.clock_progress = None
        self.state = None
        self.plan = None
        self.plan_retained = False
        self.last_id = 0
        self.last_request = 0
        self.revoked = 0
        self.last_tick = None
        self.v_cmd = 0.
        self.v_horizon = None
        self.previous = (0., 0.)
        self.sent_v = 0.
        self.sent_ros = None
        self.reason = 'initializing'

    def invalidate(self, reason, reset_state=False):
        self.plan = None
        self.plan_retained = False
        self.v_cmd = 0.
        self.v_horizon = None
        self.reason = reason
        if reset_state:
            self.revoked = self.last_request
            self.state = None

    def clamp_minor_speed_limit(self, plan, limit, ros):
        """Retain a live plan only for a one-step reachable reduction; caller checks geometry."""
        if (self.plan is not plan or self.state is None or not finite(limit, ros, self.v_cmd) or
                ros + self.expiry_margin >= self.plan_end(plan) or
                self.v_cmd-limit > abs(self.acceleration[0])*self.dt+1e-9):
            return False
        self.v_cmd = min(self.v_cmd, limit)
        self.sent_v = min(self.sent_v, limit)
        return True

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
        if self.state.v + self.acceleration[1] * self.dt < self.speed[0] - 1e-12:
            return None
        self.last_request += 1
        return Request(self.last_request, self.epoch, self.goal_revision, self.state, tuple(goal), self.previous, steady)

    def _request_checks(self, result, ros, steady):
        r, s = result.request, self.state
        return {
            'solve_timeout': (finite(result.elapsed, r.submitted) and result.elapsed >= 0 and
                              0 <= steady-r.submitted <= self.solve_budget and result.elapsed <= self.solve_budget),
            'epoch_or_goal_changed': r.epoch == self.epoch and r.goal_revision == self.goal_revision,
            'superseded_or_revoked': r.plan_id == self.last_request and r.plan_id > max(self.last_id, self.revoked),
            'state_stale': self.fresh(ros, steady),
            'request_state_stale': (r.prediction_deadline is None or
                                    0 <= ros-r.state.stamp < self.state_age + self.solve_budget),
            'state_mismatch': (s is not None and
                math.hypot(s.x-r.state.x, s.y-r.state.y) <= self.position_error and
                abs(math.atan2(math.sin(s.yaw-r.state.yaw), math.cos(s.yaw-r.state.yaw))) <= self.yaw_error and
                abs(s.v-r.state.v) <= self.speed_error),
        }

    def accept(self, result, ros, steady):
        r = result.request
        s = self.state
        controls = result.controls if self.plan_steps > 1 else ((result.a, result.omega),)
        controls_ok = (len(controls) >= self.plan_steps and
                       all(len(row) == 2 and finite(*row) and
                           self.acceleration[0] <= row[0] <= self.acceleration[1] and
                           self.yaw_rate[0] <= row[1] <= self.yaw_rate[1]
                           for row in controls[:self.plan_steps]))
        checks = {
            **self._request_checks(result, ros, steady),
            'solver_failed': result.accepted and result.success,
            'nonfinite_result': finite(result.a, result.omega, result.elapsed, r.submitted),
            'negative_speed_infeasible': (s is not None and
                s.v + self.acceleration[1] * self.dt >= self.speed[0] - 1e-12 and
                r.state.v + self.acceleration[1] * self.dt >= self.speed[0] - 1e-12),
            'plan_expired': 0 <= ros-r.state.stamp and ros < self.plan_end(result),
            'prediction_expired': (r.prediction_deadline is None or
                                   (finite(r.prediction_deadline) and ros + .1 <= r.prediction_deadline + 1e-10)),
            'control_bounds': (self.acceleration[0] <= result.a <= self.acceleration[1] and
                               self.yaw_rate[0] <= result.omega <= self.yaw_rate[1]),
            'nonfinite_prediction': all(finite(*row) for row in result.predicted),
            'control_sequence': controls_ok,
        }
        if not all(checks.values()):
            self.revoked = max(self.revoked, r.plan_id)
            # A replacement that cannot cover the mandatory 100 ms lease is
            # unusable, but an independently validated prior plan may still
            # run under its own unchanged deadline while another solve starts.
            if (r.prediction_deadline is not None and not checks['prediction_expired'] and
                    all(ok for name, ok in checks.items() if name != 'prediction_expired') and
                    self.plan is not None and ros < self.plan_end(self.plan)):
                self.reason = 'replacement too short for lease'
                return False
            self.invalidate('result rejected: ' + ','.join(name for name, ok in checks.items() if not ok))
            return False
        prior_plan = self.plan
        self.last_id = r.plan_id
        self.plan = result
        self.plan_retained = False
        # The optimizer receives the signed measurement unchanged.  The
        # actuator target, however, is constrained to nonnegative velocity;
        # keep its integration accumulator inside that same command range
        # without erasing active breakaway increments across handoffs.
        if prior_plan is None or self.sent_ros is None:
            self.v_cmd = max(self.speed[0], min(self.speed[1], s.v))
        else:
            self.v_cmd = max(self.speed[0], min(self.speed[1], self.v_cmd))
        # New control only acts after its reception, never over an earlier interval.
        self.last_tick = ros
        self.reason = 'active'
        return True

    def plan_end(self, plan):
        end = plan.request.state.stamp + self.plan_steps * self.dt
        return min(end, plan.request.prediction_deadline) if plan.request.prediction_deadline is not None else end

    def retain_after_linesearch_failure(self, result, ros, steady, current_obstacles, slack_limit,
                                        checked_plan=None, checked_state=None, checked_end=None):
        """Retain only the exact active plan independently checked by the caller."""
        old, r, s = self.plan, result.request, self.state
        if not (old is not None and r.prediction_deadline is not None and
                ((result.status == 8 and result.fallback_reason == 'solver_failure') or
                 (result.status == 9 and result.fallback_reason in ('static_solve_budget', 'dynamic_solve_budget'))) and
                not result.success and not result.accepted and
                result.first_step_slack is not None and
                finite(result.first_step_slack, slack_limit) and
                0 <= result.first_step_slack <= slack_limit and
                all(self._request_checks(result, ros, steady).values()) and
                old.request.epoch == self.epoch and old.request.goal_revision == self.goal_revision and
                0 <= ros-old.request.state.stamp and ros + self.expiry_margin < self.plan_end(old) and
                (current_obstacles or old.request.stamp_basis == 'lidar_scan') and checked_plan is old and checked_state is s and
                checked_end == self.plan_end(old)):
            return False
        self.revoked = max(self.revoked, r.plan_id)
        self.plan_retained = True
        self.reason = 'line search failed; retained prior plan'
        return True

    def control_at(self, plan, ros):
        age = ros - plan.request.state.stamp
        if not 0 <= age < self.plan_steps * self.dt:
            raise ValueError('plan expired')
        controls = plan.controls if self.plan_steps > 1 else ((plan.a, plan.omega),)
        return controls[min(int((age + 1e-10) / self.dt), self.plan_steps - 1)]

    def _command(self, ros, v, omega):
        dt = None if self.sent_ros is None else ros-self.sent_ros
        self.previous = ((v-self.sent_v)/dt if dt is not None and dt > 0 else 0., omega)
        self.sent_v, self.sent_ros = v, ros
        return v, omega

    def watchdog(self, ros, steady, exclusive=True):
        """Invalidate unsafe control early enough for an independent zero publish."""
        if not self.observe_clock(ros, steady):
            return True
        if not exclusive:
            self.invalidate('another command publisher detected', True)
            return True
        if not self.fresh(ros, steady):
            self.invalidate('state stale', True)
            return True
        if self.state.v + self.acceleration[1] * self.dt < self.speed[0] - 1e-12:
            self.invalidate('negative speed infeasible in one step')
            return True
        plan = self.plan
        if plan is not None and (ros < plan.request.state.stamp or
                ros + self.expiry_margin >= self.plan_end(plan)):
            self.invalidate('prediction expiry guard' if plan.request.prediction_deadline is not None and
                            plan.request.prediction_deadline <= plan.request.state.stamp + self.plan_steps*self.dt
                            else 'plan expiry guard')
            return True
        return False

    def _integrate_acceleration(self, plan, start, end):
        end = min(end, self.plan_end(plan))
        delta = 0.
        cur = start
        while cur < end - 1e-12:
            a, _ = self.control_at(plan, cur)
            index = min(int((cur - plan.request.state.stamp + 1e-10) / self.dt), self.plan_steps - 1)
            segment_end = min(end, plan.request.state.stamp + (index + 1) * self.dt)
            if segment_end <= cur:
                break
            delta += a * (segment_end - cur)
            cur = segment_end
        return delta, max(0., cur - start)

    def handoff_command(self, plan, ros):
        """Return (v, omega) for immediate plan handoff.

        When the remaining prediction window is too short for the next 20 Hz
        tick to publish a fresh 0.1 s lease, advance v_cmd here so acceleration
        is not starved across deferred ticks.
        """
        _, omega = self.control_at(plan, ros)
        if (self.command_step is not None and plan.request.prediction_deadline is not None and
                ros + self.command_step + .1 > self.plan_end(plan) + 1e-10):
            target_end = min(ros + self.command_step, self.plan_end(plan))
            needed = self.command_step if self.v_horizon is None else max(0., target_end - self.v_horizon)
            step_dt = min(self.dt, needed)
            if step_dt > 1e-9:
                delta, covered = self._integrate_acceleration(plan, ros, ros + step_dt)
                new_v = max(self.speed[0], min(self.speed[1], self.v_cmd + delta))
                if covered > 1e-9:
                    a_eff = (new_v - self.v_cmd) / covered
                    self.v_cmd = new_v
                    self.v_horizon = max(self.v_horizon, target_end) if self.v_horizon is not None else target_end
                    self.previous = (a_eff, omega)
                    self.sent_v, self.sent_ros = new_v, ros
                    self.last_tick = ros
                    return new_v, omega
        self.previous = (self.previous[0], omega)
        return self.sent_v, omega

    def stop_command(self, ros):
        return self._command(ros, 0., 0.)

    def tick(self, ros, steady, exclusive=True):
        if self.watchdog(ros, steady, exclusive):
            self.last_tick = ros
            return self.stop_command(ros)
        plan = self.plan
        if plan is None or ros < plan.request.state.stamp or ros >= self.plan_end(plan):
            self.invalidate('no valid plan')
            self.last_tick = ros
            return self._command(ros, 0., 0.)
        # Optional forward Euler: the velocity target is for the next 20 Hz
        # command interval, not acceleration applied before plan reception.
        elapsed = (self.command_step if self.command_step is not None else
                   (0. if self.last_tick is None else max(0., ros-self.last_tick)))
        elapsed = min(elapsed, self.dt)
        # Apply each acceleration only over the part of the command interval
        # covered by its own plan segment. Never extrapolate beyond the plan.
        start = ros if self.command_step is not None else ros-elapsed
        end = min(start + elapsed, self.plan_end(plan))
        if self.command_step is not None and self.v_horizon is not None and self.v_horizon > start:
            start = min(self.v_horizon, end)
        delta, _ = self._integrate_acceleration(plan, start, end)
        self.v_cmd = max(self.speed[0], min(self.speed[1], self.v_cmd + delta))
        if self.command_step is not None:
            self.v_horizon = max(self.v_horizon, end) if self.v_horizon is not None else end
        _, omega = self.control_at(plan, ros)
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


def goal_reached(state, goal, position_tolerance, speed_tolerance):
    """Same inclusive Stage 1 position/speed arrival condition."""
    return bool(state is not None and finite(state.x, state.y, state.v, *goal) and
                math.hypot(state.x-goal[0], state.y-goal[1]) <= position_tolerance and
                abs(state.v) <= speed_tolerance)


def require_shadow_mode(value):
    """Fail closed after the R1 motion lease-monitor alarm."""
    if value is not True:
        raise RuntimeError('R1 motion output is locked after the lease-monitor alarm; safety revalidation is required')


class WorkerRecovery:
    """Fail-closed hold until fresh odometry and drive feedback show one second stopped."""
    def __init__(self, duration=1., max_feedback_age=.1):
        self.duration, self.max_feedback_age = duration, max_feedback_age
        self.active = False
        self.since = self.event_time = self.event_received = self.seq = None
        self.zero = False

    def trigger(self):
        self.active = True
        self.since = self.event_time = self.event_received = self.seq = None
        self.zero = False

    def observe(self, event, received):
        if not self.active:
            return
        seq, source = event.get('event_seq'), event.get('steady')
        if (not isinstance(seq, int) or isinstance(seq, bool) or seq <= 0 or
                not isinstance(source, (int, float)) or not finite(source, received) or
                source > received or received-source >= self.max_feedback_age or
                (self.seq is not None and (seq != self.seq+1 or
                    (self.event_time is not None and source < self.event_time)))):
            self.since = self.event_time = self.event_received = self.seq = None
            self.zero = False
            return
        self.seq = seq
        if event.get('event') in ('wheel_apply', 'command_apply'):
            if self.event_time is not None and source-self.event_time >= self.max_feedback_age:
                self.since = None
            self.event_time, self.event_received = source, received
            self.zero = (event.get('wheel_enabled') is False and
                         event.get('zero_joint_targets_issued') is True and
                         event.get('zero_joint_targets_accepted') is True)
            if event.get('event') == 'command_apply':
                self.zero = (event.get('zero_output_issued') is True and
                             event.get('v') == 0. and event.get('omega') == 0.)
            if not self.zero:
                self.since = None

    def ready(self, now, state_fresh, planar_speed):
        if not self.active:
            return True
        stopped = (state_fresh and planar_speed is not None and finite(planar_speed) and
                   planar_speed <= .05 and self.zero and self.event_time is not None and
                   0 <= now-self.event_time < self.max_feedback_age and
                   0 <= now-self.event_received < self.max_feedback_age)
        if not stopped:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now-self.since >= self.duration

    def release(self):
        self.active = False
        self.since = None
