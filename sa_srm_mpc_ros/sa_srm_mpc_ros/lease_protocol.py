"""Atomic commands for the existing simulation-only lease-aware driver."""
import math
import secrets
import time


class ShadowLeaseEncoder:
    def __init__(self, session=None):
        self.session = session if session is not None else secrets.randbits(48) + 1
        if not isinstance(self.session, int) or not 0 < self.session < 2**53:
            raise ValueError('invalid session')
        self.sequence = 0

    def zero(self, epoch, now):
        if not isinstance(epoch, int) or not 0 <= epoch < 2**53 or not math.isfinite(now) or now < 0:
            raise ValueError('invalid epoch or clock')
        self.sequence += 1
        if self.sequence >= 2**53:
            raise OverflowError('lease sequence exhausted')
        # A stop is unconditional at the driver. These timestamp fields are
        # diagnostic only; they never represent or extend a plan's validity.
        return [float(self.session), float(epoch), 1., 0., float(self.sequence),
                float(now), float(now), 0., 0., float(now), time.monotonic()]

    def command(self, epoch, now, request, v, omega, plan_end=None):
        if v == 0. and omega == 0.:
            return self.zero(epoch, now)
        stamp = request.state.stamp
        plan_end = stamp + .1 if plan_end is None else plan_end
        if (not isinstance(epoch, int) or not 0 <= epoch < 2**53 or
                request.epoch != epoch or not isinstance(request.plan_id, int) or
                not 0 < request.plan_id < 2**53 or
                not all(math.isfinite(x) for x in (stamp, now, plan_end, v, omega)) or
                stamp <= 0 or not stamp <= now or now + .1 > plan_end + 1e-10 or
                not 0 <= v <= 1. or abs(omega) > 1.5):
            raise ValueError('invalid or expired plan command')
        self.sequence += 1
        if self.sequence >= 2**53:
            raise OverflowError('lease sequence exhausted')
        return [float(self.session), float(epoch), 1., float(request.plan_id),
                float(self.sequence), float(now), float(now + .1),
                float(v), float(omega), float(now), time.monotonic()]
