"""Seeded validation-only scan noise and bounded delivery delay."""
from collections import deque
from copy import deepcopy
import math
import random
import os


class ScanImpairment:
    def __init__(self, noise_std=0., delay=0., seed=1, capacity=100):
        if not all(math.isfinite(x) and x >= 0 for x in (noise_std, delay)) or capacity < 1:
            raise ValueError('invalid scan impairment')
        self.noise_std, self.delay, self.capacity = noise_std, delay, capacity
        self.random = random.Random(seed)
        self.pending = deque()
        self.dropped = 0
        # Optional isolated experiment: time is relative to the first scan's
        # acquisition stamp, never wall-clock receipt or delayed delivery.
        spec = os.environ.get('SA_EXP76_BLACKOUT', '')
        self.blackout = None
        self.first_scan_stamp = None
        self.masked_scans = 0
        self.blackout_active = False
        if spec:
            self.blackout = []
            for pulse in spec.split(';'):
                fields = [float(x) for x in pulse.split(',')]
                if len(fields) != 4 or not all(math.isfinite(x) for x in fields):
                    raise ValueError('SA_EXP76_BLACKOUT expects start,duration,min_deg,max_deg per pulse')
                start, duration, lo, hi = fields
                if start < 0 or duration <= 0 or not -180 <= lo < hi <= 180:
                    raise ValueError('invalid blackout interval or sector')
                self.blackout.append((start, duration, math.radians(lo), math.radians(hi)))

    def receive(self, message, now):
        message = deepcopy(message)
        message.ranges = [min(message.range_max, max(message.range_min, r+self.random.gauss(0., self.noise_std)))
                          if math.isfinite(r) and message.range_min <= r <= message.range_max else r
                          for r in message.ranges]
        if self.blackout is not None:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if self.first_scan_stamp is None:
                self.first_scan_stamp = stamp
            if stamp < self.first_scan_stamp:
                raise ValueError('scan clock moved before first acquisition')
            active = [(lo, hi) for start, duration, lo, hi in self.blackout
                      if start <= stamp-self.first_scan_stamp < start+duration]
            if bool(active) != self.blackout_active:
                print(f'EXP76_BLACKOUT active={int(bool(active))} scan_stamp={stamp:.6f} first_scan_stamp={self.first_scan_stamp:.6f}', flush=True)
                self.blackout_active = bool(active)
            if active:
                message.ranges = [float('inf') if any(lo <= math.atan2(math.sin(message.angle_min+i*message.angle_increment),
                                                                   math.cos(message.angle_min+i*message.angle_increment)) <= hi for lo, hi in active) else r
                                  for i, r in enumerate(message.ranges)]
                self.masked_scans += 1
        if len(self.pending) >= self.capacity:
            self.pending.popleft()
            self.dropped += 1
        self.pending.append((now+self.delay, message))

    def ready(self, now):
        while self.pending and self.pending[0][0] <= now:
            yield self.pending.popleft()[1]
