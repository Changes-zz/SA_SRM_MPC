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
        self.enabled = os.environ.get('SA_EXP77_TRIGGER', '') == '1'
        self.first_scan_stamp = None
        self.trigger_stamp = None
        self.masked_scans = 0
        self.blackout_active = False

    def receive(self, message, now):
        message = deepcopy(message)
        message.ranges = [min(message.range_max, max(message.range_min, r+self.random.gauss(0., self.noise_std)))
                          if math.isfinite(r) and message.range_min <= r <= message.range_max else r
                          for r in message.ranges]
        if self.enabled:
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            if self.first_scan_stamp is None:
                self.first_scan_stamp = stamp
            if stamp < self.first_scan_stamp:
                raise ValueError('scan clock moved before first acquisition')
            angles = [math.atan2(math.sin(message.angle_min+i*message.angle_increment),
                                 math.cos(message.angle_min+i*message.angle_increment))
                      for i in range(len(message.ranges))]
            hits = [r for angle, r in zip(angles, message.ranges)
                    if abs(angle) <= math.radians(45) and math.isfinite(r) and 1.2 <= r <= 2.6]
            if self.trigger_stamp is None and stamp-self.first_scan_stamp >= 4.0 and len(hits) >= 3:
                self.trigger_stamp = stamp
                print(f'EXP77_TRIGGER scan_stamp={stamp:.6f} first_scan_stamp={self.first_scan_stamp:.6f} range_min={min(hits):.6f} points={len(hits)}', flush=True)
            active = self.trigger_stamp is not None and 0 <= stamp-self.trigger_stamp < .35
            if active != self.blackout_active:
                print(f'EXP77_BLACKOUT active={int(active)} scan_stamp={stamp:.6f}', flush=True)
                self.blackout_active = active
            if active:
                message.ranges = [float('inf') if abs(angle) <= math.radians(55) else r
                                  for angle, r in zip(angles, message.ranges)]
                self.masked_scans += 1
        if len(self.pending) >= self.capacity:
            self.pending.popleft()
            self.dropped += 1
        self.pending.append((now+self.delay, message))

    def ready(self, now):
        while self.pending and self.pending[0][0] <= now:
            yield self.pending.popleft()[1]
