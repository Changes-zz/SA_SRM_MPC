"""Seeded validation-only scan noise and bounded delivery delay."""
from collections import deque
from copy import deepcopy
import math
import random


class ScanImpairment:
    def __init__(self, noise_std=0., delay=0., seed=1, capacity=100):
        if not all(math.isfinite(x) and x >= 0 for x in (noise_std, delay)) or capacity < 1:
            raise ValueError('invalid scan impairment')
        self.noise_std, self.delay, self.capacity = noise_std, delay, capacity
        self.random = random.Random(seed)
        self.pending = deque()
        self.dropped = 0

    def receive(self, message, now):
        message = deepcopy(message)
        message.ranges = [min(message.range_max, max(message.range_min, r+self.random.gauss(0., self.noise_std)))
                          if math.isfinite(r) and message.range_min <= r <= message.range_max else r
                          for r in message.ranges]
        if len(self.pending) >= self.capacity:
            self.pending.popleft()
            self.dropped += 1
        self.pending.append((now+self.delay, message))

    def ready(self, now):
        while self.pending and self.pending[0][0] <= now:
            yield self.pending.popleft()[1]
