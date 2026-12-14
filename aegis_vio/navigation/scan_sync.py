"""Bounded chronological scan buffer for a delayed transform stream.

The timestamp is never rewritten. The navigation safety scan bypasses this
buffer entirely. The payload is opaque (a ROS message in the native relay).
"""
from collections import deque


class ScanSync:
    def __init__(self, capacity=20, max_span_ns=2_000_000_000, max_age_ns=500_000_000):
        if min(capacity,max_span_ns,max_age_ns) <= 0:
            raise ValueError("Invalid buffer limits")
        self.capacity = capacity
        self.max_span_ns = max_span_ns
        self.max_age_ns = max_age_ns
        self.pending = deque()
        self.latest_scan = -1
        self.dropped = 0
        self.forwarded = 0

    def append(self, stamp, payload):
        if stamp <= self.latest_scan:
            self.dropped += 1
            return
        self.latest_scan = stamp
        self.pending.append((stamp,payload))
        while self.pending and (len(self.pending)>self.capacity or
                                stamp-self.pending[0][0]>self.max_span_ns):
            self.pending.popleft()
            self.dropped += 1

    def release(self, odom_stamp, now):
        result = []
        while self.pending:
            stamp,payload = self.pending[0]
            if now-stamp >= self.max_age_ns:
                self.pending.popleft()
                self.dropped += 1
                continue
            if stamp>odom_stamp or stamp>now:
                break
            self.pending.popleft()
            result.append((stamp,payload))
            self.forwarded += 1
        return result
