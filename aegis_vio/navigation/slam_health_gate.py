"""Experimental scan admission based on atomic VIO health, not ground truth.

Only SLAM scans are filtered. The independent LiDAR safety path is unchanged.
Consecutive healthy state samples bracket admissible scan timestamps; this is
a conservative diagnostic policy, not proof of localization accuracy.
"""
import math


class SlamHealthGate:
    def __init__(self, max_gap_ns=250_000_000, max_age_ns=500_000_000):
        self.max_gap_ns = max_gap_ns
        self.max_age_ns = max_age_ns
        self.state_ns = None
        self.clock_ns = None
        self.good_since = None

    def reset(self):
        self.state_ns = self.clock_ns = self.good_since = None

    def update(self, sample):
        try:
            state, clock = sample["state_ns"], sample["clock_ns"]
            risk, dropout = sample["risk"], sample["dropout"]
            if (type(state) is not int or type(clock) is not int
                    or state < 0 or not 0 <= clock-state < self.max_age_ns
                    or type(dropout) is not bool or isinstance(risk, bool)
                    or not math.isfinite(risk) or not 0 <= risk <= 1):
                raise ValueError("Invalid health")
        except (KeyError, TypeError, ValueError):
            self.reset()
            return
        previous_state, previous_clock = self.state_ns, self.clock_ns
        if ((previous_state is not None and state < previous_state)
                or (previous_clock is not None and clock < previous_clock)):
            self.reset()
            return
        self.state_ns, self.clock_ns = state, clock
        if dropout or risk >= .75:
            self.good_since = None
        elif ((previous_state is None or state > previous_state)
                and (self.good_since is None or previous_state is None
                     or state-previous_state > self.max_gap_ns
                     or clock-previous_clock > self.max_gap_ns)):
            self.good_since = state

    def allows(self, stamp_ns, now_ns):
        return (self.good_since is not None and self.state_ns > self.good_since
                and self.good_since <= stamp_ns <= self.state_ns
                and 0 <= now_ns-self.clock_ns < self.max_age_ns)
