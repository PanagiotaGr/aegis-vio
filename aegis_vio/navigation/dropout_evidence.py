"""Offline evidence from a bounded navigation stereo interruption.

All times are simulated nanoseconds associated with observed ROS messages.
No guard command, estimated pose or sensor measurement is generated here.
"""
from __future__ import annotations

import math


def evaluate_dropout(dropout, risk, updates, commands, truth):
    """Require motion before loss, sustained stop, new visual updates and resumed motion."""
    start = end = None
    for t, active in dropout:
        if active and start is None:
            start = t
        elif not active and start is not None:
            end = t
            break
    if start is None or end is None or end-start < 1_000_000_000:
        return {"passed": False, "reason": "No complete observed dropout interval"}
    def moving(c):
        return abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4
    before = [c for c in commands if start-3_000_000_000 <= c[0] < start]
    stopped = [c for c in commands if start+750_000_000 <= c[0] < end]
    high = [r for t,r in risk if start+750_000_000 <= t < end]
    pre_updates = [n for t,n in updates if t < start]
    during = [n for t,n in updates if start+250_000_000 <= t < end]
    post = [t for t,n in updates if end <= t <= end+5_000_000_000
            and during and n > max(during)]
    fresh = [t for t,r in risk if post and post[0] <= t <= end+5_000_000_000
             and math.isfinite(r) and 0 <= r < .75]
    resumed = [c for c in commands if fresh and fresh[0] <= c[0] <= end+8_000_000_000
               and moving(c)]
    positions = [p for p in truth if end <= p[0] <= end+8_000_000_000]
    displacement = max((math.hypot(p[1]-positions[0][1],p[2]-positions[0][2])
                        for p in positions), default=0.)
    checks = {
        "motion_before_dropout": any(map(moving,before)),
        "high_risk_during_dropout": len(high) >= 5 and all(math.isfinite(r) and .75 <= r <= 1 for r in high),
        "zero_commands_during_dropout": len(stopped) >= 5 and not any(map(moving,stopped)),
        "accepted_updates_paused": bool(pre_updates and during and min(during) == max(during)
                                        and min(during) >= max(pre_updates)),
        "new_visual_update": bool(post),
        "risk_recovered": bool(fresh),
        "motion_resumed": bool(resumed),
        "physical_displacement_observed": displacement >= .05,
    }
    return {"passed": all(checks.values()), "checks": checks,
            "dropout_start_ns": int(start), "dropout_end_ns": int(end),
            "observed_duration_s": (end-start)*1e-9,
            "post_dropout_displacement_m": displacement,
            "stopped_command_samples": len(stopped),
            "high_risk_samples": len(high),
            "first_new_update_ns": post[0] if post else None,
            "first_resumed_command_ns": resumed[0][0] if resumed else None}
