"""Time-only native dynamic obstacle command and offline recovery evidence."""
from __future__ import annotations

CROSS_END_S = 12.0
RETREAT_START_S = 22.0
RETREAT_END_S = 29.0


def obstacle_velocity(elapsed_s, schedule):
    """Fixed command schedule; never uses robot or obstacle ground truth."""
    if schedule not in ("park", "retreat"):
        raise ValueError("Unknown obstacle schedule")
    if 0 <= elapsed_s < CROSS_END_S:
        return 0.0, .25
    if schedule == "retreat" and RETREAT_START_S <= elapsed_s < RETREAT_END_S:
        return .25, 0.0
    return 0.0, 0.0


def visual_recovery(frontend, risk, commands, start_ns):
    """Report observed loss/stop/recovery sequence, without inventing motion.

    Receipt timestamps are used for diagnostics, not estimator state timing.
    A loss must last at least 0.5 seconds; require risk >=.75 and a zero
    command during that episode, then >=8 landmarks and actual nonzero
    command after the episode. Report all observations, including no loss.
    """
    rows = [r for r in frontend if r[0] >= start_ns]
    episodes = []
    first = last = None
    for row in rows:
        t = row[0]
        if row[5] < 8:
            if first is None:
                first = t
            last = t
            continue
        if first is not None and last-first >= 500_000_000:
            episodes.append((first, last, t))
        first = last = None
    if first is not None and last-first >= 500_000_000:
        episodes.append((first, last, None))
    result = []
    for first, last, recovered in episodes:
        high = any(first <= r[0] <= last and r[1] >= .75 for r in risk)
        stopped = any(first <= c[0] <= last and abs(c[1]) <= 1e-4 and abs(c[2]) <= 1e-4
                      for c in commands)
        resumed = recovered is not None and any(
            recovered <= c[0] <= recovered+5_000_000_000
            and (abs(c[1]) > 1e-4 or abs(c[2]) > 1e-4) for c in commands)
        result.append({"loss_start_ns": int(first), "loss_end_ns": int(last),
                       "landmarks_recovered_ns": None if recovered is None else int(recovered),
                       "high_risk_observed": high, "zero_command_observed": stopped,
                       "nonzero_command_within_5s_of_recovery": resumed})
    return {"loss_episodes": result, "loss_observed": bool(result),
            "recovery_observed": any(r["high_risk_observed"] and r["zero_command_observed"]
                                     and r["nonzero_command_within_5s_of_recovery"] for r in result)}
