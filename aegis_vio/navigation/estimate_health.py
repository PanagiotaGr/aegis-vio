"""Fail-closed timestamp checks shared by the live VIO node and tests."""
import math


MAX_ESTIMATE_AGE_NS = 500_000_000
MAX_IMU_GAP_NS = 250_000_000


def fresh_stamp(now_ns, stamp_ns):
    return stamp_ns is not None and 0 <= now_ns-stamp_ns < MAX_ESTIMATE_AGE_NS


def imu_gap_valid(previous_ns, stamp_ns):
    return previous_ns is None or 0 < stamp_ns-previous_ns <= MAX_IMU_GAP_NS


def effective_risk(raw_risk, failed, now_ns, imu_ns, estimate_ns):
    if (failed or not fresh_stamp(now_ns, imu_ns)
            or not fresh_stamp(now_ns, estimate_ns)
            or not math.isfinite(raw_risk) or not 0 <= raw_risk <= 1):
        return 1.0
    return float(raw_risk)
