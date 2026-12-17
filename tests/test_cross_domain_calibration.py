"""Software-only tests for causal threshold adaptation."""
import numpy as np

from research.map_integrity.cross_domain_calibration import policies


def test_policy_prefix_invariance_and_cap():
    t = np.arange(30, dtype=float)
    score = np.arange(30, dtype=float)
    x = np.zeros((30, 9))
    a = policies(score, t, x, 3., 10.)
    changed = score.copy()
    changed[16:] += 1000
    b = policies(changed, t, x, 3., 10.)
    for key in a:
        assert np.array_equal(a[key][:16], b[key][:16])
        assert np.array_equal(a[key][:16], policies(score[:16], t[:16], x[:16], 3., 10.)[key])
    assert not a['capped'][score > 10.].any()


def test_current_health_guard_blocks_unhealthy():
    t = np.arange(30, dtype=float)
    score = np.zeros(30)
    x = np.zeros((30, 9))
    x[10, 0] = .75
    x[11, 5] = .3
    a = policies(score, t, x, 1., 2.)
    assert a['rolling'].all()
    assert not a['guarded_rolling'][10:12].any()
    assert a['guarded_rolling'].sum() == 28
