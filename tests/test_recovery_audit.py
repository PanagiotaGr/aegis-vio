import numpy as np
import pytest

from research.map_integrity.recovery_audit import audit, runs


def test_runs_split_at_gap_and_false():
    assert runs([True, True, True, True, True, False, True],
                [0., .1, .2, 1., 1.1, 1.2, 1.3], min_span=.09) == [(0,2),(3,4)]


def test_observed_opportunity_and_reentry():
    t = np.arange(30)*.1
    error = np.r_[np.full(10,.2), np.zeros(20)]
    keep = np.ones(30, bool)
    keep[:5] = False
    keep[10:15] = False
    r = audit(keep, error, t)
    assert r['bad_episodes'] == 1
    assert r['blocked_at_onset'] == 1
    assert r['reentries_during_bad'] == 1
    assert r['observed_good_opportunities'] == 1
    assert r['opportunities_never_admitted'] == 0
    assert r['median_first_admit_delay_s_conditional'] == pytest.approx(.5)


def test_no_observed_admission_and_invalid_stream():
    t = np.arange(30)*.1
    r = audit(np.zeros(30,bool), np.r_[np.full(10,.2), np.zeros(20)], t)
    assert r['opportunities_never_admitted'] == 1
    assert r['median_first_admit_delay_s_conditional'] is None
    with pytest.raises(ValueError):
        audit([True,True],[.1,.2],[0.,0.])
