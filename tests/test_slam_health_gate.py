from aegis_vio.navigation.slam_health_gate import SlamHealthGate


def sample(state, risk=.2, dropout=False, delay=20):
    return {"state_ns": state, "clock_ns": state+delay, "risk": risk, "dropout": dropout}


def test_bracket_and_dropout_no_replay():
    gate = SlamHealthGate(max_gap_ns=100, max_age_ns=500)
    gate.update(sample(100))
    assert not gate.allows(100, 120)
    gate.update(sample(150))
    assert gate.allows(125, 170)
    assert not gate.allows(151, 170)
    gate.update(sample(180, risk=1., dropout=True))
    assert not gate.allows(125, 200)
    gate.update(sample(200))
    gate.update(sample(250))
    assert not gate.allows(180, 270)
    assert gate.allows(225, 270)
    assert not gate.allows(225, 770)


def test_gap_invalid_and_duplicate_after_high():
    gate = SlamHealthGate(max_gap_ns=100, max_age_ns=500)
    gate.update(sample(100))
    gate.update(sample(300))
    assert not gate.allows(200, 320)
    gate.update(sample(350))
    assert gate.allows(325, 370)
    gate.update(sample(350, risk=.75))
    gate.update(sample(350))
    assert not gate.allows(350, 370)
    gate.update(sample(400))
    gate.update(sample(450))
    assert gate.allows(425, 470)
    gate.update({"risk": .2})
    assert not gate.allows(425, 470)
