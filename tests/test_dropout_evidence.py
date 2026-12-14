from aegis_vio.navigation.dropout_evidence import evaluate_dropout


def fixture():
    second = 1_000_000_000
    dropout = [(0, False), (10*second, True), (12*second, False)]
    risk = [(10*second+i*100_000_000, 1.) for i in range(8,20)] + [(13*second,.3)]
    updates = [(9*second,10), (11*second,10), (11_500_000_000,10), (12_500_000_000,11)]
    commands = [(9*second,.1,0.)] + [(10*second+i*100_000_000,0.,0.) for i in range(8,20)]
    commands += [(13_100_000_000,.1,0.)]
    truth = [(12*second,0.,0.), (15*second,.2,0.)]
    return dropout,risk,updates,commands,truth


def test_recovery_requires_all_observations():
    assert evaluate_dropout(*fixture())["passed"]


def test_missing_motion_or_new_update_fails():
    d,r,u,c,p = fixture()
    assert not evaluate_dropout(d,r,u[:-1],c,p)["passed"]
    assert not evaluate_dropout(d,r,u,c[:-1],p)["passed"]
    assert not evaluate_dropout(d,r,u,c,[])["passed"]
    assert not evaluate_dropout(d[:-1],r,u,c,p)["passed"]


def test_motion_during_high_risk_fails():
    d,r,u,c,p = fixture()
    c.insert(2,(11*1_000_000_000,.1,0.))
    assert not evaluate_dropout(d,r,u,c,p)["passed"]
