"""Paired dynamic SE(3) position-proxy ESKF benchmark."""
import json

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise


def benchmark(n=200, bootstrap=2000, domain="gaussian"):
    cal = np.random.default_rng(20270104)
    q = cal.uniform(0, 1, 2000)
    residual = cal.normal(size=(2000, 3))*.1*np.sqrt(1+8*(1-q[:, None]))
    slope = max(0., float(np.sum((1-q)*(np.mean(residual**2, axis=1)/.01-1))
                          / np.sum((1-q)**2)))
    rng = np.random.default_rng(20270105)
    noise = IMUNoise(gyro=.002, accel=.03, gyro_bias=.0005, accel_bias=.005)
    dt = .02
    names = ("fixed", "fixed_calibrated", "adaptive")
    metrics = {name: [] for name in names}
    for _ in range(n):
        filters = [ErrorStateEKF(state=VIOState(covariance=np.eye(15)*1e-10),
                                 noise=noise) for name in names]
        p, v, bg, ba = np.zeros((4, 3))
        attitude = Rotation.identity()
        rows = [[] for name in names]
        previous = rng.normal(size=3)
        for k in range(1, 101):
            t = (k-.5)*dt
            a = np.array([.8*np.cos(3*t), .6*np.sin(2*t), .2*np.cos(t)])
            w = np.array([.3*np.cos(t), .25*np.sin(2*t), .5])
            mid = attitude*Rotation.from_rotvec(w*dt/2)
            force = mid.inv().apply(a+[0, 0, 9.81])
            p += v*dt+.5*a*dt**2
            v += a*dt
            attitude = attitude*Rotation.from_rotvec(w*dt)
            ug, vg, ua, va = rng.standard_normal((4, 3))
            sg, sa = noise.gyro_bias*np.sqrt(dt), noise.accel_bias*np.sqrt(dt)
            gyro = w+bg+sg*(.5*ug+vg/np.sqrt(12))+noise.gyro/np.sqrt(dt)*rng.normal(size=3)
            accel = force+ba+sa*(.5*ua+va/np.sqrt(12))+noise.accel/np.sqrt(dt)*rng.normal(size=3)
            bg += sg*ug
            ba += sa*ua
            for ekf in filters:
                ekf.propagate(accel, gyro, dt)
            if k%5 or 40 < k <= 60:
                continue
            quality = rng.uniform()
            innovation = rng.normal(size=3)
            if domain == "student_t":
                innovation = rng.standard_t(3, size=3)/np.sqrt(3)
            elif domain == "biased":
                innovation += np.array([.8, -.5, .3])
            elif domain == "correlated":
                previous = .8*previous+.6*innovation
                innovation = previous
            z = p+.1*np.sqrt(1+8*(1-quality))*innovation
            for ekf, alpha, row in zip(filters, (1, 1+slope/2, 1+slope*(1-quality)), rows):
                nis = ekf.visual_position_update(z, np.eye(3)*.01*alpha)["nis"]
                e = p-ekf.state.p_wb
                cov = ekf.state.covariance[:3, :3]
                nees = float(e@np.linalg.solve(cov, e))
                row.append([e@e, nis, nees, nees <= chi2.ppf(.95, 3), np.trace(cov)])
        for name, row in zip(names, rows):
            metrics[name].append(np.mean(row, axis=0))
    arrays = {name: np.asarray(rows) for name, rows in metrics.items()}
    result = {}
    for name, arr in arrays.items():
        m = arr.mean(axis=0)
        result[name] = dict(rmse=float(np.sqrt(m[0])), nis=float(m[1]),
                            nees=float(m[2]), coverage95=float(m[3]), trace=float(m[4]))
    rng = np.random.default_rng(20270106)
    idx = rng.integers(0, n, size=(bootstrap, n))
    intervals = {}
    for name in names[:2]:
        diff = np.sqrt(arrays[name][idx, 0].mean(axis=1))-np.sqrt(arrays["adaptive"][idx, 0].mean(axis=1))
        intervals[name] = np.quantile(diff, [.025, .975]).tolist()
    return dict(trials=n, slope=slope, results=result, paired_rmse_gain_ci95=intervals)


if __name__ == "__main__":
    print(json.dumps({domain: benchmark(domain=domain) for domain in
                      ("gaussian", "student_t", "biased", "correlated")}, indent=2))
