"""Exploratory causal innovation correction ablation; not augmented-state filtering."""
import json

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.stats import chi2

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise


def whiteness_pvalue(values, lag=3):
    """Approximate componentwise Ljung-Box p-values, observation-index lags."""
    x = np.asarray(values)
    x = x-x.mean(axis=0)
    n = len(x)
    denominator = np.maximum(np.sum(x*x, axis=0), 1e-12)
    q = np.zeros(3)
    for k in range(1, lag+1):
        rho = np.sum(x[k:]*x[:-k], axis=0)/denominator
        q += rho*rho/(n-k)
    return chi2.sf(n*(n+2)*q, lag)


def benchmark(n=200, bootstrap=2000, domain="gaussian"):
    cal = np.random.default_rng(20270104)
    q = cal.uniform(0, 1, 2000)
    residual = cal.normal(size=(2000, 3))*.1*np.sqrt(1+8*(1-q[:, None]))
    slope = max(0., float(np.sum((1-q)*(np.mean(residual**2, axis=1)/.01-1))
                          / np.sum((1-q)**2)))
    rng = np.random.default_rng(20270105)
    noise = IMUNoise(gyro=.002, accel=.03, gyro_bias=.0005, accel_bias=.005)
    dt = .02
    names = ("fixed", "fixed_calibrated", "adaptive", "bias", "correlation", "robust", "combined")
    metrics = {name: [] for name in names}
    for _ in range(n):
        filters = [ErrorStateEKF(state=VIOState(covariance=np.eye(15)*1e-10),
                                 noise=noise) for name in names]
        p, v, bg, ba = np.zeros((4, 3))
        attitude = Rotation.identity()
        rows = [[] for name in names]
        previous = rng.normal(size=3)
        histories = [[] for name in names]
        diagnostics = [[] for name in names]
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
            for name, ekf, row, history, diagnostic in zip(names, filters, rows, histories, diagnostics):
                alpha = 1 if name == "fixed" else (1+slope/2 if name == "fixed_calibrated" else 1+slope*(1-quality))
                r = .01*alpha
                raw = (z-ekf.state.p_wb)/np.sqrt(r)
                past = np.asarray(history)
                bias = np.zeros(3)
                rho = 0.
                if len(past) >= 5:
                    center = past.mean(axis=0)
                    if name in ("bias", "combined"):
                        bias = .5*center
                    centered = past-center
                    if name in ("correlation", "combined"):
                        rho = float(np.clip(np.sum(centered[1:]*centered[:-1]) /
                                            max(np.sum(centered[:-1]**2), 1e-12), 0, .8))
                correction = bias + (rho*(past[-1]-bias) if len(past) else 0)
                corrected = z-np.sqrt(r)*correction
                delta = corrected-ekf.state.p_wb
                s = ekf.state.covariance[:3, :3]+np.eye(3)*r
                pre_nis = float(delta@np.linalg.solve(s, delta))
                diagnostic.append(np.linalg.solve(np.linalg.cholesky(s), delta))
                inflation = max(1., pre_nis/7.8147279) if name in ("robust", "combined") else 1.
                nis = ekf.visual_position_update(corrected, np.eye(3)*r*inflation)["nis"]
                history.append(raw)
                history[:] = history[-10:]
                e = p-ekf.state.p_wb
                cov = ekf.state.covariance[:3, :3]
                nees = float(e@np.linalg.solve(cov, e))
                row.append([e@e, nis, nees, nees <= chi2.ppf(.95, 3), np.trace(cov), pre_nis])
        for name, row, diagnostic in zip(names, rows, diagnostics):
            rejection = np.any(whiteness_pvalue(diagnostic) < .05/3)
            metrics[name].append(np.r_[np.mean(row, axis=0), float(rejection)])
    arrays = {name: np.asarray(rows) for name, rows in metrics.items()}
    result = {}
    for name, arr in arrays.items():
        m = arr.mean(axis=0)
        result[name] = dict(rmse=float(np.sqrt(m[0])), nis=float(m[1]),
                            nees=float(m[2]), coverage95=float(m[3]), trace=float(m[4]), pre_robust_nis=float(m[5]), whiteness_rejection_rate=float(m[6]))
    rng = np.random.default_rng(20270106)
    idx = rng.integers(0, n, size=(bootstrap, n))
    intervals = {}
    for name in names[:-1]:
        diff = np.sqrt(arrays[name][idx, 0].mean(axis=1))-np.sqrt(arrays["combined"][idx, 0].mean(axis=1))
        intervals[name] = np.quantile(diff, [.025, .975]).tolist()
    return dict(trials=n, slope=slope, results=result, paired_rmse_gain_ci95=intervals)


if __name__ == "__main__":
    print(json.dumps({domain: benchmark(domain=domain) for domain in
                      ("gaussian", "student_t", "biased", "correlated")}, indent=2))
