"""Paired scalar position-observation calibration benchmark (synthetic)."""
import json
import numpy as np
from scipy.stats import chi2


def benchmark(n=2000):
    def sample(seed):
        rng = np.random.default_rng(seed)
        quality = rng.uniform(0, 1, n)
        truth = rng.normal(0, .2, n)
        z = truth + rng.normal(size=n)*.1*np.sqrt(1+8*(1-quality))
        return quality, truth, z

    q, truth, z = sample(20270102)
    # Fit measurement variance slope using known calibration truth only.
    slope = max(0., float(np.sum((1-q)*((z-truth)**2/.01-1))
                          / np.sum((1-q)**2)))
    q, truth, z = sample(20270103)
    results = {}
    for name, alpha in (("fixed", np.ones(n)), ("adaptive", 1+slope*(1-q)),
                        ("fixed_calibrated", np.full(n, 1+slope/2))):
        r = .01*alpha
        p = .04
        gain = p/(p+r)
        posterior = (1-gain)*p
        error = truth-gain*z
        nis = z*z/(p+r)
        nees = error*error/posterior
        results[name] = dict(rmse=float(np.sqrt(np.mean(error**2))),
                             mean_nis=float(nis.mean()), mean_nees=float(nees.mean()),
                             coverage95=float(np.mean(nees <= chi2.ppf(.95, 1))),
                             mean_posterior_variance=float(posterior.mean()))
    return dict(n=n, calibration_seed=20270102, validation_seed=20270103,
                slope=slope, results=results)


if __name__ == "__main__":
    print(json.dumps(benchmark(), indent=2))
