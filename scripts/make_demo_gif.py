"""Generate a code-created AEGIS-VIO demo GIF from synthetic diagnostics."""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
import numpy as np

from aegis_vio.navigation.risk import risk_aware_command
from aegis_vio.uncertainty.metrics import uncertainty_risk_score
from aegis_vio.utils.simulation import make_synthetic_trajectory


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", default="assets/demo.gif")
    parser.add_argument("--seed", type=int, default=7)
    args = parser.parse_args()

    data = make_synthetic_trajectory(n=80, seed=args.seed)
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    Path("results/videos").mkdir(parents=True, exist_ok=True)

    fig, ax = plt.subplots(figsize=(6, 4))

    def update(i: int):
        ax.clear()
        P = np.eye(15) * (0.02 + 0.4 * (1.0 - data["vision_quality"][i]))
        risk = uncertainty_risk_score(P, data["vision_quality"][i], trace_scale=1.0)
        cmd = risk_aware_command(risk)
        ax.plot(data["gt_xyz"][: i + 1, 0], data["gt_xyz"][: i + 1, 1], label="ground truth")
        ax.plot(data["est_xyz"][: i + 1, 0], data["est_xyz"][: i + 1, 1], label="estimated")
        ax.scatter(data["est_xyz"][i, 0], data["est_xyz"][i, 1], s=30)
        ax.set_title(f"risk={risk:.2f}, vision={data['vision_quality'][i]:.2f}, mode={cmd.mode}")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.legend(loc="upper left")
        ax.grid(True)

    anim = FuncAnimation(fig, update, frames=len(data["time"]), interval=80)
    anim.save(out, writer=PillowWriter(fps=12))
    plt.close(fig)
    print(f"Wrote {out}")


if __name__ == "__main__":
    main()
