"""Replay the same recorded Gazebo camera/IMU messages through five backends."""
import argparse
import csv
import json
import sys
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from aegis_vio.core.state import VIOState
from aegis_vio.estimation.ekf import ErrorStateEKF
from aegis_vio.estimation.ground_inertial import GroundConstrainedInertial
from aegis_vio.estimation.stereo_inertial import StereoInertial
from aegis_vio.estimation.structureless_inertial import StructurelessInertial
from aegis_vio.frontend.stereo_vo import StereoVO
from aegis_vio.uncertainty.metrics import nees


def replay(root):
    acquisition = json.loads((root/"extraction.json").read_text())
    if (acquisition["source_run"], acquisition["artifact"]) != (49256059295, 16737847365):
        raise ValueError("Expected verified original Gazebo artifact")
    with np.load(root/"imu.npz") as imu, np.load(root/"stereo.npz") as st, \
            np.load(root/"gt.npz") as gt, np.load(root/"wheel.npz") as wheel:
        t_i, im = imu["t"], imu["values"]
        t_cam, left, right = st["t"], st["left"], st["right"]
        t_g, g = gt["t"], gt["values"]
        tw, wp = wheel["t"], wheel["values"]
    t0 = int(t_i[0])
    drop = (5, 7)
    cv2.setNumThreads(1)
    optical = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    transforms = []
    for y in (.06, -.06):
        T = np.eye(4)
        T[:3, :3] = optical
        T[:3, 3] = [.19, y, .08]
        transforms.append(T)
    f = 160/np.tan(1.1/2)
    K = np.array([[f, 0, 159.5], [0, f, 119.5], [0, 0, 1.]])
    T0 = np.eye(4)
    T0[:3, 3] = [0., 0., .15]
    engines = {}
    for name, cls, adaptive in (
        ("chained_fixed", StereoInertial, False),
        ("chained_adaptive", StereoInertial, True),
        ("structureless_fixed", StructurelessInertial, False),
        ("structureless_adaptive", StructurelessInertial, True),
        ("ground_adaptive", GroundConstrainedInertial, True),
    ):
        vo = StereoVO(K, np.zeros(5), K, np.zeros(5), *transforms, (320, 240), T0.copy())
        engines[name] = cls(vo, ErrorStateEKF(VIOState(p_wb=T0[:3, 3].copy())),
                            adaptive=adaptive)
    rows = {name: [] for name in engines}
    i = 0
    for j, t in enumerate(t_cam):
        t = int(t)
        while i < len(t_i) and t_i[i] <= t:
            for engine in engines.values():
                engine.push_imu(int(t_i[i]), im[i, :3], im[i, 3:])
            i += 1
        truth = None
        if t_g[0] <= t <= t_g[-1]:
            truth = np.array([np.interp(t, t_g, g[:, k]) for k in range(3)])
        for name, engine in engines.items():
            cv2.setRNGSeed(7)
            enabled = not drop[0] <= (t-t0)*1e-9 < drop[1]
            updated = engine.push_stereo(t, left[j], right[j]) if enabled else False
            if not enabled and engine.time_ns is not None:
                engine.advance(t)
            if engine.time_ns is None or truth is None:
                continue
            s = engine.ekf.state
            rows[name].append([t, *s.p_wb, *truth, int(updated), engine.risk(),
                               nees(s.p_wb-truth, s.position_covariance)])
    common = np.array(sorted(set.intersection(*(
        set(int(row[0]) for row in values) for values in rows.values()))), np.int64)
    if len(common) != 122 or common[0] < tw[0] or common[-1] > tw[-1]:
        raise ValueError("Unexpected common evaluation interval")
    metrics, curves = {}, {}
    for name, records in rows.items():
        d = {int(r[0]): r for r in records}
        a = np.array([d[t] for t in common], float)
        norm = np.linalg.norm(a[:, 1:4]-a[:, 4:7], axis=1)
        curves[name] = norm
        metrics[name] = {
            "ate_rmse_m": float(np.sqrt(np.mean(norm**2))),
            "final_error_m": float(norm[-1]),
            "mean_nees_3d": float(a[:, 9].mean()),
            "visual_updates_total": engines[name].visual_updates,
            "visual_updates_matched": int(a[:, 7].sum()),
            "ground_updates": getattr(engines[name], "ground_updates", None),
            "ground_rejected": getattr(engines[name], "ground_rejected", None),
        }
        with (root/(name+".csv")).open("w", newline="") as h:
            writer = csv.writer(h)
            writer.writerow(["timestamp_ns", "est_x", "est_y", "est_z",
                             "gt_x", "gt_y", "gt_z", "updated", "risk", "position_nees_3d"])
            writer.writerows(records)
    truth = a[:, 4:7]
    w = np.stack([np.interp(common, tw, wp[:, k]) for k in range(3)], axis=1)
    w[:, 2] += .15  # known initial frame translation; no fitted alignment
    for name, pos in (("wheel", w), ("stationary", np.broadcast_to([0, 0, .15], truth.shape))):
        norm = np.linalg.norm(pos-truth, axis=1)
        curves[name] = norm
        metrics[name] = {"ate_rmse_m": float(np.sqrt(np.mean(norm**2))),
                         "final_error_m": float(norm[-1])}
    manifest = {"evidence": "offline_replay_of_actual_gazebo_mcap_prefix",
                "source_run": 49256059295, "artifact": 16737847365,
                "input_stereo_pairs": len(t_cam), "input_imu_samples": len(t_i),
                "dropout_elapsed_s": list(drop), "paired_samples": len(common),
                "paired_start_ns": int(common[0]), "paired_end_ns": int(common[-1]),
                "opencv": cv2.__version__, "numpy": np.__version__, "metrics": metrics,
                "limitations": "Same previously recorded closed-loop trajectory, not new live simulation; chronological replay differs from live arrival/dropout timing; no tuned ground truth, same-room development only; wheel known spawn z offset."}
    report = json.dumps(manifest, indent=2, allow_nan=False)
    (root/"replay_manifest.json").write_text(report+"\n")
    print(report)
    fig, ax = plt.subplots(figsize=(9, 5), layout="constrained")
    for name, curve in curves.items():
        ax.plot((common-t0)/1e9, curve, label=name)
    ax.axvspan(5, 7, alpha=.12, label="Replay visual dropout")
    ax.set(xlabel="Elapsed simulator time (s)", ylabel="3D position error (m)",
           title="Offline replay of actual Gazebo stereo/IMU recording")
    ax.grid(alpha=.2)
    ax.legend(fontsize=8)
    fig.savefig(root/"replay_error.png", dpi=180)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    replay(parser.parse_args().root)
