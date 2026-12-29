"""Independent TUM-VI room replay; existing VIO backend, fisheye front end only."""
import argparse
import csv
import hashlib
import json
import re
import shutil
import subprocess
import tarfile
from pathlib import Path, PurePosixPath

import cv2
import numpy as np
import yaml

from aegis_vio.core.state import VIOState, normalize_quaternion
from aegis_vio.estimation.ekf import ErrorStateEKF, IMUNoise, rotation_matrix
from aegis_vio.estimation.structureless_inertial import StructurelessInertial
from aegis_vio.frontend.stereo_vo import StereoVO
from aegis_vio.uncertainty.metrics import nees
from scripts.audit_euroc import read_stream
from scripts.run_euroc_stereo_inertial import gt_at

ROOMS = ("room1", "room2")
BASE_URL = "https://cdn3.vision.in.tum.de/tumvi/exported/euroc/512_16/"
CAL_SHA = "69488123ed9362dd44b6f28e7f4680abbff1442b"


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def extract(archive, target):
    """Extract only the EuRoC sensor subtree, never archive links or metadata."""
    target.mkdir(parents=True, exist_ok=False)
    seen = set()
    roots = set()
    with tarfile.open(archive, "r:*") as tar:
        for member in tar:
            name = PurePosixPath(member.name)
            if name.is_absolute() or ".." in name.parts:
                raise ValueError(f"Unsafe archive path: {member.name}")
            parts = name.parts
            if not parts:
                continue
            if parts[0] == "mav0":
                prefix = ("mav0",)
            elif len(parts) >= 2 and parts[1] == "mav0":
                prefix = parts[:2]
            else:
                # Official archives also contain DSO exports with symlinks.
                # They are not consumed by this replay.
                continue
            roots.add(prefix)
            if len(roots) != 1:
                raise ValueError("Multiple TUM-VI mav0 trees")
            path = target.joinpath(*parts)
            if (not path.resolve().is_relative_to(target.resolve())
                    or not (member.isfile() or member.isdir())):
                raise ValueError(f"Unsafe sensor archive member: {member.name}")
            if member.isdir():
                path.mkdir(parents=True, exist_ok=True)
                continue
            if parts in seen:
                raise ValueError(f"Duplicate sensor archive member: {member.name}")
            seen.add(parts)
            path.parent.mkdir(parents=True, exist_ok=True)
            data = tar.extractfile(member)
            if data is None:
                raise ValueError(f"Unreadable sensor archive member: {member.name}")
            with data, path.open("xb") as out:
                shutil.copyfileobj(data, out)
    if len(roots) != 1:
        raise ValueError("Expected one TUM-VI mav0 tree")
    root = target.joinpath(*next(iter(roots)))
    for sensor in ("cam0", "cam1", "imu0", "mocap0"):
        if not (root / sensor / "data.csv").is_file():
            raise ValueError(f"Missing required sensor stream: {sensor}")
    return root


def yaml_config(path):
    return yaml.safe_load("\n".join(line for line in path.read_text().splitlines()
                                    if not line.startswith("%YAML")))


def camera(cfg):
    if (cfg["camera_model"] != "pinhole" or cfg["distortion_model"] != "equidistant"
            or tuple(cfg["resolution"]) != (512, 512)):
        raise ValueError("Expected 512px equidistant camera calibration")
    fx, fy, cx, cy = cfg["intrinsics"]
    K = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], float)
    D = np.array(cfg["distortion_coeffs"], float)
    T = np.array(cfg["T_cam_imu"], float)
    if (D.shape != (4,) or T.shape != (4, 4) or not np.isfinite(T).all()
            or not np.isfinite(K).all() or not np.isfinite(D).all()
            or min(fx, fy) <= 0 or not np.allclose(T[3], [0, 0, 0, 1])
            or not np.allclose(T[:3,:3].T@T[:3,:3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(T[:3,:3]), 1., atol=1e-5)):
        raise ValueError("Invalid calibrated geometry")
    return K, D, np.linalg.inv(T)


class FisheyeStereoVO(StereoVO):
    """Reuse ORB/matching/triangulation with proper equidistant rectification."""
    def __init__(self, left, right, T_w_b):
        K0, D0, T0 = left
        K1, D1, T1 = right
        T = np.linalg.inv(T1)@T0
        self.size = (512, 512)
        R0, R1, P0, P1, _ = cv2.fisheye.stereoRectify(
            K0, D0, K1, D1, self.size, T[:3,:3].copy(), T[:3,3].copy(),
            flags=cv2.CALIB_ZERO_DISPARITY, newImageSize=self.size, balance=0., fov_scale=1.)
        if (not np.isfinite(P0).all() or not np.isfinite(P1).all()
                or not np.allclose(P0[:,3], 0) or P1[0,3] >= 0
                or abs(P1[1,3]) > 1e-7):
            raise ValueError("Expected horizontal positive-disparity rectification")
        self.maps = [cv2.fisheye.initUndistortRectifyMap(K, D, R, P, self.size, cv2.CV_32FC1)
                     for K,D,R,P in ((K0,D0,R0,P0),(K1,D1,R1,P1))]
        self.P1, self.P2 = P0, P1
        self.K = P0[:,:3].copy()
        self.T_b_rect = T0.copy()
        self.T_b_rect[:3,:3] = T0[:3,:3]@R0.T
        self.T_w_rect = T_w_b@self.T_b_rect
        self.orb = cv2.ORB_create(nfeatures=1200)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.anchor = None
        self.last_stereo_observations = None
        self.frame_diagnostics = {}


def gray8(image):
    if image is None or image.shape != (512, 512) or image.dtype != np.uint16:
        raise ValueError("Expected original 512x512 16-bit monochrome image")
    # Fixed linear conversion; no per-frame enhancement or target fitting.
    return (image >> 8).astype(np.uint8)


def mocap(root):
    path = root/"mocap0/data.csv"
    with path.open() as f:
        header = next(csv.reader(f))
    if len(header) != 8 or not header[0].lstrip().startswith("#"):
        raise ValueError("Unexpected MoCap header")
    order = []
    for field in header[4:]:
        match = re.search(r"q(?:[a-z_]*_)?([wxyz])(?:\s|\[|$)", field.strip().lower())
        if not match:
            raise ValueError(f"Unrecognized quaternion field: {field}")
        order.append(match.group(1))
    if sorted(order) != list("wxyz"):
        raise ValueError("Invalid quaternion field order")
    t, rows = read_stream(root, "mocap0", 8)
    raw = np.array([r[1:] for r in rows], float)
    q = raw[:,[3+order.index(k) for k in "wxyz"]]
    if np.any(np.linalg.norm(q, axis=1) < .5):
        raise ValueError("Invalid MoCap quaternion")
    # Only initialization uses velocity; positions/orientation are reference labels.
    v = np.gradient(raw[:,:3], (t-t[0])*1e-9, axis=0)
    return t, np.column_stack([raw[:,:3], q, v])


def replay(root, camera_file, imu_file, output):
    lt, lr = read_stream(root,"cam0",2)
    rt, rr = read_stream(root,"cam1",2)
    it, ir = read_stream(root,"imu0",7)
    gt, gd = mocap(root)
    imu = np.array([r[1:] for r in ir], float)
    names = [{int(t): r[1] for t, r in zip(ts, rs)} for ts, rs in ((lt, lr), (rt, rr))]
    pairs = np.intersect1d(lt,rt)
    pairs = pairs[(pairs>=max(it[0],gt[0])) & (pairs<=min(it[-1],gt[-1]))][100:]
    if len(pairs)<30:
        raise ValueError("Insufficient synchronized data")
    t0 = int(pairs[0])
    initial = gt_at(t0,gt,gd)
    if initial is None:
        raise ValueError("Missing initial calibrated IMU reference")
    c = yaml_config(camera_file)
    left,right = camera(c["cam0"]),camera(c["cam1"])
    ic = yaml_config(imu_file)["imu0"]
    if not np.allclose(ic["T_i_b"],np.eye(4)):
        raise ValueError("IMU frame mismatch")
    noise = IMUNoise(gyro=float(ic["gyroscope_noise_density"]),
                     accel=float(ic["accelerometer_noise_density"]),
                     gyro_bias=float(ic["gyroscope_random_walk"]),
                     accel_bias=float(ic["accelerometer_random_walk"]))
    T = np.eye(4)
    T[:3,:3] = rotation_matrix(normalize_quaternion(initial[3:7]))
    T[:3,3] = initial[:3]
    engines = {}
    for method in ("pixel_fixed","pixel_adaptive"):
        state = VIOState(p_wb=initial[:3].copy(),q_wb=initial[3:7].copy(),v_wb=initial[7:10].copy())
        engines[method] = StructurelessInertial(FisheyeStereoVO(left,right,T),
            ErrorStateEKF(state,noise=noise),adaptive=method=="pixel_adaptive")
    i = int(np.searchsorted(it,t0,side="right"))-1
    if i<0:
        raise ValueError("Missing initial IMU measurement")
    for e in engines.values():
        e.push_imu(t0,imu[i,3:6],imu[i,:3])
    i+=1
    rows = {m:[] for m in engines}
    cv2.setNumThreads(1)
    for t in pairs:
        t = int(t)
        while i<len(it) and it[i]<=t:
            for e in engines.values():
                e.push_imu(int(it[i]),imu[i,3:6],imu[i,:3])
            i+=1
        images = []
        for sensor, lookup in zip(("cam0","cam1"), names):
            name = lookup[t]
            if Path(name).name != name:
                raise ValueError("Unsafe image filename")
            images.append(gray8(cv2.imread(str(root/sensor/"data"/name),cv2.IMREAD_UNCHANGED)))
        truth = gt_at(t,gt,gd)
        for method,e in engines.items():
            cv2.setRNGSeed(7)
            updated = e.push_stereo(t,*images)
            state = e.ekf.state
            row = {"timestamp_ns":t,"time_s":(t-t0)*1e-9,"updated":updated,
                   "quality":e.quality,"nis_per_dof":e.nis/e.nis_dof if e.nis_dof and e.nis is not None else None,
                   "pixel_features":e.features,"risk":e.risk()}
            for j,axis in enumerate("xyz"):
                row["est_"+axis]=float(state.p_wb[j])
                row["gt_"+axis]=None if truth is None else float(truth[j])
            row["position_nees_3d"]=None if truth is None else nees(state.p_wb-truth[:3],state.position_covariance)
            rows[method].append(row)
    report = {}
    for method, records in rows.items():
        valid = [r for r in records if r["gt_x"] is not None]
        if len(valid)<30 or not engines[method].visual_updates:
            raise ValueError(f"Insufficient reference or updates: {method}")
        with (output/f"{method}.csv").open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=list(records[0]))
            writer.writeheader()
            writer.writerows(records)
        err=np.array([[r["est_"+a]-r["gt_"+a] for a in "xyz"] for r in valid])
        report[method]={"camera_pairs":len(records),"reference_pairs":len(valid),
                        "visual_updates":engines[method].visual_updates,
                        "ate_rmse_m_unaligned":float(np.sqrt(np.mean(np.sum(err**2,axis=1))))}
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--room",choices=ROOMS,required=True)
    p.add_argument("--archive",type=Path,required=True)
    p.add_argument("--extract",type=Path,required=True)
    p.add_argument("--camera-config",type=Path,required=True)
    p.add_argument("--imu-config",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    acquisition={"room":a.room,"source":BASE_URL+f"dataset-{a.room}_512_16.tar",
                 "archive_sha256":sha256(a.archive),"calibration_revision":CAL_SHA,
                 "camera_sha256":sha256(a.camera_config),"imu_sha256":sha256(a.imu_config),
                 "license":"CC BY 4.0, Schubert et al., IROS 2018"}
    (a.output/"acquisition.json").write_text(json.dumps(acquisition,indent=2)+"\n")
    root=extract(a.archive,a.extract)
    report=replay(root,a.camera_config,a.imu_config,a.output)
    manifest={"evidence":"real_tum_vi_room_stereo_imu_development_replay",
              "revision":subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
              "room":a.room,"skip_pairs":100,"initialization":"MoCap IMU pose and local finite-difference velocity; zero biases",
              "rectification":"OpenCV fisheye, balance=0; fixed uint16 high-byte intensity",
              "metrics":report,"acquisition":acquisition}
    (a.output/"manifest.json").write_text(json.dumps(manifest,indent=2,allow_nan=False)+"\n")
    print(json.dumps(manifest,indent=2,allow_nan=False),flush=True)


if __name__=="__main__":
    main()
