"""Acquire a bounded prefix of official KITTI raw archives; no simulated fallback."""
import hashlib
import json
from pathlib import Path

from remotezip import RemoteZip

BASE = "https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data"
DATE = "2011_09_26"
DRIVES = ("0005", "0014", "0052")
SENSORS = {"image_00": ".png", "image_01": ".png",
           "velodyne_points": ".bin", "oxts": ".txt"}


def acquire(drive, root, frames=60, *, allowed_drives=DRIVES):
    if drive not in allowed_drives or not (len(drive) == 4 and drive.isdecimal()) or frames < 2:
        raise ValueError("invalid drive or frame count")
    stem = f"{DATE}_drive_{drive}"
    directory = f"{DATE}/{stem}_sync"
    url = f"{BASE}/{stem}/{stem}_sync.zip"
    calib_url = f"{BASE}/{DATE}_calib.zip"
    hashes = {}

    def copy(archive, member, payload=None):
        data = archive.read(member) if payload is None else payload
        path = root / member
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
        hashes[member] = hashlib.sha256(data).hexdigest()

    with RemoteZip(calib_url, timeout=120) as archive:
        for name in ("calib_cam_to_cam.txt", "calib_velo_to_cam.txt", "calib_imu_to_velo.txt"):
            copy(archive, f"{DATE}/{name}")
    with RemoteZip(url, timeout=120) as archive:
        names = set(archive.namelist())
        for sensor, extension in SENSORS.items():
            stamp_member = f"{directory}/{sensor}/timestamps.txt"
            raw_stamps = archive.read(stamp_member)
            hashes[stamp_member + ":source"] = hashlib.sha256(raw_stamps).hexdigest()
            stamps = raw_stamps.splitlines(keepends=True)
            if len(stamps) < frames:
                raise ValueError(f"{drive}: fewer than {frames} timestamped frames")
            copy(archive, stamp_member, b"".join(stamps[:frames]))
            for i in range(frames):
                member = f"{directory}/{sensor}/data/{i:010d}{extension}"
                if member not in names:
                    raise ValueError(f"Missing official archive member: {member}")
                copy(archive, member)
    return {"dataset": "KITTI raw synchronized rectified", "drive": stem,
            "archive_url": url, "calibration_url": calib_url, "frames": frames,
            "member_sha256": hashes, "license": "CC BY-NC-SA 3.0",
            "source": "https://www.cvlibs.net/datasets/kitti/raw_data.php"}
