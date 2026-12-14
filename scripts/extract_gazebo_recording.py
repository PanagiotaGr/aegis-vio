"""Read the bounded, uncompressed MCAP prefix from the verified Gazebo artifact.

This is a narrow reader for the original ROS 2 recording, not a generic
MCAP/CDR implementation. It does not repair or validate the complete bag.
"""
import argparse
import hashlib
import io
import json
import struct
import zipfile
from pathlib import Path

import cv2
import numpy as np

EXPECTED = "b6bbfb380cac01d7dc109b84eecc4faf61a7166e608abca789aec54e2d02427d"
TOPICS = ("/imu/data", "/camera/left/image_raw", "/camera/right/image_raw",
          "/wheel/odom", "/ground_truth/odom")
END_NS = 13_000_000_000


def string(b, p):
    n = struct.unpack_from("<I", b, p)[0]
    return b[p+4:p+4+n].decode().rstrip("\0"), p+4+n


def records(f):
    while True:
        h = f.read(9)
        if len(h) != 9:
            return
        op, n = struct.unpack("<BQ", h)
        if n > 15_000_000:
            raise ValueError("Unexpected record size")
        b = f.read(n)
        if len(b) != n:
            return
        yield op, b


def header(data):
    if data[:2] != b"\x00\x01":
        raise ValueError("Expected little-endian ROS CDR")
    b = data[4:]
    sec, ns = struct.unpack_from("<iI", b, 0)
    _, p = string(b, 8)
    return b, sec*10**9+ns, p


def image(b, p):
    p = (p+3)&~3
    h, w = struct.unpack_from("<II", b, p)
    enc, p = string(b, p+8)
    p = (p+4)&~3
    step, n = struct.unpack_from("<II", b, p)
    p += 8
    if enc != "rgb8" or (w, h) != (320, 240) or n != h*step:
        raise ValueError("Unexpected image encoding or dimensions")
    a = np.frombuffer(b[p:p+n], np.uint8).reshape(h, step)[:, :w*3].reshape(h, w, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY)


def extract(archive, output):
    digest = hashlib.sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            digest.update(chunk)
    if digest.hexdigest() != EXPECTED:
        raise ValueError("Original artifact SHA256 mismatch")
    output.mkdir(parents=True, exist_ok=True)
    channels, images, imu, wheel, gt = {}, {}, {}, {}, {}
    with zipfile.ZipFile(archive) as z:
        names = [name for name in z.namelist() if name.endswith(".mcap")]
        if len(names) != 1:
            raise ValueError("Expected original single MCAP")
        with z.open(names[0]) as f:
            if f.read(8) != b"\x89MCAP0\r\n":
                raise ValueError("MCAP magic mismatch")
            for op, b in records(f):
                if f.tell() > 128*1024**2:
                    raise ValueError("Bounded prefix exceeded")
                if op != 6:
                    continue
                comp, p = string(b, 28)
                size = struct.unpack_from("<Q", b, p)[0]
                p += 8
                if comp:
                    raise ValueError("Expected uncompressed chunks")
                for o, v in records(io.BytesIO(b[p:p+size])):
                    if o == 4:
                        cid, _ = struct.unpack_from("<HH", v)
                        channels[cid] = string(v, 4)[0]
                    if o != 5:
                        continue
                    name = channels.get(struct.unpack_from("<H", v)[0], "")
                    if name not in TOPICS:
                        continue
                    bb, t, p = header(v[22:])
                    if t > END_NS:
                        continue
                    if name == "/imu/data":
                        p = (p+7)&~7
                        vals = np.array(struct.unpack_from("<37d", bb, p))
                        imu[t] = np.r_[vals[25:28], vals[13:16]]
                    elif "camera" in name:
                        side = "left" if "left" in name else "right"
                        images.setdefault(t, {})[side] = image(bb, p)
                    else:
                        _, p = string(bb, (p+3)&~3)
                        p = (p+7)&~7
                        values = struct.unpack_from("<7d", bb, p)
                        (wheel if name == "/wheel/odom" else gt)[t] = values
                if (imu and max(imu) >= END_NS-10_000_000 and images
                        and max(images) >= END_NS-100_000_000):
                    break
            prefix = f.tell()
    paired = sorted(t for t, x in images.items() if len(x) == 2)
    if (len(imu), len(paired), len(wheel), len(gt)) != (1301, 131, 650, 382):
        raise ValueError("Unexpected original prefix sample counts")
    for name, stream in (("imu", imu), ("wheel", wheel), ("gt", gt)):
        ts = sorted(stream)
        np.savez_compressed(output/(name+".npz"), t=np.array(ts, np.int64),
                            values=np.array([stream[t] for t in ts]))
    np.savez_compressed(output/"stereo.npz", t=np.array(paired, np.int64),
                        left=np.stack([images[t]["left"] for t in paired]),
                        right=np.stack([images[t]["right"] for t in paired]))
    manifest = {"source_run": 49256059295, "artifact": 16737847365,
                "archive_sha256": EXPECTED, "prefix_uncompressed_bytes": prefix,
                "imu": len(imu), "stereo_pairs": len(paired), "wheel": len(wheel),
                "ground_truth": len(gt), "end_ns": END_NS}
    (output/"extraction.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    extract(args.archive, args.output)
