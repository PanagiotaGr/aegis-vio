"""Download the pinned third-party EuRoC V1_02 ASL archive for research.

Only the required nested archive is fetched via HTTP byte ranges. If the
server does not support ranges, fail rather than download the 5.7 GB collection.
Raw images are not published or committed.
"""
import argparse
import hashlib
import shutil
import zipfile
from pathlib import Path

from remotezip import RemoteZip

URL = ("https://huggingface.co/datasets/GlowBond/EuRoC_MAV_Dataset/resolve/"
       "29d08aeb1c8d9dc5c30497cc538d9cc61f872bb7/vicon_room1.zip")
MEMBER = "vicon_room1/V1_02_medium/V1_02_medium.zip"
SHA256 = "0cf5d44baf7aac5d6d705dfb6c5abdd097139bc95aa252dc0c00c66d479ebfc2"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("datasets/euroc"))
    args = parser.parse_args()
    args.root.mkdir(parents=True, exist_ok=True)
    archive = args.root / "V1_02_medium.zip"
    if not archive.is_file():
        temp = archive.with_suffix(".part")
        try:
            with (RemoteZip(URL, timeout=120) as outer,
                  outer.open(MEMBER) as source,
                  temp.open("wb") as target):
                shutil.copyfileobj(source, target, 8 * 1024 * 1024)
            temp.replace(archive)
        finally:
            temp.unlink(missing_ok=True)
    h = hashlib.sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(chunk)
    digest = h.hexdigest()
    if digest != SHA256:
        raise ValueError(f"Archive checksum mismatch: {digest}")
    target = args.root / "V1_02_medium"
    target.mkdir(exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        for member in z.infolist():
            if not (target / member.filename).resolve().is_relative_to(target.resolve()):
                raise ValueError("Invalid archive path")
        z.extractall(target)
    if not (target / "mav0/cam0/data.csv").is_file():
        raise ValueError("Expected EuRoC ASL directory layout")
    print(f"Verified mirror checksum {digest}; extracted {target}")


if __name__ == "__main__":
    main()
