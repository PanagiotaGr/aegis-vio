"""Fetch selected real EuRoC ASL sequences from the pinned Vicon Room 1 mirror."""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import stat
import time
import zipfile
from pathlib import Path

from remotezip import RemoteZip

URL = ("https://huggingface.co/datasets/GlowBond/EuRoC_MAV_Dataset/resolve/"
       "29d08aeb1c8d9dc5c30497cc538d9cc61f872bb7/vicon_room1.zip")
SEQUENCES = ("V1_01_easy", "V1_02_medium", "V1_03_difficult")
EXPECTED = {"V1_02_medium": "0cf5d44baf7aac5d6d705dfb6c5abdd097139bc95aa252dc0c00c66d479ebfc2"}


def fetch(sequence, root):
    root.mkdir(parents=True, exist_ok=True)
    member = f"vicon_room1/{sequence}/{sequence}.zip"
    archive = root / f"{sequence}.zip"
    temp = archive.with_suffix(".part")
    if not archive.exists():
        try:
            for attempt in range(3):
                try:
                    with RemoteZip(URL, timeout=120) as outer:
                        candidates = [name for name in outer.namelist()
                                      if name.rsplit("/", 1)[-1] == f"{sequence}.zip"]
                        print(f"{sequence}: nested archive candidates: {candidates}", flush=True)
                        if member not in candidates:
                            if len(candidates) != 1:
                                raise ValueError(f"Cannot uniquely locate ASL archive: {sequence}")
                            member = candidates[0]
                        with outer.open(member) as source, temp.open("wb") as target:
                            shutil.copyfileobj(source, target, 8 * 1024 * 1024)
                    temp.replace(archive)
                    break
                except (OSError, zipfile.BadZipFile, ValueError, KeyError) as exc:
                    print(f"{sequence} attempt {attempt+1}/3 failed: {exc!r}", flush=True)
                    temp.unlink(missing_ok=True)
                    if attempt == 2:
                        raise
                    time.sleep(2**attempt)
        finally:
            temp.unlink(missing_ok=True)
    h = hashlib.sha256()
    with archive.open("rb") as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b""):
            h.update(chunk)
    digest = h.hexdigest()
    expected = EXPECTED.get(sequence)
    if expected is not None and digest != expected:
        raise ValueError(f"{sequence}: checksum mismatch")
    target = root / sequence
    target.mkdir(exist_ok=True)
    with zipfile.ZipFile(archive) as z:
        for info in z.infolist():
            if (not (target / info.filename).resolve().is_relative_to(target.resolve())
                    or stat.S_ISLNK(info.external_attr >> 16)):
                raise ValueError("Unsafe ZIP member")
        # ZipFile extraction verifies member CRCs.
        z.extractall(target)
    if not (target / "mav0/cam0/data.csv").is_file():
        raise ValueError("Expected EuRoC ASL sequence layout")
    result = {"sequence": sequence, "mirror": URL, "member": member,
              "archive_sha256": digest, "independent_expected_sha256": expected,
              "integrity": "expected_sha256_and_zip_crc" if expected else "observed_sha256_and_zip_crc"}
    print(json.dumps(result), flush=True)
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sequence", required=True, choices=SEQUENCES)
    p.add_argument("--root", type=Path, default=Path("datasets/euroc"))
    p.add_argument("--manifest", type=Path, required=True)
    args = p.parse_args()
    result = fetch(args.sequence, args.root)
    args.manifest.parent.mkdir(parents=True, exist_ok=True)
    args.manifest.write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    main()
