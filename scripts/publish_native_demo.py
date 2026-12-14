"""Publish only the media of a successful new native Gazebo experiment."""
import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

MEDIA = ("native_gazebo_demo.mp4", "native_gazebo_demo.gif", "native_gazebo_poster.png")
START = "<!-- NATIVE_DEMO_START -->"
END = "<!-- NATIVE_DEMO_END -->"


def publish(root, source):
    report_path = source/"report.json"
    report = json.loads(report_path.read_text())
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
    if (report.get("evidence") != "new_native_gazebo_observer_camera_experiment"
            or report.get("passed") is not True or report.get("source_revision") != head):
        raise ValueError("Refuse to publish non-passing or mismatched run")
    for name in MEDIA:
        if hashlib.sha256((source/name).read_bytes()).hexdigest() != report["media_sha256"][name]:
            raise ValueError(f"Media hash mismatch: {name}")
    readme = root/"README.md"
    text = readme.read_text()
    if text.count(START) != 1 or text.count(END) != 1:
        raise ValueError("README publication markers missing or duplicated")
    dest = root/"assets/readme"
    dest.mkdir(parents=True, exist_ok=True)
    for name in MEDIA:
        shutil.copyfile(source/name, dest/name)
    shutil.copyfile(report_path, dest/"native_gazebo_demo.json")
    block = """
<p align="center">
  <a href="assets/readme/native_gazebo_demo.mp4">
    <img src="assets/readme/native_gazebo_demo.gif" alt="Native Gazebo robot, onboard stereo cameras and live ROS 2 telemetry" width="100%" />
  </a>
</p>

**[Watch the full 720p MP4](assets/readme/native_gazebo_demo.mp4)** ·
[Verified run report](assets/readme/native_gazebo_demo.json).

Recorded from a new native Gazebo physics run. External and onboard camera images
are rendered by Gazebo; telemetry comes from ROS 2 messages. This is a
command-guard smoke experiment, not validated Nav2 navigation or physical robot safety.
"""
    left, remaining = text.split(START, 1)
    _, right = remaining.split(END, 1)
    readme.write_text(left+START+"\n"+block.strip()+"\n"+END+right)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", required=True, type=Path)
    p.add_argument("--root", type=Path, default=Path("."))
    args = p.parse_args()
    publish(args.root.resolve(), args.source.resolve())
