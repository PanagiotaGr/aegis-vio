"""Publish verified actual Gazebo desktop capture to README."""
import hashlib
import json
import shutil
import subprocess
from pathlib import Path
import argparse

NAMES = ("gazebo_gui.mp4", "gazebo_gui.gif", "gazebo_gui_poster.png", "gui_windows.txt")
START, END = "<!-- GUI_DEMO_START -->", "<!-- GUI_DEMO_END -->"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", type=Path, required=True)
    args = p.parse_args()
    root = Path(__file__).resolve().parents[1]
    src = args.source
    r = json.loads((src/"report.json").read_text())
    head = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=root, text=True).strip()
    if not (r.get("passed") is True and r.get("source_revision") == head
            and r.get("desktop_frames", 0) >= 60
            and r.get("evidence") == "native_gazebo_gui_ros2_experiment"):
        raise ValueError("Not a verified actual GUI run")
    windows = (src/"gui_windows.txt").read_text()
    if "Gazebo" not in windows or "ROS 2 Jazzy" not in windows:
        raise ValueError("Both real desktop windows must be present")
    for name in NAMES:
        if hashlib.sha256((src/name).read_bytes()).hexdigest() != r["desktop_media_sha256"][name]:
            raise ValueError("Hash mismatch: "+name)
    dest = root/"assets/readme"
    for name in NAMES:
        shutil.copyfile(src/name, dest/name)
    shutil.copyfile(src/"report.json", dest/"gazebo_gui_report.json")
    readme = root/"README.md"
    content = readme.read_text()
    if content.count(START) != 1 or content.count(END) != 1:
        raise ValueError("GUI section markers missing")
    block = """
<p align="center">
  <a href="assets/readme/gazebo_gui.mp4"><img src="assets/readme/gazebo_gui.gif" alt="Actual Gazebo Sim GUI and live ROS 2 terminal" width="100%" /></a>
</p>

**[Watch the full Gazebo desktop recording (1600 × 900)](assets/readme/gazebo_gui.mp4)** ·
[Run report](assets/readme/gazebo_gui_report.json) ·
[X11 window inventory](assets/readme/gui_windows.txt).

Actual screen capture of Gazebo Sim and ROS 2 Jazzy CLI, using a virtual X11
display in CI. The robot is driven by the live estimator-health command guard.
This is not a successful Nav2 goal-navigation demonstration.
"""
    left, rest = content.split(START, 1)
    _, right = rest.split(END, 1)
    readme.write_text(left+START+"\n"+block.strip()+"\n"+END+right)


if __name__ == "__main__":
    main()
