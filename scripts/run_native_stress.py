"""Run native Gazebo/ROS2 stress trials with captured sensor data."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.native_stress_world import SCENARIOS, build_world
from scripts.supervise_gazebo import run


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scenario", required=True, choices=SCENARIOS)
    p.add_argument("--backend", choices=("chained","structureless","ground"), default="structureless")
    p.add_argument("--output", required=True, type=Path)
    a = p.parse_args()
    output = a.output.resolve()
    output.mkdir(parents=True,exist_ok=False)
    world = output/"world.sdf"
    params = build_world(ROOT/"ros2_ws/src/aegis_vio_ros/worlds/aegis_lab.sdf",world,a.scenario)
    params["world_sha256"] = hashlib.sha256(world.read_bytes()).hexdigest()
    params["revision"] = subprocess.check_output(["git","-c",f"safe.directory={ROOT}","rev-parse","HEAD"],cwd=ROOT,text=True).strip()
    params["backend"] = a.backend
    params["evidence"] = "native_gazebo_ros2_sensor_stress"
    (output/"scenario.json").write_text(json.dumps(params,indent=2)+"\n")
    raise SystemExit(run(output,a.backend,stress=params,world=world))


if __name__ == "__main__":
    main()
