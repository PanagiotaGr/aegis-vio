"""Bound native ROS/Gazebo experiment processes and verify finalized recording."""
from __future__ import annotations

import argparse
import os
import signal
import subprocess
import time
from pathlib import Path

MAGIC = b"\x89MCAP0\r\n"
TOPICS = [
    "/clock", "/camera/left/image_raw", "/camera/right/image_raw", "/imu/data",
    "/aegis/odom", "/aegis/risk", "/aegis/visual_updates", "/aegis/visual_dropout",
    "/aegis/requested_cmd_vel", "/cmd_vel", "/ground_truth/odom", "/wheel/odom",
]


def stop(process, grace=15.):
    """Stop the complete isolated process group; bound every wait."""
    if process is None:
        return
    for sig, timeout in ((signal.SIGINT, grace), (signal.SIGTERM, 3.),
                         (signal.SIGKILL, 3.)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        # The leader may have exited before children. Check the group too.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break
    process.wait(timeout=3.)


def finalized_bag(path):
    if not (path / "metadata.yaml").is_file():
        return False
    recordings = list(path.glob("*.mcap"))
    if not recordings:
        return False
    for record in recordings:
        with record.open("rb") as f:
            if f.read(8) != MAGIC or record.stat().st_size < 16:
                return False
            f.seek(-8, os.SEEK_END)
            if f.read(8) != MAGIC:
                return False
    return True


def bag_size(path):
    return sum(p.stat().st_size for p in path.glob("*.mcap") if p.is_file())


def run(output, backend, deadline_s=210., max_bytes=512*1024**2, stress=None, world=None):
    output.mkdir(parents=True, exist_ok=True)
    (output / "report.json").unlink(missing_ok=True)
    bag = output / f"bag_{int(time.time())}_{os.getpid()}"
    procs = []
    error = None
    status = 1

    def start(args, log=None):
        p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log,
                             stderr=subprocess.STDOUT if log else None,
                             start_new_session=True)
        procs.append(p)
        return p

    with (output / "bag.log").open("w") as bag_log, (output / "launch.log").open("w") as launch_log:
        try:
            topics = TOPICS + (["/aegis/stress/left/image", "/aegis/stress/right/image"] if stress and stress["blur_pixels"] else [])
            recorder = start(["ros2", "bag", "record", "--storage", "mcap",
                              "-o", str(bag), "--topics", *topics], bag_log)
            launch_args = ["ros2", "launch", "aegis_vio_ros", "gazebo.launch.py", f"backend:={backend}"]
            if stress is not None:
                launch_args += [f"world:={world}", f"dropout:={str(stress['dropout']).lower()}", f"blur_pixels:={stress['blur_pixels']}"]
            simulator = start(launch_args, launch_log)
            pilot_args = ["ros2", "run", "aegis_vio_ros", "smoke"] if stress is None else ["python3", str(Path(__file__).with_name("record_native_stress.py"))]
            smoke = start(pilot_args + ["--output", str(output), "--backend", backend, "--ros-args", "-p", "use_sim_time:=true"])
            deadline = time.monotonic()+deadline_s
            while smoke.poll() is None:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Gazebo smoke wall-time budget exceeded")
                if bag_size(bag) > max_bytes:
                    raise RuntimeError("MCAP recording size budget exceeded")
                if recorder.poll() is not None or simulator.poll() is not None:
                    raise RuntimeError("Recorder or simulator exited before smoke completion")
                time.sleep(.25)
            status = smoke.returncode
        except Exception as exc:  # noqa: BLE001 - report and clean up any process failure
            error = repr(exc)
            status = 1
        finally:
            # Stop smoke, then recorder while its publishers still exist, then simulator.
            for process in reversed(procs[2:]):
                try:
                    stop(process)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    print(f"Smoke cleanup failed: {exc}", flush=True)
                    status = 1
            for process in procs[:2]:
                try:
                    stop(process)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    print(f"Process cleanup failed: {exc}", flush=True)
                    status = 1
    print(f"MCAP path: {bag}; bytes: {bag_size(bag)}", flush=True)
    if error:
        print(error, flush=True)
    if not finalized_bag(bag) or bag_size(bag) > max_bytes:
        print("Missing, incomplete, or oversized MCAP recording", flush=True)
        status = 1
    else:
        try:
            subprocess.run(["ros2", "bag", "info", str(bag)], check=True, timeout=15)
        except (subprocess.SubprocessError, OSError) as exc:
            print(f"Bag info failed: {exc}", flush=True)
            status = 1
    for name in ("launch.log", "bag.log"):
        print(f"=== {name} tail ===", flush=True)
        print("\n".join((output/name).read_text(errors="replace").splitlines()[-120:]), flush=True)
    return status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--backend", choices=("chained", "structureless", "ground"),
                        default="chained")
    args = parser.parse_args()
    # Bash asynchronous jobs can inherit ignored SIGINT; launch subprocesses
    # directly from this foreground Python supervisor instead.
    def terminate(_signal, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    raise SystemExit(run(args.output, args.backend))


if __name__ == "__main__":
    main()
