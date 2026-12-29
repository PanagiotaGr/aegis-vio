"""Capture the actual Gazebo and RViz desktops during a real NavigateToPose trial."""
import argparse
import hashlib
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[1]


def stop(proc):
    if proc is None or proc.poll() is not None:
        return
    for sig, grace in ((signal.SIGTERM, 15), (signal.SIGKILL, 3)):
        try:
            os.killpg(proc.pid, sig)
            proc.wait(timeout=grace)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def window(fragment, rect, child):
    deadline = time.monotonic()+45
    while time.monotonic() < deadline:
        if child.poll() is not None:
            raise RuntimeError("Navigation launch exited before desktop was ready")
        for line in subprocess.check_output(["wmctrl", "-l"], text=True).splitlines():
            if fragment.lower() in line.lower():
                wid = line.split()[0]
                subprocess.run(["wmctrl", "-ir", wid, "-b",
                                "remove,maximized_vert,maximized_horz"], check=True)
                subprocess.run(["wmctrl", "-ir", wid, "-e",
                                "0,"+",".join(map(str, rect))], check=True)
                return
        time.sleep(.25)
    raise RuntimeError("Missing real window: "+fragment)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--amcl", choices=("true", "false"), default="true")
    args = parser.parse_args()
    output = ROOT/"results/nav2"
    output.mkdir(parents=True, exist_ok=True)
    ready = output/"desktop.ready"
    ready.unlink(missing_ok=True)
    log = (output/"desktop_run.log").open("w")
    env = dict(os.environ, AEGIS_DESKTOP_READY=str(ready))
    child = subprocess.Popen(["bash", "scripts/run_nav2_pilot.sh", "false", args.amcl, "true"],
                             cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
    recorder = None
    status = 1
    try:
        window("Gazebo", (0, 0, 950, 1020), child)
        window("rviz", (955, 0, 950, 1020), child)
        time.sleep(2)
        (output/"nav2_windows.txt").write_text(subprocess.check_output(
            ["wmctrl", "-lG"], text=True))
        recorder = subprocess.Popen(
            ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "x11grab",
             "-framerate", "12", "-video_size", "1920x1080",
             "-i", os.environ["DISPLAY"]+"+0,0", "-an", "-c:v", "libx264",
             "-threads", "2", "-preset", "ultrafast", "-crf", "23",
             "-pix_fmt", "yuv420p", "-movflags", "+faststart",
             str(output/"nav2_desktop.mp4")],
            stdin=subprocess.PIPE, start_new_session=True)
        time.sleep(1)
        if recorder.poll() is not None:
            raise RuntimeError("FFmpeg desktop capture failed to start")
        ready.touch()
        status = child.wait(timeout=370)
    finally:
        if recorder is not None and recorder.poll() is None:
            try:
                recorder.communicate(input=b"q\n", timeout=20)
            except subprocess.TimeoutExpired:
                stop(recorder)
        stop(child)
        log.close()
        ready.unlink(missing_ok=True)
    if status or recorder is None or recorder.returncode:
        raise RuntimeError("Navigation or desktop capture did not pass; artifact is diagnostic only")
    report = json.loads((output/"report.json").read_text())
    if not report.get("passed") or report.get("navigation_action") != "NavigateToPose":
        raise RuntimeError("No verified full navigation action")
    movie = output/"nav2_desktop.mp4"
    cap = cv2.VideoCapture(str(movie))
    count, fps = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS)
    cap.set(cv2.CAP_PROP_POS_FRAMES, count//2)
    ok, frame = cap.read()
    cap.release()
    if not ok or count < 60 or fps <= 0 or frame.std() < 8:
        raise RuntimeError("Desktop recording missing or blank")
    if not cv2.imwrite(str(output/"nav2_desktop_poster.png"), frame):
        raise RuntimeError("Cannot write poster")
    subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(movie),
                    "-vf", ("fps=4,scale=1100:-1:flags=lanczos,split[a][b];"
                            "[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer"),
                    "-loop", "0", str(output/"nav2_desktop.gif")], check=True, timeout=120)
    report["desktop"] = {"capture": "actual X11 Gazebo Sim and RViz windows",
                         "frames": count, "fps": fps, "duration_s": count/fps,
                         "source_revision": subprocess.check_output(
                             ["git", "-c", f"safe.directory={ROOT}", "rev-parse", "HEAD"],
                             cwd=ROOT, text=True).strip(),
                         "sha256": {name: hashlib.sha256((output/name).read_bytes()).hexdigest()
                                    for name in ("nav2_desktop.mp4", "nav2_desktop.gif",
                                                 "nav2_desktop_poster.png", "nav2_windows.txt")}}
    (output/"desktop_report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report, indent=2), flush=True)


if __name__ == "__main__":
    main()
