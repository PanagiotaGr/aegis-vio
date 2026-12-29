"""Record a new native Gazebo physics experiment, with an external rendered camera.

No old recording, synthetic images, GT feedback, or generated trajectory is used.
The original estimator and command guard are run as ROS nodes.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import json
import os
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, Float64, UInt64

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "ros2_ws/src/aegis_vio_ros"
OBSERVER = "/demo/observer/image_raw"


def make_world(output):
    """Add an actual fixed Gazebo camera without altering the robot or its sensors."""
    source = ET.parse(PACKAGE / "worlds/aegis_lab.sdf")
    world = source.getroot().find("world")
    if world is None:
        raise ValueError("Missing simulator world")
    model = ET.SubElement(world, "model", {"name": "demo_observer"})
    ET.SubElement(model, "static").text = "true"
    # Camera points along local +X. Positive pitch looks downward.
    ET.SubElement(model, "pose").text = "-1.6 -3.3 2.4 0 0.416 0.817"
    link = ET.SubElement(model, "link", {"name": "observer_link"})
    sensor = ET.SubElement(link, "sensor", {"name": "observer_camera", "type": "camera"})
    ET.SubElement(sensor, "always_on").text = "true"
    ET.SubElement(sensor, "update_rate").text = "10"
    ET.SubElement(sensor, "topic").text = OBSERVER
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = "1.25"
    image = ET.SubElement(camera, "image")
    for key, value in (("width", "960"), ("height", "540"), ("format", "R8G8B8")):
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = ".1"
    ET.SubElement(clip, "far").text = "30"
    world_path = output / "native_demo.sdf"
    source.write(world_path, encoding="utf-8", xml_declaration=True)
    config = yaml.safe_load((PACKAGE / "config/bridge.yaml").read_text())
    config.append({"ros_topic_name": OBSERVER, "gz_topic_name": OBSERVER,
                   "ros_type_name": "sensor_msgs/msg/Image",
                   "gz_type_name": "gz.msgs.Image", "direction": "GZ_TO_ROS"})
    bridge_path = output / "bridge.yaml"
    bridge_path.write_text(yaml.safe_dump(config, sort_keys=False))
    return world_path, bridge_path


def stamp(msg):
    s = msg.header.stamp
    return s.sec * 10**9 + s.nanosec


class Capture(Node):
    def __init__(self):
        super().__init__("aegis_native_demo_capture",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.bridge = CvBridge()
        self.frames = {name: {} for name in ("observer", "left", "right")}
        self.streams = {name: [] for name in ("gt", "estimate", "risk", "command",
                                              "dropout", "updates")}
        self.imu = 0
        self.image_error = None
        self.request = self.create_publisher(Twist, "/aegis/requested_cmd_vel", 10)
        for key, topic in (("observer", OBSERVER), ("left", "/camera/left/image_raw"),
                           ("right", "/camera/right/image_raw")):
            self.create_subscription(Image, topic, lambda m, k=key: self.image(k, m),
                                     qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/ground_truth/odom",
                                 lambda m: self.pose("gt", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/aegis/odom",
                                 lambda m: self.pose("estimate", m), 10)
        self.create_subscription(Float64, "/aegis/risk",
                                 lambda m: self.scalar("risk", m.data), 10)
        self.create_subscription(Bool, "/aegis/visual_dropout",
                                 lambda m: self.scalar("dropout", int(m.data)), 10)
        self.create_subscription(UInt64, "/aegis/visual_updates",
                                 lambda m: self.scalar("updates", m.data), 10)
        self.create_subscription(Twist, "/cmd_vel", self.command, 10)

    def now(self):
        return self.get_clock().now().nanoseconds

    def image(self, key, msg):
        try:
            if len(self.frames[key]) >= 240:
                return
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            self.frames[key][stamp(msg)] = frame.copy()
        except Exception as exc:  # noqa: BLE001 - keep ROS callback alive and record conversion failure
            self.image_error = repr(exc)

    def on_imu(self, _msg):
        self.imu += 1

    def pose(self, key, msg):
        p = msg.pose.pose.position
        self.streams[key].append((stamp(msg), p.x, p.y, p.z))

    def scalar(self, key, value):
        self.streams[key].append((self.now(), value))

    def command(self, msg):
        self.streams["command"].append((self.now(), msg.linear.x, msg.angular.z))

    def drive(self, enable):
        msg = Twist()
        if enable:
            msg.linear.x, msg.angular.z = .18, .03
        self.request.publish(msg)


def stop_group(proc):
    if proc is None:
        return
    for sig, grace in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=grace)
        except subprocess.TimeoutExpired:
            continue
        try:
            os.killpg(proc.pid, 0)
        except ProcessLookupError:
            break
    proc.wait(timeout=3)


def last(rows, t, max_age=None):
    """Most recent observed sample at or before t; never interpolate a future sample."""
    i = bisect.bisect_right([row[0] for row in rows], t) - 1
    if i < 0 or (max_age is not None and t - rows[i][0] > max_age):
        return None
    return rows[i]


def verify(node, duration_complete):
    streams = {key: sorted(rows) for key, rows in node.streams.items()}
    moving = False
    halted = False
    for t, v, w in streams["command"]:
        moving |= abs(v) > 1e-4
        d, r = last(streams["dropout"], t, 300_000_000), last(streams["risk"], t, 300_000_000)
        if moving and d and d[1] and r and r[1] >= .75 and abs(v) < 1e-4 and abs(w) < 1e-4:
            halted = True
    gt = streams["gt"]
    displacement = float(np.linalg.norm(np.array(gt[-1][1:]) - gt[0][1:])) if gt else 0.
    paired = sorted(set(node.frames["left"]) & set(node.frames["right"]))
    updates = max((x[1] for x in streams["updates"]), default=0)
    counts = {key: len(frames) for key, frames in node.frames.items()}
    ok = (duration_complete and min(counts.values()) >= 30 and len(paired) >= 20
          and node.imu >= 100 and updates > 0 and len(gt) >= 30
          and len(streams["estimate"]) >= 30 and moving and halted and displacement > .01
          and node.image_error is None)
    return streams, {"duration_complete": bool(duration_complete), "camera_frames": counts,
                     "exact_stereo_pairs": len(paired), "imu_messages": node.imu,
                     "visual_updates": int(updates), "gt_samples": len(gt),
                     "estimate_samples": len(streams["estimate"]),
                     "gt_displacement_m": displacement, "moving_command_seen": bool(moving),
                     "zero_command_during_dropout": bool(halted),
                     "image_error": node.image_error, "passed": bool(ok)}


def label(canvas, value, xy, scale=.54, color=(218, 230, 242), weight=1):
    cv2.putText(canvas, str(value), xy, cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                weight, cv2.LINE_AA)


def image_at(canvas, frame_rows, t, rect):
    x, y, w, h = rect
    row = last(frame_rows, t, 350_000_000)
    if row is None:
        label(canvas, "No recent camera frame", (x+12, y+28), .48)
    else:
        canvas[y:y+h, x:x+w] = cv2.resize(row[1], (w, h), interpolation=cv2.INTER_AREA)


def frame_at(frames, streams, t, origin):
    canvas = np.full((720, 1280, 3), (25, 20, 13), np.uint8)
    label(canvas, "AEGIS-VIO  /  NATIVE ROS 2 + GAZEBO", (20, 32), .84, (240, 244, 250), 2)
    label(canvas, "Jazzy + Harmonic | actual rendered cameras | recorded simulator time",
          (22, 54), .53, (170, 186, 204))
    label(canvas, "EXTERNAL GAZEBO CAMERA", (20, 80), .54, (105, 217, 240), 1)
    label(canvas, "ONBOARD LEFT", (904, 80), .54, (105, 217, 240))
    image_at(canvas, frames["observer"], t, (20, 90, 864, 486))
    image_at(canvas, frames["left"], t, (904, 90, 352, 264))
    label(canvas, "ONBOARD RIGHT", (904, 379), .54, (105, 217, 240))
    image_at(canvas, frames["right"], t, (904, 388, 352, 264))
    r, v, d, gt, est = (last(streams[k], t, 350_000_000)
                        for k in ("risk", "command", "dropout", "gt", "estimate"))
    risk = "n/a" if r is None else f"{r[1]:.3f}"
    cmd = "n/a" if v is None else f"{v[1]:+.3f} m/s"
    mode = "DROPOUT ACTIVE" if d and d[1] else "CAMERA PROCESSING ENABLED" if d else "STATUS UNKNOWN"
    color = (85, 145, 255) if d and d[1] else (135, 223, 152)
    label(canvas, f"t = {(t-origin)/1e9:05.2f} s   |   Risk: {risk}   |   cmd_vel: {cmd}",
          (20, 610), .7, (235, 239, 248), 2)
    label(canvas, mode, (20, 640), .66, color, 2)
    if gt is not None and est is not None:
        label(canvas, f"GT XY: ({gt[1]:+.2f}, {gt[2]:+.2f}) m  |  VIO XY: ({est[1]:+.2f}, {est[2]:+.2f}) m",
              (20, 669), .56, (184, 197, 216))
    label(canvas, "Research prototype - zero command is not certified collision avoidance",
          (20, 704), .48, (153, 170, 192))
    return canvas


def render(output, node, streams):
    # Frame lookup lists contain unique timestamps. bisect uses just the timestamps
    # to avoid comparing numpy arrays when a timestamp equals the query.
    frames = {k: sorted(v.items()) for k, v in node.frames.items()}
    obs = frames["observer"]
    if len(obs) < 30:
        raise ValueError("Insufficient external camera observations")
    origin, end = obs[0][0], obs[-1][0]
    if end-origin < 10_000_000_000:
        raise ValueError("External camera recording is too short")
    if max(b[0]-a[0] for a, b in zip(obs, obs[1:])) > 400_000_000:
        raise ValueError("External camera contains a gap over 0.4 seconds")
    movie = output / "native_gazebo_demo.mp4"
    proc = subprocess.Popen(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo",
         "-pix_fmt", "bgr24", "-s", "1280x720", "-r", "10", "-i", "-", "-an",
         "-c:v", "libx264", "-preset", "fast", "-crf", "20", "-pix_fmt", "yuv420p",
         "-movflags", "+faststart", str(movie)], stdin=subprocess.PIPE)
    count = 0
    try:
        for t in range(origin, end+1, 100_000_000):
            frame = frame_at(frames, streams, t, origin)
            if count == 35 and not cv2.imwrite(str(output/"native_gazebo_poster.png"), frame):
                raise RuntimeError("Could not write video poster")
            proc.stdin.write(frame.tobytes())
            count += 1
        proc.stdin.close()
        if proc.wait(timeout=45):
            raise RuntimeError("FFmpeg video encoding failed")
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=5)
    gif = output / "native_gazebo_demo.gif"
    subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-i", str(movie),
                      "-vf", ("fps=5,scale=800:-1:flags=lanczos,split[a][b];"
                              "[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer"),
                    "-loop", "0", str(gif)], check=True, timeout=90)
    for path in (movie, gif, output/"native_gazebo_poster.png"):
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError("Missing rendered media")
    return {"video_frames": count, "fps": 10, "video_duration_s": count/10,
            "media_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                             for p in (movie, gif, output/"native_gazebo_poster.png")}}


def configure_gui(path):
    tree = ET.parse(path)
    world = tree.getroot().find("world")
    gui = ET.SubElement(world, "gui", {"fullscreen": "0"})
    scene = ET.SubElement(gui, "plugin", {"filename": "MinimalScene", "name": "3D View"})
    cfg = ET.SubElement(scene, "gz-gui")
    ET.SubElement(cfg, "property", {"type": "bool", "key": "showTitleBar"}).text = "false"
    ET.SubElement(cfg, "property", {"type": "string", "key": "state"}).text = "docked"
    for tag, value in (("engine", "ogre2"), ("scene", "scene"),
                       ("ambient_light", "0.8 0.8 0.8"),
                       ("background_color", "0.65 0.7 0.8"),
                       ("camera_pose", "-1.0 -2.7 1.65 0 0.46 1.06")):
        ET.SubElement(scene, tag).text = value
    for name in ("GzSceneManager", "InteractiveViewControl", "WorldControl", "WorldStats"):
        p = ET.SubElement(gui, "plugin", {"filename": name, "name": name})
        cfg = ET.SubElement(p, "gz-gui")
        if name in ("GzSceneManager", "InteractiveViewControl"):
            for key, typ, val in (("resizable", "bool", "false"), ("width", "double", "5"),
                                  ("height", "double", "5"), ("state", "string", "floating"),
                                  ("showTitleBar", "bool", "false")):
                ET.SubElement(cfg, "property", {"key": key, "type": typ}).text = val
        elif name == "WorldControl":
            ET.SubElement(p, "play_pause").text = "true"
            ET.SubElement(p, "step").text = "true"
        else:
            ET.SubElement(p, "sim_time").text = "true"
            ET.SubElement(p, "real_time_factor").text = "true"
    tree.write(path, encoding="utf-8", xml_declaration=True)


def place_window(fragment, rect):
    deadline = time.monotonic()+40
    while time.monotonic() < deadline:
        for line in subprocess.check_output(["wmctrl", "-l"], text=True).splitlines():
            if fragment.lower() in line.lower():
                window = line.split()[0]
                subprocess.run(["wmctrl", "-ir", window, "-b",
                                "remove,maximized_vert,maximized_horz"], check=True)
                subprocess.run(["wmctrl", "-ir", window, "-e",
                                "0,"+",".join(map(str, rect))], check=True)
                return
        time.sleep(.25)
    raise RuntimeError("Missing real GUI window: "+fragment)


def desktop_record(output):
    return subprocess.Popen(
        ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "x11grab",
         "-framerate", "12", "-video_size", "1600x900",
         "-i", os.environ["DISPLAY"]+"+0,0", "-an", "-c:v", "libx264",
         "-threads", "2", "-preset", "ultrafast", "-crf", "23",
         "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(output/"gazebo_gui.mp4")],
        stdin=subprocess.PIPE, start_new_session=True)


def finish_desktop(proc):
    if proc.poll() is None:
        try:
            proc.communicate(input=b"q\n", timeout=20)
        except subprocess.TimeoutExpired:
            stop_group(proc)
    if proc.returncode:
        raise RuntimeError("Desktop FFmpeg failed: "+str(proc.returncode))


def desktop_report(output):
    movie = output/"gazebo_gui.mp4"
    cap = cv2.VideoCapture(str(movie))
    count, fps = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS)
    width, height = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    cap.set(cv2.CAP_PROP_POS_FRAMES, count//2)
    ok, frame = cap.read()
    cap.release()
    if not ok or count < 60 or fps <= 0 or (width, height) != (1600, 900) or frame.std() < 8:
        raise RuntimeError("Missing or blank desktop recording")
    if not cv2.imwrite(str(output/"gazebo_gui_poster.png"), frame):
        raise RuntimeError("Cannot write GUI poster")
    subprocess.run(["ffmpeg", "-hide_banner", "-loglevel", "error", "-y",
                    "-i", str(movie), "-vf",
                    ("fps=4,scale=1000:-1:flags=lanczos,split[a][b];"
                     "[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=bayer"),
                    "-loop", "0", str(output/"gazebo_gui.gif")], check=True, timeout=120)
    names = ("gazebo_gui.mp4", "gazebo_gui.gif", "gazebo_gui_poster.png", "gui_windows.txt")
    return {"desktop_capture": "actual Gazebo Sim GUI and live ROS 2 terminal via X11",
            "desktop_frames": count, "desktop_fps": fps, "desktop_duration_s": count/fps,
            "desktop_media_sha256": {name: hashlib.sha256((output/name).read_bytes()).hexdigest()
                                      for name in names}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    revision = subprocess.check_output(
        ["git", "-c", f"safe.directory={ROOT}", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    if os.environ.get("GITHUB_SHA") and revision != os.environ["GITHUB_SHA"]:
        raise ValueError("Checked-out revision differs from workflow source revision")
    cv2.setNumThreads(1)
    world, bridge = make_world(output)
    configure_gui(world)
    rclpy.init()
    node = Capture()
    procs, logs = [], []
    complete, error = False, None
    desktop = None

    def start(name, cmd, env=None):
        log = (output/(name+".log")).open("w")
        logs.append(log)
        p = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True, env=env)
        procs.append(p)

    try:
        start("bridge", ["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                         "--ros-args", "-p", f"config_file:={bridge}"])
        start("estimator", ["ros2", "run", "aegis_vio_ros", "estimator",
                            "--ros-args", "-p", "use_sim_time:=true", "-p", "dropout:=true"])
        start("guard", ["ros2", "run", "aegis_vio_ros", "guard",
                        "--ros-args", "-p", "use_sim_time:=true"])
        warm = time.monotonic()+3
        while time.monotonic() < warm:
            rclpy.spin_once(node, timeout_sec=.1)
        start("gazebo", ["gz", "sim", "-s", "--headless-rendering", str(world)])
        gui_env = dict(os.environ, QT_QPA_PLATFORM="xcb", LIBGL_ALWAYS_SOFTWARE="1")
        start("gui", ["gz", "sim", "-g"], env=gui_env)
        place_window("Gazebo", (0, 0, 1060, 860))
        start("ros_terminal", ["xterm", "-T", "ROS 2 Jazzy | AEGIS telemetry",
                               "-fa", "Monospace", "-fs", "11", "-bg", "#101820",
                               "-fg", "#e7f0ff", "-e", "bash",
                               str(ROOT/"scripts/ros2_demo_terminal.sh")], env=gui_env)
        place_window("ROS 2 Jazzy", (1065, 0, 515, 860))
        time.sleep(3)
        (output/"gui_windows.txt").write_text(subprocess.check_output(
            ["wmctrl", "-lG"], text=True))
        desktop = desktop_record(output)
        time.sleep(1)
        unpause = subprocess.run(
            ["gz", "service", "-s", "/world/aegis_lab/control",
             "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
             "--timeout", "5000", "--req", "pause: false"],
            check=True, capture_output=True, text=True, timeout=10)
        print(unpause.stdout, flush=True)
        if "true" not in unpause.stdout:
            raise RuntimeError("Gazebo did not acknowledge unpause")
        deadline, next_drive, heartbeat = time.monotonic()+180, 0., 0.
        origin = None
        while time.monotonic() < deadline:
            if any(p.poll() is not None for p in procs):
                raise RuntimeError("Native simulation process exited early")
            rclpy.spin_once(node, timeout_sec=.05)
            now = node.now()
            if origin is None and node.frames["observer"]:
                origin = min(node.frames["observer"])
            if time.monotonic() >= next_drive:
                ready = all(node.frames.values()) and node.imu > 0 and bool(node.streams["risk"])
                node.drive(bool(ready))
                next_drive = time.monotonic()+.1
            if time.monotonic() >= heartbeat:
                print(f"sim_ns={now} observer={len(node.frames['observer'])} "
                      f"imu={node.imu}", flush=True)
                heartbeat = time.monotonic()+10
            if origin is not None and now-origin >= 13_000_000_000:
                complete = True
                break
    except Exception as exc:  # noqa: BLE001 - serialize any demo failure in the report
        error = repr(exc)
    finally:
        node.drive(False)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=.05)
        if desktop is not None:
            try:
                finish_desktop(desktop)
            except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
                error = error or repr(exc)
        for p in reversed(procs):
            try:
                stop_group(p)
            except (OSError, subprocess.SubprocessError) as exc:
                error = error or repr(exc)
        for log in logs:
            log.close()
        streams, report = verify(node, complete)
        node.destroy_node()
        rclpy.try_shutdown()
    headers = {"gt": ["t_ns", "x", "y", "z"], "estimate": ["t_ns", "x", "y", "z"],
               "risk": ["t_ns", "risk"], "command": ["t_ns", "v", "w"],
               "dropout": ["t_ns", "active"], "updates": ["t_ns", "updates"]}
    for key, rows in streams.items():
        with (output/(key+".csv")).open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(headers[key])
            writer.writerows(rows)
    report.update(evidence="native_gazebo_gui_ros2_experiment",
                  source_revision=revision,
                  error=error, passed=bool(report["passed"] and error is None))
    # No publishable media is produced for a failed experiment.
    if report["passed"]:
        try:
            report.update(desktop_report(output))
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            report.update(passed=False, error=repr(exc))
    (output/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    print(json.dumps(report, indent=2, allow_nan=False), flush=True)
    if not report["passed"]:
        for log in output.glob("*.log"):
            print(f"=== {log.name} ===\n" + "\n".join(
                log.read_text(errors="replace").splitlines()[-80:]), flush=True)
        raise SystemExit(1)


if __name__ == "__main__":
    main()
