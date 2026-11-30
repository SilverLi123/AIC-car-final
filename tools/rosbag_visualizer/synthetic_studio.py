#!/usr/bin/env python3
"""Generate clearly-labelled synthetic AIC runs for AIC Debug Studio.

This is demo/test data, not a real vehicle recording.  It exercises the full
pipeline: images, odometry, command modules, PerceptionTargets, state, logs,
yellow-line stops, red-cone avoidance, digit decisions and the END detector.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import shutil

import cv2
import numpy as np

import sys
ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from studio import ai_msgs  # noqa: E402
from studio.metrics import finish_metrics  # noqa: E402
from params import parameters  # noqa: E402
from telemetry import Second  # noqa: E402

try:
    from rosbags.rosbag2 import CompressionFormat, CompressionMode, StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError as error:  # pragma: no cover
    raise SystemExit("Install requirements-portable.txt first") from error


W, H = 640, 480


def _noise(image, amount=2.5):
    noise = np.random.default_rng(7).normal(0, amount, image.shape).astype(np.int16)
    return np.clip(image.astype(np.int16) + noise, 0, 255).astype(np.uint8)


def _road_geometry(t, variant):
    """Return road center offsets at horizon/bottom and half width."""
    base = 0.55 * math.sin(t * 0.22 + 0.4) + 0.32 * math.sin(t * 0.09)
    if variant == "experiment":
        base += 0.10 * math.sin(t * 1.7)
    top = 320 + int(75 * base)
    bottom = 320 + int(185 * base)
    half_top = 105
    half_bottom = 255
    return top, bottom, half_top, half_bottom


def _road_polygon(t, variant):
    top, bottom, half_top, half_bottom = _road_geometry(t, variant)
    polygon = np.array([
        [bottom - half_bottom, H],
        [bottom + half_bottom, H],
        [top + half_top, 190],
        [top - half_top, 190],
    ], dtype=np.int32)
    return polygon, (top, bottom, half_top, half_bottom)


def _scene_state(t, variant, duration):
    """Return a compact description of what the synthetic camera sees."""
    # Speed target schedule: yellow stops at 17s/37s, END stop at 46s.
    speed = 0.52 if variant != "experiment" else 0.64
    if 6 <= t < 12 or 18 <= t < 24 or 30 <= t < 36 or 40 <= t < 44:
        speed *= 0.78
    yellow_times = (17.0, 37.0)
    yellow_start = next((y for y in yellow_times if 0 <= t - y < 1.2), None)
    yellow_active = yellow_start is not None
    if yellow_active:
        speed *= max(0.0, 1.0 - (t - yellow_start) / 0.30)
    if 46.0 <= t:
        speed *= max(0.0, 1.0 - (t - 46.0) / 0.30)
    # Red cone episodes.
    cone = None
    for start, side in ((9.0, +1), (25.0, -1)):
        if start <= t <= start + 2.4:
            progress = (t - start) / 2.4
            top, bottom, half_top, half_bottom = _road_geometry(t, variant)
            edge = bottom + side * (half_bottom * 0.72)
            x = edge + side * (70 if variant != "experiment" else 8) * progress
            y = int(305 + (55 if variant != "experiment" else 165) * progress)
            size = int(18 + 42 * progress)
            cone = {"x": x, "y": y, "size": size, "side": side, "progress": progress}
            if progress > 0.55:
                speed *= 0.55
    # Digit boards: 21s board 3 on left, 31s board 7 right.
    digit = None
    for start, value, side in ((20.0, 3, -1), (30.0, 7, +1)):
        if start <= t <= start + 2.2:
            progress = (t - start) / 2.2
            top, bottom, half_top, half_bottom = _road_geometry(t, variant)
            x = bottom + side * int(half_bottom * 0.35)
            y = int(250 + 105 * progress)
            scale = int(38 + 46 * progress)
            digit = {"value": value, "x": x, "y": y, "scale": scale, "side": side}
    # END board near finish.
    end = None
    if 44.2 <= t:
        progress = min(1.0, (t - 44.2) / 1.8)
        top, bottom, half_top, half_bottom = _road_geometry(t, variant)
        end = {"x": bottom, "y": int(300 + 100 * progress), "scale": int(55 + 40 * progress)}
    return {"speed": speed, "yellow": yellow_active, "cone": cone, "digit": digit, "end": end}


def render_frame(t, variant, duration):
    rng = np.random.default_rng(int(t * 1000) % 100000)
    image = np.zeros((H, W, 3), np.uint8)
    # Sky / background wall.
    for y in range(H):
        shade = 36 + int(28 * y / H)
        image[y, :] = (shade + 4, shade + 8, shade + 10)
    # Distant trees / noise texture.
    for _ in range(40):
        x = int(rng.integers(0, W))
        y = int(rng.integers(150, 235))
        radius = int(rng.integers(8, 26))
        cv2.circle(image, (x, y), radius, (28, 52, 38), -1)
    polygon, geometry = _road_polygon(t, variant)
    cv2.fillPoly(image, [polygon], (226, 228, 225))
    # Road shoulders.
    cv2.polylines(image, [polygon], True, (200, 204, 200), 2)
    top, bottom, half_top, half_bottom = geometry
    # Lane edge marks.
    cv2.line(image, (bottom - half_bottom + 18, H), (top - half_top + 6, 192), (248, 248, 244), 9)
    cv2.line(image, (bottom + half_bottom - 18, H), (top + half_top - 6, 192), (248, 248, 244), 9)
    # Subtle track grain.
    for _ in range(90):
        x = int(rng.integers(bottom - half_bottom, bottom + half_bottom))
        y = int(rng.integers(200, H))
        cv2.circle(image, (x, y), int(rng.integers(1, 3)), (208, 212, 208), -1)
    state = _scene_state(t, variant, duration)
    # Yellow line.
    if state["yellow"]:
        y = int(H * 0.72)
        cv2.rectangle(image, (0, y), (W, y + 22), (20, 205, 235), -1)
        cv2.rectangle(image, (0, y + 4), (W, y + 18), (30, 230, 248), -1)
    # Digit board.
    if state["digit"]:
        d = state["digit"]
        x, y, scale = int(d["x"]), int(d["y"]), int(d["scale"])
        cv2.rectangle(image, (x - scale, y - scale), (x + scale, y + int(scale * 0.4)), (150, 62, 24), -1)
        cv2.rectangle(image, (x - scale + 3, y - scale + 3), (x + scale - 3, y + int(scale * 0.4) - 3), (196, 88, 34), -1)
        cv2.putText(image, str(d["value"]), (x - int(scale * 0.55), y + int(scale * 0.1)),
                    cv2.FONT_HERSHEY_SIMPLEX, scale / 55.0, (248, 248, 248), max(2, scale // 18), cv2.LINE_AA)
    # Red cone.
    if state["cone"]:
        cone = state["cone"]
        x, y, size = int(cone["x"]), int(cone["y"]), int(cone["size"])
        points = np.array([[x, y - size], [x - int(size * 0.55), y], [x + int(size * 0.55), y]], np.int32)
        cv2.fillPoly(image, [points], (32, 32, 225))
        cv2.rectangle(image, (x - int(size * 0.7), y), (x + int(size * 0.7), y + max(3, size // 5)), (30, 120, 235), -1)
        cv2.line(image, (x - int(size * 0.28), y - int(size * 0.42)), (x + int(size * 0.28), y - int(size * 0.42)),
                 (245, 245, 245), max(1, size // 14))
    # END board.
    if state["end"]:
        e = state["end"]
        x, y, scale = int(e["x"]), int(e["y"]), int(e["scale"])
        cv2.rectangle(image, (x - scale * 3, y), (x + scale * 3, y + int(scale * 0.25)), (10, 10, 10), -1)
        cv2.rectangle(image, (x - scale * 2, y - int(scale * 0.75)), (x + scale * 2, y - 2), (190, 90, 30), -1)
        cv2.putText(image, "END", (x - scale, y - int(scale * 0.25)), cv2.FONT_HERSHEY_SIMPLEX,
                    scale / 60.0, (250, 250, 250), max(2, scale // 22), cv2.LINE_AA)
    # Vignette + noise (analytic radial falloff, no large Gaussian kernel).
    yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
    radius = np.sqrt(((xx - W / 2) / (W / 2)) ** 2 + ((yy - H / 2) / (H / 2)) ** 2)
    vignette = np.clip(1.0 - 0.22 * radius ** 2, 0.72, 1.0)
    image = np.clip(image.astype(np.float32) * vignette[:, :, None], 0, 255).astype(np.uint8)
    return _noise(image), state


def _stamp(ns):
    return (int(ns) // Second, int(ns) % Second)


def make_demo_bag(parent: Path, name: str, variant: str, map_name: str,
                  duration: float = 48.0, fps: int = 12, storage: str = "sqlite3",
                  compression: str = "none"):
    from rosbags.typesys import get_types_from_msg
    store = get_typestore(Stores.ROS2_HUMBLE)
    ai_msgs.register(store)

    bag_dir = parent / name
    if bag_dir.exists():
        shutil.rmtree(bag_dir)
    parent.mkdir(parents=True, exist_ok=True)
    params_file = parent / f"{name}.yaml"
    # Reuse the verified Ring baseline parameter snapshot as a plain copy.
    preset = Path(__file__).resolve().parents[2] / "src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_BASE.yaml"
    if preset.is_file():
        param_text = preset.read_text(encoding="utf-8")
        if map_name == "fork":
            param_text = param_text.replace("enable_tjunction_merge: false",
                                            "enable_tjunction_merge: true")
            if "tjunction_arm_yellow_count" not in param_text:
                param_text = param_text.replace(
                    "enable_tjunction_merge: true",
                    "enable_tjunction_merge: true\n    tjunction_arm_yellow_count: 2")
        if variant == "experiment":
            param_text = (param_text
                          .replace("target_speed: 0.52", "target_speed: 0.64")
                          .replace("max_speed: 0.60", "max_speed: 0.72")
                          .replace("red_avoid_max_yaw_rate: 1.25", "red_avoid_max_yaw_rate: 1.10")
                          .replace("red_soft_yaw: 0.24", "red_soft_yaw: 0.28"))
        params_file.write_text(param_text, encoding="utf-8")
    else:
        params_file.write_text(
            "line_follower_node:\n  ros__parameters:\n"
            "    use_white_filter: true\n    white_v_min: 70\n    white_s_max: 60\n"
            "    use_yellow_filter: true\n    yellow_area_ratio_threshold: 0.02\n"
            "    enable_red_filter: true\n    enable_soft_red_avoidance: true\n"
            "    red_repulsion_gain: 1.05\n    red_soft_yaw: 0.24\n"
            "    red_near_ratio: 0.20\n    red_very_close_ratio: 0.72\n"
            "    red_corridor_half_width_ratio: 0.30\n    red_avoid_max_yaw_rate: 1.25\n",
            encoding="utf-8")

    def message(type_name, *args):
        return store.types[type_name](*args)

    def stamp(ns):
        return message("builtin_interfaces/msg/Time", *_stamp(ns))

    def vector(x=0.0, y=0.0, z=0.0):
        return message("geometry_msgs/msg/Vector3", float(x), float(y), float(z))

    def twist(v, w):
        return message("geometry_msgs/msg/Twist", vector(v), vector(0, 0, w))

    topic_types = {
        "/camera/image_raw/compressed": "sensor_msgs/msg/CompressedImage",
        "/odom": "nav_msgs/msg/Odometry",
        "/cmd_vel": "geometry_msgs/msg/Twist",
        "/cmd_vel_follower": "geometry_msgs/msg/Twist",
        "/cmd_vel_avoid": "geometry_msgs/msg/Twist",
        "/cmd_vel_detection": "geometry_msgs/msg/Twist",
        "/cmd_vel_stop": "geometry_msgs/msg/Twist",
        "/line_follower/track_state": "std_msgs/msg/String",
        "/line_follower/start_cmd": "std_msgs/msg/Bool",
        "/line_follower/centroid": "geometry_msgs/msg/Point",
        "/hobot_dnn_detection": "ai_msgs/msg/PerceptionTargets",
        "/imu": "sensor_msgs/msg/Imu",
        "/rosout": "rcl_interfaces/msg/Log",
        "/tf": "tf2_msgs/msg/TFMessage",
    }
    writer = Writer(bag_dir, version=8, storage_plugin=StoragePlugin[storage.upper()])
    if compression == "message":
        writer.set_compression(CompressionMode.MESSAGE, CompressionFormat.ZSTD)
    elif compression == "file":
        writer.set_compression(CompressionMode.FILE, CompressionFormat.ZSTD)
    with writer:
        connections = {topic: writer.add_connection(topic, kind, typestore=store)
                       for topic, kind in topic_types.items()}

        def write(topic, obj, ns):
            writer.write(connections[topic], int(ns), store.serialize_cdr(obj, topic_types[topic]))

        def log(text, ns, level=20):
            write("/rosout", message("rcl_interfaces/msg/Log", stamp(ns), int(level), "line_follower_node",
                                     text, "synthetic", "demo", 1), ns)

        start_ns = 1_800_000_000_000_000_000
        dt = 1.0 / fps
        frames = int(duration * fps)
        pose_x, pose_y, heading = 2.0, -1.5, -1.9
        distance = 0.0
        last_state = None
        yellow_count = 0
        last_yellow = -10.0
        end_logged = False
        for i in range(frames):
            t = i * dt
            ns = start_ns + int(t * Second)
            image, scene = render_frame(t, variant, duration)
            header = message("std_msgs/msg/Header", stamp(ns), "camera")
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
            write("/camera/image_raw/compressed", message(
                "sensor_msgs/msg/CompressedImage", header, "jpeg", encoded.reshape(-1)), ns)
            # Motion integration. The car waits for the recorded start signal
            # at t=1.0 s, just like the real launch flow.  Commands below are
            # derived from the same scene so the demo stays self-consistent.
            speed = 0.0 if t < 1.0 else scene["speed"]
            if scene["digit"] is not None:
                speed = 0.30
                yaw = -0.95 if scene["digit"]["side"] < 0 else 0.95
            elif scene["cone"] is not None:
                speed = max(0.12, speed * 0.65)
                yaw = -0.55 * scene["cone"]["side"]
                if scene["cone"]["progress"] > 0.85 and variant == "experiment":
                    yaw = -0.15 * scene["cone"]["side"]
            elif variant == "experiment":
                # Extra oscillation and a short lost-line scramble.
                if 27.0 <= t <= 28.6:
                    speed = 0.18
                yaw = 0.10 + 0.35 * math.sin(t * 2.2)
            else:
                yaw = 0.16 * math.sin(t * 0.22)
            heading += yaw * dt
            pose_x += speed * math.cos(heading) * dt
            pose_y += speed * math.sin(heading) * dt
            distance += speed * dt
            # Odom at 20 Hz.
            if i % max(1, round(fps / 20)) == 0:
                p = message("geometry_msgs/msg/Point", pose_x, pose_y, 0.0)
                q = message("geometry_msgs/msg/Quaternion", 0.0, 0.0, math.sin(heading / 2), math.cos(heading / 2))
                covariance = np.zeros(36)
                pose_obj = message("geometry_msgs/msg/PoseWithCovariance",
                                   message("geometry_msgs/msg/Pose", p, q), covariance)
                twist_obj = message("geometry_msgs/msg/TwistWithCovariance", twist(speed, yaw), covariance)
                write("/odom", message("nav_msgs/msg/Odometry", header, "odom", pose_obj, twist_obj), ns)
            # Commands.
            follower_v, follower_w = speed, yaw
            avoid_v, avoid_w = 0.0, 0.0
            detection_v, detection_w = 0.0, 0.0
            stop_v = 0.0
            if scene["cone"] is not None:
                cone = scene["cone"]
                side = cone["side"]
                avoid_v = max(0.12, speed * 0.65)
                avoid_w = -0.55 * side
                if cone["progress"] > 0.85 and variant == "experiment":
                    avoid_w = -0.15 * side  # weak late avoidance -> risk
            if scene["digit"] is not None:
                detection_v = 0.30
                detection_w = -0.95 if scene["digit"]["side"] < 0 else 0.95
            if scene["yellow"] or t >= 46.0:
                stop_v = 0.0
            if scene["yellow"]:
                follower_v = 0.0
            write("/cmd_vel_follower", twist(follower_v, follower_w), ns)
            if scene["cone"] is not None:
                write("/cmd_vel_avoid", twist(avoid_v, avoid_w), ns)
            if scene["digit"] is not None:
                write("/cmd_vel_detection", twist(detection_v, detection_w), ns)
            if scene["yellow"] or t >= 46.0:
                write("/cmd_vel_stop", twist(stop_v, 0.0), ns)
            final_v = stop_v if (scene["yellow"] or t >= 46.0) else (
                detection_v if scene["digit"] is not None else (avoid_v if scene["cone"] is not None else follower_v))
            final_w = 0.0 if (scene["yellow"] or t >= 46.0) else (
                detection_w if scene["digit"] is not None else (avoid_w if scene["cone"] is not None else follower_w))
            write("/cmd_vel", twist(final_v, final_w), ns)
            # Centroid.
            centroid_x = 0.5 + (0.06 * math.sin(t * 0.9))
            if scene["cone"] is not None:
                centroid_x = 0.5 + 0.10 * scene["cone"]["side"]
            write("/line_follower/centroid", message("geometry_msgs/msg/Point", centroid_x, 0.80, 0.0), ns)
            # Track state.
            state = "yellow_line_detected" if scene["yellow"] else "tracking"
            if t < 1.0:
                state = "lost"
            if variant == "experiment" and 27.0 <= t <= 28.6:
                state = "lost"
            if state != last_state:
                write("/line_follower/track_state", message("std_msgs/msg/String", state), ns)
                last_state = state
            # Start command around 1s and stop at end.
            if i == int(1.0 * fps):
                write("/line_follower/start_cmd", message("std_msgs/msg/Bool", True), ns)
            if i == frames - 1:
                write("/line_follower/start_cmd", message("std_msgs/msg/Bool", False), ns)
            # IMU at 30 Hz.
            if i % max(1, round(fps / 30)) == 0:
                write("/imu", message("sensor_msgs/msg/Imu", header,
                                      message("geometry_msgs/msg/Quaternion", 0.0, 0.0, math.sin(heading / 2), math.cos(heading / 2)),
                                      np.zeros(9), message("geometry_msgs/msg/Vector3", 0.0, 0.0, 0.0),
                                      np.zeros(9), message("geometry_msgs/msg/Vector3", 0.0, 0.0, yaw),
                                      np.zeros(9)), ns)
            # TF at 10 Hz.
            if i % max(1, round(fps / 10)) == 0:
                transform = message("geometry_msgs/msg/Transform",
                                    message("geometry_msgs/msg/Vector3", 0.0, 0.0, 0.0),
                                    message("geometry_msgs/msg/Quaternion", 0.0, 0.0, 0.0, 1.0))
                write("/tf", message("tf2_msgs/msg/TFMessage", [
                    message("geometry_msgs/msg/TransformStamped", header, "laser", transform)
                ]), ns)
            # YOLO detections for visible digit boards.
            targets = []
            if scene["digit"] is not None:
                d = scene["digit"]
                scale = d["scale"]
                x0 = max(0, int(d["x"] - scale))
                y0 = max(0, int(d["y"] - scale))
                width = int(scale * 2)
                height = int(scale * 1.4)
                label = str(d["value"])
                if variant == "experiment" and d["value"] == 3 and t > 21.2:
                    label = "8"  # deliberate synthetic misclassification for demo
                roi = message("ai_msgs/msg/Roi", label,
                              message("sensor_msgs/msg/RegionOfInterest", x0, y0, height, width, False),
                              0.92 if t < 21.0 else 0.88)
                targets.append(message("ai_msgs/msg/Target", label, 7, [roi], [], [], []))
            # A false far-away detection occasionally to show history.
            if variant == "experiment" and 20.2 <= t <= 22.4 and int(t * 10) % 7 == 0:
                roi = message("ai_msgs/msg/Roi", "5",
                              message("sensor_msgs/msg/RegionOfInterest", 420, 235, 36, 36, False), 0.44)
                targets.append(message("ai_msgs/msg/Target", "5", 9, [roi], [], [], []))
            if scene["cone"] is not None:
                c = scene["cone"]
                roi = message("ai_msgs/msg/Roi", "cone",
                              message("sensor_msgs/msg/RegionOfInterest", int(c["x"] - c["size"]),
                                      int(c["y"] - c["size"]), int(c["size"]), int(c["size"] * 2), False), 0.81)
                targets.append(message("ai_msgs/msg/Target", "cone", 3, [roi], [], [], []))
            write("/hobot_dnn_detection", message(
                "ai_msgs/msg/PerceptionTargets", header, 12, [], targets, []), ns)
            # Logs.
            if scene["yellow"] and t - last_yellow > 5:
                yellow_count += 1
                last_yellow = t
                log(f"New yellow line detected! Count: {yellow_count} (visual finish stop only; count-based stop disabled)", ns)
                log("Temporary yellow stop activated for 1.00 s.", ns)
            if 17.0 <= t < 17.0 + dt and t > 16:
                pass
            if abs(t - 18.0) < dt / 2 or abs(t - 38.0) < dt / 2:
                log("Yellow line stop duration ended. Resuming line following.", ns)
            if abs(t - 21.6) < dt / 2:
                digit = 3 if variant != "experiment" else 8
                log(f"[digit turn] best:{digit} conf:0.92 share:0.78 x_diff:0.21 y_diff:0.03 dur:0.34s lin:0.34 ang:-0.95 (tracks:3, border-early)", ns)
            if abs(t - 31.6) < dt / 2:
                log("[digit turn] best:7 conf:0.88 share:0.71 x_diff:-0.19 y_diff:0.02 dur:0.34s lin:0.34 ang:0.94 (tracks:2)", ns)
            if abs(t - 44.8) < dt / 2 and map_name == "fork":
                log("[T-merge] Inner shortcut branch entered (det ang=-1.35 at yellow=2). armed", ns)
                log("[T-merge] Horizontal T-wall confirmed (full_rows=24, top_dark=0.91, upper=0.34, dist=0.78m).", ns)
                log("[T-merge] Completed in 1.23s (bot_upper_road=0.31). Handing back to closed-loop.", ns)
            if abs(t - 46.3) < dt / 2 and variant != "experiment":
                # Use the actual finish metrics from the rendered frame.
                fm = finish_metrics(image, parameters())
                log("Final yellow line detected. Permanent stop activated. "
                    f"(2-layer finish stage1-stop: blk={fm.get('black_bar_coverage', 0):.2f}, "
                    f"end_B={fm.get('end_blue_ratio', 0):.2f}, blobs={fm.get('end_white_blobs', 0)}, "
                    f"tr={fm.get('end_white_transitions', 0)}, frames=3)", ns, level=30)

    # Sidecars.
    run_meta = {
        "bag_name": name,
        "map": map_name,
        "tag": variant,
        "note": "SYNTHETIC DEMO — generated by synthetic_studio.py; not a real vehicle record.",
        "params_file": str(params_file),
        "params_basename": params_file.name,
        "params_sha256": "",
        "yolo_model": "synthetic-demo",
        "yolo_model_basename": "synthetic-yolov8n-demo",
        "yolo_model_md5": "00000000000000000000000000000000",
        "yolo_model_size_bytes": 0,
        "include_debug_image": False,
        "git_commit": "synthetic",
        "started_at": "",
        "ended_at": "",
        "duration_sec": int(duration),
        "hostname": "synthetic",
    }
    (bag_dir / "run_meta.json").write_text(json.dumps(run_meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return bag_dir, params_file


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--directory", type=Path, default=Path(__file__).resolve().parent / "sample_data")
    parser.add_argument("--storage", choices=("sqlite3", "mcap"), default="sqlite3")
    parser.add_argument("--compression", choices=("none", "message", "file"), default="none")
    args = parser.parse_args(argv)
    args.directory.mkdir(parents=True, exist_ok=True)
    specs = [
        ("demo_ring_baseline", "baseline", "ring", 48.0, 12),
        ("demo_ring_experiment", "experiment", "ring", 48.0, 12),
        ("demo_fork_baseline", "baseline", "fork", 48.0, 12),
    ]
    for name, variant, map_name, duration, fps in specs:
        print(f"generating {name} ...")
        bag, params = make_demo_bag(args.directory, name, variant, map_name, duration, fps, args.storage, args.compression)
        print(f"  {bag} ({sum(p.stat().st_size for p in bag.glob('*')) / (1024*1024):.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
