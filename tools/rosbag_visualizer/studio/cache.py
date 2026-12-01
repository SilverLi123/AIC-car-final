"""Build a self-contained, browser-friendly cache from one ROS 2 bag.

The cache contains decoded telemetry, derived metrics, events, anomalies,
extracted JPEG frames and reconstructed vision metrics.  It is written once per
bag fingerprint and then served read-only by the FastAPI layer.
"""

from __future__ import annotations

import bisect
from collections import Counter
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
from typing import Callable, Optional

import cv2
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from params import parameters, load_params  # noqa: E402
from vision import RedHistory, Vision  # noqa: E402

from . import ai_msgs  # noqa: E402
from .bag_reader import BagReader, BagSource, resolve_bag  # noqa: E402
from .events import (  # noqa: E402
    merge_events, mux_ownership, parse_log, signal_events, state_events,
)
from .metrics import (  # noqa: E402
    braking_episodes, curvature_segments, downsample_minmax, finish_metrics, motion_series,
    nearest_index, quaternion_yaw, summarize, window_analysis,
)

IMAGE_TOPICS = ["/image_raw", "/image_raw/compressed", "/camera/image_raw",
                "/camera/image_raw/compressed", "/line_follower/debug_image",
                "/yolo_detection_image"]
DETECTION_TOPICS = ["/hobot_dnn_detection", "/perception/targets", "/yolo/detections"]
LOG_TOPICS = ["/rosout", "/audio/rosout"]
MAX_FRAMES = 1500


def _stamp_ns(msg) -> Optional[int]:
    stamp = getattr(getattr(msg, "header", msg), "stamp", None)
    if stamp is None:
        return None
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value if value > 0 else None


def _clock(record_ns: int, header_ns: Optional[int], max_skew_ns: int = 2_000_000_000):
    if header_ns and abs(header_ns - record_ns) <= max_skew_ns:
        return header_ns, "header"
    return record_ns, "bag"


def _json_default(value):
    if isinstance(value, (np.floating,)):
        return float(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, np.ndarray):
        return value.tolist()
    return str(value)


def decode_image(msg) -> np.ndarray:
    """Decode sensor_msgs/Image or CompressedImage into BGR."""
    if not hasattr(msg, "encoding"):
        fmt = str(getattr(msg, "format", "")).lower()
        if "compresseddepth" in fmt:
            raise ValueError("depth image unsupported")
        raw = np.frombuffer(msg.data, np.uint8)
        image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError("compressed image decode failed")
        return image
    encoding = str(msg.encoding).lower()
    channels = {"bgr8": 3, "rgb8": 3, "bgra8": 4, "rgba8": 4, "mono8": 1}.get(encoding)
    if channels is None:
        raise ValueError(f"unsupported encoding {msg.encoding}")
    h, w, step = int(msg.height), int(msg.width), int(msg.step)
    if h < 1 or w < 1 or step < w * channels or len(msg.data) != step * h:
        raise ValueError("invalid image shape")
    rows = np.frombuffer(msg.data, np.uint8).reshape(h, step)
    frame = np.ascontiguousarray(rows[:, : w * channels].reshape(h, w, channels))
    if encoding == "rgb8":
        return cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
    if encoding == "bgra8":
        return cv2.cvtColor(frame, cv2.COLOR_BGRA2BGR)
    if encoding == "rgba8":
        return cv2.cvtColor(frame, cv2.COLOR_RGBA2BGR)
    if encoding == "mono8":
        return cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
    return frame


def load_all_params(path: Optional[Path]) -> dict:
    """Read every ROS parameter node in a YAML snapshot for UI/diff purposes."""
    if not path or not Path(path).is_file():
        return {}
    try:
        document = yaml.safe_load(Path(path).read_text(encoding="utf-8", errors="replace"))
    except yaml.YAMLError:
        return {}
    nodes: dict[str, dict] = {}

    def visit(branch, prefix=""):
        if not isinstance(branch, dict):
            return
        for key, item in branch.items():
            if not isinstance(key, str) or not isinstance(item, dict):
                continue
            full = prefix + "/" + key.strip("/")
            if isinstance(item.get("ros__parameters"), dict):
                nodes[full.lstrip("/")] = item["ros__parameters"]
            else:
                visit(item, full)

    visit(document or {})
    return nodes


def _vision_params(params_file: Optional[Path]) -> tuple[dict, str, str]:
    if params_file and Path(params_file).is_file():
        try:
            values = load_params(Path(params_file))
            return values, "recorded", str(params_file)
        except (ValueError, yaml.YAMLError) as error:
            fallback = parameters()
            return fallback, "default", f"参数文件无法用于视觉重建：{error}"
    return parameters(), "default", "未找到随包参数 YAML，使用源码默认值"


def _series_entry(points, label: str, unit: str, source: str, topic: str = "") -> dict:
    return {
        "label": label,
        "unit": unit,
        "source": source,
        "topic": topic,
        "points": downsample_minmax(points, 5000),
    }


def _interp_series(times: list[float], values: list[float], target: float,
                   max_age: float = 0.25) -> tuple[Optional[float], Optional[float]]:
    index = nearest_index(times, target, max_age)
    if index is None:
        return None, None
    return float(values[index]), float(target - times[index])


@dataclass
class BuildResult:
    run_id: str
    cache_dir: Path
    bundle: dict


class CacheBuilder:
    def __init__(self, source: BagSource, cache_root: Path,
                 progress: Optional[Callable[[str, float], None]] = None):
        self.source = source
        self.cache_root = cache_root
        self.progress = progress or (lambda message, fraction: None)
        self.reader = BagReader(source)
        self.bag_start_ns: Optional[int] = None
        self.decode_errors = Counter()
        self.images: list[dict] = []
        self.debug_images: list[dict] = []
        self.odom: list[dict] = []
        self.cmd: list[dict] = []
        self.follower: list[dict] = []
        self.avoid_cmd: list[dict] = []
        self.detection_cmd: list[dict] = []
        self.stop_cmd: list[dict] = []
        self.start: list[dict] = []
        self.state: list[dict] = []
        self.centroid: list[dict] = []
        self.imu: list[dict] = []
        self.detections: list[dict] = []
        self.logs: list[dict] = []
        self.topic_catalog: list[dict] = []
        self.actual_image_topic = "/image_raw"
        self.image_size = (640, 480)
        self.image_stride = 1
        self._image_seen = 0
        self.params: dict = {}
        self.params_subset: dict = {}
        self.params_source = "default"
        self.params_note = ""

    # ------------------------------------------------------------------ reading
    def _topic_for(self, candidates: list[str], catalog_names: set[str]) -> Optional[str]:
        for name in candidates:
            if name in catalog_names:
                return name
        return None

    def read(self):
        self.progress("读取话题目录", 0.02)
        self.topic_catalog = self.reader.topic_catalog()
        names = {row["name"] for row in self.topic_catalog}
        detect_topic = self._topic_for(DETECTION_TOPICS, names)
        log_topic = self._topic_for(LOG_TOPICS, names)
        image_topics = [name for name in IMAGE_TOPICS if name in names]
        if not image_topics and names:
            image_topics = [row["name"] for row in self.topic_catalog
                            if "image" in row["name"].lower() and "compressed" not in row["name"].lower()][:1]
        wanted = set(image_topics)
        for names_list in (
            ["/odom"], ["/cmd_vel"], ["/cmd_vel_follower"], ["/cmd_vel_avoid"],
            ["/cmd_vel_detection"], ["/cmd_vel_stop"], ["/line_follower/start_cmd"],
            ["/line_follower/track_state"], ["/line_follower/centroid"], ["/imu"],
        ):
            wanted.update(name for name in names_list if name in names)
        if detect_topic:
            wanted.add(detect_topic)
        if log_topic:
            wanted.add(log_topic)

        min_ns = None
        max_ns = None
        min_chosen_ns = None
        max_chosen_ns = None
        processed = 0
        total_guess = sum(row["count"] for row in self.topic_catalog) or 1
        aliases = {
            "/odom": "odom", "/cmd_vel": "cmd", "/cmd_vel_follower": "follower",
            "/cmd_vel_avoid": "avoid_cmd", "/cmd_vel_detection": "detection_cmd",
            "/cmd_vel_stop": "stop_cmd", "/line_follower/start_cmd": "start",
            "/line_follower/track_state": "state", "/line_follower/centroid": "centroid",
            "/imu": "imu",
        }
        image_set = set(image_topics)
        non_debug = [name for name in image_topics if name != "/line_follower/debug_image"]
        self.actual_image_topic = (non_debug[0] if non_debug else
                                   (image_topics[0] if image_topics else "/image_raw"))
        source_count = sum(row["count"] for row in self.topic_catalog
                           if row["name"] == self.actual_image_topic)
        self.image_stride = max(1, math.ceil(source_count / MAX_FRAMES)) if source_count else 1
        for topic, msgtype, record_ns, msg in self.reader.read_messages(wanted):
            processed += 1
            if processed % 200 == 0:
                self.progress(f"解码消息 {processed}/{total_guess}", 0.05 + 0.40 * min(1.0, processed / max(1, total_guess)))
            if msg is None:
                self.decode_errors[topic] += 1
                continue
            min_ns = record_ns if min_ns is None else min(min_ns, record_ns)
            max_ns = record_ns if max_ns is None else max(max_ns, record_ns)

            if topic in image_set:
                if topic == self.actual_image_topic:
                    self._image_seen += 1
                    if (self._image_seen - 1) % self.image_stride:
                        continue
                try:
                    image = decode_image(msg)
                except (ValueError, cv2.error):
                    self.decode_errors[topic] += 1
                    continue
                # Compress immediately: long bags must not keep every decoded
                # BGR frame in memory. The optical replay only needs <=960 px.
                height, width = image.shape[:2]
                self.image_size = (width, height)
                if width > 960:
                    image = cv2.resize(image, (960, round(height * 960 / width)),
                                       interpolation=cv2.INTER_AREA)
                ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
                if not ok:
                    self.decode_errors[topic] += 1
                    continue
                header_ns = _stamp_ns(msg)
                chosen_ns, clock = _clock(record_ns, header_ns)
                min_chosen_ns = chosen_ns if min_chosen_ns is None else min(min_chosen_ns, chosen_ns)
                max_chosen_ns = chosen_ns if max_chosen_ns is None else max(max_chosen_ns, chosen_ns)
                entry = {
                    "record_ns": record_ns, "header_ns": header_ns, "ns": chosen_ns,
                    "clock": clock, "jpeg": encoded.tobytes(),
                }
                if topic == "/line_follower/debug_image":
                    self.debug_images.append(entry)
                else:
                    self.images.append(entry)
                continue

            header_ns = _stamp_ns(msg)
            chosen_ns, clock = _clock(record_ns, header_ns)
            min_chosen_ns = chosen_ns if min_chosen_ns is None else min(min_chosen_ns, chosen_ns)
            max_chosen_ns = chosen_ns if max_chosen_ns is None else max(max_chosen_ns, chosen_ns)
            t = chosen_ns  # absolute; rebased later
            if topic == "/odom":
                pose = msg.pose.pose
                twist = msg.twist.twist
                self.odom.append({
                    "ns": t, "clock": clock, "record_ns": record_ns, "header_ns": header_ns,
                    "x": float(pose.position.x), "y": float(pose.position.y),
                    "yaw": quaternion_yaw(pose.orientation),
                    "v": float(twist.linear.x), "w": float(twist.angular.z),
                })
            elif topic in ("/cmd_vel",) or aliases.get(topic) in ("cmd", "follower", "avoid_cmd", "detection_cmd", "stop_cmd"):
                role = aliases.get(topic)
                entry = {"ns": t, "clock": clock, "record_ns": record_ns,
                         "v": float(msg.linear.x), "w": float(msg.angular.z)}
                if role == "cmd":
                    self.cmd.append(entry)
                elif role == "follower":
                    self.follower.append(entry)
                elif role == "avoid_cmd":
                    self.avoid_cmd.append(entry)
                elif role == "detection_cmd":
                    self.detection_cmd.append(entry)
                elif role == "stop_cmd":
                    self.stop_cmd.append(entry)
            elif topic == "/line_follower/start_cmd":
                self.start.append({"ns": t, "clock": clock, "value": bool(msg.data)})
            elif topic == "/line_follower/track_state":
                self.state.append({"ns": t, "clock": clock, "value": str(msg.data)})
            elif topic == "/line_follower/centroid":
                self.centroid.append({"ns": t, "clock": clock,
                                      "x": float(msg.x), "y": float(msg.y)})
            elif topic == "/imu":
                acceleration = getattr(msg, "linear_acceleration", None)
                angular = getattr(msg, "angular_velocity", None)
                self.imu.append({
                    "ns": t, "clock": clock,
                    "ax": float(getattr(acceleration, "x", 0.0)),
                    "ay": float(getattr(acceleration, "y", 0.0)),
                    "az": float(getattr(acceleration, "z", 0.0)),
                    "gx": float(getattr(angular, "x", 0.0)),
                    "gy": float(getattr(angular, "y", 0.0)),
                    "gz": float(getattr(angular, "z", 0.0)),
                })
            elif topic == detect_topic:
                items = []
                for target in getattr(msg, "targets", []):
                    for roi in getattr(target, "rois", []):
                        rect = roi.rect
                        width = int(rect.width)
                        height = int(rect.height)
                        if width <= 0 or height <= 0:
                            continue
                        label = str(getattr(roi, "type", "") or getattr(target, "type", ""))
                        items.append({
                            "label": label,
                            "digit": ai_msgs.digit_label(label),
                            "confidence": float(getattr(roi, "confidence", 0.0)),
                            "x": int(rect.x_offset), "y": int(rect.y_offset),
                            "w": width, "h": height,
                            "cx": round((rect.x_offset + width / 2.0) / self.image_size[0], 4),
                            "cy": round((rect.y_offset + height / 2.0) / self.image_size[1], 4),
                            "track_id": int(getattr(target, "track_id", 0)),
                        })
                self.detections.append({"ns": t, "clock": clock,
                                        "fps": int(getattr(msg, "fps", 0)), "items": items})
            elif topic == log_topic:
                self.logs.append({
                    "ns": t, "clock": clock,
                    "name": str(getattr(msg, "name", "")),
                    "level": int(getattr(msg, "level", 0)),
                    "text": str(getattr(msg, "msg", "")),
                })

        if not min_ns:
            raise ValueError("录包中没有可读取的消息")
        if not self.images and self.debug_images:
            # A debug-image-only bag is still a valid visual replay source.
            self.images = self.debug_images
            self.debug_images = []
        self.bag_start_ns = min_chosen_ns if min_chosen_ns is not None else min_ns
        self.bag_end_ns = max_chosen_ns if max_chosen_ns is not None else max_ns
        self.progress("整理参数与时间基准", 0.48)

    # ---------------------------------------------------------------- transform
    def _rebase(self, rows: list[dict], fields: tuple[str, ...]) -> list[dict]:
        origin = self.bag_start_ns or 0
        out = []
        for row in rows:
            item = dict(row)
            item["t"] = round((row["ns"] - origin) / 1e9, 6)
            item["record_t"] = round((row["record_ns"] - origin) / 1e9, 6)
            header = row.get("header_ns")
            item["header_t"] = round((header - origin) / 1e9, 6) if header else None
            if header:
                item["skew_ms"] = round((header - row["record_ns"]) / 1e6, 2)
            else:
                item["skew_ms"] = None
            out.append(item)
        return out

    def transform(self):
        self.odom.sort(key=lambda row: row["ns"])
        self.cmd.sort(key=lambda row: row["ns"])
        self.follower.sort(key=lambda row: row["ns"])
        self.avoid_cmd.sort(key=lambda row: row["ns"])
        self.detection_cmd.sort(key=lambda row: row["ns"])
        self.stop_cmd.sort(key=lambda row: row["ns"])
        self.start.sort(key=lambda row: row["ns"])
        self.state.sort(key=lambda row: row["ns"])
        self.centroid.sort(key=lambda row: row["ns"])
        self.imu.sort(key=lambda row: row["ns"])
        self.detections.sort(key=lambda row: row["ns"])
        self.logs.sort(key=lambda row: row["ns"])
        self.images.sort(key=lambda row: row["ns"])
        self.debug_images.sort(key=lambda row: row["ns"])

        origin = self.bag_start_ns or 0
        for row in self.odom:
            row["t"] = (row["ns"] - origin) / 1e9
        for collection in (self.cmd, self.follower, self.avoid_cmd, self.detection_cmd,
                           self.stop_cmd, self.start, self.state, self.centroid, self.imu,
                           self.detections, self.logs, self.images, self.debug_images):
            for row in collection:
                row["t"] = (row["ns"] - origin) / 1e9

        self.params = load_all_params(self.source.params_file)
        self.params_subset, self.params_source, self.params_note = _vision_params(self.source.params_file)

    # ------------------------------------------------------------------- series
    def build_series(self) -> dict:
        motion = motion_series(self.odom)
        series: dict = {}
        if motion:
            mapping = {
                "odom_v": ("实际线速度", "m/s", motion["v"]),
                "odom_w": ("实际角速度", "rad/s", motion["w"]),
                "odom_accel": ("纵向加速度", "m/s²", motion["acceleration"]),
                "odom_lat_accel": ("侧向加速度估计", "m/s²", motion["lateral_acceleration"]),
                "odom_heading": ("航向角", "rad", motion["yaw"]),
                "odom_steer_accum": ("累计转向角", "rad", motion["steer_accum"]),
                "odom_distance": ("累计里程", "m", motion["distance"]),
                "odom_curvature": ("曲率估计", "rad/m", motion["curvature"]),
            }
            for key, (label, unit, values) in mapping.items():
                series[key] = _series_entry(list(zip(motion["t"], values)), label, unit,
                                            "recorded" if key in ("odom_v", "odom_w") else "reconstructed",
                                            "/odom")
        for key, rows, label, unit, topic in (
            ("cmd_v", self.cmd, "指令线速度", "m/s", "/cmd_vel"),
            ("cmd_w", self.cmd, "指令角速度", "rad/s", "/cmd_vel"),
            ("follower_v", self.follower, "巡线模块速度", "m/s", "/cmd_vel_follower"),
            ("follower_w", self.follower, "巡线模块角速度", "rad/s", "/cmd_vel_follower"),
            ("avoid_v", self.avoid_cmd, "避障模块速度", "m/s", "/cmd_vel_avoid"),
            ("avoid_w", self.avoid_cmd, "避障模块角速度", "rad/s", "/cmd_vel_avoid"),
            ("detection_v", self.detection_cmd, "数字转向模块速度", "m/s", "/cmd_vel_detection"),
            ("detection_w", self.detection_cmd, "数字转向模块角速度", "rad/s", "/cmd_vel_detection"),
            ("stop_v", self.stop_cmd, "停车模块速度", "m/s", "/cmd_vel_stop"),
        ):
            if rows:
                series[key] = _series_entry([(row["t"], row["v"] if key.endswith("_v") else row["w"]) for row in rows],
                                            label, unit, "recorded", topic)
        if self.centroid:
            series["centroid_x"] = _series_entry([(row["t"], row["x"]) for row in self.centroid],
                                                 "巡线质心 X（归一化）", "", "recorded", "/line_follower/centroid")
            series["centroid_y"] = _series_entry([(row["t"], row["y"]) for row in self.centroid],
                                                 "巡线质心 Y（归一化）", "", "recorded", "/line_follower/centroid")
            series["track_error"] = _series_entry([(row["t"], row["x"] - 0.5) for row in self.centroid],
                                                  "巡线横向误差", "", "reconstructed", "/line_follower/centroid")
        if self.imu:
            series["imu_ax"] = _series_entry([(row["t"], row["ax"]) for row in self.imu],
                                             "IMU 纵向加速度", "m/s²", "recorded", "/imu")
            series["imu_ay"] = _series_entry([(row["t"], row["ay"]) for row in self.imu],
                                             "IMU 横向加速度", "m/s²", "recorded", "/imu")
            series["imu_gz"] = _series_entry([(row["t"], row["gz"]) for row in self.imu],
                                             "IMU 角速度 Z", "rad/s", "recorded", "/imu")
        if self.state:
            series["state"] = {
                "label": "巡线状态", "unit": "", "source": "recorded",
                "topic": "/line_follower/track_state",
                "points": [[round(row["t"], 5), row["value"]] for row in self.state],
            }
        return series

    # ------------------------------------------------------------------- events
    def build_events(self, series: dict, avoid_frames: list[dict]) -> tuple[list[dict], list[dict]]:
        state_times = [row["t"] for row in self.state]
        state_values = [row["value"] for row in self.state]
        log_events = []
        for row in self.logs:
            event = parse_log(row["text"], row["t"], row["name"], row["level"])
            if event:
                log_events.append(event)
        candidates = [
            ("stop", [row["t"] for row in self.stop_cmd], [row["v"] for row in self.stop_cmd], [row["w"] for row in self.stop_cmd]),
            ("detection", [row["t"] for row in self.detection_cmd], [row["v"] for row in self.detection_cmd], [row["w"] for row in self.detection_cmd]),
            ("avoid", [row["t"] for row in self.avoid_cmd], [row["v"] for row in self.avoid_cmd], [row["w"] for row in self.avoid_cmd]),
            ("follower", [row["t"] for row in self.follower], [row["v"] for row in self.follower], [row["w"] for row in self.follower]),
        ]
        mux = mux_ownership(
            [row["t"] for row in self.cmd],
            [row["v"] for row in self.cmd],
            [row["w"] for row in self.cmd],
            {name: (t, v, w) for name, t, v, w in candidates},
        ) if self.cmd else []
        events = merge_events(
            state_events(state_times, state_values),
            signal_events([row["t"] for row in self.start], [row["value"] for row in self.start]),
            log_events,
            mux,
        )
        return events, log_events

    # ------------------------------------------------------------------- braking
    def build_brakes(self) -> list[dict]:
        if not self.stop_cmd or len(self.odom) < 2:
            return []
        motion = motion_series(self.odom)
        return braking_episodes(
            [{"t": row["t"], "v": row["v"]} for row in self.stop_cmd],
            motion["t"], motion["v"], motion["distance"],
        )

    # ------------------------------------------------------------------- frames
    def _sample_images(self) -> list[dict]:
        images = self.images
        if len(images) <= MAX_FRAMES:
            return images
        indices = np.linspace(0, len(images) - 1, MAX_FRAMES).round().astype(int)
        return [images[i] for i in sorted(set(indices))]

    def process_frames(self, cache_dir: Path) -> tuple[list[dict], list[dict], list[dict]]:
        selected = self._sample_images()
        frame_dir = cache_dir / "frames"
        debug_dir = cache_dir / "frames_debug"
        frame_dir.mkdir(parents=True, exist_ok=True)
        if self.debug_images:
            debug_dir.mkdir(parents=True, exist_ok=True)
        frames = []
        vision_frames = []
        finish_frames = []
        vision = Vision(self.params_subset)
        red_history = RedHistory(self.params_subset)
        max_width = 960
        for i, entry in enumerate(selected):
            image = cv2.imdecode(np.frombuffer(entry["jpeg"], np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            h, w = image.shape[:2]
            if w > max_width:
                image = cv2.resize(image, (max_width, round(h * max_width / w)), interpolation=cv2.INTER_AREA)
            filename = f"{i:06d}.jpg"
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if not ok:
                continue
            (frame_dir / filename).write_bytes(encoded.tobytes())
            result = vision.process(image, started=True)
            red_history.update(result, True, result.yellow_detected)
            red = result.red
            closed = result.closed
            rh, rw = closed.shape[:2]
            band = closed[int(rh * 0.55):int(rh * 0.95)]
            active_cols = np.flatnonzero(np.count_nonzero(band, axis=0) >= max(1, int(band.shape[0] * 0.25)))
            road_left = round(float(active_cols[0]) / rw, 4) if active_cols.size else None
            road_right = round(float(active_cols[-1]) / rw, 4) if active_cols.size else None
            vision_frames.append({
                "i": i,
                "t": round(entry["t"], 4),
                "near": None if result.near is None else round(float(result.near), 2),
                "far": None if result.far is None else round(float(result.far), 2),
                "target": None if result.target is None else [round(float(result.target[0]), 1),
                                                              round(float(result.target[1] + result.top), 1)],
                "target_source": result.target_source,
                "error": None if result.error is None else round(float(result.error), 4),
                "near_error": round(float(result.near_error), 4),
                "far_error": round(float(result.far_error), 4),
                "curve_level": round(float(result.curve_level), 4),
                "reverse_curve": bool(result.reverse_curve),
                "road_left": road_left,
                "road_right": road_right,
                "road_width": round(float(road_right - road_left), 4) if road_left is not None and road_right is not None else None,
                "yellow_ratio": None if result.yellow_ratio is None else round(float(result.yellow_ratio), 5),
                "yellow_detected": bool(result.yellow_detected),
                "red": {
                    "kind": red.kind or None,
                    "box": None if red.box is None else [int(v) for v in red.box],
                    "center": None if red.center is None else [round(float(v), 1) for v in red.center],
                    "bottom": None if red.bottom is None else [round(float(v), 1) for v in red.bottom],
                    "side": red.side,
                    "area_ratio": None if red.area_ratio is None else round(float(red.area_ratio), 5),
                    "bottom_ratio": None if red.bottom_ratio is None else round(float(red.bottom_ratio), 4),
                    "in_corridor": red.in_corridor,
                    "risk": None if red.risk is None else round(float(red.risk), 4),
                    "very_close": bool(red.very_close),
                    "status": red.status,
                },
            })
            fm = finish_metrics(image, self.params_subset)
            fm["i"] = i
            fm["t"] = round(entry["t"], 4)
            finish_frames.append(fm)
            frames.append({
                "i": i,
                "t": round(entry["t"], 4),
                "record_t": round((entry["record_ns"] - self.bag_start_ns) / 1e9, 4),
                "header_t": round((entry["header_ns"] - self.bag_start_ns) / 1e9, 4) if entry["header_ns"] else None,
                "skew_ms": round((entry["header_ns"] - entry["record_ns"]) / 1e6, 2) if entry["header_ns"] else None,
                "clock": entry["clock"],
                "file": f"frames/{filename}",
            })
            if i % 50 == 0:
                self.progress(f"视觉重建 {i}/{len(selected)}", 0.55 + 0.35 * i / max(1, len(selected)))
        # Save debug frames if recorded, mapped by nearest time.
        debug_frames = []
        for entry in self.debug_images:
            index = min(range(len(frames)), key=lambda j: abs(frames[j]["t"] - entry["t"])) if frames else None
            if index is None or abs(frames[index]["t"] - entry["t"]) > 0.2:
                continue
            image = cv2.imdecode(np.frombuffer(entry["jpeg"], np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            h, w = image.shape[:2]
            if w > 1280:
                image = cv2.resize(image, (1280, round(h * 1280 / w)), interpolation=cv2.INTER_AREA)
            filename = f"{index:06d}.jpg"
            ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if ok:
                (debug_dir / filename).write_bytes(encoded.tobytes())
                debug_frames.append({"i": index, "file": f"frames_debug/{filename}"})
        (cache_dir / "debug_frames.json").write_text(json.dumps(debug_frames), encoding="utf-8")
        return frames, vision_frames, finish_frames

    # --------------------------------------------------------------------- yolo
    def build_yolo(self) -> dict:
        if not self.detections:
            return {
                "available": False,
                "reason": "录包未包含 /hobot_dnn_detection（ai_msgs/PerceptionTargets）。",
                "limitations": [
                    "NMS 前候选、控制器内部轨迹与投票不可从已有录包恢复。",
                    "没有检测话题时，数字识别与决策模块只能显示为不可用。",
                ],
                "detections": [],
                "tracks": [],
                "decisions": [],
            }
        detections = [{"t": round(row["t"], 4), "fps": row["fps"], "items": row["items"]}
                      for row in self.detections]
        tracks: list[dict] = []
        for frame in detections:
            for item in frame["items"]:
                best = None
                best_dist = 1e9
                for track in tracks:
                    if frame["t"] - track["last_t"] > 0.55:
                        continue
                    distance = math.hypot(item["cx"] - track["last_cx"], item["cy"] - track["last_cy"])
                    if distance < 0.14 and distance < best_dist:
                        best, best_dist = track, distance
                if best is None:
                    best = {
                        "id": f"trk-{len(tracks)+1:03d}", "first_t": frame["t"], "last_t": frame["t"],
                        "last_cx": item["cx"], "last_cy": item["cy"], "observations": [],
                    }
                    tracks.append(best)
                best["last_t"] = frame["t"]
                best["last_cx"] = item["cx"]
                best["last_cy"] = item["cy"]
                best["observations"].append({
                    "t": frame["t"], "label": item["label"], "digit": item["digit"],
                    "confidence": item["confidence"], "cx": item["cx"], "cy": item["cy"],
                    "w": item["w"], "h": item["h"],
                })
        for track in tracks:
            labels = Counter(obs["label"] for obs in track["observations"])
            track["label_counts"] = dict(labels)
            track["label_changes"] = sum(
                1 for a, b in zip(track["observations"], track["observations"][1:])
                if a["label"] != b["label"]
            )
            # Inferred sliding consensus; not the controller's internal voting.
            consensus = []
            observations = track["observations"]
            for i, obs in enumerate(observations):
                window = [o for o in observations[:i + 1] if obs["t"] - o["t"] <= 0.6]
                counts = Counter(o["label"] for o in window)
                winner, count = counts.most_common(1)[0]
                consensus.append({
                    "t": obs["t"], "winner": winner, "share": round(count / len(window), 3),
                    "count": len(window),
                })
            track["consensus"] = consensus[-200:]
        decisions = [event for event in self.build_log_events_only()
                     if event.get("kind", "").startswith("digit")]
        digit_confidences = [item["confidence"] for frame in detections for item in frame["items"]
                             if item.get("digit") is not None]
        return {
            "available": True,
            "detections": detections,
            "tracks": tracks,
            "decisions": decisions,
            "stats": {
                "messages": len(detections),
                "observations": sum(len(frame["items"]) for frame in detections),
                "digit_observations": len(digit_confidences),
                "mean_confidence": round(float(np.mean(digit_confidences)), 3) if digit_confidences else None,
                "tracks": len(tracks),
                "decisions": len(decisions),
            },
            "limitations": [
                "检测结果来自 /hobot_dnn_detection 的 PerceptionTargets 录制值。",
                "多帧关联与滑动共识为离线推断，控制器内部 track/vote 状态不可恢复。",
                "NMS 前候选、被拒绝候选内部轨迹标为不可用。",
                "控制器决策以 [digit turn]/[digit skip] 日志为准，与检测结果分开展示。",
            ],
        }

    def build_log_events_only(self) -> list[dict]:
        out = []
        for row in self.logs:
            event = parse_log(row["text"], row["t"], row["name"], row["level"])
            if event:
                out.append(event)
        return out

    # ------------------------------------------------------------------- avoid
    def build_avoid(self, vision_frames: list[dict]) -> dict:
        if not vision_frames:
            return {"available": False, "reason": "没有可用于红障重建的图像帧。",
                    "frames": [], "episodes": [], "limitations": []}
        frames = []
        for row in vision_frames:
            red = row["red"]
            kind = red.get("kind")
            risk = red.get("risk")
            repulsion = None
            node_params = self.params.get("line_follower_node", {})
            if risk is not None:
                gain = float(node_params.get("red_repulsion_gain", self.params_subset.get("red_repulsion_gain", 1.5)))
                soft = float(node_params.get("red_soft_yaw", self.params_subset.get("red_soft_yaw", 0.24)))
                repulsion = round(soft * (1.0 + gain * float(risk)), 4)
            frames.append({
                "t": row["t"], "i": row["i"], "kind": kind,
                "side": red.get("side"), "area_ratio": red.get("area_ratio"),
                "bottom_ratio": red.get("bottom_ratio"), "in_corridor": red.get("in_corridor"),
                "road_left": row.get("road_left"), "road_right": row.get("road_right"),
                "road_width": row.get("road_width"),
                "risk": risk, "very_close": red.get("very_close"),
                "repulsion_estimate": repulsion,
                "status": red.get("status"),
            })
        # Episodes: continuous red presence with <=0.35s gap.
        episodes = []
        current = []
        for row in frames:
            if not row["kind"]:
                if current:
                    episodes.append(current)
                    current = []
                continue
            if current and row["t"] - current[-1]["t"] > 0.35:
                episodes.append(current)
                current = []
            current.append(row)
        if current:
            episodes.append(current)

        # Attach command data around each episode.
        avoid_t = [row["t"] for row in self.avoid_cmd]
        avoid_w = [row["w"] for row in self.avoid_cmd]
        avoid_v = [row["v"] for row in self.avoid_cmd]
        speed_t = [row["t"] for row in self.odom]
        speed_v = [row["v"] for row in self.odom]
        summaries = []
        for index, rows in enumerate(episodes):
            start, end = rows[0]["t"], rows[-1]["t"]
            sides = [row["side"] for row in rows if row.get("side") is not None]
            direction = "left" if sides and sum(sides) < 0 else ("right" if sides else "unknown")
            yaw_values = [abs(w) for t, w in zip(avoid_t, avoid_w) if start <= t <= end + 0.2]
            speed_values = [abs(v) for t, v in zip(speed_t, speed_v) if start <= t <= end + 0.2]
            flips = sum(1 for a, b in zip(sides, sides[1:]) if a != b)
            summaries.append({
                "id": f"avoid-{index+1}",
                "start": round(start, 3), "end": round(end, 3),
                "duration": round(end - start, 3),
                "direction": direction,
                "kind": Counter(row["kind"] for row in rows).most_common(1)[0][0],
                "max_area_ratio": round(max((row["area_ratio"] or 0) for row in rows), 5),
                "max_bottom_ratio": round(max((row["bottom_ratio"] or 0) for row in rows), 4),
                "max_risk": round(max((row["risk"] or 0) for row in rows), 4),
                "max_abs_yaw": round(max(yaw_values), 3) if yaw_values else None,
                "min_speed": round(min(speed_values), 3) if speed_values else None,
                "direction_flips": flips,
                "direction_latched": flips == 0,
                "source": "reconstructed",
            })
        return {
            "available": True,
            "frames": frames,
            "episodes": summaries,
            "params": {
                "red_soft_yaw": self.params.get("line_follower_node", {}).get("red_soft_yaw", self.params_subset.get("red_soft_yaw")),
                "red_repulsion_gain": self.params.get("line_follower_node", {}).get("red_repulsion_gain", self.params_subset.get("red_repulsion_gain")),
                "red_near_ratio": self.params_subset.get("red_near_ratio"),
                "red_very_close_ratio": self.params_subset.get("red_very_close_ratio"),
                "red_corridor_half_width_ratio": self.params_subset.get("red_corridor_half_width_ratio"),
                "red_avoid_max_yaw_rate": self.params.get("line_follower_node", {}).get(
                    "red_avoid_max_yaw_rate", self.params_subset.get("red_avoid_max_yaw_rate")),
            },
            "limitations": [
                "红障 Mask、轮廓、接触点与风险由离线视觉流水线重建，不是车端内部变量。",
                "排斥力为基于风险与实际参数的估算，边界保护与角速度限幅以录制 /cmd_vel_avoid 为准。",
                "当前录包没有地面标定/Homography，无法给出米制安全余量与碰撞概率。",
                "疑似碰撞风险仅为画面几何推断，未确认实际碰撞。",
            ],
        }

    # ----------------------------------------------------------------- manifest
    def build_topics(self, frames: list[dict]) -> list[dict]:
        origin = self.bag_start_ns or 0
        duration = max(0.001, (self.bag_end_ns - origin) / 1e9) if getattr(self, "bag_end_ns", None) else 0.001
        image_stat = None
        if self.images:
            times = [round(row["t"], 6) for row in self.images]
            gaps = [round((b - a) * 1000, 2) for a, b in zip(times, times[1:])]
            image_stat = {
                "name": "/image_raw",
                "count": len(frames),
                "fps": round((len(times) - 1) / max(1e-6, times[-1] - times[0]), 2) if len(times) > 1 else 0.0,
                "max_gap_ms": max(gaps) if gaps else 0.0,
                "gaps_ms": gaps,
            }
        rows = []
        for row in self.topic_catalog:
            name = row["name"]
            item = dict(row)
            item["fps"] = round(row["count"] / duration, 2) if duration > 0 and row["count"] else 0.0
            item["source"] = "recorded"
            if name in self.decode_errors:
                item["decode_errors"] = int(self.decode_errors[name])
                item["status"] = "decode_error" if self.decode_errors[name] else "ok"
            else:
                item["decode_errors"] = 0
                item["status"] = "ok" if row["count"] else "empty"
            if image_stat and name in ("/image_raw", "/image_raw/compressed", "/camera/image_raw",
                                       "/camera/image_raw/compressed") and frames:
                item.update(image_stat)
                item["name"] = name
            rows.append(item)
        return rows

    def availability(self, frames: list[dict], yolo: dict, avoid: dict) -> dict:
        def entry(state: str, source: str = "", note: str = ""):
            return {"state": state, "source": source, "note": note}

        av = {
            "image": entry("recorded", self.actual_image_topic, f"{len(frames)} 帧已提取") if frames else entry("unavailable", "", "录包没有图像话题"),
            "odom": entry("recorded", "/odom", f"{len(self.odom)} 样本") if self.odom else entry("unavailable", "", "缺 /odom"),
            "cmd_vel": entry("recorded", "/cmd_vel", f"{len(self.cmd)} 样本") if self.cmd else entry("unavailable", "", "缺 /cmd_vel"),
            "yolo": entry("recorded", "/hobot_dnn_detection", "PerceptionTargets") if yolo.get("available") else entry("unavailable", "", yolo.get("reason", "")),
            "avoid_cmd": entry("recorded", "/cmd_vel_avoid", f"{len(self.avoid_cmd)} 样本") if self.avoid_cmd else entry("unavailable", "", "缺 /cmd_vel_avoid（避让行为模块不可分离）"),
            "detection_cmd": entry("recorded", "/cmd_vel_detection", f"{len(self.detection_cmd)} 样本") if self.detection_cmd else entry("unavailable", "", "缺 /cmd_vel_detection"),
            "stop_cmd": entry("recorded", "/cmd_vel_stop", f"{len(self.stop_cmd)} 样本") if self.stop_cmd else entry("unavailable", "", "缺 /cmd_vel_stop"),
            "follower_cmd": entry("recorded", "/cmd_vel_follower", f"{len(self.follower)} 样本") if self.follower else entry("unavailable", "", "缺 /cmd_vel_follower"),
            "imu": entry("recorded", "/imu", f"{len(self.imu)} 样本") if self.imu else entry("unavailable", "", "缺 /imu"),
            "logs": entry("recorded", "/rosout", f"{len(self.logs)} 条") if self.logs else entry("unavailable", "", "缺 /rosout"),
            "tf": entry("recorded", "/tf", "已录制；本版本不渲染 TF 树") if any(t["name"] in ("/tf", "/tf_static") for t in self.topic_catalog) else entry("unavailable", "", "缺 /tf"),
            "params": entry(self.params_source, str(self.source.params_file or ""), self.params_note),
            "vision": entry("reconstructed", "Vision pipeline", "离线重建视觉处理，不是车端内部变量"),
            "avoid": entry("reconstructed", "/image_raw", "红障几何由离线视觉重建") if avoid.get("available") else entry("unavailable", "", avoid.get("reason", "")),
        }
        return av

    # ---------------------------------------------------------------------- run
    def build(self) -> BuildResult:
        run_id = hashlib.sha1(
            f"{self.source.root}:{self.source.fingerprint}:v3".encode()
        ).hexdigest()[:12]
        cache_dir = self.cache_root / f"{run_id}-{self.source.name[:40]}"
        if cache_dir.exists():
            shutil.rmtree(cache_dir)
        cache_dir.mkdir(parents=True, exist_ok=True)
        self.read()
        self.transform()
        self.progress("计算运动学序列", 0.50)
        series = self.build_series()
        frames, vision_frames, finish_frames = self.process_frames(cache_dir)
        self.progress("分析事件与异常", 0.92)
        events, log_events = self.build_events(series, vision_frames)
        brakes = self.build_brakes()
        yolo = self.build_yolo()
        avoid = self.build_avoid(vision_frames)
        topics = self.build_topics(frames)
        # Anomaly context.
        ctx = {
            "series": series,
            "events": events,
            "odom": self.odom,
            "params": self.params_subset | {
                key: value for key, value in self.params.get("line_follower_node", {}).items()
                if key in ("enable_tjunction_merge", "tjunction_arm_yellow_count")
            },
            "topics": topics,
            "avoid_frames": avoid.get("frames", []),
            "detections": yolo.get("detections", []),
            "brakes": brakes,
        }
        from .anomaly import detect
        anomalies = detect(ctx)

        motion = motion_series(self.odom)
        trajectory_points = []
        if motion:
            for i, t in enumerate(motion["t"]):
                trajectory_points.append([
                    round(t, 4), round(motion["x"][i], 4), round(motion["y"][i], 4),
                    round(motion["yaw"][i], 5), round(motion["v"][i], 4),
                    round(motion["distance"][i], 4), round(motion["w"][i], 5),
                ])
        finish = {
            "detected_events": [e for e in events if e["kind"] == "end_detected"],
            "frames": [f for f in finish_frames if f.get("available") and
                       (f.get("detected") or (f.get("black_bar_coverage") or 0) > 0.30)][-80:],
            "source": "reconstructed",
            "note": "END 指标来自离线视觉重建；车端最终状态以 /rosout 确认日志为准。",
        }
        summary = summarize(series, self.odom, events)
        summary["completed"] = bool(finish["detected_events"]) or (
            self.params.get("line_follower_node", {}).get("enable_visual_finish_stop", True) is False
            and summary.get("duration", 0) > 0
        )
        summary["completion_basis"] = (
            "recorded END log" if finish["detected_events"] else
            "未记录 END 确认；完赛状态未知"
        )
        map_name = str(self.source.run_meta.get("map") or "")
        if not map_name:
            lower = self.source.name.lower()
            map_name = "fork" if "fork" in lower else ("ring" if "ring" in lower else "")
        synthetic = (
            str(self.source.run_meta.get("hostname", "")).lower() == "synthetic"
            or "SYNTHETIC" in str(self.source.run_meta.get("note", "")).upper()
        )
        capture = self.source.run_meta.get("studio_capture")
        bundle = {
            "id": run_id,
            "name": f"{self.source.name}（遥测）" if capture == "telemetry" else self.source.name,
            "capture": capture,
            "source": "synthetic" if synthetic else "recorded",
            "bag_path": str(self.source.root),
            "storage": self.source.storage,
            "size_mb": round(self.source.size_bytes / (1024 * 1024), 2),
            "created_at": datetime.now(timezone.utc).isoformat(),
            "duration": round((self.bag_end_ns - self.bag_start_ns) / 1e9, 3),
            "map": map_name,
            "tag": self.source.run_meta.get("tag", ""),
            "note": self.source.run_meta.get("note", ""),
            "git_commit": self.source.run_meta.get("git_commit", ""),
            "model": {
                "name": self.source.run_meta.get("yolo_model_basename", ""),
                "md5": self.source.run_meta.get("yolo_model_md5", ""),
                "size_bytes": self.source.run_meta.get("yolo_model_size_bytes", 0),
            },
            "params_file": str(self.source.params_file or ""),
            "params_source": self.params_source,
            "params_note": self.params_note,
            "topic_count": len(topics),
            "message_count": sum(row["count"] for row in topics),
            "decode_errors": dict(self.decode_errors),
            "topics": topics,
            "availability": self.availability(frames, yolo, avoid),
            "frames": frames,
            "vision": vision_frames,
            "frame_source": self.actual_image_topic,
            "series": series,
            "summary": summary,
            "params": self.params,
            "trajectory": {"points": trajectory_points, "curve_segments": curvature_segments(self.odom)},
            "braking": brakes,
            "finish": finish,
            "events": events,
            "anomalies": anomalies,
            "log_count": len(self.logs),
            "limitations": [
                "所有指标均为离线分析；视觉处理按随包参数重建，不读取车端内部变量。",
                "时间轴优先使用消息 header 时间；header 缺失或跨时钟域时回退到 Bag 记录时间。",
                "红障碰撞与压线为风险推断，不代表实际发生次数。",
            ],
        }
        (cache_dir / "bundle.json").write_text(
            json.dumps(bundle, ensure_ascii=False, default=_json_default), encoding="utf-8")
        (cache_dir / "yolo.json").write_text(
            json.dumps(yolo, ensure_ascii=False, default=_json_default), encoding="utf-8")
        (cache_dir / "avoid.json").write_text(
            json.dumps(avoid, ensure_ascii=False, default=_json_default), encoding="utf-8")
        (cache_dir / "logs.json").write_text(
            json.dumps([{"t": round(row["t"], 4), "name": row["name"], "level": row["level"],
                         "text": row["text"]} for row in self.logs],
                       ensure_ascii=False), encoding="utf-8")
        self.progress("完成", 1.0)
        return BuildResult(run_id=run_id, cache_dir=cache_dir, bundle=bundle)


def build_cache(path: Path, cache_root: Path,
                progress: Optional[Callable[[str, float], None]] = None) -> BuildResult:
    source = resolve_bag(path)
    return CacheBuilder(source, cache_root, progress).build()
