"""Pure metric calculations used by the studio cache builder and tests.

All functions take plain Python/NumPy data so they can be exercised without a
running ROS environment or a web server.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Iterable, Optional, Sequence

import cv2
import numpy as np


def quaternion_yaw(q) -> float:
    """Yaw from a geometry_msgs Quaternion (x, y, z, w)."""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(value: float) -> float:
    while value > math.pi:
        value -= 2.0 * math.pi
    while value < -math.pi:
        value += 2.0 * math.pi
    return value


def nearest_index(times: Sequence[float], target: float, max_age: Optional[float] = None) -> Optional[int]:
    """Index of the latest sample at or before ``target`` (binary search)."""
    if not times:
        return None
    lo, hi = 0, len(times) - 1
    if target < times[0]:
        return None
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if times[mid] <= target:
            lo = mid
        else:
            hi = mid - 1
    if max_age is not None and target - times[lo] > max_age:
        return None
    return lo


def latest_value(times: Sequence[float], values: Sequence[float], target: float,
                 max_age: Optional[float] = None) -> tuple[Optional[float], Optional[float]]:
    index = nearest_index(times, target, max_age)
    if index is None:
        return None, None
    return float(values[index]), float(target - times[index])


def downsample_minmax(points: Sequence[Sequence[float]], max_points: int = 4000) -> list[list[float]]:
    """Downsample [t, value] pairs while preserving each bucket's min/max."""
    count = len(points)
    if count <= max_points or max_points < 4:
        return [list(map(float, p)) for p in points]
    buckets = max(1, max_points // 2)
    width = count / buckets
    out: list[list[float]] = []
    for i in range(buckets):
        start = int(i * width)
        end = min(count, int((i + 1) * width))
        if start >= end:
            continue
        chunk = points[start:end]
        if len(chunk) == 1:
            out.append(list(map(float, chunk[0])))
            continue
        values = [float(p[1]) for p in chunk]
        min_index = min(range(len(chunk)), key=lambda j: values[j])
        max_index = max(range(len(chunk)), key=lambda j: values[j])
        pair = sorted((min_index, max_index))
        for index in pair:
            out.append([float(chunk[index][0]), float(chunk[index][1])])
    # Always retain the final point.
    if out and out[-1][0] < float(points[-1][0]):
        out.append(list(map(float, points[-1])))
    return out


def intervals(times: Sequence[float], values: Sequence[str], gap: float = 0.4) -> list[dict]:
    """Collapse a discrete sampled signal into value intervals."""
    result: list[dict] = []
    if not times:
        return result
    start = times[0]
    current = values[0]
    previous = times[0]
    for t, value in zip(times[1:], values[1:]):
        if value != current or t - previous > gap:
            result.append({"start": float(start), "end": float(previous), "value": current})
            start = t
            current = value
        previous = t
    result.append({"start": float(start), "end": float(previous), "value": current})
    return result


def _derive_series(times: Sequence[float], values: Sequence[float]) -> list[float]:
    """Finite-difference derivative with a light 3-point smoothing."""
    n = len(values)
    if n < 2:
        return [0.0] * n
    raw = []
    for i in range(n):
        if i == 0:
            dt = times[1] - times[0]
            raw.append((values[1] - values[0]) / dt if dt > 1e-6 else 0.0)
        elif i == n - 1:
            dt = times[-1] - times[-2]
            raw.append((values[-1] - values[-2]) / dt if dt > 1e-6 else 0.0)
        else:
            dt = times[i + 1] - times[i - 1]
            raw.append((values[i + 1] - values[i - 1]) / dt if dt > 1e-6 else 0.0)
    return [float(np.clip(raw[i], -50, 50)) for i in range(n)]


def motion_series(odom: list[dict]) -> dict:
    """Derive motion quantities from recorded Odometry samples.

    ``odom`` rows contain ``t, x, y, yaw, v, w``; x/y are in the odometry frame.
    """
    if not odom:
        return {}
    t = [float(row["t"]) for row in odom]
    x = [float(row["x"]) for row in odom]
    y = [float(row["y"]) for row in odom]
    yaw = [float(row["yaw"]) for row in odom]
    v = [float(row["v"]) for row in odom]
    w = [float(row["w"]) for row in odom]
    v_abs = [abs(value) for value in v]

    dist = [0.0]
    forward = [0.0]
    for i in range(1, len(t)):
        dx, dy = x[i] - x[i - 1], y[i] - y[i - 1]
        step = math.hypot(dx, dy)
        dist.append(dist[-1] + step)
        forward.append(forward[-1] + (step if v[i] >= -0.02 else -step))

    heading_change = [0.0]
    for i in range(1, len(yaw)):
        heading_change.append(heading_change[-1] + wrap_angle(yaw[i] - yaw[i - 1]))

    steer_accum = [0.0]
    for i in range(1, len(t)):
        steer_accum.append(steer_accum[-1] + abs(w[i]) * max(0.0, t[i] - t[i - 1]))

    acceleration = _derive_series(t, v)
    lateral = [v_abs[i] * abs(w[i]) for i in range(len(t))]
    kappa = [(w[i] / max(0.08, v_abs[i])) if v_abs[i] > 0.05 else 0.0
             for i in range(len(t))]

    return {
        "t": t,
        "x": x,
        "y": y,
        "yaw": yaw,
        "v": v,
        "w": w,
        "distance": dist,
        "forward_distance": forward,
        "heading_change": heading_change,
        "steer_accum": steer_accum,
        "acceleration": acceleration,
        "lateral_acceleration": lateral,
        "curvature": kappa,
    }


def curvature_segments(odom: list[dict], min_duration: float = 0.45,
                       threshold: float = 0.18, merge_gap: float = 0.35) -> list[dict]:
    """Split the recorded path into gentle/sharp curve candidates from yaw rate.

    This is a *reconstructed analysis* over recorded odometry, not a controller
    decision.  Sharpness uses both peak curvature and net heading change.
    """
    if len(odom) < 3:
        return []
    t = np.array([row["t"] for row in odom], dtype=float)
    yaw = np.array([row["yaw"] for row in odom], dtype=float)
    v = np.array([abs(row["v"]) for row in odom], dtype=float)
    w = np.array([row["w"] for row in odom], dtype=float)
    kappa = np.where(v > 0.05, np.abs(w) / np.maximum(0.08, v), 0.0)
    hot = kappa >= threshold
    segments: list[dict] = []
    start = None
    last_hot = None
    for i, flag in enumerate(hot):
        if flag:
            if start is None:
                start = i
            elif last_hot is not None and t[i] - t[last_hot] > merge_gap:
                if t[last_hot] - t[start] >= min_duration:
                    segments.append((start, last_hot))
                start = i
            last_hot = i
    if start is not None and last_hot is not None and t[last_hot] - t[start] >= min_duration:
        segments.append((start, last_hot))

    result = []
    for start, end in segments:
        segment_yaw = yaw[start:end + 1]
        net = wrap_angle(segment_yaw[-1] - segment_yaw[0])
        abs_turn = float(np.sum(np.abs(np.diff(segment_yaw))))
        distance = float(odom[end].get("distance", 0) - odom[start].get("distance", 0))
        peak = float(np.max(kappa[start:end + 1]))
        mean = float(np.mean(kappa[start:end + 1]))
        duration = float(t[end] - t[start])
        kind = "sharp" if (peak >= 0.60 or abs(net) >= math.radians(55)) else "gentle"
        result.append(
            {
                "start": float(t[start]),
                "end": float(t[end]),
                "duration": round(duration, 3),
                "net_heading_deg": round(math.degrees(net), 2),
                "absolute_turn_deg": round(math.degrees(abs_turn), 2),
                "distance_m": round(distance, 3),
                "mean_curvature": round(mean, 4),
                "peak_curvature": round(peak, 4),
                "kind": kind,
                "source": "reconstructed",
            }
        )
    return result


def window_analysis(odom: list[dict], start: float, end: float) -> dict:
    """Metrics for an arbitrary user-selected time window."""
    rows = [row for row in odom if start <= row["t"] <= end]
    if len(rows) < 2:
        return {"available": False, "reason": "选定区间内 Odom 样本不足"}
    t = np.array([row["t"] for row in rows], dtype=float)
    yaw = np.array([row["yaw"] for row in rows], dtype=float)
    v = np.array([abs(row["v"]) for row in rows], dtype=float)
    w = np.array([row["w"] for row in rows], dtype=float)
    kappa = np.where(v > 0.05, np.abs(w) / np.maximum(0.08, v), 0.0)
    net = wrap_angle(float(yaw[-1] - yaw[0]))
    abs_turn = float(np.sum(np.abs(np.diff(yaw))))
    distance = float(rows[-1].get("distance", 0) - rows[0].get("distance", 0))
    return {
        "available": True,
        "start": round(float(t[0]), 3),
        "end": round(float(t[-1]), 3),
        "duration": round(float(t[-1] - t[0]), 3),
        "net_heading_deg": round(math.degrees(net), 2),
        "absolute_turn_deg": round(math.degrees(abs_turn), 2),
        "distance_m": round(distance, 3),
        "mean_curvature": round(float(np.mean(kappa)), 4),
        "peak_curvature": round(float(np.max(kappa)), 4),
        "mean_speed": round(float(np.mean(v)), 3),
        "peak_speed": round(float(np.max(v)), 3),
        "source": "reconstructed",
    }


def integral_distance(times: Sequence[float], speeds: Sequence[float]) -> float:
    if len(times) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(times)):
        total += 0.5 * (speeds[i] + speeds[i - 1]) * max(0.0, times[i] - times[i - 1])
    return total


@dataclass
class BrakeEpisode:
    start: float
    end: float
    command_t: Optional[float]
    stop_t: Optional[float]
    duration: Optional[float]
    coast_m: Optional[float]
    forward_m: Optional[float]
    min_speed: Optional[float]
    status: str


def braking_episodes(stop: list[dict], odom_t: Sequence[float], odom_v: Sequence[float],
                     odom_dist: Sequence[float], max_gap: float = 0.30,
                     stop_speed: float = 0.03, dwell: float = 0.20) -> list[dict]:
    """Analyze yellow-stop command episodes against recorded odometry.

    ``stop`` rows contain ``t, v`` from /cmd_vel_stop.  Returns a record per
    contiguous stop publication.  Metrics are estimates integrated from Odom.
    """
    if not stop:
        return []
    ordered = sorted(stop, key=lambda row: row["t"])
    episodes: list[list[dict]] = []
    current = [ordered[0]]
    for row in ordered[1:]:
        if row["t"] - current[-1]["t"] > max_gap:
            episodes.append(current)
            current = []
        current.append(row)
    episodes.append(current)

    results = []
    for rows in episodes:
        start = rows[0]["t"]
        end = rows[-1]["t"]
        min_speed = min(row["v"] for row in rows)
        command_t = None
        previous = None
        for row in rows:
            if previous is not None and previous["v"] > stop_speed >= row["v"]:
                command_t = row["t"]
                break
            if previous is None and row["v"] <= stop_speed:
                command_t = row["t"]
                break
            previous = row
        if command_t is None:
            command_t = start
        stop_t = None
        coast = None
        forward = None
        status = "no_odom_window"
        if len(odom_t) >= 2:
            i0 = nearest_index(odom_t, command_t)
            if i0 is not None:
                # Trim the integration start exactly at the command time.
                samples = []
                for i in range(i0, len(odom_t)):
                    if odom_t[i] > max(end + 1.2, command_t + 2.0):
                        break
                    samples.append(i)
                if samples:
                    base_dist = odom_dist[samples[0]]
                    minimum = odom_v[samples[0]]
                    first_low = None
                    for i in samples:
                        t = odom_t[i]
                        minimum = min(minimum, odom_v[i])
                        if abs(odom_v[i]) <= stop_speed and t >= command_t:
                            if first_low is None:
                                first_low = t
                            if t - first_low >= dwell:
                                stop_t = first_low
                                coast = float(odom_dist[i] - base_dist)
                                forward = coast
                                status = "odom_stop_estimate"
                                break
                        else:
                            first_low = None
                    if status != "odom_stop_estimate":
                        status = "no_sustained_stop"
                    results.append(
                        brake_record(start, end, command_t, stop_t, coast, forward,
                                     minimum if samples else None, status)
                    )
                    continue
        results.append(brake_record(start, end, command_t, stop_t, coast, forward, None, status))
    return results


def brake_record(start, end, command_t, stop_t, coast, forward, minimum, status) -> dict:
    duration = (stop_t - command_t) if stop_t is not None and command_t is not None else None
    return {
        "start": round(float(start), 3),
        "end": round(float(end), 3),
        "command_t": round(float(command_t), 3) if command_t is not None else None,
        "stop_t": round(float(stop_t), 3) if stop_t is not None else None,
        "brake_duration": round(float(duration), 3) if duration is not None else None,
        "coast_m": round(float(coast), 3) if coast is not None else None,
        "forward_m": round(float(forward), 3) if forward is not None else None,
        "min_speed": round(float(minimum), 4) if minimum is not None else None,
        "status": status,
        "source": "reconstructed",
    }


def finish_metrics(bgr, params) -> dict:
    """Reconstruct the two-layer END detector fields from a BGR image.

    Mirrors ``LineFollowerNode::process_image`` (finish section) but is clearly
    an offline reconstruction.  Returns raw metrics, not a controller action.
    """
    if bgr is None or bgr.size == 0:
        return {"available": False}
    height, width = bgr.shape[:2]
    if height <= 40 or width <= 40:
        return {"available": False}
    fy0 = int(np.clip(int(height * 0.38), 0, height - 2))
    fx0 = int(np.clip(int(width * 0.22), 0, width - 2))
    fx1 = int(np.clip(int(width * 0.78), fx0 + 1, width))
    cw = fx1 - fx0
    fh = height - fy0
    if cw < 2 or fh < 2:
        return {"available": False}
    crop = bgr[fy0:fy0 + fh, fx0:fx0 + cw]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    f_yel = cv2.inRange(hsv, (params["yellow_h_low"], params["yellow_s_min"], params["yellow_v_min"]),
                        (params["yellow_h_high"], 255, 255))
    f_blk = cv2.inRange(hsv, (0, 0, 0), (180, 95, 110))
    f_blu = cv2.inRange(hsv, (90, 65, 45), (135, 255, 255))
    f_wht = cv2.inRange(hsv, (0, 0, 100), (180, 55, 255))

    yel_s0 = int(np.clip(int(height * 0.42) - fy0, 0, fh - 1))
    yel_s1 = int(np.clip(int(height * 0.98) - fy0, yel_s0 + 1, fh))
    yel_min_cols = max(1, int(cw * 0.25))
    y_yel_top = -1
    for y in range(yel_s0, yel_s1):
        if cv2.countNonZero(f_yel[y]) >= yel_min_cols:
            y_yel_top = y
            break

    if y_yel_top >= 0:
        b_s0 = max(int(height * 0.45) - fy0, y_yel_top - 85)
        b_s1 = max(b_s0 + 1, y_yel_top - 1)
    else:
        b_s0 = int(np.clip(int(height * 0.65) - fy0, 0, fh - 1))
        b_s1 = fh
    b_s0 = int(np.clip(b_s0, 0, fh - 1))
    b_s1 = int(np.clip(b_s1, b_s0 + 1, fh))

    blk_hits = 0
    y_blk_top = -1
    max_blk_cov = 0.0
    for y in range(b_s0, b_s1):
        cov = cv2.countNonZero(f_blk[y]) / float(cw)
        max_blk_cov = max(max_blk_cov, cov)
        if cov >= params.get("finish_black_bar_min_cov", 0.52):
            if y_blk_top < 0:
                y_blk_top = y
            blk_hits += 1

    blue_ratio = 0.0
    blobs = 0
    transitions = 0
    detected = False
    min_e1 = max(4, int(height * 0.42) - fy0)
    if blk_hits >= 2 and y_blk_top - 2 > min_e1:
        e1 = y_blk_top - 2
        y_lim = max(0, e1 - 140)
        e0 = e1
        miss = 0
        for y in range(e1 - 1, y_lim - 1, -1):
            bcov = cv2.countNonZero(f_blu[y]) / float(cw)
            if bcov >= 0.35:
                e0 = y
                miss = 0
            else:
                miss += 1
                if miss >= 3:
                    break
        eh = e1 - e0
        if eh >= 12:
            eblu = f_blu[e0:e1]
            ewht = f_wht[e0:e1]
            band_area = max(1.0, float(eh * cw))
            blue_ratio = cv2.countNonZero(eblu) / band_area
            white_ratio = cv2.countNonZero(ewht) / band_area
            if blue_ratio >= params.get("finish_end_blue_min_ratio", 0.45) and white_ratio <= 0.45:
                num, labels, stats, _ = cv2.connectedComponentsWithStats(ewht, 8)
                min_bh = max(4, int(eh * 0.14))
                for k in range(1, num):
                    bx, by, bw, bh, area = stats[k]
                    if area < 20 or area > 0.35 * band_area:
                        continue
                    if bw > 0.45 * cw or bh < min_bh:
                        continue
                    px0, py0 = max(0, bx - 6), max(0, by - 4)
                    px1, py1 = min(cw, bx + bw + 6), min(eh, by + bh + 4)
                    ring = eblu[py0:py1, px0:px1]
                    ring_denom = max(1.0, float(ring.size) - float(area))
                    if cv2.countNonZero(ring) / ring_denom >= 0.35:
                        blobs += 1
                r0 = max(0, int(eh * 0.15))
                r1 = min(eh, int(eh * 0.85))
                for r in range(r0, r1):
                    row = ewht[r]
                    transitions = max(transitions, int(np.count_nonzero(row[1:] != row[:-1])))
                detected = (blobs >= params.get("finish_end_min_blobs", 2) and
                            transitions >= params.get("finish_end_min_transitions", 6))
    return {
        "available": True,
        "black_bar_coverage": round(float(max_blk_cov), 4),
        "black_bar_rows": int(blk_hits),
        "end_blue_ratio": round(float(blue_ratio), 4),
        "end_white_blobs": int(blobs),
        "end_white_transitions": int(transitions),
        "detected": bool(detected),
        "source": "reconstructed",
    }


def summarize(series: dict, odom: list[dict], events: list[dict]) -> dict:
    """Top-line run metrics shown in the header."""
    duration = 0.0
    if odom:
        duration = max(row["t"] for row in odom) - min(row["t"] for row in odom)
    speeds = [abs(row["v"]) for row in odom if abs(row["v"]) > 0.05]
    yaws = [abs(row["w"]) for row in odom]
    distance_points = series.get("odom_distance", {}).get("points", [])
    distance = distance_points[-1][1] if distance_points else 0.0
    start_times = [event.get("t", 0) for event in events if event.get("kind") == "start"]
    first_start = min(start_times) if start_times else 0.0
    lost = sum(1 for event in events
               if event.get("kind") == "state" and event.get("value") == "lost"
               and event.get("t", 0) >= first_start - 0.05)
    return {
        "duration": round(duration, 3),
        "distance_m": round(float(distance), 3),
        "mean_speed": round(float(np.mean(speeds)), 3) if speeds else None,
        "peak_speed": round(float(max(speeds)), 3) if speeds else None,
        "mean_abs_yaw_rate": round(float(np.mean(yaws)), 3) if yaws else None,
        "lost_events": lost,
        "sample_count": len(odom),
    }
