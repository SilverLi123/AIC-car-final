"""Event extraction from recorded ROS logs and sampled state topics."""

from __future__ import annotations

import math
import re
from typing import Optional


_NEW_COUNT = re.compile(r"New yellow line detected! Count:\s*(\d+)(?:\s*/\s*(\d+))?")
_FINAL = re.compile(
    r"Final yellow line detected\. Permanent stop activated\.\s*"
    r"\(2-layer finish\s*([^:]*):\s*blk=([0-9.]+),\s*end_B=([0-9.]+),\s*blobs=(\d+),\s*tr=(\d+),\s*frames=(\d+)\)"
)
_DIGIT_TURN = re.compile(
    r"\[digit turn\] best:(\d+) conf:([0-9.]+) share:([0-9.]+) x_diff:(-?[0-9.]+) "
    r"y_diff:(-?[0-9.]+) dur:([0-9.]+)s lin:(-?[0-9.]+) ang:(-?[0-9.]+) \(tracks:(\d+)([^)]*)\)"
)
_DIGIT_SKIP = re.compile(
    r"\[digit skip\] best:(\d+) conf:([0-9.]+) share:([0-9.]+) \|x_diff\|=([0-9.]+) < ([0-9.]+)"
)
_ROLLOVER = re.compile(r"\[digit rollover\] (centered at cx=([0-9.]+) cy=([0-9.]+)|exited/lost[^)]*\)).*?hold ([0-9.]+)s")
_REVERSE_TRIGGER = re.compile(r"Yellow reverse brake triggered: yellow_count=(\d+).*?odom_v=(-?[0-9.]+)")
_REVERSE_END = re.compile(r"Reverse brake ended: ([^ ]+) \(odom_v=(-?[0-9.]+) m/s, age=([0-9.]+) s\)")
_REVERSE_SKIP = re.compile(r"Reverse brake skipped: odom is stale or speed is already at/below cutoff \(odom_v=(-?[0-9.]+) m/s, age=([0-9.]+) s\)")
_TMERGE_ARM = re.compile(r"\[T-merge\] Inner shortcut branch entered \(det ang=(-?[0-9.]+) at yellow=(\d+)\)")
_TMERGE_WALL = re.compile(r"\[T-merge\] Horizontal T-wall confirmed \(full_rows=(\d+), top_dark=([0-9.]+), upper=([0-9.]+), dist=([0-9.]+)m\)")
_TMERGE_DONE = re.compile(r"\[T-merge\] Completed in ([0-9.]+)s \(bot_upper_road=([0-9.]+)\)")
_INTERSECTION = re.compile(r"Intersection probe triggered: black_ratio=([0-9.]+) band_h=(\d+)")


def _event(kind: str, label: str, t: float, *, detail: str = "", source: str = "recorded",
           confidence: str = "confirmed", metrics: Optional[dict] = None,
           logger: str = "", level: int = 0) -> dict:
    return {
        "kind": kind,
        "label": label,
        "t": round(float(t), 4),
        "t_end": round(float(t), 4),
        "detail": detail,
        "source": source,
        "confidence": confidence,
        "metrics": metrics or {},
        "logger": logger,
        "level": int(level),
    }


def parse_log(text: str, t: float, logger: str = "", level: int = 0) -> Optional[dict]:
    """Parse one /rosout line into a structured event, or return None."""
    text = str(text)

    match = _FINAL.search(text)
    if match:
        metrics = {
            "stage": match.group(1).strip() or "unknown",
            "black_bar_coverage": float(match.group(2)),
            "end_blue_ratio": float(match.group(3)),
            "end_white_blobs": int(match.group(4)),
            "end_white_transitions": int(match.group(5)),
            "confirm_frames": int(match.group(6)),
        }
        return _event("end_detected", "END 终点识别并永停", t, detail=text,
                      metrics=metrics, logger=logger, level=level)

    match = _NEW_COUNT.search(text)
    if match:
        count = int(match.group(1))
        total = int(match.group(2)) if match.group(2) else None
        return _event("yellow_trigger", "黄线触发", t, detail=text,
                      metrics={"count": count, "total": total}, logger=logger, level=level)

    if text.startswith("Final yellow line detected.") and "Permanent stop activated" in text:
        return _event("end_detected", "END 终点识别并永停", t, detail=text, logger=logger, level=level)

    if text.startswith("Temporary yellow stop activated"):
        return _event("yellow_stop_start", "黄线临停开始", t, detail=text, logger=logger, level=level)
    if text.startswith("Yellow line stop duration ended"):
        return _event("yellow_stop_end", "黄线临停结束", t, detail=text, logger=logger, level=level)
    if text.startswith("Yellow line cleared"):
        return _event("yellow_clear", "黄线锁存清除", t, detail=text, logger=logger, level=level)

    match = _DIGIT_TURN.search(text)
    if match:
        mode = match.group(10).strip(" ,")
        metrics = {
            "digit": int(match.group(1)),
            "confidence": float(match.group(2)),
            "share": float(match.group(3)),
            "x_diff": float(match.group(4)),
            "y_diff": float(match.group(5)),
            "duration": float(match.group(6)),
            "linear": float(match.group(7)),
            "angular": float(match.group(8)),
            "tracks": int(match.group(9)),
            "mode": mode,
        }
        return _event("digit_turn", f"数字转向 → {metrics['digit']}", t, detail=text,
                      metrics=metrics, logger=logger, level=level)

    match = _DIGIT_SKIP.search(text)
    if match:
        metrics = {
            "digit": int(match.group(1)),
            "confidence": float(match.group(2)),
            "share": float(match.group(3)),
            "x_diff": float(match.group(4)),
            "threshold": float(match.group(5)),
            "reject_reason": "数字位于车头正前方，保持巡线通道",
        }
        return _event("digit_skip", f"数字 {metrics['digit']} 跳过转向", t, detail=text,
                      metrics=metrics, source="recorded", confidence="confirmed",
                      logger=logger, level=level)

    match = _ROLLOVER.search(text)
    if match:
        metrics = {"hold": float(match.group(4))}
        if match.group(2):
            metrics.update({"cx": float(match.group(2)), "cy": float(match.group(3))})
        return _event("digit_rollover", "数字居中滚压", t, detail=text, metrics=metrics,
                      logger=logger, level=level)

    match = _REVERSE_TRIGGER.search(text)
    if match:
        return _event("reverse_brake", "黄线反向制动", t, detail=text,
                      metrics={"yellow_count": int(match.group(1)), "odom_v": float(match.group(2))},
                      logger=logger, level=level)
    match = _REVERSE_END.search(text)
    if match:
        return _event("reverse_brake_end", "反向制动结束", t, detail=text,
                      metrics={"reason": match.group(1), "odom_v": float(match.group(2)),
                               "age": float(match.group(3))}, logger=logger, level=level)
    match = _REVERSE_SKIP.search(text)
    if match:
        return _event("reverse_brake_skip", "反向制动跳过", t, detail=text,
                      metrics={"odom_v": float(match.group(1)), "age": float(match.group(2))},
                      confidence="confirmed", logger=logger, level=level)

    match = _TMERGE_ARM.search(text)
    if match:
        return _event("t_merge_arm", "T 区并线解锁", t, detail=text,
                      metrics={"angle": float(match.group(1)), "yellow_count": int(match.group(2))},
                      logger=logger, level=level)
    match = _TMERGE_WALL.search(text)
    if match:
        return _event("t_merge_wall", "T 区横墙确认", t, detail=text,
                      metrics={"full_rows": int(match.group(1)), "top_dark": float(match.group(2)),
                               "upper": float(match.group(3)), "distance": float(match.group(4))},
                      logger=logger, level=level)
    match = _TMERGE_DONE.search(text)
    if match:
        return _event("t_merge_done", "T 区并线完成", t, detail=text,
                      metrics={"duration": float(match.group(1)), "upper": float(match.group(2))},
                      logger=logger, level=level)

    match = _INTERSECTION.search(text)
    if match:
        return _event("intersection", "交叉口探针触发", t, detail=text,
                      metrics={"black_ratio": float(match.group(1)), "band_height": int(match.group(2))},
                      logger=logger, level=level)

    if text.startswith("Previous lap finished"):
        return _event("lap_reset", "上一圈结束 / 新圈重置", t, detail=text, logger=logger, level=level)
    if text.startswith("Start signal changed"):
        return _event("start_signal", "启动信号变化", t, detail=text, logger=logger, level=level)
    return None


def state_events(times: list[float], values: list[str]) -> list[dict]:
    """Track-state transitions as both discrete events and intervals."""
    events: list[dict] = []
    previous = None
    start = None
    label_map = {
        "tracking": "正常巡线",
        "lost": "丢线",
        "yellow_line_detected": "黄线停车",
    }
    for t, value in zip(times, values):
        if value != previous:
            if previous is not None and start is not None:
                events.append({
                    "kind": "state", "label": label_map.get(previous, previous),
                    "value": previous, "t": round(start, 4), "t_end": round(t, 4),
                    "detail": f"状态 {previous} → {value}", "source": "recorded",
                    "confidence": "confirmed", "metrics": {"duration": round(t - start, 3)},
                })
            previous = value
            start = t
    if previous is not None and start is not None and times:
        events.append({
            "kind": "state", "label": label_map.get(previous, previous), "value": previous,
            "t": round(start, 4), "t_end": round(times[-1], 4),
            "detail": f"状态保持 {previous} 至录包结束", "source": "recorded",
            "confidence": "confirmed", "metrics": {"duration": round(times[-1] - start, 3)},
        })
    return events


def signal_events(times: list[float], values: list[bool]) -> list[dict]:
    """Start/stop topic transitions."""
    events = []
    previous = None
    for t, value in zip(times, values):
        if value != previous:
            events.append({
                "kind": "start" if value else "stop",
                "label": "启动" if value else "停止",
                "t": round(t, 4), "t_end": round(t, 4),
                "detail": "录制的 /line_follower/start_cmd 变化",
                "source": "recorded", "confidence": "confirmed", "metrics": {},
            })
            previous = value
    return events


def mux_ownership(t: list[float], final_v: list[float], final_w: list[float],
                  candidates: dict[str, tuple[list[float], list[float], list[float]]],
                  tolerance_v: float = 0.02, tolerance_w: float = 0.03) -> list[dict]:
    """Infer which input the cmd_mux forwarded by matching the published twist.

    ``candidates`` maps a module name to ``(t, v, w)`` series.  When the final
    command matches exactly one candidate within tolerance we call it that
    module; otherwise ``unknown`` (e.g. an interpolated / unmatched sample).
    """
    if not t:
        return []
    import bisect

    def latest(series, target):
        times, v, w = series
        i = bisect.bisect_right(times, target) - 1
        if i < 0 or target - times[i] > 0.15:
            return None
        return v[i], w[i]

    labels = []
    for i, target in enumerate(t):
        matches = []
        for name, series in candidates.items():
            data = latest(series, target)
            if data is None:
                continue
            if abs(data[0] - final_v[i]) <= tolerance_v and abs(data[1] - final_w[i]) <= tolerance_w:
                matches.append(name)
        if len(matches) == 1:
            labels.append(matches[0])
        elif len(matches) > 1:
            # Prefer the higher-priority module when idle commands coincide.
            priority = ["stop", "detection", "avoid", "follower"]
            matches.sort(key=lambda name: priority.index(name) if name in priority else 99)
            labels.append(matches[0])
        else:
            labels.append("unknown")

    # Smooth one-frame unknowns: fill between identical neighbours, then merge
    # runs shorter than 3 samples into the surrounding majority.
    smoothed = labels[:]
    for i in range(1, len(smoothed) - 1):
        if smoothed[i] == "unknown" and smoothed[i - 1] == smoothed[i + 1]:
            smoothed[i] = smoothed[i - 1]
    i = 0
    while i < len(smoothed):
        j = i
        while j + 1 < len(smoothed) and smoothed[j + 1] == smoothed[i]:
            j += 1
        if j - i + 1 < 3 and 0 < i and j < len(smoothed) - 1 and smoothed[i - 1] == smoothed[j + 1]:
            for k in range(i, j + 1):
                smoothed[k] = smoothed[i - 1]
        i = j + 1
    labels = smoothed

    events = []
    previous = labels[0]
    start = t[0]
    for i in range(1, len(t)):
        if labels[i] != previous:
            events.append({
                "kind": "mux", "label": f"MUX 控制权 → {previous}", "value": previous,
                "t": round(start, 4), "t_end": round(t[i], 4),
                "detail": f"发布 /cmd_vel 与 {previous} 输入一致",
                "source": "reconstructed", "confidence": "inferred",
                "metrics": {"duration": round(t[i] - start, 3)},
            })
            previous = labels[i]
            start = t[i]
    if t:
        events.append({
            "kind": "mux", "label": f"MUX 控制权 → {previous}", "value": previous,
            "t": round(start, 4), "t_end": round(t[-1], 4),
            "detail": f"发布 /cmd_vel 与 {previous} 输入一致",
            "source": "reconstructed", "confidence": "inferred",
            "metrics": {"duration": round(t[-1] - start, 3)},
        })
    return events


def merge_events(*collections: list[dict]) -> list[dict]:
    merged = [event for collection in collections for event in collection]
    merged.sort(key=lambda event: (event.get("t", 0), event.get("kind", "")))
    for index, event in enumerate(merged):
        event["id"] = f"ev-{index:05d}"
    return merged
