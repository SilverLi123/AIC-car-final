"""Baseline vs experiment comparison helpers."""

from __future__ import annotations

from typing import Optional


def _flatten(node, prefix=""):
    out = {}
    if isinstance(node, dict):
        for key, value in node.items():
            path = f"{prefix}.{key}" if prefix else str(key)
            if isinstance(value, dict):
                out.update(_flatten(value, path))
            else:
                out[path] = value
    return out


def param_diff(left: dict, right: dict) -> list[dict]:
    """Diff every ROS parameter node/key between two recordings."""
    flat_left = _flatten(left or {})
    flat_right = _flatten(right or {})
    keys = sorted(set(flat_left) | set(flat_right))
    result = []
    for key in keys:
        a = flat_left.get(key)
        b = flat_right.get(key)
        if a != b:
            result.append({"key": key, "baseline": a, "experiment": b})
    return result


def run_metrics(bundle: dict, yolo: Optional[dict] = None, avoid: Optional[dict] = None) -> dict:
    summary = bundle.get("summary", {})
    events = bundle.get("events", [])
    anomalies = bundle.get("anomalies", [])
    brakes = bundle.get("braking", [])
    finish = bundle.get("finish", {})
    digits = [e for e in events if e.get("kind") == "digit_turn"]
    yellow = [e for e in events if e.get("kind") == "yellow_trigger"]
    starts = [e.get("t", 0) for e in events if e.get("kind") == "start"]
    first_start = min(starts) if starts else 0.0
    lost = [e for e in events if e.get("kind") == "state" and e.get("value") == "lost"
            and e.get("t", 0) >= first_start - 0.05]
    sway = [a for a in anomalies if a.get("rule") == "steering_sway"]
    cone = [a for a in anomalies if a.get("rule") == "cone_collision_risk"]
    coast = [b.get("coast_m") for b in brakes if b.get("coast_m") is not None]
    curvature = [abs(point[1]) for point in bundle.get("series", {}).get("odom_curvature", {}).get("points", [])]
    return {
        "id": bundle.get("id"),
        "name": bundle.get("name"),
        "map": bundle.get("map"),
        "duration": summary.get("duration"),
        "distance_m": summary.get("distance_m"),
        "mean_speed": summary.get("mean_speed"),
        "peak_speed": summary.get("peak_speed"),
        "mean_curvature": round(sum(curvature) / len(curvature), 4) if curvature else None,
        "peak_curvature": round(max(curvature), 4) if curvature else None,
        "completed": summary.get("completed"),
        "completion_basis": summary.get("completion_basis"),
        "git_commit": bundle.get("git_commit") or "—",
        "model": (bundle.get("model") or {}).get("name") or "—",
        "params_file": bundle.get("params_file") or "—",
        "yellow_triggers": len(yellow),
        "yellow_permanent": len([e for e in events if e.get("kind") == "end_detected"]),
        "lost_events": len(lost),
        "sway_events": len(sway),
        "cone_risk_events": len(cone),
        "max_coast_m": round(max(coast), 3) if coast else None,
        "brake_episodes": len(brakes),
        "avoid_episodes": len((avoid or {}).get("episodes", [])),
        "digit_turns": [e.get("metrics", {}).get("digit") for e in digits],
        "digit_decisions": len(digits),
        "yolo_observations": (yolo or {}).get("stats", {}).get("observations"),
        "t_merge_events": len([e for e in events if e.get("kind", "").startswith("t_merge")]),
        "end_detected": bool(finish.get("detected_events")),
        "anomalies_total": len(anomalies),
    }


def compare(bundles: list[dict], yolo_by_id: Optional[dict] = None,
            avoid_by_id: Optional[dict] = None) -> dict:
    yolo_by_id = yolo_by_id or {}
    avoid_by_id = avoid_by_id or {}
    rows = [
        run_metrics(bundle, yolo_by_id.get(bundle["id"]), avoid_by_id.get(bundle["id"]))
        for bundle in bundles
    ]
    diffs = []
    for i in range(1, len(bundles)):
        diffs.append({
            "baseline": bundles[0]["id"],
            "experiment": bundles[i]["id"],
            "params": param_diff(bundles[0].get("params", {}), bundles[i].get("params", {})),
        })
    return {"runs": rows, "param_diffs": diffs}
