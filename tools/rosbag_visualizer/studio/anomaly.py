"""Configurable, explainable anomaly diagnostics.

Every finding carries the rule, thresholds, evidence, data sources and jump
time.  ``evidence_class='inferred'`` explicitly marks risk estimates that must
not be reported as confirmed collisions or failures.
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable, Optional

import yaml


DEFAULT_CONFIG = Path(__file__).with_name("rules.yaml")


def load_rules(path: Optional[Path] = None) -> dict:
    source = Path(path) if path else DEFAULT_CONFIG
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    return data.get("rules", {})


def _record(rule: str, title: str, severity: str, evidence_class: str, start: float, end: float,
            description: str, evidence: dict, sources: list[str], jump: Optional[float] = None,
            recommendation: str = "") -> dict:
    return {
        "rule": rule,
        "title": title,
        "severity": severity,
        "evidence_class": evidence_class,
        "t_start": round(float(start), 4),
        "t_end": round(float(end), 4),
        "duration": round(max(0.0, float(end) - float(start)), 4),
        "description": description,
        "evidence": evidence,
        "sources": sources,
        "jump_t": round(float(jump if jump is not None else start), 4),
        "recommendation": recommendation,
    }


def _runs(mask: list[bool], times: list[float], min_duration: float = 0.0) -> list[tuple[int, int]]:
    out = []
    start = None
    for i, flag in enumerate(mask):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            if i - 1 >= start and times[i - 1] - times[start] >= min_duration - 1e-9:
                out.append((start, i - 1))
            start = None
    if start is not None and times and times[-1] - times[start] >= min_duration - 1e-9:
        out.append((start, len(mask) - 1))
    return out


def detect(ctx: dict, rules: Optional[dict] = None) -> list[dict]:
    """Run all enabled rules against a prepared analysis context."""
    cfg = rules or load_rules()
    out: list[dict] = []
    series = ctx.get("series", {})
    events = ctx.get("events", [])
    odom = ctx.get("odom", [])
    params = ctx.get("params", {})
    topic_stats = {row["name"]: row for row in ctx.get("topics", [])}
    avoid = ctx.get("avoid_frames", [])

    def rule(name):
        return cfg.get(name, {})

    # ---------------------------------------------------------------- lost line
    conf = rule("lost_line")
    if conf.get("enabled"):
        state = series.get("state", {})
        points = state.get("points", [])
        # Expand transitions into sampled values for duration accounting.
        intervals = [e for e in events if e.get("kind") == "state" and e.get("value") == "lost"]
        start_events = [e["t"] for e in events if e.get("kind") == "start"]
        first_start = min(start_events) if start_events else 0.0
        for event in intervals[: conf.get("max_events", 40)]:
            if event["t"] < first_start - 0.05:
                continue
            duration = float(event.get("metrics", {}).get("duration", event["t_end"] - event["t"]))
            if duration >= conf.get("min_duration", 0.25):
                out.append(_record(
                    "lost_line", "丢线", conf.get("severity", "warning"), "confirmed",
                    event["t"], event["t_end"],
                    f"录制状态为 LOST 持续 {duration:.2f}s。",
                    {"state": "lost", "duration_s": duration},
                    ["/line_follower/track_state"],
                    event["t"],
                    "检查该路段白路 Mask、ROI 与光照；确认是否与黄线/红锥遮挡同时发生。",
                ))

    # ------------------------------------------------------------ steering sway
    conf = rule("steering_sway")
    cmd_w = series.get("cmd_w", {}).get("points", [])
    if conf.get("enabled") and len(cmd_w) > 4:
        t = [p[0] for p in cmd_w]
        w = [p[1] for p in cmd_w]
        speed = series.get("odom_v", {}).get("points", [])
        window = float(conf.get("window", 1.5))
        flips_needed = int(conf.get("min_sign_flips", 4))
        amplitude_needed = float(conf.get("min_yaw_amplitude", 0.65))
        min_speed = float(conf.get("min_speed", 0.10))
        found = []
        start = 0
        for i in range(len(t)):
            while t[i] - t[start] > window:
                start += 1
            signs = []
            for j in range(start, i + 1):
                if abs(w[j]) >= 0.20:
                    signs.append(1 if w[j] > 0 else -1)
            flips = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
            amplitude = max(w[start:i + 1]) - min(w[start:i + 1]) if i > start else 0.0
            local_speed = 0.0
            for pt in speed:
                if pt[0] <= t[i]:
                    local_speed = abs(pt[1])
                else:
                    break
            if flips >= flips_needed and amplitude >= amplitude_needed and local_speed >= min_speed:
                found.append((start, i))
        merged = []
        for a, b in found:
            if merged and a <= merged[-1][1] + 3:
                merged[-1] = (merged[-1][0], b)
            else:
                merged.append((a, b))
        for a, b in merged[: conf.get("max_events", 20)]:
            segment = w[a:b + 1]
            out.append(_record(
                "steering_sway", "转向过度摆动", conf.get("severity", "warning"), "inferred",
                t[a], t[b],
                f"{window:.1f}s 窗口内转向符号翻转 ≥{flips_needed} 次，角速度摆幅 {max(segment)-min(segment):.2f} rad/s。",
                {"sign_flips": flips_needed, "amplitude": round(max(segment) - min(segment), 3),
                 "window_s": window},
                ["/cmd_vel"], t[a],
                "对照 kp/kd、yaw slew 与红障避让释放逻辑，确认是否为参数振荡而非赛道变化。",
            ))

    # ------------------------------------------------------- line-crossing risk
    conf = rule("line_cross_risk")
    centroid = series.get("centroid_x", {}).get("points", [])
    odom_v = series.get("odom_v", {}).get("points", [])
    if conf.get("enabled") and centroid and odom_v:
        threshold = float(conf.get("error_threshold", 0.40))
        t = [p[0] for p in centroid]
        err = [abs(p[1] - 0.5) for p in centroid]
        speed_t = [p[0] for p in odom_v]
        speed_v = [abs(p[1]) for p in odom_v]
        import bisect

        mask = []
        for i, x in enumerate(err):
            j = bisect.bisect_right(speed_t, t[i]) - 1
            v = speed_v[j] if j >= 0 else 0.0
            mask.append(x > threshold and v >= conf.get("min_speed", 0.12))
        for a, b in _runs(mask, t, conf.get("min_duration", 0.30))[: conf.get("max_events", 30)]:
            out.append(_record(
                "line_cross_risk", "疑似压线", conf.get("severity", "warning"), "inferred",
                t[a], t[b],
                f"巡线质心横向偏差达到 {max(err[a:b+1]):.2f}（> {threshold:.2f}）并持续 {t[b]-t[a]:.2f}s。",
                {"max_error": round(max(err[a:b + 1]), 3), "threshold": threshold},
                ["/line_follower/centroid", "/odom"], t[a],
                "回看该时刻原图与白路 Mask，确认是压线风险还是质心检测偏差。",
            ))

    # ------------------------------------------------------ cone collision risk
    conf = rule("cone_collision_risk")
    if conf.get("enabled") and avoid:
        threshold = float(conf.get("bottom_ratio_threshold", 0.82))
        min_speed = float(conf.get("min_speed", 0.05))
        speed_t = [p[0] for p in odom_v]
        speed_v = [abs(p[1]) for p in odom_v]
        import bisect

        mask = []
        times = []
        for row in avoid:
            t = float(row.get("t", 0))
            times.append(t)
            bottom = row.get("bottom_ratio")
            in_corridor = row.get("in_corridor")
            j = bisect.bisect_right(speed_t, t) - 1
            v = speed_v[j] if j >= 0 else 0.0
            mask.append(
                bottom is not None and bottom >= threshold and
                (in_corridor is not False) and v >= min_speed and row.get("kind") in ("cone", "red_zone")
            )
        for a, b in _runs(mask, times, conf.get("min_duration", 0.10))[: conf.get("max_events", 20)]:
            segment = avoid[a:b + 1]
            max_bottom = max(float(row.get("bottom_ratio") or 0) for row in segment)
            max_area = max(float(row.get("area_ratio") or 0) for row in segment)
            out.append(_record(
                "cone_collision_risk", "疑似撞锥风险", conf.get("severity", "critical"), "inferred",
                times[a], times[b],
                f"红锥底部接触点进入画面底部 {max_bottom:.0%} 且位于可通行走廊内，"
                f"持续 {times[b]-times[a]:.2f}s；这是风险推断，不代表已发生碰撞。",
                {"max_bottom_ratio": round(max_bottom, 3), "max_area_ratio": round(max_area, 4),
                 "threshold": threshold},
                ["/image_raw（离线红障重建）", "/odom"], times[a],
                "对照该段原图与 /cmd_vel_avoid 的避让方向/迟滞，评估边界保护与方向锁存是否足够。",
            ))

    # ---------------------------------------------------------- brake abnormal
    conf = rule("brake_abnormal")
    if conf.get("enabled"):
        yellow_triggers = [e for e in events if e.get("kind") == "yellow_trigger"]
        brakes = ctx.get("brakes", [])
        for trigger in yellow_triggers[: conf.get("max_events", 20)]:
            t0 = trigger["t"]
            episode = None
            for brake in brakes:
                if brake["start"] >= t0 - 0.4 and brake["start"] <= t0 + 2.0:
                    episode = brake
                    break
            if episode is None:
                out.append(_record(
                    "brake_abnormal", "黄线制动异常：未记录到停车指令", conf.get("severity", "warning"),
                    "inferred", t0, t0 + 0.8,
                    "检测到黄线触发，但触发后 2s 内没有 /cmd_vel_stop 记录。",
                    {"trigger_t": t0}, ["/rosout", "/cmd_vel_stop"], t0,
                    "确认该黄线是否为误检，或录包是否缺少 stop 话题。",
                ))
                continue
            duration = episode.get("brake_duration")
            coast = episode.get("coast_m")
            reasons = []
            if duration is not None and duration > float(conf.get("trigger_to_stop_limit", 0.75)):
                reasons.append(f"制动时长 {duration:.2f}s 超过 {conf['trigger_to_stop_limit']}s")
            if coast is not None and coast > float(conf.get("coast_limit_m", 0.28)):
                reasons.append(f"前向滑行 {coast:.2f}m 超过 {conf['coast_limit_m']}m")
            if reasons:
                out.append(_record(
                    "brake_abnormal", "黄线制动异常", conf.get("severity", "warning"), "inferred",
                    episode["start"], episode["end"],
                    "；".join(reasons) + "（由录制指令与 Odom 积分估计）。",
                    {"brake_duration": duration, "coast_m": coast,
                     "min_speed": episode.get("min_speed")},
                    ["/cmd_vel_stop", "/odom"], episode["start"],
                    "检查 yellow_stop_duration、reverse_brake 参数与实际抓地/延迟。",
                ))

    # ---------------------------------------------------------- digit decision
    conf = rule("digit_decision")
    if conf.get("enabled"):
        turns = [e for e in events if e.get("kind") == "digit_turn"]
        detections = ctx.get("detections", [])
        for turn in turns[: conf.get("max_events", 20)]:
            metrics = turn.get("metrics", {})
            share = float(metrics.get("share", 1.0))
            t0 = turn["t"]
            window = float(conf.get("conflict_window", 0.8))
            labels = {}
            for frame in detections:
                if abs(float(frame.get("t", 0)) - t0) <= window:
                    for item in frame.get("items", []):
                        label = item.get("digit")
                        if label is not None:
                            labels.setdefault(label, 0)
                            labels[label] += 1
            reasons = []
            if share < float(conf.get("low_share", 0.55)):
                reasons.append(f"胜出份额 {share:.2f} 低于 {conf['low_share']}")
            if len([k for k, v in labels.items() if v >= 2]) > 1:
                reasons.append("同一时间窗出现多个数字类别")
            if reasons:
                out.append(_record(
                    "digit_decision", "数字决策异常", conf.get("severity", "warning"), "inferred",
                    t0, t0 + 0.5, "；".join(reasons) + "。检测记录与控制器日志交叉检查。",
                    {"winner": metrics.get("digit"), "share": share, "labels": labels},
                    ["/hobot_dnn_detection", "/rosout"], t0,
                    "核对该帧检测框与控制器 [digit turn]/[digit skip] 日志；考虑补拍旋转数字样本。",
                ))

    # -------------------------------------------------------------- mux flap
    conf = rule("mux_flap")
    if conf.get("enabled"):
        switches = [e for e in events if e.get("kind") == "mux"]
        window = float(conf.get("window", 3.0))
        needed = int(conf.get("min_switches", 4))
        times = [e["t"] for e in switches]
        for i in range(len(times)):
            group = [e for e in switches if times[i] <= e["t"] <= times[i] + window]
            if len(group) >= needed:
                out.append(_record(
                    "mux_flap", "控制权频繁切换", conf.get("severity", "warning"), "inferred",
                    group[0]["t"], group[-1]["t"] + 0.01,
                    f"{window:.1f}s 内 MUX 输入归属切换 {len(group)} 次（由发布指令反推）。",
                    {"switches": [e.get("value") for e in group]},
                    ["/cmd_vel", "/cmd_vel_stop", "/cmd_vel_avoid", "/cmd_vel_detection", "/cmd_vel_follower"],
                    group[0]["t"],
                    "检查各模块超时与优先级，避免避让/检测/巡线互相抢占。",
                ))
                break

    # --------------------------------------------------------- T-junction miss
    conf = rule("tjunction_miss")
    if conf.get("enabled") and params.get("enable_tjunction_merge", False):
        yellow = [e for e in events if e.get("kind") == "yellow_trigger"]
        arms = params.get("tjunction_arm_yellow_count", 2)
        t_merges = [e for e in events if e.get("kind") == "t_merge_arm"]
        for trigger in yellow:
            if int(trigger.get("metrics", {}).get("count", 0)) == int(arms):
                later = [e for e in t_merges if 0 <= e["t"] - trigger["t"] <= conf.get("after_yellow_sec", 8.0)]
                if not later:
                    out.append(_record(
                        "tjunction_miss", "T 区漏触发风险", conf.get("severity", "warning"), "inferred",
                        trigger["t"], trigger["t"] + conf.get("after_yellow_sec", 8.0),
                        f"黄线计数达到 T 区解锁阈值 {arms}，但随后 {conf['after_yellow_sec']}s 内没有 T-merge 解锁日志。",
                        {"yellow_count": arms}, ["/rosout", "/cmd_vel_detection"], trigger["t"],
                        "检查 T 区方向判断、闭锁条件与 det 角速度阈值。",
                    ))

    # ------------------------------------------------------------- END risk
    conf = rule("end_miss")
    if conf.get("enabled") and odom:
        run_duration = max(row["t"] for row in odom) - min(row["t"] for row in odom)
        if run_duration < float(conf.get("min_run_duration", 20.0)):
            run_duration = -1
        end_events = [e for e in events if e.get("kind") == "end_detected"]
        if not end_events and run_duration > 0:
            tail = float(conf.get("tail_window", 6.0))
            t_end = max(row["t"] for row in odom)
            stop_speed = float(conf.get("stopped_speed", 0.04))
            stopped = [row for row in odom if row["t"] >= t_end - tail and abs(row["v"]) <= stop_speed]
            if stopped and (max(row["t"] for row in stopped) - min(row["t"] for row in stopped) >=
                            float(conf.get("stopped_duration", 1.5))):
                out.append(_record(
                    "end_miss", "END 漏识别风险", conf.get("severity", "critical"), "inferred",
                    min(row["t"] for row in stopped), t_end,
                    "录包末尾车辆持续低速/停止，但没有记录到两层视觉 END 确认日志。",
                    {"stopped_samples": len(stopped), "tail_window": tail},
                    ["/odom", "/rosout"], min(row["t"] for row in stopped),
                    "检查黑条覆盖率、蓝色比例、白字连通块阈值；确认终点是否在录制范围内。",
                ))

    # --------------------------------------------------------- camera drops
    conf = rule("camera_drop")
    image_stat = topic_stats.get("/image_raw") or topic_stats.get("/camera/image_raw")
    if conf.get("enabled") and image_stat:
        gaps = image_stat.get("gaps_ms") or []
        if gaps:
            max_gap = max(gaps)
            median = sorted(gaps)[len(gaps) // 2]
            limit = max(float(conf.get("absolute_gap_s", 0.60)) * 1000,
                        float(conf.get("max_gap_factor", 4.0)) * median)
            if max_gap > limit:
                index = gaps.index(max_gap)
                out.append(_record(
                    "camera_drop", "相机掉帧", conf.get("severity", "warning"), "confirmed",
                    0.0, 0.0,
                    f"最大帧间隔 {max_gap/1000:.2f}s（中位 {median/1000:.3f}s）。",
                    {"max_gap_ms": max_gap, "median_gap_ms": round(median, 2), "index": index},
                    ["/image_raw"], 0.0,
                    "检查相机 USB/驱动与录包磁盘写入；掉帧区间的时间对齐置信度降低。",
                ))
        fps = image_stat.get("fps")
        if fps is not None and fps < float(conf.get("min_fps", 10.0)):
            out.append(_record(
                "camera_drop", "相机帧率过低", conf.get("severity", "warning"), "confirmed",
                0.0, 0.0, f"图像平均帧率仅 {fps:.1f} FPS。",
                {"fps": fps}, ["/image_raw"], 0.0, "确认相机配置与实际输出帧率。",
            ))

    # ----------------------------------------------------------- odom anomaly
    conf = rule("odom_anomaly")
    if conf.get("enabled") and odom:
        t = [row["t"] for row in odom]
        max_gap = 0.0
        for a, b in zip(t, t[1:]):
            max_gap = max(max_gap, b - a)
        accel = series.get("odom_accel", {}).get("points", [])
        peak = max((abs(p[1]) for p in accel), default=0.0)
        if max_gap > float(conf.get("max_gap_s", 0.50)):
            out.append(_record(
                "odom_anomaly", "Odom 数据中断", conf.get("severity", "warning"), "confirmed",
                0.0, 0.0, f"Odom 最大采样间隔 {max_gap:.2f}s。", {"max_gap_s": round(max_gap, 3)},
                ["/odom"], 0.0, "检查底盘里程计发布与串口延迟。",
            ))
        if peak > float(conf.get("max_acceleration", 8.0)):
            index = max(range(len(accel)), key=lambda i: abs(accel[i][1]))
            out.append(_record(
                "odom_anomaly", "Odom 加速度异常", conf.get("severity", "warning"), "confirmed",
                accel[index][0], accel[index][0], f"估计纵向加速度峰值 {peak:.1f} m/s²。",
                {"peak_acceleration": round(peak, 2)}, ["/odom"], accel[index][0],
                "排查里程计跳变、轮速噪声或碰撞冲击。",
            ))

    # --------------------------------------------------------- speed tracking
    conf = rule("speed_tracking")
    cmd = series.get("cmd_v", {}).get("points", [])
    if conf.get("enabled") and cmd and odom_v:
        import bisect
        speed_t = [p[0] for p in odom_v]
        speed_v = [p[1] for p in odom_v]
        times = [p[0] for p in cmd]
        mask = []
        for t, v in cmd:
            j = bisect.bisect_right(speed_t, t) - 1
            actual = speed_v[j] if j >= 0 else 0.0
            mask.append(abs(v - actual) > float(conf.get("error_threshold", 0.35)))
        for a, b in _runs(mask, times, conf.get("min_duration", 1.0))[: conf.get("max_events", 20)]:
            out.append(_record(
                "speed_tracking", "指令与实际速度偏差", conf.get("severity", "info"), "inferred",
                times[a], times[b],
                f"指令线与 Odom 实测速度差持续超过 {conf['error_threshold']} m/s。",
                {"duration": round(times[b] - times[a], 2)},
                ["/cmd_vel", "/odom"], times[a],
                "检查轮胎打滑、底盘限速或指令饱和。",
            ))

    out.sort(key=lambda item: (item["t_start"], item["severity"]))
    # Merge adjacent findings from the same rule (common when a risk briefly
    # clears for one frame) to avoid double-counting the same physical event.
    merged: list[dict] = []
    for item in out:
        if merged and merged[-1]["rule"] == item["rule"] and item["t_start"] - merged[-1]["t_end"] <= 0.6:
            merged[-1]["t_end"] = max(merged[-1]["t_end"], item["t_end"])
            merged[-1]["duration"] = round(merged[-1]["t_end"] - merged[-1]["t_start"], 4)
            merged[-1]["description"] = merged[-1]["description"] + " / " + item["description"]
            merged[-1]["evidence"] = {**merged[-1].get("evidence", {}), **item.get("evidence", {})}
        else:
            merged.append(item)
    for i, item in enumerate(merged):
        item["id"] = f"an-{i:04d}"
    return merged
