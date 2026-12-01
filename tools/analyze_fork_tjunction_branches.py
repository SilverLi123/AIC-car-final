#!/usr/bin/env python3
"""Offline ROS Bag analyzer & 1:1 replay benchmark for ForkMapMemory.

Supports zstd-compressed ROS2 .db3 bags on car (Ubuntu libzstd.so.1) or macOS.
Compares legacy fixed yellow-count gating (yellow in [arm, arm+1] + det_right)
against ForkMapMemory across normal telemetry and injected yellow/det faults.
"""

from __future__ import annotations

import argparse
import ctypes
import ctypes.util
import glob
import math
import os
import sqlite3
import struct
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ==============================================================================
# ZSTD & CDR parsing helpers (standalone, no rosbag2 dependency needed)
# ==============================================================================

def _load_zstd():
    for candidate in (
        ctypes.util.find_library("zstd"),
        "libzstd.so.1",
        "/opt/homebrew/lib/libzstd.dylib",
        "/usr/local/lib/libzstd.dylib",
        "/usr/lib/aarch64-linux-gnu/libzstd.so.1",
    ):
        if not candidate:
            continue
        try:
            lib = ctypes.CDLL(candidate)
            lib.ZSTD_getFrameContentSize.restype = ctypes.c_ulonglong
            lib.ZSTD_getFrameContentSize.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
            lib.ZSTD_decompress.restype = ctypes.c_size_t
            lib.ZSTD_decompress.argtypes = [
                ctypes.c_void_p, ctypes.c_size_t, ctypes.c_void_p, ctypes.c_size_t
            ]
            return lib
        except OSError:
            continue
    return None


_ZSTD = _load_zstd()


def decompress_msg(blob: bytes) -> bytes:
    if blob[:4] == b"\x28\xb5\x2f\xfd":
        if _ZSTD is None:
            raise RuntimeError("Found ZSTD-compressed ROS bag message, but libzstd could not be loaded.")
        sz = _ZSTD.ZSTD_getFrameContentSize(blob, len(blob))
        if sz > 16 * 1024 * 1024:
            raise RuntimeError(f"Unexpected zstd frame size: {sz}")
        out = ctypes.create_string_buffer(sz)
        rc = _ZSTD.ZSTD_decompress(out, sz, blob, len(blob))
        if rc != sz:
            raise RuntimeError(f"ZSTD_decompress failed: rc={rc} expected={sz}")
        return out.raw
    return blob


def _align_cdr(pos: int, align: int) -> int:
    return 4 + (((pos - 4) + align - 1) & ~(align - 1))


def parse_cdr_bool(raw: bytes) -> bool:
    return bool(raw[4])


def parse_cdr_string(raw: bytes) -> str:
    n = struct.unpack_from("<I", raw, 4)[0]
    if n <= 0:
        return ""
    return raw[8 : 8 + n - 1].decode("utf-8", errors="replace")


def parse_cdr_twist_lx_az(raw: bytes) -> Tuple[float, float]:
    # Twist = Vector3 linear (3*8) + Vector3 angular (3*8) starting at offset 4 (4 % 8 != 0? CDR1 payload starts at 4)
    # In ROS2 CDR1, doubles after encapsulation header align relative to payload start (offset 4 + 0).
    lx = struct.unpack_from("<d", raw, 4)[0]
    az = struct.unpack_from("<d", raw, 4 + 5 * 8)[0]
    return lx, az


def parse_cdr_odom(raw: bytes) -> Tuple[float, float, float]:
    pos = 4 + 8  # encap(4) + Header.stamp(8)
    flen = struct.unpack_from("<I", raw, pos)[0]
    pos += 4 + flen
    pos = _align_cdr(pos, 4)
    cflen = struct.unpack_from("<I", raw, pos)[0]
    pos += 4 + cflen
    pos = _align_cdr(pos, 8)
    _x, _y, _z, qx, qy, qz, qw = struct.unpack_from("<7d", raw, pos)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    vx = struct.unpack_from("<d", raw, pos + 344)[0]
    wz = struct.unpack_from("<d", raw, pos + 344 + 40)[0]
    return yaw, vx, wz


def parse_cdr_rosout_msg(raw: bytes) -> str:
    # Header stamp(8) + level(1) -> name string, msg string
    pos = 4 + 8 + 1
    pos = _align_cdr(pos, 4)
    nlen = struct.unpack_from("<I", raw, pos)[0]
    pos += 4 + nlen
    pos = _align_cdr(pos, 4)
    mlen = struct.unpack_from("<I", raw, pos)[0]
    return raw[pos + 4 : pos + 4 + max(0, mlen - 1)].decode("utf-8", errors="replace")


# ==============================================================================
# 1:1 Python mirror of line_follower::ForkMapMemory
# ==============================================================================

@dataclass
class ForkMapConfig:
    fork1_min_lap_dist_m: float = 1.45
    fork1_max_lap_dist_m: float = 2.25
    fork2_min_lap_dist_m: float = 2.25
    fork2_decision_max_start_lap_dist_m: float = 3.40
    fork2_decision_max_end_lap_dist_m: float = 4.05

    inner_window_min_dist_m: float = 0.45
    inner_window_max_dist_m: float = 0.90
    inner_net_dyaw_threshold_deg: float = -45.0
    inner_monotonicity_min: float = 0.80
    inner_avoid_override_net_dyaw_deg: float = -50.0
    inner_max_avoid_ratio: float = 0.70

    outer_confirm_window_dist_m: float = 0.85
    outer_confirm_net_dyaw_min_deg: float = -35.0

    inner_t_wall_nominal_lap_dist_m: float = 4.25
    inner_post_merge_lap_dist_m: float = 4.65
    inner_yellow3_nominal_lap_dist_m: float = 6.85
    inner_finish_lap_dist_m: float = 9.10

    outer_post_loop_lap_dist_m: float = 6.80
    outer_yellow3_nominal_lap_dist_m: float = 8.34
    outer_finish_lap_dist_m: float = 10.65

    finish_approach_lead_m: float = 0.90
    pre_slowdown_lead_m: float = 0.45
    yellow_soft_anchor1_m: float = 0.83
    yellow_soft_anchor2_m: float = 2.56
    yellow_soft_calibration_max_shift_m: float = 0.25
    ring_buffer_span_m: float = 1.30


@dataclass
class _Sample:
    lap_dist_m: float
    yaw_rad: float
    abs_dyaw_cum_rad: float
    speed_mps: float
    curvature_inv_m: float
    red_avoid_active: bool


@dataclass
class ForkMapSnapshot:
    segment: str = "UNKNOWN"
    branch: str = "UNKNOWN"
    lap_index: int = 1
    yellow_seen_count: int = 0
    lap_dist_m: float = 0.0
    calibrated_lap_dist_m: float = 0.0
    window_dist_m: float = 0.0
    window_net_dyaw_deg: float = 0.0
    window_monotonicity: float = 0.0
    window_avoid_ratio: float = 0.0
    arm_tmerge: bool = False


class ForkMapMemoryPy:
    RAD_TO_DEG = 57.29577951308232

    def __init__(self, cfg: Optional[ForkMapConfig] = None) -> None:
        self.cfg = cfg or ForkMapConfig()
        self.initialized = False
        self.lap_index = 1
        self.reset_lap(0.0, 0.0, False)

    def reset_lap(self, total_dist_m: float, unwrapped_yaw_rad: float, increment_lap: bool = True) -> None:
        if increment_lap and self.initialized:
            self.lap_index += 1
        elif not self.initialized:
            self.lap_index = 1
        self.initialized = True
        self.lap_start_dist_m = total_dist_m
        self.lap_start_yaw_rad = unwrapped_yaw_rad
        self.last_sample_dist_m = total_dist_m
        self.last_sample_yaw_rad = unwrapped_yaw_rad
        self.yellow_cal_offset_m = 0.0
        self.yellow_seen_count = 0
        self.yellow3_seen = False
        self.segment = "START_CORRIDOR"
        self.branch = "UNKNOWN"
        self.fork1_passed = False
        self.t_merge_triggered = False
        self.t_merge_completed = False
        self.det_window_active = False
        self.det_window_start_lap_dist_m = 0.0
        self.det_window_start_yaw_rad = 0.0
        self.history: List[_Sample] = []
        self.snap = ForkMapSnapshot(lap_index=self.lap_index, segment=self.segment, branch=self.branch)

    def on_yellow_line(self, total_dist_m: float) -> None:
        self.yellow_seen_count += 1
        raw = max(0.0, total_dist_m - self.lap_start_dist_m)
        if 0.45 <= raw <= 1.35:
            err = self.cfg.yellow_soft_anchor1_m - raw
            self.yellow_cal_offset_m = max(-0.25, min(0.25, err))
        elif 2.05 <= raw <= 2.95:
            err = self.cfg.yellow_soft_anchor2_m - raw
            self.yellow_cal_offset_m = max(-0.25, min(0.25, err))
        elif raw >= 5.80:
            self.yellow3_seen = True

    def _append_sample(self, s_lap: float, yaw_rad: float, speed_mps: float, angular_z_rps: float, red_avoid_active: bool) -> None:
        dyaw = yaw_rad - self.last_sample_yaw_rad
        prev_abs = self.history[-1].abs_dyaw_cum_rad if self.history else 0.0
        curv = abs(angular_z_rps) / max(abs(speed_mps), 0.10)
        if not self.history or (s_lap - self.history[-1].lap_dist_m) >= 0.005 or abs(dyaw) >= 0.004:
            self.history.append(_Sample(s_lap, yaw_rad, prev_abs + abs(dyaw), speed_mps, curv, red_avoid_active))
        else:
            self.history[-1].abs_dyaw_cum_rad += abs(dyaw)
            self.history[-1].yaw_rad = yaw_rad
            self.history[-1].red_avoid_active = self.history[-1].red_avoid_active or red_avoid_active
        self.last_sample_dist_m = s_lap
        self.last_sample_yaw_rad = yaw_rad
        while len(self.history) > 2 and (s_lap - self.history[0].lap_dist_m) > self.cfg.ring_buffer_span_m:
            self.history.pop(0)

    def _stats_between(self, i0: int, i1: int) -> Tuple[float, float, float, float]:
        if i1 <= i0 or i1 >= len(self.history):
            return (0.0, 0.0, 0.0, 0.0)
        a, b = self.history[i0], self.history[i1]
        dist = max(0.0, b.lap_dist_m - a.lap_dist_m)
        net_rad = b.yaw_rad - a.yaw_rad
        abs_rad = max(0.0, b.abs_dyaw_cum_rad - a.abs_dyaw_cum_rad)
        net_deg = net_rad * self.RAD_TO_DEG
        mono = min(1.0, abs(net_rad) / abs_rad) if abs_rad > 1e-4 else 0.0
        cnt = i1 - i0
        avoid_cnt = sum(1 for k in range(i0 + 1, i1 + 1) if self.history[k].red_avoid_active)
        return (dist, net_deg, mono, avoid_cnt / cnt if cnt > 0 else 0.0)

    def _window_since(self, start_s: float) -> Tuple[float, float, float, float]:
        if len(self.history) < 2:
            return (0.0, 0.0, 0.0, 0.0)
        idx = 0
        for i, h in enumerate(self.history):
            if h.lap_dist_m >= start_s:
                idx = i
                break
        return self._stats_between(idx, len(self.history) - 1)

    def _is_inner_sig(self, s0: float, s1: float, st: Tuple[float, float, float, float]) -> bool:
        dist, net_deg, mono, avoid_ratio = st
        if s0 < self.cfg.fork2_min_lap_dist_m or s0 > self.cfg.fork2_decision_max_start_lap_dist_m or s1 > self.cfg.fork2_decision_max_end_lap_dist_m:
            return False
        if dist < self.cfg.inner_window_min_dist_m or dist > self.cfg.inner_window_max_dist_m + 0.25:
            return False
        if net_deg > self.cfg.inner_net_dyaw_threshold_deg:
            return False
        if mono < self.cfg.inner_monotonicity_min:
            return False
        if avoid_ratio > self.cfg.inner_max_avoid_ratio and net_deg > self.cfg.inner_avoid_override_net_dyaw_deg:
            return False
        return True

    def _find_best_inner_window(self) -> Optional[Tuple[float, float, float, float]]:
        if len(self.history) < 3:
            return None
        end_idx = len(self.history) - 1
        end_s = self.history[end_idx].lap_dist_m
        if end_s < self.cfg.fork2_min_lap_dist_m or end_s > self.cfg.fork2_decision_max_end_lap_dist_m:
            return None
        best = None
        for i in range(end_idx):
            start_s = self.history[i].lap_dist_m
            span = end_s - start_s
            if span < self.cfg.inner_window_min_dist_m or span > self.cfg.inner_window_max_dist_m:
                continue
            st = self._stats_between(i, end_idx)
            if self._is_inner_sig(start_s, end_s, st):
                if best is None or st[1] < best[1]:
                    best = st
        return best

    def update(
        self,
        total_dist_m: float,
        unwrapped_yaw_rad: float,
        speed_mps: float,
        angular_z_rps: float,
        det_right_active: bool,
        red_avoid_active: bool,
    ) -> ForkMapSnapshot:
        raw_s = max(0.0, total_dist_m - self.lap_start_dist_m)
        s_lap = max(0.0, raw_s + self.yellow_cal_offset_m)
        self._append_sample(s_lap, unwrapped_yaw_rad, speed_mps, angular_z_rps, red_avoid_active)

        if det_right_active and self.branch == "UNKNOWN":
            if self.cfg.fork1_min_lap_dist_m <= s_lap < self.cfg.fork1_max_lap_dist_m:
                if self.segment == "START_CORRIDOR":
                    self.segment = "FORK1_BRANCH"
            elif self.cfg.fork2_min_lap_dist_m <= s_lap <= self.cfg.fork2_decision_max_start_lap_dist_m and not self.det_window_active:
                self.det_window_active = True
                self.det_window_start_lap_dist_m = s_lap
                self.det_window_start_yaw_rad = unwrapped_yaw_rad
                self.segment = "FORK2_DECISION"

        if s_lap >= self.cfg.fork1_max_lap_dist_m and not self.fork1_passed:
            self.fork1_passed = True
            if self.branch == "UNKNOWN":
                self.segment = "TRANSIT_TO_FORK2"

        active_stats = (0.0, 0.0, 0.0, 0.0)
        if self.branch == "UNKNOWN":
            rolling = self._find_best_inner_window()
            if self.det_window_active:
                active_stats = self._window_since(self.det_window_start_lap_dist_m)
                if self._is_inner_sig(self.det_window_start_lap_dist_m, s_lap, active_stats):
                    self.branch = "INNER_SHORTCUT"
                elif s_lap >= (self.cfg.fork2_decision_max_end_lap_dist_m - 0.20) and active_stats[0] >= self.cfg.outer_confirm_window_dist_m and active_stats[1] > self.cfg.outer_confirm_net_dyaw_min_deg:
                    self.branch = "OUTER_PENINSULA"
                    self.det_window_active = False
            if self.branch == "UNKNOWN" and rolling is not None:
                self.branch = "INNER_SHORTCUT"
                active_stats = rolling
                self.det_window_active = False
            if self.branch == "UNKNOWN" and s_lap > self.cfg.fork2_decision_max_end_lap_dist_m:
                self.branch = "OUTER_PENINSULA"
                self.det_window_active = False
        elif len(self.history) >= 2:
            active_stats = self._window_since(max(0.0, s_lap - 0.70))

        arm = (self.branch == "INNER_SHORTCUT") and (s_lap <= self.cfg.inner_post_merge_lap_dist_m + 0.35)
        self.snap = ForkMapSnapshot(
            segment=self.segment,
            branch=self.branch,
            lap_index=self.lap_index,
            yellow_seen_count=self.yellow_seen_count,
            lap_dist_m=raw_s,
            calibrated_lap_dist_m=s_lap,
            window_dist_m=active_stats[0],
            window_net_dyaw_deg=active_stats[1],
            window_monotonicity=active_stats[2],
            window_avoid_ratio=active_stats[3],
            arm_tmerge=arm,
        )
        return self.snap


# ==============================================================================
# Bag timeline loader & scenario replay
# ==============================================================================

@dataclass
class TimelineEvent:
    ts: int
    kind: str  # odom | det | avoid | state | start | rosout
    data: object


def load_bag_laps(db_path: str) -> List[Dict]:
    conn = sqlite3.connect(db_path)
    topics = dict(conn.execute("SELECT name, id FROM topics").fetchall())
    wanted = {
        topics.get("/odom"): "odom",
        topics.get("/cmd_vel_detection"): "det",
        topics.get("/cmd_vel_avoid"): "avoid",
        topics.get("/line_follower/track_state"): "state",
        topics.get("/line_follower/start_cmd"): "start",
        topics.get("/rosout"): "rosout",
    }
    id_to_kind = {tid: k for tid, k in wanted.items() if tid is not None}
    if not any(k == "odom" for k in id_to_kind.values()):
        return []

    placeholders = ",".join("?" for _ in id_to_kind)
    rows = conn.execute(
        f"SELECT timestamp, topic_id, data FROM messages WHERE topic_id IN ({placeholders}) ORDER BY timestamp",
        tuple(id_to_kind.keys()),
    ).fetchall()

    events: List[TimelineEvent] = []
    for ts, tid, blob in rows:
        kind = id_to_kind[tid]
        raw = decompress_msg(bytes(blob))
        try:
            if kind == "odom":
                events.append(TimelineEvent(ts, kind, parse_cdr_odom(raw)))
            elif kind in ("det", "avoid"):
                events.append(TimelineEvent(ts, kind, parse_cdr_twist_lx_az(raw)))
            elif kind == "state":
                events.append(TimelineEvent(ts, kind, parse_cdr_string(raw)))
            elif kind == "start":
                events.append(TimelineEvent(ts, kind, parse_cdr_bool(raw)))
            elif kind == "rosout":
                msg_s = parse_cdr_rosout_msg(raw)
                if "[T-merge]" in msg_s or "New lap reset" in msg_s:
                    events.append(TimelineEvent(ts, kind, msg_s))
        except Exception:
            continue

    # Split into runs on start false->true after >=2.0s pause OR New lap reset log
    runs: List[List[TimelineEvent]] = []
    cur: List[TimelineEvent] = []
    last_false_ts: Optional[int] = None
    running_dist = 0.0
    prev_odom_ts: Optional[int] = None

    for ev in events:
        if ev.kind == "odom":
            _yaw, vx, _wz = ev.data
            if prev_odom_ts is not None:
                dt = (ev.ts - prev_odom_ts) * 1e-9
                if 0.0 < dt < 0.5:
                    running_dist += abs(vx) * dt
            prev_odom_ts = ev.ts
        elif ev.kind == "start":
            val = bool(ev.data)
            if not val:
                last_false_ts = ev.ts
            else:
                if cur and last_false_ts is not None and (ev.ts - last_false_ts) * 1e-9 >= 1.8 and running_dist >= 2.0:
                    runs.append(cur)
                    cur = []
                    running_dist = 0.0
                last_false_ts = None
        cur.append(ev)
    if cur:
        runs.append(cur)

    laps_out = []
    for idx, run in enumerate(runs, 1):
        odom_pts = []
        dist = 0.0
        prev_t = None
        prev_y = None
        unwrapped = 0.0
        tmerge_confirmed_rosout = False
        for ev in run:
            if ev.kind == "odom":
                yaw, vx, _wz = ev.data
                if prev_t is not None:
                    dt = (ev.ts - prev_t) * 1e-9
                    if 0.0 < dt < 0.5:
                        dist += abs(vx) * dt
                    dy = yaw - prev_y
                    while dy > math.pi:
                        dy -= 2.0 * math.pi
                    while dy < -math.pi:
                        dy += 2.0 * math.pi
                    unwrapped += dy
                prev_t = ev.ts
                prev_y = yaw
                odom_pts.append((dist, unwrapped))
            elif ev.kind == "rosout" and "Horizontal T-wall confirmed" in str(ev.data):
                tmerge_confirmed_rosout = True
        if dist < 5.0:
            continue

        def yaw_at(target_s: float) -> float:
            for s, y in odom_pts:
                if s >= target_s:
                    return y
            return odom_pts[-1][1]

        dy_f2 = math.degrees(yaw_at(3.90) - yaw_at(2.75))
        gt = "INNER_SHORTCUT" if (dy_f2 <= -50.0) else "OUTER_PENINSULA"
        laps_out.append({
            "lap_idx": idx,
            "events": run,
            "total_dist_m": dist,
            "f2_dyaw_deg": dy_f2,
            "gt": gt,
            "rosout_tmerge": tmerge_confirmed_rosout,
        })
    return laps_out


def replay_lap(run_events: List[TimelineEvent], fault_mode: str) -> Tuple[bool, bool, str, Optional[float], float]:
    """Return (baseline_armed, mapmem_armed, mapmem_branch, arm_s, min_arm_dyaw)."""
    mem = ForkMapMemoryPy()
    mem.reset_lap(0.0, 0.0, False)

    dist = 0.0
    prev_t = None
    prev_y = None
    unwrapped = 0.0

    last_det_ts = -1
    last_avoid_ts = -1
    last_yellow_ts = -1
    last_yellow_s = -10.0
    prev_state = "LOST"
    yellow_count = 0
    spurious_y3_injected = False

    baseline_armed = False
    mapmem_armed = False
    arm_s = None
    arm_dyaw = 0.0

    for ev in run_events:
        if ev.kind == "state":
            st = str(ev.data).strip().lower()
            if st == "yellow_line_detected" and prev_state != "yellow_line_detected":
                retrig = (dist - last_yellow_s) < 0.45 and last_yellow_s >= 0.0
                if not retrig:
                    if fault_mode == "fault_yellow1" and yellow_count >= 1:
                        pass
                    else:
                        yellow_count += 1
                        last_yellow_ts = ev.ts
                        last_yellow_s = dist
                        mem.on_yellow_line(dist)
            prev_state = st
        elif ev.kind == "det":
            _lx, az = ev.data
            if az <= -0.25 and fault_mode != "fault_det_none":
                last_det_ts = ev.ts
                if 2 <= yellow_count <= 3:
                    baseline_armed = True
        elif ev.kind == "avoid":
            lx, az = ev.data
            if abs(lx) > 0.01 or abs(az) > 0.05:
                last_avoid_ts = ev.ts
        elif ev.kind == "odom":
            yaw, vx, wz = ev.data
            if prev_t is not None:
                dt = (ev.ts - prev_t) * 1e-9
                if 0.0 < dt < 0.5:
                    dist += abs(vx) * dt
                dy = yaw - prev_y
                while dy > math.pi:
                    dy -= 2.0 * math.pi
                while dy < -math.pi:
                    dy += 2.0 * math.pi
                unwrapped += dy
            prev_t = ev.ts
            prev_y = yaw

            if fault_mode == "fault_yellow3" and not spurious_y3_injected and dist >= 1.35:
                spurious_y3_injected = True
                yellow_count += 1
                mem.on_yellow_line(dist)

            det_right_now = last_det_ts >= 0 and (ev.ts - last_det_ts) * 1e-9 <= 0.35
            avoid_now = last_avoid_ts >= 0 and (ev.ts - last_avoid_ts) * 1e-9 <= 0.15
            snap = mem.update(dist, unwrapped, vx, wz, det_right_now, avoid_now)
            if snap.arm_tmerge and not mapmem_armed:
                mapmem_armed = True
                arm_s = snap.calibrated_lap_dist_m
                arm_dyaw = snap.window_net_dyaw_deg

    return baseline_armed, mapmem_armed, mem.branch, arm_s, arm_dyaw


def main() -> int:
    parser = argparse.ArgumentParser(description="Offline ROS bag benchmark for ForkMapMemory")
    parser.add_argument(
        "bag_glob",
        nargs="?",
        default="/home/sunrise/aic_car_v2_20261126/recorded_bags/fork_*/*.db3",
        help="Glob for .db3 bag files (local or on car)",
    )
    args = parser.parse_args()

    dbs = sorted(glob.glob(args.bag_glob))
    if not dbs:
        print(f"No .db3 bags matched: {args.bag_glob}", file=sys.stderr)
        return 1

    modes = ["normal", "fault_yellow1", "fault_yellow3", "fault_det_none"]
    summary = {m: {"base_tp": 0, "base_fp": 0, "mm_tp": 0, "mm_fp": 0, "pos": 0, "neg": 0} for m in modes}

    print(f"Found {len(dbs)} db3 files matching {args.bag_glob}\n")
    for db in dbs:
        bag_name = os.path.basename(os.path.dirname(db))
        laps = load_bag_laps(db)
        for lap in laps:
            gt_inner = lap["gt"] == "INNER_SHORTCUT"
            row_parts = [f"{bag_name:44s} L{lap['lap_idx']} {lap['gt']:15s} ({lap['total_dist_m']:5.2f}m, F2={lap['f2_dyaw_deg']:6.1f}deg)"]
            for m in modes:
                b_arm, mm_arm, mm_branch, arm_s, arm_dyaw = replay_lap(lap["events"], m)
                st = summary[m]
                if gt_inner:
                    st["pos"] += 1
                    st["base_tp"] += int(b_arm)
                    st["mm_tp"] += int(mm_arm)
                else:
                    st["neg"] += 1
                    st["base_fp"] += int(b_arm)
                    st["mm_fp"] += int(mm_arm)
                if m == "normal":
                    s_str = f"@{arm_s:.2f}m" if arm_s is not None else "  ---  "
                    row_parts.append(f"| norm: base={int(b_arm)} mm={int(mm_arm)}({mm_branch:15s} {s_str} dy={arm_dyaw:5.1f})")
                else:
                    row_parts.append(f"| {m.replace('fault_','')}: b={int(b_arm)} mm={int(mm_arm)}")
            print(" ".join(row_parts))

    print("\n=== AGGREGATE BENCHMARK ===")
    exit_code = 0
    for m in modes:
        st = summary[m]
        p, n = max(1, st["pos"]), max(1, st["neg"])
        b_rec = 100.0 * st["base_tp"] / p
        mm_rec = 100.0 * st["mm_tp"] / p
        print(
            f"{m:14s}: pos={st['pos']:2d} neg={st['neg']:2d} | "
            f"Baseline TP={st['base_tp']:2d}/{st['pos']} ({b_rec:5.1f}%) FP={st['base_fp']} | "
            f"ForkMapMemory TP={st['mm_tp']:2d}/{st['pos']} ({mm_rec:5.1f}%) FP={st['mm_fp']}"
        )
        if st["mm_tp"] != st["pos"] or st["mm_fp"] != 0:
            exit_code = 1
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
