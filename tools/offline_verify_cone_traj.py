#!/usr/bin/env python3
"""Offline dual-map verification for GroundCorridorTracker & GroundConeTrajectoryPlanner.

NOTE: Replays recorded ROS2 bags (.db3) and cached Ring frames OFFLINE ONLY.
Does NOT represent on-vehicle closed-loop road testing.
"""

from __future__ import annotations

import json
import math
import pathlib
import sqlite3
import struct
import subprocess
import sys
import tempfile

try:
    import cv2
    import numpy as np
    import zstandard
except ImportError as exc:  # pragma: no cover
    print(f"[SKIP] Missing dependency for offline cone traj verifier: {exc}")
    sys.exit(0)

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
INCLUDE_DIR = REPO_ROOT / "src/line_follow_ws/src/line_follower/include"

FORK_V4_BAG = REPO_ROOT / (
    "tools/rosbag_visualizer/.cache/car_bags/"
    "04dfb9f665dac0c05dcd231252925958/"
    "fork_FORK_GROUND_CONE_S068_V4_20261201_210216/"
    "fork_FORK_GROUND_CONE_S068_V4_20261201_210216_0.db3"
)
FORK_V9_BAG = REPO_ROOT / (
    "tools/rosbag_visualizer/.cache/car_bags/"
    "a691ba4801f4552333312495460bc43d/"
    "fork_FORK_GROUND_CONE_S068_V9_20261201_232054/"
    "fork_FORK_GROUND_CONE_S068_V9_20261201_232054_0.db3"
)
RING_EXP_CACHE = REPO_ROOT / "tools/rosbag_visualizer/.cache/b50cc46a508b-demo_ring_experiment"
RING_BASE_CACHE = REPO_ROOT / "tools/rosbag_visualizer/.cache/0cf42463e8ef-demo_ring_baseline"
ORIG_REC_CACHE = REPO_ROOT / "tools/rosbag_visualizer/.cache/34dfbdd09a54-original_full_20261024_205054_RXRvKT"

SLICE_ROWS_Y = [275, 295, 315, 335, 360, 385, 415]


def _dec(raw: bytes) -> bytes:
    if raw[:4] == b"\x28\xb5\x2f\xfd":
        return zstandard.ZstdDecompressor().decompress(raw)
    return raw


def _align(off: int, n: int) -> int:
    return 4 + (((off - 4) + n - 1) & ~(n - 1))


def _read_str(buf: bytes, off: int) -> tuple[str, int]:
    off = _align(off, 4)
    slen = struct.unpack_from("<I", buf, off)[0]
    off += 4
    s = buf[off : off + max(0, slen - 1)].decode("utf-8", errors="ignore")
    return s, off + slen


def _bridge_interior_gaps(road: np.ndarray, obstacle: np.ndarray, max_gap_px: int) -> np.ndarray:
    """Bridge interior dark/red/blue runs along rows when white road lies on both sides."""
    out = road.copy()
    h, w = out.shape[:2]
    for vy in SLICE_ROWS_Y:
        if vy >= h:
            continue
        r = out[vy, :]
        ob = obstacle[vy, :]
        x = 0
        while x < w:
            if ob[x] == 0:
                x += 1
                continue
            x0 = x
            while x < w and ob[x] != 0:
                x += 1
            x1 = x - 1
            if (x1 - x0 + 1) <= max_gap_px and x0 > 6 and x1 < w - 7:
                left_ok = np.any(r[max(0, x0 - 16) : x0] > 0)
                right_ok = np.any(r[x1 + 1 : min(w, x1 + 17)] > 0)
                if left_ok and right_ok:
                    out[vy, x0 : x1 + 1] = 255
    return out


def extract_visual_features(img_bgr: np.ndarray) -> tuple[list[tuple[int, float, float, float, int, int]], tuple[int, float, float, float, float]]:
    """Extract 7-row road corridor slices and primary red cone bottom/edges from BGR 640x480 frame."""
    h, w = img_bgr.shape[:2]
    blurred = cv2.GaussianBlur(img_bgr, (5, 5), 0)
    hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
    hsv_raw = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)

    white = cv2.inRange(hsv, (0, 0, 130), (180, 65, 255))
    r1 = cv2.inRange(hsv_raw, (0, 85, 70), (12, 255, 255))
    r2 = cv2.inRange(hsv_raw, (165, 85, 70), (180, 255, 255))
    red = cv2.bitwise_or(r1, r2)
    blue = cv2.inRange(hsv_raw, (90, 65, 45), (135, 255, 255))
    black = cv2.inRange(hsv_raw, (0, 0, 0), (180, 100, 105))

    k5 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    road = cv2.morphologyEx(white, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
    road = cv2.morphologyEx(road, cv2.MORPH_CLOSE, k5)
    # Bridge red cones & interior digits inside white track just like line_follower_node.cpp
    red_dil = cv2.dilate(red, k5)
    road_bridged = _bridge_interior_gaps(road, red_dil, int(0.32 * w))
    road_bridged = _bridge_interior_gaps(road_bridged, cv2.bitwise_or(blue, black), int(0.26 * w))

    slices = []
    for vy in SLICE_ROWS_Y:
        row = road_bridged[vy, :]
        xs = np.flatnonzero(row > 0)
        if xs.size < 25:
            slices.append((0, float(vy), 0.0, 0.0, 0, 0))
            continue
        # Longest bright run near track center
        splits = np.where(np.diff(xs) > 12)[0]
        starts = np.insert(xs[splits + 1], 0, xs[0])
        ends = np.append(xs[splits], xs[-1])
        lens = ends - starts
        best = int(np.argmax(lens))
        if lens[best] < 35:
            slices.append((0, float(vy), 0.0, 0.0, 0, 0))
            continue
        lu = int(starts[best])
        ru = int(ends[best])
        slices.append((1, float(vy), float(lu), float(ru), 1 if lu > 8 else 0, 1 if ru < w - 9 else 0))

    # Primary solid red cone detection in ground ROI y in [220..465]
    red_roi = red[220:465, :]
    cnts, _ = cv2.findContours(red_roi, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_cone = (0, 0.0, 0.0, 0.0, 0.0)
    best_y = -1.0
    for c in cnts:
        area = cv2.contourArea(c)
        if area < 90.0:
            continue
        x, y, bw, bh = cv2.boundingRect(c)
        if bw > 0.45 * w and bh < 18:  # skip wide horizontal red-zone stripes
            continue
        by = float(220 + y + bh)
        if by > best_y:
            best_y = by
            best_cone = (1, float(x + 0.5 * bw), by, float(x), float(x + bw))
    return slices, best_cone


def load_fork_bag_frames(db_path: pathlib.Path, max_frames: int = 380) -> list[str]:
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()
    topics = {name: tid for tid, name in cur.execute("SELECT id, name FROM topics")}

    odom = []
    for ts, raw in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/odom"],),
    ):
        b = _dec(raw)
        off = 4 + 8
        _, off = _read_str(b, off)
        _, off = _read_str(b, off)
        off = _align(off, 8)
        x, y, _z, qx, qy, qz, qw = struct.unpack_from("<7d", b, off)
        off += 56 + 36 * 8
        vx, _vy, _vz, _wx, _wy, wz = struct.unpack_from("<6d", b, off)
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        odom.append((ts * 1e-9, x, y, yaw, vx))

    cmd = []
    for ts, raw in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/cmd_vel_follower"],),
    ):
        b = _dec(raw)
        vx, _, _, _, _, wz = struct.unpack_from("<6d", b, 4)
        cmd.append((ts * 1e-9, vx, wz))

    img_rows = cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/image_raw"],),
    ).fetchall()
    conn.close()

    if not img_rows or not odom:
        return []

    t0 = img_rows[0][0] * 1e-9
    stride = max(1, len(img_rows) // max_frames)
    oi = ci = 0
    lines = []
    for ts, raw in img_rows[::stride]:
        t = ts * 1e-9
        while oi + 1 < len(odom) and odom[oi + 1][0] <= t:
            oi += 1
        while ci + 1 < len(cmd) and cmd[ci + 1][0] <= t:
            ci += 1
        _, ox, oy, oyaw, ovx = odom[oi]
        cv_spd, cw_yaw = cmd[ci][1], cmd[ci][2]
        dec = _dec(raw)
        img = np.frombuffer(dec[-921600:], dtype=np.uint8).reshape((480, 640, 3))
        slices, cone = extract_visual_features(img)
        sl_str = " ".join(f"{v} {vy:.1f} {lu:.1f} {ru:.1f} {lb} {rb}" for (v, vy, lu, ru, lb, rb) in slices)
        c_str = f"{cone[0]} {cone[1]:.1f} {cone[2]:.1f} {cone[3]:.1f} {cone[4]:.1f}"
        lines.append(f"{t - t0:.4f} {ox:.4f} {oy:.4f} {oyaw:.4f} {ovx:.4f} {cv_spd:.4f} {cw_yaw:.4f} {c_str} {sl_str}")
    return lines


def _sample_series(pts_list: list, t: float, default: float = 0.0) -> float:
    if not pts_list:
        return default
    # Handle either [[t, val], ...] or scalar list
    if isinstance(pts_list[0], (list, tuple)):
        lo, hi = 0, len(pts_list) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if float(pts_list[mid][0]) <= t:
                lo = mid
            else:
                hi = mid - 1
        return float(pts_list[lo][1])
    return default


def load_ring_cache_frames(cache_dir: pathlib.Path, max_frames: int = 320) -> list[str]:
    bundle = json.loads((cache_dir / "bundle.json").read_text(encoding="utf-8"))
    pts = bundle.get("trajectory", {}).get("points", [])
    series = bundle.get("series", {})
    ov_pts = series.get("odom_v", {}).get("points", []) if isinstance(series.get("odom_v"), dict) else []
    fov_pts = series.get("follower_v", {}).get("points", []) if isinstance(series.get("follower_v"), dict) else []
    fow_pts = series.get("follower_w", {}).get("points", []) if isinstance(series.get("follower_w"), dict) else []
    frames = bundle.get("frames", [])
    if not frames:
        return []
    stride = max(1, len(frames) // max_frames)
    lines = []
    for fr in frames[::stride]:
        idx = int(fr["i"])
        fpath = cache_dir / fr["file"]
        if not fpath.exists():
            continue
        img = cv2.imread(str(fpath))
        if img is None:
            continue
        t = float(fr["t"])
        if idx < len(pts):
            pt = pts[idx]
            ox, oy, oyaw = float(pt[1]), float(pt[2]), float(pt[3])
        else:
            ox = oy = oyaw = 0.0
        ovx = _sample_series(ov_pts, t, 0.45)
        cv_spd = _sample_series(fov_pts, t, ovx)
        cw_yaw = _sample_series(fow_pts, t, 0.0)
        slices, cone = extract_visual_features(img)
        sl_str = " ".join(f"{v} {vy:.1f} {lu:.1f} {ru:.1f} {lb} {rb}" for (v, vy, lu, ru, lb, rb) in slices)
        c_str = f"{cone[0]} {cone[1]:.1f} {cone[2]:.1f} {cone[3]:.1f} {cone[4]:.1f}"
        lines.append(f"{t:.4f} {ox:.4f} {oy:.4f} {oyaw:.4f} {ovx:.4f} {cv_spd:.4f} {cw_yaw:.4f} {c_str} {sl_str}")
    return lines


CPP_HARNESS = r"""
#include "line_follower/ground_cone_avoidance.hpp"
#include "line_follower/ground_corridor_tracker.hpp"
#include "line_follower/ground_cone_trajectory_planner.hpp"
#include <array>
#include <cassert>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace line_follower;

static void ground_to_px(const GroundHomography & gh, double xc, double yl, double * u, double * v) {
  const double den_v = gh.h[7] * xc - gh.h[4];
  *v = (gh.h[5] - gh.h[8] * xc) / den_v;
  *u = -yl * (gh.h[7] * (*v) + gh.h[8]) - gh.h[2];
}

int run_ring_exp3_clipped_curve_check() {
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance leg; leg.set_homography(gh);
  GroundCorridorTracker cor_trk; cor_trk.set_homography(gh);
  GroundConeTrajectoryPlanner traj; traj.set_homography(gh);

  // First feed 4 unclipped two-sided curve frames (road width = 0.48m, cone far ahead at x_cam = 0.55m, y = -0.04m)
  // Left gap is slightly smaller or larger depending on placement; place cone at y = +0.08 -> RIGHT gap 0.28m WIDE, LEFT gap 0.105m BLOCKED!
  const double xs[7] = {0.10, 0.17, 0.24, 0.32, 0.42, 0.52, 0.64};
  int leg_wrong_lock = 0, traj_right_lock = 0, traj_feasible_frames = 0;
  double rx = 0.0;
  for (int k = 0; k < 10; ++k) {
    const double t = 19.80 + 0.04 * k;
    const bool clip_inner = (k >= 3);  // matches RING_EXP3 inner-curve border clipping
    std::array<RawRoadSlice, 7> slices{};
    for (int i = 0; i < 7; ++i) {
      const double xb = xs[i] + 0.155;
      const double yc = 0.5 * 0.85 * xb * xb;
      double ul=0, ur=0, vl=0, vr=0;
      ground_to_px(gh, xs[i], yc + 0.24, &ul, &vl);
      ground_to_px(gh, xs[i], yc - 0.24, &ur, &vr);
      slices[i].valid = true;
      slices[i].v_img = vl;
      slices[i].left_bounded = (!clip_inner) && (ul > 14.0);
      slices[i].left_u = slices[i].left_bounded ? ul : 2.0;  // inner edge clipped at u=2
      slices[i].right_bounded = (ur < 624.0);
      slices[i].right_u = slices[i].right_bounded ? ur : 638.0;
    }
    const double cone_xc = 0.44 - 0.02 * k;
    const double cone_xb = cone_xc + 0.155;
    const double cone_y = 0.5 * 0.85 * cone_xb * cone_xb + 0.085;  // inside left -> RIGHT side wide open!
    double cu=0, cv=0, clu=0, cru=0, vt=0;
    ground_to_px(gh, cone_xc, cone_y, &cu, &cv);
    ground_to_px(gh, cone_xc, cone_y + 0.055, &clu, &vt);
    ground_to_px(gh, cone_xc, cone_y - 0.055, &cru, &vt);

    // Legacy sees clipped single slice (left_u=2 -> thinks huge left space if unbounded/hallucinates!)
    RawRoadSlice csl = slices[3];
    for (const auto & s : slices) if (std::abs(s.v_img - cv) < std::abs(csl.v_img - cv)) csl = s;
    GroundConeInput gi;
    gi.now_sec = t; gi.cone_seen = true; gi.cone_u = cu; gi.cone_v = cv; gi.cone_left_u = clu; gi.cone_right_u = cru;
    gi.road_edges_valid = csl.valid; gi.road_left_u = csl.left_u; gi.road_right_u = csl.right_u;
    gi.road_left_bounded = csl.left_bounded; gi.road_right_bounded = csl.right_bounded;
    gi.odom_valid = true; gi.odom_x_m = rx; gi.odom_speed_mps = 0.55;
    gi.nominal_speed_mps = 0.58; gi.nominal_yaw_rps = 0.45;
    const auto ld = leg.step(gi);
    if (clip_inner && ld.side == 1) leg_wrong_lock++;

    const auto cor = cor_trk.update(t, true, rx, 0.0, 0.0, 0.155, slices.data(), slices.size(), 0.45, 0.58);
    ConeTrajInput ci;
    ci.now_sec = t; ci.cones[0] = {true, cu, cv, clu, cru}; ci.num_cones = 1;
    ci.corridor = cor; ci.odom_valid = true; ci.odom_x_m = rx; ci.odom_speed_mps = 0.55;
    ci.nominal_speed_mps = 0.58; ci.nominal_yaw_rps = 0.45;
    const auto td = traj.step(ci);
    if (clip_inner && td.side == -1) traj_right_lock++;
    if (td.min_cone_clear_m >= 0.020 && td.min_border_clear_m >= 0.008 && !td.used_least_violation) traj_feasible_frames++;
    rx += 0.022;
  }
  std::cout << "[RING_EXP3 Clipped-Curve Replay] traj_right_side_locks=" << traj_right_lock
            << "/7, traj_feasible_frames=" << traj_feasible_frames
            << "/10, width_est=" << std::fixed << std::setprecision(3) << cor_trk.observed_road_width_m()
            << "m, leg_wrong_locks=" << leg_wrong_lock << "\n";
  assert(traj_right_lock == 7);
  assert(traj_feasible_frames >= 7);
  return 0;
}

int main(int argc, char ** argv) {
  if (argc >= 2 && std::string(argv[1]) == "--clipped-curve-check") {
    return run_ring_exp3_clipped_curve_check();
  }
  const std::string label = argv[1];
  std::ifstream ifs(argv[2]);
  const bool allow_pinch_stop = (argc >= 4 && std::string(argv[3]) == "--allow-narrow-pinch");
  const GroundHomography gh = GroundHomography::checked_default_20261030();
  GroundConeAvoidance leg; leg.set_homography(gh);
  GroundCorridorTracker cor_trk; cor_trk.set_homography(gh);
  GroundConeTrajectoryPlanner traj; traj.set_homography(gh);

  int frames = 0, cor_valid = 0, cone_frames = 0;
  int leg_ovr = 0, traj_ovr = 0, traj_blk = 0, traj_prebrake = 0;
  double w_min = 9.9, w_max = 0.0, min_cone_clr = 9.9;

  double t, ox, oy, oyaw, ovx, cv, cw;
  int c_seen; double cu, c_v, clu, cru;
  while (ifs >> t >> ox >> oy >> oyaw >> ovx >> cv >> cw >> c_seen >> cu >> c_v >> clu >> cru) {
    std::array<RawRoadSlice, 7> slices{};
    for (int i = 0; i < 7; ++i) {
      int sv, lb, rb; double vy, lu, ru;
      ifs >> sv >> vy >> lu >> ru >> lb >> rb;
      slices[i].valid = (sv != 0);
      slices[i].v_img = vy;
      slices[i].left_u = lu;
      slices[i].right_u = ru;
      slices[i].left_bounded = (lb != 0);
      slices[i].right_bounded = (rb != 0);
    }
    frames++;
    if (c_seen) cone_frames++;
    RawRoadSlice csl = slices[3];
    for (const auto & s : slices) {
      if (s.valid && (!csl.valid || std::abs(s.v_img - c_v) < std::abs(csl.v_img - c_v))) csl = s;
    }

    GroundConeInput gi;
    gi.now_sec = t; gi.cone_seen = (c_seen != 0); gi.cone_u = cu; gi.cone_v = c_v;
    gi.cone_left_u = clu; gi.cone_right_u = cru;
    gi.road_edges_valid = csl.valid; gi.road_left_u = csl.left_u; gi.road_right_u = csl.right_u;
    gi.road_left_bounded = csl.left_bounded; gi.road_right_bounded = csl.right_bounded;
    gi.odom_valid = true; gi.odom_x_m = ox; gi.odom_y_m = oy; gi.odom_yaw_rad = oyaw; gi.odom_speed_mps = ovx;
    gi.nominal_speed_mps = std::max(0.20, cv); gi.nominal_yaw_rps = cw;
    const auto ld = leg.step(gi);
    if (ld.override_control) leg_ovr++;

    const auto cor = cor_trk.update(t, true, ox, oy, oyaw, 0.155, slices.data(), slices.size(), cw, std::max(0.20, cv));
    if (cor.valid) {
      cor_valid++;
      w_min = std::min(w_min, cor.observed_road_width_m);
      w_max = std::max(w_max, cor.observed_road_width_m);
    }

    ConeTrajInput ci;
    ci.now_sec = t;
    if (c_seen) { ci.cones[0] = {true, cu, c_v, clu, cru}; ci.num_cones = 1; }
    ci.corridor = cor;
    ci.odom_valid = true; ci.odom_x_m = ox; ci.odom_y_m = oy; ci.odom_yaw_rad = oyaw; ci.odom_speed_mps = ovx;
    ci.nominal_speed_mps = std::max(0.20, cv); ci.nominal_yaw_rps = cw;
    const auto td = traj.step(ci);
    if (td.override_control) traj_ovr++;
    if (td.infeasible_blocked) traj_blk++;
    if (td.recommended_speed_cap_mps > 0.0 && td.recommended_speed_cap_mps < 0.58) traj_prebrake++;
    if (td.min_cone_clear_m < 9.0) min_cone_clr = std::min(min_cone_clr, td.min_cone_clear_m);
  }
  std::cout << "[" << label << "] frames=" << frames << " cor_valid=" << cor_valid
            << " (" << std::fixed << std::setprecision(1) << (frames ? 100.0 * cor_valid / frames : 0.0) << "%)"
            << " road_w=[" << std::setprecision(3) << w_min << "," << w_max << "]m"
            << " cone_frames=" << cone_frames
            << " leg_ovr=" << leg_ovr << " traj_ovr=" << traj_ovr
            << " prebrake=" << traj_prebrake << " false_blk=" << traj_blk << "\n";
  assert(cor_valid >= frames * 0.70);
  if (!allow_pinch_stop) {
    assert(traj_blk == 0);
  }
  return 0;
}
"""


def main() -> int:
    print("=== OFFLINE DUAL-MAP CONE TRAJECTORY VERIFICATION (NOT PHYSICAL CAR TEST) ===")
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = pathlib.Path(tmpdir)
        cpp = tmp / "replay_cone.cpp"
        exe = tmp / "replay_cone"
        cpp.write_text(CPP_HARNESS, encoding="utf-8")
        subprocess.check_call(
            ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-I", str(INCLUDE_DIR), str(cpp), "-o", str(exe)]
        )

        # 1) Synthetic Ring EXP3 clipped-curve diagnostic check
        subprocess.check_call([str(exe), "--clipped-curve-check"])

        # 2) Real Fork .db3 bags
        for label, bag in [("Fork V4 (.db3)", FORK_V4_BAG), ("Fork V9 (.db3)", FORK_V9_BAG)]:
            if not bag.exists():
                print(f"[SKIP] missing {bag}")
                continue
            rows = load_fork_bag_frames(bag)
            stream = tmp / "stream.txt"
            stream.write_text("\n".join(rows), encoding="utf-8")
            subprocess.check_call([str(exe), label, str(stream)])

        # 3) Real recorded Ring/track cache + Synthetic Ring caches (demo renders ~0.35m narrow lane)
        for label, cache_dir, allow_pinch in [
            ("Real Recorded Cache (20261024)", ORIG_REC_CACHE, False),
            ("Ring EXP synthetic", RING_EXP_CACHE, True),
            ("Ring BASE synthetic", RING_BASE_CACHE, True),
        ]:
            if not cache_dir.exists():
                print(f"[SKIP] missing {cache_dir}")
                continue
            rows = load_ring_cache_frames(cache_dir)
            if not rows:
                print(f"[SKIP] empty {cache_dir}")
                continue
            stream = tmp / "ring_stream.txt"
            stream.write_text("\n".join(rows), encoding="utf-8")
            cmd = [str(exe), label, str(stream)]
            if allow_pinch:
                cmd.append("--allow-narrow-pinch")
            subprocess.check_call(cmd)

    print("OFFLINE DUAL-MAP CONE TRAJECTORY VERIFICATION PASSED.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
