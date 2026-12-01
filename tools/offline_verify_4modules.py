#!/usr/bin/env python3
"""Offline verification of the 4 new opt-in modules against real local ROS2 bags.

NOTE: This script executes OFFLINE replay & image checks only. It does NOT
replace on-vehicle physical testing.
"""

from __future__ import annotations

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
    print(f"[SKIP] Missing dependency for offline verifier: {exc}")
    sys.exit(0)

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent
INCLUDE_DIR = REPO_ROOT / "src/line_follow_ws/src/line_follower/include"

RING_V7_BAG = REPO_ROOT / (
    "tools/rosbag_visualizer/.cache/car_bags/"
    "71626ff2b7ce367777c462619c2f3701-telemetry/"
    "ring_RING_GROUND_CONE_S062_V7_20261201_211641/"
    "ring_RING_GROUND_CONE_S062_V7_20261201_211641_0.db3"
)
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


def load_telemetry(db_path: pathlib.Path) -> list[tuple[float, float, float, float, float, float, int, int]]:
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
        odom.append((ts * 1e-9, x, y, yaw, vx, wz))

    cmd = []
    for ts, raw in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/cmd_vel_follower"],),
    ):
        b = _dec(raw)
        vx, _, _, _, _, wz = struct.unpack_from("<6d", b, 4)
        cmd.append((ts * 1e-9, vx, wz))

    states = []
    for ts, raw in cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/line_follower/track_state"],),
    ):
        b = _dec(raw)
        s, _ = _read_str(b, 4)
        states.append((ts * 1e-9, s))
    conn.close()

    t0 = odom[0][0]
    prev_raw = odom[0][3]
    unw = 0.0
    dist = 0.0
    ci = si = 0
    in_y = False
    yc = 0
    lap_started = False
    stopped_t = None
    rows = []
    for idx, (t, x, y, yaw, vx, _wz) in enumerate(odom):
        if idx > 0:
            ds = math.hypot(x - odom[idx - 1][1], y - odom[idx - 1][2])
            if ds < 0.25:
                dist += ds
            dy = yaw - prev_raw
            while dy > math.pi:
                dy -= 2.0 * math.pi
            while dy < -math.pi:
                dy += 2.0 * math.pi
            unw += dy
        prev_raw = yaw
        while ci + 1 < len(cmd) and cmd[ci + 1][0] <= t:
            ci += 1
        while si + 1 < len(states) and states[si + 1][0] <= t:
            si += 1
        cv = cmd[ci][1] if cmd else 0.0
        cw = cmd[ci][2] if cmd else 0.0
        st = states[si][1] if states else ""
        is_y = "yellow" in st.lower()
        y_evt = 0
        if is_y and not in_y:
            y_evt = 1
            yc += 1
        in_y = is_y
        reset_evt = 0
        if abs(vx) < 0.02 and cv < 0.02:
            if stopped_t is None:
                stopped_t = t
        else:
            if lap_started and stopped_t is not None and (t - stopped_t) > 1.8 and yc >= 3:
                reset_evt = 1
                yc = 0
            stopped_t = None
            lap_started = True
        rows.append((t - t0, dist, unw, vx, cv, cw, y_evt, reset_evt))
    return rows


CPP_REPLAY_SRC = r"""
#include "line_follower/ring_map_memory.hpp"
#include "line_follower/fork_map_memory.hpp"
#include "line_follower/line_lost_recovery.hpp"
#include "line_follower/dynamic_speed_planner.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <string>

using namespace line_follower;

int main(int argc, char ** argv) {
  const std::string kind = argv[1];
  const bool is_ring = (kind == "ring");
  std::ifstream ifs(argv[2]);
  double t, dist, yaw, vx, cv, cw;
  int y_evt, reset_evt;

  RingMapMemory rmap;
  ForkMapMemory fmap;
  LineLostRecovery rec;
  DynamicSpeedPlanner sp;

  int ycnt = 0, active = 0, synth_lost = 0, dir_match = 0, rejoins = 0, aborts = 0;
  double max_fin_prob = 0.0, min_fin_dist = 99.0;
  double base_sum = 0.0, plan_sum = 0.0, straight_sum = 0.0, curve_sum = 0.0;
  int n_str = 0, n_curv = 0, exit_boosts = 0;
  std::set<std::string> segments;
  bool rejoin_wait = false;

  while (ifs >> t >> dist >> yaw >> vx >> cv >> cw >> y_evt >> reset_evt) {
    if (reset_evt) {
      ycnt = 0;
      if (is_ring) rmap.reset_lap(dist, yaw, true);
      else fmap.reset_lap(dist, yaw, true);
      rec.reset();
      sp.reset();
    }
    if (y_evt) {
      ycnt++;
      if (is_ring) rmap.on_yellow_line(ycnt, dist);
      else fmap.on_yellow_line(ycnt, dist);
    }

    TrackMapSnapshot snap;
    if (is_ring) {
      TrackMapInput mi;
      mi.total_dist_m = dist; mi.unwrapped_yaw_rad = yaw; mi.linear_speed_mps = vx; mi.angular_z_rps = cw;
      snap = rmap.update(mi);
    } else {
      ForkMapInput fmi;
      fmi.total_dist_m = dist; fmi.unwrapped_yaw_rad = yaw; fmi.linear_speed_mps = vx; fmi.angular_z_rps = cw;
      snap = to_track_snapshot(fmap.update(fmi));
    }
    segments.insert(snap.segment_name);
    max_fin_prob = std::max(max_fin_prob, snap.finish_zone_likelihood);
    min_fin_dist = std::min(min_fin_dist, snap.dist_to_finish_m);

    const bool drop = (dist >= 1.50 && dist <= 1.75);
    LineLostStepInput li;
    li.now_sec = t; li.line_detected = !drop;
    li.near_error = std::clamp(-cw * 0.25, -1.0, 1.0);
    li.far_error = std::clamp(-cw * 0.35, -1.0, 1.0);
    li.nominal_speed_mps = cv; li.nominal_yaw_rps = cw;
    li.odom_valid = true; li.odom_total_dist_m = dist; li.odom_yaw_rad = yaw;
    li.map_hint_dir = snap.lost_line_recovery_hint_dir;
    li.map_hint_valid = (snap.map_type != TrackMapType::NONE);
    auto ld = rec.step(li);
    if (drop) {
      synth_lost++;
      if (ld.chosen_dir != 0 || ld.yaw * cw >= 0.0) dir_match++;
      rejoin_wait = true;
    }
    if (rejoin_wait && !drop && ld.phase == LineLostPhase::REJOIN_BLEND) {
      rejoins++; rejoin_wait = false;
    }
    if (ld.phase == LineLostPhase::SAFETY_ABORT) aborts++;

    DynamicSpeedInput si;
    si.now_sec = t; si.base_target_speed_mps = cv > 0.05 ? cv : 0.62;
    si.near_error = li.near_error; si.far_error = li.far_error; si.yaw_cmd_rps = cw;
    si.map_valid = true; si.map_speed_ratio = snap.pre_slowdown_target_speed_ratio;
    si.dist_to_next_landmark_m = snap.dist_to_next_landmark_m;
    si.next_landmark_target_speed_mps = snap.next_landmark_target_speed_mps;
    si.finish_zone_likelihood = snap.finish_zone_likelihood;
    si.dist_to_finish_m = snap.dist_to_finish_m;
    auto sd = sp.step(si);
    if (cv > 0.05) {
      active++;
      base_sum += cv; plan_sum += sd.speed_mps;
      if (std::abs(cw) < 0.25) { straight_sum += sd.speed_mps; n_str++; }
      else { curve_sum += sd.speed_mps; n_curv++; }
      if (sd.exit_boost_active) exit_boosts++;
    }
  }
  std::cout << "MAP_SEGMENTS=" << segments.size()
            << " FIN_PROB_MAX=" << max_fin_prob
            << " FIN_DIST_MIN=" << min_fin_dist
            << " LOST_DIR_MATCH=" << dir_match << "/" << synth_lost
            << " REJOINS=" << rejoins
            << " ABORTS=" << aborts
            << " BASE_AVG=" << (active ? base_sum / active : 0.0)
            << " PLAN_AVG=" << (active ? plan_sum / active : 0.0)
            << " STR_AVG=" << (n_str ? straight_sum / n_str : 0.0)
            << " CURV_AVG=" << (n_curv ? curve_sum / n_curv : 0.0)
            << " EXIT_BOOST=" << exit_boosts << "\n";
  return 0;
}
"""


def verify_fork_v4_multi_angle_end(db_path: pathlib.Path) -> tuple[int, int, int, int]:
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()
    topics = {name: tid for tid, name in cur.execute("SELECT id, name FROM topics")}
    ls_rows = [
        (ts, _read_str(_dec(d), 4)[0])
        for ts, d in cur.execute(
            "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
            (topics["/line_follower/track_state"],),
        )
    ]
    yellow_ts = [ts for ts, s in ls_rows if "yellow" in s.lower()]
    bursts: list[list[int]] = []
    for ts in yellow_ts:
        if not bursts or (ts - bursts[-1][-1]) / 1e9 > 1.0:
            bursts.append([ts])
        else:
            bursts[-1].append(ts)

    def detect_finish(img: np.ndarray) -> bool:
        h, w = img.shape[:2]
        fy0, fx0, fx1 = int(h * 0.30), int(w * 0.12), int(w * 0.88)
        cw = fx1 - fx0
        hsv = cv2.cvtColor(img[fy0:h, fx0:fx1], cv2.COLOR_BGR2HSV)
        blk = cv2.inRange(hsv, (0, 0, 0), (180, 95, 110))
        blu = cv2.inRange(hsv, (90, 65, 45), (135, 255, 255))
        wht = cv2.inRange(hsv, (0, 0, 100), (180, 65, 255))
        blk = cv2.morphologyEx(blk, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
        cnts, _ = cv2.findContours(blk, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for bc in cnts:
            if len(bc) < 4:
                continue
            (cx, cy), (wr, hr), ang = cv2.minAreaRect(bc)
            maj, minl = float(wr), float(hr)
            if maj < minl:
                maj, minl = minl, maj
                ang += 90.0
            while ang > 90.0:
                ang -= 180.0
            while ang < -90.0:
                ang += 180.0
            if maj < w * 0.24 or minl < 3.0 or maj / minl < 3.0 or abs(ang) > 35.0:
                continue
            pw = max(80, min(cw, int(maj * 0.72)))
            ph = max(64, min(120, int(h * 0.22)))
            rm = cv2.getRotationMatrix2D((cx, cy), ang, 1.0)
            rm[0, 2] += 0.5 * pw - cx
            rm[1, 2] += ph - 4.0 - cy
            pb = cv2.warpAffine(blu, rm, (pw, ph), flags=cv2.INTER_NEAREST)
            pw_m = cv2.warpAffine(wht, rm, (pw, ph), flags=cv2.INTER_NEAREST)
            rb = cv2.getRotationMatrix2D((cx, cy), ang, 1.0)
            rb[0, 2] += 0.5 * pw - cx
            rb[1, 2] += 4.0 - cy
            bb = cv2.warpAffine(blu, rb, (pw, 24), flags=cv2.INTER_NEAREST)
            if cv2.countNonZero(bb) / (pw * 24.0) > 0.25:
                continue
            e1 = ph - 2
            while e1 > 4 and cv2.countNonZero(pb[e1 : e1 + 1, :]) / pw < 0.30:
                e1 -= 1
            e0 = e1
            miss = 0
            for r in range(e1 - 1, -1, -1):
                if cv2.countNonZero(pb[r : r + 1, :]) / pw >= 0.30:
                    e0 = r
                    miss = 0
                else:
                    miss += 1
                    if miss >= 3:
                        break
            eh = e1 - e0
            if eh < 16:
                continue
            eb, ew = pb[e0:e1, 0:pw], pw_m[e0:e1, 0:pw]
            ba = max(1.0, float(eh * pw))
            if cv2.countNonZero(eb) / ba < 0.36 or cv2.countNonZero(ew) / ba > 0.45:
                continue
            nlbl, _, stats, _ = cv2.connectedComponentsWithStats(ew, 8)
            blobs = sum(
                1
                for k in range(1, nlbl)
                if 12 <= stats[k, 4] <= 0.35 * ba
                and stats[k, 2] <= 0.45 * pw
                and stats[k, 3] >= max(4, int(eh * 0.14))
            )
            tr = max((int(np.sum((ew[r, 1:] != 0) != (ew[r, :-1] != 0))) for r in range(eh // 6, (eh * 5) // 6)), default=0)
            if blobs >= 2 and tr >= 6:
                return True
        return False

    img_rows = cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp",
        (topics["/image_raw"],),
    ).fetchall()
    conn.close()

    # Check Lap 1 Y4 burst (index 3) + Lap 2 Y4 burst (index 6) + non-finish Y3 bursts (indices 2, 5)
    h0 = hp = hm = y3_fp = 0
    for bi in [2, 3, 5, 6]:
        b = bursts[bi]
        bs, be = b[0] - int(1e9), b[-1] + int(1.5e9)
        for ts, raw in img_rows:
            if bs <= ts <= be:
                dec = _dec(raw)
                img = np.frombuffer(dec[-921600:], dtype=np.uint8).reshape((480, 640, 3))
                d0 = detect_finish(img)
                dp = detect_finish(cv2.warpAffine(img, cv2.getRotationMatrix2D((320, 240), 20, 1), (640, 480), borderMode=cv2.BORDER_REPLICATE))
                dm = detect_finish(cv2.warpAffine(img, cv2.getRotationMatrix2D((320, 240), -20, 1), (640, 480), borderMode=cv2.BORDER_REPLICATE))
                if bi in (3, 6):
                    h0 += int(d0)
                    hp += int(dp)
                    hm += int(dm)
                else:
                    y3_fp += int(d0) + int(dp) + int(dm)
    return h0, hp, hm, y3_fp


def main() -> int:
    print("=== OFFLINE 4-MODULE VERIFICATION (NOT PHYSICAL CAR TEST) ===")
    with tempfile.TemporaryDirectory() as tmpdir:
        tmp = pathlib.Path(tmpdir)
        cpp = tmp / "replay.cpp"
        exe = tmp / "replay"
        cpp.write_text(CPP_REPLAY_SRC, encoding="utf-8")
        subprocess.check_call(
            ["g++", "-std=c++17", "-O2", "-I", str(INCLUDE_DIR), str(cpp), "-o", str(exe)]
        )

        for label, kind, bag in [
            ("Ring V7 (2 laps)", "ring", RING_V7_BAG),
            ("Fork V4 (2 laps)", "fork", FORK_V4_BAG),
            ("Fork V9 (inner+T)", "fork", FORK_V9_BAG),
        ]:
            if not bag.exists():
                print(f"[MISSING] {bag}")
                continue
            rows = load_telemetry(bag)
            stream = tmp / f"{kind}.txt"
            stream.write_text(
                "\n".join(
                    f"{t:.4f} {d:.4f} {y:.4f} {vx:.4f} {cv:.4f} {cw:.4f} {ye} {re}"
                    for (t, d, y, vx, cv, cw, ye, re) in rows
                ),
                encoding="utf-8",
            )
            out = subprocess.check_output([str(exe), kind, str(stream)], text=True).strip()
            print(f"[{label}] {out}")

    if FORK_V4_BAG.exists():
        h0, hp, hm, y3_fp = verify_fork_v4_multi_angle_end(FORK_V4_BAG)
        print(
            f"[Fork V4 Multi-Angle END OpenCV] L1+L2 Finish hits: 0deg={h0}, +20deg={hp}, -20deg={hm}; Y3 false_positives={y3_fp}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
