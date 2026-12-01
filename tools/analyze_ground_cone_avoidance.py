#!/usr/bin/env python3
"""Offline ROS2 Bag visual+odom replay benchmark for GroundConeAvoidance.

Compares recorded baseline behavior vs GroundConeAvoidance (1:1 Python mirror of
include/line_follower/ground_cone_avoidance.hpp) across both Ring and Fork bags,
including the historical ConeSweptClearance abort bag (RING_CONE_SWEPT_S062)
and Fork corner/edge-cone regression bags (FORK_S054_SHADOW, V2, FORK_S064_SHADOW).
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
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


def _load_zstd():
    for cand in (
        ctypes.util.find_library("zstd"),
        "libzstd.so.1",
        "/opt/homebrew/lib/libzstd.dylib",
        "/usr/lib/aarch64-linux-gnu/libzstd.so.1",
    ):
        if not cand:
            continue
        try:
            lib = ctypes.CDLL(cand)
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


def dec(blob: bytes) -> bytes:
    if blob[:4] == b"\x28\xb5\x2f\xfd":
        if _ZSTD is None:
            raise RuntimeError("libzstd missing")
        sz = _ZSTD.ZSTD_getFrameContentSize(blob, len(blob))
        buf = ctypes.create_string_buffer(sz)
        _ZSTD.ZSTD_decompress(buf, sz, blob, len(blob))
        return buf.raw
    return blob


def _align(pos: int, a: int) -> int:
    return 4 + (((pos - 4) + a - 1) & ~(a - 1))


def parse_odom(raw: bytes) -> Tuple[float, float, float, float, float]:
    pos = 4 + 8
    flen = struct.unpack_from("<I", raw, pos)[0]
    pos = _align(pos + 4 + flen, 4)
    cflen = struct.unpack_from("<I", raw, pos)[0]
    pos = _align(pos + 4 + cflen, 8)
    x, y, _z, qx, qy, qz, qw = struct.unpack_from("<7d", raw, pos)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    vx = struct.unpack_from("<d", raw, pos + 344)[0]
    wz = struct.unpack_from("<d", raw, pos + 344 + 40)[0]
    return x, y, yaw, vx, wz


def parse_twist(raw: bytes) -> Tuple[float, float]:
    return struct.unpack_from("<d", raw, 4)[0], struct.unpack_from("<d", raw, 4 + 40)[0]


def parse_point(raw: bytes) -> Tuple[float, float, float]:
    return struct.unpack_from("<3d", raw, 4)


def parse_bool(raw: bytes) -> bool:
    return bool(raw[4])


# ==============================================================================
# 1:1 Mirror of GroundHomography & GroundConeAvoidance
# ==============================================================================

class GroundHomographyPy:
    def __init__(self) -> None:
        self.h = [
            1.0, 0.0, -340.5,
            0.0, -0.45784440290729594, 429.4079449372339,
            0.0, 8.890323406527243, -1607.002988683968,
        ]
        self.width = 640
        self.height = 480
        self.front_offset_m = 0.155
        self.range_near_m = 0.10
        self.range_far_m = 0.65
        self.error_m = 0.02

    def pixel_to_ground(self, u: float, v: float) -> Optional[Tuple[float, float]]:
        h = self.h
        den = h[6] * u + h[7] * v + h[8]
        if not (den > 1e-6):
            return None
        gx_right = (h[0] * u + h[1] * v + h[2]) / den
        gy_fwd = (h[3] * u + h[4] * v + h[5]) / den
        if not (math.isfinite(gx_right) and math.isfinite(gy_fwd) and 0.05 <= gy_fwd <= 1.50):
            return None
        return gy_fwd, -gx_right

    def uncertainty_at(self, x_cam: float) -> float:
        return self.error_m + 0.03 * max(0.0, x_cam - self.range_far_m)


@dataclass
class GroundConeDecisionPy:
    phase: str = "IDLE"
    override: bool = False
    side: int = 0
    speed: float = 0.0
    yaw: float = 0.0
    cone_x: float = 0.0
    cone_y: float = 0.0
    left_gap: float = 0.0
    right_gap: float = 0.0
    margin: float = 0.0
    reason: str = "idle"


class GroundConeAvoidancePy:
    def __init__(self) -> None:
        self.hom = GroundHomographyPy()
        self.vhw = 0.095
        self.front_ov = 0.155
        self.rear_ov = 0.120
        self.safety_margin = 0.025
        self.rear_clear_margin = 0.055
        self.max_lat_accel = 0.38
        self.recovery_sec = 0.45
        self.preview_max_x = 0.88
        self.lock_dist = 0.62
        self.min_speed = 0.22
        self.max_speed = 0.54
        self.tight_speed = 0.26
        self.max_kappa = 3.8
        self.max_yaw = 1.45
        self.max_slew = 5.5
        self.reset()

    def reset(self) -> None:
        self.phase = "IDLE"
        self.side = 0
        self.preview_side = 0
        self.hits = 0
        self.clear_votes = 0
        self.cone_world = None
        self.cone_r = 0.065
        self.consumed_world = None
        self.last_seen_t = -1.0
        self.rec_start_t = -1.0
        self.last_t = -1.0
        self.last_lane = None
        self.road_w = 0.47
        self.last_yaw = 0.0
        self.last_avoid_yaw = 0.0

    def step(
        self, now: float, cone_seen: bool, cone_u: float, cone_v: float,
        cone_lu: float, cone_ru: float, edges_valid: bool, rl_u: float, rr_u: float,
        rl_b: bool, rr_b: bool, ox: float, oy: float, oyaw: float, ospeed: float,
        nom_v: float, nom_w: float, target_u: float, target_valid: bool
    ) -> GroundConeDecisionPy:
        out = GroundConeDecisionPy(speed=nom_v, yaw=nom_w)
        dt = max(0.015, min(0.12, now - self.last_t)) if self.last_t > 0.0 else 0.04
        self.last_t = now
        cy, sy = math.cos(oyaw), math.sin(oyaw)

        def l2w(lx: float, ly: float) -> Tuple[float, float]:
            return ox + lx * cy - ly * sy, oy + lx * sy + ly * cy

        def w2l(wx: float, wy: float) -> Tuple[float, float]:
            dx, dy = wx - ox, wy - oy
            return dx * cy + dy * sy, -dx * sy + dy * cy

        if self.phase == "RECOVERING":
            new_ahead = False
            if cone_seen:
                pr = self.hom.pixel_to_ground(cone_u, cone_v)
                if pr is not None:
                    wx, wy = l2w(pr[0] + self.front_ov, pr[1])
                    if self.consumed_world is None or math.hypot(wx - self.consumed_world[0], wy - self.consumed_world[1]) > 0.20:
                        new_ahead = True
            if not new_ahead:
                araw = max(0.0, min(1.0, (now - self.rec_start_t) / max(0.10, self.recovery_sec)))
                if araw >= 1.0:
                    self.phase = "IDLE"
                    self.side = 0
                    self.preview_side = 0
                    self.hits = 0
                    self.last_yaw = nom_w
                    out.phase = "IDLE"
                    out.reason = "recovery_complete"
                    return out
                wb = 0.5 * (1.0 - math.cos(math.pi * araw))
                raw_y = (1.0 - wb) * self.last_avoid_yaw + wb * nom_w
                step = self.max_slew * dt
                yw = max(-self.max_yaw, min(self.max_yaw, max(self.last_yaw - step, min(self.last_yaw + step, raw_y))))
                self.last_yaw = yw
                rec_vlat = math.sqrt(self.max_lat_accel / max(0.25, abs(yw) / max(0.20, nom_v))) if nom_v > 0.05 else nom_v
                sp_rec = max(self.min_speed, min(self.max_speed, min(nom_v, max(self.min_speed, rec_vlat)))) if nom_v > 0.05 else nom_v
                return GroundConeDecisionPy("RECOVERING", True, self.side, sp_rec, yw, reason="cosine_recovering")
            self.phase = "IDLE"
            self.side = 0
            self.preview_side = 0
            self.hits = 0
            self.cone_world = None

        valid_meas = False
        mx_b = my_b = 0.0
        if cone_seen:
            pr = self.hom.pixel_to_ground(cone_u, cone_v)
            if pr is not None and self.hom.range_near_m - 0.03 <= pr[0] <= self.preview_max_x:
                mx_b = pr[0] + self.front_ov
                my_b = pr[1]
                pl = self.hom.pixel_to_ground(cone_lu, cone_v) if cone_ru > cone_lu else None
                prr = self.hom.pixel_to_ground(cone_ru, cone_v) if cone_ru > cone_lu else None
                mr = max(0.045, min(0.095, 0.5 * (pl[1] - prr[1]))) if (pl and prr) else 0.065
                wx, wy = l2w(mx_b, my_b)
                is_cons = self.consumed_world is not None and math.hypot(wx - self.consumed_world[0], wy - self.consumed_world[1]) <= 0.20
                if not is_cons:
                    valid_meas = True
                    self.last_seen_t = now
                    self.cone_r = mr
                    if self.cone_world is None or (self.side == 0 and math.hypot(wx - self.cone_world[0], wy - self.cone_world[1]) > 0.25):
                        self.cone_world = (wx, wy)
                        self.hits = 1
                    elif math.hypot(wx - self.cone_world[0], wy - self.cone_world[1]) <= 0.28:
                        self.cone_world = (0.70 * self.cone_world[0] + 0.30 * wx, 0.70 * self.cone_world[1] + 0.30 * wy)
                        self.hits += 1
                    else:
                        self.hits += 1

        if self.cone_world is None:
            self.last_yaw = nom_w
            return out

        cone_x, cone_y = w2l(*self.cone_world)
        unseen_sec = (now - self.last_seen_t) if self.last_seen_t >= 0.0 else 0.0
        rear_thresh = -(self.rear_ov + self.cone_r + self.rear_clear_margin)

        if self.side != 0:
            passed_front = (not valid_meas and cone_x < self.front_ov + 0.12) or (cone_x < 0.0)
            self.clear_votes = (self.clear_votes + 1) if (passed_front and cone_x <= rear_thresh and ospeed >= -0.02) else 0
            if self.clear_votes >= 2 or unseen_sec > 1.80:
                self.consumed_world = self.cone_world
                self.cone_world = None
                self.phase = "RECOVERING"
                self.rec_start_t = now
                self.last_avoid_yaw = self.last_yaw
                self.clear_votes = 0
                return GroundConeDecisionPy("RECOVERING", True, self.side, nom_v, self.last_avoid_yaw, cone_x, cone_y, reason="rear_cleared")
        elif not valid_meas and self.side == 0 and unseen_sec > 0.25:
            self.cone_world = None
            self.hits = 0
            self.phase = "IDLE"
            return out

        pt_nom = self.hom.pixel_to_ground(target_u, cone_v) if target_valid else None
        y_nom = pt_nom[1] if pt_nom else 0.0

        y_rl = y_rr = 0.0
        lane_ok = False
        if valid_meas and edges_valid:
            pl = self.hom.pixel_to_ground(rl_u, cone_v) if (rl_b and rl_u > 14.0) else None
            pr = self.hom.pixel_to_ground(rr_u, cone_v) if (rr_b and rr_u < self.hom.width - 15.0) else None
            if pl and pr and 0.30 <= (pl[1] - pr[1]) <= 0.65:
                wm = max(0.38, min(0.56, pl[1] - pr[1]))
                self.road_w = 0.85 * self.road_w + 0.15 * wm
                y_rl, y_rr = pl[1], pr[1]
                lane_ok = True
            else:
                lc_ok = pl is not None and (pl[1] - self.road_w - 0.05 <= y_nom <= pl[1] + 0.05)
                rc_ok = pr is not None and (pr[1] - 0.05 <= y_nom <= pr[1] + self.road_w + 0.05)
                if lc_ok and (not rc_ok or abs((pl[1] - 0.5 * self.road_w) - y_nom) <= abs((pr[1] + 0.5 * self.road_w) - y_nom)):
                    y_rl, y_rr, lane_ok = pl[1], pl[1] - self.road_w, True
                elif rc_ok:
                    y_rr, y_rl, lane_ok = pr[1], pr[1] + self.road_w, True

        if lane_ok:
            self.last_lane = (l2w(cone_x, y_rl), l2w(cone_x, y_rr))
        else:
            if self.last_lane is not None:
                y_rl = w2l(*self.last_lane[0])[1]
                y_rr = w2l(*self.last_lane[1])[1]
            else:
                y_rl, y_rr = y_nom + 0.5 * self.road_w, y_nom - 0.5 * self.road_w

        if self.side != 0 and not valid_meas and cone_x < self.front_ov + 0.14:
            self.phase = "REAR_CLEAR_HOLD"
            safe_lat = self.vhw + self.cone_r + 0.03
            lat_c = (-cone_y) if self.side > 0 else cone_y
            tlat = max(0.0, min(1.0, (lat_c - safe_lat) / 0.06))
            ret_allow = 0.10 + 0.60 * tlat
            yw = max(nom_w, -ret_allow) if self.side > 0 else min(nom_w, ret_allow)
            step = self.max_slew * dt
            yw = max(-self.max_yaw, min(self.max_yaw, max(self.last_yaw - step, min(self.last_yaw + step, yw))))
            self.last_yaw = yw
            v_lat = math.sqrt(self.max_lat_accel / max(0.25, abs(yw) / max(0.20, nom_v)))
            sp = max(self.min_speed, min(self.max_speed, min(nom_v, max(self.min_speed, v_lat))))
            return GroundConeDecisionPy("REAR_CLEAR_HOLD", True, self.side, sp, yw, cone_x, cone_y, reason="rear_clear_hold")

        kappa_r = min(3.5, abs(nom_w) / max(0.15, abs(nom_v)))
        swept_extra = 0.5 * self.front_ov * self.front_ov * kappa_r + 0.35 * self.rear_ov * self.rear_ov * kappa_r
        req_hw = self.vhw + swept_extra + self.safety_margin + self.hom.uncertainty_at(max(0.10, cone_x - self.front_ov))
        lg = y_rl - (cone_y + self.cone_r)
        rg = (cone_y - self.cone_r) - y_rr
        lm, rm = lg - 2.0 * self.vhw, rg - 2.0 * self.vhw

        if (cone_y + self.cone_r < y_rr - 0.04 or cone_y - self.cone_r > y_rl + 0.04 or abs(cone_y - 0.5 * (y_rl + y_rr)) > 0.36) and self.side == 0:
            self.cone_world = None
            self.hits = 0
            self.phase = "IDLE"
            return GroundConeDecisionPy("IDLE", False, 0, nom_v, nom_w, cone_x, cone_y, lg, rg, reason="cone_outside_corridor")

        chosen_side = self.side
        if chosen_side == 0:
            if self.preview_side == 0:
                self.preview_side = (1 if lg >= rg else -1) if abs(lg - rg) >= 0.04 else (1 if nom_w >= 0.0 else -1)
            else:
                cur_g = lg if self.preview_side > 0 else rg
                opp_g = rg if self.preview_side > 0 else lg
                if opp_g > cur_g + 0.08:
                    self.preview_side = -self.preview_side
            chosen_side = self.preview_side
            if self.hits >= 2 and cone_x <= self.lock_dist + self.front_ov:
                self.side = chosen_side
                self.phase = "LOCKED"
            else:
                self.phase = "PREVIEW"
        else:
            self.phase = "LOCKED"
            if cone_x > 0.50 + self.front_ov:
                if chosen_side > 0 and lg < 0.10 and rg > 0.28:
                    chosen_side = self.side = -1
                elif chosen_side < 0 and rg < 0.10 and lg > 0.28:
                    chosen_side = self.side = 1

        chosen_margin = lm if chosen_side > 0 else rm
        if not target_valid:
            y_nom = 0.5 * (y_rl + y_rr)

        if chosen_side > 0:
            cs, bs = (cone_y + self.cone_r) + req_hw, y_rl - self.vhw - 0.01
            y_tgt = max(cs, min(bs, y_nom)) if cs <= bs else (0.65 * cs + 0.35 * bs)
        else:
            cs, bs = (cone_y - self.cone_r) - req_hw, y_rr + self.vhw + 0.01
            y_tgt = max(bs, min(cs, y_nom)) if bs <= cs else (0.65 * cs + 0.35 * bs)

        ld = max(0.24, min(0.70, cone_x))
        k_cmd = max(-self.max_kappa, min(self.max_kappa, (2.0 * y_tgt) / (ld * ld)))
        v_lat = math.sqrt(self.max_lat_accel / max(0.25, abs(k_cmd)))
        sq_t = max(0.0, min(1.0, (0.06 - chosen_margin) / 0.08))
        v_sq = self.max_speed - sq_t * (self.max_speed - self.tight_speed)
        sp = max(self.min_speed, min(self.max_speed, min(nom_v, v_lat, v_sq))) if nom_v > 0 else 0.0
        raw_y = k_cmd * max(sp, ospeed * 0.70)
        veff = max(0.20, sp, ospeed)
        ycap = min(self.max_yaw, max(0.45, self.max_lat_accel / veff * 1.45))
        step = self.max_slew * dt
        yw = max(-ycap, min(ycap, max(self.last_yaw - step, min(self.last_yaw + step, raw_y))))
        self.last_yaw = yw
        return GroundConeDecisionPy(self.phase, True, chosen_side, sp, yw, cone_x, cone_y, lg, rg, chosen_margin, "swept_locked" if self.phase == "LOCKED" else "swept_preview")


def analyze_bag(db_path: str) -> Dict:
    conn = sqlite3.connect(db_path)
    topics = dict(conn.execute("SELECT name, id FROM topics").fetchall())
    if "/image_raw" not in topics or "/odom" not in topics:
        return {}
    t0 = conn.execute("SELECT MIN(timestamp) FROM messages").fetchone()[0]

    odom = []
    for ts, d in conn.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/odom"],)):
        x, y, yaw, vx, wz = parse_odom(dec(bytes(d)))
        odom.append(((ts - t0) * 1e-9, x, y, yaw, vx, wz))
    cmd = [((ts - t0) * 1e-9, *parse_twist(dec(bytes(d)))) for ts, d in conn.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/cmd_vel"],))] if "/cmd_vel" in topics else []
    cen = [((ts - t0) * 1e-9, *parse_point(dec(bytes(d)))) for ts, d in conn.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/line_follower/centroid"],))] if "/line_follower/centroid" in topics else []
    start_ev = [((ts - t0) * 1e-9, parse_bool(dec(bytes(d)))) for ts, d in conn.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/line_follower/start_cmd"],))] if "/line_follower/start_cmd" in topics else []

    def nearest(arr, t):
        lo, hi = 0, len(arr) - 1
        while lo < hi:
            m = (lo + hi) // 2
            if arr[m][0] < t:
                lo = m + 1
            else:
                hi = m
        return arr[lo]

    gca = GroundConeAvoidancePy()
    img_rows = conn.execute("SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp", (topics["/image_raw"],)).fetchall()
    k3 = np.ones((3, 3), np.uint8)

    prev_start = False
    base_ay, new_ay = [], []
    new_v, new_sides = [], []
    ovr_frames = hold_frames = rec_frames = min_margin_frames = 0
    side_flips = 0
    prev_side = 0
    min_margin = 9.9
    active_v_list = []

    for ts, blob in img_rows:
        tsec = (ts - t0) * 1e-9
        started = True
        if start_ev:
            idx_s = max(0, sum(1 for x in start_ev if x[0] <= tsec) - 1)
            started = start_ev[idx_s][1]
        if not started:
            if prev_start:
                gca.reset()
            prev_start = False
            continue
        prev_start = True

        _, ox, oy, oyaw, ov, ow = nearest(odom, tsec)
        _, cv_lx, cv_az = nearest(cmd, tsec) if cmd else (tsec, ov, ow)
        if cv_lx <= 0.05 or abs(cv_az) >= 1.85:
            # Skip yellow stop / reverse brake and open-loop T-merge windows (mirrors C++ gates)
            if gca.phase != "IDLE":
                gca.reset()
            prev_side = 0
            continue
        if cen:
            _, cx_p, _, _ = nearest(cen, tsec)
            target_u, target_ok = cx_p * 640.0, True
        else:
            target_u, target_ok = 320.0, False

        raw = dec(bytes(blob))
        img = np.frombuffer(raw[-480 * 640 * 3 :], dtype=np.uint8).reshape((480, 640, 3))
        if b"rgb8" in raw[:80]:
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)

        # Red cone ROI 182..422 (top 0.38, bottom 0.88)
        roi_r = img[182:422, :]
        hsv = cv2.cvtColor(roi_r, cv2.COLOR_BGR2HSV)
        rm = cv2.bitwise_or(cv2.inRange(hsv, (0, 90, 70), (10, 255, 255)), cv2.inRange(hsv, (160, 90, 70), (180, 255, 255)))
        rm = cv2.morphologyEx(cv2.morphologyEx(rm, cv2.MORPH_OPEN, k3), cv2.MORPH_CLOSE, k3)
        cnts, _ = cv2.findContours(rm, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best_cone = None
        for c in cnts:
            area = cv2.contourArea(c)
            if area < 640 * 240 * 0.0006:
                continue
            bx, by, bw, bh = cv2.boundingRect(c)
            if bw < 4 or bh < 4:
                continue
            if bw / max(1, bh) >= 3.0 and bw / 640.0 >= 0.30:
                continue
            br = (by + bh) / 240.0
            if best_cone is None or br > best_cone[0]:
                best_cone = (br, bx, by, bw, bh)

        cone_seen = False
        cu = cv = clu = cru = 0.0
        ev = rlb = rrb = False
        rlu = rru = 0.0
        if best_cone is not None:
            _, bx, by, bw, bh = best_cone
            cone_seen = True
            cu = bx + 0.5 * bw
            cv = 182.0 + by + bh
            clu, cru = float(bx), float(bx + bw)
            # Extract bridged white road edges at base row
            by_img = int(cv)
            y0 = max(201, min(402, by_img - 20))
            y1 = max(y0 + 8, min(422, by_img))
            whsv = cv2.cvtColor(img[y0:y1, :], cv2.COLOR_BGR2HSV)
            wm = cv2.inRange(whsv, (0, 0, 80), (180, 45, 255))
            col_ok = np.sum(wm > 0, axis=0) >= max(1, int((y1 - y0) * 0.25))
            cx0, cx1 = max(0, bx - 4), min(640, bx + bw + 4)
            if np.any(col_ok[max(0, cx0 - 45):cx0]) or np.any(col_ok[cx1:min(640, cx1 + 45)]):
                col_ok[cx0:cx1] = True
            # find contiguous runs
            runs = []
            in_r = False
            rs = 0
            for x in range(641):
                ok = (x < 640) and bool(col_ok[x])
                if ok and not in_r:
                    in_r, rs = True, x
                elif not ok and in_r:
                    in_r = False
                    if x - 1 - rs >= 18:
                        runs.append((rs, x - 1))
            if runs:
                best_run = min(runs, key=lambda r: 0.0 if r[0] <= target_u <= r[1] else min(abs(target_u - r[0]), abs(target_u - r[1])))
                if best_run[1] - best_run[0] >= 35:
                    ev = True
                    rlu, rru = float(best_run[0]), float(best_run[1])
                    rlb, rrb = (best_run[0] > 6), (best_run[1] < 633)

        nom_v = cv_lx if abs(cv_lx) > 0.05 else max(0.35, ov)
        dec_gc = gca.step(
            tsec, cone_seen, cu, cv, clu, cru, ev, rlu, rru, rlb, rrb,
            ox, oy, oyaw, ov, nom_v, cv_az, target_u, target_ok
        )

        if abs(cv_lx) > 0.05 and (cone_seen or dec_gc.override):
            base_ay.append(abs(ov * ow))
        if dec_gc.override:
            ovr_frames += 1
            new_ay.append(abs(dec_gc.speed * dec_gc.yaw))
            active_v_list.append(dec_gc.speed)
            if dec_gc.phase == "REAR_CLEAR_HOLD":
                hold_frames += 1
            elif dec_gc.phase == "RECOVERING":
                rec_frames += 1
            elif dec_gc.phase in ("PREVIEW", "LOCKED"):
                min_margin = min(min_margin, dec_gc.margin)
                if prev_side != 0 and dec_gc.side != 0 and dec_gc.side != prev_side:
                    side_flips += 1
                if dec_gc.side != 0:
                    prev_side = dec_gc.side
        else:
            prev_side = 0

    return {
        "bag": os.path.basename(os.path.dirname(db_path)),
        "frames": len(img_rows),
        "ovr": ovr_frames,
        "hold": hold_frames,
        "rec": rec_frames,
        "flips": side_flips,
        "stalls": sum(1 for v in active_v_list if v < 0.05),
        "min_margin": min_margin if min_margin < 9.0 else 0.0,
        "base_peak_ay": max(base_ay) if base_ay else 0.0,
        "new_peak_ay": max(new_ay) if new_ay else 0.0,
        "new_avg_v": sum(active_v_list) / len(active_v_list) if active_v_list else 0.0,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "bags",
        nargs="*",
        default=[
            "/home/sunrise/aic_car_v2_20261126/recorded_bags/ring_RING_CONE_SWEPT_S062_20261201_153749/*_0.db3",
            "/home/sunrise/aic_car_v2_20261126/recorded_bags/ring_RING_S062_REARCLEAR_20261130_225712/*_0.db3",
            "/home/sunrise/aic_car_v2_20261126/recorded_bags/fork_FORK_S054_SHADOW_20261201_152618/*_0.db3",
            "/home/sunrise/aic_car_v2_20261126/recorded_bags/fork_FORK_S054_SHADOW_V2_20261201_153431/*_0.db3",
            "/home/sunrise/aic_car_v2_20261126/recorded_bags/fork_FORK_S064_SHADOW_20261201_155136/*_0.db3",
        ],
    )
    args = parser.parse_args()
    paths = []
    for pat in args.bags:
        paths.extend(sorted(glob.glob(pat)))
    if not paths:
        print("No matching bags found.", file=sys.stderr)
        return 1

    print(f"Benchmarking GroundConeAvoidance on {len(paths)} Ring & Fork bags:\n")
    for p in paths:
        r = analyze_bag(p)
        if not r:
            continue
        print(
            f"{r['bag']:44s} | N={r['frames']:4d} ovr={r['ovr']:3d} hold={r['hold']:3d} rec={r['rec']:3d} | "
            f"stalls={r['stalls']} flips={r['flips']} min_m={r['min_margin']:+.3f}m | "
            f"v_avg={r['new_avg_v']:.2f} ay_peak: base={r['base_peak_ay']:.2f} -> new={r['new_peak_ay']:.2f}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
