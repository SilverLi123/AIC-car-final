"""Render a cached source frame into the vision inspection views."""

from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from panels import band_image, debug_overlay, fit_image, panels  # noqa: E402
from vision import Vision  # noqa: E402


def _color_mask(mask, color=(240, 220, 70)):
    if mask is None:
        return None
    out = np.zeros((mask.shape[0], mask.shape[1], 3), dtype=np.uint8)
    out[mask > 0] = color
    return out


def render_view(frame: np.ndarray, params: dict, mode: str) -> np.ndarray:
    vision = Vision(params)
    result = vision.process(frame, started=True)
    if mode == "raw":
        return frame
    if mode == "overlay":
        return debug_overlay(frame, result, params)
    if mode == "roi":
        return result.roi
    if mode == "blur":
        return result.blur
    if mode == "hsv":
        hue = result.hsv.copy()
        hue[:, :, 1] = 255
        hue[:, :, 2] = np.where(result.hsv[:, :, 1] == 0, 0, 255)
        return np.hstack([
            cv2.cvtColor(hue, cv2.COLOR_HSV2BGR),
            cv2.cvtColor(result.hsv[:, :, 1], cv2.COLOR_GRAY2BGR),
            cv2.cvtColor(result.hsv[:, :, 2], cv2.COLOR_GRAY2BGR),
        ])
    if mode == "road":
        return result.road
    if mode in ("white", "white_mask"):
        return result.closed
    if mode == "yellow":
        if result.yellow is None:
            return np.zeros_like(result.roi)
        return _color_mask(result.yellow)
    if mode == "red":
        if result.red.mask is None:
            return np.zeros_like(result.roi)
        return _color_mask(result.red.mask, (60, 60, 240))
    if mode == "contours":
        out = result.roi.copy()
        if result.contours:
            cv2.drawContours(out, result.contours, -1, (255, 166, 50), 1)
        if result.box:
            x, y, w, h = result.box
            cv2.rectangle(out, (x, y), (x + w - 1, y + h - 1), (0, 255, 0), 2)
        if result.target:
            cv2.circle(out, tuple(map(int, result.target)), 7, (0, 0, 255), -1)
        return out
    if mode in ("bands", "near_far"):
        return band_image(result)
    if mode == "grid":
        canvas = np.full((800, 1280, 3), (18, 17, 16), dtype=np.uint8)
        rows, cols = 3, 4
        for index, (title, image, missing) in enumerate(panels(frame, result, params)):
            row, col = divmod(index, cols)
            x0 = 1280 * col // cols + 4
            y0 = 800 * row // rows + 4
            x1 = 1280 * (col + 1) // cols - 4
            y1 = 800 * (row + 1) // rows - 4
            cv2.rectangle(canvas, (x0, y0), (x1, y1), (40, 36, 32), -1)
            cv2.putText(canvas, title[:48], (x0 + 8, y0 + 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (225, 230, 235), 1, cv2.LINE_AA)
            if image is None:
                cv2.putText(canvas, str(missing or "Unavailable")[:54], (x0 + 10, (y0 + y1) // 2),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (150, 160, 175), 1, cv2.LINE_AA)
                continue
            fit_image(canvas, image, x0 + 6, y0 + 24, x1 - 6, y1 - 4)
        return canvas
    raise ValueError(f"unknown vision view: {mode}")


VIEW_MODES = ("raw", "overlay", "roi", "blur", "hsv", "road", "white", "yellow",
              "red", "contours", "bands", "grid", "debug")
