import math
import numpy as np

from studio import metrics


def test_yaw_and_wrap():
    class Q:
        x = 0.0
        y = 0.0
        z = math.sin(1.2 / 2)
        w = math.cos(1.2 / 2)
    assert abs(metrics.quaternion_yaw(Q()) - 1.2) < 1e-9
    assert metrics.wrap_angle(3 * math.pi) == math.pi
    assert abs(metrics.wrap_angle(-3 * math.pi) + math.pi) < 1e-9


def test_downsample_keeps_extremes():
    points = [[i * 0.1, math.sin(i / 20)] for i in range(2000)]
    result = metrics.downsample_minmax(points, 100)
    assert len(result) <= 104
    assert result[0] == points[0]
    assert result[-1][0] == points[-1][0]


def test_curvature_segments_and_window():
    odom = []
    for i in range(200):
        t = i * 0.05
        yaw = 0.9 * min(1.0, max(0.0, (t - 2.0) / 2.0))
        odom.append({"t": t, "x": t * 0.5, "y": 0.0, "yaw": yaw, "v": 0.5, "w": 0.45 if 2 <= t <= 4 else 0.0,
                     "distance": t * 0.5})
    segments = metrics.curvature_segments(odom)
    assert any(seg["kind"] == "sharp" for seg in segments)
    window = metrics.window_analysis(odom, 2.0, 4.0)
    assert window["available"]
    assert window["net_heading_deg"] > 40
    assert window["distance_m"] > 0.9


def test_braking_episode():
    stop = [{"t": 1.0, "v": 0.4}, {"t": 1.1, "v": 0.0}, {"t": 1.2, "v": 0.0}, {"t": 1.3, "v": 0.0}]
    times = [0.0, 0.5, 1.0, 1.1, 1.3, 1.8, 2.2]
    speeds = [0.4, 0.4, 0.4, 0.3, 0.0, 0.0, 0.0]
    dist = [0.0, 0.2, 0.4, 0.43, 0.47, 0.47, 0.47]
    result = metrics.braking_episodes(stop, times, speeds, dist)
    assert len(result) == 1
    assert result[0]["status"] == "odom_stop_estimate"
    assert result[0]["coast_m"] is not None


def test_finish_metrics_detects_blue_end_board():
    from params import parameters
    image = np.zeros((480, 640, 3), np.uint8)
    # Blue END mat with white letters above a black bar.
    image[300:390, 100:540] = (180, 90, 30)
    for x in range(150, 500, 45):
        image[320:370, x:x + 18] = (245, 245, 245)
    image[392:410, 60:580] = (8, 8, 8)
    result = metrics.finish_metrics(image, parameters(enable_red_filter=True))
    assert result["available"]
    assert result["black_bar_coverage"] > 0.5
    assert result["end_blue_ratio"] > 0.4
