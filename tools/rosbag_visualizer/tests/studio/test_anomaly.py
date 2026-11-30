from studio.anomaly import detect


def test_lost_line_confirmed_and_cone_risk_inferred():
    ctx = {
        "series": {
            "cmd_w": {"points": []},
            "centroid_x": {"points": []},
            "odom_v": {"points": [[2.0, 0.3], [2.1, 0.3]]},
        },
        "events": [
            {"kind": "state", "value": "lost", "t": 2.0, "t_end": 3.0, "metrics": {"duration": 1.0}, "label": "丢线"},
        ],
        "odom": [{"t": 0, "v": 0.0}, {"t": 4, "v": 0.0}],
        "params": {},
        "topics": [],
        "avoid_frames": [
            {"t": 2.0, "kind": "cone", "bottom_ratio": 0.95, "in_corridor": True},
            {"t": 2.1, "kind": "cone", "bottom_ratio": 0.96, "in_corridor": True},
        ],
        "detections": [],
        "brakes": [],
    }
    result = detect(ctx)
    lost = [item for item in result if item["rule"] == "lost_line"]
    cone = [item for item in result if item["rule"] == "cone_collision_risk"]
    assert lost and lost[0]["evidence_class"] == "confirmed"
    assert cone and cone[0]["evidence_class"] == "inferred"
