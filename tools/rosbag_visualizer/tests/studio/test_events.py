from studio.events import parse_log, mux_ownership, merge_events


def test_yellow_old_and_new_formats():
    old = parse_log("New yellow line detected! Count: 2/4", 10.0)
    assert old["kind"] == "yellow_trigger"
    assert old["metrics"]["count"] == 2
    assert old["metrics"]["total"] == 4
    new = parse_log("New yellow line detected! Count: 3 (visual finish stop only; count-based stop disabled)", 20.0)
    assert new["metrics"]["count"] == 3
    assert new["metrics"]["total"] is None


def test_digit_turn_and_end_metrics():
    turn = parse_log("[digit turn] best:7 conf:0.88 share:0.71 x_diff:-0.19 y_diff:0.02 dur:0.34s lin:0.34 ang:0.94 (tracks:2)", 21.0)
    assert turn["kind"] == "digit_turn"
    assert turn["metrics"]["digit"] == 7
    end = parse_log("Final yellow line detected. Permanent stop activated. (2-layer finish stage1-stop: blk=0.86, end_B=0.91, blobs=3, tr=12, frames=3)", 30.0)
    assert end["kind"] == "end_detected"
    assert end["metrics"]["end_white_blobs"] == 3


def test_mux_ownership_prefers_matching_module():
    t = [0.0, 0.1, 0.2, 0.3, 0.4]
    final_v = [0.5, 0.0, 0.0, 0.0, 0.4]
    final_w = [0.1, 0.0, 0.0, 0.0, 0.2]
    candidates = {
        "follower": (t, [0.5, 0.5, 0.5, 0.5, 0.4], [0.1, 0.1, 0.1, 0.1, 0.2]),
        "stop": (t, [0.0, 0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0, 0.0]),
    }
    events = mux_ownership(t, final_v, final_w, candidates)
    values = {event["value"] for event in events}
    assert "follower" in values and "stop" in values


def test_merge_events_sorted():
    merged = merge_events([{"kind": "a", "t": 2}], [{"kind": "b", "t": 1}])
    assert [event["kind"] for event in merged] == ["b", "a"]
    assert merged[0]["id"].startswith("ev-")
