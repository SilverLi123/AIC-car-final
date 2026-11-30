import numpy as np
from rosbags.typesys import Stores, get_typestore

from studio import ai_msgs


def test_digit_label_variants():
    assert ai_msgs.digit_label("8") == 8
    assert ai_msgs.digit_label("D7") == 7
    assert ai_msgs.digit_label("digit_6") == 6
    assert ai_msgs.digit_label("cone") is None
    assert ai_msgs.digit_label("9") is None


def test_perception_targets_roundtrip():
    store = get_typestore(Stores.ROS2_HUMBLE)
    ai_msgs.register(store)

    def message(name, *args):
        return store.types[name](*args)

    stamp = message("builtin_interfaces/msg/Time", 12, 34)
    header = message("std_msgs/msg/Header", stamp, "camera")
    rect = message("sensor_msgs/msg/RegionOfInterest", 10, 20, 40, 30, False)
    roi = message("ai_msgs/msg/Roi", "3", rect, 0.92)
    target = message("ai_msgs/msg/Target", "3", 7, [roi], [], [], [])
    msg = message("ai_msgs/msg/PerceptionTargets", header, 15, [], [target], [])
    raw = bytes(store.serialize_cdr(msg, "ai_msgs/msg/PerceptionTargets"))
    decoded = store.deserialize_cdr(raw, "ai_msgs/msg/PerceptionTargets")
    assert decoded.fps == 15
    assert decoded.targets[0].track_id == 7
    assert decoded.targets[0].rois[0].type == "3"
    assert abs(decoded.targets[0].rois[0].confidence - 0.92) < 1e-6
    assert decoded.targets[0].rois[0].rect.width == 30


def test_historical_minimal_perception_layout_fallback():
    from rosbags.typesys import get_types_from_msg
    from studio.ai_msgs import parse_perception_targets_cdr
    store = get_typestore(Stores.ROS2_HUMBLE)
    defs = {}
    defs.update(get_types_from_msg("std_msgs/Header header\nint16 fps\nTarget[] targets", "ai_msgs/msg/PerceptionTargets"))
    defs.update(get_types_from_msg("string type\nuint64 track_id\nRoi[] rois", "ai_msgs/msg/Target"))
    defs.update(get_types_from_msg("string type\nsensor_msgs/RegionOfInterest rect\nfloat32 confidence", "ai_msgs/msg/Roi"))
    store.register(defs)
    def message(name, *args):
        return store.types[name](*args)
    header = message("std_msgs/msg/Header", message("builtin_interfaces/msg/Time", 3, 4), "cam")
    rect = message("sensor_msgs/msg/RegionOfInterest", 1, 2, 9, 8, False)
    roi = message("ai_msgs/msg/Roi", "D7", rect, 0.81)
    target = message("ai_msgs/msg/Target", "D7", 11, [roi])
    msg = message("ai_msgs/msg/PerceptionTargets", header, 8, [target])
    raw = bytes(store.serialize_cdr(msg, "ai_msgs/msg/PerceptionTargets"))
    parsed = parse_perception_targets_cdr(raw)
    assert parsed is not None
    assert parsed.fps == 8
    assert parsed.targets[0].track_id == 11
    assert parsed.targets[0].rois[0].type == "D7"
    assert parsed.targets[0].rois[0].rect.width == 8
