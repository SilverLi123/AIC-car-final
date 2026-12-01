"""Portable ai_msgs definitions used by the AIC perception stack.

The TROS ``ai_msgs`` package is not available on a normal development laptop.
``rosbags`` can still decode those messages when the interface definition is
registered manually.  The field order below is the wire order and must stay in
sync with the TROS release used on the car.

Source: https://github.com/HorizonRDK/hobot_msgs/tree/develop/ai_msgs
"""

from rosbags.typesys import get_types_from_msg

DEFINITIONS = {
    "PerceptionTargets": """
std_msgs/Header header
int16 fps
Perf[] perfs
Target[] targets
Target[] disappeared_targets
""",
    "Perf": """
string type
builtin_interfaces/Time stamp_start
builtin_interfaces/Time stamp_end
float64 time_ms_duration
""",
    "Target": """
string type
uint64 track_id
Roi[] rois
Attribute[] attributes
Point[] points
Capture[] captures
""",
    "Roi": """
string type
sensor_msgs/RegionOfInterest rect
float32 confidence
""",
    "Attribute": """
string type
float32 value
float32 confidence
""",
    "Point": """
string type
geometry_msgs/Point32[] point
float32[] confidence
""",
    "Capture": """
std_msgs/Header header
sensor_msgs/Image img
float32[] features
DBResult db_result
""",
    "DBResult": """
string db_type
string match_id
float32 distance
float32 similarity
""",
}

_TYPE_PREFIX = "ai_msgs/msg/"


def register(store):
    """Register all ai_msgs types on a rosbags typestore (idempotent)."""
    known = getattr(store, "types", None)
    if known is not None and _TYPE_PREFIX + "PerceptionTargets" in known:
        return store
    definitions = {}
    for name, body in DEFINITIONS.items():
        definitions.update(get_types_from_msg(body, _TYPE_PREFIX + name))
    store.register(definitions)
    return store


def digit_label(label):
    """Map a YOLO label such as ``D8``/``8``/``digit_7`` to 1..8, else None."""
    if not label:
        return None
    text = str(label).strip()
    lowered = text.lower()
    if lowered.startswith("digit"):
        text = text[5:]
    elif text[:1] in ("d", "D"):
        text = text[1:]
    text = text.strip(" _-")
    if not text.isdigit():
        return None
    value = int(text)
    return value if 1 <= value <= 8 else None


# ---------------------------------------------------------------------------
# Defensive CDR fallback for historical ai_msgs layouts.
# ---------------------------------------------------------------------------
import struct
from types import SimpleNamespace


class _CDR:
    def __init__(self, raw: bytes):
        # CDR alignment is relative to the payload, not the 4-byte encapsulation header.
        self.data = raw[4:]
        self.pos = 0

    def align(self, size: int):
        self.pos = (self.pos + size - 1) // size * size

    def u8(self):
        value = self.data[self.pos]
        self.pos += 1
        return value

    def i16(self):
        self.align(2)
        value = struct.unpack_from("<h", self.data, self.pos)[0]
        self.pos += 2
        return value

    def u32(self):
        self.align(4)
        value = struct.unpack_from("<I", self.data, self.pos)[0]
        self.pos += 4
        return value

    def i32(self):
        self.align(4)
        value = struct.unpack_from("<i", self.data, self.pos)[0]
        self.pos += 4
        return value

    def u64(self):
        self.align(8)
        value = struct.unpack_from("<Q", self.data, self.pos)[0]
        self.pos += 8
        return value

    def f32(self):
        self.align(4)
        value = struct.unpack_from("<f", self.data, self.pos)[0]
        self.pos += 4
        return value

    def string(self):
        length = self.u32()
        if length > 1_000_000 or self.pos + length > len(self.data):
            raise ValueError("invalid CDR string length")
        raw = self.data[self.pos:self.pos + length]
        self.pos += length
        return raw.rstrip(b"\x00").decode("utf-8", "replace")


def _peek_zero_block(cdr: _CDR, length: int) -> bool:
    start = (cdr.pos + 3) // 4 * 4
    block = cdr.data[start:start + length]
    return len(block) == length and all(byte == 0 for byte in block)


def _parse_roi(cdr: _CDR):
    roi_type = cdr.string()
    x = cdr.u32()
    y = cdr.u32()
    height = cdr.u32()
    width = cdr.u32()
    do_rectify = bool(cdr.u8())
    cdr.align(4)
    confidence = cdr.f32()
    rect = SimpleNamespace(x_offset=x, y_offset=y, width=width, height=height,
                           do_rectify=do_rectify)
    return SimpleNamespace(type=roi_type, rect=rect, confidence=confidence)


def _parse_target(cdr: _CDR, full_schema: bool):
    target_type = cdr.string()
    track_id = cdr.u64()
    count = cdr.u32()
    if count > 10_000:
        raise ValueError("invalid ROI count")
    rois = [_parse_roi(cdr) for _ in range(count)]
    if full_schema and _peek_zero_block(cdr, 12):
        # Empty Attribute[], Point[], Capture[] arrays in current hobot_msgs.
        cdr.pos += 12
    return SimpleNamespace(type=target_type, track_id=track_id, rois=rois,
                           attributes=[], points=[], captures=[])


def _parse_header(cdr: _CDR):
    sec = cdr.i32()
    nanosec = cdr.u32()
    frame_id = cdr.string()
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec), frame_id=frame_id)


def parse_perception_targets_cdr(raw: bytes):
    """Best-effort parser for historical ai_msgs/PerceptionTargets layouts.

    Tries the current hobot_msgs layout (header, int16 fps, Perf[], Target[])
    and the older minimal layout (header, fps, Target[]).  Returns a lightweight
    object exposing ``header``, ``fps`` and ``targets`` or ``None``.
    """
    for full_schema in (True, False):
        try:
            cdr = _CDR(bytes(raw))
            header = _parse_header(cdr)
            fps = cdr.i16()
            first = cdr.u32()
            if full_schema:
                if first != 0:  # Perf[] non-empty: not a layout produced by bpu node
                    raise ValueError("non-empty Perf array")
                target_count = cdr.u32()
            else:
                target_count = first
            if target_count > 50_000:
                raise ValueError("invalid target count")
            targets = [_parse_target(cdr, full_schema) for _ in range(target_count)]
            return SimpleNamespace(header=header, fps=fps, targets=targets,
                                   perfs=[], disappeared_targets=[])
        except (ValueError, struct.error, IndexError, UnicodeDecodeError):
            continue
    return None
