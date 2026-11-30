from pathlib import Path

BASE = Path(__file__).resolve().parents[2]
REPO = BASE.parents[1]
MSG_DIR = BASE / "telemetry_msgs" / "msg"


def test_optional_message_specs_exist():
    for name in ("VisionDebug", "DigitDebug", "ControlDebug", "MuxDebug", "MapDebug", "DebugEvent"):
        path = MSG_DIR / f"{name}.msg"
        assert path.is_file()
        assert path.read_text(encoding="utf-8").strip()


def test_control_sources_are_decoupled_from_debug_telemetry():
    controller_dir = REPO / "src" / "line_follow_ws" / "src" / "line_follower" / "src"
    for path in controller_dir.glob("*.cpp"):
        text = path.read_text(encoding="utf-8", errors="replace")
        assert "aic_debug" not in text
        assert "/aic_debug/" not in text
