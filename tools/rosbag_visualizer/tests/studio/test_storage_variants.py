from pathlib import Path

from synthetic_studio import make_demo_bag
from studio.cache import build_cache


def test_mcap_and_zstd_message(tmp_path):
    for name, storage, compression in (
        ("mcap_case", "mcap", "none"),
        ("zstd_case", "sqlite3", "message"),
    ):
        bag, _ = make_demo_bag(tmp_path, name, "baseline", "ring", duration=4.0, fps=6,
                               storage=storage, compression=compression)
        result = build_cache(bag, tmp_path / "cache")
        assert result.bundle["duration"] > 2
        assert len(result.bundle["frames"]) >= 10
        assert result.bundle["availability"]["yolo"]["state"] == "recorded"
