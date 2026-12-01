import hashlib
import json
from pathlib import Path
import sys

import pytest
from fastapi.testclient import TestClient


@pytest.fixture
def car(tmp_path):
    from studio.car_bags import CarBags

    remote = tmp_path / "remote"
    remote.mkdir()
    return CarBags("sunrise@172.20.10.3", remote.as_posix(), tmp_path / "downloads")


def make_bag(car, name, *, complete=True):
    directory = Path(car.remote_root) / name
    directory.mkdir()
    (directory / "record_0.db3").write_bytes(b"recording")
    if complete:
        (directory / "metadata.yaml").write_text("metadata: example")
        (directory / "run_meta.json").write_text(json.dumps({
            "map": "ring", "tag": "V4", "duration_sec": 849439557,
            "started_at": "2000-01-01T00:01:26Z", "ended_at": "2026-12-01T11:27:23Z",
        }))
    return directory


def local_remote(car, monkeypatch):
    from studio import car_bags

    monkeypatch.setattr(car, "_command", lambda *args: [
        sys.executable, str(car_bags.REMOTE_HELPER), car.remote_root, *args,
    ])


def test_catalog_uses_completion_date_and_excludes_unfinished_bag(car, monkeypatch):
    local_remote(car, monkeypatch)
    make_bag(car, "ring_test_20000101_080126")
    make_bag(car, "ring_in_progress", complete=False)
    (Path(car.remote_root) / "linked").symlink_to(Path(car.remote_root) / "ring_test_20000101_080126")

    entries = car.list()
    assert [(bag["name"], bag["recorded_at"], bag["duration"]) for bag in entries] == [
        ("ring_test_20000101_080126", "2026-12-01T11:27:23+00:00", None),
    ]


def test_download_validates_version_and_keeps_verified_params(car, monkeypatch):
    from studio.car_bags import CarBagError

    local_remote(car, monkeypatch)
    bag = make_bag(car, "ring_test")
    params = Path(car.remote_root).parent / "src/line_follow_ws/src/line_follower/config/parameter_presets/ring.yaml"
    params.parent.mkdir(parents=True)
    params.write_text("target_speed: 0.62\n")
    meta_file = bag / "run_meta.json"
    meta = json.loads(meta_file.read_text())
    meta.update(params_file=str(params), params_sha256=hashlib.sha256(params.read_bytes()).hexdigest())
    meta_file.write_text(json.dumps(meta))

    entry, = car.list()
    local = car.download(entry["name"], entry["revision"], lambda *_: None)
    assert (local / "record_0.db3").read_bytes() == b"recording"
    assert (local / "params.yaml").read_bytes() == params.read_bytes()
    assert car.download(entry["name"], entry["revision"], lambda *_: None) == local

    (bag / "record_0.db3").write_bytes(b"new bag version")
    changed, = car.list()
    assert changed["revision"] != entry["revision"]
    (bag / "record_0.db3").write_bytes(b"bag changed after listing")
    with pytest.raises(CarBagError):
        car.download(changed["name"], changed["revision"], lambda *_: None)
    assert not car.local_path(changed["name"], changed["revision"]).exists()

    params.write_text("target_speed: 0.68\n")
    different, = car.list()
    assert not different["has_params"]
    imported = car.download(different["name"], different["revision"], lambda *_: None)
    assert not (imported / "params.yaml").exists()


def test_car_routes_reject_cross_origin_and_unlisted_paths(car, monkeypatch):
    from studio import server

    local_remote(car, monkeypatch)
    make_bag(car, "ring_test")
    monkeypatch.setenv("AIC_STUDIO_AUTO_SCAN", "0")
    client = TestClient(server.create_app(car_bags=car))
    assert client.get("/api/car/bags", headers={"Origin": "https://other.test"}).status_code == 403
    assert client.post("/api/car/import", json={"name": "../private", "revision": "0" * 32}).status_code == 422
    assert client.get("/api/car/bags").json()["bags"][0]["name"] == "ring_test"


def test_fast_import_preserves_telemetry_and_labels_missing_images(car, monkeypatch, tiny_bag, tmp_path):
    import shutil
    from studio.bag_reader import BagReader, resolve_bag
    from studio.cache import build_cache

    local_remote(car, monkeypatch)
    source, _ = tiny_bag
    remote = Path(car.remote_root) / "ring_real"
    shutil.copytree(source, remote)
    entry, = car.list()
    assert entry["supports_telemetry"]
    complete = car.download(entry["name"], entry["revision"], lambda *_: None)
    complete_source = BagReader(resolve_bag(complete)).topic_catalog()
    assert any(topic["type"] in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage") for topic in complete_source)
    telemetry = car.download(entry["name"], entry["revision"], lambda *_: None, "telemetry")
    assert telemetry != complete
    catalog = BagReader(resolve_bag(telemetry)).topic_catalog()
    assert any(topic["name"] == "/odom" for topic in catalog)
    assert all(topic["type"] not in ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage") for topic in catalog)
    result = build_cache(telemetry, tmp_path / "processed")
    assert result.bundle["capture"] == "telemetry"
    assert result.bundle["frames"] == []
    assert result.bundle["duration"] > 5
    assert result.bundle["series"]["odom_v"]["points"]
