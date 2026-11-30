from pathlib import Path

from fastapi.testclient import TestClient


def test_cache_contains_required_channels(tiny_cache):
    bundle = tiny_cache.bundle
    assert bundle["source"] == "synthetic"
    assert bundle["duration"] > 5
    assert len(bundle["frames"]) > 20
    assert "odom_v" in bundle["series"]
    assert "cmd_v" in bundle["series"]
    assert bundle["availability"]["yolo"]["state"] == "recorded"
    assert bundle["vision"]
    assert any(event["kind"] == "yellow_trigger" for event in bundle["events"])
    yolo = (tiny_cache.cache_dir / "yolo.json").read_text()
    assert "detections" in yolo


def test_api_endpoints(tiny_cache):
    from studio import server
    server.store = server.StudioStore(tiny_cache.cache_dir.parent)
    app = server.create_app()
    client = TestClient(app)
    assert client.get("/api/health").status_code == 200
    runs = client.get("/api/runs").json()["runs"]
    assert runs and runs[0]["frames"] > 20
    run_id = runs[0]["id"]
    assert client.get(f"/api/runs/{run_id}").status_code == 200
    assert client.get(f"/api/runs/{run_id}/yolo").status_code == 200
    assert client.get(f"/api/runs/{run_id}/avoid").status_code == 200
    response = client.get(f"/api/runs/{run_id}/frame/5?mode=raw")
    assert response.status_code == 200
    assert response.headers["content-type"] == "image/jpeg"
    segment = client.get(f"/api/runs/{run_id}/segment?start=1&end=4").json()
    assert segment["available"]
