"""FastAPI application for AIC Debug Studio."""

from __future__ import annotations

import asyncio
from concurrent.futures import ThreadPoolExecutor
import csv
import io
import json
import os
from pathlib import Path
import sys
import threading
import time
import traceback
from typing import Literal
import uuid

from fastapi import Depends, FastAPI, HTTPException, Query, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, HTMLResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
import cv2

ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = ROOT.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from params import load_params  # noqa: E402

from . import anomaly, compare  # noqa: E402
from .bag_reader import discover_bags, resolve_bag  # noqa: E402
from .cache import build_cache  # noqa: E402
from .car_bags import CarBagError, CarBags  # noqa: E402
from .vision_render import VIEW_MODES, render_view  # noqa: E402

CACHE_ROOT = Path(os.environ.get("AIC_STUDIO_CACHE", ROOT / ".cache")).resolve()
WEB_DIST = ROOT / "web" / "dist"


class StudioStore:
    def __init__(self, cache_root: Path):
        self.cache_root = cache_root
        self.cache_root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.bundles: dict[str, dict] = {}
        self.dirs: dict[str, Path] = {}
        self.load()

    def load(self):
        for bundle_file in self.cache_root.glob("*/bundle.json"):
            try:
                bundle = json.loads(bundle_file.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            self.bundles[bundle["id"]] = bundle
            self.dirs[bundle["id"]] = bundle_file.parent

    def list(self):
        rows = []
        with self.lock:
            bundles = list(self.bundles.values())
        for bundle in bundles:
            rows.append({
                "id": bundle["id"], "name": bundle["name"], "source": bundle["source"],
                "map": bundle.get("map", ""), "tag": bundle.get("tag", ""),
                "duration": bundle.get("duration"), "size_mb": bundle.get("size_mb"),
                "created_at": bundle.get("created_at"),
                "summary": bundle.get("summary", {}),
                "model": bundle.get("model", {}),
                "git_commit": bundle.get("git_commit", ""),
                "anomalies": len(bundle.get("anomalies", [])),
                "frames": len(bundle.get("frames", [])),
                "availability": {key: value.get("state") for key, value in bundle.get("availability", {}).items()},
            })
        rows.sort(key=lambda row: row.get("created_at") or "", reverse=True)
        return rows

    def get(self, run_id: str) -> dict:
        bundle = self.bundles.get(run_id)
        if not bundle:
            raise KeyError(run_id)
        return bundle

    def dir(self, run_id: str) -> Path:
        path = self.dirs.get(run_id)
        if not path:
            raise KeyError(run_id)
        return path

    def add(self, result):
        with self.lock:
            self.bundles[result.run_id] = result.bundle
            self.dirs[result.run_id] = result.cache_dir

    def remove(self, run_id: str):
        bundle = self.get(run_id)
        cache_dir = self.dir(run_id)
        with self.lock:
            self.bundles.pop(run_id, None)
            self.dirs.pop(run_id, None)
        # Only delete a directory inside our cache root.
        resolved = cache_dir.resolve()
        if resolved.parent == self.cache_root.resolve():
            import shutil
            shutil.rmtree(resolved, ignore_errors=True)
        return bundle


class JobManager:
    def __init__(self):
        self.executor = ThreadPoolExecutor(max_workers=2, thread_name_prefix="aic-studio")
        self.jobs: dict[str, dict] = {}
        self.lock = threading.Lock()

    def submit(self, paths: list[Path], store: StudioStore, *, prepare=None, key=None) -> str:
        job_id = uuid.uuid4().hex[:12]
        with self.lock:
            if key is not None:
                for job in self.jobs.values():
                    if job.get("key") == key and job["status"] in ("queued", "running"):
                        return job["id"]
            self.jobs[job_id] = {
                "id": job_id, "status": "queued", "message": "等待导入", "progress": 0.0,
                "runs": [], "errors": [], "created_at": time.time(), "key": key,
            }
        self.executor.submit(self._run, job_id, paths, store, prepare)
        return job_id

    def _update(self, job_id, **values):
        with self.lock:
            self.jobs[job_id].update(values)

    def _run(self, job_id, paths, store, prepare):
        self._update(job_id, status="running", message="开始导入")
        runs, errors = [], []
        for index, path in enumerate(paths):
            def progress(message, fraction, base=index):
                overall = (base + fraction) / max(1, len(paths))
                self._update(job_id, message=f"{path.name}: {message}", progress=round(overall, 3))
            try:
                if prepare is None:
                    result = build_cache(path, store.cache_root, progress)
                else:
                    source = prepare(lambda msg, part: progress(msg, part * 0.55))
                    result = build_cache(source, store.cache_root,
                                         lambda msg, part: progress(msg, 0.55 + part * 0.45))
                store.add(result)
                runs.append(result.run_id)
            except Exception as error:  # noqa: BLE001 - report to UI, keep importing others
                errors.append({"path": str(path), "error": str(error),
                               "traceback": traceback.format_exc(limit=6)})
                self._update(job_id, message=f"{path.name}: {error}")
        status = "done" if not errors else ("partial" if runs else "failed")
        self._update(job_id, status=status, progress=1.0,
                     message=f"已导入 {len(runs)} 个录包" + (f"，{len(errors)} 个失败" if errors else ""),
                     runs=runs, errors=errors, finished_at=time.time())

    def get(self, job_id):
        with self.lock:
            job = self.jobs.get(job_id)
            return {name: value for name, value in job.items() if name != "key"} if job else None


store = StudioStore(CACHE_ROOT)
jobs = JobManager()


def _load_vision_params(bundle: dict) -> dict:
    path = bundle.get("params_file")
    if path and Path(path).is_file():
        try:
            return load_params(Path(path))
        except Exception:
            pass
    from params import parameters
    return parameters()


class ImportRequest(BaseModel):
    paths: list[str] = Field(default_factory=list)


class ScanRequest(BaseModel):
    root: str


class CompareRequest(BaseModel):
    ids: list[str]
    align: str = "time"


class RulesRequest(BaseModel):
    rules: dict


class CarImportRequest(BaseModel):
    name: str = Field(pattern=r"^[A-Za-z0-9][A-Za-z0-9._-]{0,239}$")
    revision: str = Field(pattern=r"^[a-f0-9]{32}$")
    mode: Literal["full", "telemetry"] = "full"


def require_studio_origin(request: Request):
    origin = request.headers.get("origin")
    if (origin and origin != str(request.base_url).rstrip("/")) or request.headers.get(
        "sec-fetch-site"
    ) in ("cross-site", "same-site"):
        raise HTTPException(403, "请从工作台页面访问车端录包")


def create_app(car_bags: CarBags | None = None) -> FastAPI:
    car = car_bags or CarBags.from_env(store.cache_root)
    app = FastAPI(title="AIC Debug Studio", version="1.0.0")
    app.add_middleware(
        CORSMiddleware, allow_origins=["*"], allow_credentials=False,
        allow_methods=["*"], allow_headers=["*"],
    )

    @app.get("/api/health")
    def health():
        return {
            "status": "ok", "version": "1.0.0", "runs": len(store.bundles),
            "cache_root": str(store.cache_root), "time": time.time(),
        }

    @app.get("/api/runs")
    def list_runs():
        return {"runs": store.list()}

    @app.get("/api/runs/{run_id}")
    def get_run(run_id: str):
        try:
            return store.get(run_id)
        except KeyError:
            raise HTTPException(404, "run not found") from None

    @app.get("/api/runs/{run_id}/yolo")
    def get_yolo(run_id: str):
        path = store.dir(run_id) / "yolo.json"
        if not path.is_file():
            raise HTTPException(404, "yolo data not found")
        return JSONResponse(json.loads(path.read_text(encoding="utf-8")))

    @app.get("/api/runs/{run_id}/avoid")
    def get_avoid(run_id: str):
        path = store.dir(run_id) / "avoid.json"
        if not path.is_file():
            raise HTTPException(404, "avoid data not found")
        return JSONResponse(json.loads(path.read_text(encoding="utf-8")))

    @app.get("/api/runs/{run_id}/logs")
    def get_logs(run_id: str, level: str = Query(default="info")):
        path = store.dir(run_id) / "logs.json"
        if not path.is_file():
            return {"logs": []}
        rows = json.loads(path.read_text(encoding="utf-8"))
        threshold = {"debug": 10, "info": 20, "warn": 30, "error": 40}.get(level, 0)
        return {"logs": [row for row in rows if int(row.get("level", 0)) >= threshold][-2000:]}

    @app.get("/api/runs/{run_id}/frame/{index}")
    def get_frame(run_id: str, index: int, mode: str = "raw"):
        bundle = store.get(run_id)
        frames = bundle.get("frames", [])
        if not frames or index < 0 or index >= len(frames):
            raise HTTPException(404, "frame out of range")
        if mode not in VIEW_MODES:
            raise HTTPException(400, f"unknown mode {mode}")
        cache_dir = store.dir(run_id)
        if mode == "debug":
            debug_path = cache_dir / "frames_debug" / f"{index:06d}.jpg"
            if debug_path.is_file():
                return FileResponse(debug_path, media_type="image/jpeg")
            mode = "overlay"
        render_dir = cache_dir / "rendered" / mode
        render_dir.mkdir(parents=True, exist_ok=True)
        target = render_dir / f"{index:06d}.jpg"
        if not target.is_file():
            source = cache_dir / frames[index]["file"]
            image = cv2.imread(str(source), cv2.IMREAD_COLOR)
            if image is None:
                raise HTTPException(500, "cached frame unreadable")
            params = _load_vision_params(bundle)
            try:
                rendered = render_view(image, params, mode)
            except Exception as error:  # noqa: BLE001
                raise HTTPException(500, f"vision render failed: {error}") from error
            ok, encoded = cv2.imencode(".jpg", rendered, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not ok:
                raise HTTPException(500, "JPEG encode failed")
            target.write_bytes(encoded.tobytes())
        return FileResponse(target, media_type="image/jpeg",
                            headers={"Cache-Control": "public, max-age=31536000, immutable"})

    @app.get("/api/runs/{run_id}/frame_at")
    def frame_at(run_id: str, t: float, mode: str = "raw"):
        bundle = store.get(run_id)
        frames = bundle.get("frames", [])
        if not frames:
            raise HTTPException(404, "no frames")
        best = min(range(len(frames)), key=lambda i: abs(frames[i]["t"] - t))
        return get_frame(run_id, best, mode)

    @app.get("/api/runs/{run_id}/segment")
    def segment(run_id: str, start: float, end: float):
        bundle = store.get(run_id)
        # Reconstruct odom rows from trajectory points.
        points = bundle.get("trajectory", {}).get("points", [])
        odom = [
            {"t": row[0], "x": row[1], "y": row[2], "yaw": row[3], "v": row[4],
             "distance": row[5], "w": row[6] if len(row) > 6 else 0.0}
            for row in points
        ]
        from .metrics import window_analysis
        return window_analysis(odom, start, end)

    @app.get("/api/runs/{run_id}/params")
    def get_params(run_id: str):
        return {"params": store.get(run_id).get("params", {})}

    @app.get("/api/runs/{run_id}/export/frames.csv")
    def export_frames(run_id: str):
        bundle = store.get(run_id)
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(["frame", "relative_s", "record_s", "header_s", "skew_ms", "clock", "image_file"])
        for frame in bundle.get("frames", []):
            writer.writerow([frame["i"], frame["t"], frame["record_t"], frame.get("header_t"),
                             frame.get("skew_ms"), frame.get("clock"), frame["file"]])
        return Response(output.getvalue(), media_type="text/csv",
                        headers={"Content-Disposition": f"attachment; filename={run_id}_frames.csv"})

    @app.get("/api/runs/{run_id}/export/events.csv")
    def export_events(run_id: str):
        bundle = store.get(run_id)
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(["id", "t", "t_end", "kind", "label", "source", "confidence", "detail"])
        for event in bundle.get("events", []):
            writer.writerow([event.get("id", ""), event.get("t"), event.get("t_end"),
                             event.get("kind"), event.get("label"), event.get("source"),
                             event.get("confidence"), event.get("detail")])
        return Response(output.getvalue(), media_type="text/csv",
                        headers={"Content-Disposition": f"attachment; filename={run_id}_events.csv"})

    @app.get("/api/runs/{run_id}/export/speed.csv")
    def export_speed(run_id: str):
        bundle = store.get(run_id)
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(["t", "odom_v", "odom_w", "cmd_v", "cmd_w", "centroid_x", "centroid_y"])
        series = bundle.get("series", {})

        def at(key, t):
            points = series.get(key, {}).get("points", [])
            value = ""
            for point in points:
                if point[0] <= t:
                    value = point[1]
                else:
                    break
            return value
        times = sorted({point[0] for key in ("odom_v", "cmd_v", "centroid_x")
                        for point in series.get(key, {}).get("points", [])})
        for t in times:
            writer.writerow([t, at("odom_v", t), at("odom_w", t), at("cmd_v", t),
                             at("cmd_w", t), at("centroid_x", t), at("centroid_y", t)])
        return Response(output.getvalue(), media_type="text/csv",
                        headers={"Content-Disposition": f"attachment; filename={run_id}_speed.csv"})

    @app.get("/api/discover")
    def discover(root: str):
        try:
            bag_root = Path(root).expanduser()
            if not bag_root.is_absolute():
                bag_root = REPO_ROOT / bag_root
            bags = discover_bags(bag_root)
        except OSError as error:
            raise HTTPException(400, str(error)) from None
        rows = []
        for bag in bags:
            try:
                source = resolve_bag(bag)
                rows.append({
                    "path": str(source.root), "name": source.name, "storage": source.storage,
                    "size_mb": round(source.size_bytes / (1024 * 1024), 2),
                    "has_run_meta": bool(source.run_meta),
                    "params_file": str(source.params_file or ""),
                    "already_imported": any(
                        b.get("bag_path") == str(source.root) for b in store.bundles.values()
                    ),
                })
            except Exception as error:  # noqa: BLE001
                rows.append({"path": str(bag), "error": str(error)})
        return {"root": str(root), "bags": rows}

    @app.post("/api/runs/import")
    def import_runs(request: ImportRequest):
        paths = []
        for raw in request.paths:
            path = Path(raw).expanduser()
            if not path.is_absolute():
                path = REPO_ROOT / path
            if not path.exists():
                raise HTTPException(400, f"路径不存在：{raw}")
            # If a parent directory was supplied, expand every bag below it.
            if path.is_dir() and not list(path.glob("*.db3")) and not list(path.glob("*.mcap")):
                paths.extend(discover_bags(path))
            else:
                paths.append(path)
        if not paths:
            raise HTTPException(400, "没有找到可导入的录包")
        job_id = jobs.submit(paths, store)
        return {"job_id": job_id, "count": len(paths)}

    def imported_car_runs():
        with store.lock:
            return {row.get("bag_path"): row["id"] for row in store.bundles.values()}

    @app.get("/api/car/bags", dependencies=[Depends(require_studio_origin)])
    def list_car_bags():
        try:
            rows = car.list()
        except CarBagError as error:
            raise HTTPException(502, str(error)) from None
        imported = imported_car_runs()
        for row in rows:
            path = car.local_path(row["name"], row["revision"])
            row["run_id"] = imported.get(str(path)) or imported.get(str(path / "bag"))
            row["downloaded"] = path.is_dir()
            if row["supports_telemetry"]:
                path = car.local_path(row["name"], row["revision"], "telemetry")
                row["telemetry_run_id"] = imported.get(str(path)) or imported.get(str(path / "bag"))
                row["telemetry_downloaded"] = path.is_dir()
        return {"host": car.host, "bags": rows}

    @app.post("/api/car/import", dependencies=[Depends(require_studio_origin)])
    def import_car_bag(request: CarImportRequest):
        path = car.local_path(request.name, request.revision, request.mode)
        imported = imported_car_runs()
        run_id = imported.get(str(path)) or imported.get(str(path / "bag"))
        if run_id:
            return {"run_id": run_id}
        job_id = jobs.submit(
            [path], store,
            prepare=lambda progress: car.download(request.name, request.revision, progress, request.mode),
            key=str(path),
        )
        return {"job_id": job_id}

    @app.get("/api/jobs/{job_id}")
    def get_job(job_id: str):
        job = jobs.get(job_id)
        if not job:
            raise HTTPException(404, "job not found")
        return job

    @app.delete("/api/runs/{run_id}")
    def delete_run(run_id: str):
        try:
            store.remove(run_id)
        except KeyError:
            raise HTTPException(404, "run not found") from None
        return {"deleted": run_id}

    @app.post("/api/compare")
    def compare_runs(request: CompareRequest):
        bundles = []
        for run_id in request.ids:
            try:
                bundles.append(store.get(run_id))
            except KeyError:
                raise HTTPException(404, f"run not found: {run_id}") from None
        if len(bundles) < 2:
            raise HTTPException(400, "至少选择两个录包")
        yolo = {}
        avoid = {}
        for bundle in bundles:
            path = store.dir(bundle["id"])
            if (path / "yolo.json").is_file():
                yolo[bundle["id"]] = json.loads((path / "yolo.json").read_text(encoding="utf-8"))
            if (path / "avoid.json").is_file():
                avoid[bundle["id"]] = json.loads((path / "avoid.json").read_text(encoding="utf-8"))
        return compare.compare(bundles, yolo, avoid)

    @app.get("/api/rules")
    def get_rules():
        return {"rules": anomaly.load_rules()}

    @app.post("/api/runs/{run_id}/anomalies")
    def reanalyze(run_id: str, request: RulesRequest):
        bundle = store.get(run_id)
        path = store.dir(run_id)
        avoid = json.loads((path / "avoid.json").read_text(encoding="utf-8")) if (path / "avoid.json").is_file() else {}
        yolo = json.loads((path / "yolo.json").read_text(encoding="utf-8")) if (path / "yolo.json").is_file() else {}
        ctx = {
            "series": bundle.get("series", {}),
            "events": bundle.get("events", []),
            "odom": [
                {"t": row[0], "x": row[1], "y": row[2], "yaw": row[3], "v": row[4], "distance": row[5]}
                for row in bundle.get("trajectory", {}).get("points", [])
            ],
            "params": {**(bundle.get("params", {}).get("line_follower_node", {}) or {}),
                       **bundle.get("params", {}).get("detection_turn_controller", {})},
            "topics": bundle.get("topics", []),
            "avoid_frames": avoid.get("frames", []),
            "detections": yolo.get("detections", []),
            "brakes": bundle.get("braking", []),
        }
        return {"anomalies": anomaly.detect(ctx, request.rules)}

    @app.get("/api/config")
    def get_config():
        return {
            "repo_root": str(REPO_ROOT),
            "cache_root": str(store.cache_root),
            "default_scan_roots": [
                str(REPO_ROOT / "data" / "rosbags_raw"),
                str(ROOT / "sample_data"),
            ],
        }

    @app.get("/api")
    def api_root():
        return {"service": "AIC Debug Studio", "docs": "/docs"}

    @app.on_event("startup")
    def auto_import():
        if os.environ.get("AIC_STUDIO_AUTO_SCAN", "1") != "1" or store.bundles:
            return
        roots = [Path(item) for item in os.environ.get(
            "AIC_STUDIO_SCAN_ROOTS",
            f"{REPO_ROOT / 'data' / 'rosbags_raw'},{ROOT / 'sample_data'}",
        ).split(",") if item]
        paths = []
        for root in roots:
            if root.exists():
                paths.extend(discover_bags(root))
        if paths:
            job_id = jobs.submit(paths, store)
            print(f"[studio] auto import job {job_id}: {len(paths)} bag(s)")

    # ---- static frontend -------------------------------------------------
    if WEB_DIST.is_dir():
        assets = WEB_DIST / "assets"
        if assets.is_dir():
            app.mount("/assets", StaticFiles(directory=assets), name="assets")

        @app.get("/", response_class=HTMLResponse)
        def index():
            return FileResponse(WEB_DIST / "index.html")

        @app.get("/{full_path:path}")
        def spa(full_path: str):
            if full_path.startswith("api/"):
                raise HTTPException(404, "not found")
            candidate = WEB_DIST / full_path
            if candidate.is_file():
                return FileResponse(candidate)
            return FileResponse(WEB_DIST / "index.html")
    else:
        @app.get("/", response_class=HTMLResponse)
        def missing_frontend():
            return HTMLResponse(
                "<h1>AIC Debug Studio</h1><p>前端尚未构建。运行 <code>cd tools/rosbag_visualizer/web && npm install && npm run build</code>，"
                "或使用 <code>bash tools/rosbag_visualizer/start_debug_studio.sh</code>。</p>"
            )

    return app


app = create_app()
