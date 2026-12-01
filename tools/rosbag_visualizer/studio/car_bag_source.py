"""Read-only helper sent to the car over SSH. Uses only Python's standard library."""

from contextlib import closing
from datetime import datetime, timezone
import hashlib
import io
from importlib.util import find_spec
import json
from pathlib import Path
import re
import sqlite3
import stat
import sys
import tarfile
import tempfile

BAG_NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,239}")
STORAGE_SUFFIXES = (".db3", ".mcap", ".db3.zstd", ".mcap.zstd")
PARAMS = ("line_follower_params.yaml", "params.yaml", "param.yaml", "config.yaml")
IMAGE_TYPES = ("sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage", "stereo_msgs/msg/DisparityImage")


def regular(path):
    try:
        return stat.S_ISREG(path.lstat().st_mode)
    except FileNotFoundError:
        return False


def read_small(path):
    with path.open("rb") as stream:
        return stream.read(2 * 1024 * 1024 + 1)


def read_meta(path):
    if not regular(path):
        return {}
    try:
        value = json.loads(read_small(path))
    except (UnicodeError, ValueError):
        return {}
    return value if isinstance(value, dict) else {}


def verified_params(root, meta):
    raw = meta.get("params_file")
    digest = meta.get("params_sha256")
    if not isinstance(raw, str) or not isinstance(digest, str):
        return None
    config = (root.parent / "src/line_follow_ws/src/line_follower/config").resolve()
    path = Path(raw)
    if not path.is_absolute() or path.suffix not in (".yaml", ".yml"):
        return None
    # Only read project YAMLs and only use bytes whose digest matches the run.
    path = path.resolve()
    if not path.is_relative_to(config) or not regular(path):
        return None
    data = read_small(path)
    if len(data) <= 2 * 1024 * 1024 and hashlib.sha256(data).hexdigest() == digest:
        return data
    return None


def inspect(root, directory):
    if not BAG_NAME.fullmatch(directory.name) or directory.is_symlink() or not directory.is_dir():
        return None
    candidates = [directory, directory / "bag"]
    storage = next((p for p in candidates if not p.is_symlink() and regular(p / "metadata.yaml")), None)
    if storage is None:
        return None
    shards = sorted(p for p in storage.iterdir() if p.name.lower().endswith(STORAGE_SUFFIXES) and regular(p))
    if not shards or any(p.name.endswith(("-wal", "-shm", "-journal")) for p in storage.iterdir()):
        return None
    paths = [storage / "metadata.yaml", *shards]
    paths.extend(p for base in dict.fromkeys((directory, storage)) for p in sorted(base.iterdir())
                 if regular(p) and (p.name == "run_meta.json" or p.name in PARAMS or
                                    (p.name != "metadata.yaml" and p.suffix in (".yaml", ".yml"))))
    params = any(p.suffix in (".yaml", ".yml") and p.name != "metadata.yaml" for p in paths)
    meta = read_meta(directory / "run_meta.json") or read_meta(storage / "run_meta.json")
    recovered = None if params else verified_params(root, meta)
    files = {}
    identity = []
    for path in paths:
        name = path.relative_to(directory).as_posix()
        info = path.stat()
        files[name] = info.st_size
        identity.append((name, info.st_size, info.st_mtime_ns, info.st_ctime_ns))
    if recovered is not None:
        name = (storage / "params.yaml").relative_to(directory).as_posix()
        files[name] = len(recovered)
        identity.append((name, hashlib.sha256(recovered).hexdigest()))

    recorded = datetime.fromtimestamp((storage / "metadata.yaml").stat().st_mtime, timezone.utc)
    try:
        end = datetime.fromisoformat(str(meta.get("ended_at", "")).replace("Z", "+00:00"))
        if end.tzinfo and end.year >= 2020:
            recorded = end.astimezone(timezone.utc)
    except ValueError:
        pass
    duration = meta.get("duration_sec")
    map_name = meta.get("map")
    if map_name not in ("ring", "fork"):
        map_name = directory.name.split("_", 1)[0].lower()
    return ({
        "name": directory.name,
        "revision": hashlib.sha256(json.dumps(identity).encode()).hexdigest()[:32],
        "map": map_name if map_name in ("ring", "fork") else "",
        "tag": str(meta.get("tag") or directory.name)[:240],
        "recorded_at": recorded.isoformat(),
        "duration": duration if type(duration) in (int, float) and 0 < duration < 86400 else None,
        "size_bytes": sum(files.values()),
        "has_params": params or recovered is not None,
        "supports_telemetry": all(p.suffix == ".db3" for p in shards) and find_spec("yaml") is not None,
    }, files, recovered)


def telemetry_shard(source, target):
    with closing(sqlite3.connect(target, uri=True)) as db, db:
        db.execute("ATTACH DATABASE ? AS original", (f"{source.as_uri()}?mode=ro&immutable=1",))
        db.execute("PRAGMA original.trusted_schema=OFF")
        for table in ("schema", "message_definitions"):
            if db.execute("SELECT 1 FROM original.sqlite_master WHERE type='table' AND name=?", (table,)).fetchone():
                db.execute(f"CREATE TABLE {table} AS SELECT * FROM original.{table}")
        db.execute("CREATE TABLE topics AS SELECT * FROM original.topics WHERE type NOT IN (?, ?, ?)", IMAGE_TYPES)
        db.execute("""
            CREATE TABLE messages AS
            SELECT id, topic_id, timestamp, data FROM original.messages
            WHERE topic_id IN (SELECT id FROM topics)
        """)
        db.execute("CREATE INDEX timestamp_idx ON messages(timestamp)")
        start, end, count = db.execute("SELECT min(timestamp), max(timestamp), count(*) FROM messages").fetchone()
        messages = db.execute("""
            SELECT name, count(*) FROM messages JOIN topics ON topics.id=messages.topic_id GROUP BY name
        """).fetchall()
    return start, end, count, messages


def telemetry_files(files, scratch):
    import yaml

    metadata_name = next(name for name in files if Path(name).name == "metadata.yaml")
    metadata = yaml.safe_load(files[metadata_name].read_bytes())["rosbag2_bagfile_information"]
    if metadata.get("storage_identifier") != "sqlite3" or metadata.get("compression_mode", "").upper() == "FILE":
        raise SystemExit("此录包需要拉取完整数据")
    result = {}
    info, counts = [], {}
    parent = Path(metadata_name).parent
    starts, ends = [], []
    for name, source in files.items():
        if not name.lower().endswith(".db3"):
            result[name] = source
            continue
        target = scratch / Path(name).name
        start, end, count, by_topic = telemetry_shard(source, target)
        if count == 0:
            continue
        starts.append(start)
        ends.append(end)
        info.append({
            "path": Path(name).relative_to(parent).as_posix(), "starting_time": {"nanoseconds_since_epoch": start},
            "duration": {"nanoseconds": end - start}, "message_count": count,
        })
        result[name] = target
        for topic, amount in by_topic:
            counts[topic] = counts.get(topic, 0) + amount
    if not info:
        raise SystemExit("这份录包没有可用于快速分析的非图像消息")
    metadata["relative_file_paths"] = [item["path"] for item in info]
    metadata["files"] = info
    metadata["starting_time"] = {"nanoseconds_since_epoch": min(starts)}
    metadata["duration"] = {"nanoseconds": max(ends) - min(starts)}
    metadata["message_count"] = sum(counts.values())
    metadata["topics_with_message_count"] = [
        {**topic, "message_count": counts[topic["topic_metadata"]["name"]]}
        for topic in metadata["topics_with_message_count"]
        if topic["topic_metadata"]["name"] in counts
    ]
    result[metadata_name] = json.dumps({"rosbag2_bagfile_information": metadata}).encode()
    meta_name = next((name for name in files if Path(name).name == "run_meta.json"), "run_meta.json")
    meta = read_meta(files[meta_name]) if meta_name in files else {}
    result[meta_name] = json.dumps({**meta, "studio_capture": "telemetry"}, ensure_ascii=False).encode()
    return result


def send(files):
    sizes = {name: len(source) if isinstance(source, bytes) else source.stat().st_size
             for name, source in files.items()}
    output = sys.stdout.buffer
    output.write((json.dumps(sizes) + "\n").encode())
    output.flush()
    with tarfile.open(fileobj=output, mode="w|") as archive:
        for name, source in files.items():
            if isinstance(source, bytes):
                record = tarfile.TarInfo(name)
                record.size = len(source)
                archive.addfile(record, io.BytesIO(source))
                continue
            if not regular(source):
                raise SystemExit("录包文件已变化，请刷新车端列表")
            with source.open("rb") as stream:
                record = archive.gettarinfo(fileobj=stream, arcname=name)
                if not record.isfile() or record.size != sizes[name]:
                    raise SystemExit("录包文件已变化，请刷新车端列表")
                archive.addfile(record, stream)


def main():
    root = Path(sys.argv[1]).resolve(strict=True)
    action = sys.argv[2]
    if action == "list":
        rows = []
        for directory in root.iterdir():
            try:
                bag = inspect(root, directory)
            except FileNotFoundError:
                continue  # The recorder or another operator can remove a bag during a scan.
            if bag:
                rows.append(bag[0])
        print(json.dumps(sorted(rows, key=lambda row: row["recorded_at"], reverse=True), ensure_ascii=False))
        return

    name, revision, mode = sys.argv[3:]
    if action != "download" or not BAG_NAME.fullmatch(name) or mode not in ("full", "telemetry"):
        raise SystemExit("无效的车端录包")
    directory = root / name
    bag = inspect(root, directory)
    if not bag or bag[0]["revision"] != revision:
        raise SystemExit("录包已变化或被移除，请刷新车端列表")
    info, paths, recovered = bag
    files = {name: directory / name for name in paths}
    if recovered is not None:
        metadata_name = next(name for name in paths if Path(name).name == "metadata.yaml")
        files[str(Path(metadata_name).with_name("params.yaml"))] = recovered
    if mode == "telemetry":
        if not info["supports_telemetry"]:
            raise SystemExit("此录包需要拉取完整数据")
        with tempfile.TemporaryDirectory(prefix="aic-studio-") as scratch:
            send(telemetry_files(files, Path(scratch)))
    else:
        send(files)
    current = inspect(root, directory)
    if not current or current[0]["revision"] != revision:
        raise SystemExit("传输时录包发生变化，请刷新车端列表")


if __name__ == "__main__":
    main()
