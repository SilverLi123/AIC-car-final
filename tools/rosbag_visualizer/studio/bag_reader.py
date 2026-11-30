"""Bag discovery and portable decoding for AIC Debug Studio.

Supports ROS 2 SQLite3 and MCAP bags, message-level zstd compression (rosbags
handles the decompression before handing payloads to us), sharded bags, and
bags without ``metadata.yaml``.  Custom TROS ``ai_msgs`` types are registered
locally so a plain development laptop does not need a ROS installation.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import re
from typing import Iterator, Optional

import yaml
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from . import ai_msgs


STORAGE_SUFFIXES = {
    ".db3": "sqlite3", ".mcap": "mcap",
    ".db3.zstd": "sqlite3", ".mcap.zstd": "mcap",
}


def storage_for_file(path: Path) -> Optional[str]:
    name = path.name.lower()
    for suffix, storage in STORAGE_SUFFIXES.items():
        if name.endswith(suffix):
            return storage
    return None
PARAM_CANDIDATES = (
    "line_follower_params.yaml",
    "params.yaml",
    "param.yaml",
    "config.yaml",
)


def _safe_name(text: str) -> str:
    text = re.sub(r"[^A-Za-z0-9._-]+", "-", text).strip("-").lower()
    return text or "run"


def _read_yaml(path: Path) -> dict:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8", errors="replace"))
        return data if isinstance(data, dict) else {}
    except (OSError, yaml.YAMLError):
        return {}


def _find_upwards(start: Path, names: tuple[str, ...], limit: int = 4) -> Optional[Path]:
    current = start
    for _ in range(limit):
        for name in names:
            candidate = current / name
            if candidate.is_file():
                return candidate
        if current.parent == current:
            break
        current = current.parent
    return None


@dataclass
class BagSource:
    """A resolved bag: storage files plus sidecar metadata/parameters."""

    root: Path
    storage_files: list[Path]
    storage: str
    metadata: dict = field(default_factory=dict)
    run_meta: dict = field(default_factory=dict)
    params_file: Optional[Path] = None
    run_meta_file: Optional[Path] = None
    name: str = ""
    fingerprint: str = ""

    @property
    def size_bytes(self) -> int:
        return sum(p.stat().st_size for p in self.storage_files if p.is_file())

    @property
    def has_metadata_yaml(self) -> bool:
        return bool(self.metadata)


def resolve_bag(path: Path) -> BagSource:
    """Resolve a directory or a single .db3/.mcap into a BagSource.

    Accepted layouts:
      * ``run/`` containing ``metadata.yaml`` + ``*.db3`` / ``*.mcap``
      * ``run/bag/`` containing the storage files (the AIC recorder layout)
      * a single storage file (its parent directory is used for sidecars)
    """
    path = path.expanduser().resolve()
    if not path.exists():
        raise FileNotFoundError(f"录包路径不存在：{path}")

    if path.is_file():
        detected = storage_for_file(path)
        if not detected:
            raise ValueError(f"不支持的录包文件：{path.name}（仅支持 .db3 / .mcap / .zstd）")
        root = path.parent
        files = [path]
        storage = detected
    else:
        root = path
        candidates = [p for p in sorted(path.glob("*")) if storage_for_file(p)]
        if not candidates:
            nested = path / "bag"
            if nested.is_dir():
                root = nested
                candidates = [p for p in sorted(nested.glob("*")) if storage_for_file(p)]
        if not candidates:
            raise ValueError(f"目录中没有 .db3 / .mcap / .zstd 文件：{path}")
        files = candidates
        storages = {storage_for_file(p) for p in files}
        if len(storages) > 1:
            raise ValueError(f"同一录包混合了多种存储格式：{sorted(storages)}")
        storage = storages.pop()

    metadata = _read_yaml(root / "metadata.yaml")
    meta_info = metadata.get("rosbag2_bagfile_information", {}) if isinstance(metadata, dict) else {}
    if meta_info and meta_info.get("storage_identifier"):
        storage = str(meta_info["storage_identifier"]).lower()

    run_meta_file = _find_upwards(root, ("run_meta.json",), limit=4)
    run_meta = _read_yaml(run_meta_file) if run_meta_file else {}

    params_file = _find_upwards(root, PARAM_CANDIDATES, limit=4)
    if params_file is None and run_meta.get("params_file"):
        candidate = Path(str(run_meta["params_file"])).expanduser()
        if candidate.is_file():
            params_file = candidate
    if params_file is None:
        yaml_candidates = sorted(list(root.glob("*.yaml")) + list(root.glob("*.yml")))
        yaml_candidates = [p for p in yaml_candidates if p.name != "metadata.yaml"]
        if yaml_candidates:
            params_file = yaml_candidates[0]

    # Prefer run_meta bag_name, then the directory immediately around the bag.
    name = str(run_meta.get("bag_name") or "").strip()
    if not name:
        name = root.parent.name if root.name == "bag" else root.name

    digest = hashlib.sha1()
    for file in files:
        stat = file.stat()
        digest.update(f"{file.name}:{stat.st_size}:{stat.st_mtime_ns}".encode())
    if params_file and params_file.is_file():
        digest.update(params_file.read_bytes()[:65536])
    digest.update(json.dumps(run_meta, sort_keys=True, ensure_ascii=False).encode())

    return BagSource(
        root=root,
        storage_files=files,
        storage=storage,
        metadata=meta_info,
        run_meta=run_meta,
        params_file=params_file,
        run_meta_file=run_meta_file,
        name=name,
        fingerprint=digest.hexdigest()[:16],
    )


def discover_bags(root: Path, max_depth: int = 4) -> list[Path]:
    """Recursively find bag directories/files below ``root``."""
    root = root.expanduser().resolve()
    if root.is_file():
        return [root]
    found: list[Path] = []
    storage_dirs: set[Path] = set()
    for suffix in (".db3", ".db3.zstd", ".mcap", ".mcap.zstd"):
        for file in root.rglob(f"*{suffix}"):
            if any(part.startswith(".") for part in file.relative_to(root).parts):
                continue
            parent = file.parent
            # A run directory contains all shards in one directory.
            if parent not in storage_dirs:
                storage_dirs.add(parent)
                found.append(parent)
    return sorted(found)


class BagReader:
    """Thin wrapper around :class:`rosbags.highlevel.AnyReader`."""

    def __init__(self, source: BagSource, default_typestore=None):
        self.source = source
        self.store = default_typestore or get_typestore(Stores.ROS2_HUMBLE)
        ai_msgs.register(self.store)

    def _open(self):
        # Passing the directory lets AnyReader read metadata.yaml and apply
        # message-level zstd compression.  A bare .db3 (no metadata) must be
        # passed as an explicit file list.
        if (self.source.root / "metadata.yaml").is_file():
            paths = [self.source.root]
        else:
            paths = [p for p in self.source.storage_files]
        return AnyReader(paths, default_typestore=self.store)

    def connections(self):
        with self._open() as reader:
            return list(reader.connections)

    def topic_catalog(self) -> list[dict]:
        """Topic metadata without decoding payloads."""
        with self._open() as reader:
            rows = []
            for conn in reader.connections:
                rows.append(
                    {
                        "name": conn.topic,
                        "type": conn.msgtype,
                        "count": int(getattr(conn, "msgcount", 0) or 0),
                        "extension": getattr(conn, "ext", None),
                    }
                )
            return sorted(rows, key=lambda row: row["name"])

    def messages(self, topics=None) -> Iterator[tuple[str, str, int, bytes]]:
        """Yield ``(topic, msgtype, record_ns, raw_bytes)`` sorted by record time."""
        wanted = set(topics) if topics else None
        with self._open() as reader:
            connections = [c for c in reader.connections if wanted is None or c.topic in wanted]
            if not connections:
                return
            for conn, timestamp, raw in reader.messages(connections=connections):
                yield conn.topic, conn.msgtype, int(timestamp), raw

    def deserialize(self, msgtype: str, raw: bytes):
        return self.store.deserialize_cdr(raw, msgtype)

    def read_messages(self, topics=None) -> Iterator[tuple[str, str, int, object]]:
        for topic, msgtype, timestamp, raw in self.messages(topics):
            try:
                msg = self.deserialize(msgtype, raw)
            except Exception:  # noqa: BLE001 - individual corrupt messages must not kill a run
                if msgtype.endswith("/PerceptionTargets"):
                    msg = ai_msgs.parse_perception_targets_cdr(raw)
                else:
                    msg = None
                if msg is None:
                    yield topic, msgtype, timestamp, None
                    continue
            yield topic, msgtype, timestamp, msg
