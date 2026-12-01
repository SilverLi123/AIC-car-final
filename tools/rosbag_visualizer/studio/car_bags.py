"""List and pull completed car recordings with the local workstation's SSH identity."""

from __future__ import annotations

import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import shutil
import subprocess
import tarfile
import tempfile
import threading

from .car_bag_source import BAG_NAME, STORAGE_SUFFIXES

REMOTE_HELPER = Path(__file__).with_name("car_bag_source.py")
DEFAULT_HOST = "sunrise@172.20.10.3"
DEFAULT_ROOT = "/home/sunrise/aic_car_v2_20261126/recorded_bags"
REVISION = re.compile(r"[a-f0-9]{32}")
SSH_TARGET = re.compile(r"(?:[A-Za-z_][A-Za-z0-9_-]*@)?[A-Za-z0-9][A-Za-z0-9.-]*")
CHUNK_SIZE = 512 * 1024


class CarBagError(RuntimeError):
    pass


class CarBags:
    def __init__(self, host: str, remote_root: str, download_root: Path):
        self.host = host
        self.remote_root = remote_root
        self.download_root = download_root

    @classmethod
    def from_env(cls, cache_root: Path) -> CarBags:
        return cls(os.getenv("AIC_STUDIO_CAR_HOST", DEFAULT_HOST),
                   os.getenv("AIC_STUDIO_CAR_BAGS", DEFAULT_ROOT),
                   cache_root / "car_bags")

    def _command(self, *args):
        if not SSH_TARGET.fullmatch(self.host) or not PurePosixPath(self.remote_root).is_absolute():
            raise CarBagError("车端 SSH 地址或录包目录无效，请检查启动配置")
        remote = shlex.join(["python3", "-c", REMOTE_HELPER.read_text(encoding="utf-8"), self.remote_root, *args])
        return [
            "ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ForwardAgent=no", "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=2",
            self.host, remote,
        ]

    def list(self) -> list[dict]:
        try:
            result = subprocess.run(self._command("list"), capture_output=True, text=True,
                                    encoding="utf-8", timeout=12)
            if result.returncode:
                raise CarBagError(self._ssh_error(result.stderr))
            rows = json.loads(result.stdout)
        except subprocess.TimeoutExpired as error:
            raise CarBagError("连接小车超时，请确认小车已开机且电脑已连接小车网络，再刷新") from error
        except FileNotFoundError as error:
            raise CarBagError("找不到 SSH 客户端，请安装或启用 OpenSSH") from error
        except (UnicodeError, ValueError) as error:
            raise CarBagError("小车返回的录包列表无法读取，请刷新重试") from error
        return rows

    def _ssh_error(self, stderr: str) -> str:
        detail = stderr.strip().splitlines()
        return f"访问小车失败（{self.host}）" + (f"：{detail[-1]}" if detail else "")

    def local_path(self, name: str, revision: str, mode: str = "full") -> Path:
        if not BAG_NAME.fullmatch(name) or not REVISION.fullmatch(revision) or mode not in ("full", "telemetry"):
            raise CarBagError("无效的车端录包标识")
        folder = f"{revision}-telemetry" if mode == "telemetry" else revision
        return self.download_root / folder / name

    def download(self, name, revision, progress, mode="full") -> Path:
        destination = self.local_path(name, revision, mode)
        if destination.is_dir():
            progress("已下载，复用本地录包", 1.0)
            return destination
        self.download_root.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix=".download-", dir=self.download_root) as tmp:
            staging = Path(tmp) / name
            staging.mkdir()
            self._receive(name, revision, mode, staging, progress)
            destination.parent.mkdir(exist_ok=True)
            staging.rename(destination)
        return destination

    def _receive(self, name, revision, mode, staging, progress):
        with tempfile.TemporaryFile() as stderr:
            try:
                process = subprocess.Popen(self._command("download", name, revision, mode),
                                           stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=stderr)
            except FileNotFoundError as error:
                raise CarBagError("找不到 SSH 客户端，请安装或启用 OpenSSH") from error
            with process:
                timer = threading.Timer(3600, process.kill)
                timer.daemon = True
                timer.start()
                try:
                    header = process.stdout.readline(65536)
                    if not header:
                        process.wait()
                    if process.poll() not in (None, 0):
                        stderr.seek(0)
                        raise CarBagError(self._ssh_error(stderr.read().decode("utf-8", "replace")))
                    expected = json.loads(header)
                    if not isinstance(expected, dict) or not expected or any(
                        not safe_member(path) or type(size) is not int or size < 0
                        for path, size in expected.items()
                    ):
                        raise CarBagError("小车返回了无效的文件清单")
                    total = sum(expected.values())
                    if shutil.disk_usage(staging).free < total:
                        raise CarBagError(f"本机空间不足，录包需要 {total / 1024**2:.0f} MiB")
                    received = set()
                    copied = 0
                    with tarfile.open(fileobj=process.stdout, mode="r|") as archive:
                        for entry in archive:
                            if not entry.isfile() or expected.get(entry.name) != entry.size or entry.name in received:
                                raise CarBagError("录包文件与车端清单不一致，请刷新重试")
                            target = staging / entry.name
                            target.parent.mkdir(exist_ok=True)
                            with archive.extractfile(entry) as source, target.open("xb") as output:
                                while chunk := source.read(CHUNK_SIZE):
                                    output.write(chunk)
                                    copied += len(chunk)
                                    progress(f"正在传输 {copied / 1024**2:.0f} / {total / 1024**2:.0f} MiB",
                                             copied / max(1, total))
                            received.add(entry.name)
                    # Drain the tar end blocks before waiting for the remote process.
                    while process.stdout.read(CHUNK_SIZE):
                        pass
                    if process.wait():
                        stderr.seek(0)
                        raise CarBagError(self._ssh_error(stderr.read().decode("utf-8", "replace")))
                    if received != expected.keys() or copied != total:
                        raise CarBagError("录包传输不完整，请重试")
                except (tarfile.TarError, UnicodeError, ValueError) as error:
                    raise CarBagError("录包传输中断，请确认小车网络后重试") from error
                finally:
                    timer.cancel()
                    if process.poll() is None:
                        process.kill()


def safe_member(name: str) -> bool:
    path = PurePosixPath(name)
    return (
        not any(c in name for c in ("\\", "\x00", ":"))
        and name == path.as_posix() and not path.is_absolute()
        and (len(path.parts) == 1 or len(path.parts) == 2 and path.parts[0] == "bag")
        and path.name not in ("", ".", "..")
        and (path.name == "run_meta.json" or path.name.lower().endswith((*STORAGE_SUFFIXES, ".yaml", ".yml")))
    )
