"""Command line entry points for AIC Debug Studio."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from .bag_reader import discover_bags
from .cache import build_cache


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m studio", description="AIC Debug Studio")
    sub = parser.add_subparsers(dest="command", required=True)

    serve = sub.add_parser("serve", help="start the web workbench")
    serve.add_argument("--host", default="127.0.0.1")
    serve.add_argument("--port", type=int, default=8765)
    serve.add_argument("--reload", action="store_true")

    build = sub.add_parser("import", help="build caches for bags")
    build.add_argument("paths", nargs="+", help="bag directories or parent directories")
    build.add_argument("--cache", default=str(ROOT / ".cache"))

    listing = sub.add_parser("list", help="list cached runs")
    listing.add_argument("--cache", default=str(ROOT / ".cache"))

    args = parser.parse_args(argv)
    if args.command == "serve":
        import uvicorn
        uvicorn.run("studio.server:app", host=args.host, port=args.port, reload=args.reload)
    elif args.command == "import":
        cache_root = Path(args.cache).expanduser()
        for raw in args.paths:
            path = Path(raw).expanduser()
            bags = discover_bags(path) if path.is_dir() and not any(path.glob("*.[dm][ba][3c]*")) else [path]
            for bag in bags:
                print(f"[import] {bag}")
                started = time.time()
                result = build_cache(bag, cache_root, lambda message, fraction: None)
                bundle = result.bundle
                print(f"  -> {bundle['id']} {bundle['name']} "
                      f"{bundle['duration']}s {len(bundle['frames'])} frames "
                      f"({time.time()-started:.1f}s)")
    elif args.command == "list":
        cache_root = Path(args.cache).expanduser()
        for bundle_file in sorted(cache_root.glob("*/bundle.json")):
            bundle = json.loads(bundle_file.read_text(encoding="utf-8"))
            print(f"{bundle['id']}  {bundle['name']}  {bundle.get('duration')}s  "
                  f"{len(bundle.get('frames', []))} frames  {len(bundle.get('anomalies', []))} anomalies")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
