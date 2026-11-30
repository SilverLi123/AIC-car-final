#!/usr/bin/env bash
# One-click launcher for AIC Debug Studio (macOS / Linux / WSL).
set -Eeuo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

PORT="${PORT:-8765}"
HOST="${HOST:-127.0.0.1}"
OPEN_BROWSER=1
while (($#)); do
  case "$1" in
    --no-browser) OPEN_BROWSER=0; shift ;;
    --port) PORT="$2"; shift 2 ;;
    --port=*) PORT="${1#*=}"; shift ;;
    *) echo "未知参数：$1" >&2; exit 2 ;;
  esac
done

PYTHON="${PYTHON:-python3}"
if ! command -v "$PYTHON" >/dev/null 2>&1; then
  echo "未找到 python3，请安装 Python 3.10+ 或设置 PYTHON=/path/to/python3" >&2
  exit 1
fi

# Prefer uv when available because macOS system Python may be too old.
if [[ ! -x .venv/bin/python ]]; then
  if command -v uv >/dev/null 2>&1; then
    echo "[setup] creating Python 3.12 venv with uv"
    uv venv --python 3.12 .venv
    uv pip install --python .venv/bin/python -r requirements-studio.txt
  else
    "$PYTHON" - <<'PY'
import sys
if sys.version_info < (3, 10):
    raise SystemExit("Python 3.10+ is required. Install uv or a newer Python.")
PY
    "$PYTHON" -m venv .venv
    .venv/bin/python -m pip install -U pip >/dev/null
    .venv/bin/python -m pip install -r requirements-studio.txt
  fi
else
  if ! .venv/bin/python -c "import fastapi, rosbags, cv2, yaml, uvicorn" >/dev/null 2>&1; then
    if command -v uv >/dev/null 2>&1; then
      uv pip install --python .venv/bin/python -r requirements-studio.txt
    else
      .venv/bin/python -m pip install -r requirements-studio.txt
    fi
  fi
fi

if [[ ! -d web/dist || ! -f web/dist/index.html ]]; then
  echo "[setup] building web frontend"
  (cd web && npm install --no-audit --no-fund && npm run build)
fi

if [[ ! -d sample_data/demo_ring_baseline ]]; then
  echo "[setup] generating synthetic demo bags (clearly labelled SYNTHETIC)"
  .venv/bin/python synthetic_studio.py --directory sample_data >/dev/null
fi

URL="http://${HOST}:${PORT}"
echo ""
echo "AIC Debug Studio: ${URL}"
echo "按 Ctrl+C 停止。"
echo ""
if [[ "$OPEN_BROWSER" == "1" ]]; then
  (sleep 1; if command -v open >/dev/null 2>&1; then open "$URL"; elif command -v xdg-open >/dev/null 2>&1; then xdg-open "$URL" >/dev/null 2>&1 || true; fi) &
fi
exec .venv/bin/python -m uvicorn studio.server:app --host "$HOST" --port "$PORT" --log-level warning
