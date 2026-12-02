#!/usr/bin/env bash
set -Eeuo pipefail

WS_ROOT="/home/sunrise/aic_car_ring_s060_opt_20261203"
export LINE_WS="$WS_ROOT/src/line_follow_ws"

MODEL_V8="/home/sunrise/aic_car_v2_20261126/yolo/v8_yolov8s/best_modified_yolov8s_v8.bin"
MODEL_V7="/home/sunrise/aic_car_v2_20261126/yolo/v7_frombase_yolov8s/best_modified_yolov8s_v7_frombase.bin"
MODEL_V3="/home/sunrise/aic_car_v2_20261126/yolo/v3_yolov8n/best_modified_yolov8_v3.bin"

MODE="opt"
MODE_SET=false
MODEL_TAG="V8"
YOLO_MODEL="$MODEL_V8"
NO_RECORD=false
FULL_BAG=false
EXTRA_ARGS=()

usage() {
  cat <<'USAGE'
用法：
  bash /home/sunrise/aic_car_ring_s060_opt_20261203/run_ring_s060_opt.sh [模式] [选项]

Ring 地图 s060 优化版（默认 v8_yolov8s 新模型 + 平顺弯道速度与预瞄 + 柔和红障 + ring_digit_pass 防早弃与偏线护栏）：

模式（默认 opt）：
  opt           YOLO_RING_S060_OPT_V1.yaml（推荐，基于 86133ce s060 优化 V3）
  orig          直接回退调用 /home/sunrise/aic_car_ring_groundcone_86133ce/run_ring_86133ce.sh s060

选项：
  --v8          使用最新 v8 模型（默认：best_modified_yolov8s_v8.bin）
  --v7          使用 v7_frombase 模型（best_modified_yolov8s_v7_frombase.bin）
  --v3          使用 v3 模型（best_modified_yolov8_v3.bin）
  --no-record   不录包
  --full-bag    使用完整录包脚本（含 /image_raw 与 zstd，默认使用无卡顿轻量遥测录包）
  -h, --help    显示本帮助

其余参数（如 --skip-chassis、--record-tag、--note 等）将透传给 start_line_following.sh。
USAGE
}

while (($#)); do
  case "$1" in
    opt|orig)
      if [[ "$MODE_SET" == true ]]; then
        echo "重复指定模式：$1（已选择 $MODE）" >&2
        exit 2
      fi
      MODE="$1"
      MODE_SET=true
      shift
      ;;
    --v8)
      YOLO_MODEL="$MODEL_V8"
      MODEL_TAG="V8"
      shift
      ;;
    --v7)
      YOLO_MODEL="$MODEL_V7"
      MODEL_TAG="V7"
      shift
      ;;
    --v3)
      YOLO_MODEL="$MODEL_V3"
      MODEL_TAG="V3"
      shift
      ;;
    --no-record)
      NO_RECORD=true
      shift
      ;;
    --full-bag)
      FULL_BAG=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

if [[ "$MODE" == "orig" ]]; then
  ORIG_ARGS=(s060)
  if [[ "$MODEL_TAG" == "V3" ]]; then
    ORIG_ARGS+=(--v3)
  elif [[ "$MODEL_TAG" == "V7" ]]; then
    ORIG_ARGS+=(--v7)
  else
    ORIG_ARGS+=(--v7 --yolo-model "$MODEL_V8")
  fi
  if [[ "$NO_RECORD" == true ]]; then
    ORIG_ARGS+=(--no-record)
  fi
  if [[ "$FULL_BAG" == true ]]; then
    ORIG_ARGS+=(--full-bag)
  fi
  if ((${#EXTRA_ARGS[@]} > 0)); then
    ORIG_ARGS+=("${EXTRA_ARGS[@]}")
  fi
  exec bash /home/sunrise/aic_car_ring_groundcone_86133ce/run_ring_86133ce.sh "${ORIG_ARGS[@]}"
fi

PRESET="YOLO_RING_S060_OPT_V1.yaml"

if [[ "$FULL_BAG" == true ]]; then
  START_SCRIPT="/home/sunrise/aic_car_v2_20261126/src/scripts/start_line_following.sh"
else
  START_SCRIPT="$WS_ROOT/src/scripts/start_line_following.sh"
fi

HAS_RECORD_FLAG=false
HAS_NOTE_FLAG=false
if ((${#EXTRA_ARGS[@]} > 0)); then
  for arg in "${EXTRA_ARGS[@]}"; do
    case "$arg" in
      --record|--record-tag|--no-record) HAS_RECORD_FLAG=true ;;
      --note) HAS_NOTE_FLAG=true ;;
    esac
  done
fi

CMD=(
  bash "$START_SCRIPT"
  --map ring
  --params "$PRESET"
  --yolo
  --yolo-model "$YOLO_MODEL"
)

if [[ "$NO_RECORD" == true ]]; then
  CMD+=(--no-record)
elif [[ "$HAS_RECORD_FLAG" == false ]]; then
  CMD+=(--record-tag "RING_S060_OPT_V5_${MODEL_TAG}")
fi

if [[ "$NO_RECORD" == false && "$HAS_NOTE_FLAG" == false ]]; then
  CMD+=(--note "s060_opt_v5 mode=${MODE} model=${MODEL_TAG}")
fi

if ((${#EXTRA_ARGS[@]} > 0)); then
  CMD+=("${EXTRA_ARGS[@]}")
fi

cd "$WS_ROOT"
exec "${CMD[@]}"
