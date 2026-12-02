#!/usr/bin/env bash
set -Eeuo pipefail

WS_ROOT="/home/sunrise/aic_car_ring_s060_opt_20261203"
export LINE_WS="$WS_ROOT/src/line_follow_ws"

MODEL_V8="/home/sunrise/aic_car_v2_20261126/yolo/v8_yolov8s/best_modified_yolov8s_v8.bin"
MODEL_V7="/home/sunrise/aic_car_v2_20261126/yolo/v7_frombase_yolov8s/best_modified_yolov8s_v7_frombase.bin"
MODEL_V3="/home/sunrise/aic_car_v2_20261126/yolo/v3_yolov8n/best_modified_yolov8_v3.bin"

MODE="v15"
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

Ring 地图 s060 优化版（默认 V15 横向加速度弯速精调 + 软边线护栏收紧 + mux 快速回中 + v8_yolov8s）：

模式（默认 v15）：
  v15 / opt     YOLO_RING_S060_OPT_V15.yaml（V15：V14 算法框架纯 YAML 精调去压线版）
  v14           YOLO_RING_S060_OPT_V14.yaml（V14：连续弯横向加速度限速 + 数字贴边软护栏 + 停稳即走黄停）
  v13           YOLO_RING_S060_OPT_V13.yaml（V13 预设）
  v12           YOLO_RING_S060_OPT_V12.yaml（V12 冲刺快版）
  v11           YOLO_RING_S060_OPT_V11.yaml（已实车长跑验证的 V11 稳态基准预设）
  v10           YOLO_RING_S060_OPT_V10.yaml（V10 预设）
  v9            YOLO_RING_S060_OPT_V9.yaml（V9 预设）
  v8            YOLO_RING_S060_OPT_V8.yaml（V8 预设）
  v7            YOLO_RING_S060_OPT_V7.yaml（V7：mux 避障零延迟切入 + 避锥加固版）
  v6            YOLO_RING_S060_OPT_V6_FAST.yaml（V6 提速实验版）
  v5            YOLO_RING_S060_OPT_V5.yaml（已实车验证的 V5 稳态回退预设）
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
    v15|v14|v13|v12|v11|v10|v9|v8|v7|v6|v5|opt|orig)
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

if [[ "$MODE" == "v5" ]]; then
  PRESET="YOLO_RING_S060_OPT_V5.yaml"
  TAG_PREFIX="RING_S060_OPT_V5"
  NOTE_VER="s060_opt_v5"
elif [[ "$MODE" == "v6" ]]; then
  PRESET="YOLO_RING_S060_OPT_V6_FAST.yaml"
  TAG_PREFIX="RING_S060_OPT_V6"
  NOTE_VER="s060_opt_v6"
elif [[ "$MODE" == "v7" ]]; then
  PRESET="YOLO_RING_S060_OPT_V7.yaml"
  TAG_PREFIX="RING_S060_OPT_V7"
  NOTE_VER="s060_opt_v7"
elif [[ "$MODE" == "v8" ]]; then
  PRESET="YOLO_RING_S060_OPT_V8.yaml"
  TAG_PREFIX="RING_S060_OPT_V8"
  NOTE_VER="s060_opt_v8"
elif [[ "$MODE" == "v9" ]]; then
  PRESET="YOLO_RING_S060_OPT_V9.yaml"
  TAG_PREFIX="RING_S060_OPT_V9"
  NOTE_VER="s060_opt_v9"
elif [[ "$MODE" == "v10" ]]; then
  PRESET="YOLO_RING_S060_OPT_V10.yaml"
  TAG_PREFIX="RING_S060_OPT_V10"
  NOTE_VER="s060_opt_v10"
elif [[ "$MODE" == "v11" ]]; then
  PRESET="YOLO_RING_S060_OPT_V11.yaml"
  TAG_PREFIX="RING_S060_OPT_V11"
  NOTE_VER="s060_opt_v11"
elif [[ "$MODE" == "v12" ]]; then
  PRESET="YOLO_RING_S060_OPT_V12.yaml"
  TAG_PREFIX="RING_S060_OPT_V12"
  NOTE_VER="s060_opt_v12"
elif [[ "$MODE" == "v13" ]]; then
  PRESET="YOLO_RING_S060_OPT_V13.yaml"
  TAG_PREFIX="RING_S060_OPT_V13"
  NOTE_VER="s060_opt_v13"
elif [[ "$MODE" == "v14" ]]; then
  PRESET="YOLO_RING_S060_OPT_V14.yaml"
  TAG_PREFIX="RING_S060_OPT_V14"
  NOTE_VER="s060_opt_v14"
else
  PRESET="YOLO_RING_S060_OPT_V15.yaml"
  TAG_PREFIX="RING_S060_OPT_V15"
  NOTE_VER="s060_opt_v15"
fi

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
  CMD+=(--record-tag "${TAG_PREFIX}_${MODEL_TAG}")
fi

if [[ "$NO_RECORD" == false && "$HAS_NOTE_FLAG" == false ]]; then
  CMD+=(--note "${NOTE_VER} mode=${MODE} model=${MODEL_TAG}")
fi

if ((${#EXTRA_ARGS[@]} > 0)); then
  CMD+=("${EXTRA_ARGS[@]}")
fi

cd "$WS_ROOT"
exec "${CMD[@]}"
