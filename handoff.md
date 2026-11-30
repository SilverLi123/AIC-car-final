# Handoff（2026-11-30 21:30）

## 1. 当前基线状态

- **仓库主分支**：`origin/main`（已统一合并 2026-11-30 实车验证的 **Ring `S060` 里程计过数字 + 弯道锁锥 + 避障融合** 与 **Fork `S045` Ring-style + 自适应 T-merge + 水平终点判停** 到单一 `line_follower` 节点体系；同时完整保留 `fork_semifinal_*` 复赛回退节点与 `YOLO_RING_BASE.yaml` / `YOLO_RING_STEP2_YAW165.yaml` / `YOLO_FORK_BASE.yaml` 零干扰；只读备份 `origin/baseline/dual-20261126` 保持 `6a1303d` 勿动）
- **本次最新改动（双图 11-30 实车成果统一入库，零跨图干扰）**：
  1. **Ring `S060` 进阶链路（`YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml`）**：
     - 新增 `include/line_follower/ring_digit_pass.hpp` 与 `detection_turn_controller.cpp` 可选开关 `enable_ring_digit_pass`（默认 `false`）：使用 `640×480` 地面单应矩阵 + `/odom` 跟踪后轴完全越过数字圆盘后释放转向，消除高速过数字过早/过晚切回巡线；
     - `cmd_mux_node.cpp` 新增 `high_avoid_blend_weight`（默认 `0.0`，Ring `S060` 设为 `0.35`），允许数字引导与红锥避障按权重平滑融合，避免硬切换抖动；
     - `line_follower_node.cpp` & `red_lat_accel_limiter.hpp` 新增可选 `red_cone_max_curvature`（`2.0`）与 `red_cone_entry_speed`（`0.38`），仅当任一参数 `> 0` 时启用锥桶入弯预瞄、早锁方向与曲率/入弯限速，默认 `0.0` 时对 `YOLO_RING_BASE` / `YOLO_RING_STEP2_YAW165` / `Fork` 完全零行为变化；
     - 11-30 实车 `v7_frombase` 录包连续 **2/2 圈完赛（`30.64s` / `30.57s`）**，0 丢线，终点 `stage1-stop` 两层视觉准确永停。
  2. **Fork `S045` Ring-style 链路（`YOLO_FORK_EXP_RINGSTYLE_S045.yaml`）**：
     - 复用 Ring `0.58` ROI + PD 预瞄 + OPT1/3/4 红障避让 + 反向脉冲制动，配合自适应 `T-merge`（`tjunction_adaptive_handoff`、`tjunction_max_arm_dist: 1.65`、`tjunction_confirm_frames: 2`、同向红障 `red_handoff` 平滑交接）、黄线 `odom` `0.45m` 防二次误触、`>=2s` 暂停自动重置圈状态，以及水平黑条 + 蓝底白字 `END`（`finish_end_min_height: 28`, `finish_confirm_frames: 2`）终点判停；
     - 11-30 实车 `v7_frombase` 录包 **单圈 `33.11s`**（`20:23`）及连续 **2/2 圈完赛（`~33.2s`）**（`20:13`），0 丢线，T 口平顺并线，终点稳停。
  3. **启动器双轨自动路由（`src/scripts/start_line_following.sh`）**：
     - `--map fork` 自动识别预设类型：含 `enable_tjunction_merge` / `avoid_cmd_topic` 的统一 Fork 预设（`YOLO_FORK_EXP_RINGSTYLE_S045.yaml`、`S036`、`P1_NOLINE`）走统一 `line_follower_with_detection.launch.py`；复赛预设（`YOLO_FORK_BASE.yaml`、`RB_S070_*`、`RB_S078_*`、`S_060_*`）继续走隔离的 `fork_semifinal_*` 节点。
- **主力 YOLO 模型**：
  - **11-30 双图实测主力**：[`yolo/v7_frombase_yolov8s/best_modified_yolov8s_v7_frombase.bin`](yolo/v7_frombase_yolov8s/best_modified_yolov8s_v7_frombase.bin)（`11.1 MB`, `md5:61fa6b8c`，FP32 `mAP@0.5=0.9356`, `recall=0.9968`, `real_day=0.995`, `real_night=0.983`, `rotated_real=0.995`, `Inverted-6=95.4%`, `hard_neg FP=0`，11-30 环岛 `S060` 2/2 圈与岔路 `S045` 实车均已验证）；
  - **备选模型**：[`yolo/v7_yolov8s/best_modified_yolov8s_v7.bin`](yolo/v7_yolov8s/best_modified_yolov8s_v7.bin)（`11.1 MB`, `md5:500e4fd9`）、[`yolo/v6_yolov8s/best_modified_yolov8s_v6.bin`](yolo/v6_yolov8s/best_modified_yolov8s_v6.bin)（`11.0 MB`, `md5:063ccc26`）、[`yolo/v3_yolov8n/best_modified_yolov8_v3.bin`](yolo/v3_yolov8n/best_modified_yolov8_v3.bin)（`3.5 MB`, `md5:3cec559b`，轻量备选）。
- **校验与车端说明**：
  - 8 组 C++17 单测（含新增 `test_ring_digit_pass.cpp` 与扩展版 `test_red_lat_accel_limiter.cpp`）及全量 Python 一致性测试在车端实测编译通过；
  - 11-30 车端原拆分在两个目录（`/home/sunrise/aic_car_v2_20261126` 跑 Fork `S045`，`/home/sunrise/aic_ring_digit_pass_cone_lock_exp_20261130` 跑 Ring `S060`）；现已合并至本仓库 `origin/main`，后续在车端同步最新 `main` 并 `colcon build --packages-select line_follower` 后，**单一工作区即可通跑环岛与岔路两套实测方案**。

---

## 2. 当前最优参数与实测成绩

| 地图 | 当前推荐 YAML | 实测表现 | 关键参数特征 |
| --- | --- | --- | --- |
| **环岛图最新实测（`ring` `S060`）** | [`YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml) | **`v7_frombase`：连续 2/2 圈 `30.64s` / `30.57s`**（`11-30 20:20` 录包 `19.56m`, `v_peak=0.59 m/s`, `27.4 FPS`, `LOST=0`, 两圈终点均 `stage1-stop: blk=1.00, end_B=0.90, blobs=3, tr=14/16` 准确永停） | `target_speed: 0.60`, `yellow_stop_duration: 0.60`, `red_cone_max_curvature: 2.0`, `red_cone_entry_speed: 0.38`, `enable_ring_digit_pass: true`（odom 后轴过圆盘释放）, `high_avoid_blend_weight: 0.35` |
| **环岛图低速最快（`ring` `S052`）** | [`YOLO_RING_STEP2_YAW165.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_STEP2_YAW165.yaml) | **`v3`：`29.14s`**（`9.665m`, `LOST=0`, 0 撞锥, 黄线滑行 `6.69–11.77cm`, Y4 两层视觉永停）；**`v5`：`29.85s`** | `target_speed: 0.52`, `red_avoid_max_yaw_rate: 1.65`, `use_image_center_ref: true`, `yellow_stop_duration: 1.0`, `enable_visual_finish_stop: true` |
| **环岛图保守基线（`ring`）** | [`YOLO_RING_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_BASE.yaml) | **`0.52 m/s`，3/3 圈 `30.43–31.96s`**，`4/4` 数字全过，黄线反向制动 `8.6–11.7 cm` | `target_speed: 0.52`, `kp: 2.85`, `roi_top_ratio: 0.58`, `red_avoid_max_yaw_rate: 1.25`, `enable_reverse_brake: true` |
| **岔路图最新实测（`fork` `S045`）** | [`YOLO_FORK_EXP_RINGSTYLE_S045.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_S045.yaml) | **`v7_frombase`：单圈 `33.11s`**（`11-30 20:23` 录包 `9.19m`, `v_peak=0.446 m/s`, `28.4 FPS`, `LOST=0`, `T-merge 1.23s red_handoff=1`, 黄线滑行 `1.59–10.08cm`, `stage1-stop: blk=0.73, end_B=0.74, blobs=3, tr=7`）；`20:13` 连续 **2/2 圈 `~33.2s`** | `target_speed: 0.45`, `kp: 2.85`, `roi_top_ratio: 0.58`, `base_far_weight: 0.28`, `curve_preview_max_far_weight: 0.52`, `enable_tjunction_merge: true`, `tjunction_adaptive_handoff: true`, `tjunction_max_arm_dist: 1.65`, `finish_end_min_height: 28`, `finish_confirm_frames: 2` |
| **岔路图稳健备选（`fork` `S036`）** | [`YOLO_FORK_EXP_RINGSTYLE_S036.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_S036.yaml) | `0.36 m/s` Ring-style 降速稳定版（同链路，用于低附着/热车） | `target_speed: 0.36`, `max_speed: 0.44`, 其余逻辑同 `S045` |
| **岔路图复赛回退（`fork` `S070`）** | [`YOLO_FORK_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_BASE.yaml) | 11-01 `ef5ebfe` 复赛隔离节点（`fork_semifinal_*`），纯双带预瞄 + 基础软避障，可选 `RB_S078_..._NOCUT.yaml` / `S_060_thr005.yaml` | `target_speed: 0.70`, `kp: 2.45`, `roi_top_ratio: 0.62`, `yellow_permanent_count: 4`；自动由启动器路由至 `fork_semifinal_*` |

---

## 3. 一键启动方式（复制到车端即可运行）

**1) 环岛图（11-30 最新实测 `S060` 里程计过数字 + 锁锥 + 避障融合，`30.57–30.64s` 连续 2/2 圈）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_S060_V7_DIGIT_PASS
```

**2) 岔路图（11-30 最新实测 `S045` Ring-style + 自适应 T-merge + 视觉终点停，`33.11s` 连续 2/2 圈）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map fork \
  --params YOLO_FORK_EXP_RINGSTYLE_S045.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_S045_V7_RINGSTYLE
```

**3) 环岛图低速最快备选（`YOLO_RING_STEP2_YAW165.yaml`，`0.52 m/s`, `29.14s`）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_STEP2_YAW165.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_S052_STEP2
```

**4) 岔路图复赛高速回退（自动路由 `fork_semifinal_*`，`0.70 m/s`）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map fork \
  --params YOLO_FORK_BASE.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_SEMIFINAL
```

**5) 交互菜单模式（按 `#1` 为基线、`#2` 为 11-30 最新实测方案）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && bash src/scripts/start_line_following.sh
```
> 按 **空格** 启停车辆（暂停 `>=2s` 再按空格会自动清零黄线/T-merge 状态开始新圈）；跑完按 **Ctrl+C** 自动刹停并等待 rosbag 索引落盘。

---

## 4. 未解决卡点、已证伪思路与下一步建议

1. **车端双目录收敛提醒**：
   - 11-30 测试时，车端 Fork `S045` 运行在 `/home/sunrise/aic_car_v2_20261126`，Ring `S060` 运行在独立实验目录 `/home/sunrise/aic_ring_digit_pass_cone_lock_exp_20261130`。
   - 本次提交已将两套代码与预设完整合入 `origin/main` 并验证零冲突；下次上车前执行 `deploy_to_car.sh`（或在 `/home/sunrise/aic_car_v2_20261126` 同步 `main` 并 `colcon build --packages-select line_follower`）后，请分别做 1 圈 Ring `S060` 与 1 圈 Fork `S045` 冒烟确认。
2. **Ring `S060` 地面标定敏感度**：
   - `YOLO_RING_S060_HOLD060_DIGIT_PASS_CONE_K20_PRE038_Y020.yaml` 中的 `ring_ground_homography` 绑定当前摄像头俯仰安装姿态（`640×480`）；若比赛前重新拧动或更换相机支架，请务必复核 `ring_ground_homography` 与过数字视频，或临时回切 `YOLO_RING_STEP2_YAW165.yaml`（不依赖地面单应矩阵）。
3. **Fork 提速路线与已证伪思路**：
   - **提速方向**：`YOLO_FORK_EXP_RINGSTYLE_S045.yaml` 在 `0.45 m/s` 已稳定跑出 `33.11s`（2/2 圈）；如需进一步提速，可小步尝试 `0.48–0.52 m/s`（重点盯紧 T 口并线后连续急弯是否外漂压线与终点制动距离），或与 `fork_semifinal_*`（`YOLO_FORK_BASE.yaml` `0.70 m/s`）直接对照完赛率。
   - **已证伪/禁用思路**：
     - `FORK_GAP_FIX2`（`hold_clipped_cone` / `edge_clipped`）已在 `tests/test_unified_node_consistency.py` 写死回归禁止（**严禁重新引入**）；
     - 11-29 尝试过的分段 `post_yellow_curve_profile` 在 T 口后急弯未解决外漂问题，已在车端回退并从预设中清理。
4. **模型演进建议**：
   - `v7_frombase`（`md5:61fa6b8c`）在 11-30 环岛与岔路实车表现均已验证可靠（含旋转数字与 `Inverted-6` 提升）；若需继续压缩单帧推理延时，可在稳定后再与 `v3`（`3.5 MB`）做同场圈速对照。
