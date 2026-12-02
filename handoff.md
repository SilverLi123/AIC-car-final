# Handoff（2026-12-02 Fork S068 V8 实车优化 — `fork_s068_v8_optimization` 隔离分支）

> **Fork V8 优化隔离版本**：[`YOLO_FORK_EXP_V8_OPT_S068.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_V8_OPT_S068.yaml)（SHA256 `41dc2650e65b...`）+ [`ground_cone_avoidance.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_avoidance.hpp) 修复（基于 `main` `7a8d4a2`，独立车端工作区 `/home/sunrise/aic_car_fork_v8_opt_20261202/src/line_follow_ws`，搭配 `best_modified_yolov8s_v7_frombase.bin`）。
> **保留基线**：`baseline/fork-s068-v8` (`5c75d2c`) 与 `/home/sunrise/aic_car_fork_exp`（SHA256 `5e86eb20...` / `0de04cc1...`）、`/home/sunrise/aic_car_v2_20261126` 均未改动。

### V8 实车核查与根因定位

1. **基线实测日志 `~/rdkx5_logs/line_following_20261202_203351/follower.log`**：
   - 两圈内道均完赛且终点永停（圈速约 `26.14 s` 与 `25.44 s`，两次 T 口并线各 `1.17 s`），启动模型确认为 `best_modified_yolov8s_v7_frombase.bin`，运行目录 `/home/sunrise/aic_car_fork_exp/src/line_follow_ws` 与 `5c75d2c` 哈希一致。
   - **录包证据缺口**：`20261202_203351` 未使用 `--record-tag` 启动，车端无 `record.log` / `record.pid` 与对应 `.db3` 录包；离线复现改用 Mac 缓存的同系列 `V9` (`20261201_232054`，完整 `.db3` + 同哈希 V8 YAML `0de04cc1...`，0 次录包压缩缺口) 与 `V4` (`20261201_210216`，含完整 S 弯近距锥 `.db3` 及 2 次约 `2.15 s` 录包压缩队列停顿——已在时间线中与行驶逻辑剥离) 以及 `V8` (`20261201_225538`) / `20261201_230922` / `V5` (`20261201_213126`) 遥测与日志对照。
2. **已复现核心驾驶缺陷与修复**：
   - **近距底边/侧边 FOV 裁切拖曳（`ground_cone_avoidance.hpp`）**：红锥到达图像底边（`cone_v >= height - 2`，`V4` 中 `cv=480`）或左右边缘时，`pixel_to_ground()` 将 `x_cam` 钳位在约 `0.0788 m`（`x_body ≈ 0.234 m`），原 EMA（`0.70*old + 0.30*new`）将 `cone_world_` 随车前拖，导致 `LOCKED` 以 `v=0.22, w=2.15` 卡滞 `0.5–1.3 s` 并出锥压黑线（`V8` `rg=-0.10..-0.15 m`、`V4` `rg=-0.04..-0.05 m`）。修复后同一近距贴边锥停止更新前向世界坐标而沿 `/odom` 自然进入 `REAR_CLEAR_HOLD`，`V4` 双圈离线回放提前 `0.30–0.33 s` 释放锁定（`26.55 -> 26.78 s`、 `57.75 -> 57.95 s`）且消除 `rg < 0` 压线。
   - **急弯内缘裁切 `PREVIEW` 初选误判与负裕度滞留（`ground_cone_avoidance.hpp`）**：S 弯入弯内侧黑线被图像边缘裁切（`curve_inner_clipped` 且 `|nominal_yaw_rps| >= 0.85`）时，原单边估算易使 `PREVIEW` 首帧选向错误（`V4` `25.65 s` 错选 `side=-1` 后急翻边）；且当 `preview_side_` 净空小于车宽（`cur_g < 2*vehicle_half_width_m`）时原需等待 `+0.08 m` 迟滞才翻边。修复后急弯裁切直接顺应转向初始化 `preview_side_`，并在负裕度且对侧余量宽出 `> 0.02 m` 时立即翻边（`V4` `25.65 s` 首帧即稳定选 `side=+1`）。
   - **T 口交接抗丢墙鲁棒性**：保留 `main` (`7a8d4a2`) 的 `top_strip_dark` 与 `close_wall_failsafe`，并在独立预设 [`YOLO_FORK_EXP_V8_OPT_S068.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_V8_OPT_S068.yaml) 中仅将 `V8` 原版 `tjunction_min_full_rows / tjunction_top_dark_min / tjunction_upper_road_max` 由 `165 / 0.88 / 0.58` 调整为 `V9` 离线验证通过的 `110 / 0.78 / 0.56`（其余 Post-Y3 弯道与 `finish_end_blue_min_ratio: 0.70` 终点永停参数均保持 `V8` 原版）。

### 验证覆盖与测试差异说明

- **`fork_s068_v8_optimization` 工作树（基于 `7a8d4a2`）**：
  - **18** 套 C++17 单测（`-std=c++17 -O2 -Wall -Wextra -Werror`）全部通过，含 [`test_ground_cone_avoidance.cpp`](tests/test_ground_cone_avoidance.cpp) 新增 3 组回归用例共计 **19/19 PASS** 与 `test_cone_avoidance_montecarlo` **PASS**（注：19 套 C++ 测试中的 `test_control_arbiter.cpp` 仅存在于轻量架构分支，不在本工作树 `7a8d4a2` 基线内）。
  - **31/31** Python `unittest`（`python3 -m unittest discover -s tests -p "test_*.py" -v`）通过，含预设与 C++ 声明一致性校验。
  - **2/2** 离线回放 [`offline_verify_cone_traj.py`](tools/offline_verify_cone_traj.py) 与 [`offline_verify_4modules.py`](tools/offline_verify_4modules.py) 通过（`.venv` + cached `.db3`）。
  - 车端隔离构建 `/home/sunrise/aic_car_fork_v8_opt_20261202/src/line_follow_ws` 完成 `colcon build --packages-select line_follower --cmake-args -DCMAKE_BUILD_TYPE=Release`（5 分 05 秒，退出码 `0`），并确认 `start_line_following.sh --list-presets fork` 正确发现 `YOLO_FORK_EXP_V8_OPT_S068.yaml`。
- **历史基线 `baseline/fork-s068-v8` (`5c75d2c`) 对比**：`tests/` 目录共有 **9** 个 `.cpp` 测试文件与 **5** 个 `.py` 测试文件（31 个 Python `test_*` 方法）。

### 实验启动与 V8 回退命令（车端手动执行）

- **实验版启动命令（隔离目录，推荐首次带 `--record-tag`）**：

```bash
cd /home/sunrise/aic_car_v2_20261126 && \
LINE_WS=/home/sunrise/aic_car_fork_v8_opt_20261202/src/line_follow_ws \
bash src/scripts/start_line_following.sh --map fork \
  --params YOLO_FORK_EXP_V8_OPT_S068.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_V8_OPT_20261202
```

- **V8 原版回退命令（未改动基线工作区）**：

```bash
cd /home/sunrise/aic_car_v2_20261126 && \
LINE_WS=/home/sunrise/aic_car_fork_exp/src/line_follow_ws \
bash src/scripts/start_line_following.sh --map fork \
  --params YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_V8_BASELINE
```

---

# Handoff（2026-12-02 14:46 Ring EXP9 当前最优入库 & EXP9 vs EXP10 实车对比归档）

> **Ring 当前实车最优版本**：[`YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml)（SHA256 `2308bcc1...`，搭配 `f6a3c66` + `best_modified_yolov8s_v7_frombase.bin`）。
> **实车录包**：`ring_RING_EXP9_CONETRAJ_V3_S062_20261202_143832` 连续 **4/4 圈完赛 + 终点永停**（圈速 `33.30s / 31.30s / 31.60s / 30.60s`，`/cmd_vel_follower` `p50 = 33.1–34.2 ms`、`INFEASIBLE_STOP = 0`、`traj_feasible = 73/90 (81%)`、起步直达 `0.62 m/s`、4 圈全部数字 0 错选）；对照纯 YAML 版 `EXP10`（`ring_RING_EXP10_PUREYAML_FIX_S064_20261202_144132`）连续 **3/3 圈完赛**（`43.40s / 34.90s / 28.40s`）。

### EXP9 vs EXP10 实车对比核心发现

1. **新算法红锥避障优势（EXP9 > EXP10）**：
   - 环岛 2 红锥（Cone #4）：EXP9 在 `x=0.58m` 一次选对 `side=+1`（0 翻边、`w=1.65–1.71 rad/s`、`bc >= +0.049m`、单次耗时 `2.13–3.46s`、`err=0.234–0.295`）；EXP10 旧 `GroundConeAvoidance` 仍复现弯道翻边卡滞（Lap 1 耗时 `6.80s`, `err=0.366`; Lap 2 `err=0.317`）。
2. **红色禁行区表现（EXP10 > EXP9）**：
   - 左直道红色斜条禁行区（`C2`）刚入视野因斜条分散未被判为 `is_red_zone`；EXP9 将其送入实体锥轨迹规划器并降速至 `0.20–0.24 m/s`、出现左右大舵角摆动（`w=[-1.68,+1.14]`, `dur=2.46–4.66s`, `err=0.207–0.221`）；EXP10 保持 `0.44 m/s` 平顺小幅绕过（`w=[-0.58,+0.77]`, `err=0.121–0.134`）。
3. **共有问题（最后一个数字 Obs4 转向幅度过大压黑线）**：
   - YOLO 将 Obs4 双识别为 `8`，[`ring_digit_pass.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ring_digit_pass.hpp#L42) 将选择拖延到 `cy=0.70–0.72`（此时右牌 `8` 极度靠右 `cx=0.69–0.72`），叠加 `4.5 * steer_error` 顶死 `max_yaw_rate: 0.82` 持续 `0.30–0.35s` 且 `inlane_edge_guard: 0.20` 偏宽，导致 EXP9 全部 4 圈（`cen_x_min=0.096–0.176`, `err=0.324–0.404`）与 EXP10 Lap 2（`cen_x_min=0.187`, `err=0.313`）被推压右黑线。

### 后续优化方向

1. **禁行区识别与分流**：收严斜条红区判别（聚合分散红条连通域/密度门限），避免斜条禁行区误入实体锥轨迹规划器。
2. **Obs4 转向限幅**：将 `detection_turn_controller.max_yaw_rate` 降至 `0.58–0.62`、`inlane_edge_guard` 收紧至 `0.16–0.17`，并针对近距 `cy >= 0.68` 及 Obs4 双 `8` 平票逻辑做专项限幅/抑制。

### 一键启动命令（Ring 当前最优 EXP9）

```bash
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_EXP9_CONETRAJ_V3_S062
```

---

# Handoff（2026-12-02 14:38 Fork V3 实车 7 圈路测归档与已知问题）

> **实车路测归档**：基于提交 [`f6a3c66`](src/line_follow_ws/src/line_follower/src/line_follower_node.cpp)（随本交接文档一并推送至 `origin/main`），在实车完成 `FORK_CONE_TRAJ_ACTIVE_V3_20261202_142144`（连续 7 圈、日志 `line_following_20261202_142135/follower.log`、车端启动配置 `/tmp/fork_cone_traj_active_v3.yaml`：`min_border_clear=0.012`, `lat=0.09`, `blocked_confirm_frames=4`）。
> **性能与频率实测提升**：`/cmd_vel_follower` 中位间隔降至 `33.6 ms (29.8 Hz)`，`/cmd_vel_avoid` 中位间隔降至 **`34.2 ms (29.2 Hz)`**（`>120 ms` 超时占比降至 `11%`），全 7 圈 **`INFEASIBLE_STOP = 0`**，Post-Y3 发卡弯角速度成功突破旧限并达到 **`1.65–1.69 rad/s`**。

### 实车 7 圈逐圈表现总览（`FORK_CONE_TRAJ_ACTIVE_V3_20261202_142144`）

| 圈数 | 时间窗（秒，相对 `1796190000`） | 路线 | 最终结果 | 红锥通过情况与关键异常 |
| --- | --- | --- | --- | --- |
| **Lap 1** | `2520.92 – 2548.36` (`27.44s`) | 内圈 + T 口 | **完赛 + 终点永停** | 3 处红锥全部通过；S 弯 `side=+1, w=1.65–1.69, bc=0.022..0.118m` 顺畅过弯，内道入弯锥出锥时轻微压线（`bc=-0.030m`）。 |
| **Lap 2** | `2559.32 – 2587.40` (`28.08s`) | 内圈 + T 口 | **完赛 + 终点永停** | 4 处红锥全部通过；T 口后第 1 锥在 `x=0.25m` 出现 1 次瞬时翻边（`-1 -> +1 -> -1`）后恢复，第 2 锥出锥轻微压线（`bc=-0.028m`），S 弯 `side=+1` 顺过。 |
| **Lap 3** | `2597.32 – 2626.80` (`29.48s`) | 外圈 | **完赛 + 终点永停** | 4 处红锥全过；Post-Y2 S 弯表现最佳（`side=+1, w=1.50–1.65, bc=0.073..0.165m`），仅外圈第 1 锥出锥轻微压线（`bc=-0.036m`）。 |
| **Lap 4** | `2633.52 – 2652.12` | 外圈 | **唯一一次 `LOST`（`2652.120`）** | 外圈右弯顶点突发 **`2.5–2.6s` 系统/落盘卡顿**（bag `/image_raw` 断档 `2649.45 -> 2652.06` 且 `follower.log` 静默 `2649.58 -> 2652.12`，叠加 `2649.22` 对远端红区/场外锥误入 `AVOIDING`），小车直冲出弯道外侧蓝区丢线后手动停车。 |
| **Lap 5** | `2660.42 – 2691.77` (`31.35s`) | 外圈 | **完赛（Y3 阻塞漏停后手动停）** | 全部 4 处红锥（含 S 弯内侧锥 `side=-1, cc=0.068..0.131m, bc=0.063..0.098m`）顺过；Y3 终点前再次出现 `1.54s` 落盘阻塞（日志 `odom age=1.577s`，同函数连续两行日志隔 `1.536s`）错过视觉永停窗。 |
| **Lap 6** | `2697.87 – 2726.47` | 外圈 | **Y2 后 S 弯撞锥手动停** | 前 3 锥全过；**Y2 后 S 弯拐点外侧（右黑线边缘）新摆位直接撞锥**（`2722.33–2726.47`, `cc=-0.068m` 顶锥约 `2.5s` 后手动停车）。 |
| **Lap 7** | `2733.23 – 2761.17` | 外圈 | **同位置 S 弯撞锥手动停** | 前 3 锥全过；**同一 S 弯拐点外侧新摆位再次直接撞锥**（`2757.16–2761.17`, `cc=-0.056m` 顶锥后手动停车）。 |

### 已知问题与代码级根因

1. **[P0 - S 弯拐点外侧红锥直接撞击（Lap 6 & Lap 7）]**：
   - **实景特征**：Fork Y2 之后紧接「先右弯 → 急左弯」的 S 弯，红锥摆在左急弯入口**外侧右黑线边缘**（锥右侧基本贴死黑线、已无通行空间，左侧留有 `30cm+` 宽阔白道）。
   - **根因链条**：
     1. 车辆在 `x=0.66–0.67m` 刚出右弯时车身仍右偏，锥体在车体坐标系下处于 `y=+0.11..+0.14m`；[`ground_corridor_tracker.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_corridor_tracker.hpp) 的 7 截面走廊受近端右弯切线拖曳及单曲率 `end_kappa` 外推滞后影响，在远端尚未完全拐入左弯时把该外侧右缘锥错估为 `d_cone > 0`（偏左），在 [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp) 过早锁死 **`committed_side_ = -1`（向右绕行，实际右侧已顶死黑线）**。
     2. 靠近至 `x < 0.53m` 时走廊已能看清左急弯且右侧净空塌陷，但 `committed_side_ != 0` 触发了 `cand_yoff` 候选项裁剪（优先保留 `dv <= 0.01`，压缩左侧阔道解）+ `best_least` 与 `eval_candidate` 的翻边惩罚（`side_flip_cost = 0.50` / `-0.60`），同时沿左弯 `point_at_s(s + L_la, d_off)` 追踪的 Pure Pursuit 又计算出了正角速度 **`w = +0.56..+1.36 rad/s`（左转）** —— 于是车头被强行拉向左侧锥体却拒绝真正切到 `side=+1`，在 `traj_least_violation` 中直接撞上锥心（`cc = -0.068m / -0.056m`）。
2. **[P1 - 弯道 / S 弯避锥出弯轻微压黑线（Lap 1/2/3/5/6 局部 `bc = -0.01..-0.07m`）]**：
   - `min_border_clear = 0.012m` 本身裕度偏紧，且 [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp) 中 `eff_min_border` 在偏心入弯时会进一步放宽到 `bclr0 - 0.01`（最低 `-0.06m`）；叠加单曲率 `end_kappa` 外推在 S 弯拐点过冲与约 `90ms` 控制滞后，出锥时车尾外角偶发扫线。
3. **[P1 - RDK X5 录包周期性 I/O 阻塞引发偶发丢线与漏停（Lap 4 LOST / Lap 5 Y3 阻塞）]**：
   - 实车使用 `ros2 bag record`（`zstd`）持续录制未压缩 `/image_raw`（约 `27 MB/s`），周期性刷写 eMMC/SD 卡并叠加同步日志写盘，引发 `1.5–2.6s` 级别系统级冻结（Lap 4 `2649.45 -> 2652.06` 全话题停摆直接导致弯顶点出界 `LOST`；Lap 5 终点 Y3 处 `odom age=1.577s` 且同函数连续两行日志相隔 `1.536s` 为直接证据）。

### 下一阶段优化方向（待后续专项实施与验证）

1. **S 弯选边防误锁**：对高曲率 / S 弯拐点推迟锁边距离（或要求 `s_cone <= s_obs_max` 且锥所在深度存在实测有效走廊切片后才允许锁定 `committed_side_`），并结合图像级左右白色路宽交叉校验 `d_cone` 符号。
2. **死边自动解锁与直接逃生弧**：当已锁侧净空塌陷（`gap_committed < vehicle_width + 0.02`）且对侧宽裕（`gap_other > vehicle_width + 0.06`）时立即释放 `committed_side_` 锁存；在 `best_least` 及接近锥前（`x < 0.50m`）保留对侧最优 `d_max` 候选并增加不依赖远端 `point_at_s` 的常曲率避让弧，消除弯道 Pure Pursuit 切弦撞锥。
3. **S 弯防压线收紧**：S 弯高曲率切换段限制单曲率远端外推过冲，将 `min_border_clear` 提升至 `0.020–0.025m` 并收紧 `eff_min_border` 下限。
4. **录包减负消除卡顿**：实车常规录包避免长时间录制未压缩原始 `/image_raw`（改用低频/JPEG 压缩图，仅定向排查时开启全量图像录包）并降低日志同步刷盘频次，彻底消除 `1.5–2.6s` eMMC I/O 冻结。

---

# Handoff（2026-12-02 14:19 轻量按需走廊切片 + 发卡弯曲率上限放开）

> **重要声明**：基于实车 `FORK_CONE_TRAJ_ACTIVE_V2_20261202_135217` 录包分析定位并完成优化，已在车端完成 `Release` 编译；**本轮代码改动后尚未再次实车跑圈路测**，仅完成了本地 18 项 C++ 单测、蒙特卡洛仿真、31 项 Python 单测、离线双包回放及车端编译验证。

### 本轮修复内容
1. **放开低速发卡弯曲率上限（解决 Post-Y3 外侧红锥处 `w=1.35 rad/s` 顶死导致轻微蹭线）**：
   - [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp)：`ConeTrajConfig::max_kappa_inv_m` 从 `5.20` 提升至 `6.80`，`max_kappa_rate_inv_ms` 从 `14.0` 提升至 `18.0`。
2. **两段式按需轻量化走廊提取（大幅降低巡线/避障帧额外 OpenCV 开销）**：
   - [`line_follower_node.cpp`](src/line_follow_ws/src/line_follower/src/line_follower_node.cpp)：无红锥且规划器处于 `IDLE` 时直接复用 `result_opt->road_mask`（零额外模糊/HSV/形态学）；仅在见到红锥或避障未结束时对 7 条 `5px` 细带（35 行，相对前版 `210×640` 减少 6 倍像素量且去掉 `GaussianBlur` 与形态学操作）做单次 HSV 扫描与 5 点纵向连通校验。

### 本地与车端验证（最后一次代码修改后）
- **C++17 全量单测（`-O2 -Wall -Wextra -Werror`，零警告）**：18/18 PASS（[`test_ground_cone_traj_planner.cpp`](tests/test_ground_cone_traj_planner.cpp) `8/8 PASS`，host `worst-case = 0.21 ms/frame`、`normal = 0.16 ms/frame`）。
- **闭环蒙特卡洛（[`test_cone_avoidance_montecarlo.cpp`](tests/test_cone_avoidance_montecarlo.cpp)）**：Suite A（240 场景）**`collisions = 3/240 (1.2%)`、`border_clips = 1/240 (0.4%)`、`off_track = 0`、`stop_false = 0`**；Suite B（20 阻塞场景）`20/20 INFEASIBLE_STOP`。
- **Python 一致性与离线 Bag 验证**：`unittest` `31/31 OK (3.774s)`；`tools/offline_verify_cone_traj.py` 全部 PASS。
- **车端编译与 V3 启动配置**：`colcon build --packages-select line_follower --cmake-args -DCMAKE_BUILD_TYPE=Release` 通过（`4m03s`），已生成并校验 `/tmp/fork_cone_traj_active_v3.yaml`（`min_border_clear=0.012`, `lat=0.09`, `blocked_confirm_frames=4`）。

---

# Handoff（2026-12-02 13:48 实包问题收敛：走廊全深提取 + ARM 耗时 3.5× 优化 + CONE/Y2 修复）

> **重要声明**：全部代码改动已合入 `main` 并已在车端（`sunrise@172.20.10.3:/home/sunrise/aic_car_v2_20261126`）完成 `Release` 模式 `colcon build --packages-select line_follower` 与 ARM 微基准实测；以下指标来自本地离线仿真/录包回放及车端离线单测基准，**尚未进行本轮改后的实车跑圈路测**。原有冻结基线与预设（`YOLO_RING_BASE.yaml`、`YOLO_FORK_BASE.yaml`、`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml` 等）均未修改，`enable_ground_cone_traj_planner` 与 `ground_cone_traj_shadow_only` 默认安全开关保持不变。

### 本轮修复的实车录包根因（基于 `FORK_CONE_TRAJ_ACTIVE_20261202_131145` 与 `ring_RING_EXP5_CONETRAJ_SAFE_S064_20261202_131454`）

1. **[P0 实时性] 预构建走廊折线表 + 晶格剪枝（ARM 降耗 3.5×）**：
   - [`ground_corridor_tracker.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_corridor_tracker.hpp)：在 `GroundCorridor` 内新增 `PolyNode` 缓存数组（`poly_nodes` / `poly_count`、`s_obs_min` / `s_obs_max`）并在 `rebuild_polyline_cache()` 预计算线段几何（`seg_vx`, `seg_vy`, `seg_inv_len2`, `seg_ux`, `seg_uy`, `seg_ds`），`project_point()` 与 `point_at_s()` 变为零 `sin`/`cos`/`sqrt` 纯线性查表。
   - [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp)：`kLookaheads` 精简为 `{0.16, 0.26}`，速度环找到可行解立即早停，已锁边时裁剪反向偏移，`eval_candidate()` 复用上步 `(s_after, d_after)` 且对后段延迟外 4 角点隔步检验，步数上限收紧至 `24`。
   - **ARM RDK X5 实测耗时**：最坏阻塞全搜索由 **`7.94 ms/frame` 降至 `2.27 ms/frame`**（正常可行早停 `2.43 ms/frame`，Mac 主机 `0.18 ms/frame`）。
2. **[P0 避障精度/选边] 全深度防遮挡 7 截面 + 观测窗边界约束 + 防横跳/防误停**：
   - [`line_follower_node.cpp`](src/line_follow_ws/src/line_follower/src/line_follower_node.cpp)：不再局限于 `result_opt->road_mask`（`roi_top..480` 仅 `~14cm` 纵深），改为在 `frame_bgr` 的 `v = 240..450` 全地面深度提取 `kSliceV = {440, 404, 368, 334, 302, 274, 250}`（含红/蓝桥接、自下而上纵向连通检查、3D 红锥框邻近边界去噪）；新增参数 `ground_cone_traj_blocked_confirm_frames`（默认 `4`）。
   - [`ground_corridor_tracker.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_corridor_tracker.hpp)：全单侧弯道（`n_cand < 2`）改为沿边界局部切线重建中心；`end_kappa` 拟合受弧长跨度门控并缩减前向置信度衰减，抑制远端幻想外推。
   - [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp)：修正 `nom_eval` 零偏航评价；仅在实测有效区 `[s_obs_min-0.04, s_obs_max+0.08]` 且 `conf >= 0.55` 对车体四角执行边界约束，并用 `bclr0` 自适应底限；重写 `best_least` 权重（`-12.0 * cone_viol - 2.0 * border_viol` 并加入 `-0.60` 翻边惩罚）；`AVOIDING` 状态锁定后禁止回弹 `far_curve_preview_only`；忽略对主车无侵占的道外红锥；`INFEASIBLE_STOP` 需连续确认 `blocked_confirm_frames` 帧。
3. **[P1 圈速损失] 解除 `DynamicSpeedPlanner` 的 `lim=CONE (0.32 m/s)` 硬锁**：
   - [`dynamic_speed_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/dynamic_speed_planner.hpp)：默认 `cone_entry_cap_mps` 放宽至 `0.44`，当上游传入有效 `cone_speed_cap_mps` 时直接使用该上限而不再被 `0.32` 钳死。
   - [`line_follower_node.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/line_follower_node.hpp) / [`line_follower_node.cpp`](src/line_follow_ws/src/line_follower/src/line_follower_node.cpp)：新增 `red_last_was_zone_or_line_`，当 `GroundConeTraj` 处于 `ACTIVE` 接管模式时，`sp_in.cone_active` 仅跟随轨迹规划器激活态或确认的红线/红禁行区，不再被远景杂散红像素或旧锁存拖慢全圈直道。
4. **[P0 高危] 修复 `FinishStopController` 在第 2 根黄线（Y2）误永停**：
   - [`finish_stop_controller.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/finish_stop_controller.hpp)：`IDLE -> ARMED` 移除裸露的 `(yellow_line_detected && obs.valid)` 旁路，强制要求地图 `finish_zone_likelihood >= 0.40` 或 `(yellow_count >= 3 && yellow_line_detected && obs.valid)`；`armed_yellow_end_brake` 由单帧改为要求 `confirm_hits_ >= max(2, lock_confirm_frames)`。

### 本轮回归验证结果（离线仿真/单测/车端编译）
- **本地全量 C++17 单测（`-O2 -Wall -Wextra -Werror`，零警告）**：18/18 全部通过（含 [`test_ground_cone_traj_planner.cpp`](tests/test_ground_cone_traj_planner.cpp) `8/8 PASS`、[`test_finish_stop_controller.cpp`](tests/test_finish_stop_controller.cpp) `4/4 PASS`、[`test_dynamic_speed_planner.cpp`](tests/test_dynamic_speed_planner.cpp) `4/4 PASS`）。
- **闭环随机蒙特卡洛（[`test_cone_avoidance_montecarlo.cpp`](tests/test_cone_avoidance_montecarlo.cpp)）**：Suite A（240 场景）`collisions = 4/240 (1.7%)`、`border_clips = 2/240 (0.8%)`、`off_track = 0`、`stop_false = 0`（Legacy 为 `90/240 (37.5%)`）；Suite B（20 阻塞场景）`20/20 INFEASIBLE_STOP`。
- **本地 Python 测试与离线 Bag 回放**：`unittest` `31/31 OK (3.250s)`；`tools/offline_verify_cone_traj.py` 与 `tools/offline_verify_4modules.py` 全部通过。
- **RDK X5 车端实测编译与 ARM 基准**：`test_ground_cone_traj_planner` `8/8 PASS`（`2.27 ms/frame` worst-case、`2.43 ms/frame` normal）、`test_finish_stop_controller` `4/4 PASS`、`test_dynamic_speed_planner` `4/4 PASS`；`colcon build --packages-select line_follower --cmake-args -DCMAKE_BUILD_TYPE=Release` 耗时 `3m51s` 通过，ELF 符号已校验无误。

---

# Handoff（2026-12-02 12:55 多截面走廊 + 阿克曼整车避锥规划增量版）

> **重要声明**：本节全部算法验证、蒙特卡洛闭环仿真（240+20 场景）、C++/Python 回归单测与离线 Bag 回放均在 **Mac 开发机离线完成（非实车路测）**。新规划器开关 `enable_ground_cone_traj_planner` **默认关闭（`false`）**、默认处于 **Shadow 模式（`ground_cone_traj_shadow_only: true`）**，未改动任何现役基线 YAML（`YOLO_RING_BASE.yaml`、`YOLO_FORK_BASE.yaml`、`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`）或原有 `GroundConeAvoidance` 基线。

## 0. 多截面走廊 + 阿克曼整车轨迹规划避锥（`GroundCorridorTracker` + `GroundConeTrajectoryPlanner`）

- **前序冻结基线 Tag**：`baseline/pre-cone-traj-planner-20261202` -> Commit `69d0ec4`（含 V10 终点蓝底比率 `0.58`、红区柔和入弯约束、`enable_smooth_curve_speed: true`；原有 `GroundConeAvoidance` 保持不动）
- **核心代码提交**：`067c372`（`feat(cone-planner): add multi-slice GroundCorridorTracker and Ackermann GroundConeTrajectoryPlanner`）
- **测试与离线验证提交**：`24a118a`（`test(cone-planner): add Monte Carlo benchmark and dual-bag offline verifier`）
- **文档提交**：本提交（`docs(handoff): document GroundConeTrajectoryPlanner and Shadow-to-Active acceptance`）

### 核心设计与参数（默认全部关闭 / Shadow）

| 组件 / 文件 | 核心职责 | ROS 参数与默认值（`line_follower_node.cpp`） |
| --- | --- | --- |
| [`ground_corridor_tracker.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_corridor_tracker.hpp) | 7 截面地面投影 + 垂直道路宽度异常鲁棒 EMA + `odom` 历史轨迹重构（含 `0.45m` NTP 跳变抑制）+ 单侧裁边法向重建 + Frenet 弧长折线 `project_point` / `point_at_s` | 跟随 `ground_cone_calibration_file`（回退 `checked_default_20261030`） |
| [`ground_cone_trajectory_planner.hpp`](src/line_follow_ws/src/line_follower/include/line_follower/ground_cone_trajectory_planner.hpp) | 最多 3 锥追踪 + 距离/车速/80ms 延迟前瞻预减速 + Frenet 对齐阿克曼 S 弯 MPC 晶格搜索 + 精确 2D OBB-圆锥间隙 + 6 点车体包络边界检查 + 不可行双侧卡死保护 `INFEASIBLE_STOP` + 余弦平滑回正 | `enable_ground_cone_traj_planner: false`<br>`ground_cone_traj_shadow_only: true`<br>`ground_cone_traj_state_topic: "/ground_cone_traj/state"`<br>`ground_cone_traj_min_cone_clear: 0.020`<br>`ground_cone_traj_min_border_clear: 0.008`<br>`ground_cone_traj_latency_sec: 0.08`<br>`ground_cone_traj_wheelbase: 0.145`<br>`ground_cone_traj_max_lat_accel: 0.40`<br>`ground_cone_traj_min_speed: 0.18` |

### 离线与仿真验证成绩（非实车路测）

1. **全量 C++17 / Python 回归**：`tests/test_*.cpp` 全部 **18/18 零警告通过**（含新增 [`test_ground_cone_traj_planner.cpp`](tests/test_ground_cone_traj_planner.cpp) `6/6 PASS` 与原 [`test_ground_cone_avoidance.cpp`](tests/test_ground_cone_avoidance.cpp) `16/16 PASS`）；`python3 -m unittest discover -s tests -p 'test_*.py' -v` 全部 **31/31 OK**。
2. **闭环随机蒙特卡洛对拍（[`test_cone_avoidance_montecarlo.cpp`](tests/test_cone_avoidance_montecarlo.cpp)，80ms 控制延迟 + ±2.5px 噪声 + 8% 丢帧 + 4 种几何）**：
   - **No-Cone 巡线校验**：4 种几何 × 2 方向 0 压线、0 冲出。
   - **Suite A（240 组随机可通行可见红锥）**：
     - Legacy 单截面 `GroundConeAvoidance`：`collisions = 90/240 (37.5%)`（直道 `37` / 缓弯 `31` / 急弯 `6` / S 弯 `16`），`border_clips = 2/240 (0.8%)`，`off_track = 0`
     - New `GroundConeTrajectoryPlanner`：**`collisions = 4/240 (1.7%)`**（直道 **`0/60`** / 缓弯 **`0/60`** / 急弯 `3/60` / S 弯 `1/60`），**`border_clips = 1/240 (0.4%)`**，`off_track = 0`，`stop_false = 0`（碰撞率相对基线下降 **22.5 倍**）。
   - **Suite B（20 组故意卡死窄道）**：`INFEASIBLE_STOP = 20/20`，`collisions = 0`，`off_track = 0`（绝不向赛道外强行绕行压线）。
3. **双图 ROS Bag 与缓存帧离线回放（[`offline_verify_cone_traj.py`](tools/offline_verify_cone_traj.py)）**：
   - `RING_EXP3 Clipped-Curve Replay`（复现内弯裁边 bug）：`traj_right_side_locks = 7/7`，`traj_feasible_frames = 10/10`，`width_est = 0.480m`。
   - `Fork V4 (.db3)`：`465` 帧，`cor_valid = 458 (98.5%)`，`road_w = [0.467, 0.512]m`，`false_blk = 0`。
   - `Fork V9 (.db3)`：`518` 帧，`cor_valid = 389 (75.1%)`，`road_w = [0.439, 0.501]m`，`false_blk = 0`。
   - `Real Recorded Cache (20261024)`：`255` 帧，`cor_valid = 239 (93.7%)`，`road_w = [0.460, 0.460]m`，`false_blk = 0`。

### 分级上车验证命令（Shadow → Active，不改仓库基线 YAML）

> 每次启动前先确认默认基线行为完全受控，先跑 1 圈 **Shadow** 观测 `/ground_cone_traj/state`，确认选侧、预减速与间隙估算合理后，再切 **Active** 实车接管。

- **Ring（环岛）阶段 1 — Shadow 观测（零接管，仅记录 `/ground_cone_traj/state`）**：
  ```bash
  cd /home/sunrise/aic_car_v2_20261126 && \
  sed '/enable_ground_cone_avoidance:/a\    enable_ground_cone_traj_planner: true\n    ground_cone_traj_shadow_only: true' \
    src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml > /tmp/ring_cone_traj_shadow.yaml && \
  bash src/scripts/start_line_following.sh --params /tmp/ring_cone_traj_shadow.yaml --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin --record-tag RING_CONE_TRAJ_SHADOW
  ```
- **Ring（环岛）阶段 2 — Active 接管**：
  ```bash
  cd /home/sunrise/aic_car_v2_20261126 && \
  sed '/enable_ground_cone_avoidance:/a\    enable_ground_cone_traj_planner: true\n    ground_cone_traj_shadow_only: false' \
    src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml > /tmp/ring_cone_traj_active.yaml && \
  bash src/scripts/start_line_following.sh --params /tmp/ring_cone_traj_active.yaml --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin --record-tag RING_CONE_TRAJ_ACTIVE
  ```
- **Fork（岔路）阶段 1 — Shadow 观测**：
  ```bash
  cd /home/sunrise/aic_car_v2_20261126 && \
  sed '/enable_ground_cone_avoidance:/a\    enable_ground_cone_traj_planner: true\n    ground_cone_traj_shadow_only: true' \
    src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml > /tmp/fork_cone_traj_shadow.yaml && \
  bash src/scripts/start_line_following.sh --params /tmp/fork_cone_traj_shadow.yaml --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin --record-tag FORK_CONE_TRAJ_SHADOW
  ```
- **Fork（岔路）阶段 2 — Active 接管**：
  ```bash
  cd /home/sunrise/aic_car_v2_20261126 && \
  sed '/enable_ground_cone_avoidance:/a\    enable_ground_cone_traj_planner: true\n    ground_cone_traj_shadow_only: false' \
    src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml > /tmp/fork_cone_traj_active.yaml && \
  bash src/scripts/start_line_following.sh --params /tmp/fork_cone_traj_active.yaml --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin --record-tag FORK_CONE_TRAJ_ACTIVE
  ```

### 秒级回退方法
- **运行时零代码回退**：直接使用原始预设 `YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml` / `YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`（默认 `enable_ground_cone_traj_planner: false`）。
- **源码回退**：`git revert 24a118a 067c372` 或 `git checkout baseline/pre-cone-traj-planner-20261202` 后在车端重编 `colcon build --packages-select line_follower --cmake-args -DCMAKE_BUILD_TYPE=Release`。

---

# Handoff（2026-12-02 02:10 四模块离线开发版）

> **重要声明**：以下全部代码、单元测试与 ROS Bag 回放验证均在 Mac 开发机离线完成（**非实车测试**），未触动现有实车基线 YAML，也未部署到实车。四个模块开关全部 **默认关闭（`false`）**，在不显式开启时与冻结基线行为完全一致。

## A. 基线冻结与四模块 Commit 总览

- **当前开发主分支**：`main`
- **冻结基线 Git Tag**：`baseline/unified-ring-fork-20261202` -> Commit `86133ce`（Ring & Fork 统一实车基线：T-merge、Post-Y3 弯道与地面外侧红锥避让已合入 `main`；历史只读 Tag `baseline/dual-20261126` 保持 `6a1303d`，`baseline/fork-s068-v8` 保持不变）
- **现有基线 YAML**：`YOLO_RING_BASE.yaml`、`YOLO_FORK_BASE.yaml`、`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`、`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml` 等全部 **未修改**。

| 顺序 | 模块 | Commit ID | 核心新增/修改文件 | 默认开关（均为 `false`） | 状态主题（仅开启时发布） |
| --- | --- | --- | --- | --- | --- |
| **#2** | **双地图记忆系统**（Unified `TrackMapMemory` + `RingMapMemory` + `ForkMapMemory` 适配） | `6de2991` | `track_map_memory.hpp`, `ring_map_memory.hpp`, `fork_map_memory.hpp`, `line_follower_node.hpp/.cpp`, `tests/test_ring_map_memory.cpp` | `enable_dual_map_memory: false`（辅助：`map_memory_type: "auto"`, `dual_map_memory_shadow_only: true`） | `/track_map_memory/state` |
| **#1** | **完整终点停车系统**（多角度旋转 `END` + 地面单应锁定 + 制动预测 + 停稳锁存） | `3a08f6b` | `finish_stop_controller.hpp`, `line_follower_node.hpp/.cpp`, `tests/test_finish_stop_controller.cpp` | `enable_finish_stop_controller: false`（辅助：`finish_stop_shadow_only: false`） | `/finish_stop/state` |
| **#4** | **智能丢线恢复**（`0.60s` 轨迹曲率 + 双地图提示融合 + 三重安全中止 + 余弦平滑回线） | `628f93f` | `line_lost_recovery.hpp`, `line_follower_node.hpp/.cpp`, `tests/test_line_lost_recovery.cpp` | `enable_smart_line_lost_recovery: false` | `/line_lost_recovery/state` |
| **#3** | **全局动态速度规划**（5+1 通道包络 + 前瞻运动学制动 + 非对称加减速/出弯加速） | `3ca061d` | `dynamic_speed_planner.hpp`, `line_follower_node.hpp/.cpp`, `tests/test_dynamic_speed_planner.cpp` | `enable_dynamic_speed_planner: false` | `/dynamic_speed_planner/state` |
| **集成** | 四模块联调测试、离线回放脚本与本交接文档 | （本提交 `docs(handoff)`） | `tests/test_four_modules_integration.cpp`, `tools/offline_verify_4modules.py`, `handoff.md` | — | — |

### 完整 ROS 参数列表（全部声明于 `line_follower_node.cpp`）

- **模块 #2（双地图记忆）**：
  `enable_dual_map_memory` (`false`), `map_memory_type` (`"auto"` / `"ring"` / `"fork"`), `dual_map_memory_shadow_only` (`true`), `dual_map_state_topic` (`"/track_map_memory/state"`)
- **模块 #1（完整终点停车）**：
  `enable_finish_stop_controller` (`false`), `finish_stop_shadow_only` (`false`), `finish_stop_arm_likelihood` (`0.40`), `finish_stop_approach_speed_cap` (`0.34`), `finish_stop_brake_decel` (`1.60`), `finish_stop_margin_m` (`0.06`), `finish_stop_settled_sec` (`0.25`), `finish_stop_state_topic` (`"/finish_stop/state"`)
- **模块 #4（智能丢线恢复）**：
  `enable_smart_line_lost_recovery` (`false`), `smart_lost_recovery_speed` (`0.22`), `smart_lost_search_speed` (`0.18`), `smart_lost_max_dist_m` (`0.70`), `smart_lost_max_yaw_deg` (`75.0`), `smart_lost_max_time_sec` (`2.20`), `smart_lost_state_topic` (`"/line_lost_recovery/state"`)
- **模块 #3（全局动态速度规划）**：
  `enable_dynamic_speed_planner` (`false`), `speed_planner_cruise_speed` (`0.72`), `speed_planner_max_lat_accel` (`0.42`), `speed_planner_plan_decel` (`1.35`), `speed_planner_max_accel` (`1.25`), `speed_planner_exit_boost_accel` (`1.65`), `speed_planner_brake_margin_m` (`0.12`), `speed_planner_state_topic` (`"/dynamic_speed_planner/state"`)

---

## B. 离线 / 单元测试验证结果（Mac 离线执行，非实车验证）

1. **全量 C++17 单测与四模块集成测试（`g++ -std=c++17 -O2 -Wall -Wextra`，零警告）**：**16/16 二进制全部通过**
   - `test_ring_map_memory`：4/4 PASS
   - `test_fork_map_memory`：6/6 PASS
   - `test_finish_stop_controller`：3/3 PASS
   - `test_line_lost_recovery`：4/4 PASS
   - `test_dynamic_speed_planner`：4/4 PASS
   - `test_four_modules_integration`：2/2 PASS（覆盖 Ring 10.1m 全程+丢线恢复+22° END 制动停稳，及 Fork END 锁存时智能丢线自动让权）
   - 其余 10 项既有核心 C++ 单测（`test_digit_decision_logic`、`test_ground_cone_avoidance` 等）全部 PASS
2. **全量 Python 一致性与回归测试（`python3 -m unittest discover -s tests -p 'test_*.py' -v`）**：**31/31 OK**（验证全部参数 `declare/get` 一致性、括号配对、既有 YAML 与 `YOLO_RING_BASE` / `YOLO_FORK_BASE` 不变量未被破坏）
3. **本地真实 ROS Bag 离线回放与多角度图像检测（`python3 tools/offline_verify_4modules.py`）**：
   - **Ring V7（2 圈，1249 odom 样本）**：10 个地图路段单调递进（`MAP_SEGMENTS=10`, `FIN_PROB_MAX=1.0`, `FIN_DIST_MIN=0.0m`）；注入弯中 0.25m 丢线转向方向匹配 `10/10`、正常 `REJOINS=1`、零误中止 `ABORTS=0`；动态速度平均由 `0.513 -> 0.605 m/s`（直道均速 `0.628 m/s`，弯道均速 `0.592 m/s`，出弯加速触发 `11` 次）。
   - **Fork V4（2 圈实包 + `/image_raw`）**：`MAP_SEGMENTS=6`, `FIN_PROB_MAX=0.95`, `FIN_DIST_MIN=0.0m`；动态速度均速 `0.512 -> 0.538 m/s`（直道 `0.621 m/s`，急弯 `0.499 m/s`，出弯加速 `6` 次）；多角度旋转黑杠+`END` 检测在 L1+L2 终点窗分别命中 `0°=122`、`+20°=122`、`-20°=124` 帧，且非终点 `Y3` 窗零误报（`Y3 false_positives=0`）。
   - **Fork V9（内道 T 口+红锥实包）**：注入丢线转向方向匹配 `10/10`、`REJOINS=1`、`ABORTS=0`；动态直道 `0.629 m/s`、弯道 `0.574 m/s`。

---

## C. 已知风险与实车注意事项

1. **尚未做 RDK X5 车端 `colcon build` 与实车闭环运行**：当前仅在 macOS 用 `g++ -std=c++17` 编译验证纯算法头与 Python 逻辑一致；上车后第一步必须先 `colcon build --packages-select line_follower` 验证 ROS 2 全节点编译通过。
2. **地面单应标定依赖（模块 #1）**：`FinishStopController` 使用地面单应矩阵估算终点黑杠前向距离；若车端摄像头俯仰角曾改动，须核对 `ground_cone_calibration_file`（或重新运行标定），否则建议先跑 `finish_stop_shadow_only: true` 看预测 `drem` 是否吻合实测。
3. **赛场逆光 / 反光对蓝色 `END` 字样阈值的影响（模块 #1）**：多角度检测器复用 `S=65..255, V=45..255, H=90..135` 蓝色和白色字斑块阈值；强反光时可通过原有 `finish_end_blue_min_ratio` / `finish_black_bar_min_cov` 微调，黄线永停与原两层视觉判停仍作为独立兜底保留。
4. **智能丢线安全中止锁存（模块 #4）**：一旦触发 `SAFETY_ABORT`（`ds > 0.70m` 或 `|dyaw| > 75°` 或 `dt > 2.20s`），小车会强制停住并保持锁存，需在手柄/键盘按空格暂停再恢复（`start_enabled: false -> true`）解锁继续；首次上车测试时注意空旷安全区。
5. **动态提速渐进验证（模块 #3）**：默认 `speed_planner_cruise_speed: 0.72` 高于当前实测基线（Ring `0.62` / Fork `0.68`），建议明天验收时先用 `0.64 -> 0.68 -> 0.72` 阶梯加严测试，重点观察 Ring S 弯外侧红锥与 Fork Post-Y3 发卡弯处 `DynamicSpeedPlanner` 与 `GroundConeAvoidance` 的衔接。
6. **本地 `.cache/` 目录保留**：`tools/rosbag_visualizer/.cache/` 内含本地分析 ROS Bag，严禁随意清理。

---

## D. 回退方法（任意粒度秒级恢复）

- **单模块运行时关闭（零代码改动）**：在启动 YAML 中把对应开关改回 `false` 或直接使用原始未修改的基线 YAML（如 `YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml` / `YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`）重启节点。
- **回退单个模块源码**：按 Commit ID 反向提交即可，例如 `git revert 3ca061d`（仅撤回模块 #3）。
- **整仓一键回到冻结基线**：`git checkout baseline/unified-ring-fork-20261202`（随后在车端重新 `colcon build --packages-select line_follower`）。

---

## E. 实车分步验收清单（明天按 `2 → 1 → 4 → 3` 顺序执行）

> 车端同步与首次编译（开跑前执行一次）：
> ```bash
> cd /home/sunrise/aic_car_v2_20261126 && git pull origin main && \
> bash -c 'source /opt/ros/humble/setup.bash && colcon build --base-paths src/line_follow_ws/src --packages-select line_follower'
> ```
> 下述命令均通过基于未改动的现役基线 YAML（Ring：`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`；Fork：`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`）临时追加开关参数到 `/tmp/accept_*.yaml` 来启动，确保仓库内基线 YAML 全程干净。

### 第 1 步：模块 #2 — 双地图记忆系统（Shadow 观测 -> 验证段定位）
- [ ] **Ring Shadow 验证**：发车前切换 `/tmp/accept_m2_ring.yaml`，跑完整 1 圈，确认原巡线/避障/停车行为零变化，且 `ros2 topic echo /track_map_memory/state` 依次走完 `START_CORRIDOR -> PAIR1 -> R1 -> ... -> FINISH_APPROACH` 并在终点 `finish_zone_likelihood >= 0.80`。
- [ ] **Fork Shadow 验证**：用 `/tmp/accept_m2_fork.yaml` 跑 1 圈，确认内/外支路与 `T_MERGE` 提示正确、`lost_line_recovery_hint_dir` 无反向跳变。

### 第 2 步：模块 #1 — 完整终点停车系统（先 Shadow 对距 -> 再 Active 接管实停）
- [ ] **Shadow 对距**：在仅含终点停车的配置中先加 `finish_stop_shadow_only: true`，观察日志 `[FinishStop SHADOW] IDLE -> ARMED -> END_LOCKED` 时 `drem` 与实测刹车距离误差在 `±0.15m` 内，且赛道中段（非终点黄线）零误锁 `END_LOCKED`。
- [ ] **Active 实停（斜进终点验证）**：切 `finish_stop_shadow_only: false`，分别以正入与斜入约 `15–20°` 冲线，`END_LOCKED -> BRAKING -> SETTLED` 准确停在黄线与黑杠前，零滑行冲过蓝底 `END` 区。

### 第 3 步：模块 #4 — 智能丢线恢复（强反光/人工遮挡测试）
- [ ] 在直道与弯道各人为制造约 `0.3s` 赛道短暂遮挡/丢线，观察 `[LineLostRecovery]` 进入 `COAST_TRAJ` 按弯道/地图方向滑行并在重见赛道后通过 `REJOIN_BLEND` 平顺切回，不出现猛甩头。
- [ ] 故意将车抱离赛道测试安全退出：当里程 `>0.70m`、偏航 `>75°` 或耗时 `>2.20s` 时准确进入 `SAFETY_ABORT` 并发 `/cmd_vel_stop` 刹停；按空格暂停再恢复可正常重新发车。

### 第 4 步：模块 #3 — 全局动态速度规划（阶梯提速验证 `0.64 -> 0.68 -> 0.72`）
- [ ] 先设 `speed_planner_cruise_speed: 0.64`，配合模块 `#2 + #1 + #4` 跑通全圈，确认 `ros2 topic echo /dynamic_speed_planner/state` 在直道显示 `CRUISE`/`SLEW`、进弯前显示 `BRAKE`、弯心显示 `CURV`、过红锥主动受 `CONE` 约束。
- [ ] 依次提升 `speed_planner_cruise_speed` 至 `0.68`、目标 `0.72`，对比圈速与过弯/过锥稳定性（要求 0 撞锥、终点仍稳停），保存最终实车最优参数为明天的新实验预设。

---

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
