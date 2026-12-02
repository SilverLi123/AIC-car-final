# AIC-car-final

全球校园人工智能算法精英大赛（AIC）智能车视觉规划赛代码库（RDK X5 + ROS 2 Humble / TROS + Wheeltec 阿克曼底盘）。

**当前 `main` 采用同一仓库内的统一主线 + 安全隔离架构**：主线 `line_follower_node` + `detection_turn_controller` + `cmd_mux_node` 同时支持 **环岛图（Ring，`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml` / `YOLO_RING_BASE.yaml`）** 与 **岔路图 Ring-style（Fork V10，`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`）**；同时完整保留 11-01 复赛隔离节点 `fork_semifinal_*`（通过 `start_line_following.sh --map fork` 按预设类型自动路由，互不干扰）。在此基础上，`main` 还合入了 **4 个默认关闭（`false`）的可选扩展模块**（#2 双地图记忆、#1 多角度终点停车、#4 智能丢线恢复、#3 全局动态速度规划）。

## 仓库分支与基线 Tag 说明

| 分支 / Tag | 用途与说明 |
| --- | --- |
| **`main`** | **唯一开发与部署主分支**：在统一双图实车基线之上合入 4 个默认关闭的新模块，配套一键部署、机载编译、录包分析、离线回放与 C++/Python 单测。 |
| **`baseline/unified-ring-fork-20261202`** | **2026-12-02 冻结基线 Tag（`86133ce`）**：包含 Ring & Fork V7–V10 T-merge、Post-Y3 弯道与地面外侧红锥避让，不含四模块扩展，用于一键回退。 |
| **`baseline/fork-s068-v8`** | Fork `S068` V8 阶段地面避障基线存档 Tag，请勿修改。 |
| **`baseline/dual-20261126`** | 早期车端双工作区快照存档 Tag，**保持只读，请勿修改**。 |

---

## 开发与实车测试工作流

### 阶段 1：开始前检查本地与车端状态，并更新车端工作区

每次开始开发或上车测试前，**必须先确认 GitHub 仓库与小车本地工作区的文件差异**，防止覆盖车上尚未回传的改动：

1. **拉取仓库最新代码并阅读交接状态**：
   ```bash
   git pull --rebase origin main
   cat handoff.md
   ```
2. **检查小车本地与当前仓库的文件差异（dry-run，只看不改）**：
   ```bash
   rsync -avnc --delete \
     --exclude '*.bak*' --exclude '__pycache__/' --exclude '.DS_Store' \
     src/line_follow_ws/src/line_follower/ \
     sunrise@<小车IP>:/home/sunrise/aic_car_v2_20261126/src/line_follow_ws/src/line_follower/

   rsync -avnc --exclude '__pycache__/' --exclude '.DS_Store' \
     src/scripts/ \
     sunrise@<小车IP>:/home/sunrise/aic_car_v2_20261126/src/scripts/
   ```
   - 若发现小车上有之前遗留但还没入库的有用改动，先手动 diff 并决定保留或舍弃后再继续。
3. **将小车工作区更新到最新并编译**：
   - **电脑 SSH 一键同步 + Release 编译（推荐，支持 macOS / Linux / Windows Git Bash & WSL）**：
     ```bash
     bash src/scripts/deploy_to_car.sh sunrise@<小车IP> /home/sunrise/aic_car_v2_20261126
     # 默认连接 sunrise@172.20.10.3 时直接执行：
     bash src/scripts/deploy_to_car.sh
     ```
     脚本会自动在车端 `backups/` 生成时间戳备份，随后同步 `line_follower`、全部预设、脚本、`README.md`、`handoff.md` 与 YOLO `.bin` 模型，清理冲突 `CMakeCache` 并以 `Release` 模式编译。
   - **或直接在连接网络的小车端拉取并编译**：
     ```bash
     cd /home/sunrise/AIC_car_final
     git pull --rebase origin main
     bash src/scripts/build_on_car.sh
     ```

---

### 阶段 2：选图发车、同步录包与量化分析

**1) 环岛图（Ring Map）：**
```bash
# 当前实验主力预设（V11 地面单应避障 + 过数字防抖 + 弯道锁锥）：
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_V11

# 默认保守基线（0.52 m/s）：
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_BASE.yaml \
  --yolo --yolo-model best_modified_yolov8_v3.bin \
  --record-tag RING_BASE
```

**2) 岔路图（Fork Map）：**
```bash
# Fork V10 地面单应避障 + T-merge + Post-Y3 弯道预设：
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map fork \
  --params YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_GROUND_CONE_S068_V10

# 11-01 复赛隔离基线（自动路由至 fork_semifinal_*）：
cd /home/sunrise/aic_car_v2_20261126 && \
bash src/scripts/start_line_following.sh \
  --map fork \
  --params YOLO_FORK_BASE.yaml \
  --yolo --yolo-model best_modified_yolov8_v3.bin \
  --record-tag FORK_SEMIFINAL
```

**3) 交互菜单模式（按回车即选 `#1 [默认推荐基线]`）：**
```bash
cd /home/sunrise/aic_car_v2_20261126 && bash src/scripts/start_line_following.sh
```
> 启动后在终端按 **空格** 启停；按 **Ctrl+C** 自动刹停并等待 rosbag 索引完整落盘。

**4) 录包量化对比与模型查看：**
```bash
# 查看所有自动发现的 YOLO .bin 模型及 MD5
bash src/scripts/start_line_following.sh --list-models

# 横向对比本轮多个录包的耗时、速度、丢线与红区/黄线指标
python3 src/scripts/analyze_bag.py --compare /mnt/aic_usb/aic_bags_YYYYMMDD/
```

---

### 阶段 3：小步勤提交，确认效果有提升再提交

1. **禁止未验证入库**：每次参数或 C++ 逻辑调整后，先上车实跑并录包（通过 `--record-tag` 命名），用实跑结果和 `analyze_bag.py` 数据确认效果**确实有提升且核心路段无回退**。
2. **效果变差立即舍弃/回退**：如果某次改动不如上一版（例如更易丢线、撞锥或触发延迟），直接回退该改动，不要把负优化提交到 `main`。
3. **有效改动小步勤提交**：只要有一项明确收益的改进验证通过，在本机跑通离线校验后立刻 `git commit` 并推送到 `origin/main`，避免大堆改动混在一起或再次出现本机/车端代码分裂：
   ```bash
   python3 -m unittest discover -s tests -p "test_*.py" -v
   git add -A && git commit -m "<清晰的改动说明与实测结论>"
   git push origin main
   ```

---

### 阶段 4：结束工作前更新 `handoff.md`

每次收工或交接前，务必更新仓库根目录的 [`handoff.md`](handoff.md) 并一并提交推送到 `origin/main`，内容必须写清：
1. **当前双图最优 YAML 预设、YOLO `.bin` 模型及实测指标**；
2. **环岛 / 岔路可直接复制运行的启动命令**；
3. **当前未解决的卡点、已证伪的思路及下一步建议**。

---

## 核心预设与机制一览

| 地图 | 关键 YAML | 说明 | 模式开关与核心机制 |
| --- | --- | --- | --- |
| **环岛主力实验 (`ring`)** | [`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml) | V11：地面单应圆盘绕行 + 防抖数字减速 + 弯道锁锥 | `enable_ground_cone_avoidance: true`, `red_cone_max_curvature: 2.0`, `enable_ring_digit_pass: true` |
| **环岛默认基线 (`ring`)** | [`YOLO_RING_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_BASE.yaml) | `0.52 m/s`，实测 3/3 圈 `30.43–31.96s`，4/4 数字，odom 反向制动 `8.6–11.7cm` | `enable_tjunction_merge: false`, `enable_passable_gap_red_avoid: false`；`OPT3` 上沿红障预瞄与外锥保护 |
| **岔路实验 (`fork` V10)** | [`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml) | V10：地面外侧红锥避让 + 收严 T-merge 门限 + Post-Y3 发卡弯档位 | `enable_ground_cone_avoidance: true`, `enable_tjunction_merge: true`, `enable_post_yellow_curve_profile: true`, `enable_fork_map_memory_tmerge_arm: true` |
| **岔路复赛基线 (`fork`)** | [`YOLO_FORK_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_BASE.yaml) | **11-01 `ef5ebfe` 复赛隔离版**：`0.70 m/s`（实车确认可跑完） | 独立 `fork_semifinal_*` 节点 + `line_follower_fork_semifinal*.launch.py`；可选 [`RB_S078_..._NOCUT.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/RB_S078_083_R040_P050_Y005_CURVE_PREVIEW_F050_RC026_NOCUT.yaml) 与 [`S_060_thr005.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/S_060_thr005.yaml) |
| **环岛热身备份 (`ring`)** | [`YOLO_RING_SAFE_S028.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_SAFE_S028.yaml) | `0.28 m/s` 稳健基础版 | 光线变化或新场地摸底用 |

## 四大可选扩展模块（全部默认关闭，按 `2 → 1 → 4 → 3` 分步实车验收）

四个模块均已集成进 `line_follower_node` 并默认关闭（`false`），不修改既有基线 YAML；已在离线 C++17 单测（16/16）、Python 一致性检查（31/31）、`tools/offline_verify_4modules.py` 实包离线回放及车端 `colcon build` Release 编译通过，实车按 **`2 → 1 → 4 → 3`** 顺序逐个开启验收：

| 顺序 | 模块 | 核心头文件 | 默认开关（均为 `false`） | 状态主题 |
| --- | --- | --- | --- | --- |
| **#2** | 双地图记忆系统 | `track_map_memory.hpp`, `ring_map_memory.hpp`, `fork_map_memory.hpp` | `enable_dual_map_memory` | `/track_map_memory/state` |
| **#1** | 完整终点停车系统 | `finish_stop_controller.hpp` | `enable_finish_stop_controller` | `/finish_stop/state` |
| **#4** | 智能丢线恢复 | `line_lost_recovery.hpp` | `enable_smart_line_lost_recovery` | `/line_lost_recovery/state` |
| **#3** | 全局动态速度规划 | `dynamic_speed_planner.hpp` | `enable_dynamic_speed_planner` | `/dynamic_speed_planner/state` |

> 离线一键验证脚本：`python3 tools/offline_verify_4modules.py`；详细参数说明、回退命令与实车分步验收命令见 [`handoff.md`](handoff.md)。

## 仓库目录结构

- `handoff.md`：当前基线状态、四模块参数/Commit 记录、离线测试结果与实车分步验收清单
- `src/car_ws`：Wheeltec 底盘 ROS 2 工作区
- `src/line_follow_ws/src/line_follower`：包含统一主线节点与 Fork 复赛隔离节点（`fork_semifinal_*`）
  - `include/line_follower/`：`ground_cone_avoidance.hpp`、`red_lat_accel_limiter.hpp`、`track_map_memory.hpp`、`ring_map_memory.hpp`、`fork_map_memory.hpp`、`finish_stop_controller.hpp`、`line_lost_recovery.hpp`、`dynamic_speed_planner.hpp`
  - `config/parameter_presets/`：`YOLO_RING_BASE.yaml`、`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`、`YOLO_FORK_BASE.yaml`、`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`、复赛预设及历史实验档
- `src/camera`、`src/yolov8`、`yolo`：相机节点、BPU YOLOv8 推理节点与 `.bin` 权重库（含主力 `v7_frombase_yolov8s`、`v3_yolov8n`、`v5_yolov8s`、`v6_yolov8s`、`mod1`）
- `src/scripts`：`deploy_to_car.sh`、`build_on_car.sh`、`start_line_following.sh`、`record_bag.sh`、`analyze_bag.py`
- `tools/offline_verify_4modules.py`：本地 ROS Bag 四模块离线回放与多角度图像检测验证脚本
- `tests`：16 组纯 C++17 单元测试/联调测试与 31 项 Python 一致性及行为校验
- `docs`：赛前实车记录与档案（早期分裂脚本/预设已归档至 `docs/archive/`）

---

## AIC Debug Studio（离线交互式 Debug 工作台）

`tools/rosbag_visualizer/` 已升级为 **AIC Debug Studio**：在开发电脑离线读取 SQLite3 / MCAP / 分片 / zstd 录包，进行统一时间轴回放、视觉重建、运动/YOLO/红障/状态机/轨迹分析、异常诊断和 Baseline vs Experiment 对比。

```bash
# macOS / Linux / WSL
bash tools/rosbag_visualizer/start_debug_studio.sh
# Windows PowerShell
powershell -ExecutionPolicy Bypass -File tools/rosbag_visualizer/start_debug_studio.ps1
```

启动后打开 <http://127.0.0.1:8765>。首次运行会自动安装依赖、构建前端，并在 `tools/rosbag_visualizer/sample_data/` 生成明确标记为 **SYNTHETIC** 的示例录包。原有 `render.py` MP4 渲染、CSV 导出与 CLI 功能保持不变。

完整说明见 [`tools/rosbag_visualizer/README.md`](tools/rosbag_visualizer/README.md)、[`DEBUG_STUDIO_HANDOFF.md`](DEBUG_STUDIO_HANDOFF.md) 和可选遥测规范 [`tools/rosbag_visualizer/TELEMETRY_EXTENSION.md`](tools/rosbag_visualizer/TELEMETRY_EXTENSION.md)。
