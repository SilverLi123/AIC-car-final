# AIC-car-final

全球校园人工智能算法精英大赛（AIC）智能车视觉规划赛代码库（RDK X5 + ROS 2 Humble / TROS + Wheeltec 阿克曼底盘）。

**当前 `main` 采用双地图统一控制架构**：Ring 与 Fork 共用 `line_follower_node`、`detection_turn_controller`、`cmd_mux_node`，通过 YAML 配置区分地图；保留原 GroundCone 避障及 Fork 复赛隔离节点 `fork_semifinal_*` 作为回退方案。

截至 **2026-12-02 14:54（北京时间）**，新一代多截面道路走廊 + 阿克曼整车轨迹避障（ConeTraj V3）已合入主线并完成双图实车实验。Ring EXP9 已正式归档为当前优先测试预设；Fork V3 仍处于实验验证阶段，不能视为稳定完赛版。详细录包、逐圈分析与历史实验见 [handoff.md](handoff.md)。

## 当前双地图进展

| 地图 / 版本 | 实车结果 | 当前定位 |
| --- | --- | --- |
| **Ring EXP9 / ConeTraj V3** | 4/4 自动完赛并终点永停；33.30 / 31.30 / 31.60 / 30.60 s，平均 31.70 s；数字 0 错选 | 当前优先实验预设，已入库 |
| Ring EXP10 / 原 GroundCone | 3/3 完赛；43.40 / 34.90 / 28.40 s，平均 35.57 s | 对照实验；红色禁行区处理较好，但环岛红锥仍有翻边卡滞 |
| **Fork ConeTraj V3** | 7 圈中 3 圈自动完赛并永停（27.44 / 28.08 / 29.48 s）；1 圈跑完全程但手动停（31.35 s）；1 圈丢线、2 圈撞锥 | 有实车收益，外道 S 弯仍待修复；临时 YAML 尚未入库 |
| Fork V10 / 原 GroundCone | 保留统一架构的既有预设 | V3 实验失败时的回退选项 |

- **Ring**：EXP9 在第二个环岛 Cone #4 一次选边成功，绕锥耗时 2.13–3.46 s；EXP10 最慢 6.80 s。EXP9 仍有红色斜条禁行区误入实体锥规划、最后一组数字 Obs4 转向过大压线的问题。
- **Fork**：内道与 T 区已有较好实车表现；外道 Y2 后 S 弯右侧边缘红锥在第 6、7 圈重复撞击，另有系统级 1.5–2.6 s 数据断档导致丢线、漏停。需优先解决，不能直接冻结为比赛最终版。
- **实时性**：道路折线缓存、搜索早停、按需 7 条细带采样及低速发卡弯曲率放宽后，ARM 规划器最坏微基准由 7.94 降至 2.27 ms/frame；Fork V3 的 `/cmd_vel_avoid` 中位间隔 34.2 ms（约 29.2 Hz），超过 120 ms 的间隔仍占 11%。
- **模块融合**：Ring EXP9 启用双地图记忆、动态速度规划、智能丢线恢复和 ConeTraj 主动避障；新终点停车模块为 Shadow，仅观测不接管，实车永停仍由原逻辑完成。

以上指标来自交接文档中的实车录包与测试记录，不代表所有随机摆锥条件下的保证。离线仿真、微基准和实车成绩分别评价；`traj_feasible` 是规划日志结果，不等于无碰撞实车证明。

## 快速启动（实车）

启动前确认车端代码、编译产物、参数和模型一致；若车端存在未回传改动，先保存再同步。以下命令在 RDK X5 实车工作区执行。先在安全空旷区域确认低速控制与停车能力，人工监护测试。

### Ring：当前优先实验版 EXP9

使用已入库的 [YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml)，对应 V3 核心 `f6a3c66`、预设归档 `7a8d4a2`、参数 SHA256 前缀 `2308bcc1`。

```bash
cd /home/sunrise/aic_car_v2_20261126 &&
bash src/scripts/start_line_following.sh \
  --map ring \
  --params YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_EXP9_CONETRAJ_V3_S062
```

### Fork：V3 实车实验版（仍待验收）

最新七圈实测使用车端临时配置 `/tmp/fork_cone_traj_active_v3.yaml`，核心代码为 `f6a3c66`。交接记录中的关键参数为 `ground_cone_traj_min_border_clear: 0.012`、`ground_cone_traj_latency_sec: 0.09`、`ground_cone_traj_blocked_confirm_frames: 4`。**该完整 YAML 尚未归档到 GitHub**，以下命令仅在实测原文件仍存在并已核对版本时使用：

```bash
cd /home/sunrise/aic_car_v2_20261126 &&
test -f /tmp/fork_cone_traj_active_v3.yaml &&
bash src/scripts/start_line_following.sh \
  --params /tmp/fork_cone_traj_active_v3.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_CONE_TRAJ_ACTIVE_V3
```

外部 YAML 不可同时传入 `--map fork`，否则当前启动器会拒绝。若临时文件丢失，先从车端备份或实测参数快照恢复并核对录包 `run_meta.json` 的哈希；不要将仅凭三个关键参数重建的配置冒充原始 V3。恢复不了时使用下面的 Fork V10 回退预设。后续应把确切的 Fork V3 YAML 归档至 `config/parameter_presets/`。

### 原算法回退与历史保守配置

```bash
cd /home/sunrise/aic_car_v2_20261126

# Ring V11：原 GroundCone（新轨迹规划器关闭）
bash src/scripts/start_line_following.sh \
  --map ring --params YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag RING_V11

# Fork V10：统一主线 + 原 GroundCone
bash src/scripts/start_line_following.sh \
  --map fork --params YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml \
  --yolo --yolo-model best_modified_yolov8s_v7_frombase.bin \
  --record-tag FORK_GROUND_CONE_S068_V10
```

```bash
# Ring 保守基线（0.52 m/s）
bash src/scripts/start_line_following.sh \
  --map ring --params YOLO_RING_BASE.yaml \
  --yolo --yolo-model best_modified_yolov8_v3.bin \
  --record-tag RING_BASE

# Fork 复赛隔离基线（自动路由至 fork_semifinal_*）
bash src/scripts/start_line_following.sh \
  --map fork --params YOLO_FORK_BASE.yaml \
  --yolo --yolo-model best_modified_yolov8_v3.bin \
  --record-tag FORK_SEMIFINAL
```

启动后在终端按 **空格** 启停；按 **Ctrl+C** 自动刹停并等待录包索引完整落盘。每次仅启动一套节点，禁止两张地图并行控制同一台车。切换原 GroundCone 预设属于运行配置回退，并不等价于恢复历史源码的全部行为。

## 后续优化方向（尚未验收）

| 优先级 | 范围 | 问题与行动 |
| --- | --- | --- |
| P0 | Fork / 共用避障 | S 弯拐点外侧红锥过早锁错侧：优先验证锥所在深度的实测走廊与图像左右净空；只在当前侧不可行且对侧存在安全可达轨迹时解锁，保留必要的反向候选；无安全轨迹则减速或停车。 |
| P0 | 双图系统 | 调查 1.5–2.6 s 系统级断档；对照 CPU、I/O、录包与日志开销，验证低负荷录包策略、控制命令新鲜度及超时安全停车。录包减负尚未实施/验证，不直接认定 I/O 为唯一原因。 |
| P1 | Ring / 共用感知 | 红色斜条禁行区与实体锥分流：利用历史录包验证分散连通域聚合与密度门限，避免红区触发大舵角轨迹避障。 |
| P1 | Ring 数字 | Obs4 双 8 平票和近距转向过大：先小步验证 `detection_turn_controller.max_yaw_rate`（候选 0.58–0.62）、`inlane_edge_guard`（候选 0.16–0.17），同时回归其他数字区，避免恢复此前误掐断。 |
| P1 | Fork / 共用避障 | 出锥压线：验证边界余量 0.020–0.025 m、S 弯外推抑制与车尾扫掠检查；不能通过放宽硬边界来掩盖模型错误。 |
| P1 | 双图终点 | 新终点模块保持 Shadow；覆盖普通黄线、蓝底数字误识别、斜进 END、不同黄线数量与遮挡。确认无中途误停后再单独验收主动制动。 |
| P1 | 双图工程 | 冻结 Ring EXP9，归档 Fork V3 完整实测参数与模型哈希，补齐失败录包对照；同一核心代码、独立 YAML、单变量实车迭代。 |
| P2 | 双图提速 | 先通过随机摆锥、内外道、数字、黄线及终点回归，再优化动态速度和圈速；不新增大规模规划架构。 |

所有表中参数值均为待试验的候选方向，不是已经验证的比赛参数。验收顺序：**稳定自动完赛 → 不撞锥/不压线、数字和黄线正确 → 圈速**。保留原 GroundCone 与 V3 两条可回退运行路径，避免按地图维护两套核心代码。

## 仓库分支与基线 Tag 说明

| 分支 / Tag / Commit | 用途 |
| --- | --- |
| **`main`** | 唯一统一开发与部署主线；Ring/Fork 通过独立 YAML 调优 |
| [`7a8d4a2`](https://github.com/SilverLi123/AIC-car-final/commit/7a8d4a22c078690176328076cbfddb78f6ad1d9f) | Ring EXP9 实测预设归档 |
| [`f6a3c66`](https://github.com/SilverLi123/AIC-car-final/commit/f6a3c6619f0e39a608716b06e9ea52873ec1f63e) | ConeTraj V3 核心算法、按需走廊提取与发卡弯优化 |
| [`dd70668`](https://github.com/SilverLi123/AIC-car-final/commit/dd7066864cc984705050b8c6e277d1066e527c3a) | 走廊/性能/CONE 限速/Y2 误停车修复 |
| [`067c372`](https://github.com/SilverLi123/AIC-car-final/commit/067c3720a13a554271adc03303d1d21b4d6e81ba) | 新轨迹规划器首次加入 |
| **`baseline/pre-cone-traj-planner-20261202` → [`69d0ec4`](https://github.com/SilverLi123/AIC-car-final/commit/69d0ec440390450a398ee09db3727669e08bb9f6)** | 按 handoff 记录，新红锥算法加入前的准确源码回退点 |
| `75b4c69` | 更早的四模块集成文档版 |
| `baseline/unified-ring-fork-20261202` → `86133ce` | 四模块扩展之前的双图统一基线 |
| `baseline/fork-s068-v8` | Fork S068 V8 历史基线 Tag |
| `baseline/dual-20261126` | 早期双工作区快照 Tag，保持只读 |

先保存当前未提交变更、完整 YAML、模型与录包，再使用历史 commit/tag 创建独立回退工作区并重新编译。避免强制重置主分支或覆盖车端未归档的实验数据。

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

双图实车主力与回退命令见前文 [快速启动（实车）](#快速启动实车)。交互菜单仍可用，但默认推荐项不保证是最新 EXP9 / Fork V3，建议显式指定 YAML。

```bash
cd /home/sunrise/aic_car_v2_20261126
bash src/scripts/start_line_following.sh

# 查看所有自动发现的 YOLO .bin 模型及 MD5
bash src/scripts/start_line_following.sh --list-models

# 在有录包的电脑上横向比较
python3 src/scripts/analyze_bag.py --compare /mnt/aic_usb/aic_bags_YYYYMMDD/
```

每轮记录唯一实验 tag、实际源码 commit、完整参数快照与 SHA256、模型 MD5、红锥位置及内/外道。保留 `metadata.yaml`、`run_meta.json`、全部 bag 分片和节点日志；按相同场景对照最佳基线，不凭单次最快圈判断提升。

---

### 阶段 3：参数优先，小步提交与回退

1. 优先只修改独立实验 YAML，不改已验证基线，不擅自修改源码。Agent 提供启动与录包命令，由操作者实车测试并反馈问题。
2. 对照 ROS Bag、图像与日志定位原因，每轮只验证一个假设或少量相关参数。连续多轮没有收益且有明确源码证据时，获得操作者授权后才局部改代码，禁止无关重构。
3. 候选修改独立留存版本、便于复现失败；未验证实验不替换 `main` 的最佳实车预设。通过离线校验和实车回归、有明确收益后才归档并提交。效果退化立即回到最近已验证配置。
4. 提交前检查差异，只暂存本轮授权的文件，防止混入其他地图或录包的改动：

```bash
python3 -m unittest discover -s tests -p "test_*.py" -v
git status --short
git diff
# git add <本轮验证通过的 YAML 或已授权的源码及文档>
# git commit -m "tune(ring/fork): <修改说明与实测结论>"
# git push origin main
```

---

### 阶段 4：结束工作前更新 `handoff.md`

每次收工或交接前，务必更新仓库根目录的 [`handoff.md`](handoff.md) 并一并提交推送到 `origin/main`，内容必须写清：
1. **当前双图最佳已验证 YAML、实验候选 YAML、YOLO `.bin` 模型及实测指标**；
2. **环岛 / 岔路可直接复制运行的启动命令**；
3. **当前未解决的卡点、已证伪的思路及下一步建议**。

主力预设或运行状态变化时，同步更新本 README 的快速启动、当前进展和优化清单。

---

## 核心预设与机制一览

| 地图 | 关键 YAML | 说明 | 模式开关与核心机制 |
| --- | --- | --- | --- |
| **环岛主力实验 (`ring` EXP9)** | [`YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml) | ConeTraj V3：4/4 自动完赛，平均 31.70 s | 新轨迹避障/地图记忆/丢线恢复/动态速度开启，终点新模块 Shadow |
| **岔路 V3 实验 (`fork`)** | 车端 `/tmp/fork_cone_traj_active_v3.yaml`（未入库） | 3/7 自动完赛；S 弯撞锥与系统卡顿待解决 | 新轨迹避障接管；完整实测 YAML 待归档 |
| **环岛旧算法回退 (`ring` V11)** | [`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml) | V11：地面单应圆盘绕行 + 防抖数字减速 + 弯道锁锥 | `enable_ground_cone_avoidance: true`, `red_cone_max_curvature: 2.0`, `enable_ring_digit_pass: true` |
| **环岛默认基线 (`ring`)** | [`YOLO_RING_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_BASE.yaml) | `0.52 m/s`，实测 3/3 圈 `30.43–31.96s`，4/4 数字，odom 反向制动 `8.6–11.7cm` | `enable_tjunction_merge: false`, `enable_passable_gap_red_avoid: false`；`OPT3` 上沿红障预瞄与外锥保护 |
| **岔路旧算法回退 (`fork` V10)** | [`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml) | V10：地面外侧红锥避让 + 收严 T-merge 门限 + Post-Y3 发卡弯档位 | `enable_ground_cone_avoidance: true`, `enable_tjunction_merge: true`, `enable_post_yellow_curve_profile: true`, `enable_fork_map_memory_tmerge_arm: true` |
| **岔路复赛基线 (`fork`)** | [`YOLO_FORK_BASE.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_FORK_BASE.yaml) | **11-01 `ef5ebfe` 复赛隔离版**：`0.70 m/s`（实车确认可跑完） | 独立 `fork_semifinal_*` 节点 + `line_follower_fork_semifinal*.launch.py`；可选 [`RB_S078_..._NOCUT.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/RB_S078_083_R040_P050_Y005_CURVE_PREVIEW_F050_RC026_NOCUT.yaml) 与 [`S_060_thr005.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/S_060_thr005.yaml) |
| **环岛热身备份 (`ring`)** | [`YOLO_RING_SAFE_S028.yaml`](src/line_follow_ws/src/line_follower/config/parameter_presets/YOLO_RING_SAFE_S028.yaml) | `0.28 m/s` 稳健基础版 | 光线变化或新场地摸底用 |

## 核心算法与可选扩展模块

双图共享感知、规划、控制与仲裁代码：视觉巡线提供名义控制，YOLO 提供数字决策，地图记忆与 Odom 提供路段先验，ConeTraj 或原 GroundCone 负责红锥处理，速度规划与停车模块提供相应控制约束。旧 Fork 隔离节点仅作为历史回退。

新模块在源码层默认关闭，实验 YAML 可以单独开启。Ring EXP9 的实际开关与默认值应区分，Fork V3 的完整开关状态需读取车端实测 YAML。

| 模块 | 核心头文件 | 启用参数（源码默认 false） | Ring EXP9 | 状态主题 |
| --- | --- | --- | --- | --- |
| 双地图记忆 | `track_map_memory.hpp`, `ring_map_memory.hpp`, `fork_map_memory.hpp` | `enable_dual_map_memory` | Active | `/track_map_memory/state` |
| 完整终点停车 | `finish_stop_controller.hpp` | `enable_finish_stop_controller` | Shadow | `/finish_stop/state` |
| 智能丢线恢复 | `line_lost_recovery.hpp` | `enable_smart_line_lost_recovery` | 开启 | `/line_lost_recovery/state` |
| 动态速度规划 | `dynamic_speed_planner.hpp` | `enable_dynamic_speed_planner` | 开启（巡航 0.62 m/s） | `/dynamic_speed_planner/state` |
| 多截面走廊 / 红锥轨迹规划 | `ground_corridor_tracker.hpp`, `ground_cone_trajectory_planner.hpp` | `enable_ground_cone_traj_planner` | Active | `/ground_cone_traj/state` |

ConeTraj V3 采用 7 截面地面投影、历史走廊融合、阿克曼模型候选轨迹预测、整车避障间隙估计、提前减速与回正。通过折线缓存、两档前瞻、搜索早停和按需细带提取减少计算。仍存在走廊外推失真、锁边过早和不可行轨迹降级方面的风险，详见 handoff。

Ring EXP9 的关键设置：

```yaml
target_speed: 0.60
speed_planner_cruise_speed: 0.62
enable_ground_cone_avoidance: true
enable_ground_cone_traj_planner: true
ground_cone_traj_shadow_only: false
ground_cone_traj_min_cone_clear: 0.020
ground_cone_traj_min_border_clear: 0.012
ground_cone_traj_latency_sec: 0.09
ground_cone_traj_min_speed: 0.20
ground_cone_traj_blocked_confirm_frames: 4
enable_dual_map_memory: true
map_memory_type: ring
dual_map_memory_shadow_only: false
enable_finish_stop_controller: true
finish_stop_shadow_only: true
enable_smart_line_lost_recovery: true
enable_dynamic_speed_planner: true
```

以上仅为原 YAML 的关键字段摘录，不是独立可启动的完整配置。新终点停车仍保持 Shadow，不以固定黄线数量作为最终比赛判停依据；当前实现的门控仍需随机黄线回归验证。

### 离线验证与实车验收

按 handoff 记录，V3 已通过 18/18 C++ 单测、31/31 Python 检查、离线双包回放和 RDK X5 Release 编译；闭环蒙特卡洛 240 组可通行场景中碰撞 3/240、压线 1/240，另 20/20 阻塞场景触发不可行停车。上述仿真结果不替代实车验证。

```bash
python3 -m unittest discover -s tests -p 'test_*.py' -v
python3 tools/offline_verify_4modules.py
python3 tools/offline_verify_cone_traj.py
```

新增模块初次接入优先分步验收（地图记忆 → 终点 Shadow → 丢线恢复 → 动态速度），轨迹规划先 Shadow 再 Active。详细实车步骤、历史参数与录包记录见 [handoff.md](handoff.md)。

## 仓库目录结构

- `handoff.md`：当前基线状态、四模块参数/Commit 记录、离线测试结果与实车分步验收清单
- `src/car_ws`：Wheeltec 底盘 ROS 2 工作区
- `src/line_follow_ws/src/line_follower`：包含统一主线节点与 Fork 复赛隔离节点（`fork_semifinal_*`）
  - `include/line_follower/`：`ground_cone_avoidance.hpp`、`ground_corridor_tracker.hpp`、`ground_cone_trajectory_planner.hpp`、`red_lat_accel_limiter.hpp`、`track_map_memory.hpp`、`ring_map_memory.hpp`、`fork_map_memory.hpp`、`finish_stop_controller.hpp`、`line_lost_recovery.hpp`、`dynamic_speed_planner.hpp`
  - `config/parameter_presets/`：`YOLO_RING_EXP9_CONETRAJ_V3_S062.yaml`、`YOLO_RING_BASE.yaml`、`YOLO_RING_EXP_GROUND_CONE_S062_V11.yaml`、`YOLO_FORK_BASE.yaml`、`YOLO_FORK_EXP_RINGSTYLE_GROUND_S068.yaml`、复赛预设及历史实验档
- `src/camera`、`src/yolov8`、`yolo`：相机节点、BPU YOLOv8 推理节点与 `.bin` 权重库（含主力 `v7_frombase_yolov8s`、`v3_yolov8n`、`v5_yolov8s`、`v6_yolov8s`、`mod1`）
- `src/scripts`：`deploy_to_car.sh`、`build_on_car.sh`、`start_line_following.sh`、`record_bag.sh`、`analyze_bag.py`
- `tools/offline_verify_4modules.py` / `tools/offline_verify_cone_traj.py`：四模块与红锥轨迹规划的离线验证脚本
- `tests`：18 组纯 C++17 单元测试/联调与随机仿真基准，以及 31 项 Python 一致性及行为校验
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
