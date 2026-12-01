# AIC Debug Studio 交付说明（2026-12-01）

> 本文件记录本次自主开发的实现成果、启动方式、测试结果、数据来源限制与后续建议。
> 开发分支：`feat/aic-debug-studio`（基于 `main`，未合并、未部署车端）。

## 1. 目标与结论

`tools/rosbag_visualizer/` 已从单一 MP4 回放工具升级为可实际启动、导入录包、交互回放和分析的 **AIC Debug Studio**。

界面参考本机 Shiji V5 Spatial Poster 设计系统（深色空间底、荧光绿操作色、紫色海报舞台、米白/柠檬卡片），改造为**卡片式空间工作台**：首页只展示运行概况与 8 张入口卡片，点击任意卡片进入对应模块，详情页用 `← 工作台` 返回，避免把全部信息堆积在同一屏。

核心交付：

- 真实 ROS 2 录包读取：SQLite3、MCAP、消息级/文件级 zstd、分片目录、`metadata.yaml`、`run_meta.json`、随包参数 YAML；不依赖本机 ROS。
- 统一时间轴回放：播放/暂停、拖动、逐帧前进/后退、0.25×/0.5×/1×/2×/4×、局部循环；视觉、曲线、轨迹、事件同步；HEADER 与 BAG 记录时间分列显示。
- 六大分析模块 + 自动异常诊断 + Baseline vs Experiment + 数据来源标签。
- `ai_msgs/PerceptionTargets` 便携反序列化（真实 TROS 自定义消息定义已内置）。
- 兼容新旧黄线停车策略：当前策略不再用固定黄线条数永停；legacy 策略仍可重放。
- 原有 `render.py` MP4 渲染、`synthetic.py`、CSV 导出和 CLI 回归测试保持可用。

## 2. 一键启动

```bash
# macOS / Linux / WSL
bash tools/rosbag_visualizer/start_debug_studio.sh
# 打开 http://127.0.0.1:8765

# Windows PowerShell
powershell -ExecutionPolicy Bypass -File tools/rosbag_visualizer/start_debug_studio.ps1
```

首次启动会自动：

1. 创建 `tools/rosbag_visualizer/.venv`；
2. 安装 `requirements-studio.txt`；
3. 构建 `tools/rosbag_visualizer/web/dist`；
4. 如果 `sample_data/` 不存在，生成 3 份明确标记 **SYNTHETIC** 的示例录包；
5. 启动 FastAPI + React 前端；服务端会自动发现并导入 `data/rosbags_raw/` 与 `sample_data/` 中尚未缓存的录包（后台任务）。

手动命令：

```bash
cd tools/rosbag_visualizer
.venv/bin/python -m studio import /path/to/bags --cache .cache
.venv/bin/python -m studio list --cache .cache
.venv/bin/python -m studio serve --host 127.0.0.1 --port 8765
```

## 3. 架构

```
ROS 2 bag (SQLite3 / MCAP / zstd / shards)
        │
        ├── studio/bag_reader.py   AnyReader + ai_msgs 定义 + run_meta/params 解析
        ├── studio/cache.py        流式读取、JPEG 帧缓存、视觉重建、指标/事件/异常、bundle.json
        ├── studio/metrics.py      航向、里程、加速度、曲率、制动积分、END 视觉指标
        ├── studio/events.py       黄线/数字/T 区/反向制动/END 日志解析、MUX 归属推断
        ├── studio/anomaly.py      可配置 rules.yaml 异常诊断
        ├── studio/compare.py      Baseline vs Experiment 指标与 YAML Diff
        └── studio/server.py       FastAPI API + 静态前端
                │
        React + TypeScript + ECharts (tools/rosbag_visualizer/web)
        Overview / Vision / Motion / YOLO / Avoidance / State / Trajectory / Compare / Data
```

缓存目录：`tools/rosbag_visualizer/.cache/<run-id>-<name>/`
- `bundle.json`：manifest、series、events、anomalies、trajectory、braking、finish、params、availability
- `frames/*.jpg`：按源图像顺序缓存
- `yolo.json`、`avoid.json`、`logs.json`：按模块懒加载
- `rendered/<mode>/`：视觉查看器按需缓存（原图/ROI/Mask/HSV/12格等）

关键口径：
- 时间轴优先使用非零 header 时间；header 与记录时间差大于 2s 或 header 缺失时回退 Bag 记录时间。
- 所有曲线/状态使用 `t <= 当前时刻` 的最近样本，绝不使用未来数据。
- 图像播放使用源帧序列（不是伪造视频）；每帧显示记录时间、header 时间、同步偏差。
- 车辆实际值来自 `/odom`，最终指令来自 `/cmd_vel`；模块命令来自 `/cmd_vel_follower/avoid/detection/stop`（缺话题时明确不可用）。

## 4. 功能状态

| 模块 | 状态 | 说明 |
|---|---|---|
| Bag 读取 / 话题目录 / 解码异常 | ✅ | SQLite3、MCAP、zstd message/file、分片；自定义 ai_msgs；单测覆盖 |
| 统一时间轴 / 播放 / 拖动 / 逐帧 / 倍速 / 循环 | ✅ | 前端真实交互；空格、←/→、Shift+←/→、Home/End |
| Vision 单/双/12格/放大 | ✅ | 原图、重建叠加、ROI、高斯、HSV、白路/黄线/红障 Mask、轮廓、Near/Far、目标点 |
| Motion 曲线联动 | ✅ | 实际/指令线速度、角速度、加速度、侧向加速度、航向、累计转向、里程、曲率、质心误差、模块速度 |
| YOLO 检测与决策 | ✅/⚠️ | 真实录包有 `/hobot_dnn_detection` 时展示；真实 8s 样包没有该话题，显示不可用而不是伪造；NMS 前候选/内部投票明确不可用 |
| Avoidance 红障分析 | ✅/⚠️ | 红障 Mask、轮廓、底部接触、道路边界、可通行宽度、方向锁存、风险、排斥力估计；无地面标定，米制安全余量不可用 |
| State 状态机/事件 | ✅ | 黄线、反向制动、数字、T 区、END、MUX 时间轴；黄线制动指标；END 指标 |
| Trajectory 急/缓弯 | ✅ | Odom XY、当前位置/航向、任意区间净航向/累计转向/距离/曲率、自动分割 |
| 自动异常诊断 | ✅ | `studio/rules.yaml` 可配置；确认事件与推断风险分开显示；疑似撞锥不是实际碰撞计数 |
| Baseline vs Experiment | ✅ | 指标、Git/模型、YAML Diff、时间/里程/进度/关键事件对齐双画面 |
| 结构化遥测规范 | ✅ | `telemetry_msgs/` 六个可选消息 + `TELEMETRY_EXTENSION.md`；未实现车端发布节点，默认不启用 |
| 原有 CLI/MP4/CSV | ✅ | `render.py`、`synthetic.py` 回归测试通过 |

## 5. 测试结果

在本机 macOS + Python 3.12 便携环境执行：

```bash
cd tools/rosbag_visualizer
.venv/bin/python -m pytest tests/studio -q
# 21 passed in ...

.venv/bin/python -B -m unittest discover -s tests -v
# Ran 18 tests ... OK (skipped=1: native ROS 2 backend)
```

覆盖：ai_msgs 反序列化、数字标签解析、时间/帧查找、曲率/制动/END 指标、旧/新黄线策略、日志事件、MUX 归属、异常规则、缓存构建、FastAPI、SQLite/MCAP/zstd 存储、遥测解耦、前端播放帧查找（Vitest）。

```bash
cd tools/rosbag_visualizer/web
npm test
# 2 passed
npm run build
# built successfully
```

另外完成：
- 3 份 `SYNTHETIC` 示例录包（`sample_data/demo_ring_baseline`、`demo_ring_experiment`、`demo_fork_baseline`）端到端导入。
- `data/rosbags_raw/` 3 份真实实车 SQLite3 录包导入（5.1s / 8.45s / 8.50s，255/254/153 帧）。
- `render.py` 原有重点视图 MP4 + frames/speed/events CSV 回归输出成功。
- Playwright 浏览器检查：默认首页、Motion、YOLO、Avoidance、State、Trajectory、Compare、Data 均无 React console error；播放/暂停、逐帧、异常跳转、导入扫描、对比双画面实测。

### 界面检查与迭代（3 轮）

1. **第一轮 1280×800**：发现右侧栏/底栏横向溢出、视口图片裁切、工具栏文字换行、底部图表高度为 0；修正 grid `min-width:0`、Vision 容器宽高、ECharts 面板高度与工具栏响应式。
2. **第二轮 1440×900**：发现 React conditional hooks 报错、YOLO 散点图高度为 0、图表图例出现内部 `__cursor`/`__events`、频谱事件线过密；修正 hooks 顺序、面板图表 CSS、图例 data、事件过滤与坐标轴格式。
3. **第三轮 1440/1280 双尺寸**：逐页检查 Overview、Vision、Motion、YOLO、Avoidance、State、Trajectory、Compare、Data；验证播放/暂停/逐帧/拖动/异常跳转/录包扫描/双画面同步；最终 console 0 error，1280 宽度无横向滚动。

## 6. 示例数据与截图

![AIC Debug Studio 卡片式工作台](docs/debug_studio/home.png)

示例录包（本机生成，非实车）：
- `tools/rosbag_visualizer/sample_data/demo_ring_baseline`：正常环岛基线，含 YOLO/红障/黄线/END。
- `tools/rosbag_visualizer/sample_data/demo_ring_experiment`：模拟数字误判、丢线、红障风险与 END 漏识别。
- `tools/rosbag_visualizer/sample_data/demo_fork_baseline`：含 T 区事件。

截图：
- `docs/debug_studio/home.png`（新版 Shiji 风格卡片工作台）
- `docs/debug_studio/detail_motion.png`
- `docs/debug_studio/overview.png`（旧版三栏截图，仅作历史对照）
- `docs/debug_studio/motion.png`
- `docs/debug_studio/yolo.png`
- `docs/debug_studio/vision_grid.png`
- `docs/debug_studio/avoidance.png`
- `docs/debug_studio/state.png`
- `docs/debug_studio/trajectory.png`
- `docs/debug_studio/compare.png`
- `docs/debug_studio/compare_params.png`
- `docs/debug_studio/data.png`
- `docs/debug_studio/real_bag_overview.png`

## 7. 数据来源限制

| 来源 | 含义 | 示例 |
|---|---|---|
| `recorded` | 实车话题直接记录 | `/odom`、`/cmd_vel`、`/hobot_dnn_detection`、`/rosout` |
| `reconstructed` | 录包数据离线重建 | 视觉 Mask/目标、Odom 积分、END 视觉指标、黄线滑行 |
| `inferred` | 分析规则推断 | 疑似撞锥、疑似压线、转向摆动、MUX 归属、数字离线共识 |
| `unavailable` | 录包没有该数据 | 真实 8s 样包的 YOLO/避让模块命令/日志等 |

**不能从录包恢复的内容**（已明确显示不可用）：
- NMS 前候选、控制器内部 track/vote 状态、候选拒绝的全部原因；
- C++ 红障 `red_repulsion` 原始值、`edge_guard` 内部量、方向锁存的内部状态；
- MUX active input 内部值（当前为按模块命令反推）；
- `visual_finish_pre_hits_`、END 连通块/笔画跳变的实时内部值（有日志时读日志，否则为重建/不可用）；
- T 区 armed/active/done 内部字段（只能读日志）；
- 相机标定/地面 Homography 缺失时的米制安全余量、真实碰撞概率。

## 8. 已知问题 / 未完成项

1. **真实录包样本短**：`data/rosbags_raw/` 只有 5–8 秒片段，缺 YOLO、/rosout、`/cmd_vel_*` 模块话题；因此真实数据只能验证 Vision/Motion/Trajectory 基本链路。完整闭环验证需使用完整比赛录包。
2. **合成数据非实车**：示例数据由程序生成并明确标记 SYNTHETIC；不能用于性能结论，只用于功能演示和回归。
3. **无地面标定**：Avoidance 的地面投影、车辆轮廓、米制安全余量未实现，显示为不可用。
4. **遥测扩展未上车**：`telemetry_msgs` 只是可选规范，未写车端发布节点，未修改控制逻辑，默认关闭。
5. **无原生 ROS 后端测试**：本机无 ROS 2，`rosbag2_py` 原生后端用例跳过；便携后端覆盖 SQLite/MCAP/zstd。
6. **END 重建阈值**：`finish_metrics` 按 C++ 算法口径近似实现，参数取自随包 YAML；与车端 OpenCV 构建差异可能造成边缘帧不同。
7. **事件对齐**：Compare 的“按事件对齐”以首个同类关键事件为锚点，适合快速比较，不是严格 DTW 对齐。
8. **大文件性能**：单包上限采样 1500 张图像；真实超长录包建议分段或提高 `MAX_FRAMES` 后重建缓存。

## 9. 后续建议

1. 用完整 Ring/Fork 实跑录包（至少 30–60s）重新验证：`/hobot_dnn_detection`、`/rosout`、四路 `cmd_vel` 模块话题、`/line_follower/debug_image`。
2. 为红障避让采集地面标定（相机内参 + 地面 Homography），再启用地面投影/安全余量。
3. 在独立分支实现 `TELEMETRY_EXTENSION.md` 的只读调试发布节点，默认 `enabled=false`、限频、A/B 证明不改变控制输出，再上车验证。
4. 对 Fork 支路分类、T 区解锁去黄线依赖、轻量地图记忆使用 Trajectory 的急/缓弯区间分析做实验，不要直接接控制。
5. 给 YOLO 旋转数字补充 90° 视角实车样本后重新训练，重点观察第 2/4 组数字漏检与误判。

## 10. Git 记录

本分支只提交 Studio 源码、消息规范、测试、文档和构建产物；未修改控制 C++、未修改 `main`、未部署车端。最终提交见 `git log --oneline feat/aic-debug-studio`。
