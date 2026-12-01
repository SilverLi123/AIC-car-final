# AIC Debug Studio / ROS 2 Bag 视觉分析

在开发电脑上读取既有录包，离线重建比赛 C++ 的视觉处理。默认视频以巡线叠加图为主，右侧保留 Near/Far 采样带和黄线 Mask。工具直接读取 Bag 文件，在进程内反序列化消息，无需启动 ROS 节点、播放 Bag 或连接小车。视觉步骤和参数对应见 [SOURCE_MAP.md](SOURCE_MAP.md)。

## AIC Debug Studio（交互式离线工作台）

`tools/rosbag_visualizer/` 现在同时提供原来的 CLI/MP4 工具与完整的 **AIC Debug Studio** Web 工作台。工作台在开发电脑离线运行，不需要 ROS：直接读取 SQLite3、MCAP、分片录包、zstd（message/file 压缩）以及随包 `metadata.yaml` / `run_meta.json` / 参数 YAML。

### 一键启动

macOS / Linux / WSL：

```bash
bash tools/rosbag_visualizer/start_debug_studio.sh
# 打开 http://127.0.0.1:8765
```

Windows PowerShell：

```powershell
powershell -ExecutionPolicy Bypass -File tools/rosbag_visualizer/start_debug_studio.ps1
```

首次启动会自动创建 `.venv`、安装 `requirements-studio.txt`、构建 `web/dist`，并在 `sample_data/` 不存在时生成 3 份明确标记为 **SYNTHETIC** 的示例录包（环岛基线、环岛异常实验、岔路基线）。也可以手动导入任意录包目录。

### 从小车取数据

打开顶部的 **车端录包**，按录包名称或赛道筛选。列表按录制结束时间排序，显示大小和运行参数是否可用。

- **快速分析**适用于 SQLite3 录包，传输里程计、控制指令、检测结果、日志等非图像话题。导入后可以直接打开运动曲线，再在分析工具中切换状态、轨迹、数字识别或参数。
- **拉取完整包**包含相机画面，完成后可以打开回放。传输与分析进度会保留在车端录包页，其他页面仍可使用。已下载的副本会保存在工作台缓存的 `car_bags/` 下。
- 随包参数优先使用录包保存的文件。补取车端 YAML 时会核对本次录制的 SHA-256。

默认连接 `sunrise@172.20.10.3`，读取 `/home/sunrise/aic_car_v2_20261126/recorded_bags`。工作台沿用电脑的 SSH 密钥和已信任的主机记录。小车换地址或工作区时，可以用 `AIC_STUDIO_CAR_HOST` 和 `AIC_STUDIO_CAR_BAGS` 环境变量覆盖设置。

### 工作台功能

- 首页：车载画面、当前车况、关键事件和统一时间轴。点选事件会暂停并定位到对应时刻，展开依据后可打开相关分析。顶部可切换录包或导入新录包。
- 分析工具：在顶部按需打开视觉处理、运动控制、数字识别、红障避让、行驶状态、行驶轨迹、录包对比与数据参数。切回回放时保留当前时刻。
- 统一回放：播放/暂停、逐帧前进/后退、0.25×–4× 倍速、拖动进度、局部循环；视觉、图表、轨迹和事件同步；显示 header 时间、Bag 记录时间、同步偏差与消息年龄。
- Vision：原图、离线重建叠加、ROI、高斯、HSV、白路/黄线/红障 Mask、轮廓、Near/Far、目标点和 12 格全流程；单画面/双画面/多格/放大。
- Motion：指令与实际线/角速度、加速度、侧向加速度、航向、累计转向、里程、曲率、巡线误差、各模块速度指令；点击曲线跳转。
- YOLO：`ai_msgs/PerceptionTargets` 后 NMS 检测框、数字类别、置信度、中心/尺寸、多帧关联、离线共识、控制器 `[digit turn]/[digit skip]` 决策；明确区分检测结果与 C++ 控制器决策，NMS 前候选/内部投票标记不可用。
- Avoidance：红障 Mask、轮廓底部接触点、道路边界/可通行宽度、方向锁存、风险、排斥力估计与避让段；没有地面标定时不提供米制安全余量/碰撞概率。
- State：巡线/黄线/反向制动/数字转向/红障/T 区/END/MUX 事件时间轴；黄线制动时长、滑行距离、最低速度；END 黑条覆盖率、蓝色比例、白字连通块、笔画跳变、确认帧数（有日志时）。
- Trajectory：Odom XY 轨迹、当前位置/航向/里程/事件位置，任意区间净航向、累计绝对转向、距离、平均/峰值曲率、持续时间；急弯/缓弯自动分割。
- Compare：Baseline vs Experiment 指标表、YAML 参数 Diff、Git/模型信息、按时间/里程/进度/关键事件对齐的双画面同步回放。
- 异常诊断：可配置 `studio/rules.yaml`；丢线、转向摆动、疑似压线、疑似撞锥、制动异常、数字决策、MUX 频繁切换、T 区漏触发、END 漏识别、相机掉帧/Odom 异常；每条含时间、持续、证据、来源和跳转；**疑似撞锥为风险推断，不是实际碰撞次数**。

### 命令行

```bash
# 构建缓存（可选；Web 导入会自动做同样的事）
.venv/bin/python -m studio import /path/to/bags --cache tools/rosbag_visualizer/.cache

# 列出缓存
.venv/bin/python -m studio list

# 启动服务（等价于一键脚本）
.venv/bin/python -m studio serve --host 127.0.0.1 --port 8765
```

### 数据来源

所有话题/指标都带来源标签：`recorded`（实车记录）、`reconstructed`（离线重建）、`inferred`（分析推断）、`unavailable`（缺失）。例如真实录包没有 `/hobot_dnn_detection` 时 YOLO 模块显示不可用；红障碰撞风险、压线、END 趋势等都单独标记推断。详细口径见 [`DEBUG_STUDIO_HANDOFF.md`](../../DEBUG_STUDIO_HANDOFF.md) 与 [`TELEMETRY_EXTENSION.md`](TELEMETRY_EXTENSION.md)。

---



## 环境

- **Ubuntu 22.04 / ROS 2 Humble / TROS** 使用系统 Python 3.10、ROS 的 `rosbag2_py`、`rclpy`、`rosidl_runtime_py` 及标准消息包。先 source 本机 ROS 环境，TROS 使用其对应的 setup 脚本。使用与 ROS Python ABI 一致的解释器。使用发行版提供的 OpenCV、NumPy、PyYAML 即可。
- **macOS / Windows 或未安装 ROS 的开发机** 用 Python 3.10+ 建虚拟环境并安装 `requirements-portable.txt`。此选项提供标准 CDR 消息的便携式读取。建议复制整个 Bag 目录，包括 `metadata.yaml` 和所有分片。也可以指定单个 `.db3` / `.mcap`，此时仅分析该分片。

Ubuntu 使用 Humble 常规二进制发行版时，可用以下命令准备工具。RDK 的 TROS 若已提供对应包，使用板端或开发环境现有依赖即可。

```bash
sudo apt install ros-humble-rosbag2 python3-opencv python3-numpy python3-yaml
# 录包为 MCAP 时安装原生存储插件
sudo apt install ros-humble-rosbag2-storage-mcap
source /opt/ros/humble/setup.bash
```

### macOS / Linux 便携环境

在仓库根目录运行。请使用 Python 3.10 或更新版本。

```bash
python3 -m venv tools/rosbag_visualizer/.venv
source tools/rosbag_visualizer/.venv/bin/activate
python -m pip install -r tools/rosbag_visualizer/requirements-portable.txt
```

Windows PowerShell 可直接调用虚拟环境解释器：

```powershell
py -3 -m venv tools/rosbag_visualizer/.venv
& tools/rosbag_visualizer/.venv/Scripts/python.exe -m pip install -r tools/rosbag_visualizer/requirements-portable.txt
```

Windows 上执行下文的渲染命令时，将 `python3` 换成上述解释器路径，并把命令写在一行。读取器接口参考 [Humble rosbag2_py](https://index.ros.org/p/rosbag2_py/) 和 [Rosbags 存储支持](https://ternaris.gitlab.io/rosbags/topics/rosbag2.html)。

## 运行

准备 Bag 目录（或单个 `.db3` / `.mcap`）以及录制当时使用的巡线 YAML。优先使用随包保存的参数快照。若换用其他配置，画面反映的是该配置对同一录包的离线重建。

### 日常回看

默认重点视图适合看车辆什么时候识别黄线、是否降速，以及巡线目标有没有偏离道路。

```bash
python3 tools/rosbag_visualizer/render.py \
  --bag /path/to/rosbag \
  --params /path/to/preset.yaml \
  --layout focus \
  --fps 15 \
  --resolution 1280x800 \
  --output analysis.mp4
```

### 排查某一步图像处理

把同一份 Bag 另渲染成 12 格，可对照原图、ROI、各级 Mask、轮廓和选点结果。

```bash
python3 tools/rosbag_visualizer/render.py \
  --bag /path/to/rosbag \
  --params /path/to/preset.yaml \
  --layout 3x4 \
  --output analysis_detail.mp4
```

默认自动识别 SQLite3/MCAP，并优先用 `rosbag2_py`。用 `--backend rosbags` 显式选择便携式读取器。用 `--storage sqlite3` 或 `--storage mcap` 指定原生存储。ROS 录制器的 file 压缩模式请用便携式后端或单独解压到一个副本再读。输出路径必须是新的 `.mp4`，避免覆盖已有分析结果。

图像默认来自 `/image_raw`。可用 `--image-topic /camera/image_raw/compressed` 或相应的 `--odom-topic`、`--cmd-topic`、`--state-topic`、`--start-topic`、`--centroid-topic`、`--log-topic` 改用实际话题。原始图像支持 BGR8、RGB8、MONO8、BGRA8、RGBA8，另支持普通 JPEG/PNG 压缩彩色图。YAML 支持全局 `/**` 和匹配指定 `--node` 的具名 ROS 参数段。用 `--layout 3x4` 查看完整的 12 步处理细节。自定义网格采用行×列，至少留 12 个格子。分辨率采用宽×高，二者需为偶数。

## 输出和口径

先从 MP4 或 `keyframes/` 定位问题时刻，再用 `events.csv` 核对黄线与停车事件，用 `speed.png` 看前后速度是否下降。需要定位到单帧时查 `frames.csv`。

| 文件 | 内容 |
|---|---|
| `analysis.mp4` | 重点视图显示巡线叠加图、采样带、黄线 Mask、停车状态与速度。用 `--layout 3x4` 查看原图、ROI、高斯、HSV、白路 Mask、开、闭、黄线 Mask、红色 Mask、轮廓、Near/Far 与完整调试叠加图。 |
| `analysis_analysis/keyframes/*.png` | 分段起始、录制黄线触发和离线候选等关键画面，默认最多 48 张。 |
| `analysis_analysis/frames.csv` | 每张实际处理的源图像一行，含原始时间、对齐时间、录制控制量、采样带误差和重建目标。目标像素为整图坐标。 |
| `analysis_analysis/speed.png`、`speed.csv` | 录制的指令和实测速率曲线，以及完整线速度、角速度样本。 |
| `analysis_analysis/events.csv` | ROS 日志黄线触发、跟踪状态切换、视觉候选及可计算的制动指标。 |
| `analysis_analysis/report.md` | 话题覆盖、时间策略、数据来源、参数 SHA-256、解码错误计数和指标限制。 |

图像和有时间戳的遥测默认优先采用非零 header。header 与记录时间差大于 `--max-header-skew`（默认 2 秒）时回退到 Bag 记录时间，可用 `--clock bag` 让所有话题采用后者。无 header 的普通 Twist、启停、状态和质心采用记录时间。每张图使用该时刻及之前的最新遥测，速度和质心超过 `--sync-max-age` 就留空。跟踪状态只在变化等情况下发布，因此显示最后录制状态和年龄。没有启停记录时，画面仍可分析，但无法还原控制器黄线计数，红色路径会标注启停未知。

图像逐帧处理，MP4 再按指定 FPS 选帧。重复时间戳丢弃，同一段内出现间隙会按输出 FPS 持有最多若干帧。时间倒退或大于 `--frame-gap` 的空洞会分段，并重置重建的连续弯和黄线锁存。分析时间从 CSV 读取。Bag 中途开始、画面丢失、实际参数不同及 OpenCV 构建差异可能造成目标点与车端调试图不同。

制动时长以录制的前进→零速或负速指令为起点，到 Odom 首个满足持续低线速、低角速度样本的时刻为止。报告同时给出有符号位移和仅前向行程，由 Odom 线速度积分估算。只有录制日志事件或缺少对应日志的状态跳变能关联该指标。若缺少前置指令、Odom 断采、证据窗口过短、指令提前恢复，则留空并给出原因。积分结果是**刹车期间车体行程估计**，没有相机标定和物理参照时无法得到车头距黄线的间距。

## 生成合成 Bag 和测试

安装便携式依赖后，在仓库根目录运行：

```bash
python3 tools/rosbag_visualizer/synthetic.py --directory /tmp/aic-bag-demo --storage sqlite3
python3 tools/rosbag_visualizer/render.py \
  --bag /tmp/aic-bag-demo/synthetic_sqlite3 \
  --params /tmp/aic-bag-demo/synthetic.yaml \
  --output /tmp/aic-bag-demo/demo.mp4
cd tools/rosbag_visualizer
python3 -B -m unittest discover -s tests -v
```

合成 Bag 使用 ROS 2 CDR 序列化。自动化测试覆盖 ROI 高斯边界、HSV 与灰度互斥、开闭运算、黄线面积、红色路径、连续反向弯、时间对齐、制动积分及 SQLite3/MCAP 的 MP4 和 CSV 输出。ROS 原生后端测试需要配置 Humble/TROS。

## 实车录包验证

已使用一份 1,368 帧的实车 SQLite3 Bag 和随包保存的参数快照，在 macOS 便携环境渲染重点视图及 12 格视图。按录制顺序与 `/line_follower/centroid` 配对时，该样本的重建目标在 X、Y 两轴都与录制值相差不超过 1 px。这个结果适用于该录包与参数快照，其他版本的录包需要重新对照。

## 文件

- `vision.py`、`params.py` 对应视觉处理和 ROS 参数载入。
- `bag.py`、`telemetry.py` 负责读取、磁盘索引、对齐以及事件指标。
- `render.py`、`panels.py` 负责视频、面板、曲线、CSV 和报告。
- `synthetic.py`、`tests/` 提供合成数据和回归测试。
