# AIC Debug Studio 结构化遥测扩展（可选，默认关闭）

本文件记录现有 ROS Bag 无法覆盖的控制内部变量、建议消息规范与接入约束。
**当前比赛代码没有启用任何车端调试遥测发布，也没有修改巡线、避障、YOLO、停车或 T 区逻辑。**
未经过实车验证前不得将本扩展设为决赛默认配置。

## 1. 现有录包的覆盖情况

`src/scripts/record_bag.sh` 已录制：

| 已有话题 | 能回答的问题 | 无法回答 |
|---|---|---|
| `/image_raw`、`/line_follower/debug_image` | 原始画面、调试图 | 车端内部中间 Mask 矩阵、处理耗时 |
| `/odom`、`/cmd_vel` | 实际/最终速度、角速度、轨迹 | 控制内部误差项、PID 中间量 |
| `/cmd_vel_follower`、`/cmd_vel_avoid`、`/cmd_vel_detection`、`/cmd_vel_stop` | 各模块输出、MUX 可反推 | MUX 当前 active input、优先级内部状态 |
| `/hobot_dnn_detection`（ai_msgs/PerceptionTargets） | 后 NMS 检测框、置信度 | NMS 前候选、关联轨迹、投票详情 |
| `/line_follower/track_state` | tracking / yellow_line_detected / lost | 红障锁存、T 区内部状态、END 候选计数 |
| `/rosout` | 黄线、数字转向、T 区、END 日志 | 结构化数值指标（部分可从日志文本解析） |
| `/imu`、`/tf` | 姿态与坐标变换 | 控制器内部使用情况 |

因此 Studio 对下列内容明确标为 **Unavailable / Inferred**，不伪造：

- 红障避让内部 `red_repulsion`、`edge_guard`、方向锁存状态、角速度限幅前的原始值。
- 数字控制器的内部 track 关联、滑动投票、候选拒绝原因（只能从 `[digit turn]` / `[digit skip]` 日志得到部分字段）。
- MUX 的 active input、各输入消息年龄、切换内部计数。
- 黄线永久停的 `visual_finish_pre_hits_`、`visual_finish_confirm_frames_`、END 连通块/笔画跳变的实时内部值。
- T 区 `tjunction_armed/active/done`、闭锁条件与解除原因。
- 每帧视觉处理耗时、ROI 边界、Mask 面积等。

## 2. 建议消息包 `aic_debug_msgs`

`telemetry_msgs/` 提供可直接编译为 ROS 2 消息的包（ament_cmake + rosidl）：

| 消息 | 建议话题 | 频率上限 | 关键字段 |
|---|---|---|---|
| `VisionDebug` | `/aic_debug/vision` | 10 Hz | ROI、Near/Far、error、curve、yellow/red mask 统计、red bottom/risk、processing_ms |
| `DigitDebug` | `/aic_debug/digit` | 10 Hz | 后 NMS 候选、track、winner、vote share、decision、reject_reason、x/y diff、ring handover |
| `ControlDebug` | `/aic_debug/control` | 20 Hz | track_state、目标/实际速度、error、kp/kd、red repulsion/limit、brake 状态 |
| `MuxDebug` | `/aic_debug/mux` | 10 Hz | active_input、各输入 cmd/age/priority、switch_count |
| `MapDebug` | `/aic_debug/map` | 5 Hz | map、yellow_count、tjunction_state、curve preview、branch hint |
| `DebugEvent` | `/aic_debug/events` | 事件触发，≤20 Hz | event_type、severity、message、metrics_json |

`DebugEvent.metrics_json` 用 JSON 字符串保留可扩展指标；常用数值另给 `value` 字段，便于 PlotJuggler。

## 3. 接入约束（必须遵守）

1. **默认关闭**：独立节点不加入任何比赛 launch，由人工显式启动；参数 `enabled` 默认 `false`。
2. **与控制解耦**：调试节点只订阅现有话题并发布 `/aic_debug/*`，控制节点不得订阅这些话题，也不得因调试节点异常而阻塞。
3. **限频**：每个话题有独立 `publish_rate_hz`，超过上限丢弃中间帧；默认 Vision 10 Hz、Control 20 Hz、其余 5–10 Hz。
4. **背压保护**：发布队列深度 1，检测到订阅者数为 0 时可在 2 秒后自动降频/停止（可选）。
5. **可追溯**：每条消息 header 使用源图像/源控制 tick 的时间戳；消息中不要写入未经验证的估算值。
6. **录包兼容**：启动比赛录包脚本时可额外加入 `/aic_debug/*` 话题；未启用时 Studio 必须保持“Unavailable”，不得影响已有分析。

## 4. 数据来源标签

Studio 与文档统一使用：

- `recorded`：实车话题或 rosbag 中直接存在的数据。
- `reconstructed`：根据录包图像/里程计/参数离线重建的视觉或运动量。
- `inferred`：分析规则推断的风险（例如疑似撞锥），不是实际事件计数。
- `unavailable`：录包没有该数据，明确显示缺失。

## 5. 未启用声明

本仓库未提供车端调试发布节点，`telemetry_msgs` 仅作为接口规范与后续实验基础。若后续实现：

- 必须在独立分支做 A/B 对照，证明控制输出逐字节一致或统计等价；
- 先在低速/架空轮测试，默认 `enabled=false`；
- 通过 `ros2 bag record` 额外录制 `/aic_debug/*` 后再用 Studio 验证；
- 未经实车验证不得进入 `YOLO_RING_*`/`YOLO_FORK_*` 决赛默认配置。
