# AIC 智能车 YOLO 多版本模型仓库

本目录按版本归档了所有决赛数字识别模型（输入 `640x640` letterbox `NV12`，输出 RDK X5 `bayes-e` 6 头标准格式 `1~8`），`src/` 原路径文件保持不动。

| 目录 | 文件名 | 架构与精度 | 大小 | MD5 | 训练数据与用途说明 | 状态 |
|---|---|---|---|---|---|---|
| `v0_orig_11m` | `best_modified_yolov8_orig_11m.bin` | YOLOv8s 量级 INT8 BPU | 11M | `8d6f45ebecdfad1c8dfca1eb561b508e` | 原赛题基线模型（`rdkx5_bench` `finals_val mAP@0.5=0.1208`、`39.3 FPS`；标注风格偏内圈白字） | 原始基线备份 |
| `v1_yolov8n` | `best_yolov8n_v1.pt` | YOLOv8n FP32 PyTorch | 6.2M | `5e70e780b13eb75730b916613bd7e884` | 初版合成微调 PyTorch 权重（对应首版 RDK 导出基座） | 历史归档 |
| `v2_yolov8n` | `best_modified_yolov8_v2.bin` | YOLOv8n 纯 INT8 BPU | 3.5M | `b75634e65ea7249f74a431db56b1d79e` | 仅合成+空赛道背景训练（`finals_val mAP@0.5=0.6075`、`62.9 FPS`；真场地缺实景样本） | 历史可用基线 |
| `v2_yolov8n` | `best_modified_yolov8_v2_int16.bin` | YOLOv8n `kl`+部分`int16` | 3.6M | `7e4a45717da88f3b903319aba72b583a` | 实验性 `int16` 检出头版本（实测 `mAP@0.5` 跌至 `0.3956`、倒置 `6` 归零） | 已废弃 |
| `v3_yolov8n` | `best_modified_yolov8_v3.bin` | YOLOv8n 纯 INT8 BPU | 3.5M | `3cec559bc8b2b0970aeb5384427fd68e` | `v2` + 单圈真包 `final_030`（119 帧）+ 1800 合成（`finals_val mAP@0.5=0.6207`、`59.8 FPS`；缺右斜角 `1`） | 上一版实测模型 |
| `v5_yolov8s` | `best_modified_yolov8s_v5.bin` | **YOLOv8s 纯 INT8 BPU** | 11M | `bd98b8b5baedd286826e783ce233a5d3` | 全部 22 个真车录包人工清洗统一整圆标框（`601 train` 4× 过采样，~67% 真图 + `1200` 合成回放；RDK X5 `43.2 FPS`、`mAP@0.5=0.9887`） | 上一版实机模型 |
| `v5_yolov8s` | `best_yolov8s_v5.pt` | YOLOv8s FP32 PyTorch | 21M | `340ef7ea92281aea94eb5be59c2419e6` | `v5` Colab 训练 `best.pt` 原权重 | 云端导出源权重 |
| `v6_yolov8s` | `best_modified_yolov8s_v6.bin` | **YOLOv8s 纯 INT8 BPU** | 11M | `063ccc2683240fa545a8fea91630cfda` | 真贴纸 360° 透视重贴(`1200`) + SVHN/MNIST/USPS手写体/同款蓝盘(`2400`) + 真图 2×(`1202`)；100% BPU，FP32 `mAP@0.5=0.9543` | 历史版本（欠真场 `3`/`6`） |
| `v6_yolov8s` | `best_yolov8s_v6.pt` | YOLOv8s FP32 PyTorch | 21M | `68ac828894c7cd51ab944ec0b256d637` | `v6` Colab L4 训练 `best.pt` 原权重 | 云端导出源权重 |
| `v7_yolov8s` | `best_modified_yolov8s_v7.bin` | **YOLOv8s 纯 INT8 BPU** | 11M | `500e4fd9b834467da7624f4c7075c267` | 基于 `v6` 微调 45 ep：清洗版 `v5`(`593`)+11-29新真包(`226`,含 `3/6/横8/倒5`) + 真盘旋转(`1200`) + 手写/公开合成；FP32 新实车未见包 `201722 mAP@0.5=0.9800` | **最新微调版** |
| `v7_frombase_yolov8s` | `best_modified_yolov8s_v7_frombase.bin` | **YOLOv8s 纯 INT8 BPU** | 11M | `61fa6b8cd69a05f43933d477629ebe66` | 基于 COCO `yolov8s.pt` Base 从头重训 100 ep：同上全清洗 819 帧真图+旋转/手写合成；FP32 `201722 mAP@0.5=0.9727`，真盘360°旋转 `0.9950`，INT8 余弦相似度最优 | **最新主推版（无历史偏差）** |

## `v7` 双版本评测与量化摘要（`v7_yolov8s` vs `v7_frombase_yolov8s`）

- **FP32 6 头 ONNX 离线评测（各自 `eval_fp32.json`）**：
  - `v7_from_v6`（`v7_yolov8s`）：总计 `mAP@0.5 = 0.9376`、`mAP@0.5:0.95 = 0.9122`、`P = 0.9225`、`R = 0.9979`；新实车 `201722` `0.9800`、日间 `0.9950`、夜间 `0.9787`、真圆盘旋转 `0.9901`、手写 `0.9099`、彩色旋转 `0.9300`。
  - `v7_from_base`（`v7_frombase_yolov8s`）：总计 `mAP@0.5 = 0.9356`、`mAP@0.5:0.95 = 0.9092`、`P = 0.9254`、`R = 0.9968`；新实车 `201722` `0.9727`、日间 `0.9950`、夜间 `0.9829`、真圆盘旋转 `0.9950`、手写 `0.9177`、深蓝 `3/6` `0.8834`。
- **纯 INT8 PTQ 6 头输出余弦相似度（`hb_mapper_makertbin.log`）**：
  - `v7_yolov8s`：`cls_8: 0.9960` | `reg_8: 0.9807` | `cls_16: 0.9912` | `reg_16: 0.9776` | `cls_32: 0.9996` | `reg_32: 0.9666`
  - `v7_frombase_yolov8s`：`cls_8: 0.9970` | `reg_8: 0.9812` | `cls_16: 0.9923` | `reg_16: 0.9829` | `cls_32: 0.9999` | `reg_32: 0.9948`

## `v6_yolov8s` 评测与量化摘要

- **FP32 6 头 ONNX 离线评测（`v6_yolov8s/eval_fp32.json`，611 张验证图）**：
  - 总计：`mAP@0.5 = 0.9543`、`mAP@0.5:0.95 = 0.9379`、`P = 0.9361`、`R = 0.9967`、`HardNeg FPPI = 0.0000 (0/70)`、`Inverted-6 = 44/48 (91.7%)`
  - 分项 `mAP@0.5`：日间真场 `0.9875`、夜间真场 `0.9809`、真圆盘旋转 `0.9940`、手写体 `0.9468`、同款蓝盘 `3/6` `0.9246`、标准 `0.9797`、彩色旋转 `0.8892`、SVHN `0.7903`
  - 各类 `AP@0.5`：`1: 0.9452`, `2: 0.9741`, `3: 0.9429`, `4: 0.9813`, `5: 0.9550`, `6: 0.9457`, `7: 0.9235`, `8: 0.9668`
- **纯 INT8 PTQ 6 头输出余弦相似度（`v6_yolov8s/hb_mapper.log`）**：
  - `cls_8`: `0.996470` | `reg_8`: `0.983779`
  - `cls_16`: `0.984011` | `reg_16`: `0.971523`
  - `cls_32`: `0.999959` | `reg_32`: `0.996044`

## `v5_yolov8s` 评测与量化摘要

- **FP32 6 头 ONNX 离线评测（`v5_yolov8s/eval_fp32.json`）**：
  - 整包隔离真场地日间（`fork_04` / `real_day_pos`）：`mAP@0.5 = 0.9874`
  - 整包隔离真场地夜间（`ring_02` / `real_night_pos`）：`mAP@0.5 = 0.9890`
  - 混合验证集总计（含合成难例 `3`/`6`/倒置 `6`/小目标 + 真场 `END`/锥桶/弯道强负样本）：`mAP@0.5 = 0.7577`，`P = 0.6820`，`R = 0.9724`，`Inverted-6 = 24/36 (66.7%)`
- **纯 INT8 PTQ 6 头输出余弦相似度（`v5_yolov8s/hb_mapper.log`）**：
  - `cls_8`: `0.997171` | `reg_8`: `0.990258`
  - `cls_16`: `0.997634` | `reg_16`: `0.992600`
  - `cls_32`: `0.999927` | `reg_32`: `0.989711`
