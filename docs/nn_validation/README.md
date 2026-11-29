# NN 验收材料目录（docs/nn_validation）

本目录用于放置 PDF 第 8 项的**验收证据和结论**，不是操作教程。运行方法在
仓库根 [README.md](../../README.md) 和 `src/ft_detector/NN.md` 中。

## 1. 验收环境

```text
ONNX Runtime 1.28.2（C API）
OpenCV 4.2
armor.onnx（FP16）
```

模型输入：

```text
[1, 3, 480, 640] float32
```

模型输出：

```text
[1, 21, 6300]
0–3   颜色
4–12  编号
13–20 四角点
```

## 2. 证据清单

| 文件 | 状态 | 用途 |
|---|---|---|
| `original_t.png` | 已采集 | 同一帧原图 |
| `tradition_t.png` | 已采集 | 传统调试图 |
| `nn_t.png` | 已采集 | NN 调试图 |
| `nn_miss_t.png` | 待采集 | 漏检案例 |
| `timing.txt` | 已记录 | 实际 avg/P95 |
| `detection_nn.txt` | 已采集 | `/ft/detection_nn` 实际输出 |
| `armor_dimension.jpg` | 待采集 | 尺寸测量照片 |

`original_t.png`、`tradition_t.png`、`nn_t.png` 和 `detection_nn.txt` 已从
`red_1_3.bag` 的同一帧实际保存；`nn_miss_t.png` 和尺寸照片仍需补。

## 3. 当前实测结果

### 单张样例

`sample_1.jpg`、`sample_2.jpg` 能完成推理并解码颜色、编号、四角点。
`sample_2` 的模型四角点与参考小装甲板角点基本重合。

### PnP 定义

`sample_2` 同帧：

```text
本体尺寸 PnP：z ≈ 2.31 m
灯条端点假设：z ≈ 1.85 m
参考检测：   z ≈ 2.24 m
```

因此 NN 的 PnP 使用**定义二：本体四角点**，尺寸为：

```text
小：120 × 125 mm
大：235 × 127 mm
```

传统检测仍使用定义一，详见 [../dimension_measurement.md](../dimension_measurement.md)。

### 耗时

在 `red_1_3.bag`、无 RViz/rqt、两种模式分开运行的条件下：

```text
传统：avg ≈ 17.3 ms, p95 ≈ 19.8 ms
NN：  avg ≈ 19.3 ms, p95 ≈ 28.1 ms
NN detect()：avg ≈ 15.9 ms, p95 ≈ 25.0 ms
```

NN 的 `detect()`（预处理+推理+解码）约占总回调 82%，瓶颈在 CPU 上的
ONNX Runtime 推理/预处理，不在 PnP。完整批次见
[../timing_measurements.md](../timing_measurements.md) 和 `timing.txt`。

### 阈值和去重

```text
nn_color_threshold: 0.50
nn_number_threshold: 0.50
nn_score_threshold: 0.50
nn_nms_iou: 0.45
nn_max_detections: 50
```

去重：四点外接框 NMS。

### 传统/NN 同画面（已采集）

来源：

```text
Bag:  /root/rosbags/red_1_3.bag
stamp: 1765250257.6955414
```

同帧结果：

- [original_t.png](original_t.png)：原图；
- [tradition_t.png](tradition_t.png)：传统检测 2 个目标；
- [nn_t.png](nn_t.png)：NN 检测 3 个目标；
- [detection_nn.txt](detection_nn.txt)：`/ft/detection_nn` 原始输出。

传统图上的两个框分别是 LARGE 和 SMALL；NN 图上多检出一块小装甲板。两者使用
同一 `header.stamp`，可以直接对比。

## 4. 已有/缺少的证据

已有：

- 模型协议、后端版本和预处理说明；
- PnP 定义验证；
- 单张样例推理；
- 耗时记录；
- 阈值/NMS 说明。

待补：

- 至少一个真实漏检案例及原因（`nn_miss_t.png`）；
- 装甲板尺寸测量照片。

## 5. 漏检分析要求

漏检图必须对应具体原因，例如：

- 遮挡；
- 半截灯条/四角点不全；
- 颜色或编号分数低于阈值；
- PnP 重投影误差超限；
- 深度超出范围。

不能只写“模型效果不好”。

## 6. 结论

全图 ONNX 模式已经实现并接入 PnP/`/ft/detection`，同帧传统/NN 图片、原图、
`detection_nn.txt`、耗时和后端/预处理/输出/阈值说明都已具备。仍有漏检案例图
和尺寸测量照片待补，但不影响“同画面结果”和核心提交要求。
