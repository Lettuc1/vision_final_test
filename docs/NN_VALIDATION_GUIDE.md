# 进阶 8：全图 ONNX 验收执行指南

本指南对应 PDF 的神经网络部分，覆盖：

- 原图、四角点、最终位姿展示；
- 漏检案例分析；
- 后端/版本、预处理、输出张量、筛选和去重阈值说明；
- 传统与 NN 在同一画面上的对比；
- 平均单帧耗时记录。

## 0. 准备

```bash
cd ~/vision_final_test
catkin_make -DONNXRUNTIME_LIB=/path/to/libonnxruntime.so
source devel/setup.bash
```

当前验证机：

```text
ONNX Runtime 1.28.2
OpenCV 4.2
armor.onnx (FP16)
```

## 1. 同画面双模式对比

启动两个检测器，同一帧、不同话题，不冲突：

```bash
roslaunch ft_detector compare.launch
```

参数：

- `/ft/detection_tradition`
- `/ft/detection_nn`
- `/ft/debug/image_tradition`
- `/ft/debug/image_nn`

回放：

```bash
rosbag play --clock -r 0.5 -l /root/rosbags/red_1_3.bag
```

在 RViz 里添加两个 Image display：

- `/ft/debug/image_tradition`
- `/ft/debug/image_nn`

也可以直接：

```bash
rosrun rqt_image_view rqt_image_view /ft/debug/image_tradition
rosrun rqt_image_view rqt_image_view /ft/debug/image_nn
```

选择同一个 `header.stamp` 截图。两张图上应分别看到：

- 传统：HSV 框、ID、大小；
- NN：四角点、ID、大小、编号、坐标轴。

### 用工具自动保存同一帧

先记录某帧的 stamp：

```bash
rostopic echo -n 1 /ft/debug/image_nn/header
```

然后分别启动传统/NN（或 compare.launch 的两个话题）：

```bash
python3 tools/capture_debug.py \
  --topic /ft/debug/image_tradition --stamp 1765250266.086 \
  --output docs/nn_validation/tradition_t.png --tolerance 0.05

python3 tools/capture_debug.py \
  --topic /ft/debug/image_nn --stamp 1765250266.086 \
  --output docs/nn_validation/nn_t.png --tolerance 0.05
```

原图可以先用 `rqt_image_view` 看 `/hk_camera/image_raw`，或从 Bag 中截取同 stamp 的压缩图，放到
`docs/nn_validation/original_t.png`。

## 2. 展示四角点和最终位姿

NN 调试图已经绘制：

- 四个角点；
- 四条边；
- ID / 红蓝 / 大小 / 编号；
- 装甲板坐标系三轴（红 x、绿 y、蓝 z）。

查看 `/ft/detection_nn` 的位姿：

```bash
rostopic echo -n 1 /ft/detection_nn
```

记录其中一块板的：

```text
pose.position.x/y/z
pose.orientation.x/y/z/w
```

最终位姿截图 + `/ft/detection_nn` 输出一起作为证据。

## 3. 漏检案例

在 Bag 中找一帧 NN 没有输出、而原图有装甲板的画面：

```bash
rosbag play --clock -l /root/rosbags/red_1_3.bag
rostopic echo /ft/detection_nn
```

记录：

- 图像 stamp；
- 原图/调试图截图；
- 漏检原因（从以下选真实原因）：
  - 装甲板被遮挡；
  - 只看到半截灯条；
  - 角度过大、四角点不全；
  - 模型颜色/编号分数低于阈值；
  - PnP 重投影误差超过 `max_reproj_error`；
  - 目标深度超出 `min_depth/max_depth`。

不要写“模型不行”这种笼统原因；要对应到实际阈值或画面。

## 4. 提交说明模板

### 后端

```text
ONNX Runtime 1.28.2 + C API
OpenCV 4.2
模型：armor.onnx，FP16
```

### 预处理

```text
BGR 原图等比缩放到 640×480
居中补边 124
BGR→RGB
像素 /255
NCHW float32 [1,3,480,640]
```

### 输出张量

```text
output0 [1,21,6300]
0–3   颜色（0蓝、1红、2熄灭、3其他）
4–12  编号（哨兵、1..5、前哨、基地、基地）
13–20 四角点（模型顺序 TL、BL、BR、TR）
```

角点按缩放/补边映射回原图，重排为 TL、TR、BR、BL，送 PnP。

### 阈值和去重

```text
nn_color_threshold 0.50
nn_number_threshold 0.50
nn_score_threshold 0.50
nn_nms_iou 0.45
nn_max_detections 50
```

去重：四点外接框 NMS。

### 耗时

`red_1_3.bag`，同机实测（包含预处理、推理、解码、PnP、debug 绘制和发布）：

```text
传统：avg 17.1~18.0 ms，p95 19.8~20.8 ms
NN：  avg 18.2~32 ms，p95 19~45 ms
```

节点每 100 帧打印一次：

```bash
grep "tradition timing" ~/.ros/log/latest/rosout.log
grep "NN timing" ~/.ros/log/latest/rosout.log
```

## 5. 交付目录建议

```text
docs/nn_validation/
├── original_t.png
├── tradition_t.png
├── nn_t.png
├── nn_miss_t.png
├── timing.txt
├── detection_nn.txt
└── README.md
```

`README.md` 里写清楚每张图的 Bag、stamp、模式、漏检原因。

## 6. 自检清单

- [ ] 同一 Bag、同一 stamp 的传统/NN 调试图；
- [ ] 原图与 NN 四角点/坐标轴；
- [ ] `/ft/detection_nn` 的 position/orientation；
- [ ] 至少一个漏检案例及具体原因；
- [ ] 后端版本；
- [ ] 预处理；
- [ ] 输出张量解释；
- [ ] 阈值/NMS；
- [ ] 平均/P95 耗时；
- [ ] 传统/NN 结果对比说明。
