# 全图 ONNX 装甲板识别模式

本模式对应 PDF 进阶第 8 项的第一步：**先做全图 ONNX，不做 ROI 裁剪**。

## 方案是否偏离 PDF

不偏离，原因如下：

- PDF 要求用 `nn_model.zip` 里的 `armor.onnx`，按模型协议做等比缩放、居中补边、
  RGB、归一化；
- 模型输出是 `[1,21,6300]`，包含颜色、编号和**四角点**；
- 本实现直接在整幅图上推理，解码颜色/编号/四角点，映射回原图，按
  TL、TR、BR、BL 稳定输出，再做 PnP；
- 识别结果继续发布 `/ft/detection`，并可用参数切换传统/NN 模式；
- 没有直接用现成 YOLO 框架，也没有把模型降级成“只做 ROI 分类”。

ROI 加速是后续可选优化，不是在第一步里替代全图模型。

## 模型协议

来自 `models/nn_model/README.md`：

```text
输入  images  float32  NCHW [1, 3, 480, 640]
输出  output0 float32  [1, 21, 6300]
```

预处理：

```text
BGR 原图 --等比缩放--> 640×480 画布，居中补边 124
       --BGR→RGB--> 像素 / 255 --> NCHW float32
```

输出：

- 0–3：颜色分数，0=蓝、1=红、2=熄灭、3=其他（忽略 3）；
- 4–12：编号分数（哨兵、1、2、3、4、5、前哨站、基地、基地）；
- 13–20：四个角点 `(x,y)`，模型画布坐标，顺序 TL、BL、BR、TR。

还原：

```text
scale = min(640 / image_w, 480 / image_h)
pad_x = (640 - image_w * scale) / 2
pad_y = (480 - image_h * scale) / 2
x_orig = (x_model - pad_x) / scale
y_orig = (y_model - pad_y) / scale
```

输出顺序固定为 TL、TR、BR、BL，供 PnP 使用。

## 解码和去重

- 颜色取 0–2 中最大分数，低于 `nn_color_threshold` 丢弃；
- 编号取 4–12 中最大分数，低于 `nn_number_threshold` 丢弃；
- 综合分数 `color_score * number_score`，低于 `nn_score_threshold` 丢弃；
- 四点外接框做 NMS，阈值 `nn_nms_iou`，最多保留 `nn_max_detections` 个；
- 去重方法和阈值写在 `config/nn_params.yaml`。

## 大/小装甲板

模型本身只输出颜色、编号和四角点，**没有大/小输出**。参考检测表明模型四角点
与现有定义一的灯条端点一致：

- 小装甲板宽/高比约 1.8~2.2；
- 大装甲板宽/高比约 3.5~4.3。

因此用：

```yaml
nn_large_aspect_threshold: 2.8
```

做几何估计。这个阈值仍需按实际镜头校准，但它不是模型输出。

## PnP 使用定义二（本体四角点）

用 `sample_2.jpg` 的实际窗口验证：

- 本体小装甲板 PnP：z ≈ 2.31 m；
- 灯条端点假设 PnP：z ≈ 1.85 m；
- 同帧参考检测 z ≈ 2.24 m。

因此模型输出的四角点是**装甲板本体四角点**，按定义二接入：

```text
大装甲板：Wb = 235 mm, Hb = 127 mm
小装甲板：Wb = 120 mm, Hb = 125 mm
```

物体点顺序与图像点一致：

```text
(-Wb/2,-Hb/2,0), (Wb/2,-Hb/2,0), (Wb/2,Hb/2,0), (-Wb/2,Hb/2,0)
```

先用 `SOLVEPNP_IPPE`，失败再用 `SOLVEPNP_ITERATIVE`；重投影误差超过
`max_reproj_error` 的检测丢弃。

## 编译

ONNX Runtime 不是 ROS 自带包。先装好 ONNX Runtime，然后：

```bash
cd ~/vision_final_test
catkin_make -DONNXRUNTIME_LIB=/path/to/libonnxruntime.so
source devel/setup.bash
```

当前工作区已用 `/usr/local/nodejs/lib/node_modules/@deepseek-ai/dsh/node_modules/sherpa-onnx-linux-x64/libonnxruntime.so`
验证通过。换机器时只需要把 `ONNXRUNTIME_LIB` 指到本机 ONNX Runtime 共享库。

## 运行

全图 NN 模式：

```bash
roslaunch ft_detector detect.launch mode:=nn
rosbag play --clock -l /root/rosbags/red_1_3.bag
```

传统模式：

```bash
roslaunch ft_detector detect.launch mode:=tradition
```

一条 bringup：

```bash
roslaunch ft_bringup bringup.launch mode:=nn
```

单独调试 NN 节点：

```bash
roslaunch ft_detector nn.launch
```

## 后端版本和耗时

当前验证环境：

```text
ONNX Runtime 1.28.2
OpenCV 4.2
模型：armor.onnx（FP16）
```

节点启动日志会打印：

```text
NN detector ready: .../armor.onnx (ONNX Runtime 1.28.2)
```

每处理 100 帧打印一次回调耗时：

```text
NN timing: n=100 avg=18.2 ms p95=19.2 ms max=38.0 ms
```

`red_1_3.bag` 实测（同一台机器、同一段 Bag）：

| 模式 | 平均单帧 | P95 | 最大 |
|---|---:|---:|---:|
| 传统 HSV | 17.1~18.0 ms | 19.8~20.8 ms | 38.1 ms |
| 全图 ONNX | 18.2~20.1 ms | 19.2~35.1 ms | 67.3 ms |

这正是当前不建议急着做 ROI 的原因：全图 NN 已经和传统链路同一量级，
ROI 省下的时间有限，但会引入裁剪、补边和角点映射误差。

查看耗时：

```bash
roslaunch ft_detector detect.launch mode:=nn
rosbag play --clock -l /root/rosbags/red_1_3.bag
```

终端会周期性打印 `NN timing`；也可以在日志里查：

```bash
grep "NN timing" ~/.ros/log/latest/rosout.log
```

## 传统/NN 同画面比较

用同一个 Bag、同一个时间戳分别跑两次：

```bash
# 传统
roslaunch ft_detector detect.launch mode:=tradition
rosbag play --clock -r 0.5 /root/rosbags/red_1_3.bag
# 在 rqt_image_view 中截图 /ft/debug/image

# 全图 NN
roslaunch ft_detector detect.launch mode:=nn
rosbag play --clock -r 0.5 /root/rosbags/red_1_3.bag
# 在同一时间戳截图 /ft/debug/image
```

两次 Bag 都是同一段图像，因此可以选同一个 `header.stamp` 做左右对比；
调试图上分别能看到传统 HSV 框 / NN 四角点、ID 和大小。

如果需要保存结果，可分别录：

```bash
rosbag record -O /tmp/tradition.bag /ft/detection /ft/debug/image
rosbag record -O /tmp/nn.bag /ft/detection /ft/debug/image
```

## 已验证

- `sample_1.jpg` / `sample_2.jpg` 单张推理成功；
- `red_1_3.bag` 上 `/ft/detection` 有输出，包含颜色、编号（debug 标签）和
  四角点；
- PnP 输出的 z 在 2–5 m 量级，和画面目标距离大致一致；
- `/ft/debug/image` 画出 NN 四角点、ID、红蓝/大小、编号、坐标轴；
- NMS 生效，最多保留 `nn_max_detections` 个。

## 当前限制

- 还没有 ROI 加速模式；
- 大/小是几何启发式，需要实车视角校准；
- 模型输出 FP16，OpenCV 4.2 的 `dnn` 不能直接加载，所以使用 ONNX Runtime C API；
- 需要显式安装/指定 ONNX Runtime。
