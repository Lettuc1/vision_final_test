# 视觉组最终考核

本仓库实现 ROS 1 Noetic 下的装甲板视觉链路：

- 传统 HSV 灯条检测；
- 全图 ONNX 神经网络检测；
- PnP 位姿、TF、RViz；
- 单目标 Kalman 跟踪与提前量；
- 旋转目标模型、车体中心/相位/角速度、`/ft/target`；
- 可选动态 Aimer；
- 可选 Bad Case 候选记录器。

## 快速开始

```bash
cd ~/vision_final_test
# 第一次使用 NN 模式时需要指定 ONNX Runtime
catkin_make -DONNXRUNTIME_LIB=/path/to/libonnxruntime.so
source devel/setup.bash

# 一条命令启动检测 + tracker + target + RViz + rqt
roslaunch ft_bringup bringup.launch

# 另一终端回放
rosbag play --clock -l /root/rosbags/red_4.bag
```

无显示器：

```bash
roslaunch ft_bringup bringup.launch rviz:=false rqt:=false
rosbag play --clock -l /root/rosbags/red_4.bag
```

全图 NN 模式：

```bash
roslaunch ft_detector detect.launch mode:=nn
rosbag play --clock -l /root/rosbags/red_1_3.bag
```

传统模式：

```bash
roslaunch ft_detector detect.launch mode:=tradition
```

`detect.launch` 只启动检测节点，不自动开 RViz；需要画面时用：

```bash
rosrun rqt_image_view rqt_image_view /ft/debug/image
```

## 1. 装甲板和坐标定义

采用定义一：一块装甲板的四个角点是左右两根灯条的四个端点：

```text
TL, TR, BR, BL
```

物体坐标：

- x：向右；
- y：向下；
- z：垂直装甲板向里。

物理尺寸：

```text
小装甲板 W=120 mm, L=55 mm
大装甲板 W=235 mm, L=55 mm
```

PnP 后发布：

- `/ft/detection`：`ft_detection/DetectionFrame`；
- `/ft/debug/image`：带框/角点/坐标轴的调试图；
- `/tf`：`camera_optical_frame -> armor_<id>`。

`red_4` 的 camera_info 中有 `hk_camera_ca`，代码通过 `camera_frame_override` 统一为 TF 中存在的 `camera_optical_frame`。

## 2. 传统检测

源码：[src/ft_detector/src/image_receiver.cpp](src/ft_detector/src/image_receiver.cpp)

流程：

1. HSV 红/蓝分割；
2. 过曝白芯修复和轮廓填充；
3. 灯条碎片合并；
4. 左右灯条对称配对；
5. 高度、端点差、间隙、倾斜和反光过滤；
6. 大/小装甲板判定和优先选择；
7. 短时时间确认；
8. `solvePnP` 计算位姿；
9. 发布检测、TF、调试图。

参数在 [armor_params.yaml](src/ft_detector/config/armor_params.yaml)，支持 `dynamic_reconfigure` 在线调 HSV/面积/配对阈值。

## 3. 基础跟踪：`/ft/track`

源码：[src/ft_tracker/src/tracker_node.cpp](src/ft_tracker/src/tracker_node.cpp)

状态：

```text
[x, y, z, vx, vy, vz]
```

白加速度 Kalman 模型，输入 `/ft/detection`，输出 `/ft/track`：

- `position`、`velocity`；
- `position_predict = position + velocity * lead_time`；
- `tracking=false` 表示当前帧纯预测；
- 连续丢失超过 `max_lost_time` 删除轨迹。

Marker 在 `/ft/debug/marker`：绿色当前位置、橙色预测位置、黄色箭头。

## 4. 进阶 8：全图 ONNX

源码：[src/ft_detector/src/nn_armor_detector.cpp](src/ft_detector/src/nn_armor_detector.cpp)、[nn_image_receiver.cpp](src/ft_detector/src/nn_image_receiver.cpp)。

说明：[src/ft_detector/NN.md](src/ft_detector/NN.md)。

### 后端和版本

```text
ONNX Runtime 1.28.2（C API）
OpenCV 4.2
armor.onnx（FP16）
```

NN 节点启动日志：

```text
NN detector ready: .../armor.onnx (ONNX Runtime 1.28.2)
```

### 预处理

严格按模型协议：

```text
BGR 原图
→ 等比缩放到 640×480
→ 居中补边 124
→ BGR→RGB
→ /255
→ NCHW float32 [1,3,480,640]
```

### 输出张量

```text
output0: [1, 21, 6300]

0–3   颜色分数：0蓝、1红、2熄灭、3其他
4–12  编号分数：哨兵、1..5、前哨、基地、基地
13–20 四角点：模型顺序 TL、BL、BR、TR
```

角点映射回原图后重排成 TL、TR、BR、BL，再送入 PnP。

模型四角点按**装甲板本体四角点（定义二）**接入 PnP：

```text
大：235×127 mm
小：120×125 mm
```

这一点用 `sample_2` 对应帧验证过：本体 PnP z≈2.31 m，参考 z≈2.24 m；灯条端点假设 z≈1.85 m。

大/小由四边形宽高比估计；阈值在 `nn_params.yaml`：

```yaml
nn_large_aspect_threshold: 2.8
```

### 阈值和去重

```yaml
nn_color_threshold: 0.50
nn_number_threshold: 0.50
nn_score_threshold: 0.50
nn_nms_iou: 0.45
nn_max_detections: 50
```

去重：四点外接框 NMS。

### 模式切换

```bash
roslaunch ft_detector detect.launch mode:=tradition
roslaunch ft_detector detect.launch mode:=nn
roslaunch ft_bringup bringup.launch mode:=nn
```

当前是启动参数切换，不是运行时热切换。

### 耗时

节点每 100 帧打印：

```text
tradition timing: avg≈18.4 ms p95≈21.1 ms
NN timing:        avg≈26.7 ms p95≈54.3 ms
```

这是 `red_1_3.bag`、无 RViz/rqt、两种模式分开运行、排除 NN 首个预热批次后的结果。
耗时包含预处理、推理、解码、PnP、debug 绘制和发布；完整批次和复现命令见
[docs/timing_measurements.md](docs/timing_measurements.md)。

## 5. 进阶 9：旋转目标和 Aimer

源码：[src/ft_tracker/src/target_node.cpp](src/ft_tracker/src/target_node.cpp)

说明：[src/ft_tracker/README.md](src/ft_tracker/README.md)

新增：

- `/ft/target`：`ft_tracker/Target`；
- `/ft/target/marker`：RViz marker。

状态：

```text
[cx, cy, cz, vx, vy, vz, theta, omega]
```

车体中心和装甲板中心区分：

```text
C = P + R*n
P = C - R*n
```

`R = armor_radius`，默认 0.18 m。

相位每帧回绕到 `(-pi, pi]`，T 后相位：

```text
theta_pred = wrap(theta + omega*T)
```

四个候选面：

```text
theta_pred + k*pi/2, k=0..3
```

Aimer 的验证方法和当前结论见 [docs/aimer_validation.md](docs/aimer_validation.md)；
可用的自动检查脚本是 [tools/validate_aimer.py](tools/validate_aimer.py)。

Aimer 对每个面计算：

```text
visibility      = n·C_pred / |C_pred|
visibility_rate = d(visibility)/dt
score = w_vis*visibility + w_rate*visibility_rate - w_dist*distance
```

输出：

```text
aim_face_id
aim_score
aim_visibility
visibility_rate
rotation_state   # 0 stable, 1 coming, 2 leaving
```

这不是固定面 if，而是 T 后四面评分；详见 [bonus/README.md](bonus/README.md)。

多装甲板关联：

- 每个检测估计 `C_i = P_i + R*n_i`；
- 用车体中心预测做最近邻；
- 换脸时装甲板中心会跳，但车体中心连续；
- 超出 `car_gate_distance` 不更新，继续预测；
- 连续丢失超过 `max_lost_time` 删除并重新分配 ID。

T 后目标位置：

```text
position_rotation_predict = C_pred - R*n_aim
position_linear_predict   = armor_center + velocity*T
```

`linear_error` / `rotation_error` 用于比较两种预测。

RViz 中：

- 蓝球：车体中心；
- 绿球：当前装甲板中心；
- 橙球：T 后预测装甲板；
- 黄箭头：当前 → 预测。

## 6. Bonus：可选 Bad Case 候选记录器

源码：[src/ft_tracker/src/bad_case_recorder.cpp](src/ft_tracker/src/bad_case_recorder.cpp)
启动：[src/ft_tracker/launch/bad_case.launch](src/ft_tracker/launch/bad_case.launch)
参数：[bad_case_params.yaml](src/ft_tracker/config/bad_case_params.yaml)

**它不在 `ft_bringup` 中默认启动。**

```bash
# 先启动正常检测+跟踪
roslaunch ft_bringup bringup.launch
# 另一个终端，可选
roslaunch ft_tracker bad_case.launch
rosbag play --clock -l /root/rosbags/red_4.bag
```

触发条件：

```text
目标曾经存在
+ 连续 trigger_frames 帧 tracking=false
```

记录：

- 触发前 `pre_roll_frames` 帧 `/ft/debug/image`；
- 触发后 `post_roll_frames` 帧；
- `meta.yaml`：stamp、ID、tracking、phase、omega、Aimer 字段等。

输出：

```text
/tmp/ft_bad_cases/<stamp>_id<N>/
├── frame_000_<stamp>.png
├── ...
└── meta.yaml
```

实现约束：

- `cv::imwrite` 在独立 writer 线程，不在图像回调里同步写盘；
- 有界队列和 `max_events` 限制，避免磁盘/内存无限增长；
- 记录的是 **candidate miss**，不宣称等于算法失败；
- 默认不启动，不影响 `/ft/detection`、`/ft/track`、`/ft/target` 的正常输出。

这个工具适合人工复查和后续迭代；如果没有真正基于它调过参数，README 不会写成“已经优化了算法”。

## 7. 传统和 NN 同画面对比

```bash
roslaunch ft_detector compare.launch
rosbag play --clock -r 0.5 -l /root/rosbags/red_1_3.bag
```

话题：

```text
/ft/detection_tradition
/ft/detection_nn
/ft/debug/image_tradition
/ft/debug/image_nn
```

用两个 `rqt_image_view` 看同一 `header.stamp`，或：

```bash
python3 tools/capture_debug.py \
  --topic /ft/debug/image_tradition --stamp <stamp> \
  --output docs/nn_validation/tradition_t.png

python3 tools/capture_debug.py \
  --topic /ft/debug/image_nn --stamp <stamp> \
  --output docs/nn_validation/nn_t.png
```

验收材料目录见 [docs/nn_validation/README.md](docs/nn_validation/README.md)。

## 8. 验证命令

```bash
# 检测
rostopic hz /ft/detection

# 基础跟踪
rostopic hz /ft/track
python3 tools/check_track.py --duration 20

# 旋转目标
rostopic hz /ft/target
python3 tools/check_target.py --duration 20

# marker
rostopic hz /ft/debug/marker
rostopic hz /ft/target/marker
```

`check_target.py` 会打印：

- `has_target/tracking` 比例；
- ID 列表；
- `omega` 范围；
- `aim_face` / `rotation_state`；
- `linear_error` / `rotation_error`；
- marker 数量；
- 非有限值数量。

## 9. 尺寸测量

PDF 要求 `docs/` 下包含尺寸测量。装甲板两套定义和采用值见
[docs/dimension_measurement.md](docs/dimension_measurement.md)：

- 定义一：灯条端点，传统检测使用 W/L；
- 定义二：本体四角，NN PnP 使用 Wb/Hb；
- PDF 实物参考尺寸：大 235×127 mm，小 120×125 mm；
- 当前定义一的 W 使用 120/235 参考值，严格灯条中心距仍需实测校准。

## 10. 节点/话题连接图和时间戳检查

`rqt_graph` 后端导出的图（无显示器环境）：

![NN rqt_graph](docs/rqt_graph_nn.png)

![传统 rqt_graph](docs/rqt_graph_tradition.png)

图中可以看到一条 `ft_bringup` 启动后的链路：

```text
相机图像/相机信息
  → image_receiver 或 nn_image_receiver
  → /ft/detection
  → tracker_node → /ft/track, /ft/debug/marker
  → target_node  → /ft/target, /ft/target/marker
```

在 `red_1_3.bag` 上检查过 298 帧：

```text
/ft/detection header.stamp == /ft/track header.stamp
                              == /ft/target header.stamp
frame_id 全部为 camera_optical_frame
```

即检测、跟踪、目标节点的消息时间戳和坐标系一致，没有各自使用 `ros::Time::now()`。

## 11. 已知限制

- 现有 `red_1_3` / `red_4` 中目标旋转不明显，`omega≈0` 是正常的；真实旋转/换脸 Bag 仍需验证；
- `face_id` 是相对当前面的 0..3，没有全局车体朝向标定；
- `armor_velocity` 暂用中心速度近似；
- 多车场景只锁定与中心预测最近的一辆，没有多车 ID 管理；
- NN 大/小是几何启发式，不是模型输出；
- 编号已解码并画在 debug 图，`/ft/detection` 消息没有增加 `number` 字段，避免破坏 `_with_detection.bag` 的消息 MD5；
- 全图 NN 已够用，ROI 暂不作为基线；如后续加，只能作为可选的 `nn_roi`。

## 12. 目录

```text
src/ft_detection      消息定义
src/ft_detector       传统检测 + 全图 ONNX
src/ft_tracker        基础跟踪 + 旋转目标 + Bad Case 记录器
src/ft_bringup        一键 bringup、RViz、rqt
tools                 检查/截图脚本
docs                  验收指南
bonus                 Aimer 设计、AI 参与和踩坑记录
```

AI 使用和 Bonus 设计说明见 [bonus/README.md](bonus/README.md)，验收材料目录见 [docs/nn_validation/README.md](docs/nn_validation/README.md)。
