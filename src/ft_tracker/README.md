# ft_tracker：单目标匀速平移跟踪 + 提前量

本包对应考核基础部分第 6 项：**单目标平移跟踪 + 提前量**。
已完成滤波、锁定、丢检预测、轨迹删除，以及 `position_predict` 和 RViz marker。

## 输入输出

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/ft/detection` | `ft_detection/DetectionFrame` | 检测节点输出 |
| 发布 | `/ft/track` | `ft_tracker/Track` | 单目标跟踪结果 |

`Track.msg`：

```text
std_msgs/Header header
uint32 id
bool tracking
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
geometry_msgs/Point position_predict
float64 lead_time
```

- `header.stamp` 直接使用输入检测帧的时间戳，不使用 `ros::Time::now()`；
- `header.frame_id` 使用输入检测帧的相机 frame；
- `position` 是相机系下的滤波位置，单位米；
- `velocity` 是相机系下的滤波速度，单位 m/s；
- `tracking=true` 表示当前帧有观测命中；`tracking=false` 表示纯预测；
- `position_predict = position + velocity * lead_time`，单位米；
- `lead_time` 来自 YAML，默认 0.1 s。

## 滤波模型

状态：

```text
x = [x, y, z, vx, vy, vz]^T
z = [x, y, z]^T
```

使用 OpenCV `cv::KalmanFilter` 的匀速模型：

```text
A = [ I   dt*I ]
    [ 0    I   ]

H = [ I  0 ]
```

`dt` 由两帧 `header.stamp` 相减得到，并夹在 `min_dt ~ max_dt` 之间，避免回放暂停或时间跳变把滤波器推飞。

过程噪声使用白加速度模型，每个轴：

```text
Qpp = dt^4/4 * q_accel^2
Qpv = dt^3/2 * q_accel^2
Qvv = dt^2   * q_accel^2
```

观测噪声 `R = r_position * I`。

参数取值理由：

- `q_accel = 4.0 m/s²`：按机器人短时间内可出现的最大加速度量级取，
  让滤波器在目标变速时还能跟上；
- `r_position = 0.0025 m²`：约等于 PnP 位置标准差 5 cm；
- `gate_distance = 0.5 m`：PDF 建议先给 0.3~0.5 m；100 Hz 数据下目标一帧
  位移很小，0.5 m 主要给深度/角点噪声留余量，同时避免一开始就锁错板；
- `max_innovation = 0.5 m`：第一版单帧 innovation 上限。严格调到 0.2 m 时，
  `red_4_with_detection` 的 tracking 比例会降到 70% 左右并频繁重捕获，
  所以当前和 gate 保持一致，优先保证轨迹维持；如果实车检测框很稳，可以
  下调到 0.2~0.3 m 抑制跳变。

提前量按匀速模型外推：

```text
position_predict = position + velocity * lead_time
```

同时向 `/ft/debug/marker` 发布：

- 绿色球：当前位置（滤波后的装甲板中心）；
- 橙色球：提前量后的预测位置；
- 黄色箭头：当前位置 → 预测位置，方便在 RViz 里看出“往前一截”。

marker 生命周期设为 0（不自动过期），这样 `rosbag play` 暂停后还能截图；
轨迹超过 `max_lost_time` 删除时会主动发送 DELETE，把旧 marker 清掉。

## 锁定和丢检

1. 没有轨迹时，选当前帧中 `confidence` 最高的检测，初始化轨迹；
2. 已有轨迹时，只和**预测位置附近** `gate_distance` 内的检测关联，保持单目标锁定；
3. 关联不到：
   - 继续 `predict`，发布 `tracking=false`；
   - 连续丢失超过 `max_lost_time` 后删除轨迹；
   - 之后出现的检测重新初始化，分配新的 `id`；
4. 关联门限先取 0.5 m，后续可根据帧率和目标速度调整。

当前不要求跨装甲板换面保持同一车体 ID，也不估计车体旋转，符合基础部分要求。

## 参数

全部在 `config/tracker_params.yaml`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `detection_topic` | `/ft/detection` | 检测输入 |
| `track_topic` | `/ft/track` | 跟踪输出 |
| `queue_size` | 50 | 订阅队列 |
| `gate_distance` | 0.5 m | 数据关联门限 |
| `max_lost_time` | 0.5 s | 连续丢失删除时间 |
| `q_accel` | 4.0 m/s² | 过程噪声加速度谱密度 |
| `r_position` | 0.0025 m² | 观测噪声方差（约 5 cm 标准差） |
| `initial_position_var` | 0.1 | 初始位置方差 |
| `initial_velocity_var` | 1.0 | 初始速度方差 |
| `min_dt` / `max_dt` | 0.001 / 0.5 s | dt 夹紧范围 |
| `lead_time` | 0.1 s | 提前量 T |
| `marker_topic` | `/ft/debug/marker` | 当前/预测位置 marker |

## 运行

只启动跟踪节点：

```bash
cd ~/vision_final_test
catkin_make
source devel/setup.bash

roslaunch ft_tracker track.launch
```

用带检测结果的 Bag 单独验证跟踪（推荐先这样，和检测解耦）：

```bash
rosbag play --clock -l /root/rosbags/red_4_with_detection.bag
rostopic echo /ft/track
```

接自己的检测：

```bash
roslaunch ft_detector detect.launch
roslaunch ft_tracker track.launch
rosbag play --clock -l /root/rosbags/red_4.bag
```

## 如何确认效果

现在可以直接看 `/ft/track` 的 `position_predict` 和 `/ft/debug/marker`。

### 1. 看话题有没有连续输出

```bash
rostopic hz /ft/track
rostopic echo -n 1 /ft/track
rostopic echo -n 1 /ft/debug/marker
```

重点看：

- `header.stamp` 是否等于对应检测帧的图像时间戳；
- `tracking` 是否在正常情况下为 `true`；
- `id` 是否只在长时间丢检后变化；
- `position_predict` 是否约等于 `position + velocity * lead_time`；
- marker 的 frame/stamp 是否与检测一致，绿色当前位置、橙色预测位置和黄色箭头是否可见。

### 2. 看位置/速度曲线

```bash
rqt_plot /ft/track/position/x:y:z /ft/track/velocity/x:y:z
```

曲线应该连续；检测短暂丢失时位置继续按匀速模型外推，而不是跳变或断线。

### 3. 用统计脚本做一次量化检查

```bash
# 终端 1：跟踪节点
roslaunch ft_tracker track.launch

# 终端 2：统计脚本，记录 25 秒
python3 tools/check_track.py --duration 25

# 终端 3：回放带检测结果的 Bag
rosbag play --clock -r 1 /root/rosbags/red_4_with_detection.bag
```

脚本会输出：

- `/ft/track` 帧数；
- `tracking=true/false` 比例；
- 轨迹 ID 列表和 ID 切换次数；
- 最长纯预测时长（应不超过 `max_lost_time`）；
- 位置步进速度、滤波速度的 p50/p95/max；
- `position_predict` 与 `position + velocity * lead_time` 的最大误差；
- marker 消息数量；
- NaN/Inf 数量。

建议的判据：

- 有检测时 `tracking=true` 比例尽量 >90%；
- 最长纯预测不超过 `0.5 s`；
- `non-finite samples = 0`；
- ID 切换只发生在长时间丢检后，不应逐帧跳；
- 速度和位置步进不应出现明显不符合实车运动的尖峰；
- 提前量误差应接近 0。

也可以把结果导出：

```bash
python3 tools/check_track.py --duration 25 --csv /tmp/track.csv
```

### 4. 遮挡/丢检测测试

回放带检测的 Bag 时，如果某段 `/ft/detection` 的 `detections[]` 为空：

- 跟踪节点应继续发布 `tracking=false`；
- 位置继续按匀速模型外推；
- 空检测持续超过 `0.5 s` 后轨迹删除；
- 再出现目标时分配新 ID。

注意：如果直接把检测节点停掉，`/ft/track` 没有新的输入帧，跟踪节点不会自己产生新消息；应使用带空检测帧的 Bag 来验证。

### 5. RViz 看 marker

```bash
rviz
```

- Fixed Frame 设为相机 frame（如 `camera_optical_frame`）；
- 添加 Marker 显示，话题 `/ft/debug/marker`；
- 绿色球是滤波后的当前位置，橙色球是提前量后的预测位置；
- Bag 回放时两个球应随目标移动，预测球在运动方向前方一小段。

## 当前验证结果

用 `red_4_with_detection.bag` 验证（约 20 s）：

```text
track messages       : 2470
tracking true/false  : 2281 / 189 (92.3% true)
track ids            : [1, 2, 3, 4]
id switches          : 3（均发生在长时间丢检后）
max lost duration    : 0.495 s
lead prediction error: max=0.000000 m
marker messages      : 7410（每个轨迹帧 3 个 marker）
non-finite samples   : 0
```

同时观察到：

```text
position step speed  : p95=6.21, max=29.05 m/s
filter velocity      : p95=3.44, max=11.40 m/s
```

这不是滤波器自身发散。`red_4_with_detection` 里同一帧经常同时给出两块板
（深度约 3.8 m 和 5 m 附近），且帧内 ID 按左右重排；目标在两块板之间切换时
会产生较大的位置步进。严格限制 innovation 会明显降低轨迹维持率，所以当前
优先保证“不频繁重捕获”；下一步可以通过外观尺寸/板号一致性再做关联，而不是
单纯收紧 Q/R。

## 下一步

1. 录 2~3 分钟演示视频，覆盖一条 launch、TF、`/ft/debug/image`、预测 marker 和动态调参；
2. 进阶部分再考虑神经网络和旋转模型。

# 旋转模型目标跟踪（PDF 第 9 项）

新增 `target_node`，与基础 `tracker_node` 并行运行，专门发布 `/ft/target`。

## 输入输出

| 方向 | 话题 | 类型 |
|---|---|---|
| 订阅 | `/ft/detection` | `ft_detection/DetectionFrame` |
| 发布 | `/ft/target` | `ft_tracker/Target` |
| 发布 | `/ft/target/marker` | `visualization_msgs/Marker` |

`Target.msg` 包含：

- `car_center` / `car_velocity`：车体中心与速度；
- `armor_center` / `armor_velocity`：当前可见装甲板中心和近似速度；
- `phase` / `phase_predict` / `omega`：旋转相位和角速度；
- `position_linear_predict`：旧的 `armor_center + velocity*T`；
- `position_rotation_predict`：旋转模型在 T 后选出的可见装甲板位置；
- `position_predict`：旋转预测（主输出）；
- `face_id` / `predicted_face_id`：当前面和预测可见面；
- `linear_error` / `rotation_error`：上一帧两种预测对当前观测的误差；
- `lead_time` / `armor_radius`。

## 车体中心和装甲板中心

检测给出的是装甲板中心 `P`，PnP 的本体 +z 轴给出板法向 `n`。假设车体中心在板后方半径 R：

```text
C = P + R*n
P = C - R*n
```

`armor_radius` 默认 0.18 m。这样 `/ft/target` 的 `car_center` 是车体中心，不是装甲板中心。

## 旋转状态和预测

状态：

```text
[cx, cy, cz, vx, vy, vz, theta, omega]
```

- 车体中心用 6 维匀速 Kalman；
- `theta` 用 2 维相位/角速度滤波；
- `theta` 每帧回绕到 `(-pi, pi]`；
- `dt` 来自两帧 `header.stamp`，夹在 `min_dt ~ max_dt`；
- `C_pred = C + v*T`；
- `theta_pred = wrap(theta + omega*T)`；
- 四个候选面为 `theta_pred + k*pi/2`；
- 选 `n·C_pred` 最大的面作为 T 后可见面；
- 预测装甲板中心 `P_pred = C_pred - R*n_face`。

## 多装甲板关联

已有目标时，对每个检测计算：

```text
C_i = P_i + R*n_i
```

用车体中心预测位置做最近邻关联：

- 同一辆车的不同装甲板会得到相近的 `C_i`；
- 换面时装甲板位置跳变，但车体中心连续，所以轨迹 ID 保持不变；
- 超过 `car_gate_distance` / `max_innovation` 不更新，继续预测；
- 连续丢失超过 `max_lost_time` 才删除并重新分配 ID。

## 遮挡和丢检

没有关联观测时：

- `tracking=false`；
- `has_target=true`；
- 发布 KF 预测的车体中心和旋转预测；
- marker 保持显示；
- 超过 `max_lost_time` 后删除目标，发 `has_target=false` 和 DELETE marker。

## Aimer：动态选择面向相机的装甲板

`target_node` 里有一个实际的 `Aimer`，不是只做单个圆心：

1. 由 `theta_pred = wrap(theta + omega*T)` 得到 T 后四个候选面；
2. 每个面法向 `n_k` 指向车内，`n_k·C_pred/|C_pred|` 是它与相机方向的可见性：
   - 接近 `+1`：面朝相机；
   - 接近 `0`：侧对；
   - 负数：背对；
3. 用一个小时间步计算 `visibility_rate`；
   - `> 0`：coming，越来越正对相机；
   - `< 0`：leaving，越来越背对相机；
4. 评分：

```text
score = w_vis * visibility
      + w_rate * visibility_rate
      - w_dist * distance
```

5. 选分数最高的面作为 T 后瞄准面；
6. 发布：

```text
aim_face_id
aim_score
aim_visibility
visibility_rate
rotation_state   # 0 stable, 1 coming, 2 leaving
```

这不是“固定打当前面”的 if，而是同时考虑可见性、旋转趋势和距离的评分器。
`predicted_face_id` 与 `aim_face_id` 当前一致。

相关参数：

```yaml
aim_visibility_weight: 1.0
aim_rate_weight: 0.15
aim_distance_weight: 0.05
rotation_rate_threshold: 0.05
```

## RViz

`/ft/target/marker`：

- 蓝色球：车体中心；
- 绿色球：当前装甲板中心；
- 橙色球：T 后旋转预测的可见装甲板；
- 黄色箭头：当前 → 预测。

RViz 配置 [bringup.rviz](../ft_bringup/rviz/bringup.rviz) 已加入 `Target Marker`。

## 参数

在 `config/target_params.yaml`：

```text
armor_radius 0.18
car_gate_distance 0.8
max_innovation 0.8
max_lost_time 0.7
lead_time 0.1
q_phase / r_phase / max_omega
```

## 运行

`track.launch` 会同时启动基础 tracker 和 target：

```bash
roslaunch ft_tracker track.launch
rosbag play --clock -l /root/rosbags/red_1&3_with_detection.bag
```

检查：

```bash
rostopic hz /ft/target
rostopic echo -n 1 /ft/target
rostopic hz /ft/target/marker
```

## 统计检查

```bash
roslaunch ft_tracker track.launch
python3 tools/check_target.py --duration 20 --csv /tmp/target.csv
rosbag play --clock -r 1 /root/rosbags/red_4_with_detection.bag
```

重点看：

- `has_target/tracking` 比例；
- `ids` 是否只在长时间丢检后变化；
- `omega` 是否落在合理范围；
- `linear_error` 与 `rotation_error` 的相对大小；
- marker 是否有输出；
- `non-finite samples = 0`。

## Aimer 验证

当前提供的 Bag 没有足够真实的换脸过程，不能宣称已完成真实旋转验证。
用 `tools/check_target.py --csv` 采集状态后，运行：

```bash
python3 tools/validate_aimer.py --csv /tmp/target.csv
```

完整录制和验收流程见 [docs/aimer_validation.md](../docs/aimer_validation.md)。

## 当前限制

- `face_id` 以当前可见面为 0，`predicted_face_id` 是相对当前面的 0..3；没有全局车体朝向标定；
- `armor_velocity` 暂用中心速度近似；
- 多车场景只锁定与中心预测最近的一辆，没有做多车 ID 管理；
- 旋转效果需要目标真正旋转的 Bag 才能看出来；静态 Bag 上 `omega≈0` 是正常的。


# 可选 Bad Case 候选记录器

```bash
roslaunch ft_tracker bad_case.launch
```

它不在 `ft_bringup` 中默认启动。连续 `trigger_frames` 帧 `tracking=false` 后，
保存触发前后 `/ft/debug/image` 和 `meta.yaml` 到 `/tmp/ft_bad_cases`。

实现要点：

- `cv::imwrite` 在独立 writer 线程执行；
- 有界队列、`max_events` 限制；
- 记录的是 candidate miss，不是 ground truth failure；
- 默认不影响检测/跟踪输出；
- 只有真正基于记录结果调参，README 才写“用于优化算法”。

参数见 `config/bad_case_params.yaml`。
