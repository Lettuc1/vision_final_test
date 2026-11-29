# Aimer 真实旋转 / 换脸验证

## 结论先说

当前提供的 `red_1_3`、`red_4`、`blue_1`、`blue_guard` 都**没有足够的真实换脸过程**：

- `omega` 很小；
- `aim_face_id` 基本一直是 0；
- 目标在画面里移动，但主要露出的仍是同一块装甲板。

所以目前只能用合成旋转做回归测试，**不能声称完成了真实旋转换脸验证**。
需要重新录一段目标明显转向的 Bag。

## 如何录一段真实旋转 Bag

终端 1：

```bash
roslaunch ft_detector detect.launch mode:=tradition
```

终端 2：

```bash
roslaunch ft_tracker track.launch
```

终端 3：

```bash
rosbag record -O /tmp/aimer_real.bag \
  /hk_camera/image_raw/compressed \
  /hk_camera/camera_info \
  /ft/detection \
  /ft/target \
  /ft/target/marker \
  /ft/debug/image
```

让目标在相机前明显转向，直到看到：

- 当前面转走；
- 另一块装甲板转进来；
- 最好有 coming 和 leaving 两个阶段。

停止录制后，回放：

```bash
roslaunch ft_tracker track.launch
rosbag play --clock -r 0.3 -l /tmp/aimer_real.bag
```

## 采集 CSV 并自动检查

```bash
python3 tools/check_target.py --duration 30 --csv /tmp/aimer_real.csv
python3 tools/validate_aimer.py --csv /tmp/aimer_real.csv
```

`check_target.py` 采集 `/ft/target`；`validate_aimer.py` 检查：

- `omega` 是否有明显转动；
- `aim_face_id` 是否发生切换；
- 切换时 `id` 是否保持不变；
- `rotation_state` 是否出现 coming/leaving；
- 是否有 NaN；
- `linear_error` / `rotation_error` 的平均值。

## 人工确认

自动检查只能说明状态变化，不能证明选中了正确的可见面。还要用：

```bash
rosrun rqt_image_view rqt_image_view /ft/debug/image
```

和 RViz 的 `/ft/target/marker` 对照：

- 蓝色：车体中心；
- 绿色：当前装甲板；
- 橙色：T 后预测装甲板；
- 黄色：当前 → 预测。

看到换脸时，记录：

```text
stamp
target id
aim_face_id
aim_visibility
visibility_rate
rotation_state
```

## 合成测试

已用合成旋转目标验证过代码链路：

```text
theta = 0.7*sin(t)
car_center ≈ (0, 0, 3)
omega ≈ -0.50 rad/s
aim_visibility ≈ 0.81
visibility_rate ≈ -0.29
rotation_state = 2 (leaving)
```

但这只能说明算法链路工作，**不是真实 Bag 验证**。

## 验收判据

```text
[ ] 真实 Bag 中 max|omega| > 0.1 rad/s
[ ] aim_face_id 至少切换一次
[ ] 切换时 target id 不变
[ ] rotation_state 出现 1 或 2
[ ] 无非有限值
[ ] 人工对照：选中的面在图像中确实更面向相机
```
