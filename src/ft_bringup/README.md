# ft_bringup：一条 launch 跑通检测 + 跟踪 + 可视化

## 启动

```bash
cd ~/vision_final_test
catkin_make
source devel/setup.bash

roslaunch ft_bringup bringup.launch
# 神经网络模式：
# roslaunch ft_bringup bringup.launch mode:=nn
```

另一终端回放：

```bash
rosbag play --clock -l /root/rosbags/red_4.bag
```

这条 launch 会启动：

- `ft_detector/detect.launch`：`/ft/detection`、`/ft/debug/image`、`/ft/debug/mask`、TF；
- `ft_tracker/track.launch`：`/ft/track`、`/ft/debug/marker`；
- RViz：加载 `rviz/bringup.rviz`，Fixed Frame 为 `camera_optical_frame`；
- `rqt_reconfigure`：在线调检测 HSV / 配对等参数。

## 只做无界面测试

如果当前机器没有显示器：

```bash
# 每个新终端都要先 source，否则 rostopic 不认识自定义消息
source /opt/ros/noetic/setup.bash
source /root/vision_final_test/devel/setup.bash

roslaunch ft_bringup bringup.launch rviz:=false rqt:=false
rosbag play --clock -l /root/rosbags/red_4.bag
```

然后检查：

```bash
rostopic hz /ft/detection
rostopic hz /ft/track
rostopic hz /ft/debug/image
rostopic echo -n 1 /ft/debug/marker
```

如果新终端里出现：

```text
Cannot load message class for [ft_detection/DetectionFrame]
Cannot load message class for [ft_tracker/Track]
```

不是节点没数据，而是这个终端没有 source 工作空间。每个新开的
`docker exec` / shell 都要执行上面的两条 `source`；可以用
`rospack find ft_detection` 和 `rosmsg show ft_detection/DetectionFrame`
确认消息包已经找到。

## RViz 应看到

- TF：`camera_optical_frame` 原点附近的机器人/相机坐标轴；
- 远处 `armor_0` / `armor_1`：检测到的装甲板坐标轴；
- `/ft/debug/image`：识别框、ID、大小、坐标轴；
- `/ft/debug/marker`：
  - 绿色球：滤波后的当前位置；
  - 橙色球：提前量后的预测位置；
  - 黄色箭头：当前位置 → 预测位置。

RViz 的 Marker 显示里字段是 **`Marker Topic`**，必须是
`/ft/debug/marker`。如果显示成 `visualization_marker`，说明 RViz 订阅了
默认话题，会看到 `Status: Ok` 但没有任何球。新版 `bringup.rviz` 已修正，
旧 RViz 需要重启或手动改这个字段。

如果 Bag 暂停后 marker 消失，说明还在跑旧版 tracker；当前版本 marker
不再自动过期，轨迹删除时会主动 DELETE。

## 动态调参

`rqt_reconfigure` 打开后选择 `image_receiver_node`，可以实时修改：

- 红/蓝 HSV；
- `min_contour_area`；
- `max_pair_distance` / `max_pair_angle`；
- 其他暴露的配对和斜框阈值。

## 验收视频要覆盖

建议录 2~3 分钟，包含：

1. `roslaunch ft_bringup bringup.launch` 一条命令启动；
2. `rosbag play --clock ...` 回放；
3. RViz 的 TF 坐标轴；
4. `/ft/debug/image` 识别框；
5. `/ft/debug/marker` 绿色/橙色球和黄色箭头；
6. rqt_reconfigure 拖动一个 HSV 或面积参数，画面实时变化。

## 已知限制

- `red_1_3` 没有 Bag 自带 TF，Fixed Frame 用 `camera_optical_frame` 即可；
- 跟踪使用单目标匀速模型；`red_4_with_detection` 中同一帧可能出现两块板，单目标关联在近距离换板时会有速度尖峰；
- 先完成基础链路，旋转模型/`/ft/target` 属于进阶。
