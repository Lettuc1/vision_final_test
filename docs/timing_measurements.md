# 平均 / P95 单帧处理耗时记录

## 测试条件

- 机器：当前工作环境，单机 CPU；
- Bag：`/root/rosbags/red_1_3.bag`；
- 播放：`rosbag play --clock -r 1`；
- 关闭 RViz / rqt，只运行检测节点；
- 传统与 NN **分开运行**，没有同时启动两个检测器；
- 每组是节点内部每 100 帧打印一次的 `n=100` 批次；
- 统计口径：**整个图像回调**，包含预处理、推理、解码、PnP、debug 绘制和发布。

## 主结果（干净环境）

| 模式 | 平均单帧 | P95（批次平均） |
|---|---:|---:|
| 传统 HSV | **17.27 ms** | **19.80 ms** |
| 全图 NN，总回调 | **19.26 ms** | **28.11 ms** |
| 全图 NN，其中 `nn_->detect()` | **15.90 ms** | **24.96 ms** |

说明：

- 传统：4 个 100 帧批次，avg 16.15~18.41 ms，p95 19.46~20.31 ms；
- NN：4 个 100 帧批次，total avg 18.70~19.57 ms，p95 25.80~30.24 ms；
- NN 的 `detect()` 包含 letterbox 预处理、ONNX Runtime 推理和输出解码；
- `detect()` 约占 NN 总回调的 **82%**，其余约 3.4 ms 是 PnP、debug 绘制和发布；
- 因此 **NN 模式的主要增量/瓶颈在 `nn_->detect()`，即 CPU 上的 ONNX Runtime 推理和预处理**，不是 PnP 或消息发布；
- P95 比 avg 高，主要是 CPU 调度、图像解码和 debug 绘制的尾延迟；传统模式同样存在但幅度小。

## 早期重复测量

在系统有其他 ROS 进程/负载时，曾得到：

```text
传统：avg≈18.4 ms, p95≈21.1 ms
NN：  avg≈26.7 ms, p95≈54.3 ms
```

这个结果说明：**耗时受同机 CPU 负载影响明显**。提交时应写清测试环境，
不要把某个单次数值当成固定性能承诺；PDF 也没有固定 CPU 耗时门槛。

## 原始干净批次

### 传统

```text
16.15 / 19.46
16.92 / 20.31
17.58 / 19.49
18.41 / 19.92
```

### NN

```text
total 19.37 / 25.80, detect 16.05 / 23.04
total 18.70 / 27.29, detect 15.41 / 23.80
total 19.57 / 29.10, detect 16.24 / 26.00
total 19.39 / 30.24, detect 15.91 / 26.98
```

格式：`avg / p95`，单位 ms。

## 怎么复现

```bash
cd ~/vision_final_test
source devel/setup.bash

# 传统
roslaunch ft_detector detect.launch mode:=tradition
# 另一终端
rosbag play --clock -r 1 /root/rosbags/red_1_3.bag

grep "tradition timing" ~/.ros/log/latest/rosout.log

# NN
roslaunch ft_detector detect.launch mode:=nn
rosbag play --clock -r 1 /root/rosbags/red_1_3.bag

grep "NN timing" ~/.ros/log/latest/rosout.log
```

不要同时跑传统和 NN 来测耗时；两个节点会争 CPU，结果不能代表单模式性能。

## 提交表述建议

```text
在无 RViz/rqt 的同机环境中，red_1_3.bag 以 1.0x 回放：
传统模式平均单帧约 17.3 ms，批次 P95 平均约 19.8 ms；
全图 ONNX 模式平均单帧约 19.3 ms，批次 P95 平均约 28.1 ms。
其中 NN 的 detect()（预处理+推理+解码）平均约 15.9 ms、P95 约 25.0 ms，
约占总回调 82%；瓶颈在 CPU ONNX Runtime 推理/预处理，而不是 PnP。
```
