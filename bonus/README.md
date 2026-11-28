# Bonus：动态 Aimer（面向相机的装甲板选择）

## 1. 想做什么

把第 9 项的旋转目标跟踪再往前推一步：

- 不只估计一个“车体中心”；
- 同时预测 T 秒后哪一块装甲板最面向相机；
- 在 `/ft/target` 中明确给出选中的面，而不是永远输出当前看到的板。

目标不是做火控，而是做一个**可解释的装甲板选择器（Aimer）**：

```text
旋转状态 → T 后四个候选面
          → 计算每个面的可见性和 coming/leaving 趋势
          → 评分选一个最值得追踪的面
```

## 2. 为什么

只跟踪一个圆心会有两个问题：

1. 换脸时装甲板中心会跳，但车体中心连续；如果只按装甲板中心关联，ID 容易跳；
2. 当前面朝相机，不代表 T 秒后仍然面朝相机。只算当前面可能选到马上要转走的那块。

所以 Aimer 使用：

- 车体中心 `C`；
- 相位 `theta`；
- 角速度 `omega`；
- T 后相位 `theta_pred = wrap(theta + omega*T)`；
- 四个候选面的法向 `n_k`。

对每个面计算：

```text
visibility = n_k · C_pred / |C_pred|
```

- 接近 `+1`：面朝相机；
- 接近 `0`：侧对；
- 负数：背对。

再用一个小时间步计算：

```text
visibility_rate = (visibility(t+dt) - visibility(t)) / dt
```

- `> 0`：coming，越来越正对相机；
- `< 0`：leaving，越来越背对相机；
- 其他：stable。

评分：

```text
score = w_vis * visibility
      + w_rate * visibility_rate
      - w_dist * distance
```

选分数最高的面，作为 T 后瞄准面。

## 3. 做到哪一步

### 已实现

- `target_node` 中的 `chooseAim()`；
- 车体中心、相位、角速度；
- 四个候选面；
- 可见性、coming/leaving、距离评分；
- `/ft/target` 增加字段：

```text
aim_face_id
aim_score
aim_visibility
visibility_rate
rotation_state   # 0 stable, 1 coming, 2 leaving
```

- `predicted_face_id` 与 `aim_face_id` 一致；
- `position_rotation_predict` 使用选中的面；
- RViz marker 显示车体中心、当前装甲板、预测装甲板；
- 参数在 `target_params.yaml`：

```yaml
aim_visibility_weight: 1.0
aim_rate_weight: 0.15
aim_distance_weight: 0.05
rotation_rate_threshold: 0.05
```

### 已验证

- 编译通过；
- `track.launch` 能启动 `target_node`；
- `/ft/target` 和 `/ft/target/marker` 有数据；
- 合成旋转目标 `theta = 0.7*sin(t)`：
  - `car_center ≈ (0, 0, 3)`；
  - `omega ≈ -0.50 rad/s`；
  - `aim_visibility ≈ 0.81`；
  - `visibility_rate ≈ -0.29`；
  - `rotation_state = 2`（leaving）；
  - 无 NaN。

### 还没完成

- 没有在真实“目标旋转/换脸”的 Bag 上验证 `aim_face_id` 的切换；
- `aim_visibility_weight`、`aim_rate_weight` 还没有用真实数据调参；
- 没有做多车目标管理；
- 没有做开火/云台控制，只做视觉目标选择。

这部分必须如实写，不能把合成测试说成实车验证。

## 4. AI 帮了什么

AI 参与的部分：

- 把“加一个 if”的建议拆成可实现的 Aimer；
- 设计可见性、coming/leaving、距离评分；
- 实现 `target_node` 的旋转状态与 Aimer；
- 增加 `Target.msg` 字段和 `target_params.yaml`；
- 添加 `/ft/target/marker` 和 RViz 显示；
- 写 `tools/check_target.py` 统计脚本；
- 做合成旋转测试并核对输出；
- 整理本文档和 `ft_tracker/README.md`。

AI 没有做的事：

- 没有真实旋转 Bag 的 ground truth；
- 没有声称“已经分析过真实 coming/leaving 数据”；
- 没有做火控闭环；
- 没有证明 Aimer 在实车上一定优于简单 if。

## 5. 踩过的坑

### 坑 1：if 不等于 Aimer

最初的想法是：

```cpp
if (n.dot(C) > 0) choose_this_face;
```

它只能判断当前朝向，不能预测 T 后，也不能区分 coming/leaving。  
后来改成对四个候选面评分，`if` 只作为状态判断的一部分。

### 坑 2：车体中心和装甲板中心混淆

检测输出的是装甲板中心 `P`，不是车体中心 `C`。  
如果直接把 `P` 当 `C`，换脸时中心会跳。

实现里用：

```text
C = P + R*n
P = C - R*n
```

其中 `R = armor_radius`，默认 0.18 m。`R` 不准会直接影响车体中心和预测。

### 坑 3：法向方向

PnP 的本体 +z 轴指向车内。  
如果法向取反，车体中心会跑到装甲板前面，预测面也会选错。

代码里用 `n.dot(P)` 检查方向，必要时翻转。

### 坑 4：角度回绕和角速度

相位必须回绕到 `(-pi, pi]`，否则 `theta + omega*T` 会累积到很大。  
`omega` 也不能直接对 `theta` 差分，否则在 ±pi 附近会产生巨大尖峰；所以用了相位/角速度二维滤波。

### 坑 5：换脸不是简单 if

换脸时当前装甲板中心会跳，但车体中心连续。  
关联必须优先用车体中心，而不是装甲板中心；否则 ID 会随面切换。

### 坑 6：测试 Bag 没有旋转

`red_1_3` 和 `red_4` 里目标基本没有明显旋转：

```text
omega ≈ 0
```

所以 `linear_error ≈ rotation_error` 是正常的，不能拿它证明 Aimer 效果。  
目前只有合成旋转测试，真实旋转 Bag 还需要补。

### 坑 7：消息字段和兼容性

给 `Target.msg` 增加字段后，旧节点必须重新编译并重新 `source`，否则会出现消息类型/MD5 不匹配。  
本次只改 `ft_tracker/Target`，没有改 `ft_detection/Detection`，避免影响 `_with_detection.bag`。

## 6. 结论

这个建议的**可取部分**是：

- 不只算一个圆心；
- 利用旋转状态预测 T 后可见面；
- 用可见性、coming/leaving、距离选择目标。

**不可取的部分**是：

- 只在 README 写“我分析了”，代码里却没有对应量；
- 用一个固定 if 冒充动态 Aimer；
- 把视觉选择说成已经完成火控。

当前实现是真实可运行的 Aimer 雏形，已经进入 `/ft/target` 和 RViz；下一步是用真实旋转/换脸 Bag 验证并调参。
