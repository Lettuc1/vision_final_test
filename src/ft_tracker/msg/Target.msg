std_msgs/Header header

# 目标 ID；同一辆车换装甲板面时保持不变
uint32 id

# 当前帧是否有观测命中；false 表示纯预测
bool tracking

# 当前是否存在有效目标
bool has_target

# 车体中心（相机系，米）
geometry_msgs/Point car_center
geometry_msgs/Vector3 car_velocity

# 当前可见装甲板中心（相机系，米）
geometry_msgs/Point armor_center
geometry_msgs/Vector3 armor_velocity

# 旋转模型在 T 秒后选出的可见装甲板位置
geometry_msgs/Point position_predict
geometry_msgs/Point position_linear_predict
geometry_msgs/Point position_rotation_predict

# 当前相位、预测相位、车体角速度
float64 phase
float64 phase_predict
float64 omega

# 提前量 T（秒）
float64 lead_time
float64 armor_radius

# 当前面编号 / T 后预测可见面编号（0..3，相对当前面）
int32 face_id
int32 predicted_face_id

# Aimer：T 后选择的面、可见性得分、可见性变化率
int32 aim_face_id
float64 aim_score
float64 aim_visibility
float64 visibility_rate
# 0=稳定，1=coming（越来越正对相机），2=leaving（越来越背对）
int32 rotation_state

# 最近一次预测误差（米）；用于比较平动预测和旋转预测
float64 linear_error
float64 rotation_error
