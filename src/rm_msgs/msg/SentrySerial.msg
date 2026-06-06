# 哨兵信息消息（ROS2 标准格式）
float32 our_sentry_hp
float32 enemy_sentry_hp

float32 our_base_hp
float32 enemy_base_hp

float32 our_outpost_hp
float32 enemy_outpost_hp

int32 residual_ammunition

bool supply_occupied      # 原 Supply_Occupyed（修正拼写：occupied）
bool holder_flag
float32 holder_point_x
float32 holder_point_y

bool rm_start
bool our_sentry_life

# ROS2 中推荐使用 string 表示单个字符，或使用 uint8（无符号8位整数）
# 如果用 uint8 存储 'r'/'b'，需在代码中转换
uint8 camp    # 或使用 string camp，但 string 开销更大