# ROS2 标准格式的消息定义
float64 roll
float64 pitch
float64 yaw

float64 qw
float64 qx
float64 qy
float64 qz

float64 angular_velocity_x
float64 angular_velocity_y
float64 angular_velocity_z

float64 linear_acceleration_x
float64 linear_acceleration_y
float64 linear_acceleration_z

float64 bullet_vec

# char 类型改为 uint8（无符号8位整数），可存储 'r'/'b' 等 ASCII 字符
uint8 camp
uint8 shoot_flag

# 标准时间戳/坐标系消息
std_msgs/Header header