cmake_minimum_required(VERSION 3.8)
project(rm_msgs)

# 设置 C++ 标准（可选）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找 ROS2 核心依赖
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 查找消息中引用的其他包（如果有）
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
# 如果需要 sensor_msgs，也在这里添加

set(msg_files
  "msg/RmSerial.msg"
  "msg/Armor.msg"
  "msg/ArmorArray.msg"
  "msg/Debug.msg"
  "msg/SentrySerial.msg"
)

# 生成消息接口
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs geometry_msgs   # 如果消息中使用了其他包的类型，在这里列出
)

# 导出运行时依赖
ament_export_dependencies(rosidl_default_runtime)

# 打包
ament_package()