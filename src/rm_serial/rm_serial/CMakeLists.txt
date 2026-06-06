cmake_minimum_required(VERSION 3.8)
project(rm_serial)

# 设置C++标准
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wno-pedantic -Wno-unused-parameter)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找ROS 2包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 查找Eigen3
find_package(Eigen3 REQUIRED)

# 包含目录设置 - 必须在 add_executable 之前
include_directories(
  include
  ${Eigen3_INCLUDE_DIRS}
)

# 添加可执行文件
add_executable(serial src/serial.cpp)
add_executable(serial_1 src/serial_1.cpp)

# 设置目标依赖 - 这会自动处理包含目录
ament_target_dependencies(serial
  rclcpp
  std_msgs
  rm_msgs
  geometry_msgs
  sensor_msgs
  tf2_geometry_msgs
)

ament_target_dependencies(serial_1
  rclcpp
  std_msgs
  rm_msgs
  geometry_msgs
  sensor_msgs
  tf2_geometry_msgs
)

# 链接Eigen3库
target_link_libraries(serial Eigen3::Eigen)

# 安装可执行文件
install(TARGETS 
  serial
  serial_1
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY 
    launch   # 确保这一行存在
    # ... 其他文件夹如 config、maps 等
  DESTINATION share/${PROJECT_NAME}
)

# 导出依赖项
ament_export_dependencies(
  rclcpp 
  std_msgs 
  rm_msgs
  geometry_msgs
  sensor_msgs
  tf2_geometry_msgs
)

# 最终打包
ament_package()