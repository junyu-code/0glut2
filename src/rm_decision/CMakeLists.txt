cmake_minimum_required(VERSION 3.8)
project(rm_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)          # 新增
find_package(nav2_msgs REQUIRED)              # 新增
find_package(geometry_msgs REQUIRED)          # 建议新增
find_package(action_msgs REQUIRED)            # 建议新增 (状态定义)
find_package(behaviortree_cpp REQUIRED)
find_package(ament_index_cpp REQUIRED)

# 整合所有 ROS 依赖
set(ros_dependencies
  rclcpp
  rclcpp_action
  nav2_msgs
  geometry_msgs
  action_msgs
  behaviortree_cpp
  ament_index_cpp
)

# 将主程序和节点源文件一起编译为一个可执行文件
add_executable(Pose 
  src/Pose.cpp
  src/main.cpp
  src/custume_types.cpp
)
target_include_directories(Pose PRIVATE include)
ament_target_dependencies(Pose ${ros_dependencies})

# 安装行为树 XML 文件
install(DIRECTORY
  behavior_tree
  DESTINATION share/${PROJECT_NAME}
)

# 安装 launch 和 config（如果有的话）
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# 安装可执行文件
install(TARGETS
  Pose
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()