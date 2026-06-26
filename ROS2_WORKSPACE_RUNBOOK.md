# ROS2 仿真导航工作区速查

## 1. 项目定位

这个工作区是一个 ROS2 Humble 机器人导航/建图/感知/仿真工程，面向哨兵机器人仿真与实车导航。核心环境是：

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- Nav2
- slam_toolbox
- Livox MID360 / Livox-SDK2
- small_gicp

当前机器检查结果：正在使用的 WSL 是 Ubuntu 24.04.4，但本项目 README 要求 Ubuntu 22.04 + ROS2 Humble + Gazebo Classic 11。当前 WSL 里也没有 `/opt/ros`，没有发现 `ros2`、`colcon`、`gazebo/gzserver`，所以现在还不能直接编译和启动仿真。

建议不要在 Ubuntu 24.04 里硬装 ROS2 Humble。官方 ROS2 deb 包平台对应关系是：Humble 对 Ubuntu 22.04 Jammy，Jazzy 对 Ubuntu 24.04 Noble。本项目依赖 Humble/Nav2/Gazebo Classic，最稳妥的做法是新建一个 Ubuntu 22.04 WSL 或 Ubuntu 22.04 容器，在里面挂载/克隆本工作区后再跑。

## 2. 目录结构

- `src/rm_simulation`
  仿真世界、机器人 xacro、Gazebo 启动文件。
- `src/rm_nav_bringup`
  Nav2 bringup、slam_toolbox 参数、地图、RViz、行为树。
- `src/rm_navigation`
  改过的 Nav2 插件，包括全局规划、行为恢复、自定义 PID 路径跟随控制器。
- `src/rm_localization`
  FAST_LIO、Point-LIO、ICP/GICP 重定位相关包。
- `src/rm_perception`
  IMU 滤波、点云预处理、点云融合、地面分割、地形分析、点云转 scan。
- `src/rm_decision`
  行为树决策节点。
- `src/rm_driver`
  Livox 驱动相关包。
- `src/rm_serial`
  串口通信，主要用于实车。

## 3. 顶层脚本

所有顶层脚本都会先执行：

```bash
colcon build --symlink-install
```

然后用 `gnome-terminal` 分多个窗口启动 ROS 节点。

### 仿真建图

```bash
bash sim_mapping.sh
```

主要启动：

- `pb_rm_simulation rm_simulation.launch.py world:=RMUC use_sim_time:=true`
- `imu_complementary_filter complementary_filter.launch.py`
- `fast_lio mapping_mid360.launch.py`
- `terrain_analysis terrain_analysis_launch.py`
- `pointcloud_to_laserscan pointcloud_to_laserscan_launch.py`
- `rm_nav_bringup online_async_launch.py`
- `rm_nav_bringup bringup_no_amcl_launch.py`

用途：Gazebo 仿真中跑 FAST_LIO + terrain_analysis + slam_toolbox，生成栅格地图/点云地图。

### 仿真导航

```bash
bash sim_nav.sh
```

主要启动：

- `pb_rm_simulation rm_simulation.launch.py world:=RMUC use_sim_time:=true`
- `imu_complementary_filter complementary_filter.launch.py`
- `fast_lio mapping_mid360.launch.py`
- `linefit_ground_segmentation_ros segmentation.launch.py`
- `transhform_map_to_odom.sh`
- `rm_nav_bringup bringup_launch.py`
- 延迟 15 秒后启动 `rm_decision run.launch.py`

用途：Gazebo 中跑定位、感知、Nav2、行为树决策。

### 实车建图

```bash
bash real_mapping.sh
```

在仿真建图基础上额外启动串口、Livox 驱动、点云处理/融合等实车链路。

### 实车导航

```bash
bash real_nav.sh
```

启动串口、Livox、Point-LIO、ICP、点云处理、Nav2、决策节点等实车导航链路。

## 4. 环境安装顺序

建议在 Ubuntu 22.04 内按这个顺序做：

```bash
sudo apt update
sudo apt install -y locales curl gnupg lsb-release software-properties-common
```

安装 ROS2 Humble Desktop、colcon、rosdep 后：

```bash
sudo rosdep init
rosdep update
```

安装项目依赖：

```bash
cd ~/0glut2
rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
```

README 里额外点名的包：

```bash
sudo apt install -y \
  ros-humble-tf2-eigen \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  libpcl-dev \
  ros-humble-rclpy \
  libeigen3-dev \
  libomp-dev
```

还需要安装：

- `Livox-SDK2`
- `small_gicp`
- Gazebo Classic 11 及 `gazebo_ros`

注意：当前仓库已经把 `src/Livox-SDK2` 和 `src/small_gicp` 放进来了。README 的做法是单独进入它们的 `build` 目录编译并 `sudo make install` 到系统路径。

## 5. 编译

```bash
cd ~/0glut2
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

如果编译失败，优先看：

- 缺哪个 ROS 包：用 `sudo apt install ros-humble-包名`
- 缺 PCL/Eigen/OpenMP：安装系统 dev 包
- 缺 Livox SDK：进入 `src/Livox-SDK2` 编译安装
- 缺 small_gicp：进入 `src/small_gicp` 编译安装
- `merge_cloud_code/package.xml` 里邮箱字符问题：README2 提到过，需要把中文顿号/异常字符修正成普通 `.`

## 6. 仿真世界与初始位姿

仿真入口：

```text
src/rm_simulation/pb_rm_simulation/launch/rm_simulation.launch.py
```

支持的 world 参数：

- `world:=RMUC`
  - 世界文件：`RMUC2025_world/RMUC2025_world.world`
  - 初始位姿：`x=6.95, y=3.9, z=0.06, yaw=1.5708`
- `world:=RMUL`
  - 世界文件：`RMUL2025_world/RMUL2025_world.world`
  - 初始位姿：`x=1.0, y=1.0, z=0.06, yaw=1.5708`

机器人模型：

```text
src/rm_simulation/pb_rm_simulation/urdf/simulation_waking_robot.xacro
```

如果要改出生点，改 `get_world_config()` 里的 `x/y/z/yaw`。

## 7. 地图与 SLAM

建图入口：

```text
src/rm_nav_bringup/launch/online_async_launch.py
src/rm_nav_bringup/config/mapper_params_online_async.yaml
```

关键参数：

- `scan_topic: /scan`
- `odom_frame: odom`
- `map_frame: map`
- `base_frame: base_footprint`
- `mode: mapping`
- `resolution: 0.05`
- `max_laser_range: 20.0`
- `do_loop_closing: true`
- `transform_publish_period: 0.001`

保存栅格地图：

```bash
ros2 run nav2_map_server map_saver_cli -f <YOUR_MAP_NAME>
```

保存 FAST_LIO 点云地图：

```bash
ros2 service call /map_save std_srvs/srv/Trigger
```

FAST_LIO 点云保存参数：

```text
src/rm_localization/FAST_LIO/config/mid360.yaml
```

关注：

- `map_file_path`
- `pcd_save.pcd_save_en`
- `pcd_save.interval`

## 8. Nav2 调参主文件

仿真导航默认使用：

```text
src/rm_nav_bringup/launch/bringup_launch.py
src/rm_nav_bringup/config/nav2_params_332.yaml
src/rm_nav_bringup/map/RMUC.yaml
```

`bringup_no_amcl_launch.py` 注释掉了 localization，因此里面默认的 `RMUC2025.yaml` 暂时不会阻塞；真正带 map_server 的是 `bringup_launch.py`。

### 控制器

文件：

```text
src/rm_nav_bringup/config/nav2_params_332.yaml
```

节点：

```yaml
controller_server:
  FollowPath:
    plugin: "pb_omni_pid_pursuit_controller::OmniPidPursuitController"
```

常调参数：

- `translation_kp/ki/kd`
- `rotation_kp/ki/kd`
- `lookahead_dist`
- `min_lookahead_dist`
- `max_lookahead_dist`
- `lookahead_time`
- `v_linear_min/max`
- `v_angular_min/max`
- `curvature_min/max`
- `reduction_ratio_at_high_curvature`
- `curvature_forward_dist`
- `curvature_backward_dist`

调参方向：

- 跟踪发散或来回抖：先降 `translation_kp`、`rotation_kp`，再看 `kd`
- 转弯切内角/撞边：增大膨胀层或降低高曲率速度，调 `curvature_*`
- 跟踪滞后：适当增大 `translation_kp`，减小过大的 lookahead
- 路径抖动：先看 smoother，再看 planner/costmap

### 局部/全局代价地图

局部代价地图：

- `local_costmap.local_costmap.ros__parameters`
- `global_frame: odom`
- `width: 3`
- `height: 3`
- `resolution: 0.05`
- `topic: /terrain_map`

全局代价地图：

- `global_costmap.global_costmap.ros__parameters`
- `global_frame: map`
- `topic: /terrain_map`
- `obstacle_max_range: 10.0`

常调参数：

- `footprint`
- `inflation_layer.inflation_radius`
- `inflation_layer.cost_scaling_factor`
- `intensity_voxel_layer.min_obstacle_height`
- `intensity_voxel_layer.max_obstacle_height`
- `min_obstacle_intensity`
- `max_obstacle_intensity`
- `obstacle_max_range`
- `obstacle_min_range`

调参方向：

- 总觉得有障碍堵路：看 `/terrain_map` 是否噪点多，再调高度/强度阈值
- 障碍躲得太远：减小 `inflation_radius` 或增大 `cost_scaling_factor`
- 贴边或容易擦碰：增大 footprint 或 `inflation_radius`
- 局部路径太短：增大 local costmap `width/height`

### 全局规划

当前启用：

```yaml
planner_server:
  GridBased:
    plugin: "nav2_theta_star_planner/ThetaStarPlanner"
```

常调参数：

- `how_many_corners`
- `w_euc_cost`
- `w_traversal_cost`
- `w_heuristic_cost`

调参方向：

- 想更贴近最短路：降低 `w_traversal_cost`
- 想更避开高代价区：提高 `w_traversal_cost`
- 拐角太硬：配合 smoother 调整，不只调 planner

### 路径平滑

当前启用：

```yaml
smoother_server:
  SmoothPath:
    plugin: "nav2_smoother::SimpleSmoother"
```

常调参数：

- `w_data`
- `w_smooth`
- `refinement_num`
- `max_its`

文件里还保留了 `ConstrainedSmoother` 和 `SavitzkyGolaySmoother` 的备选配置。

### 恢复行为

当前 backup 插件：

```yaml
backup:
  plugin: "pb_nav2_behaviors/BackUpFreeSpace"
```

常调参数：

- `max_radius`
- `service_name`
- `visualize`

## 9. 感知调参入口

### FAST_LIO

```text
src/rm_localization/FAST_LIO/config/mid360.yaml
```

常调：

- `lid_topic`
- `imu_topic`
- `blind`
- `det_range`
- `extrinsic_est_en`
- `extrinsic_T`
- `extrinsic_R`

### 地面分割

```text
src/rm_perception/linefit_ground_segementation_ros2/linefit_ground_segmentation_ros/launch/segmentation_params.yaml
```

当前输入：

```yaml
input_topic: "/cloud_registered"
```

README2 特别提醒：仿真建图时这里必须是 `/cloud_registered`，否则 slam 建图可能没有 `/map` 输出。

常调：

- `sensor_height`
- `r_min/r_max`
- `max_dist_to_line`
- `min_slope/max_slope`
- `max_fit_error`
- `obstacle_output_topic`
- `ground_output_topic`

### 地形分析

```text
src/rm_perception/terrain_analysis/launch/terrain_analysis.launch
src/rm_perception/terrain_analysis_ext/launch/terrain_analysis_ext.launch
```

常调：

- `scanVoxelSize`
- `decayTime`
- `useSorting`
- `quantileZ`
- `vehicleHeight`
- `minRelZ/maxRelZ`
- `disRatioZ`
- `clearDyObs`
- `noDataObstacle`

`/terrain_map` 是 Nav2 代价地图的关键输入。调避障时，先确认 `/terrain_map` 的点云是否合理，再改 costmap。

### 点云预处理

```text
src/rm_perception/cloud_process/config/cloud_process.yaml
```

常调：

- `x_min/x_max`
- `y_min/y_max`
- `z_min/z_max`
- `barrier_min_z/barrier_max_z`
- `outlier_*`
- `target_frame`
- `lidar_frame`
- `base_frame`

## 10. 建议调参顺序

1. 先让仿真世界和机器人正常起来
   - 跑 `ros2 launch pb_rm_simulation rm_simulation.launch.py world:=RMUC use_sim_time:=true`
   - RViz/Gazebo 中确认 TF、机器人模型、雷达点云。

2. 再验证定位/建图链路
   - FAST_LIO 是否输出 `/Odometry`、`/cloud_registered`
   - `pointcloud_to_laserscan` 是否输出 `/scan`
   - `slam_toolbox` 是否输出 `/map`

3. 再看感知
   - `/segmentation/ground`
   - `/segmentation/obstacle`
   - `/terrain_map`

4. 再看 Nav2
   - map_server 是否加载 `RMUC.yaml`
   - global/local costmap 是否正常
   - planner 是否能出路径
   - controller 是否输出 `/cmd_vel`

5. 最后调控制与决策
   - 先手动给 Nav2 goal
   - 再启动 `rm_decision`
   - 出问题时先关掉决策，单独调导航

## 11. 常用检查命令

```bash
ros2 topic list
ros2 topic hz /Odometry
ros2 topic hz /cloud_registered
ros2 topic hz /scan
ros2 topic echo /cmd_vel --once
ros2 run tf2_tools view_frames
ros2 node list
ros2 lifecycle nodes
```

地图保存：

```bash
ros2 run nav2_map_server map_saver_cli -f src/rm_nav_bringup/map/my_map
ros2 service call /map_save std_srvs/srv/Trigger
```

手动遥控：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

## 12. 当前下一步

当前阻塞点是系统环境：WSL 里缺 ROS2/Gazebo/colcon。下一步应该先安装 Ubuntu 22.04 对应的 ROS2 Humble Desktop 和 Gazebo Classic，然后执行：

```bash
cd ~/0glut2
source /opt/ros/humble/setup.bash
rosdep install -r --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/setup.bash
bash sim_mapping.sh
```

如果 `sim_mapping.sh` 能跑起来，再进入 `sim_nav.sh` 和 Nav2 参数调试。
