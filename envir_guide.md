项目环境:
    系统-Ubuntu22.04-ROS2 Humble
    拟真-Gazebo Classic 11.10.2

获取仓库:
    git clone https://github.com/yuzhuohao111/hx_Sentry_2025.git

依赖安装:
    cd ~/hx_Sentry_2025
    mkdir src    
    mv * src/ 

[src/rm_perception/merge_cloud_code/package.xml中邮箱的'。'修改为'.']
    rosdep install -r --from-paths src --ignore-src --rosdistro humble -y

[在一些包的xml文件中，依赖错误的使用了ros1中的名字导致上条命令下载失败，请至少运行下列命令]
    sudo apt update
    sudo apt install ros-humble-tf2-eigen
    sudo apt install ros-humble-pcl-ros
    sudo apt install ros-humble-pcl-conversions
    sudo apt install libpcl-dev
    sudo apt install ros-humble-rclpy


    #安装Livox-SDK2库到系统的默认路径 /usr/local下
    cd ~/hx_Sentry_2025/src
    git clone https://github.com/Livox-SDK/Livox-SDK2.git
    cd ./Livox-SDK2/
    mkdir build
    cd build
    cmake .. && make -j
    sudo make install

    #安装small_gicp到系统目录
    cd ~/hx_Sentry_2025/src
    git clone https://github.com/koide3/small_gicp.git
    cd ~/hx_Sentry_2025/src/small_gicp
    sudo apt-get install libeigen3-dev libomp-dev
    mkdir build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j
    sudo make install

[在src/rm_localization/small_gicp_relocalization/launch/small_gicp_relocalization_launch.py中想要使用src/rm_nav_bringup/pcd中的点云,然而我们并没有使用该定位算法而是使用了nav2里的map_server,它需要2Dmap，可以仅仅创建空pcd文件夹来避免报错]

编译:
    colcon build --symlink-install
    source install/setup.bash

启动仿真：
    bash sim_mapping.sh
    bash sim_nav.sh

    点云地图:ros2 service call /map_save std_srvs/srv/Trigger
    保存栅格地图：ros2 run nav2_map_server map_saver_cli -f <YOUR_MAP_NAME>

注意:
    1.在src/rm_perception/linefit_ground_segementation_ros2/linefit_ground_segmentation_ros/launch/segmentation_params.yaml中必须设置input_topic:为/cloud_registered，否则无法进行slam建图，这也导致map话题没有输出
    2.保存点云 pcd 文件需先在src/rm_localization/fast_lio/config/mid360.yaml中设置pcd_save_en为 true，并设置 .pcd 文件的路径