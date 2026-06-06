#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """
    launch内容描述函数,由ros2 launch扫描调用
    启动rm_identify包中的identify节点
    """
    
    # 创建identify节点
    identify_node = Node(
        package='rm_serial',
        executable='serial',
        name='serial',
        respawn=True,
        respawn_delay=1.0,
        output='screen',  # 在ROS2中推荐使用'screen'而不是'log'
        # 如果需要添加参数，可以使用parameters参数
        # parameters=[{'param_name': 'param_value'}]
    )
    
    # 创建LaunchDescription对象
    launch_description = LaunchDescription([
        identify_node
    ])
    
    return launch_description