import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('rm_decision')   # 包名是 rm_decision

    # 声明参数文件路径
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share, 'config', 'node_params.yaml'),
        description='Path to params file'
    )

    # 启动决策节点（可执行文件名为 Pose）
    tree_exec_node = Node(
        package='rm_decision',
        executable='Pose',          # 注意：这里是普通字符串，不是 LaunchConfiguration
        name='tree_exec',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],   # 从参数文件加载所有参数
        # 如果需要在命令行额外覆盖 tree_xml_file，可以这样：
        # arguments=['--ros-args', '-p', 'tree_xml_file:=/path/to/your/tree.xml']
    )

    return LaunchDescription([
        params_file_arg,
        tree_exec_node,
    ])