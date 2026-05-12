import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'perception_3d'
    pkg_share_dir = get_package_share_directory(pkg_name)

    params_file = LaunchConfiguration('params_file')
    namespace = LaunchConfiguration('namespace')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_share_dir, 'config', 'params.yaml')
    )

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value=''
    )

    perception_3d_node = Node(
        package=pkg_name,
        executable='perception_3d_node',
        name='perception_3d',
        namespace=namespace,
        output='screen',
        parameters=[params_file]
    )

    return LaunchDescription([
        declare_params_file_cmd,
        declare_namespace_cmd,
        perception_3d_node
    ])
