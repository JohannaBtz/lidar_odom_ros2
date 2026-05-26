# Key behaviours:
# ros2 launch st###### odom.launch.py            → node only
# ros2 launch st###### odom.launch.py rviz:=true → node + Rviz2

import os 

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true',
        description='Launch Rviz2')

    params_file = PathJoinSubstitution([
        FindPackageShare('st180465'), 'config', 'params.yaml'])

    odometry_node = Node(
        package='st180465',
        executable='odometry_node',
        parameters=[params_file],
        output='screen')

    rviz_config = PathJoinSubstitution([
    FindPackageShare('st180465'), 'config', 'odometry.rviz'])

    clean_ld_path = ':'.join(
        p for p in os.environ.get('LD_LIBRARY_PATH', '').split(':')
        if '/snap/' not in p
    )

    rviz_node = ExecuteProcess(
        cmd=[
            PathJoinSubstitution([FindPackageShare('st180465'), '..', '..', 'lib', 'st180465', 'rviz2_clean.sh']),
            '-d', rviz_config
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen'
    )

    return LaunchDescription([
        rviz_arg,
        odometry_node,
        rviz_node,
    ])

