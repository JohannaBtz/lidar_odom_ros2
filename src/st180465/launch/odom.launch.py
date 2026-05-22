# Key behaviours:
# ros2 launch st###### odom.launch.py            → node only
# ros2 launch st###### odom.launch.py rviz:=true → node + Rviz2
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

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

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen')

    return LaunchDescription([
        rviz_arg,
        odometry_node,
        rviz_node,
    ])

