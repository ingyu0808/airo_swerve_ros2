"""지도 작성: slam_toolbox (online async). bringup(lidar:=true)을 먼저 띄운다.

    ros2 launch airo_swerve_navigation slam.launch.py
    ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map     # 다 돌았으면 저장
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('airo_swerve_navigation')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('slam_params_file', default_value=PathJoinSubstitution([pkg, 'config', 'slam.yaml'])),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox', output='screen',
             parameters=[LaunchConfiguration('slam_params_file')]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'navigation.rviz'])]),
    ])
