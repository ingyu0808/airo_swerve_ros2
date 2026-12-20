"""자율 주행: nav2. bringup을 먼저 띄운다 (라이다 /scan 포함).

    ros2 launch airo_swerve_navigation navigation.launch.py map:=$HOME/maps/my_map.yaml   # 저장한 지도 + AMCL
    ros2 launch airo_swerve_navigation navigation.launch.py slam:=true                    # 지도를 만들면서 주행

RViz에서 '2D Pose Estimate'로 처음 위치를 찍고(지도 모드), 'Nav2 Goal'로 목표를 준다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('airo_swerve_navigation')
    nav2 = FindPackageShare('nav2_bringup')
    params = LaunchConfiguration('params_file')
    common = {'params_file': params, 'use_sim_time': 'false', 'autostart': 'true'}.items()

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='', description='지도 yaml (slam:=false일 때)'),
        DeclareLaunchArgument('slam', default_value='false', description='true: 저장한 지도 대신 Cartographer로 지도를 만들며 주행'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([pkg, 'config', 'nav2.yaml'])),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, 'launch', 'localization_launch.py'])),
            launch_arguments=list(common) + [('map', LaunchConfiguration('map'))],
            condition=UnlessCondition(LaunchConfiguration('slam'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([pkg, 'launch', 'slam.launch.py'])),
            launch_arguments={'rviz': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('slam'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([nav2, 'launch', 'navigation_launch.py'])),
            launch_arguments=common),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'navigation.rviz'])]),
    ])
