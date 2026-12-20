"""지도 작성: Cartographer 2D (라이다 /scan + 바퀴 /odom). bringup을 먼저 띄운다.

    ros2 launch airo_swerve_navigation slam.launch.py
    ros2 run teleop_twist_keyboard teleop_twist_keyboard           # 천천히 한 바퀴 돈다
    ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map        # 다 돌았으면 저장 (pgm + yaml)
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
        DeclareLaunchArgument('configuration_basename', default_value='cartographer_2d.lua'),
        DeclareLaunchArgument('resolution', default_value='0.05', description='/map 해상도 [m]'),
        Node(package='cartographer_ros', executable='cartographer_node', name='cartographer_node', output='screen',
             parameters=[{'use_sim_time': False}],
             arguments=['-configuration_directory', PathJoinSubstitution([pkg, 'config']),
                        '-configuration_basename', LaunchConfiguration('configuration_basename')]),
        Node(package='cartographer_ros', executable='cartographer_occupancy_grid_node',
             name='cartographer_occupancy_grid_node', output='screen',
             parameters=[{'use_sim_time': False}],
             arguments=['-resolution', LaunchConfiguration('resolution'), '-publish_period_sec', '1.0']),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'navigation.rviz'])]),
    ])
