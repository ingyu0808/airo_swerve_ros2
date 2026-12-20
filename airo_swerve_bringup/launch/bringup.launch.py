"""AIRO swerve bringup: /cmd_vel(Twist)로 움직이고 /odom, odom→base_link TF, /joint_states를 낸다.

라이다(RPLIDAR A2M12, sllidar_ros2)도 같이 켜져 /scan을 낸다. 끄려면 lidar:=false.
모두 정상으로 뜨면 터미널에 초록 AIRO READY, 문제가 있으면 빨간 ERROR와 원인이 나온다 (bringup_monitor).

    ros2 launch airo_swerve_bringup bringup.launch.py                          # 실물 (CAN + RS485 + 라이다)
    ros2 launch airo_swerve_bringup bringup.launch.py rviz:=true               # 실물 + RViz
    ros2 launch airo_swerve_bringup bringup.launch.py use_mock_hardware:=true rviz:=true  # 모터 없이 확인
    ros2 launch airo_swerve_bringup bringup.launch.py lidar:=false             # 라이다 없이

키보드 조종 (다른 터미널):  ros2 run teleop_twist_keyboard teleop_twist_keyboard   (Shift+키 = 옆 이동)
"""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 라이다 드라이버 노드 이름. lidar.yaml의 최상위 키와 같아야 파라미터가 들어간다 (테스트가 확인)
LIDAR_NODE = 'sllidar_node'


def _setup(context):
    mock = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    controllers_file = LaunchConfiguration('controllers_file').perform(context)

    urdf = xacro.process_file(
        os.path.join(get_package_share_directory('airo_swerve_description'), 'urdf', 'airo_swerve.urdf.xacro'),
        mappings={'hardware': 'mock' if mock else 'real', 'hardware_config': hardware_config}).toxml()
    robot_description = {'robot_description': ParameterValue(urdf, value_type=str)}

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[robot_description]),
        Node(package='controller_manager', executable='ros2_control_node', output='screen',
             parameters=[robot_description, controllers_file]),
    ]
    for name in ['joint_state_broadcaster', 'swerve_drive_controller']:
        actions.append(Node(
            package='controller_manager', executable='spawner', output='screen',
            arguments=[name, '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30']))
    # 상태 모니터: 정상 부팅이면 AIRO READY, 문제가 있으면 ERROR 배너 (줄 앞 [노드명] 없이 그대로 출력)
    lidar = LaunchConfiguration('lidar').perform(context).lower() == 'true'
    actions.append(Node(
        package='airo_swerve_bringup', executable='bringup_monitor', name='bringup_monitor',
        output='screen', output_format='{line}', emulate_tty=True,
        parameters=[{'mock': mock, 'lidar': lidar}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='RViz 실행'),
        DeclareLaunchArgument('lidar', default_value='true', description='RPLIDAR 드라이버 실행 (/scan)'),
        DeclareLaunchArgument('lidar_config', default_value=PathJoinSubstitution(
            [FindPackageShare('airo_swerve_bringup'), 'config', 'lidar.yaml'])),
        DeclareLaunchArgument('use_mock_hardware', default_value='false',
                              description='true: 실물 대신 mock_components (하드웨어 없이 RViz 확인)'),
        DeclareLaunchArgument('hardware_config', default_value=PathJoinSubstitution(
            [FindPackageShare('airo_swerve_bringup'), 'config', 'hardware.yaml']),
            description='모터 ID·방향·영점·포트 설정'),
        DeclareLaunchArgument('controllers_file', default_value=PathJoinSubstitution(
            [FindPackageShare('airo_swerve_control'), 'config', 'swerve_controllers.yaml'])),
        OpaqueFunction(function=_setup),
        Node(package='sllidar_ros2', executable='sllidar_node', name=LIDAR_NODE, output='screen',
             parameters=[LaunchConfiguration('lidar_config')], condition=IfCondition(LaunchConfiguration('lidar'))),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution(
                 [FindPackageShare('airo_swerve_description'), 'rviz', 'airo_swerve.rviz'])]),
    ])
