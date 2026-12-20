"""URDF 기하(geometry.yaml)·컨트롤러 설정(swerve_controllers.yaml)·라이다 설정(lidar.yaml)이 어긋나지 않았는지 확인한다."""
import importlib.util
import os
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory


def load(pkg, *path):
    with open(os.path.join(get_package_share_directory(pkg), *path)) as fh:
        return yaml.safe_load(fh)


def load_bringup_launch():
    path = os.path.join(get_package_share_directory('airo_swerve_bringup'), 'launch', 'bringup.launch.py')
    spec = importlib.util.spec_from_file_location('bringup_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_controller_geometry_matches_urdf():
    geom = load('airo_swerve_description', 'config', 'geometry.yaml')
    ctrl = load('airo_swerve_control', 'config', 'swerve_controllers.yaml')['swerve_drive_controller']['ros__parameters']
    hx, hy = geom['wheelbase'] / 2, geom['track'] / 2
    assert ctrl['module_x'] == pytest.approx([hx, hx, -hx, -hx], abs=1e-6)
    assert ctrl['module_y'] == pytest.approx([hy, -hy, hy, -hy], abs=1e-6)
    assert ctrl['wheel_radius'] == pytest.approx(geom['wheel_radius'])
    assert ctrl['steering_max'] == pytest.approx(geom['steering_limit'], abs=1e-6)
    assert ctrl['steering_min'] == pytest.approx(-geom['steering_limit'], abs=1e-6)
    assert ctrl['steering_joints'] == [f'{m}_steering_joint' for m in ['fl', 'fr', 'rl', 'rr']]
    assert ctrl['wheel_joints'] == [f'{m}_wheel_joint' for m in ['fl', 'fr', 'rl', 'rr']]


def test_wheel_speed_limit_matches_motor_rating():
    geom = load('airo_swerve_description', 'config', 'geometry.yaml')
    ctrl = load('airo_swerve_control', 'config', 'swerve_controllers.yaml')['swerve_drive_controller']['ros__parameters']
    hw = load('airo_swerve_bringup', 'config', 'hardware.yaml')
    rated = hw['max_wheel_rpm'] * 2 * 3.141592653589793 / 60 * geom['wheel_radius']
    assert ctrl['max_wheel_speed'] == pytest.approx(rated, rel=1e-3)
    assert ctrl['linear']['max_velocity'] < ctrl['max_wheel_speed']


def test_hardware_mapping_is_complete_and_unique():
    hw = load('airo_swerve_bringup', 'config', 'hardware.yaml')
    mods = hw['modules']
    assert sorted(mods) == ['fl', 'fr', 'rl', 'rr']
    assert sorted(m['rmd_id'] for m in mods.values()) == [1, 2, 3, 4]
    assert len({(m['md_id'], m['md_channel']) for m in mods.values()}) == 4
    for m in mods.values():
        assert m['md_channel'] in (1, 2)
        assert m['steering_direction'] in (1, -1)
        assert m['wheel_direction'] in (1, -1)


def test_lidar_params_reach_the_driver_node():
    # lidar.yaml의 최상위 키가 bringup이 띄우는 노드 이름과 다르면 파라미터가 조용히 무시되고,
    # 드라이버 기본값(/dev/ttyUSB0 = RS485 변환기)을 열어 라이다가 돌지 않는다
    launch = load_bringup_launch()
    lidar = load('airo_swerve_bringup', 'config', 'lidar.yaml')
    assert list(lidar) == [launch.LIDAR_NODE]
    params = lidar[launch.LIDAR_NODE]['ros__parameters']
    assert params['serial_port'] == '/dev/rplidar'
    urdf = xacro.process_file(
        os.path.join(get_package_share_directory('airo_swerve_description'), 'urdf', 'airo_swerve.urdf.xacro'),
        mappings={'hardware': 'mock'}).toxml()
    links = {link.get('name') for link in ET.fromstring(urdf).findall('link')}
    assert params['frame_id'] in links, '스캔 frame_id가 URDF 링크여야 RViz·SLAM이 TF로 위치를 안다'
