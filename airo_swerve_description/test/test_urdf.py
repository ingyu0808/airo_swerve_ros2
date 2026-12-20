"""URDF(xacro)가 두 가지 하드웨어 설정(real, mock) 모두에서 펼쳐지고, 조인트 위치가 geometry.yaml과 맞는지 확인한다."""
import math
import os
import tempfile
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory

SHARE = get_package_share_directory('airo_swerve_description')
XACRO = os.path.join(SHARE, 'urdf', 'airo_swerve.urdf.xacro')
GEOM = yaml.safe_load(open(os.path.join(SHARE, 'config', 'geometry.yaml')))

HW_YAML = {
    'can_backend': 'zlg', 'zlg_library': 'libusbcan.so', 'zlg_device_type': 3, 'zlg_device_index': 0,
    'zlg_channel': 0, 'can_bitrate': 1000000,
    'can_interface': 'can0', 'rs485_port': '/dev/swerve_rs485', 'rs485_baudrate': 19200, 'md_pc_mid': 184,
    'can_rate_hz': 100, 'rs485_rate_hz': 15, 'comm_timeout_ms': 400, 'rmd_comm_watchdog_ms': 300,
    'steering_max_speed_dps': 360, 'wheel_counts_per_rev': 16384, 'max_wheel_rpm': 200, 'auto_recover': False,
    'md_feedback_mode': 'request', 'md_check_params': True, 'startup_timeout_ms': 3000,
    'modules': {
        m: {'rmd_id': i + 1, 'steering_direction': 1, 'steering_zero_offset_deg': 0.0,
            'md_id': 1 + i // 2, 'md_channel': 1 + i % 2, 'wheel_direction': 1 if m[1] == 'l' else -1}
        for i, m in enumerate(['fl', 'fr', 'rl', 'rr'])
    },
}


def expand(hardware, **extra):
    mappings = {'hardware': hardware}
    mappings.update(extra)
    return ET.fromstring(xacro.process_file(XACRO, mappings=mappings).toxml())


def urdf_joint(root, name):
    for j in root.findall('joint'):
        if j.get('name') == name:
            return j
    raise KeyError(name)


@pytest.mark.parametrize('hardware', ['mock', 'real'])
def test_expands_with_eight_ros2_control_joints(hardware):
    extra = {}
    if hardware == 'real':
        tmp = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
        yaml.safe_dump(HW_YAML, tmp)
        tmp.close()
        extra['hardware_config'] = tmp.name
    root = expand(hardware, **extra)
    rc = root.find('ros2_control')
    names = [j.get('name') for j in rc.findall('joint')]
    assert sorted(names) == sorted(f'{m}_{k}_joint' for m in ['fl', 'fr', 'rl', 'rr'] for k in ['steering', 'wheel'])
    plugin = rc.find('hardware/plugin').text
    assert plugin == {'mock': 'mock_components/GenericSystem',
                      'real': 'airo_swerve_base/SwerveSystemHardware'}[hardware]
    if hardware == 'real':
        params = {p.get('name'): p.text for p in rc.find(".//joint[@name='rr_wheel_joint']").findall('param')}
        assert params == {'md_id': '2', 'md_channel': '2', 'direction': '-1'}
        hw = {p.get('name'): p.text for p in rc.find('hardware').findall('param')}
        assert hw['can_backend'] == 'zlg' and hw['rs485_baudrate'] == '19200' and hw['md_pc_mid'] == '184'
        assert set(hw) == {k for k in HW_YAML if k != 'modules'}, '하드웨어 설정이 빠짐없이 플러그인으로 가야 한다'


def test_module_positions_match_geometry():
    root = expand('mock')
    hx, hy = GEOM['wheelbase'] / 2, GEOM['track'] / 2
    for m, sx, sy in [('fl', 1, 1), ('fr', 1, -1), ('rl', -1, 1), ('rr', -1, -1)]:
        j = urdf_joint(root, f'{m}_steering_joint')
        x, y, z = map(float, j.find('origin').get('xyz').split())
        assert (x, y, z) == pytest.approx((sx * hx, sy * hy, GEOM['steering_axis_height']))
        assert j.find('axis').get('xyz').split() == ['0', '0', '1']
        lim = j.find('limit')
        assert float(lim.get('upper')) == pytest.approx(GEOM['steering_limit'])
        w = urdf_joint(root, f'{m}_wheel_joint')
        assert float(w.find('origin').get('xyz').split()[2]) == pytest.approx(
            GEOM['wheel_radius'] - GEOM['steering_axis_height'])
        assert w.find('axis').get('xyz').split() == ['0', '1', '0']


def test_laser_frame_matches_geometry():
    j = urdf_joint(expand('mock'), 'laser_joint')
    assert j.find('parent').get('link') == 'base_link' and j.find('child').get('link') == 'laser_link'
    xyz = tuple(map(float, j.find('origin').get('xyz').split()))
    assert xyz == pytest.approx((GEOM['lidar_x'], GEOM['lidar_y'], GEOM['lidar_z']))


def test_meshes_exist():
    for f in ['chassis.stl', 'module_body.stl', 'steering.stl', 'wheel.stl']:
        assert os.path.getsize(os.path.join(SHARE, 'meshes', f)) > 1000


def test_total_mass_is_plausible():
    root = expand('mock')
    total = sum(float(link.find('inertial/mass').get('value')) for link in root.findall('link')
                if link.find('inertial') is not None)
    assert 55.0 < total < 70.0, total
    assert math.isclose(GEOM['wheel_radius'], 0.103)
