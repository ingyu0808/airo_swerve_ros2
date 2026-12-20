"""nav2·Cartographer 설정이 로봇 치수·프레임·컨트롤러 한계와 어긋나지 않는지 확인한다."""
import ast
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory


def load(pkg, *path):
    with open(os.path.join(get_package_share_directory(pkg), *path)) as fh:
        return yaml.safe_load(fh)


NAV = load('airo_swerve_navigation', 'config', 'nav2.yaml')
CTRL = load('airo_swerve_control', 'config', 'swerve_controllers.yaml')['swerve_drive_controller']['ros__parameters']
GEOM = load('airo_swerve_description', 'config', 'geometry.yaml')


def test_speed_limits_within_base_controller():
    vs = NAV['velocity_smoother']['ros__parameters']
    mppi = NAV['controller_server']['ros__parameters']['FollowPath']
    lin, ang = CTRL['linear'], CTRL['angular']
    assert max(vs['max_velocity'][0], vs['max_velocity'][1], mppi['vx_max'], mppi['vy_max']) <= lin['max_velocity']
    assert max(vs['max_velocity'][2], mppi['wz_max']) <= ang['max_velocity']
    assert max(vs['max_accel'][:2]) <= lin['max_acceleration']
    assert vs['max_accel'][2] <= ang['max_acceleration']
    assert mppi['motion_model'] == 'Omni'


def test_footprint_covers_wheels():
    reach_x = GEOM['wheelbase'] / 2 + GEOM['wheel_radius']
    reach_y = GEOM['track'] / 2 + GEOM['wheel_radius']
    for cm in ['local_costmap', 'global_costmap']:
        pts = ast.literal_eval(NAV[cm][cm]['ros__parameters']['footprint'])
        assert max(abs(p[0]) for p in pts) >= reach_x
        assert max(abs(p[1]) for p in pts) >= reach_y


def test_frames():
    assert NAV['amcl']['ros__parameters']['base_frame_id'] == 'base_link'
    assert NAV['amcl']['ros__parameters']['robot_model_type'] == 'nav2_amcl::OmniMotionModel'


def cartographer_options():
    # cartographer_2d.lua의 `key = value,` 줄 (options 표·TRAJECTORY_BUILDER_2D 설정)
    path = os.path.join(get_package_share_directory('airo_swerve_navigation'), 'config', 'cartographer_2d.lua')
    with open(path) as fh:
        text = fh.read()
    return {k: v.strip().strip('"') for k, v in re.findall(r'^\s*([\w.]+)\s*=\s*([^,\n]+?),?\s*(?:--.*)?$', text, re.M)}


def test_cartographer_matches_robot_frames_and_sensors():
    opt = cartographer_options()
    # 지도 map → odom (Cartographer), odom → base_link는 swerve 컨트롤러가 낸다
    assert opt['map_frame'] == 'map' and opt['tracking_frame'] == 'base_link'
    assert opt['published_frame'] == 'odom' and opt['provide_odom_frame'] == 'false'
    assert opt['use_odometry'] == 'true'                     # 바퀴 /odom
    assert opt['num_laser_scans'] == '1'                     # /scan (RPLIDAR)
    assert opt['TRAJECTORY_BUILDER_2D.use_imu_data'] == 'false'   # IMU 없음
    assert NAV['amcl']['ros__parameters']['global_frame_id'] == opt['map_frame']
