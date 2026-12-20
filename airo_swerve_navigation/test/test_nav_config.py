"""nav2 설정이 로봇 치수·컨트롤러 한계와 어긋나지 않는지 확인한다."""
import ast
import os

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
    slam = load('airo_swerve_navigation', 'config', 'slam.yaml')['slam_toolbox']['ros__parameters']
    assert slam['base_frame'] == 'base_link' and slam['scan_topic'] == '/scan'
