"""설정 도구의 기본값: bringup의 hardware.yaml(포트·속도·CAN 방식)을 읽는다. 명령줄 옵션이 우선한다."""
import os

import yaml


def default_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('airo_swerve_bringup'), 'config', 'hardware.yaml')
    except Exception:  # bringup이 설치되지 않은 경우
        return None


def load(path=None):
    """hardware.yaml → dict (없으면 빈 dict)"""
    path = path or default_path()
    if not path or not os.path.exists(path):
        return {}
    with open(path) as fh:
        return yaml.safe_load(fh) or {}
