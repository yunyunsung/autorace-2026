"""카메라 보정값이 config/vehicle.yaml 한 곳에만 있는지 검사한다 (#28).
라이다·odom 배율·IMU 는 실차 주행 후 튜닝할 때 옮긴다 (vehicle.yaml 주석).

- vehicle.yaml 에 보정값이 다 있다.
- 다른 패키지 설정 파일에는 같은 이름이 없다 (복사본이 생기면 다시 어긋난다).
- 그 값을 쓰는 노드의 설정을 읽는 launch 는 vehicle.yaml 도 읽는다.
ROS 없이 파일만 읽는다.
"""
from pathlib import Path

import yaml

SRC = Path(__file__).resolve().parents[2]
VEHICLE = SRC / 'ar_bringup' / 'config' / 'vehicle.yaml'

EXPECTED = {
    'camera_intrinsics_source', 'cam_x', 'cam_y', 'cam_height', 'cam_pitch_deg_topic', 'cam_pitch_deg_yaml',
    'cam_fx', 'cam_fy', 'cam_cx', 'cam_cy', 'cam_width', 'cam_height_px', 'cam_dist',
}

# 위 값을 쓰는 노드의 설정 파일. launch 가 이걸 읽으면 vehicle.yaml 도 읽어야 한다
USERS = ('lane_planner.yaml', 'parking.yaml', 'pedestrian.yaml', 'start_line.yaml')


def param_keys(path):
    data = yaml.safe_load(path.read_text()) or {}
    keys = set()
    for section in data.values():
        if isinstance(section, dict):
            keys |= set((section.get('ros__parameters') or {}).keys())
    return keys


def test_vehicle_has_all_calibration():
    assert param_keys(VEHICLE) == EXPECTED


def test_no_copies_in_package_configs():
    copies = {}
    for path in sorted(SRC.glob('*/config/*.yaml')):
        if path == VEHICLE:
            continue
        dup = param_keys(path) & EXPECTED
        if dup:
            copies[str(path.relative_to(SRC))] = sorted(dup)
    assert copies == {}, 'vehicle.yaml 값의 복사본: ' + repr(copies)


def test_launches_load_vehicle_yaml():
    missing = []
    for path in sorted(SRC.glob('*/launch/*.launch.py')):
        text = path.read_text()
        if any(u in text for u in USERS) and 'vehicle.yaml' not in text:
            missing.append(str(path.relative_to(SRC)))
    assert missing == [], 'vehicle.yaml 을 안 읽는 launch: ' + repr(missing)
