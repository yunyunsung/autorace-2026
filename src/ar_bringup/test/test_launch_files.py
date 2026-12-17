"""런치파일 구성 시험 (ROS 노드를 띄우지 않는다).

- 미션별 런치 8개(mission<N>_<이름>.launch.py), 차선만(lane.launch.py), 센서까지 통합(full.launch.py)이 있는지
- autorace.launch.py 가 mission 인자로 미션 순서표를 맞게 만드는지 (ar.bash up1~up9 와 같은 표)
- 미션마다 그 미션 노드만 고르는지

실행: python3 -m pytest src/ar_bringup/test/test_launch_files.py
"""
import importlib.util
import os

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH_DIR = os.path.join(HERE, '..', 'launch')
MISSIONS = os.path.join(HERE, '..', 'config', 'missions.yaml')
NAMES = {1: 'traffic_light', 2: 'fork', 3: 'pedestrian', 4: 'parking',
         5: 'bump', 6: 'slow_guide', 7: 'three_lane', 8: 'cones'}


def load(name):
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), os.path.join(LAUNCH_DIR, name))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def autorace():
    return load('autorace.launch.py')


@pytest.mark.parametrize('mid', sorted(NAMES))
def test_mission_launch_exists_and_builds(mid):
    name = f'mission{mid}_{NAMES[mid]}.launch.py'
    assert os.path.isfile(os.path.join(LAUNCH_DIR, name)), name
    ld = load(name).generate_launch_description()
    assert ld.entities, name


@pytest.mark.parametrize('name', ['lane.launch.py', 'full.launch.py'])
def test_lane_and_full_launch_exist(name):
    assert load(name).generate_launch_description().entities


@pytest.mark.parametrize('mid', sorted(NAMES))
def test_single_mission_table(autorace, mid, tmp_path):
    out = tmp_path / 'm.yaml'
    autorace.write_missions(str(mid), MISSIONS, str(out))
    doc = yaml.safe_load(out.read_text())
    assert [m['id'] for m in doc['missions']] == [mid]
    src = yaml.safe_load(open(MISSIONS))
    for k in ('lines', 'line_snap_gate', 'approach'):   # 흰 선 위치표·미리 시작 거리는 그대로
        assert doc[k] == src[k]


def test_lane_table_is_endless_fork(autorace, tmp_path):
    out = tmp_path / 'm.yaml'
    autorace.write_missions('lane', MISSIONS, str(out))
    (m,) = yaml.safe_load(out.read_text())['missions']
    assert (m['id'], m['s_start'], m['exit']) == (2, 0.0, 'distance')
    assert m['length'] >= 1000.0


def test_all_table_is_copy(autorace, tmp_path):
    out = tmp_path / 'm.yaml'
    autorace.write_missions('all', MISSIONS, str(out))
    assert yaml.safe_load(out.read_text()) == yaml.safe_load(open(MISSIONS))


def test_bad_mode_rejected(autorace, tmp_path):
    with pytest.raises(ValueError):
        autorace.write_missions('9', MISSIONS, str(tmp_path / 'm.yaml'))


ALL_MISSION_NODES = {'lidar_points', 'pedestrian', 'static_obstacle', 'fork_sign', 'cones',
                     'traffic_light', 'traffic_light_stop', 'parking'}


@pytest.mark.parametrize('mode,want', [
    ('all', ALL_MISSION_NODES),
    ('lane', set()),
    ('1', {'traffic_light', 'traffic_light_stop'}),
    ('2', set()),
    ('3', {'pedestrian'}),
    ('4', {'parking'}),
    ('5', set()),
    ('6', set()),
    ('7', {'lidar_points', 'static_obstacle', 'fork_sign'}),
    ('8', {'lidar_points', 'cones'}),
])
def test_mission_nodes_per_mode(autorace, mode, want):
    assert autorace.mission_nodes(mode) == want
