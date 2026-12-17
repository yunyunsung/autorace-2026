"""up/go 방식: full.launch.py 로 전부 띄우고 준비 확인(ar_ready) → go.py 로 출발, stop.py 로 정지.

카메라·인지·구동부·라이다는 시험이 가짜 토픽·가짜 휠 초기화 서비스로 대신한다 (sensors:=false).
- 다 들어오면 ar_ready 가 휠·odom 초기화(/limo/reset_odom)를 한 번 부르고 '준비 완료' 를 낸다
- 하나라도 안 들어오면 그 이름을 대고 실패한다
- go.py: 주행 상태가 될 때까지 (최대 3번) / stop.py: 바퀴 0 + 지금 미션 시작점에서 대기 / 다시 go
- 주행 노드가 없으면 go.py 는 실패를 알린다

!! 주행 중(limo up)에는 돌리지 않는다. 도메인 94.
"""
import os
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_launch_runtime import BASE, MISSION_NODES, launch, names, probe, shut_down, wait_up  # noqa: E402,F401

import pytest  # noqa: E402
import rclpy  # noqa: E402
from ackermann_msgs.msg import AckermannDrive  # noqa: E402
from ar_msgs.msg import DetectionArray, MissionState  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import Image, LaserScan  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

try:
    from limo_msgs.msg import LimoStatus
except ImportError:   # wego_ws 를 안 불렀으면
    LimoStatus = None


class FakeCar:
    """카메라·차선 마스크·검출·odom·라이다·구동부 상태를 20 Hz 로 내고, 휠 초기화 서비스를 받는다."""

    def __init__(self, node, skip=()):
        self.node, self.resets, self.states, self.cmds = node, 0, [], []
        img = Image(height=4, width=4, encoding='rgb8', step=12, data=bytes(48))
        mask = Image(height=4, width=4, encoding='mono8', step=4, data=bytes(16))
        self.pubs = []
        spec = [('/camera/color/image_raw', Image, img, qos_profile_sensor_data),
                ('/ar/lane/da_mask', Image, mask, 1),
                ('/ar/perception/detections', DetectionArray, DetectionArray(), 10),
                ('/odom', Odometry, Odometry(), 10),
                ('/scan', LaserScan, LaserScan(), qos_profile_sensor_data)]
        if LimoStatus is not None:
            spec.append(('/limo_status', LimoStatus, LimoStatus(control_mode=1), 10))
        for topic, typ, msg, qos in spec:
            if topic not in skip:
                self.pubs.append((node.create_publisher(typ, topic, qos), msg))
        self.srv = node.create_service(Trigger, '/limo/reset_odom', self._reset)
        self.subs = [node.create_subscription(MissionState, '/ar/mission_state', self.states.append, 10),
                     node.create_subscription(AckermannDrive, '/limo/ack_cmd', self.cmds.append, 10)]
        self.timer = node.create_timer(0.05, self._tick)

    def _reset(self, req, res):
        self.resets += 1
        res.success = True
        return res

    def _tick(self):
        for p, m in self.pubs:
            p.publish(m)

    def close(self):
        self.node.destroy_timer(self.timer)
        for p, _ in self.pubs:
            self.node.destroy_publisher(p)
        for s in self.subs:
            self.node.destroy_subscription(s)
        self.node.destroy_service(self.srv)


def run_cmd(probe, args, timeout):
    """ros2 run ... 을 돌리는 동안 시험 노드도 계속 spin (가짜 토픽·서비스가 응답하게)."""
    out = {}

    def target():
        out['p'] = subprocess.run(['ros2', 'run', 'ar_bringup', *args], capture_output=True, text=True,
                                  timeout=timeout)
    t = threading.Thread(target=target)
    t.start()
    while t.is_alive():
        rclpy.spin_once(probe, timeout_sec=0.02)
    p = out['p']
    return p.returncode, p.stdout + p.stderr


def spin(probe, sec):
    end = time.time() + sec
    while time.time() < end:
        rclpy.spin_once(probe, timeout_sec=0.02)


@pytest.fixture
def full(probe, tmp_path):
    """full.launch.py sensors:=false ready:=false (준비 확인은 시험이 따로 돌린다)."""
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch('full.launch.py', ['sensors:=false', 'ready:=false', 'rec:=false'], log)
    try:
        wait_up(probe, proc, BASE | MISSION_NODES)
        yield proc
    finally:
        shut_down(probe, proc, BASE | MISSION_NODES, tmp_path / 'launch.log')
        log.close()


def test_ready_go_stop_go(probe, full):
    car = FakeCar(probe)
    try:
        code, out = run_cmd(probe, ['ar_ready.py', '--timeout', '30'], 60)
        assert code == 0, out
        assert '준비 완료' in out, out
        assert car.resets == 1, f'휠·odom 초기화 {car.resets} 번'

        code, out = run_cmd(probe, ['go.py'], 30)
        assert code == 0 and '출발' in out, out
        spin(probe, 0.5)
        assert car.states[-1].run_state == MissionState.RUN_DRIVING

        code, out = run_cmd(probe, ['stop.py'], 30)
        assert code == 0 and '정지' in out, out
        car.cmds.clear()
        spin(probe, 0.5)
        st = car.states[-1]
        assert st.run_state == MissionState.RUN_WAITING, st
        assert st.next_mission_id == 5 or st.mission_id == 5, f'첫 미션(5) 시작점 대기가 아님: {st}'
        assert car.cmds and all(c.speed == 0.0 for c in car.cmds[-10:])

        code, out = run_cmd(probe, ['go.py'], 30)
        assert code == 0 and '출발' in out, out
        spin(probe, 0.5)
        assert car.states[-1].run_state == MissionState.RUN_DRIVING
    finally:
        car.close()


def test_ready_names_what_is_missing(probe, full):
    car = FakeCar(probe, skip=('/scan',))
    try:
        code, out = run_cmd(probe, ['ar_ready.py', '--timeout', '4'], 30)
        assert code != 0, out
        assert '/scan' in out and '준비 완료' not in out, out
        assert car.resets == 0
    finally:
        car.close()


def test_go_without_drive_nodes_fails(probe):
    assert 'drive_signals' not in names(probe, 1.0)
    code, out = run_cmd(probe, ['go.py'], 30)
    assert code != 0 and '주행 노드' in out, out


def test_full_launch_runs_ready_check(probe, tmp_path):
    """full.launch.py 기본(ready:=true)은 준비 확인을 같이 띄운다: 가짜 차가 있으면 '준비 완료' 가 launch 로그에 나온다."""
    car = FakeCar(probe)
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch('full.launch.py', ['sensors:=false', 'rec:=false'], log)
    try:
        wait_up(probe, proc, BASE | MISSION_NODES)
        end = time.time() + 30.0
        while time.time() < end and '준비 완료' not in (tmp_path / 'launch.log').read_text():
            spin(probe, 0.2)
        assert '준비 완료' in (tmp_path / 'launch.log').read_text()
        assert car.resets == 1
    finally:
        car.close()
        shut_down(probe, proc, BASE | MISSION_NODES, tmp_path / 'launch.log')
        log.close()


def test_full_launch_records_bag(probe, tmp_path):
    """full.launch.py rec:=true: 띄우면 녹화 시작, Ctrl-C 하면 bag 이 닫히고(metadata.yaml) 미션 상태·명령이 들어 있다."""
    import yaml
    car = FakeCar(probe)
    bags = tmp_path / 'bags'
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch('full.launch.py', ['sensors:=false', 'ready:=false', 'rec:=true', f'rec_dir:={bags}',
                                     'rec_name:=t1'], log)
    try:
        wait_up(probe, proc, BASE | MISSION_NODES)
        spin(probe, 4.0)   # 녹화가 토픽을 찾고 몇 초 쌓이게
    finally:
        car.close()
        shut_down(probe, proc, BASE | MISSION_NODES, tmp_path / 'launch.log')
        log.close()
    dirs = list(bags.glob('t1*'))
    assert len(dirs) == 1, list(bags.iterdir()) if bags.exists() else '녹화 폴더 없음'
    meta = dirs[0] / 'metadata.yaml'
    assert meta.exists(), f'bag 이 안 닫힘 (metadata.yaml 없음): {list(dirs[0].iterdir())}'
    info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in info['topics_with_message_count']}
    assert counts.get('/ar/mission_state', 0) > 0, counts
    assert counts.get('/limo/ack_cmd', 0) > 0, counts
    assert '/camera/color/image_raw' not in counts, counts         # 원본은 기본으로 안 남긴다 (압축만)
    assert '/ar/lane/da_mask' not in counts, counts                # 마스크는 뺀다 (ar.bash rec 과 같음)
