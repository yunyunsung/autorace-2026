"""미션 런치에서 미션이 진짜 미션 매니저의 트리거로 켜지는지 (카메라·구동부 없이 흰 선 알림·odom 을 시험이 넣는다).

- 흰 시작선이 있는 미션(5·6·7·8·1·4): 출발만으로는 안 켜지고, 흰 선 알림(/ar/perception/start_line)을 받아야 켜진다
- 보행자 3·갈림길 2: 출발하면 바로 그 미션 (대회에서도 앞 미션 끝에서 바로 이어지는 구간)
- 선을 놓치면 정해진 거리를 더 간 뒤 거리로 켜진다 (odom)
- 정지(SIGUSR1) → 바퀴 명령 0, 다시 출발(SIGUSR2) → 그 미션 시작점으로 돌아가서 출발
- 차선만(lane): 출발하면 처음(0 m)부터 차선 구간, 미션 노드 없음

!! 주행 중(limo up)에는 돌리지 않는다. 도메인 94.
실행: python3 -m pytest src/ar_bringup/test/test_mission_triggers.py -v
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_launch_runtime import BASE, group_pids, launch, probe, shut_down, wait_up  # noqa: E402,F401

import pytest  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from ackermann_msgs.msg import AckermannDrive  # noqa: E402
from ar_msgs.msg import MissionState  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
TABLE = {m['id']: m for m in yaml.safe_load(open(os.path.join(HERE, '..', 'config', 'missions.yaml')))['missions']}
FILES = {1: 'mission1_traffic_light.launch.py', 2: 'mission2_fork.launch.py', 3: 'mission3_pedestrian.launch.py',
         4: 'mission4_parking.launch.py', 5: 'mission5_bump.launch.py', 6: 'mission6_slow_guide.launch.py',
         7: 'mission7_three_lane.launch.py', 8: 'mission8_cones.launch.py'}
NODES = {1: {'traffic_light', 'traffic_light_stop'}, 3: {'pedestrian'}, 4: {'parking'},
         7: {'lidar_points', 'static_obstacle', 'fork_sign'}, 8: {'lidar_points', 'cones'}}
LINE_MISSIONS = [m for m in FILES if TABLE[m].get('set_waits_line')]
DIRECT_MISSIONS = [m for m in FILES if not TABLE[m].get('set_waits_line')]


class Car:
    """미션 상태·바퀴 명령을 받고, 흰 선 알림·odom 을 낸다."""

    def __init__(self, node):
        self.node = node
        self.states, self.cmds = [], []
        self.subs = [node.create_subscription(MissionState, '/ar/mission_state', self.states.append, 10),
                     node.create_subscription(AckermannDrive, '/limo/ack_cmd', self.cmds.append, 10)]
        self.line = node.create_publisher(Bool, '/ar/perception/start_line', 10)
        self.odom = node.create_publisher(Odometry, '/odom', 10)
        self.x = 0.0

    def close(self):
        for s in self.subs:
            self.node.destroy_subscription(s)
        self.node.destroy_publisher(self.line)
        self.node.destroy_publisher(self.odom)

    def spin(self, sec, drive=0.0):
        """sec 동안 돌며 drive [m/s] 로 앞으로 가는 odom 을 50 Hz 로 낸다."""
        end = time.time() + sec
        while time.time() < end:
            self.x += drive * 0.02
            msg = Odometry()
            msg.pose.pose.position.x = self.x
            msg.twist.twist.linear.x = drive
            self.odom.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def until(self, cond, sec=5.0, drive=0.0):
        end = time.time() + sec
        while time.time() < end:
            self.spin(0.05, drive)
            if self.states and cond(self.states[-1]):
                return self.states[-1]
        return self.states[-1] if self.states else None

    def linked(self, sec=5.0):
        end = time.time() + sec
        while time.time() < end and (self.line.get_subscription_count() == 0 or
                                     self.odom.get_subscription_count() == 0 or not self.states):
            self.spin(0.05)


def signal_drive(proc, sig):
    pids = [pid for pid, _, cmd in group_pids(proc.pid) if 'drive_signals.py' in cmd and 'ros2 launch' not in cmd]
    assert len(pids) == 1, group_pids(proc.pid)
    os.kill(pids[0], sig)


def driving(st):
    return st.run_state == MissionState.RUN_DRIVING


def up(probe, tmp_path, file, nodes):
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch(file, [], log)
    wait_up(probe, proc, BASE | nodes)
    return proc, log


@pytest.mark.parametrize('mid', LINE_MISSIONS)
def test_line_mission_waits_for_white_line(probe, tmp_path, mid):
    car = Car(probe)
    proc, log = up(probe, tmp_path, FILES[mid], NODES.get(mid, set()))
    try:
        car.linked()
        signal_drive(proc, signal.SIGUSR2)
        st = car.until(driving)
        assert st and driving(st), f'출발이 안 됨: {st}'
        m = TABLE[mid]
        assert st.mission_id == 0 and st.next_mission_id == mid, f'선 전에 미션이 켜짐: {st}'
        assert abs(st.s - (m['s_start'] - m['entry_window'][0])) < 0.05, f's {st.s}: 시작선 앞 대기 위치가 아님'
        car.spin(1.0)   # 선 없이 서 있으면 계속 안 켜짐
        assert car.states[-1].mission_id == 0
        car.line.publish(Bool(data=True))
        st = car.until(lambda s: s.mission_id == mid)
        assert st.mission_id == mid, f'흰 선 알림에도 미션 {mid} 이 안 켜짐: {st}'
        assert st.last_transition == 'start_line'
    finally:
        car.close()
        shut_down(probe, proc, BASE, tmp_path / 'launch.log')
        log.close()


@pytest.mark.parametrize('mid', DIRECT_MISSIONS)
def test_direct_mission_starts_on_go(probe, tmp_path, mid):
    car = Car(probe)
    proc, log = up(probe, tmp_path, FILES[mid], NODES.get(mid, set()))
    try:
        car.linked()
        signal_drive(proc, signal.SIGUSR2)
        st = car.until(lambda s: driving(s) and s.mission_id == mid)
        assert st and driving(st) and st.mission_id == mid, f'출발 뒤 미션 {mid} 이 아님: {st}'
        assert abs(st.s - TABLE[mid]['s_start']) < 0.05
    finally:
        car.close()
        shut_down(probe, proc, BASE, tmp_path / 'launch.log')
        log.close()


def test_missed_line_enters_by_distance(probe, tmp_path):
    """방지턱(5): 선을 못 보면 대기 위치에서 (창 앞 0.5 + 강제 0.8) = 1.3 m 간 뒤 거리로 켜진다."""
    car = Car(probe)
    proc, log = up(probe, tmp_path, FILES[5], set())
    try:
        car.linked()
        signal_drive(proc, signal.SIGUSR2)
        st = car.until(driving)
        s0 = st.s
        st = car.until(lambda s: s.mission_id == 5, sec=10.0, drive=0.5)
        assert st.mission_id == 5, f'거리로도 안 켜짐: {st}'
        assert st.last_transition == 'distance'
        m = TABLE[5]
        want = m['s_start'] + m['force_entry_after']
        assert abs(st.s - want) < 0.15, f'켜진 위치 s {st.s} (기대 {want}, 출발 {s0})'
    finally:
        car.close()
        shut_down(probe, proc, BASE, tmp_path / 'launch.log')
        log.close()


def test_stop_then_go_restarts_at_mission_start(probe, tmp_path):
    """보행자(3): 조금 간 뒤 정지 → 바퀴 명령 0, 다시 출발 → s 가 미션 3 시작점으로 돌아간다."""
    car = Car(probe)
    proc, log = up(probe, tmp_path, FILES[3], NODES[3])
    try:
        car.linked()
        signal_drive(proc, signal.SIGUSR2)
        car.until(lambda s: driving(s) and s.mission_id == 3)
        car.spin(1.0, drive=0.5)
        moved = car.states[-1].s
        assert moved > TABLE[3]['s_start'] + 0.3, f'odom 으로 s 가 안 늘어남: {moved}'
        signal_drive(proc, signal.SIGUSR1)
        car.cmds.clear()
        car.spin(0.5)
        assert car.cmds and all(c.speed == 0.0 for c in car.cmds[-10:]), '정지 뒤 바퀴 명령이 0 이 아님'
        signal_drive(proc, signal.SIGUSR2)
        st = car.until(lambda s: driving(s) and abs(s.s - TABLE[3]['s_start']) < 0.05)
        assert abs(st.s - TABLE[3]['s_start']) < 0.05 and driving(st), f'재출발 위치가 시작점이 아님: {st}'
    finally:
        car.close()
        shut_down(probe, proc, BASE, tmp_path / 'launch.log')
        log.close()


def test_lane_go_from_zero(probe, tmp_path):
    car = Car(probe)
    proc, log = up(probe, tmp_path, 'lane.launch.py', set())
    try:
        car.linked()
        signal_drive(proc, signal.SIGUSR2)
        st = car.until(driving)
        assert driving(st) and st.mission_id == 2 and st.s < 0.05, st
        car.spin(1.0, drive=0.5)
        st = car.states[-1]
        assert driving(st) and st.mission_id == 2 and st.s > 0.3, f'차선 구간이 이어지지 않음: {st}'
    finally:
        car.close()
        shut_down(probe, proc, BASE, tmp_path / 'launch.log')
        log.close()


def test_early_go_signal_is_not_fatal(probe, tmp_path):
    """drive_signals 프로세스가 생기자마자 출발 신호를 보내도 죽지 않고, 연결되면 출발한다
    (전에는 처리기를 달기 전에 SIGUSR2 가 와서 exit -12 로 죽었다)."""
    car = Car(probe)
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch(FILES[3], [], log)
    try:
        sent = False
        end = time.time() + 20.0
        while time.time() < end and not sent:
            for pid, _, cmd in group_pids(proc.pid):
                if 'drive_signals.py' in cmd and 'ros2 launch' not in cmd:
                    time.sleep(0.5)   # 파이썬이 뜨고 처리기를 달 시간 (노드가 그래프에 보이기 전)
                    os.kill(pid, signal.SIGUSR2)
                    sent = True
                    break
            time.sleep(0.02)
        assert sent
        st = car.until(lambda s: driving(s) and s.mission_id == 3, sec=15.0)
        assert st and driving(st) and st.mission_id == 3, f'일찍 보낸 출발이 안 먹힘: {st}'
        assert 'process has died' not in (tmp_path / 'launch.log').read_text()
    finally:
        car.close()
        shut_down(probe, proc, BASE | NODES[3], tmp_path / 'launch.log')
        log.close()
