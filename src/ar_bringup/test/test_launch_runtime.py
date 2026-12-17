"""런치파일을 실제로 띄워 보는 시험: 노드가 맞게 뜨는지, Ctrl-C 뒤 남는 프로세스(좀비)·중복 노드가 없는지.

케이스마다:
  1. ros2 launch 를 새 세션(프로세스 그룹)으로 띄운다
  2. ROS 그래프에 기대 노드가 모두 뜨고, 다른 미션 노드는 없고, 같은 이름 노드가 둘이 아닌지 본다
  3. launch 프로세스에만 SIGINT (launch 가 자식을 스스로 정리해야 한다)
  4. 프로세스 그룹에 남은 프로세스가 없고(고아·좀비 없음), ROS 그래프에서도 노드가 사라졌는지 본다
그리고 같은 런치를 두 번 띄우면 두 번째가 거절되는지(주행 노드 중복 방지), 단일 미션 런치의 출발이 그 미션에서 시작하는지.

센서·구동부(sensors:=true)는 띄우지 않는다. 도메인을 따로(94) 써서 실제 주행 노드와 섞이지 않게 한다.
!! 주행 중(limo up)에는 돌리지 않는다.

실행: python3 -m pytest src/ar_bringup/test/test_launch_runtime.py -v   (워크스페이스 setup.bash 를 불러 둔 셸에서)
"""
import os
import signal
import subprocess
import time

os.environ['ROS_DOMAIN_ID'] = os.environ.get('AR_TEST_DOMAIN', '94')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import pytest  # noqa: E402
import rclpy  # noqa: E402
from ar_msgs.msg import MissionState  # noqa: E402

BASE = {'mission_manager', 'cmd_switch', 'drive_signals', 'lane_planner', 'plan_switch',
        'lane_follower', 'slow_zone', 'start_line'}
MISSION_NODES = {'lidar_points', 'pedestrian', 'static_obstacle', 'fork_sign', 'cones',
                 'traffic_light', 'traffic_light_stop', 'parking'}
CASES = [
    ('autorace.launch.py', [], MISSION_NODES),
    ('full.launch.py', ['sensors:=false', 'rec:=false'], MISSION_NODES),
    ('lane.launch.py', [], set()),
    ('mission1_traffic_light.launch.py', [], {'traffic_light', 'traffic_light_stop'}),
    ('mission2_fork.launch.py', [], set()),
    ('mission3_pedestrian.launch.py', [], {'pedestrian'}),
    ('mission4_parking.launch.py', [], {'parking'}),
    ('mission5_bump.launch.py', [], set()),
    ('mission6_slow_guide.launch.py', [], set()),
    ('mission7_three_lane.launch.py', [], {'lidar_points', 'static_obstacle', 'fork_sign'}),
    ('mission8_cones.launch.py', [], {'lidar_points', 'cones'}),
]
UP_TIMEOUT = 40.0
DOWN_TIMEOUT = 20.0


@pytest.fixture(scope='module')
def probe():
    rclpy.init()
    node = rclpy.create_node('launch_runtime_probe')
    yield node
    node.destroy_node()
    rclpy.shutdown()


def names(probe, settle=0.3):
    rclpy.spin_once(probe, timeout_sec=settle)
    return [n for n, ns in probe.get_node_names_and_namespaces() if n != 'launch_runtime_probe']


def group_pids(pgid):
    """pgid 그룹에 속한 프로세스 (자기 그룹으로 새로 나간 자식은 없어야 한다: launch 는 setsid 를 안 쓴다)."""
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            with open(f'/proc/{d}/stat') as f:
                stat = f.read()
        except OSError:
            continue
        fields = stat.rsplit(')', 1)[1].split()   # 이름에 공백이 있어도 되게 ')' 뒤부터
        state, pg = fields[0], int(fields[2])
        if pg == pgid:
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as f:
                    cmd = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
            except OSError:
                cmd = ''
            out.append((int(d), state, cmd))
    return out


def launch(file, args, log):
    return subprocess.Popen(['ros2', 'launch', 'ar_bringup', file, *args],
                            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def wait_up(probe, proc, want, timeout=UP_TIMEOUT):
    end = time.time() + timeout
    seen = []
    while time.time() < end:
        assert proc.poll() is None, f'launch 가 먼저 끝남 (코드 {proc.returncode})'
        seen = names(probe)
        if want <= set(seen):
            return seen
    pytest.fail(f'기대 노드가 다 안 뜸. 빠짐: {sorted(want - set(seen))}')


def shut_down(probe, proc, gone, log_path):
    """launch 에만 SIGINT → 그룹이 다 비고 그래프에서 노드가 빠질 때까지."""
    pgid = proc.pid
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=DOWN_TIMEOUT)
    except subprocess.TimeoutExpired:
        os.killpg(pgid, signal.SIGKILL)
        pytest.fail(f'SIGINT 뒤 {DOWN_TIMEOUT} s 안에 launch 가 안 끝남 (로그 {log_path})')
    left = []
    end = time.time() + 5.0
    while time.time() < end:
        left = group_pids(pgid)
        if not left:
            break
        time.sleep(0.2)
    if left:
        os.killpg(pgid, signal.SIGKILL)
    assert left == [], f'launch 가 끝난 뒤 남은 프로세스: {left}'
    end = time.time() + 10.0
    still = set()
    while time.time() < end:
        still = gone & set(names(probe))
        if not still:
            break
    assert not still, f'꺼진 뒤에도 ROS 그래프에 남은 노드: {sorted(still)}'
    assert proc.returncode in (0, -2, 130), f'launch 종료 코드 {proc.returncode} (로그 {log_path})'


@pytest.mark.parametrize('file,args,mission', CASES, ids=[c[0] for c in CASES])
def test_up_and_clean_shutdown(probe, tmp_path, file, args, mission):
    assert not (set(names(probe, 1.0)) & (BASE | MISSION_NODES)), '시작 전에 이미 주행 노드가 떠 있음'
    want = BASE | mission
    log_path = tmp_path / 'launch.log'
    with open(log_path, 'w') as log:
        proc = launch(file, args, log)
        try:
            wait_up(probe, proc, want)
            time.sleep(3.0)   # 뜬 직후 죽는 노드도 잡게 잠깐 더 본다
            seen = names(probe)
            dup = sorted({n for n in seen if seen.count(n) > 1})
            assert not dup, f'같은 이름 노드가 둘 이상: {dup}'
            assert want <= set(seen), f'뜬 뒤 죽은 노드: {sorted(want - set(seen))} (로그 {log_path})'
            extra = (MISSION_NODES - mission) & set(seen)
            assert not extra, f'이 런치에 없어야 할 미션 노드: {sorted(extra)}'
            assert proc.poll() is None
        finally:
            shut_down(probe, proc, want, log_path)


def test_second_launch_is_refused(probe, tmp_path):
    """주행 로직이 떠 있는데 또 띄우면 두 번째는 노드를 하나도 안 띄우고 끝나야 한다 (cmd_switch 둘 = 명령 둘)."""
    log1 = open(tmp_path / 'first.log', 'w')
    first = launch('lane.launch.py', [], log1)
    try:
        wait_up(probe, first, BASE)
        with open(tmp_path / 'second.log', 'w') as log2:
            second = launch('mission3_pedestrian.launch.py', [], log2)
            try:
                code = second.wait(timeout=20.0)
            except subprocess.TimeoutExpired:
                os.killpg(second.pid, signal.SIGKILL)
                pytest.fail('두 번째 launch 가 거절되지 않고 계속 돎')
        assert code != 0
        assert group_pids(second.pid) == []
        text = (tmp_path / 'second.log').read_text()
        assert '이미 떠 있' in text, text[-2000:]
        seen = names(probe, 1.0)
        assert 'pedestrian' not in seen
        assert seen.count('cmd_switch') == 1
    finally:
        shut_down(probe, first, BASE, tmp_path / 'first.log')
        log1.close()


def test_single_mission_go_starts_at_that_mission(probe, tmp_path):
    """mission3 런치에서 출발(SIGUSR2)하면 미션 3 시작점에서 주행 상태가 돼야 한다 (0 m 부터 차선 주행 X)."""
    states = []
    sub = probe.create_subscription(MissionState, '/ar/mission_state', states.append, 10)
    log = open(tmp_path / 'launch.log', 'w')
    proc = launch('mission3_pedestrian.launch.py', [], log)
    try:
        wait_up(probe, proc, BASE | {'pedestrian'})
        time.sleep(1.0)
        ds = [pid for pid, _, cmd in group_pids(proc.pid) if 'drive_signals.py' in cmd and 'ros2 launch' not in cmd]
        assert len(ds) == 1, group_pids(proc.pid)
        states.clear()
        os.kill(ds[0], signal.SIGUSR2)
        end = time.time() + 5.0
        while time.time() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
            if states and states[-1].run_state == MissionState.RUN_DRIVING:
                break
        assert states, '미션 상태가 안 옴'
        last = states[-1]
        assert last.run_state == MissionState.RUN_DRIVING
        assert 3 in (last.mission_id, last.next_mission_id)
        assert last.s >= 9.0, f's {last.s}: 미션 3 시작점(9.72)이 아니라 처음부터 출발함'
    finally:
        probe.destroy_subscription(sub)
        shut_down(probe, proc, BASE | {'pedestrian'}, tmp_path / 'launch.log')
        log.close()
