"""go.py·stop.py 공용: 같은 ROS 도메인의 drive_signals 프로세스 찾기, 신호 보내기, 미션 상태 한 번 읽기."""
import os
import re
import signal
import time

PATTERN = re.compile(r'python3 \S*lib/ar_bringup/drive_signals\.py')


def find_drive_signals():
    """[(pid, 명령줄)] 같은 사용자·같은 ROS_DOMAIN_ID 만."""
    dom = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            if os.stat(f'/proc/{d}').st_uid != os.getuid():
                continue
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace').strip()
            if not PATTERN.search(cmd):
                continue
            with open(f'/proc/{d}/environ', 'rb') as f:
                env = dict(kv.split(b'=', 1) for kv in f.read().split(b'\0') if b'=' in kv)
        except OSError:
            continue
        if (env.get(b'ROS_DOMAIN_ID', b'0') or b'0').decode() == dom:
            out.append((int(d), cmd))
    return out


def one_drive_signals():
    """drive_signals 가 정확히 하나면 (pid, 단일 미션 번호 또는 None), 아니면 오류 글을 내고 None."""
    found = find_drive_signals()
    if not found:
        print('주행 노드가 안 떠 있습니다 (먼저 ros2 launch ar_bringup full.launch.py)', flush=True)
        return None
    if len(found) > 1:
        print('주행 노드(drive_signals)가 둘 이상입니다. 하나만 남기고 끄세요: '
              + ', '.join(str(p) for p, _ in found), flush=True)
        return None
    pid, cmd = found[0]
    m = re.search(r'--mission (\d)', cmd)
    return pid, (int(m.group(1)) if m else None)


def send(pid, sig):
    os.kill(pid, sig)


def mission_signal(n):
    return signal.SIGRTMIN + n


def read_state(node, timeout):
    """미션 상태 한 번 (없으면 None)."""
    import rclpy
    from ar_msgs.msg import MissionState
    got = []
    sub = node.create_subscription(MissionState, '/ar/mission_state', got.append, 10)
    end = time.monotonic() + timeout
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    return got[-1] if got else None
