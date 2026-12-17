#!/usr/bin/env python3
"""정지 (ar.bash stop 과 같음): estop 으로 바로 세우고, 지금 미션(구간 밖이면 다음 미션) 시작점에서 다시 출발 대기.

  ros2 run ar_bringup stop.py      재출발: ros2 run ar_bringup go.py
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ar_drive_common import mission_signal, one_drive_signals, read_state, send  # noqa: E402


def main():
    found = one_drive_signals()
    if found is None:
        return 1
    pid, single = found
    send(pid, signal.SIGUSR1)   # 먼저 세운다 (cmd_switch 가 다음 주기에 0). go 가 풀어 준다
    if single is not None:
        mid = single
    else:
        import rclpy
        rclpy.init()
        node = rclpy.create_node('ar_stop')
        try:
            st = read_state(node, 3.0)
        finally:
            node.destroy_node()
            rclpy.shutdown()
        if st is None:
            print('정지 (estop). 미션 상태를 못 읽어 시작점 대기는 못 함', flush=True)
            return 1
        mid = st.mission_id or st.next_mission_id
        if not mid:
            print('정지 (estop). 이미 끝난 주행이라 시작점 대기 없음', flush=True)
            return 0
    time.sleep(0.05)
    send(pid, mission_signal(mid))
    print(f'정지 (미션 {mid} 시작점 대기). 재출발: ros2 run ar_bringup go.py', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
