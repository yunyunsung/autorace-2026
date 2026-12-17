#!/usr/bin/env python3
"""출발 (ar.bash go 와 같음): drive_signals 에 SIGUSR2 → 미션 상태가 주행(run_state 1)이 될 때까지 최대 3번.

  ros2 run ar_bringup go.py
단일 미션 런치(missionN_*.launch.py, lane.launch.py)는 drive_signals 가 그 미션 시작점에 세운 뒤 출발한다.
"""
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from ar_drive_common import one_drive_signals, read_state, send  # noqa: E402


def main():
    found = one_drive_signals()
    if found is None:
        return 1
    pid, _ = found
    send(pid, signal.SIGUSR2)   # 먼저 보낸다 (ROS 를 띄우는 1 초를 기다리지 않게). 확인은 그 뒤
    import rclpy
    rclpy.init()
    node = rclpy.create_node('ar_go')
    try:
        for i in range(1, 4):
            end = time.monotonic() + 3.0
            st = None
            while time.monotonic() < end:
                st = read_state(node, 0.5)
                if st is not None and st.run_state in (1, 2):
                    break
            if st is not None and st.run_state == 1:
                print(f'출발 (미션 {st.mission_id or st.next_mission_id}, s {st.s:.2f} m)', flush=True)
                return 0
            if st is not None and st.run_state == 2:
                print('이미 끝난 주행입니다 (런치를 다시 띄우세요)', flush=True)
                return 1
            print(f'출발 신호가 안 먹힘 (run_state {st.run_state if st else "?"}), 다시 보냄 ({i}/3)', flush=True)
            send(pid, signal.SIGUSR2)
        print('출발 실패! (미션 매니저 로그를 보세요)', flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
