#!/usr/bin/env python3
"""가짜 미션 상태: '주행 중, 미션 <번호>'를 20Hz로 계속 보낸다. 미션 노드 하나만 시험할 때 쓴다.

ros2 run ar_bringup fake_mission_state.py 7
ros2 run ar_bringup fake_mission_state.py 0 --wait   # '출발 전'(RUN_WAITING)으로 시작, SIGUSR2 받으면 주행

신호 (ros2 topic pub 은 ROS 환경 로드·발견에 1~3초 걸려서, 출발·정지는 신호로 바로 바꾼다)
  SIGUSR2  주행 (RUN_DRIVING)     pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'
  SIGUSR1  정지 (RUN_WAITING)     pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'
"""
import signal
import sys

from ar_msgs.msg import MissionState
import rclpy
from rclpy.executors import ExternalShutdownException


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)
    wait = '--wait' in args
    args = [a for a in args if a != '--wait']
    if len(args) < 2:
        print('사용법: fake_mission_state.py <미션 번호 0~8> [--wait]')
        return 1
    mission_id = int(args[1])
    rclpy.init()
    node = rclpy.create_node('fake_mission_state')
    pub = node.create_publisher(MissionState, '/ar/mission_state', 10)
    state = {'run': MissionState.RUN_WAITING if wait else MissionState.RUN_DRIVING}

    def on_signal(signum, _frame):
        state['run'] = MissionState.RUN_DRIVING if signum == signal.SIGUSR2 else MissionState.RUN_WAITING

    signal.signal(signal.SIGUSR1, on_signal)
    signal.signal(signal.SIGUSR2, on_signal)
    logged = {'run': None}

    def tick():
        m = MissionState()
        m.header.stamp = node.get_clock().now().to_msg()
        m.run_state = state['run']
        m.mission_id = mission_id
        m.mission_name = f'fake_{mission_id}'
        m.last_transition = 'fake'
        pub.publish(m)
        if logged['run'] != state['run']:
            logged['run'] = state['run']
            node.get_logger().info(
                f'mission {mission_id}: {"DRIVING" if state["run"] == MissionState.RUN_DRIVING else "WAITING"}')

    node.create_timer(0.05, tick)
    node.get_logger().info(f'publishing fake mission {mission_id} at 20 Hz (go: SIGUSR2, stop: SIGUSR1)')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
