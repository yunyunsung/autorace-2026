"""cmd_switch_node가 SIGINT/SIGTERM을 받으면 끝나기 전 마지막 /limo/ack_cmd는 정지(0)여야 한다.

limo_base가 마지막 명령을 유지한다면 Ctrl+C 뒤에도 차가 계속 가므로 꼭 필요하다.
"""
import os
import signal
import subprocess
import time

from ackermann_msgs.msg import AckermannDrive
from ar_msgs.msg import MissionState
import pytest
import rclpy

EXE = os.environ.get('CMD_SWITCH_EXE', '')


def _run(sig):
    proc = subprocess.Popen([EXE], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    rclpy.init()
    node = rclpy.create_node('shutdown_probe')
    got = []
    node.create_subscription(AckermannDrive, '/limo/ack_cmd', lambda m: got.append(m.speed), 50)
    state_pub = node.create_publisher(MissionState, '/ar/mission_state', 10)
    lane_pub = node.create_publisher(AckermannDrive, '/ar/cmd/lane', 10)
    try:
        end = time.time() + 3.0
        while time.time() < end:
            state_pub.publish(MissionState(run_state=MissionState.RUN_DRIVING, mission_id=0))
            lane_pub.publish(AckermannDrive(speed=0.4, steering_angle=0.1))
            rclpy.spin_once(node, timeout_sec=0.02)
        assert got and abs(got[-1] - 0.4) < 1e-3, f'not driving before signal: {got[-3:]}'
        proc.send_signal(sig)
        end = time.time() + 2.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        proc.wait(timeout=5)
        assert got[-1] == 0.0, f'last command after {sig.name} was {got[-1]}'
    finally:
        if proc.poll() is None:
            proc.kill()
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('sig', [signal.SIGINT, signal.SIGTERM])
def test_sends_stop_on_signal(sig):
    assert EXE, 'CMD_SWITCH_EXE not set'
    _run(sig)
