"""autorace.launch.py(미션 매니저 + 스위치만, 나머지 노드는 끔)를 띄워 전체 흐름을 확인한다.

!! 이 시험은 /limo/ack_cmd 로 속도 0.4 를 낸다. 구동부(limo_base)가 켜진 로봇에서 돌리면 차가 움직이므로
!! ROS_DOMAIN_ID 를 바꿔(예: ROS_DOMAIN_ID=77 colcon test ...) 실제 장치와 떼어서 돌린다.

대기(정지) → /ar/start 후 차선 추종 → manual_next로 방지턱(5) 진입 후 속도 상한 0.2
테스트는 이름 순서(test_1, test_2, test_3)로 돌고, 띄운 프로세스를 같이 쓴다.
"""
import os
import time
import unittest

from ackermann_msgs.msg import AckermannDrive
from ar_msgs.msg import MissionState
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
from launch_testing.actions import ReadyToTest
import pytest
import rclpy
from std_msgs.msg import Empty

HERE = os.path.dirname(os.path.abspath(__file__))
LAUNCH = os.path.join(HERE, '..', 'launch', 'autorace.launch.py')


@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(LAUNCH),
            # 매니저·스위치 흐름만 본다: 차선 명령은 이 시험이 직접 보내므로 차선 추종·시작선·미션 노드는 끈다
            launch_arguments={'missions_file': os.path.join(HERE, 'missions_e2e.yaml'),
                              'use_lane_follower': 'false', 'use_start_line': 'false',
                              'use_missions': 'false'}.items()),
        ReadyToTest(),
    ])


class TestAutoraceFlow(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('e2e_probe')
        cls.out = None
        cls.state = None
        cls.node.create_subscription(AckermannDrive, '/limo/ack_cmd', cls._on_out, 10)
        cls.node.create_subscription(MissionState, '/ar/mission_state', cls._on_state, 10)
        cls.lane_pub = cls.node.create_publisher(AckermannDrive, '/ar/cmd/lane', 10)
        cls.start_pub = cls.node.create_publisher(Empty, '/ar/start', 10)
        cls.manual_pub = cls.node.create_publisher(Empty, '/ar/mission/manual_next', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_out(cls, msg):
        cls.out = msg

    @classmethod
    def _on_state(cls, msg):
        cls.state = msg

    def spin_for(self, sec):
        """spin하면서 차선 명령 (0.4, 0.1)을 50Hz로 보낸다."""
        end = time.time() + sec
        lane = AckermannDrive(speed=0.4, steering_angle=0.1)
        while time.time() < end:
            self.lane_pub.publish(lane)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def test_1_waiting_outputs_zero(self):
        self.spin_for(3.0)  # 노드가 뜨고 서로 찾을 때까지 대기
        self.assertIsNotNone(self.out)
        self.assertEqual(self.out.speed, 0.0)
        self.assertEqual(self.state.run_state, MissionState.RUN_WAITING)

    def test_2_start_follows_lane(self):
        self.start_pub.publish(Empty())
        self.spin_for(1.0)
        self.assertEqual(self.state.run_state, MissionState.RUN_DRIVING)
        self.assertAlmostEqual(self.out.speed, 0.4, places=3)

    def test_3_bump_caps_speed(self):
        self.manual_pub.publish(Empty())
        self.spin_for(1.0)
        self.assertEqual(self.state.mission_id, 5)
        self.assertAlmostEqual(self.out.speed, 0.2, places=3)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
