"""공통 조향 실차 시험: path_tracker_test_node + ar_cmd_switch + 가짜 미션 상태(미션 7 three_lane, MISSION 모드).

시험 노드는 /ar/cmd/three_lane 으로 내고, 스위치는 미션 7 이 MISSION 모드라 그 명령을 그대로 /limo/ack_cmd 로 보낸다.

구동부(limo_base_ackerman.launch.py)는 따로 켠다. 출발: ros2 topic pub --once /ar/path_test/start std_msgs/Empty
  ros2 launch ar_path_tracker path_tracker_test.launch.py path_type:=lane_change offset:=0.55 k_gain:=2.9
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TEST_ARGS = ("path_type", "length", "offset")
TRACKER_ARGS = ("speed", "lookahead", "k_gain", "steer_scale")


def cfg(pkg, name):
    return os.path.join(get_package_share_directory(pkg), "config", name)


def nodes(context):
    over = {}
    for k in TEST_ARGS + TRACKER_ARGS:
        v = LaunchConfiguration(k).perform(context)
        if v:
            key = k if k in TEST_ARGS else "path_tracker." + k
            over[key] = v if k == "path_type" else float(v)
    return [
        Node(package="ar_path_tracker", executable="path_tracker_test_node", name="path_tracker_test",
             output="screen",
             parameters=[cfg("ar_path_tracker", "path_tracker.yaml"), cfg("ar_path_tracker", "path_tracker_test.yaml"),
                         over]),
        Node(package="ar_cmd_switch", executable="cmd_switch_node", name="cmd_switch", output="screen",
             parameters=[cfg("ar_bringup", "cmd_switch.yaml")]),
        Node(package="ar_bringup", executable="fake_mission_state.py", name="fake_mission_state",
             output="screen", arguments=["7"]),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value="") for k in TEST_ARGS + TRACKER_ARGS]
        + [OpaqueFunction(function=nodes)])
