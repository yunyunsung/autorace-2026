"""라바콘만 시험 (미션 매니저 없이): 스위치 + lidar_points + cones_node + 가짜 미션 상태(미션 8 = MISSION).

미션 매니저를 띄우지 않고, 가짜 미션 상태(미션 8)를 20Hz 로 흘려보내 cmd_switch 가 /ar/cmd/cones 를 그대로 내보내게 한다.
cones_node 는 대회와 같은 모드(/ar/mission_state 가 미션 8 + RUN_DRIVING 일 때만 명령)로 띄운다.
가짜 미션 상태는 '출발 전'(RUN_WAITING)으로 시작해 차는 서 있다. 출발·정지는 신호로 준다:
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   출발 (RUN_DRIVING → /ar/cmd/cones 가 /limo/ack_cmd 로 나간다)
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   정지
라이다 드라이버(ydlidar)와 구동부(limo_base)는 따로 켜 둔다.

  ros2 launch ar_cones cones_test.launch.py
  ros2 launch ar_cones cones_test.launch.py speed:=0.8 lookahead:=0.4
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TRACKER_ARGS = ("speed", "lookahead", "steer_scale")


def cfg(pkg, name):
    return os.path.join(get_package_share_directory(pkg), "config", name)


def nodes(context):
    # cones 덮어쓰기 (비우면 cones.yaml 그대로)
    over = {"debug_image": LaunchConfiguration("debug_image").perform(context) == "true"}
    for k in TRACKER_ARGS:
        v = LaunchConfiguration(k).perform(context)
        if v:
            over["path_tracker." + k] = float(v)
    return [
        # 명령 선택: 미션 8 은 MISSION 모드라 /ar/cmd/cones 를 그대로 통과시킨다
        Node(package="ar_cmd_switch", executable="cmd_switch_node", name="cmd_switch", output="screen",
             parameters=[cfg("ar_bringup", "cmd_switch.yaml")]),
        # /scan → base_link 점 /ar/lidar/points_base
        Node(package="ar_lidar", executable="lidar_points_node", name="lidar_points", output="screen",
             parameters=[cfg("ar_lidar", "lidar_points.yaml")]),
        # 라이다 점 → 중심선 → /ar/cmd/cones (미션 8 + RUN_DRIVING 일 때만)
        Node(package="ar_cones", executable="cones_node", name="cones", output="screen",
             parameters=[cfg("ar_cones", "cones.yaml"), over]),
        # '출발 전 · 미션 8' 로 시작. 신호(SIGUSR2)를 받으면 '주행 중' 으로 바꿔 출발
        Node(package="ar_bringup", executable="fake_mission_state.py", name="fake_mission_state",
             output="screen", arguments=["8", "--wait"]),
    ]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value="", description=f"path_tracker.{k}. 비우면 cones.yaml")
         for k in TRACKER_ARGS]
        + [DeclareLaunchArgument("debug_image", default_value="true",
                                 description="/cones/bev 그림 (구독자가 있을 때만 그린다. 녹화한 bag 은 bag_video.py 로 영상)"),
           OpaqueFunction(function=nodes)])
