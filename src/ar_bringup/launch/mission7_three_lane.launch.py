"""미션 7 3차선 정적 장애물 하나만 (ar.bash up7 과 같은 구성): autorace.launch.py mission:=7.

띄우는 것: 미션 매니저(순서표 = 미션 7 한 줄) + 스위치 + 차선 경로·추종 + 흰 시작선 + lidar_points, static_obstacle, fork_sign(설치돼 있으면).
차는 미션 7 시작점(흰 시작선 0.5~1 m 앞)에 놓는다. 출발할 때마다 그 미션 시작점에서 다시 시작하고, 미션이 끝나면 선다.

  ros2 launch ar_bringup mission7_three_lane.launch.py
  ros2 launch ar_bringup mission7_three_lane.launch.py sensors:=true   # 카메라·인지·구동부·라이다도 (떠 있는 것은 그대로)
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발 (미션 7 시작점에서)
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지

autorace.launch.py 의 다른 인자(odom_topic, use_start_line 등)도 그대로 넘길 수 있다. 끌 때는 Ctrl-C.
"""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'autorace.launch.py')),
        launch_arguments={'mission': '7'}.items())])
