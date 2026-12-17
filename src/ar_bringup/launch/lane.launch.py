"""미션 없이 기본 차선 주행만 (ar.bash up9 와 같은 구성): autorace.launch.py mission:=lane.

띄우는 것: 미션 매니저(순서표 = 0 m 부터 끝없는 차선 구간) + 스위치 + 차선 경로·추종 + 흰 시작선.
미션 노드·라이다 점은 안 띄운다. 출발할 때마다 처음(0 m)부터 다시.

  ros2 launch ar_bringup lane.launch.py
  ros2 launch ar_bringup lane.launch.py sensors:=true   # 카메라·인지·구동부·라이다도 (떠 있는 것은 그대로)
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지

미션 매니저 없이 가짜 미션 상태로 보는 예전 시험은 lane_test.launch.py. 끌 때는 Ctrl-C.
"""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'autorace.launch.py')),
        launch_arguments={'mission': 'lane'}.items())])
