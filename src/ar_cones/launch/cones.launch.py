"""라바콘 미션 노드.

대회 (미션 매니저·main 의 ar_cmd_switch 와 같이, 라이다·lidar_points 는 따로):
  ros2 launch ar_cones cones.launch.py
단독 실차 시험 (라이다 드라이버 + lidar_points + ar_cmd_switch + 가짜 미션 상태(미션 8)를 같이 띄움, 구동부는 따로):
  ros2 launch ar_cones cones.launch.py standalone:=true debug_image:=true
  ros2 topic pub --once /ar/cones/enable std_msgs/Bool "{data: true}"     # 출발 (false 면 정지)
  ros2 run rqt_image_view rqt_image_view /cones/bev
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def cfg(pkg, name):
    return os.path.join(get_package_share_directory(pkg), "config", name)


def setup(context):
    standalone = LaunchConfiguration("standalone").perform(context) == "true"
    debug_image = LaunchConfiguration("debug_image").perform(context) == "true"
    over = {"standalone": standalone, "debug_image": debug_image}
    actions = [Node(package="ar_cones", executable="cones_node", name="cones", output="screen",
                    parameters=[cfg("ar_cones", "cones.yaml"), over])]
    if standalone:
        lidar = os.path.join(get_package_share_directory("ydlidar_ros2_driver"), "launch", "ydlidar.launch.py")
        actions += [
            IncludeLaunchDescription(PythonLaunchDescriptionSource([lidar])),
            Node(package="ar_lidar", executable="lidar_points_node", name="lidar_points", output="screen",
                 parameters=[cfg("ar_lidar", "lidar_points.yaml")]),
        ]
        # 스위치는 미션 8(cones)이 MISSION 모드일 때 /ar/cmd/cones 를 그대로 보낸다. 그래서 가짜 미션 상태로 미션 8 을 준다.
        # 출발·정지는 이 노드의 enable_topic(standalone)이 정한다. 출발 전에는 명령이 없어 스위치가 정지를 낸다.
        # cmd_switch:=false → 이미 떠 있는 스위치·미션 상태를 쓴다
        if LaunchConfiguration("cmd_switch").perform(context) == "true":
            actions += [
                Node(package="ar_cmd_switch", executable="cmd_switch_node", name="cmd_switch", output="screen",
                     parameters=[cfg("ar_bringup", "cmd_switch.yaml")]),
                Node(package="ar_bringup", executable="fake_mission_state.py", name="fake_mission_state",
                     output="screen", arguments=["8"]),
            ]
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("standalone", default_value="false"),
        DeclareLaunchArgument("debug_image", default_value="false"),
        DeclareLaunchArgument("cmd_switch", default_value="true"),
        OpaqueFunction(function=setup),
    ])
