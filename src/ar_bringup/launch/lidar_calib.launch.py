"""라이다-카메라 BEV 정합 확인: ydlidar → lidar_points → lidar_overlay(/ar/lidar/overlay).

카메라, ar_lane_perception, ar_lane_planner(/ar/lane/bev) 는 따로 띄워 둔다.
라이다 드라이버나 lidar_points 가 이미 떠 있으면 start_lidar:=false / start_points:=false.
  ros2 launch ar_bringup lidar_calib.launch.py
장착값 조정: ros2 param set /lidar_points lidar_x 0.2 (또는 rqt_reconfigure)
결과 반영: ar_lidar/config/lidar_points.yaml 수정 후 ar_lidar 다시 빌드
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def cfg(pkg, name):
    return os.path.join(get_package_share_directory(pkg), "config", name)


def generate_launch_description():
    lidar = os.path.join(get_package_share_directory("ydlidar_ros2_driver"), "launch", "ydlidar.launch.py")
    return LaunchDescription([
        DeclareLaunchArgument("start_lidar", default_value="true"),
        DeclareLaunchArgument("start_points", default_value="true"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource([lidar]),
                                 condition=IfCondition(LaunchConfiguration("start_lidar"))),
        Node(package="ar_lidar", executable="lidar_points_node", name="lidar_points", output="screen",
             parameters=[cfg("ar_lidar", "lidar_points.yaml")],
             condition=IfCondition(LaunchConfiguration("start_points"))),
        Node(package="ar_lidar", executable="lidar_overlay_node", name="lidar_overlay", output="screen",
             parameters=[cfg("ar_lidar", "lidar_overlay.yaml")]),
    ])
