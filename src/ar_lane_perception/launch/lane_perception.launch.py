"""차선 인지 노드. 설정은 config/lane_perception.yaml, 인자로 준 값만 덮어쓴다.
  ros2 launch ar_lane_perception lane_perception.launch.py model:=yolop publish_overlay:=true
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

OVERRIDES = ("model", "publish_overlay", "timing_csv", "allow_aspect_mismatch")


def node(context):
    over = {}
    for k in OVERRIDES:
        v = LaunchConfiguration(k).perform(context)
        if v:
            over[k] = v.lower() == "true" if v.lower() in ("true", "false") else v
    cfg = os.path.join(get_package_share_directory("ar_lane_perception"), "config", "lane_perception.yaml")
    return [Node(package="ar_lane_perception", executable="lane_perception_node", name="lane_perception_node",
                 output="screen", parameters=[cfg, over])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value="") for k in OVERRIDES]
                             + [OpaqueFunction(function=node)])
