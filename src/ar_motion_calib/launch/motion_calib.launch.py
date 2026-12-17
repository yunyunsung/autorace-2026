"""측정 시험 하나: 스위치 + 가짜 미션 상태(미션 4 parking) + motion_calib 노드.

limo_base 드라이버(/odom, /imu, /limo/ack_cmd)는 따로 켜 둔다.
ros2 launch ar_motion_calib motion_calib.launch.py test:=circle speed:=0.2 steer:=-0.5
시험이 끝나면(결과 저장 후) launch 전체가 내려간다.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 이름: (기본값, 타입). 나머지 설정은 config/motion_calib.yaml
ARGS = {
    'test': ('circle', str),          # circle | stop | straight | turn
    'speed': ('0.2', float),          # [m/s], 음수 = 후진
    'steer': ('-0.5', float),         # [rad], + = 왼쪽
    'angle_deg': ('360.0', float),    # circle: 측정 회전량 / turn: 목표 회전
    'distance': ('1.25', float),      # straight: 거리 / stop: 정지 전 거리 / turn: 회전 전 직진
    'post_distance': ('0.10', float),  # turn: 회전 뒤 직진
    'lead_deg': ('0.0', float),       # turn: 조향을 일찍 푸는 각
}


def generate_launch_description():
    calib = Node(
        package='ar_motion_calib', executable='motion_calib_node', name='motion_calib',
        output='screen',
        parameters=[
            PathJoinSubstitution([FindPackageShare('ar_motion_calib'), 'config', 'motion_calib.yaml']),
            {k: ParameterValue(LaunchConfiguration(k), value_type=t) for k, (_, t) in ARGS.items()},
        ])
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=d) for k, (d, _) in ARGS.items()],
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare('ar_bringup'), 'launch', 'mission_test.launch.py'])),
            launch_arguments={'mission': '4'}.items()),
        calib,
        RegisterEventHandler(OnProcessExit(target_action=calib, on_exit=[EmitEvent(event=Shutdown())])),
    ])
