"""M1 신호등 판정 시험: traffic_light 노드 + 가짜 미션 상태('주행 중, 미션 1').

카메라·인지(ar_lane_perception, 검출 출력이 있는 엔진)는 따로 켜 둔다.
스위치를 띄우지 않으므로 차는 움직이지 않는다. 실물 신호등을 들고 판정을 본다.

  ros2 launch ar_traffic_light traffic_light_test.launch.py
  ros2 topic echo /traffic_light/debug

초기화 확인 (가짜 미션 상태를 대기 ↔ 주행으로):
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 대기 (판정 멈춤·초기화)
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   # 다시 주행 (처음부터)

비상 출발 시험: blind_timeout:=10.0 cap_timeout:=30.0
미션 매니저와 같이 띄울 때: fake_state:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    over = {}
    for key in ('blind_timeout', 'cap_timeout'):
        v = LaunchConfiguration(key).perform(context)
        if v:
            over[key] = float(v)
    out = [
        Node(package='ar_traffic_light', executable='traffic_light_node', name='traffic_light',
             output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_traffic_light'), 'config', 'traffic_light.yaml']), over]),
    ]
    if LaunchConfiguration('fake_state').perform(context).lower() == 'true':
        out.append(Node(package='ar_bringup', executable='fake_mission_state.py', name='fake_mission_state',
                        output='screen', arguments=['1']))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fake_state', default_value='true',
                              description="가짜 미션 상태 '주행 중, 미션 1' 을 띄울지"),
        DeclareLaunchArgument('blind_timeout', default_value='',
                              description='비우면 YAML 값 (0 = 끔)'),
        DeclareLaunchArgument('cap_timeout', default_value='',
                              description='비우면 YAML 값 (0 = 끔)'),
        OpaqueFunction(function=nodes),
    ])
