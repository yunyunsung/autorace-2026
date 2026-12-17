"""주차만 시험: 스위치 + 주차 노드, start_delay 초 뒤 가짜 미션 상태(미션 4 주행)로 출발.

limo_base 드라이버, 카메라, (있으면) 라이다는 따로 켜 둔다. tape_source: mask(기본)면 차선 노드
(ar_lane_perception, sl_prob 출력이 있는 엔진)도 켜 둔다 — 칸 선·시작선을 그 마스크로 본다. 차는 앞범퍼가 주차 구역 시작선 0.8~1.0 m 앞,
회랑 중앙에 똑바로 놓는다. 출발 전 start_delay 동안 camera_info·자이로 바이어스(정지 1초)를 받는다.

ros2 launch ar_parking parking_test.launch.py
ros2 launch ar_parking parking_test.launch.py image_compressed:=true start_delay:=5.0
ros2 launch ar_parking parking_test.launch.py record:=true   # ros2 bag 으로 park_<날짜시각> 에 녹화
"""
import datetime

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# 녹화 토픽: 재생·분석에 필요한 입력(odom·imu·scan·영상·camera_info)과
# 주차 노드 출력(/ar/cmd/parking, /parking/debug), 미션 상태, 스위치가 차로 내보낸 /limo/ack_cmd.
# 11/11 bag 5개 모두 /parking/debug 와 /ar/cmd/parking 이 빠져 있어 명시한다.
# HybridNets 차선·흰 가로선 마스크(tape_source: mask 의 입력)도 녹화해야 재생이 실차와 같아진다.
RECORD_TOPICS = [
    '/odom', '/imu', '/scan',
    '/camera/color/image_raw/compressed', '/camera/color/camera_info',
    '/ar/lane/ll_mask', '/ar/lane/sl_mask',
    '/ar/mission_state', '/ar/cmd/parking', '/parking/debug', '/limo/ack_cmd',
]


def generate_launch_description():
    delay = LaunchConfiguration('start_delay')
    record = LaunchConfiguration('record')
    stamp = datetime.datetime.now().strftime('%m%d_%H%M%S')
    return LaunchDescription([
        DeclareLaunchArgument('start_delay', default_value='3.0', description='출발 전 대기 [s]'),
        DeclareLaunchArgument('image_compressed', default_value='false',
                              description='true 면 /camera/color/image_raw/compressed 를 디코딩'),
        DeclareLaunchArgument('record', default_value='false',
                              description='true 면 ros2 bag 으로 park_<날짜시각> 에 녹화'),
        # ar_bringup mission_test.launch.py 와 같은 스위치 (미션 4 = MISSION 모드)
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_bringup'), 'config', 'cmd_switch.yaml'])]),
        Node(package='ar_parking', executable='parking_node', name='parking', output='screen',
             parameters=[
                 PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']),  # 카메라 (#28)
                 PathJoinSubstitution([FindPackageShare('ar_parking'), 'config', 'parking.yaml']),
                 {'image_compressed': ParameterValue(LaunchConfiguration('image_compressed'), value_type=bool)},
             ]),
        # 녹화 (record:=true): 분석·재생에 필요한 토픽을 park_<날짜시각> 폴더에
        ExecuteProcess(
            condition=IfCondition(record),
            cmd=['ros2', 'bag', 'record', '-o', 'park_' + stamp] + RECORD_TOPICS,
            output='screen'),
        TimerAction(period=delay, actions=[
            Node(package='ar_bringup', executable='fake_mission_state.py', name='fake_mission_state',
                 output='screen', arguments=['4']),
        ]),
    ])
