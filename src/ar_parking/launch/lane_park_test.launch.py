"""차선 주행 → 주차 자동 전환 시험: 미션 매니저(주차 하나만 있는 순서표) + 스위치 + 차선 계획/추종 + 주차.

출발(/ar/start) 뒤 미션 0(차선 주행, LANE 모드)으로 달리다가 미션 4(주차, MISSION 모드)로 넘어간다.
  - 거리: odom 주행 거리가 park_dist [m] 를 넘으면 자동 진입 (park_dist 를 비우면 거리로는 안 넘어감)
  - 수동: /ar/mission/manual_next (pkill -HUP -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py') 로 바로 진입
주차가 끝나면(/ar/mission/parking/done) RUN_FINISHED 로 정지. 주차 노드는 진입한 순간의 방향으로 직진하며
시작선을 찾으므로, 직선 위에서 주차구역 시작선 1~2 m 앞일 때 넘어가야 한다.
진입할 때 미션 매니저 로그에 s(그때까지 주행 거리)가 남는다: 수동 진입 때 s 를 다음 park_dist 로 쓴다.

출발·정지·다음은 drive_signals.py 에 신호로 준다 (pkill -USR2 / -USR1 / -HUP -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py').
카메라·인지·구동부·라이다는 따로 켜 둔다.

  ros2 launch ar_parking lane_park_test.launch.py park_dist:=6.2 v_max:=0.6
"""
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NO_DIST = 1.0e6   # park_dist 를 비우면: 거리로는 사실상 진입하지 않음 (수동만)


def nodes(context):
    dist = LaunchConfiguration('park_dist').perform(context)
    s_start = float(dist) if dist else NO_DIST
    # 주차 하나만 있는 순서표. s_start 를 넘으면 진입(force_entry_after 0), 끝은 done (최대 90초)
    fd, missions = tempfile.mkstemp(prefix='missions_lane_park_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('missions:\n'
                f'  - {{id: 4, name: parking, s_start: {s_start}, entry_window: [0.5, 0.5], '
                'force_entry_after: 0.0, exit: done, max_duration: 90.0}\n')

    over = {}
    v_max = LaunchConfiguration('v_max').perform(context)
    if v_max:
        over['v_max'] = float(v_max)
    log = LaunchConfiguration('status_log').perform(context)
    if log:
        over['status_log'] = log
    compressed = LaunchConfiguration('image_compressed').perform(context).lower() == 'true'

    return [
        Node(package='ar_mission_manager', executable='mission_manager_node', name='mission_manager',
             output='screen', parameters=[{'missions_file': missions}]),
        # 미션 0 = LANE (/ar/cmd/lane), 미션 4 = MISSION (/ar/cmd/parking)
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'cmd_switch.yaml'])]),
        Node(package='ar_lane_planner', executable='lane_planner_node', name='lane_planner', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']),  # 카메라 (#28)
                         PathJoinSubstitution(
                 [FindPackageShare('ar_lane_planner'), 'config', 'lane_planner.yaml'])]),
        Node(package='ar_lane_follower', executable='lane_follower_node', name='lane_follower', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_lane_follower'), 'config', 'lane_follower.yaml']), over]),
        Node(package='ar_parking', executable='parking_node', name='parking', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']),
                         PathJoinSubstitution([FindPackageShare('ar_parking'), 'config', 'parking.yaml']),
                         {'image_compressed': compressed}]),
        Node(package='ar_bringup', executable='drive_signals.py', name='drive_signals', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('park_dist', default_value='',
                              description='출발 뒤 이 주행 거리 [m] 에서 주차로 진입. 비우면 수동(manual_next)만'),
        DeclareLaunchArgument('v_max', default_value='', description='차선 주행 최고 속도 [m/s]. 비우면 YAML'),
        DeclareLaunchArgument('status_log', default_value='', description='lane_follower 상태 JSON 줄 파일'),
        DeclareLaunchArgument('image_compressed', default_value='false',
                              description='true 면 주차 노드가 /camera/color/image_raw/compressed 를 디코딩'),
        OpaqueFunction(function=nodes),
    ])
