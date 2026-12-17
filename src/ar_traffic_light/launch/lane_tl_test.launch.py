"""차선 주행 → M1 신호등 정지·출발 시험: 미션 매니저(M1 하나만 있는 순서표) + 스위치 + 차선 계획/추종
+ traffic_light(판정) + 정지선 노드(ar_pedestrian 의 pedestrian_node 를 M1 설정으로).

출발(/ar/start) 뒤 미션 0(차선 주행)으로 달리다가 미션 1(LANE_MISSION_SPEED)로 넘어간다.
  - 거리: odom 주행 거리가 tl_dist [m] 를 넘으면 진입. 정지선 1 m 이상 앞에서 넘어가게 둔다
  - 수동: /ar/mission/manual_next 로 바로 진입
M1 에서는 차선 노드가 조향하고 정지선 노드가 속도 상한(/ar/speed_limit/traffic_light)을 낸다.
정지선에 완전히 선 뒤 /traffic_light/go 가 true(초록)면 출발하고 done → RUN_FINISHED 로 정지.
다가가는 중에 이미 초록이어도 정지선에 한 번 선 뒤에 출발한다. 출발한 뒤에는 빨강으로 바뀌어도 서지 않는다.

정지선 노드 설정은 ar_pedestrian/config/pedestrian.yaml 을 읽고 config/traffic_light_stop.yaml 로 M1 값만 덮어쓴다.
카메라·인지(ar_lane_perception, sl_prob·검출 출력이 있는 엔진)·구동부는 따로 켜 둔다.

  ros2 launch ar_traffic_light lane_tl_test.launch.py tl_dist:=1.0 v_max:=0.4
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지
  pkill -HUP  -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 지금 M1 진입
  ros2 topic echo /traffic_light/debug        # 신호등 판정
  ros2 topic echo /traffic_light_stop/debug   # 정지선·속도 상한
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NO_DIST = 1.0e6   # tl_dist 를 비우면: 거리로는 사실상 진입하지 않음 (수동만)

# 시험 순서표의 s 는 실제 코스 거리가 아니라서 사전값(stop_line_s)은 끈다
TEST_OVERRIDE = {'stop_line_s': 0.0}


def stop_params():
    """M1 정지선 노드 파라미터 = pedestrian.yaml(M3) + traffic_light_stop.yaml(M1 덮어쓰기) + 시험용."""
    with open(os.path.join(get_package_share_directory('ar_pedestrian'), 'config', 'pedestrian.yaml')) as f:
        params = yaml.safe_load(f)['pedestrian']['ros__parameters']
    with open(os.path.join(get_package_share_directory('ar_traffic_light'), 'config', 'traffic_light_stop.yaml')) as f:
        params.update(yaml.safe_load(f)['traffic_light_stop']['ros__parameters'])
    params.update(TEST_OVERRIDE)
    return params


def nodes(context):
    dist = LaunchConfiguration('tl_dist').perform(context)
    s_start = float(dist) if dist else NO_DIST
    # M1 하나만 있는 순서표. s_start 를 넘으면 진입(force_entry_after 0), 끝은 done (최대 60초)
    fd, missions = tempfile.mkstemp(prefix='missions_lane_tl_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('missions:\n'
                f'  - {{id: 1, name: traffic_light, s_start: {s_start}, entry_window: [0.5, 0.5], '
                'force_entry_after: 0.0, exit: done, max_duration: 60.0}\n')

    over = {}
    v_max = LaunchConfiguration('v_max').perform(context)
    if v_max:
        over['v_max'] = float(v_max)
    tl_over = {}
    for key in ('blind_timeout', 'cap_timeout'):
        v = LaunchConfiguration(key).perform(context)
        if v:
            tl_over[key] = float(v)

    return [
        Node(package='ar_mission_manager', executable='mission_manager_node', name='mission_manager',
             output='screen', parameters=[{'missions_file': missions}]),
        # 미션 0 = LANE (/ar/cmd/lane), 미션 1 = LANE_MISSION_SPEED (/ar/speed_limit/traffic_light)
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'cmd_switch.yaml'])]),
        Node(package='ar_lane_planner', executable='lane_planner_node', name='lane_planner', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']),  # 카메라 (#28)
                         PathJoinSubstitution(
                 [FindPackageShare('ar_lane_planner'), 'config', 'lane_planner.yaml'])]),
        Node(package='ar_lane_follower', executable='lane_follower_node', name='lane_follower', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_lane_follower'), 'config', 'lane_follower.yaml']), over]),
        Node(package='ar_traffic_light', executable='traffic_light_node', name='traffic_light', output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_traffic_light'), 'config', 'traffic_light.yaml']), tl_over]),
        Node(package='ar_pedestrian', executable='pedestrian_node', name='traffic_light_stop', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']), stop_params()]),
        Node(package='ar_bringup', executable='drive_signals.py', name='drive_signals', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tl_dist', default_value='',
                              description='출발 뒤 이 주행 거리 [m] 에서 M1 로 진입. 비우면 수동(manual_next)만'),
        DeclareLaunchArgument('v_max', default_value='', description='차선 주행 최고 속도 [m/s]. 비우면 YAML'),
        DeclareLaunchArgument('blind_timeout', default_value='', description='비우면 YAML 값 (0 = 끔)'),
        DeclareLaunchArgument('cap_timeout', default_value='', description='비우면 YAML 값 (0 = 끔)'),
        OpaqueFunction(function=nodes),
    ])
