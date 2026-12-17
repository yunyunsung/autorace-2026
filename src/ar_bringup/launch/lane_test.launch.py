"""차선 주행만 시험 (미션 매니저 없이): 스위치 + 차선 계획/추종 + 가짜 미션 상태(미션 0 = LANE).

미션 매니저를 띄우지 않고, 가짜 미션 상태(미션 0)를 20Hz 로 흘려보내 cmd_switch 를 LANE 모드로 고정한다.
가짜 미션 상태는 '출발 전'(RUN_WAITING)으로 시작해 차는 서 있다 (그동안 자이로 바이어스 보정).
출발·정지는 가짜 미션 상태 노드에 신호로 준다:
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   출발 (RUN_DRIVING → /ar/cmd/lane 이 /limo/ack_cmd 로 나간다)
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/fake_mission_state.py'   정지
카메라·인지(ar_lane_perception)·구동부(limo_base)·라이다는 따로 켜 둔다.

  ros2 launch ar_bringup lane_test.launch.py
  ros2 launch ar_bringup lane_test.launch.py v_max:=0.6 status_log:=/tmp/status.jsonl
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def nodes(context):
    share = FindPackageShare('ar_bringup')
    # lane_follower 덮어쓰기 (비우면 YAML 그대로)
    over = {}
    v_max = LaunchConfiguration('v_max').perform(context)
    if v_max:
        over['v_max'] = float(v_max)
    log = LaunchConfiguration('status_log').perform(context)
    if log:
        over['status_log'] = log
    return [
        # 명령 선택: 미션 0 은 LANE 모드라 /ar/cmd/lane 을 그대로 통과시킨다
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch', output='screen',
             parameters=[PathJoinSubstitution([share, 'config', 'cmd_switch.yaml'])]),
        # 차선 계획 → 경로, 추종 → /ar/cmd/lane (RUN_DRIVING 일 때만 주행)
        Node(package='ar_lane_planner', executable='lane_planner_node', name='lane_planner',
             output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('ar_bringup'), 'config', 'vehicle.yaml']),  # 카메라 (#28)
                         PathJoinSubstitution(
                 [FindPackageShare('ar_lane_planner'), 'config', 'lane_planner.yaml'])]),
        Node(package='ar_lane_follower', executable='lane_follower_node', name='lane_follower',
             output='screen',
             parameters=[PathJoinSubstitution(
                 [FindPackageShare('ar_lane_follower'), 'config', 'lane_follower.yaml']), over]),
        # '출발 전 · 미션 0' 으로 시작. 신호(SIGUSR2)를 받으면 '주행 중' 으로 바꿔 출발
        Node(package='ar_bringup', executable='fake_mission_state.py', name='fake_mission_state',
             output='screen', arguments=['0', '--wait']),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('v_max', default_value='', description='최고 속도 [m/s]. 비우면 lane_follower.yaml'),
        DeclareLaunchArgument('status_log', default_value='',
                              description='lane_follower 상태 JSON 줄 파일 (fps·지연·IMU 확인용). 비우면 안 남김'),
        OpaqueFunction(function=nodes),
    ])
