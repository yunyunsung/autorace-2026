"""전체 주행: 미션 매니저 + plan switch + control(차선 추종) + 스위치 + 흰 시작선 + 미션 노드.

  ros2 launch ar_bringup autorace.launch.py                 # 대회 전체 (미션 순서표 전부)
  ros2 launch ar_bringup autorace.launch.py mission:=3      # 미션 3 하나만 (= mission3_pedestrian.launch.py)
  ros2 launch ar_bringup autorace.launch.py mission:=lane   # 미션 없이 차선 주행만 (= lane.launch.py)
  ros2 launch ar_bringup autorace.launch.py sensors:=true   # 카메라·인지·구동부·라이다까지 (= full.launch.py)
  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 출발
  pkill -USR1 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'   # 정지 (재출발은 다시 -USR2)

띄우면 정지 상태(RUN_WAITING)로 기다린다. 하드웨어와 인지는 따로 먼저 켠다 (ar_bringup README 0절):
카메라(ar_lane_perception camera.launch.py), 인지(lane_perception.launch.py, sl·검출 출력 엔진),
구동부(limo_base_ackerman), 라이다(ydlidar, configure → activate).

토픽 흐름 (미션 노드는 모두 /ar/mission_state 를 보고 자기 미션 + RUN_DRIVING 일 때만 명령을 낸다):
  mission_manager  ← /odom, /ar/start, /ar/perception/start_line, /ar/mission/<이름>/done  → /ar/mission_state
  cmd_switch       ← /ar/cmd/lane, /ar/cmd/<이름>, /ar/speed_limit/<이름>, /ar/estop       → /limo/ack_cmd (유일)
  lane_planner → /ar/lane/path → plan_switch → /ar/plan/path → lane_follower(control) → /ar/cmd/lane
     plan_switch 는 미션 번호마다 출처 표(ar_plan_switch/config/plan_switch.yaml)대로 차선 또는 /ar/plan/<이름> 을 고른다.
     지금 표는 전부 lane: 미션 노드가 경로로 옮겨 오기 전이라 미션 명령은 아직 cmd_switch 가 고른다 (점진 전환).
  slow_zone        ← /ar/mission_state                                                       → /ar/control/slow (M5·M6)
  control 은 /ar/control/stop·slow (경로로 못 하는 동작) 를 받는다. 설계: docs/superpowers/specs/2026-11-15-plan-switch-control-design.md
  start_line       ← /ar/lane/sl_mask, /odom                                                → /ar/perception/start_line
  lidar_points     ← /scan                                                                  → /ar/lidar/points_base
  M5 방지턱·M6 서행 유도선  노드 없음: 스위치가 차선 명령 속도를 0.2 로 자름 (LANE_SPEED_CAP)
  M3 pedestrian           → /ar/speed_limit/pedestrian, /ar/mission/pedestrian/done        (LANE_MISSION_SPEED)
  M7 static_obstacle      → /ar/cmd/three_lane, /ar/mission/three_lane/done               (MISSION)
     fork_sign            ← 검출·원본 영상 (M7 동안) → /ar/perception/fork_signs (M7 의 갈림길 표지판 입력)
  M2 갈림길               노드 없음: M7 이 표지판 방향 차선으로 섬 앞까지 데려다 놓고, 차선 추종으로 감 (LANE)
  M8 cones                → /ar/cmd/cones (거리로 끝남)                                    (MISSION)
  M1 traffic_light        → /traffic_light/go (판정) → traffic_light_stop                  (LANE_MISSION_SPEED)
     traffic_light_stop   → /ar/speed_limit/traffic_light, /ar/mission/traffic_light/done
  M4 parking              → /ar/cmd/parking, /ar/mission/parking/done → RUN_FINISHED      (MISSION)

mission:=1..8 / lane 이면 미션 순서표를 그 미션 한 줄(lane 은 끝없는 차선 구간)로 만들어 쓰고(ar.bash up1~up9 와 같은 표),
그 미션 노드만 띄운다. 출발(SIGUSR2) 때마다 drive_signals 가 먼저 /ar/mission/set 으로 그 미션 시작점에 세운 뒤 출발한다.

좀비·중복 방지: 같은 ROS 도메인에 주행 노드(cmd_switch 등)가 이미 떠 있으면 아무것도 띄우지 않고 끝난다
(명령을 내는 노드가 둘이 되면 /limo/ack_cmd 가 섞인다). 센서는 이미 떠 있으면 그대로 쓰고 새로 안 띄운다.
Ctrl-C(SIGINT) 하면 launch 가 자식을 SIGINT → (5 s) SIGTERM → (5 s) SIGKILL 로 정리한다. launch 자체를 SIGKILL 하면
자식이 고아로 남으니 끌 때는 SIGINT 를 쓴다 (ar.bash 는 프로세스 그룹 전체에 보낸다).

미션 패키지는 실행 때 FindPackageShare 로만 찾는다 (ar_bringup package.xml 에 넣으면 미션 패키지들의
exec_depend ar_bringup 과 순환이 된다). 빌드가 안 된 패키지가 있으면 launch 가 시작하지 않는다.
"""
import os
import re

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 미션 번호 → 그 미션에 필요한 노드 이름. 표에 없는 미션(2 갈림길·5 방지턱·6 서행 유도선)은 차선 쪽 노드(slow_zone 등)로 된다
MISSION_NODES = {
    1: {'traffic_light', 'traffic_light_stop'},
    3: {'pedestrian'},
    4: {'parking'},
    7: {'lidar_points', 'static_obstacle', 'fork_sign'},
    8: {'lidar_points', 'cones'},
}
# 차선만(lane): 미션 2(갈림길 = 차선 주행 모드)를 0 m 부터 끝없이. ar.bash up9 와 같은 표
LANE_TABLE = {'missions': [{'id': 2, 'name': 'fork', 's_start': 0.0, 'entry_window': [0.0, 0.0],
                            'force_entry_after': 0.0, 'exit': 'distance', 'length': 100000.0}]}
# 준비 확인이 꼭 보는 주행 노드 (차선·시작선을 끈 런치에서도 있는 것)
BASE_NODES = {'mission_manager', 'cmd_switch', 'drive_signals'}
# 같은 도메인에 하나라도 떠 있으면 새로 안 띄우는 주행 노드 (명령 경로)
DRIVE_NODES = ('mission_manager', 'cmd_switch', 'drive_signals', 'lane_follower', 'fake_mission_state')
# 센서: (이름, 이미 떠 있는지 보는 명령줄 패턴)
SENSORS = (('camera', r'orbbec_camera'), ('perception', r'lane_perception_node'),
           ('base', r'limo_ackerman_base'), ('lidar', r'ydlidar_ros2_driver_node'))


def check_mode(mode):
    if mode in ('all', 'lane') or (mode.isdigit() and 1 <= int(mode) <= 8):
        return mode
    raise ValueError(f'mission 은 all, lane, 1~8 중 하나: {mode!r}')


def mission_nodes(mode):
    """이 모드에서 띄울 미션 노드 이름."""
    mode = check_mode(mode)
    if mode == 'all':
        return set().union(*MISSION_NODES.values())
    if mode == 'lane':
        return set()
    return set(MISSION_NODES.get(int(mode), set()))


def write_missions(mode, src, out):
    """미션 순서표 만들기: all = 그대로, 1~8 = 그 미션 한 줄 (흰 선 위치표·미리 시작 거리는 그대로), lane = 끝없는 차선."""
    mode = check_mode(mode)
    with open(src) as f:
        doc = yaml.safe_load(f)
    if mode == 'all':
        out_doc = doc
    elif mode == 'lane':
        out_doc = LANE_TABLE
    else:
        table = [m for m in doc['missions'] if m['id'] == int(mode)]
        if not table:
            raise ValueError(f'{src} 에 미션 {mode} 이 없습니다')
        out_doc = {'missions': table}
        out_doc.update({k: doc[k] for k in ('lines', 'line_snap_gate', 'approach') if k in doc})
    with open(out, 'w') as f:
        yaml.safe_dump(out_doc, f, default_flow_style=None, allow_unicode=True)
    return out


def _same_domain_procs(pattern):
    """같은 사용자·같은 ROS_DOMAIN_ID 에서 명령줄이 pattern 에 맞는 프로세스 [(pid, 명령줄)]. 자기 자신 제외."""
    rx = re.compile(pattern)
    me, uid = os.getpid(), os.getuid()
    dom = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
    hits = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            if os.stat(f'/proc/{d}').st_uid != uid:
                continue
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
            if not rx.search(cmd) or 'ros2 launch' in cmd:
                continue
            with open(f'/proc/{d}/environ', 'rb') as f:
                env = dict(kv.split(b'=', 1) for kv in f.read().split(b'\0') if b'=' in kv)
        except OSError:
            continue
        if (env.get(b'ROS_DOMAIN_ID', b'0') or b'0').decode() == dom:
            hits.append((int(d), cmd.strip()))
    return hits


def running_drive_nodes():
    return _same_domain_procs(r'__node:=(' + '|'.join(DRIVE_NODES) + r')(\s|$)')


def sensor_actions(context):
    """카메라(노출 설정 → 드라이버)·차선 인지·구동부·라이다. 이미 떠 있는 것은 건너뛴다."""
    def include(pkg, name, share=None):
        path = os.path.join(share or get_package_share_directory(pkg), 'launch', name)
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(path))

    out = []
    for name, pattern in SENSORS:
        if _same_domain_procs(pattern):
            out.append(LogInfo(msg=f'[autorace] {name} 이미 떠 있음 → 그대로 씀'))
            continue
        if name == 'camera':
            cam = include('ar_lane_perception', 'camera.launch.py')
            # 노출 설정(tools/cam_ae)은 카메라 드라이버가 꺼져 있을 때만 된다 → 끝난 뒤 드라이버. 저장소 안 경로라 symlink 설치일 때만
            repo = os.path.realpath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))
            ae = os.path.join(repo, 'tools', 'cam_ae', 'cam_ae')
            if os.access(ae, os.X_OK):
                logdir = os.path.expanduser('~/ar_logs')
                os.makedirs(logdir, exist_ok=True)
                setup = ExecuteProcess(cmd=['timeout', '20', ae, 'lane'], cwd=logdir, name='cam_ae', output='log')
                out += [setup, RegisterEventHandler(OnProcessExit(target_action=setup, on_exit=[cam]))]
            else:
                out += [LogInfo(msg='[autorace] cam_ae 없음 → 기본 노출로 카메라'), cam]
        elif name == 'perception':
            out.append(include('ar_lane_perception', 'lane_perception.launch.py'))
        elif name == 'base':
            out.append(include('limo_base', 'limo_base_ackerman.launch.py'))
        else:
            # 지금 드라이버는 켜면 바로 /scan 이 나온다. 안 나오면 ros2 lifecycle set 으로 configure → activate
            out.append(include('ydlidar_ros2_driver', 'ydlidar.launch.py'))
    return out


def cfg(pkg, name):
    return os.path.join(get_package_share_directory(pkg), 'config', name)


def vehicle():
    """차 보정값 공통 파일 (카메라, #28). 카메라를 쓰는 노드는 이걸 먼저 넣고 자기 설정을 뒤에 넣는다."""
    return cfg('ar_bringup', 'vehicle.yaml')


def traffic_light_stop_params():
    """M1 정지선 노드 = ar_pedestrian 노드에 pedestrian.yaml(M3) + traffic_light_stop.yaml(M1 덮어쓰기)."""
    with open(cfg('ar_pedestrian', 'pedestrian.yaml')) as f:
        params = yaml.safe_load(f)['pedestrian']['ros__parameters']
    with open(cfg('ar_traffic_light', 'traffic_light_stop.yaml')) as f:
        params.update(yaml.safe_load(f)['traffic_light_stop']['ros__parameters'])
    return params


def on(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def fork_sign_ready(context):
    """fork_sign 노드를 띄울 수 있나: use_fork_sign 이고 ar_fork_sign 이 설치돼 있나 (cv::dnn 이 없어 빌드에 실패한 로봇도 나머지는 뜨게)."""
    if not on(context, 'use_fork_sign'):
        return False
    try:
        get_package_share_directory('ar_fork_sign')
        return True
    except PackageNotFoundError:
        print('[autorace] ar_fork_sign 이 설치돼 있지 않음 → fork_sign 없이, M7 은 인지 검출(/ar/perception/detections)로 표지판을 센다')
        return False


def nodes(context):
    mode = check_mode(LaunchConfiguration('mission').perform(context).strip().lower() or 'all')
    dup = running_drive_nodes()
    if dup:
        lines = '\n'.join(f'  pid {pid}: {cmd[:120]}' for pid, cmd in dup)
        raise RuntimeError(f'주행 노드가 이미 떠 있습니다 (ROS_DOMAIN_ID {os.environ.get("ROS_DOMAIN_ID", "0")}). '
                           f'먼저 끄세요 (end 또는 Ctrl-C). 아무것도 띄우지 않고 끝냅니다:\n{lines}')
    odom = LaunchConfiguration('odom_topic').perform(context)
    missions = LaunchConfiguration('missions_file').perform(context)
    if not missions:   # 안 주면 mission 인자로 만든다 (all 은 저장소 표 그대로)
        src = cfg('ar_bringup', 'missions.yaml')
        if mode == 'all':
            missions = src
        else:
            d = os.path.join(os.path.expanduser('~/.ros'), 'ar_bringup')
            os.makedirs(d, exist_ok=True)
            missions = write_missions(mode, src, os.path.join(d, f'missions_{mode}.yaml'))
    # 단일 미션·차선만: 출발마다 그 미션 시작점에 먼저 세운다 (ar.bash go 의 /ar/mission/set 과 같음)
    sig_args = [] if mode == 'all' else ['--mission', '2' if mode == 'lane' else mode]
    out = sensor_actions(context) if on(context, 'sensors') else []
    out += [
        LogInfo(msg=f'[autorace] mission {mode}, 순서표 {missions}'),
        Node(package='ar_mission_manager', executable='mission_manager_node', name='mission_manager',
             output='screen',
             parameters=[{'missions_file': missions, 'odom_topic': odom}]),
        Node(package='ar_cmd_switch', executable='cmd_switch_node', name='cmd_switch', output='screen',
             parameters=[LaunchConfiguration('cmd_switch_config').perform(context)]),
        Node(package='ar_bringup', executable='drive_signals.py', name='drive_signals', output='screen',
             arguments=sig_args),
    ]
    if on(context, 'use_lane_follower'):
        # 차선 경로(planner) → plan_switch(출처 고름) → control(lane_follower, plan_path 입력) → /ar/cmd/lane.
        # follower 는 RUN_DRIVING 일 때만 주행 (출발 전 정지 중에 IMU 바이어스 보정). slow_zone 은 M5·M6 서행 Bool
        out += [
            Node(package='ar_lane_planner', executable='lane_planner_node', name='lane_planner',
                 output='screen', parameters=[vehicle(), cfg('ar_lane_planner', 'lane_planner.yaml')]),
            Node(package='ar_plan_switch', executable='plan_switch_node', name='plan_switch',
                 output='screen', parameters=[cfg('ar_plan_switch', 'plan_switch.yaml')]),
            Node(package='ar_lane_follower', executable='lane_follower_node', name='lane_follower',
                 output='screen', parameters=[cfg('ar_lane_follower', 'lane_follower.yaml'),
                                              {'input_mode': 'plan_path', 'odom_topic': odom}]),
            Node(package='ar_slow_zone', executable='slow_zone_node', name='slow_zone',
                 output='screen', parameters=[cfg('ar_slow_zone', 'slow_zone.yaml')]),
        ]
    if on(context, 'use_start_line'):
        # 흰 시작선: 앞바퀴가 흰 가로선에 닿으면 알림 → 미션 매니저가 거리 창 안이면 진입 + s 보정
        out.append(Node(package='ar_start_line', executable='start_line_node', name='start_line',
                        output='screen', parameters=[vehicle(), cfg('ar_start_line', 'start_line.yaml'),
                                                     {'odom_topic': odom}]))
    want = mission_nodes(mode) if on(context, 'use_missions') else set()
    if want:
        fork = 'fork_sign' in want and fork_sign_ready(context)
        # fork_sign 이 없으면 M7 은 예전처럼 인지 검출을 직접 센다 (static_obstacle.yaml 기본값은 /ar/perception/fork_signs)
        m7_det = [] if fork else [{'detections_topic': '/ar/perception/detections'}]
        def mk(**kw):   # (이름, 노드): 이름으로 이 모드에 필요한 것만 고른다
            return kw['name'], Node(**kw)

        group = [
            # 라이다 점 → base_link (M7 정적 장애물, M8 라바콘)
            mk(package='ar_lidar', executable='lidar_points_node', name='lidar_points', output='screen',
                 parameters=[cfg('ar_lidar', 'lidar_points.yaml')]),
            # M3 보행자: 정지선 정지 → 3.5 s 대기 → 출발
            mk(package='ar_pedestrian', executable='pedestrian_node', name='pedestrian', output='screen',
                 parameters=[vehicle(), cfg('ar_pedestrian', 'pedestrian.yaml'), {'odom_topic': odom}]),
            # M7 3차선: 장애물 회피 + 표지판 방향 차선으로 섬 앞까지 → done
            mk(package='ar_static_obstacle', executable='static_obstacle_node', name='static_obstacle',
                 output='screen', parameters=[cfg('ar_static_obstacle', 'static_obstacle.yaml'),
                                              {'odom_topic': odom}] + m7_det),
            # M8 라바콘: 라이다 점 → 협로 중심선 → Pure Pursuit
            mk(package='ar_cones', executable='cones_node', name='cones', output='screen',
                 parameters=[cfg('ar_cones', 'cones.yaml'), {'odom_topic': odom}]),
            # M1 신호등: 판정(GO) + 정지선 노드(M3 와 같은 정지 로직, 완전정지 뒤 GO 면 출발)
            mk(package='ar_traffic_light', executable='traffic_light_node', name='traffic_light',
                 output='screen', parameters=[cfg('ar_traffic_light', 'traffic_light.yaml')]),
            mk(package='ar_pedestrian', executable='pedestrian_node', name='traffic_light_stop',
                 output='screen', parameters=[vehicle(), traffic_light_stop_params(), {'odom_topic': odom}]),
            # M4 T자 주차 → 끝나면 RUN_FINISHED
            mk(package='ar_parking', executable='parking_node', name='parking', output='screen',
                 parameters=[vehicle(), cfg('ar_parking', 'parking.yaml'), {'odom_topic': odom}]),
        ]
        out += [n for name, n in group if name in want]
        if fork:
            # M7 갈림길 표지판 확인: 표지판류 후보를 원본에서 잘라 분류기로 A/B 확인 → /ar/perception/fork_signs.
            # 죽으면 1 s 뒤 다시 띄운다 (미션 상태를 20 Hz 로 받으니 M7 중이면 바로 다시 켜진다)
            out.append(Node(package='ar_fork_sign', executable='fork_sign_node', name='fork_sign', output='screen',
                            parameters=[cfg('ar_fork_sign', 'fork_sign.yaml')], respawn=True, respawn_delay=1.0))
    if on(context, 'ready'):
        # 준비 확인: 센서·인지·구동부·위 노드가 다 살아 있으면 휠·odom 초기화 후 '준비 완료' 한 줄 (ar.bash up 과 같음)
        names = sorted(BASE_NODES | want_nodes(context, mode, want))
        out.append(Node(package='ar_bringup', executable='ar_ready.py', name='ar_ready', output='screen',
                        arguments=['--nodes', ','.join(names)]))
    return out


def want_nodes(context, mode, want):
    """이 런치가 띄운 미션 노드 (fork_sign 은 설치돼 있을 때만)."""
    out = set(want)
    if 'fork_sign' in out and not fork_sign_ready(context):
        out.discard('fork_sign')
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='all',
                              description='all = 대회 전체, 1~8 = 그 미션 하나만, lane = 미션 없이 차선 주행만'),
        DeclareLaunchArgument('sensors', default_value='false',
                              description='카메라·차선 인지·구동부·라이다도 띄움 (이미 떠 있는 것은 그대로 씀)'),
        DeclareLaunchArgument('ready', default_value='false',
                              description='준비 확인(ar_ready): 다 살아 있으면 휠·odom 초기화 후 "준비 완료" (full.launch.py 기본 true)'),
        DeclareLaunchArgument('missions_file', default_value='',
                              description='미션 순서표. 비우면 mission 인자로 만든다 (all 은 config/missions.yaml)'),
        DeclareLaunchArgument('cmd_switch_config', default_value=cfg('ar_bringup', 'cmd_switch.yaml')),
        DeclareLaunchArgument('odom_topic', default_value='/odom'),
        DeclareLaunchArgument('use_lane_follower', default_value='true',
                              description='차선 경로 + plan_switch + control(ar_lane_follower) + slow_zone. 출력 /ar/cmd/lane'),
        DeclareLaunchArgument('use_start_line', default_value='true',
                              description='흰 시작선 알림 (ar_start_line). 끄면 거리로만 미션 진입'),
        DeclareLaunchArgument('use_missions', default_value='true',
                              description='미션 노드 (보행자·3차선·라바콘·신호등·주차 + 라이다 점). 끄면 매니저·스위치·차선만'),
        DeclareLaunchArgument('use_fork_sign', default_value='true',
                              description='갈림길 표지판 분류기 (ar_fork_sign). 끄면 M7 은 인지 검출을 직접 센다 (예전 방식)'),
        OpaqueFunction(function=nodes),
    ])
