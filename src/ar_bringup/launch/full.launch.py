"""전체 통합 (up/go 방식): 센서·구동부(카메라 노출 설정 → 카메라, 차선 인지, limo_base Ackermann, 라이다)
+ 대회 전체 주행 로직 + 미션 노드·분류기(모델은 뜰 때 다 읽음) + 준비 확인.

  ros2 launch ar_bringup full.launch.py      # up: 다 띄우고 정지 상태로 대기. '[ar_ready] 준비 완료' 가 나오면
  ros2 run ar_bringup go.py                  # go: 출발 (주행 상태가 될 때까지 확인)
  ros2 run ar_bringup stop.py                # stop: 정지, 지금 미션 시작점에서 재출발 대기 (다시 go.py)
  Ctrl-C                                     # 전부 끄기 (녹화도 저장하고 끝)

녹화: 띄우는 순간부터 bag 을 남긴다 (ar.bash rec 과 같은 토픽). 꽂힌 USB 의 bags/ 에, 없으면 ~/bags.
  rec:=false 녹화 안 함, rec_raw:=true 카메라 원본도 (기본은 압축만), rec_name:=이름, rec_dir:=폴더

준비 확인(ar_ready)은 카메라·차선 마스크·검출·odom·라이다·구동부 Ackermann 모드·미션 상태·노드가 다 들어오면
휠·odom 을 초기화하고 끝난다. 안 들어오는 게 있으면 3 초마다 그 이름을 낸다.

한 줄로 다 띄운다. 센서 중 이미 떠 있는 것(ar.bash 로 켜 둔 것 등)은 새로 안 띄우고 그대로 쓴다.
주행 로직은 autorace.launch.py 와 같다 (mission 인자도 그대로: full.launch.py mission:=3).

  ros2 launch ar_bringup full.launch.py
  ros2 launch ar_bringup full.launch.py sensors:=false   # 센서는 따로 켜 둔 것을 씀 (= autorace.launch.py + 준비 확인)

Ctrl-C 하면 이 launch 가 띄운 센서까지 같이 꺼진다 (ar.bash 는 센서를 따로 켜 두고 autorace.launch.py 만 다시 띄운다).
라이다는 지금 드라이버가 켜면 바로 /scan 을 낸다. 안 나오면 ros2 lifecycle set /ydlidar_ros2_driver_node configure → activate.
"""
import os
import shutil
import subprocess
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# 녹화 토픽: ar.bash rec 과 같다. 센서·미션 상태·경로·명령 전부, 마스크·디버그 영상은 뺀다 (흰 가로선 마스크·주차 진단은 넣음)
REC_CAM_RAW = 'image_raw|image_raw/compressed|camera_info'
REC_CAM = 'image_raw/compressed|camera_info'
REC_EXCLUDE = r'^(?!/ar/lane/sl_mask$).*_mask$|^(?!/parking/debug$).*/debug$|.*overlay.*|^/ar/lane/bev$'


def bag_dir():
    """꽂힌 USB(실제 마운트, 쓰기 가능, 빈 공간 2 GB 이상)의 bags/, 없으면 ~/bags (ar.bash _ar_bagdir 와 같음)."""
    root = os.path.join('/media', os.environ.get('USER', ''))
    for name in sorted(os.listdir(root)) if os.path.isdir(root) else []:
        m = os.path.join(root, name)
        if (subprocess.run(['mountpoint', '-q', m]).returncode == 0 and os.access(m, os.W_OK)
                and shutil.disk_usage(m).free >= 2 * 1024 ** 3):
            return os.path.join(m, 'bags')
    return os.path.expanduser('~/bags')


def record(context):
    if LaunchConfiguration('rec').perform(context).lower() != 'true':
        return []
    d = os.path.expanduser(LaunchConfiguration('rec_dir').perform(context)) or bag_dir()
    os.makedirs(d, exist_ok=True)
    mode = LaunchConfiguration('mission').perform(context) or 'all'
    name = LaunchConfiguration('rec_name').perform(context) or f'full{mode}'
    out = os.path.join(d, f'{name}_{time.strftime("%m%d_%H%M%S")}')
    cam = REC_CAM_RAW if LaunchConfiguration('rec_raw').perform(context).lower() == 'true' else REC_CAM
    include = (rf'^/ar/.*|^/parking/debug$|^/camera/color/({cam})$'
               r'|^/(scan|imu|odom|limo_status|limo/ack_cmd|traffic_light/go)$')
    free = shutil.disk_usage(d).free / 1024 ** 3
    msgs = [LogInfo(msg=f'[rec] 녹화: {out} (남은 공간 {free:.0f} GB, 카메라 원본 포함이면 1분에 약 4.5 GB)')]
    if free < 15:
        msgs.append(LogInfo(msg=f'[rec] 주의: 남은 공간 {free:.0f} GB'))
    # -b: 1 GB 마다 파일을 나눈다 (FAT32 USB 는 한 파일 4 GB 한계). Ctrl-C 때 저장(db 닫기)에 시간이 걸려
    # SIGINT 뒤 30 s 까지 기다린다 (기본 5 s 면 SIGTERM 이 와서 bag 이 깨질 수 있다)
    return msgs + [ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', out, '-b', '1000000000', '-e', include, '-x', REC_EXCLUDE],
        name='rec', output='log', sigterm_timeout='30', sigkill_timeout='10')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('sensors', default_value='true',
                              description='카메라·차선 인지·구동부·라이다도 띄움 (이미 떠 있는 것은 그대로 씀)'),
        DeclareLaunchArgument('mission', default_value='all', description='all | 1~8 | lane (autorace.launch.py 와 같음)'),
        DeclareLaunchArgument('rec', default_value='true', description='bag 녹화 (Ctrl-C 하면 저장)'),
        DeclareLaunchArgument('rec_dir', default_value='', description='저장 폴더. 비우면 꽂힌 USB 의 bags/, 없으면 ~/bags'),
        DeclareLaunchArgument('rec_name', default_value='', description='bag 이름 앞부분. 비우면 full<mission>'),
        # 11-17: 기본은 압축 영상만 (원본은 초당 약 75 MB 라 USB 가 못 따라가 메시지가 빠졌다)
        DeclareLaunchArgument('rec_raw', default_value='false',
                              description='카메라 원본(1280x720) 포함 (표지판 학습용, 1분에 약 4.5 GB). false 면 압축 영상만'),
        DeclareLaunchArgument('ready', default_value='true',
                              description='준비 확인: 다 살아 있으면 휠·odom 초기화 후 "준비 완료" 한 줄'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(os.path.dirname(os.path.abspath(__file__)), 'autorace.launch.py')),
            launch_arguments={'sensors': LaunchConfiguration('sensors'),
                              'ready': LaunchConfiguration('ready'),
                              'mission': LaunchConfiguration('mission')}.items()),
        OpaqueFunction(function=record),
    ])
