# 실차 주행 명령: up / go / gorec / stop / rec / end  (+ up1 ~ up9)
# 쓰는 법: source ~/autorace2026/tools/ar.bash   (~/.bash_aliases 에 이 한 줄)   목록: ar_help
#
#   up        센서·구동부(없으면 켜고 있으면 그대로) → 휠·odom 초기화 → 주행 로직 새로 띄움 (빌드는 안 함: arbuild)
#             (대회 전체, 미션 순서표 전부). 돌던 주행이 있으면 끄고 다시. 정지 상태로 대기
#   up1..up8  그 미션 하나만: 순서표에 그 미션만 넣고, go 하면 그 미션 시작점(s_start)에서 출발.
#             미션이 끝나면 선다 (미션 매니저 재출발 기능 /ar/mission/set 과 같음). 차는 그 미션 시작점에 놓는다
#   up9       미션 없이 차선 주행만 (미션 노드·라이다 안 띄움)
#   go        출발 (녹화 없음).  up1..up9 는 매번 그 미션 시작점에서 다시 시작한다
#   gorec     bag 녹화 시작 → 6초 뒤 출발 (~/bags). 녹화는 end (또는 rec) 로 끝낸다
#   stop      정지 (노드는 그대로). 다시 go 하면 지금 미션 시작점부터 재출발 (규정 재출발과 같음)
#   rec       bag 녹화 시작 / 한 번 더 치면 녹화 끝
#   end       주행 끝: 정지 → 녹화 저장(녹화 중이면) → 주행 로직 끔. 센서·구동부·차선 인지는 계속 켜 둔다
#   off       전부 종료 (주행 → 구동부·라이다·인지·카메라)
#
# 노드는 백그라운드로 돌고 로그는 ~/ar_logs/<이름>.log. 구동은 Ackermann(/limo/ack_cmd)만.
# 뒤에 launch 인자를 더 줄 수 있다: up3 use_start_line:=false

_AR_REPO="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"
_AR_LOG=~/ar_logs
_AR_LIDAR_NODE=/ydlidar_ros2_driver_node

# ROS 환경은 한 번 불러오는 데 1.7초 걸린다. 처음 한 번만 지금 셸에 불러 두고 그 뒤로는 건너뛴다
# (백그라운드 노드·확인 명령은 이 셸을 그대로 물려받는다). 새 패키지를 만들었으면 arbuild 가 다시 불러온다
_ar_env() {
  [ -n "$_AR_ENV_OK" ] && return 0
  export ROS_LOCALHOST_ONLY=1
  set +u                                              # ROS setup.bash 는 미설정 변수를 참조한다
  source /opt/ros/humble/setup.bash
  source ~/wego_ws/install/setup.bash                 # limo_base, 카메라, ydlidar 드라이버
  source "$_AR_REPO/install/setup.bash"
  _AR_ENV_OK=1
}
_ar_alive() { [ -s "$_AR_LOG/$1.pid" ] && kill -0 -- "-$(cat "$_AR_LOG/$1.pid")" 2>/dev/null; }
_ar_start() {   # 이름 명령...  (새 프로세스 그룹: end 때 launch 자식까지 한 번에 끈다)
  local name=$1; shift
  rm -f "$_AR_LOG/$name.pid"
  ( _ar_env && setsid bash -c 'echo $$ > "$0"; exec "$@"' "$_AR_LOG/$name.pid" "$@" ) > "$_AR_LOG/$name.log" 2>&1 < /dev/null &
  for _ in $(seq 1 40); do [ -s "$_AR_LOG/$name.pid" ] && return 0; sleep 0.05; done
}
_ar_halt() {    # 이름 [초]  (SIGINT, 안 꺼지면 SIGKILL)
  _ar_alive "$1" || { rm -f "$_AR_LOG/$1.pid"; return 0; }
  local pid; pid=$(cat "$_AR_LOG/$1.pid")
  kill -INT -- "-$pid" 2>/dev/null
  for _ in $(seq 1 $((${2:-5} * 4))); do kill -0 -- "-$pid" 2>/dev/null || break; sleep 0.25; done
  kill -KILL -- "-$pid" 2>/dev/null; rm -f "$_AR_LOG/$1.pid"
}
_ar_wait() {    # 이름 패턴 초
  for _ in $(seq 1 $(($3 * 10))); do grep -q "$2" "$_AR_LOG/$1.log" 2>/dev/null && return 0; sleep 0.1; done
  echo "실패: $1 에서 '$2' 가 안 나옴 (로그: $_AR_LOG/$1.log)"; return 1
}
# 출발·정지·미션 지정은 미리 떠 있는 drive_signals 노드에 신호로 시킨다 (ros2 topic pub --once 는 자주 사라진다)
_ar_sig() {     # 신호이름(USR2 출발, USR1 정지, RTMIN+n 미션 n 지정)
  pkill --signal "$1" -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'
}
_ar_mode() { cat "$_AR_LOG/mode" 2>/dev/null; }

# 미션 순서표: all = 저장소 missions.yaml 그대로, 1..8 = 그 미션 한 줄만, 9 = 차선만(미션 2 = 차선 주행, 끝없음)
_ar_missions() {   # 모드 출력파일
  local src="$_AR_REPO/src/ar_bringup/config/missions.yaml"
  case "$1" in
    all) cp "$src" "$2" ;;
    9) printf 'missions:\n  - {id: 2, name: fork, s_start: 0.0, entry_window: [0.0, 0.0], force_entry_after: 0.0, exit: distance, length: 100000.0}\n' > "$2" ;;
    *) python3 - "$src" "$1" "$2" <<'EOF' || return 1
import sys, yaml
src, mid, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
doc = yaml.safe_load(open(src))
table = [m for m in doc['missions'] if m['id'] == mid]
if not table:
    sys.exit(f'missions.yaml 에 미션 {mid} 이 없습니다')
out_doc = {'missions': table}
for k in ('lines', 'line_snap_gate', 'approach'):   # 흰 선 위치표·미리 시작 거리도 그대로
    if k in doc:
        out_doc[k] = doc[k]
yaml.safe_dump(out_doc, open(out, 'w'), default_flow_style=None, allow_unicode=True)
m = table[0]
print(f"미션 {mid} {m['name']}: 시작점 s_start {m['s_start']} m")
EOF
    ;;
  esac
}

# 한 번에 확인: 라이다 /scan 이 나오는지 + 차가 명령을 받는 상태(control_mode 1)인지 + 그렇다면 휠·odom 초기화
# (바퀴 정지·조향 가운데 + odom 0, 구동부 드라이버 /limo/reset_odom) + 바퀴 정렬 (정지·조향 0 을 1 초 동안). 예전엔 ros2 명령 3개를 차례로 띄워 8초쯤 걸렸다.
# 출력: "scan(0/1) control_mode(?=못 받음) reset(0/1)"
_ar_probe() {
  ( _ar_env && timeout 15 python3 -c '
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from limo_msgs.msg import LimoStatus
from std_srvs.srv import Trigger
from ackermann_msgs.msg import AckermannDrive
rclpy.init(); n = rclpy.create_node("ar_probe"); st = []; sc = []
n.create_subscription(LimoStatus, "/limo_status", st.append, 10)
n.create_subscription(LaserScan, "/scan", lambda m: sc.append(1), qos_profile_sensor_data)
cli = n.create_client(Trigger, "/limo/reset_odom")
t = time.time()
while (not st or not sc) and time.time() - t < 5: rclpy.spin_once(n, timeout_sec=0.05)
cm = st[-1].control_mode if st else "?"
rs = 0
if cm == 1 and cli.wait_for_service(timeout_sec=3):
    f = cli.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    rs = int(bool(f.result() is not None and f.result().success))
if cm == 1:   # 바퀴 정렬: 정지 + 조향 0 을 1 초 동안 20 Hz 로 (reset_odom 은 한 번만 보내 덜 돌아올 수 있다). 주행 로직은 내린 뒤라 다른 명령 없음
    pub = n.create_publisher(AckermannDrive, "/limo/ack_cmd", 10)
    for _ in range(20):
        pub.publish(AckermannDrive(speed=0.0, steering_angle=0.0)); rclpy.spin_once(n, timeout_sec=0.05)
print(int(bool(sc)), cm, rs)' 2>/dev/null )
}

# 센서·구동부(cam, base, lidar)는 한 번 켜면 off 전까지 계속 둔다. 없으면 켜고, 있으면 그대로 쓴다.
# 그다음 _ar_probe 한 번으로 라이다·control_mode 확인 + 휠·odom 초기화
_ar_sensors() {
  if ! _ar_alive cam; then
    (cd "$_AR_LOG" && timeout 20 "$_AR_REPO/tools/cam_ae/cam_ae" lane > /dev/null 2>&1) || echo "경고: 카메라 노출 설정 실패, 기본 노출로 진행"
    _ar_start cam ros2 launch ar_lane_perception camera.launch.py; echo "카메라 켬"
  fi
  _ar_alive base || { _ar_start base ros2 launch limo_base limo_base_ackerman.launch.py; echo "구동부 켬"; sleep 3; }
  _ar_alive lidar || { _ar_start lidar ros2 launch ydlidar_ros2_driver ydlidar.launch.py; echo "라이다 켬"; }

  local scan cm rs
  read -r scan cm rs <<< "$(_ar_probe)"
  # 차가 Ackermann 모드가 아닐 때 구동부가 뜨면 명령을 안 받는다 (control_mode 0). 그때만 한 번 다시 띄운다
  if [ "$cm" != "1" ]; then
    echo "차가 명령을 안 받는 상태(control_mode ${cm:-?}): 구동부 다시 기동"
    _ar_halt base; _ar_start base ros2 launch limo_base limo_base_ackerman.launch.py; sleep 4
    read -r scan cm rs <<< "$(_ar_probe)"
    [ "$cm" = "1" ] || echo "경고: 여전히 control_mode ${cm:-?}. 차가 Ackermann 모드인지, 리모컨·전원 확인"
  fi
  [ "$rs" = 1 ] && echo "휠·odom 초기화 + 바퀴 정렬" || echo "경고: 휠·odom 초기화 실패 (구동부: $_AR_LOG/base.log)"

  # 라이다: /scan 이 안 나올 때만 lifecycle 판 드라이버(configure → activate 해야 나옴)로 보고 활성화를 시도한다.
  #   지금 드라이버는 켜면 바로 재는 일반 노드라 보통은 여기까지 안 온다
  if [ "$scan" != 1 ]; then
    ( _ar_env
      st=$(ros2 lifecycle get $_AR_LIDAR_NODE 2>/dev/null)
      case "$st" in unconfigured*) ros2 lifecycle set $_AR_LIDAR_NODE configure > /dev/null 2>&1; sleep 1 ;; esac
      case "$st" in unconfigured*|inactive*) ros2 lifecycle set $_AR_LIDAR_NODE activate > /dev/null 2>&1; sleep 1 ;; esac
      timeout 3 ros2 topic echo --once /scan --no-arr > /dev/null 2>&1 ) || echo "경고: 라이다 /scan 이 안 나옴 ($_AR_LOG/lidar.log)"
  fi
}

# 저장소 빌드 (바뀐 것만 다시 컴파일된다). up 은 빌드하지 않는다 (코드를 고친 쪽에서 이미 빌드하므로 두 번 하지 않게).
# 직접 코드를 고쳤으면 up 전에 arbuild
_ar_build() {
  echo "colcon build 중... (로그: $_AR_LOG/build.log)"
  local t=$SECONDS
  if ( export ROS_LOCALHOST_ONLY=1; set +u
       source /opt/ros/humble/setup.bash && source ~/wego_ws/install/setup.bash \
       && cd "$_AR_REPO" && colcon build --symlink-install ) > "$_AR_LOG/build.log" 2>&1; then
    echo "빌드 완료 $((SECONDS - t))초"
  else
    echo "빌드 실패:"; grep -E 'error|Failed' "$_AR_LOG/build.log" | head -15; return 1
  fi
}

# 새로 뜬 주행 노드가 센서 프로세스와 연결됐는지 8초까지 본다 (로그 줄을 센다. 받을 노드 수는 이번에 뜬 프로세스 수라
# 미션 하나만 띄운 up1~up8 에서도 맞다).
#   카메라: 정지선·시작선·주차 노드는 camera_info 를 받으면 '바닥 투영표 생성' 을 찍는다
#   구동부: odom 을 구독하는 노드는 첫 odom 에 'odom 받음' 을 찍는다 (arall_1118_174145: 3차선 노드만 odom 을 못 받아 정지)
_ar_sensor_check() {
  local log="$_AR_LOG/race.log" i w1=0 g1=0 w2=0 g2=0
  local cam='(pedestrian_node|start_line_node|parking_node)-[0-9]+'
  local odo='(mission_manager_node|lane_planner_node|lane_follower_node|start_line_node|pedestrian_node|static_obstacle_node|cones_node|parking_node)-[0-9]+'
  for i in $(seq 1 80); do
    w1=$(grep -acE "^\\[INFO\\] \\[$cam\\]: process started" "$log")
    g1=$(grep -aE "^\\[$cam\\] " "$log" | grep -ac "바닥 투영표 생성")
    w2=$(grep -acE "^\\[INFO\\] \\[$odo\\]: process started" "$log")
    g2=$(grep -aE "^\\[$odo\\] " "$log" | grep -ac "odom 받음")
    [ "$g1" -ge "$w1" ] && [ "$g2" -ge "$w2" ] && [ "$w2" -gt 0 ] && return 0
    sleep 0.1
  done
  echo "  camera_info 받은 노드 $g1 / $w1, odom 받은 노드 $g2 / $w2"
  return 1
}

arbuild() {   # 저장소 빌드만 (코드를 직접 고쳤을 때 up 전에). 끝나면 환경을 다시 불러 새 패키지도 잡는다
  mkdir -p "$_AR_LOG"; _ar_build || return 1
  unset _AR_ENV_OK; _ar_env
}

up() {   # up [1..9] [launch 인자...]   센서는 두고 휠·odom 초기화 → 주행 로직 새로 띄움 (빌드 안 함)
  local mode=all
  case "$1" in [1-9]) mode=$1; shift ;; esac
  mkdir -p "$_AR_LOG"
  _ar_env
  local missions="$_AR_LOG/missions.yaml"
  _ar_missions $mode "$missions" || return 1
  local t0=$SECONDS use_missions=true
  [ $mode = 9 ] && use_missions=false

  # 돌던 주행은 세우고 끈다 (녹화는 저장). 어차피 끌 거라 미션 상태는 안 읽고 estop 만
  _ar_alive race && { _ar_sig USR1; sleep 0.2; }
  _ar_alive rec && { echo "녹화 저장 중..."; _ar_halt rec 60; _ar_keeplog; echo "녹화 끝: $(cat "$_AR_LOG/rec_path" 2>/dev/null)"; }
  _ar_halt race
  echo $mode > "$_AR_LOG/mode"

  _ar_sensors

  # 차선 인지는 모델 올리는 데 오래 걸려 계속 둔다. 꺼져 있거나 ar_lane_perception 이 바뀌었을 때만 다시 띄운다
  local seg_new=false
  if ! _ar_alive seg; then seg_new=true
  elif [ -n "$(find "$_AR_REPO/src/ar_lane_perception" -newer "$_AR_LOG/seg.pid" -type f ! -path "*/__pycache__/*" ! -name "*.pyc" -print -quit)" ]; then
    echo "차선 인지 코드가 바뀜: 다시 띄움"; _ar_halt seg; seg_new=true
  fi
  [ $seg_new = true ] && _ar_start seg ros2 launch ar_lane_perception lane_perception.launch.py

  _ar_start race ros2 launch ar_bringup autorace.launch.py missions_file:="$missions" use_missions:=$use_missions "$@"

  if [ $seg_new = true ]; then _ar_wait seg "ready:" 60 || { end; return 1; }; fi
  _ar_wait race "BEV 생성" 30 || { end; return 1; }
  # 11-18: 새로 뜬 주행 노드가 센서 프로세스(카메라·구동부·인지)와 연결됐는지 본다. 안 됐으면 주행 로직을 한 번 다시 띄운다.
  #   arall_1118_173611: 신호등 정지선 노드 하나가 camera_info·odom·선 마스크를 주행 내내 못 받아, 신호등 미션에 들어가자마자
  #   'odom 이 안 옴'으로 차를 세웠다 (up 은 '준비 완료' 였다. 오늘 다른 주행 14 번은 정상)
  if ! _ar_sensor_check; then
    echo "센서와 연결 안 된 주행 노드가 있음 → 주행 로직 다시 띄움"
    _ar_halt race
    _ar_start race ros2 launch ar_bringup autorace.launch.py missions_file:="$missions" use_missions:=$use_missions "$@"
    _ar_wait race "BEV 생성" 30 || { end; return 1; }
    _ar_sensor_check || echo "경고: 다시 띄워도 센서와 연결 안 된 노드가 있음. 출발하지 말고 off 뒤 up (로그: $_AR_LOG/race.log)"
  fi

  case $mode in
    all) echo "준비 완료 $((SECONDS - t0))초: 대회 전체 주행. 차를 출발선에 놓고 2초 뒤 go (녹화하려면 gorec)" ;;
    9)   echo "준비 완료 $((SECONDS - t0))초: 차선 주행만. 2초 뒤 go (녹화하려면 gorec)" ;;
    *)   echo "준비 완료 $((SECONDS - t0))초: 미션 $mode 하나만. 차를 그 미션 시작점에 놓고 2초 뒤 go (녹화하려면 gorec)" ;;
  esac
  echo "  정지: stop   주행·녹화 끝: end   센서까지 전부: off   로그: $_AR_LOG/race.log"
}
for _i in 1 2 3 4 5 6 7 8 9; do eval "up$_i() { up $_i \"\$@\"; }"; done; unset _i

go()    { _ar_go false; }   # 출발 (녹화 없음. 이미 녹화 중이면 그 녹화는 그대로 이어진다)
gorec() { _ar_go true; }    # 출발 + 녹화 시작. 끝: end (또는 rec)
_ar_go() {   # 녹화할지(true/false)
  local mode; mode=$(_ar_mode)
  _ar_alive race || { echo "주행 노드가 안 떠 있습니다 (up 먼저)"; return 1; }
  _ar_env
  # 11-18: 녹화를 먼저 띄우고 AR_REC_LEAD 초(기본 6) 기다린 뒤 출발한다 (전에는 기다리지 않고 바로 출발).
  #   녹화가 토픽을 구독하기 시작하는 2~5초 동안 흰 선 마스크가 초당 16 → 9~12장, 지연 80 → 250 ms, 간격 최대 0.29 s 로
  #   나빠진다 (정지 상태 실측 2번, 녹화 없이는 그대로). 출발과 겹치면 1.6 m 앞 방지턱 시작선을 1~2번만 봐 알림이 안 왔다
  #   (대회장 8번 중 5번). bag 도 출발 1~2.7초 뒤부터만 남았다.
  local new_rec=false
  if [ "$1" = true ] && ! _ar_alive rec && _ar_rec_start; then
    new_rec=true
    echo "녹화 시작, ${AR_REC_LEAD:-6}초 뒤 출발"; sleep "${AR_REC_LEAD:-6}"
  fi
  if [ "$mode" != all ]; then   # 단일 미션·차선만: 매번 그 미션 시작점에서 다시 시작 (set 은 먼저 세운다)
    local id=$mode; [ "$mode" = 9 ] && id=2
    _ar_sig RTMIN+$id; sleep 0.3
  fi
  # 미션 상태가 주행(run_state 1)으로 바뀌었는지 보고, 아니면 다시 보낸다 (만일을 위한 확인)
  local i run
  for i in 1 2 3; do
    _ar_sig USR2   # estop 풀고 출발
    run=$( ( _ar_env && timeout 5 ros2 topic echo --once /ar/mission_state ar_msgs/msg/MissionState 2>/dev/null ) \
           | awk '/^run_state:/{print $2; exit}')
    [ "$run" = 1 ] && { echo "출발"; [ $new_rec = true ] && _ar_rec_check; return 0; }
    [ "$run" = 2 ] && { echo "이미 끝난 주행입니다 (up 다시)"; return 1; }
    echo "출발 신호가 안 먹힘 (run_state ${run:-?}), 다시 보냄 ($i/3)"
  done
  echo "출발 실패! (미션 매니저: $_AR_LOG/race.log)"; return 1
}

stop() {
  local mode id; mode=$(_ar_mode)
  _ar_env
  _ar_alive race || { echo "주행 노드가 안 떠 있습니다"; return 1; }
  case "$mode" in
    9) id=2 ;;
    [1-8]) id=$mode ;;
    *)   # 전체 주행: 지금 미션(구간 밖이면 다음 미션)에서 세운다
      id=$( ( _ar_env && timeout 5 ros2 topic echo --once /ar/mission_state ar_msgs/msg/MissionState 2>/dev/null ) \
            | awk '/^mission_id:/{m=$2} /^next_mission_id:/{n=$2} END{print (m>0)?m:n}')
      [ -n "$id" ] && [ "$id" != 0 ] || { echo "이미 끝났거나 미션 상태를 못 읽음 (정지 상태면 그대로)"; return 1; } ;;
  esac
  _ar_sig USR1   # 먼저 estop 으로 세운다 (cmd_switch 가 다음 주기에 정지). go 가 풀어 준다
  _ar_sig RTMIN+$id && echo "정지 (미션 $id 시작점 대기). 재출발: go" \
    || echo "정지 신호 실패! 리모컨으로 세우세요 (미션 매니저: $_AR_LOG/race.log)"
}

# bag 저장 폴더: /media/$USER 아래 꽂힌 USB(쓰기 가능, 빈 공간 2 GB 이상) 의 bags/. 없으면 ~/bags
_ar_bagdir() {
  # 11-17: 다시 USB 에 저장 (사용자 요청: 로컬 디스크가 bag 으로 꽉 참). 실제로 마운트된 것만 (빈 마운트 폴더 제외).
  #   주의: 11-16 에 USB(FAT32)에 바로 쓰다 쓰기가 느려 메시지가 빠지거나 db 가 깨진 적이 있다 (11-15 23:25·23:40·23:49 bag)
  local m free
  for m in /media/$USER/*; do
    mountpoint -q "$m" 2>/dev/null && [ -w "$m" ] || continue
    free=$(df -BG --output=avail "$m" 2>/dev/null | tail -1 | tr -dc 0-9)
    [ "${free:-0}" -ge 2 ] && { echo "$m/bags"; return; }
  done
  echo ~/bags
}

# 녹화가 끝날 때 주행 로그(race.log)를 bag 폴더에 복사 (11-16: 다음 up 이 race.log 를 덮어써 주차 실패 로그가 사라졌다)
_ar_keeplog() {
  local p; p=$(cat "$_AR_LOG/rec_path" 2>/dev/null)
  [ -n "$p" ] && [ -d "$p" ] && cp "$_AR_LOG/race.log" "$p/race.log" 2>/dev/null
}

rec() {   # rec [이름]  한 번 더 치면 끝
  if _ar_alive rec; then
    echo "녹화 저장 중..."; _ar_halt rec 60; _ar_keeplog; echo "녹화 끝: $(cat "$_AR_LOG/rec_path" 2>/dev/null)"; return
  fi
  _ar_rec_start "$@" || return 1
  sleep 2; _ar_rec_check
}
_ar_rec_check() { _ar_alive rec && echo "녹화 시작: $(cat "$_AR_LOG/rec_path")   끝: rec" || { echo "녹화 실패:"; tail -5 "$_AR_LOG/rec.log"; }; }
_ar_rec_start() {   # 녹화 프로세스만 띄우고 바로 돌아온다 (go 가 기다리지 않게)
  _ar_env
  local dir; dir=$(_ar_bagdir)
  mkdir -p "$_AR_LOG" "$dir" || return 1
  local out=$dir/${1:-ar$(_ar_mode)}_$(date +%m%d_%H%M%S); echo "$out" > "$_AR_LOG/rec_path"
  # 센서·미션 상태·경로·명령 전부. 마스크·디버그 영상은 커서 뺀다 (bag 으로 다시 만들 수 있다)
  # 단 흰 가로선 마스크(/ar/lane/sl_mask)는 넣는다: 시작선 알림이 안 온 원인을 GPU 재추론 없이 바로 보려고 (약 4 MB/s 더 듦)
  # -b: 1 GB 마다 파일을 나눈다 (FAT32 USB 는 한 파일 4 GB 가 한계라 넘으면 녹화가 깨진다)
  # 11-16: 주차 노드 진단 글(/parking/debug)도 넣는다: 주차가 기준을 못 잡고 선 이유가 bag 에 안 남았다 (다른 */debug 는 그대로 뺀다)
  # 11-16: 카메라 원본(/camera/color/image_raw, 1280x720 rgb8)도 넣는다 (표지판 학습용). 실측 약 75 MB/s (1분에 4.5 GB, 27 fps) 라
  #   디스크를 빨리 먹고 USB 가 못 따라간다 (11-17: USB 에 1 GB 조각당 11 s 만 남고 빠짐). 11-17 부터 기본은 압축만: 원본이 필요하면 AR_REC_RAW=1 rec
  local cam='image_raw/compressed|camera_info'
  [ "${AR_REC_RAW:-0}" = 1 ] && cam='image_raw|image_raw/compressed|camera_info'
  local free_gb; free_gb=$(df -BG --output=avail "$dir" | tail -1 | tr -dc 0-9)
  [ "${free_gb:-0}" -lt 15 ] && echo "주의: 남은 공간 ${free_gb} GB (카메라 원본 포함이면 1분에 약 4.5 GB)"
  _ar_start rec ros2 bag record -o "$out" -b 1000000000 \
    -e "^/ar/.*|^/parking/debug\$|^/camera/color/($cam)\$|^/(scan|imu|odom|limo_status|limo/ack_cmd|traffic_light/go)\$" \
    -x '^(?!/ar/lane/sl_mask$).*_mask$|^(?!/parking/debug$).*/debug$|.*overlay.*|^/ar/lane/bev$'
}

end() {   # 주행 끝: 정지 → 녹화 저장(녹화 중이면) → 주행 로직. 센서·구동부·차선 인지는 그대로 (다음 up 이 빠르다)
  _ar_alive race && { _ar_sig USR1; sleep 0.2; }   # 어차피 끌 거라 미션 상태는 안 읽고 estop 만
  _ar_alive rec && { echo "녹화 저장 중..."; _ar_halt rec 60; _ar_keeplog; echo "녹화 끝: $(cat "$_AR_LOG/rec_path" 2>/dev/null)"; }
  _ar_halt race
  echo "주행 종료 (센서·구동부·차선 인지는 켜 둠, 전부 끄기: off)"
}

off() {   # 전부 종료: 주행 → 구동부·라이다·인지·카메라
  end > /dev/null
  sleep 0.3; _ar_halt base; _ar_halt lidar; _ar_halt seg; _ar_halt cam
  echo "전부 종료"
}

# 미션 상태 실시간 (바뀔 때만 한 줄): 시각 · 지금 미션 · 다음 미션 · 진행 거리 s · 전환 이유
arstate() {
  ( _ar_env && ros2 topic echo /ar/mission_state ar_msgs/msg/MissionState 2>/dev/null | awk '
      /^run_state:/ {r=$2} /^mission_name:/ {n=$2} /^next_mission_id:/ {nx=$2} /^s:/ {s=$2}
      /^last_transition:/ {t=$2; k=n"|"t"|"r; if (k!=last) {last=k;
        printf "%s  주행 %s  미션 %-14s 다음 %s  s %.2f  전환 %s\n", strftime("%H:%M:%S"), r, n, nx, s, t; fflush()}}' )
}
# 미션 전환·미리 진입·흰 선·속도 상한·전환 구간 로그 실시간 (race.log)
arlog() {
  tail -n "${1:-40}" -f "$_AR_LOG/race.log" | grep --line-buffered -E '\[mission\]|미리 진입|직접 운전|미션 속도 상한|곡선 구간|추적 시작|가운데 차로|\[parking\] .*->|traffic_light_stop\]'
}

ar_help() {
  cat <<'EOF'
up             휠·odom 초기화 + 대회 전체 주행 (센서·구동부는 켜 두고 주행 로직만 새로, 빌드 안 함)
up1 ~ up8      그 미션 하나만 (차를 그 미션 시작점에 놓고 go, 끝나면 섬)
up9            미션 없이 차선 주행만
go             출발, 녹화 없음 (up1~up9 는 매번 그 미션 시작점에서 다시)
gorec          녹화 시작 → 6초 뒤 출발 (~/bags)
stop           정지 (go 로 지금 미션 시작점부터 재출발)
rec [이름]     bag 녹화 시작 / 한 번 더 치면 끝 (USB bags/ 또는 ~/bags, 카메라는 압축만: 원본까지 AR_REC_RAW=1)
arbuild        저장소 빌드만 (코드를 직접 고쳤을 때 up 전에)
arstate        미션 상태 실시간 (바뀔 때만 한 줄)
arlog [줄수]   미션 전환·흰 선·전환 구간 로그 실시간
end            주행 끝 + 녹화 저장 (센서·구동부·차선 인지는 켜 둠)
off            전부 종료 (센서·구동부까지)
로그: ~/ar_logs/<build|cam|seg|base|lidar|race|rec>.log
EOF
}
