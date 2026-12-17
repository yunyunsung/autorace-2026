#!/bin/bash
# 센서만 켜서 bag 녹화 (주행 스택 없이). 리모콘 주행 데이터 수집용.
# 카메라 · 라이다(scan) · IMU · odom · limo_status 를 켜고 녹화한다.
#
#   ./rec_sensors.sh [이름]     센서 켜고 녹화 시작 (기본 이름 rc)
#   ./rec_sensors.sh stop       녹화·센서 종료
set -u

WS="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)"   # 저장소(=colcon 워크스페이스): 이 스크립트가 <저장소>/tools/ 에 있다
LOG=~/autorace_logs
BAGS=~/bags
LIDAR_NODE=/ydlidar_ros2_driver_node
STRAY="ydlidar_ros2_driver_node|astra_stereo_u3.launch.py|camera.launch.py|limo_ackerman_base|limo_base"

mkdir -p "$LOG" "$BAGS"
export ROS_LOCALHOST_ONLY=1
set +u                                             # ROS setup.bash 는 미설정 변수를 참조한다
source /opt/ros/humble/setup.bash
source /home/wego/wego_ws/install/setup.bash
source "$WS/install/setup.bash"
set -u

alive() { [ -f "$LOG/$1.pid" ] && kill -0 -- "-$(cat "$LOG/$1.pid")" 2>/dev/null; }
start() { local name=$1; shift; setsid "$@" > "$LOG/$name.log" 2>&1 < /dev/null & echo $! > "$LOG/$name.pid"; }
halt()  { alive "$1" || { rm -f "$LOG/$1.pid"; return 0; }; local pid; pid=$(cat "$LOG/$1.pid");
          kill -INT -- "-$pid" 2>/dev/null; for _ in $(seq 1 $((${2:-10}*4))); do kill -0 -- "-$pid" 2>/dev/null || break; sleep 0.25; done;
          kill -KILL -- "-$pid" 2>/dev/null; rm -f "$LOG/$1.pid"; }
topic_alive() { timeout "${2:-3}" ros2 topic echo --once "$1" --field header.stamp.sec >/dev/null 2>&1; }

if [ "${1:-}" = "stop" ]; then
  echo "녹화 저장 중..."; halt bag 300; echo "녹화 종료: $(cat "$LOG/bag_path" 2>/dev/null)"
  halt lidar; halt rccam; halt rcbase
  pkill -INT -f "$STRAY" 2>/dev/null; sleep 1; pkill -KILL -f "$STRAY" 2>/dev/null
  echo "센서 종료"; exit 0
fi

name=${1:-rc}
if pgrep -f "$STRAY" > /dev/null; then echo "센서 노드가 이미 떠 있습니다. stop 후 다시."; exit 1; fi

echo "센서 켜는 중 (카메라·라이다·구동부)..."
start rccam  ros2 launch ar_lane_perception camera.launch.py
start lidar  ros2 launch ydlidar_ros2_driver ydlidar.launch.py
start rcbase ros2 launch limo_base limo_base_ackerman.launch.py   # /odom /imu /limo_status
sleep 4
for _ in $(seq 1 20); do ros2 lifecycle get "$LIDAR_NODE" >/dev/null 2>&1 && break; sleep 0.5; done
ros2 lifecycle set "$LIDAR_NODE" configure >/dev/null 2>&1; sleep 1
ros2 lifecycle set "$LIDAR_NODE" activate  >/dev/null 2>&1; sleep 1

echo "센서 토픽 확인:"
for t in /camera/color/image_raw/compressed /scan /imu /odom /limo_status; do
  topic_alive "$t" 5 && echo "  OK   $t" || echo "  ---  $t (안 나옴)"
done

out="$BAGS/${name}_$(date +%m%d_%H%M%S)"
echo "$out" > "$LOG/bag_path"
start bag ros2 bag record -o "$out" \
  /camera/color/image_raw/compressed /camera/color/image_raw /camera/color/camera_info \
  /scan /imu /odom /limo_status
sleep 2
alive bag && echo "녹화 시작: $out   종료: ./rec_sensors.sh stop" \
  || { echo "녹화 실패 (로그 $LOG/bag.log):"; tail -5 "$LOG/bag.log"; }
