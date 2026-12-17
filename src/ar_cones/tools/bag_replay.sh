#!/bin/bash
# 실차 시험 때 딴 bag 의 라이다 점(/ar/lidar/points_base)·odom·카메라를 지금 빌드된 cones_node 에 다시 넣고,
# 새 /cones/bev·/cones/debug 를 bag 으로 녹화한 뒤 영상(mp4)으로 만든다. 차는 bag 대로 움직인 개루프다.
# 실행 중인 차 스택과 섞이지 않게 별도 ROS_DOMAIN_ID 를 쓴다. 차를 움직이지 않는다 (cmd_switch·구동부 없음).
#   src/ar_cones/tools/bag_replay.sh <bag 폴더> [이름표] [cones_node 추가 인자, 예: -p points.cluster_min:=1]
#   → <bag 폴더>_replay_<이름표>/ (bag) 와 <bag 폴더>_replay_<이름표>_cones.mp4
set -e
BAG="${1%/}"; TAG="${2:-new}"; shift 2 || shift $#
OUT="${BAG}_replay_${TAG}"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${REPLAY_DOMAIN:-77}
REPO=${WS:-$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}   # colcon 워크스페이스 = 이 스크립트가 든 저장소 (<저장소>/src/ar_cones/tools/). 다른 곳이면 WS=... 로
source /opt/ros/humble/setup.bash; source "$REPO/install/setup.bash"
rm -rf "$OUT"
CFG="$REPO/install/ar_cones/share/ar_cones/config/cones.yaml"
ros2 pkg prefix ar_cones > /dev/null
# ros2 run 을 거치지 않고 바로 실행: 비대화형 bash 의 백그라운드 작업은 SIGINT 를 무시하므로 SIGTERM 으로 끈다
"$(ros2 pkg prefix ar_cones)/lib/ar_cones/cones_node" --ros-args --params-file "$CFG" \
  -p standalone:=true -p debug_image:=true -p cmd_stamped:=true "$@" > "/tmp/replay_${TAG}_cones.log" 2>&1 &
P1=$!
ros2 bag record -o "$OUT" /cones/bev /cones/debug /camera/color/image_raw/compressed > "/tmp/replay_${TAG}_rec.log" 2>&1 &
P2=$!
sleep 3
ros2 topic pub --once /ar/cones/enable std_msgs/Bool "{data: true}" > /dev/null
ros2 bag play "$BAG" --topics /ar/lidar/points_base /odom /camera/color/image_raw/compressed > /dev/null 2>&1
sleep 1
kill -TERM $P2; wait $P2 2>/dev/null || true
kill -TERM $P1; wait $P1 2>/dev/null || true
python3 "$(dirname "$0")/bag_video.py" "$OUT" "${OUT}_cones.mp4" 2>/dev/null
