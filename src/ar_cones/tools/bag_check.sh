#!/bin/bash
# bag 을 lidar_points → cones_node(단독 시험 모드)에 넣고, 디버그 줄(log.txt)과 0.5초마다 [카메라 | BEV] 그림(f###.jpg)을 저장한다.
# 차는 bag 대로 움직이므로 개루프 확인이다 (점 거르기 상자·원호 선택이 맞는지).
# 사용: src/ar_cones/tools/bag_check.sh <bag 폴더> <출력 폴더> [cones_node 에 줄 추가 인자, 예: -p odom_topic:=/no_odom]
# 워크스페이스($WS)에 colcon build 가 되어 있어야 한다 (ar_lidar, ar_cones)
REPO=${WS:-$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}   # colcon 워크스페이스 = 이 스크립트가 든 저장소 (<저장소>/src/ar_cones/tools/). 다른 곳이면 WS=... 로
source /opt/ros/humble/setup.bash; source "$REPO/install/setup.bash"
BAG="$1"; OUT="$2"; shift 2; mkdir -p "$OUT"
ros2 run ar_lidar lidar_points_node --ros-args --params-file "$REPO/install/ar_lidar/share/ar_lidar/config/lidar_points.yaml" > "$OUT/lidar.log" 2>&1 &
P1=$!
ros2 run ar_cones cones_node --ros-args --params-file "$REPO/install/ar_cones/share/ar_cones/config/cones.yaml" \
  -p standalone:=true -p debug_image:=true -p cmd_stamped:=true "$@" > "$OUT/cones.log" 2>&1 &
P2=$!
python3 "$(dirname "$0")/bag_rec.py" "$OUT" > "$OUT/rec.log" 2>&1 &
P3=$!
sleep 3
ros2 topic pub --once /ar/cones/enable std_msgs/Bool "{data: true}" > /dev/null
ros2 bag play "$BAG" --topics /scan /odom /camera/color/image_raw/compressed > "$OUT/play.log" 2>&1
sleep 1
kill $P1 $P2 $P3 2>/dev/null; sleep 1
pkill -f "lib/ar_cones/con""es_node"; pkill -f "lib/ar_lidar/lidar_po""ints_node"
echo "$BAG: $(ls "$OUT"/f*.jpg 2>/dev/null | wc -l) frames, $(wc -l < "$OUT/log.txt") debug lines"
