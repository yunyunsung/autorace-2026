#!/bin/bash
# rosbag → 인지·판단·제어 한 바퀴 시각화 영상
#
#   ./make_video.sh <출력.mp4> <bag폴더> [<bag폴더> ...]
#
# bag 을 여러 개 주면 순서대로 이어 붙인다 (예: 전체 주행 bag + 주차만 녹화한 bag).
# bag 마다 작업 폴더(WORK/<bag이름>)에 추출·추론·프레임이 남아, 다시 돌리면 이미 된 단계는 건너뛴다.
# 화면을 고친 뒤 다시 그리려면 그 bag 의 frames 폴더만 지우고 다시 돌린다.
#
# 필요한 것: bag 폴더 안 metadata.yaml, *.db3, race.log(있으면 미션 판단 기록을 씀)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${PY:-$HERE/env/venv/bin/python}"
HYB="${HYB:-$HERE/env/HybridNets}"
WEIGHT="${WEIGHT:-$HERE/env/models/hybridnets_mt_v6_best.pt}"
WORK="${WORK:-$HERE/work}"
MSGS="${MSGS:-$HERE/../../../src/ar_msgs/msg}"
WORKERS="${WORKERS:-8}"

out="$1"; shift
dirs=()
for bag in "$@"; do
  name="$(basename "$bag")"
  w="$WORK/$name"
  mkdir -p "$w"
  if [ ! -f "$w/data/data.json" ]; then
    echo "[$name] 1/3 bag 추출"
    "$PY" "$HERE/extract_all.py" "$bag" "$MSGS" "$w/data"
  fi
  nimg=$(ls "$w/data/img" | wc -l | tr -d ' ')
  nseg=$( (ls "$w/data/seg" 2>/dev/null || true) | wc -l | tr -d ' ')
  if [ "$nseg" -lt "$nimg" ]; then
    echo "[$name] 2/3 HybridNets v6 추론 ($nimg 장)"
    (cd "$HERE" && "$PY" infer.py "$w/data" "$HYB" "$WEIGHT" 0 99999)
  fi
  if [ ! -f "$w/frames/segs.json" ]; then
    echo "[$name] 3/3 프레임 그리기"
    "$PY" "$HERE/render_lap.py" "$w/data" "$w/frames" "$WORKERS"
  fi
  dirs+=("$w/frames")
done
echo "영상 합치기 → $out"
"$PY" "$HERE/assemble.py" "$out" "${dirs[@]}"
