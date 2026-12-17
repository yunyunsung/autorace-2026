#!/bin/bash
# 주제별 프레임 → GIF.  사용: ./make_gifs.sh <data_dir> <작업 폴더> <출력 폴더> [view ...]
# view: hero three_lane lane calib (생략하면 전부)
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${PY:-python3}"
data="$1"; work="$2"; out="$3"; shift 3
views=("$@"); [ ${#views[@]} -eq 0 ] && views=(hero three_lane lane calib)
mkdir -p "$out"
for v in "${views[@]}"; do
  rm -rf "$work/$v"
  "$PY" "$HERE/focus.py" "$data" "$work" "$v" 2>&1 | grep -v -i warn || true
  case "$v" in
    hero) w=960; fps=10 ;;
    three_lane) w=960; fps=10 ;;
    *) w=880; fps=10 ;;
  esac
  ffmpeg -v error -y -framerate "$fps" -i "$work/$v/f_%05d.png" -filter_complex \
    "scale=$w:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" \
    -loop 0 "$out/$v.gif"
  ls -la "$out/$v.gif"
done
