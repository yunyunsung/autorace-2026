#!/usr/bin/env python3
"""bag 재생: odom + 흰 가로선 마스크로 pedestrian 로직(stopline_replay)을 열린 루프로 돌린다 (ROS 없이, rosbags 라이브러리).

bag 의 차는 정지선에 서지 않으므로 '어느 선을 언제 정지선으로 확정했나, 그때 앞바퀴 정지 위치까지 남은 거리'를 본다.
마스크 출처
  - 기본: bag 에 녹화된 /ar/lane/sl_mask (mono8)
  - --sl-npy: 오프라인 추론 결과 (N,H,W) uint8. bag 의 카메라 영상(--image-topic) N 장과 순서대로 짝짓는다

  python3 replay_stopline_bag.py <bag> [--sl-npy sl.npy] [--pitch 6.5] [--mission 3] [--stop-line-s 0]
출력: 사건(E: 진입·정지 명령 등)과 마지막 선 묶음(C: 위치/횟수). --frames 면 프레임마다(F) 줄도.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--sl-npy', help='오프라인 sl 마스크 (N,H,W) uint8, 영상 순서')
    ap.add_argument('--image-topic', default='/camera/color/image_raw/compressed')
    ap.add_argument('--sl-topic', default='/ar/lane/sl_mask')
    ap.add_argument('--pitch', type=float, default=6.5, help='camera_info(공장값)와 짝인 pitch [deg]')
    ap.add_argument('--mission', type=int, default=3)
    ap.add_argument('--stop-line-s', type=float, default=0.0)
    ap.add_argument('--replay-bin', default=None, help='stopline_replay 실행 파일 (기본: 이 스크립트 옆)')
    ap.add_argument('--frames', action='store_true', help='프레임마다 줄도 출력')
    a = ap.parse_args()

    ts = get_typestore(Stores.ROS2_HUMBLE)
    work = Path(tempfile.mkdtemp(prefix='stopline_replay_'))
    events, cam = [], None
    sl = np.load(a.sl_npy, mmap_mode='r') if a.sl_npy else None
    with Reader(Path(a.bag)) as r, open(work / 'masks.bin', 'wb') as mb:
        conns = {c.topic: c for c in r.connections}
        want = ['/odom', '/camera/color/camera_info', a.image_topic if sl is not None else a.sl_topic]
        missing = [t for t in want if t not in conns]
        if missing:
            sys.exit(f'bag 에 토픽이 없음: {missing}')
        n_img, size = 0, None
        for c, _, raw in r.messages(connections=[conns[t] for t in want]):
            m = ts.deserialize_cdr(raw, c.msgtype)
            if c.topic == '/odom':
                p = m.pose.pose.position
                events.append((stamp(m), f'O {stamp(m):.6f} {p.x:.6f} {p.y:.6f} {m.twist.twist.linear.x:.6f}'))
            elif c.topic == '/camera/color/camera_info':
                if cam is None:
                    cam = [m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height] + list(m.d[:5]) + [0.0] * (5 - len(m.d))
            elif sl is not None:   # 영상 = 오프라인 마스크 한 장
                if n_img >= len(sl):
                    break
                mb.write(np.ascontiguousarray(sl[n_img]).tobytes())
                size = sl.shape[2], sl.shape[1]
                events.append((stamp(m), f'M {stamp(m):.6f} {n_img}'))
                n_img += 1
            else:
                if m.encoding != 'mono8' or m.step != m.width:
                    continue
                mb.write(bytes(m.data))
                size = m.width, m.height
                events.append((stamp(m), f'M {stamp(m):.6f} {n_img}'))
                n_img += 1
    if cam is None or size is None:
        sys.exit('camera_info 나 마스크가 없음')
    (work / 'camera.txt').write_text(' '.join(f'{v:.10g}' for v in cam) + '\n')
    events.sort(key=lambda e: e[0])
    (work / 'events.txt').write_text('\n'.join(e[1] for e in events) + '\n')
    exe = a.replay_bin or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'stopline_replay')
    out = subprocess.run([exe, str(work / 'events.txt'), str(work / 'masks.bin'), str(work / 'camera.txt'),
                          str(size[0]), str(size[1]), str(a.pitch), str(a.mission), str(a.stop_line_s)],
                         check=True, capture_output=True, text=True).stdout
    for line in out.splitlines():
        if a.frames or line[:1] in 'EC':
            print(line)
    shutil.rmtree(work)


if __name__ == '__main__':
    main()
