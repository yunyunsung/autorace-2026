#!/usr/bin/env python3
"""주차 bag 재생: 실차와 같은 ar_parking 로직(C++ parking_replay)을 bag 의 odom·imu·영상·라이다로 다시 돌려
칸 선이 언제까지 보였는지, 위치를 얼마나 고쳤는지, 최종 추정 위치를 본다. (오프라인 분석 도구)

  python3 replay_parking_bag.py <bag_dir> --params <parking.yaml> --harness <parking_replay 실행 파일> [--out <폴더>]
  카메라 값은 ar_bringup/config/vehicle.yaml (공통, #28) 을 먼저 읽고 parking.yaml 을 뒤에 읽는다 (--vehicle 로 바꿈).
  # 미션 활성화 시각: /ar/cmd/parking 첫 메시지. 없으면 --activate <bag 시작 뒤 초>
  # 칸 선 검출: parking.yaml tape_source (mask = HybridNets 마스크 /ar/lane/ll_mask·sl_mask, brightness = 영상 밝기).
  #   마스크가 녹화 안 된 bag 은 --mask-npz <파일> (stamp, ll, sl 배열: 오프라인 추론 결과) 로 준다.

필요: pip install rosbags numpy pillow matplotlib   (ROS 를 source 하지 않아도 됨)
결과: <out>/summary.txt, replay.csv (영상 프레임마다), replay.png (주차 구역 위 추정 경로)
"""
import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

ACK = 'float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\nfloat32 acceleration\nfloat32 jerk\n'
VISION_PERIOD = 1.0 / 15.0   # parking_node vision_rate_hz 와 같게


def stamp(m, t_bag):
    s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    return s if s > 0 else t_bag


def default_vehicle_yaml():
    """ar_bringup/config/vehicle.yaml: 소스 트리(이 스크립트 기준) 또는 설치된 share"""
    here = os.path.dirname(os.path.abspath(__file__))
    src = os.path.join(here, '..', '..', 'ar_bringup', 'config', 'vehicle.yaml')
    if os.path.exists(src):
        return os.path.normpath(src)
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('ar_bringup'), 'config', 'vehicle.yaml')
    except Exception:  # noqa: BLE001
        return None


def flat_params(yaml_path):
    """parking.yaml 의 key: value (숫자·불) 만"""
    out = {}
    for line in open(yaml_path, encoding='utf-8'):
        m = re.match(r'^\s+([a-z_]+):\s*([^#\s]+)', line)
        if not m:
            continue
        k, v = m.group(1), m.group(2).strip('"')
        if v in ('true', 'false'):
            out[k] = 1.0 if v == 'true' else 0.0
        else:
            try:
                out[k] = float(v)
            except ValueError:
                pass
    return out


def parse_source_and_dist(yaml_path):
    """camera_intrinsics_source (문자열) 와 cam_dist (리스트) 를 뽑는다. parking_replay.cpp 가 source.txt 로 받는다."""
    src = 'yaml'
    dist = [0.12412820056754428, -0.20032223539401411, -0.006012395226057269,
            -0.0029489188463282003, -0.005925371395923599]   # 체커보드 기본값
    for line in open(yaml_path, encoding='utf-8'):
        m = re.match(r'^\s+camera_intrinsics_source:\s*"?([a-z]+)"?', line)
        if m:
            src = m.group(1)
        m = re.match(r'^\s+cam_dist:\s*\[([^\]]+)\]', line)
        if m:
            dist = [float(x) for x in m.group(1).split(',')]
    return src, dist


def parse_string(yaml_path, key, default):
    """parking.yaml 의 문자열 파라미터 하나 (따옴표 있어도 됨)"""
    for line in open(yaml_path, encoding='utf-8'):
        m = re.match(r'^\s+' + key + r':\s*"?([^"#\s]+)"?', line)
        if m:
            return m.group(1)
    return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--params', required=True)
    ap.add_argument('--vehicle', default=None, help='카메라 공통 값 (기본: ar_bringup/config/vehicle.yaml)')
    ap.add_argument('--harness', required=True)
    ap.add_argument('--out', default=None)
    ap.add_argument('--activate', type=float, default=None, help='bag 시작 뒤 이 초에 미션 활성화 (/ar/cmd/parking 이 없을 때)')
    ap.add_argument('--tape-source', choices=('mask', 'brightness'), default=None,
                    help='칸 선 검출 방식 (기본: parking.yaml tape_source)')
    ap.add_argument('--mask-npz', default=None,
                    help='마스크를 bag 대신 이 파일에서: stamp[N] (영상 header 시각), ll[N,H,W], sl[N,H,W] (0 이 아니면 선)')
    a = ap.parse_args()
    tape_source = a.tape_source or parse_string(a.params, 'tape_source', 'brightness')
    ll_topic = parse_string(a.params, 'll_mask_topic', '/ar/lane/ll_mask')
    sl_topic = parse_string(a.params, 'sl_mask_topic', '/ar/lane/sl_mask')
    bag = Path(a.bag)
    out = Path(a.out or (bag.parent / (bag.name + '_replay')))
    (out / 'frames').mkdir(parents=True, exist_ok=True)
    (out / 'masks').mkdir(parents=True, exist_ok=True)

    ts = get_typestore(Stores.ROS2_HUMBLE)
    ts.register(get_types_from_msg(ACK, 'ackermann_msgs/msg/AckermannDrive'))
    odom, imu, frames, scans, cmd_t, debug = [], [], [], [], [], []
    ll_msgs, sl_msgs = {}, {}   # 영상 header 시각 → mono8 마스크
    info = None
    with Reader(bag) as r:
        topics = {c.topic: c for c in r.connections}
        img_topic = next((t for t in ('/camera/color/image_raw/compressed', '/camera/color/image_raw') if t in topics), None)
        want = {'/odom', '/imu', '/scan', '/camera/color/camera_info', '/ar/cmd/parking', '/parking/debug'}
        want |= {ll_topic, sl_topic} if tape_source == 'mask' else {img_topic}
        conns = [c for c in r.connections if c.topic in want]
        t0 = r.start_time * 1e-9   # --activate·요약 시각의 기준 = bag 시작
        for c, t, raw in r.messages(connections=conns):
            tb = t * 1e-9
            if c.topic == '/ar/cmd/parking':
                cmd_t.append(tb)
                continue
            m = ts.deserialize_cdr(raw, c.msgtype)
            if c.topic == '/odom':
                odom.append((stamp(m, tb), m.twist.twist.linear.x))
            elif c.topic == '/imu':
                imu.append((stamp(m, tb), m.angular_velocity.z))
            elif c.topic == '/scan':
                scans.append((stamp(m, tb), m.angle_min, m.angle_increment, np.asarray(m.ranges, dtype=np.float32)))
            elif c.topic == '/camera/color/camera_info' and info is None:
                info = (list(m.k), list(m.d), m.width, m.height)
            elif c.topic == '/parking/debug':
                debug.append((tb, m.data))
            elif c.topic == img_topic:
                frames.append((stamp(m, tb), c.msgtype, m))
            elif c.topic in (ll_topic, sl_topic):
                arr = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width]
                (ll_msgs if c.topic == ll_topic else sl_msgs)[round(stamp(m, tb), 6)] = arr
    masks = []   # (영상 시각, ll, sl 또는 None)
    if tape_source == 'mask':
        if a.mask_npz:
            z = np.load(a.mask_npz)
            masks = [(float(t), z['ll'][i], z['sl'][i]) for i, t in enumerate(z['stamp'])]
        else:
            masks = [(t, ll, sl_msgs.get(t)) for t, ll in sorted(ll_msgs.items())]
            if masks and not sl_msgs:
                print(f'경고: {sl_topic} 이 bag 에 없습니다. 차선 채널만으로는 시작선을 못 잡습니다 (--mask-npz 참고)')
        masks.sort(key=lambda q: q[0])
    n_vis = len(masks) if tape_source == 'mask' else len(frames)
    if not odom or not n_vis or info is None:
        what = f'마스크({ll_topic})' if tape_source == 'mask' else '영상'
        sys.exit(f'bag 에 /odom·{what}·camera_info 가 모두 있어야 합니다 (odom {len(odom)}, {what} {n_vis}, info {info is not None})')
    t_act = (cmd_t[0] - 0.02) if cmd_t else (t0 + a.activate if a.activate is not None else None)
    if t_act is None:
        sys.exit('/ar/cmd/parking 이 없습니다. --activate <초> 로 미션 활성화 시각을 주세요')

    # 영상: 활성화 뒤 15 Hz 로 (노드와 같음), RGB 로 풀어 저장
    events, last_vis = [], -1e9
    for i, (t, typ, m) in enumerate(frames):
        if t < t_act or t - last_vis < VISION_PERIOD:
            continue
        last_vis = t
        if typ.endswith('CompressedImage'):
            import io
            im = np.asarray(Image.open(io.BytesIO(bytes(m.data))).convert('RGB'))
        else:
            im = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
            if m.encoding == 'bgr8':
                im = im[..., ::-1]
        p = out / 'frames' / f'{i:05d}.rgb'
        np.ascontiguousarray(im).tofile(p)
        events.append((t, f'F {t:.6f} {p}'))
    # 마스크: 영상과 같은 주기로. M 시각 폭 높이 ll파일 sl파일(없으면 -)
    last_vis = -1e9
    for i, (t, ll, sl) in enumerate(masks):
        if t < t_act or t - last_vis < VISION_PERIOD:
            continue
        last_vis = t
        h_, w_ = ll.shape
        pl = out / 'masks' / f'{i:05d}_ll.u8'
        np.ascontiguousarray((ll != 0).astype(np.uint8) * 255).tofile(pl)
        ps = '-'
        if sl is not None:
            ps = out / 'masks' / f'{i:05d}_sl.u8'
            np.ascontiguousarray((sl != 0).astype(np.uint8) * 255).tofile(ps)
        events.append((t, f'M {t:.6f} {w_} {h_} {pl} {ps}'))
    # odom: 지난 odom 이후 자이로 평균 (노드와 같음)
    it, gz_last = 0, 0.0
    imu.sort()
    for t, vx in sorted(odom):
        g = []
        while it < len(imu) and imu[it][0] <= t:
            g.append(imu[it][1])
            it += 1
        gz = float(np.mean(g)) if g else gz_last
        gz_last = gz
        events.append((t, f'O {t:.6f} {vx:.6f} {gz:.6f}'))
    for t, amin, inc, rr in scans:
        if t >= t_act - 0.5:
            events.append((t, f'S {t:.6f} {amin:.6f} {inc:.8f} {len(rr)} ' + ' '.join(f'{x:.4f}' for x in rr)))
    events.append((t_act, f'A {t_act:.6f}'))
    events.sort(key=lambda e: e[0])
    (out / 'events.txt').write_text('\n'.join(e[1] for e in events) + '\n')
    k, d, w, h = info
    dd = (list(d) + [0.0] * 8)[:8]
    (out / 'camera.txt').write_text(f'{k[0]} {k[4]} {k[2]} {k[5]} {w} {h} ' + ' '.join(map(str, dd)) + '\n')
    vehicle = a.vehicle or default_vehicle_yaml()
    if not vehicle or not os.path.exists(vehicle):
        sys.exit('vehicle.yaml 을 못 찾음 (--vehicle 로 지정). 카메라 값이 없으면 실차와 다른 바닥 좌표로 재생된다')
    prm = {**flat_params(vehicle), **flat_params(a.params)}   # 노드 설정이 뒤 (launch 순서와 같게)
    (out / 'params.txt').write_text(''.join(f'{kk} {vv}\n' for kk, vv in prm.items()))
    # 내부값 출처(문자열)와 왜곡계수(벡터)는 flat_params(스칼라) 로 안 담기므로 source.txt 에 따로 쓴다.
    # parking_replay.cpp 가 읽는다: 첫 토큰 = source, 그 뒤 = cam_dist k1 k2 p1 p2 k3.
    src, dist = parse_source_and_dist(vehicle)
    if parse_string(a.params, 'camera_intrinsics_source', None):   # parking.yaml 이 덮어쓰면 그쪽 (지금은 없음)
        src, dist = parse_source_and_dist(a.params)
    (out / 'source.txt').write_text(src + ' ' + ' '.join(map(str, dist)) + '\n')

    res = subprocess.run([a.harness, str(out)], capture_output=True, text=True)
    if res.returncode != 0:
        sys.exit('parking_replay 실패:\n' + res.stderr)
    (out / 'replay_raw.txt').write_text(res.stdout)
    cols = ['t', 'phase', 'anchored', 'x', 'y', 'yaw', 'white', 'has_line', 'x_near', 'offset', 'ok', 'n',
            'dx', 'dy', 'dyaw', 'ix', 'iy', 'iyaw', 's', 'min_margin', 'anchor_now']
    rows = [ln[2:].split(',') for ln in res.stdout.splitlines() if ln.startswith('F,')]
    evs = [ln[4:] for ln in res.stdout.splitlines() if ln.startswith('#EV')]
    final = next((ln for ln in res.stdout.splitlines() if ln.startswith('#FINAL')), '')
    plen = next((ln for ln in res.stdout.splitlines() if ln.startswith('#PATH_LEN')), '')
    intr = next((ln for ln in res.stdout.splitlines() if ln.startswith('#INTR')), '')
    with open(out / 'replay.csv', 'w') as f:
        f.write(','.join(cols) + '\n')
        for rw in rows:
            f.write(','.join(rw) + '\n')

    # 요약
    R = [dict(zip(cols, rw)) for rw in rows]
    for rr in R:
        for kk in cols:
            if kk != 'phase':
                rr[kk] = float(rr[kk])
    anch = [rr for rr in R if rr['anchored']]
    oks = [rr for rr in anch if rr['ok']]
    lines = [f'bag: {bag}', f'활성화: bag 시작 +{t_act - t0:.2f} s ({"/ar/cmd/parking" if cmd_t else "--activate"})',
             f'칸 선 검출: {tape_source}' + (f' ({a.mask_npz})' if tape_source == 'mask' and a.mask_npz else ''),
             f'영상 처리 {len(R)} 장 (15 Hz), 위치 확정 뒤 {len(anch)} 장 중 정합 성공 {len(oks)} 장', intr, plen, '', '단계 전환:']
    lines += [f'  +{float(e.split()[0]) - t0:6.2f}s  {e.split(" ", 1)[1]}' for e in evs]
    if oks:
        last = oks[-1]
        end_s = anch[-1]['s'] if anch else 0.0
        lines += ['', f'마지막 정합 성공: +{last["t"] - t0:.2f} s, 경로 진행 s={last["s"]:.3f} m '
                  f'→ 그 뒤 영상 보정 없이 {max(0.0, end_s - last["s"]):.3f} m 더 감 (바퀴 거리만)']
        dx = np.array([rr['dx'] for rr in oks]) * 0.5
        dy = np.array([rr['dy'] for rr in oks]) * 0.5
        lines += [f'정합 보정 (반영량, 50%): x 평균 {dx.mean() * 100:+.1f} cm (최대 {np.abs(dx).max() * 100:.1f}), '
                  f'y 평균 {dy.mean() * 100:+.1f} cm (최대 {np.abs(dy).max() * 100:.1f})']
        # 구간별 (진행 s 로 나눔: 직진 / 회전 / 칸 안)
        turn_x = float(plen.split()[3]) if plen else 0.8
        for name, sel in (('회랑', lambda q: q['x'] < turn_x), ('회전', lambda q: q['x'] >= turn_x and q['yaw'] > -80),
                          ('칸 안', lambda q: q['yaw'] <= -80)):
            sub = [q for q in anch if sel(q)]
            so = [q for q in sub if q['ok']]
            if sub:
                lines.append(f'  {name}: 영상 {len(sub)} 장, 정합 성공 {len(so)} 장, 맞은 점 평균 '
                             f'{np.mean([q["n"] for q in so]) if so else 0:.0f}')
    lines += ['', final]
    mfin = re.search(r'cx=(\S+) dyaw=(\S+) dy=(\S+)', final)
    if mfin:
        lines += [f'정지 자세: 옆 오차 cx={float(mfin.group(1)) * 100:+.1f} cm, '
                  f'방향 오차 dyaw={float(mfin.group(2)):+.1f}°, 깊이 오차 dy={float(mfin.group(3)) * 100:+.1f} cm']
    if debug:
        lines += [f'실차 /parking/debug 마지막: {debug[-1][1]}']
    (out / 'summary.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))

    # 그림: 주차 구역 (P 좌표) 위 추정 경로
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for fam in ('AppleGothic', 'NanumGothic', 'Noto Sans CJK KR'):
        plt.rcParams['font.family'] = fam
        break
    plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(figsize=(10, 8))
    W = lambda xs, ys, **kw: ax.plot(xs, ys, **kw)   # noqa: E731
    W([-1.5, 2.51], [0.25, 0.25], color='orange', lw=2)
    W([0, 0], [-0.25, 0.25], color='gray', lw=4)
    for xx in (0.47, 0.99, 1.51, 2.03):
        W([xx, xx], [-0.27, -1.49], color='gray' if xx in (0.99, 1.51) else 'orange', lw=1.5)
    for yy in (-0.27, -0.88):
        W([0.47, 2.03], [yy, yy], color='gray', lw=1.5)
    ax.add_patch(plt.Rectangle((1.0, -0.87), 0.5, 0.59, fill=False, ec='green', ls='--', lw=2))
    if anch:
        X = np.array([q['x'] for q in anch])
        Y = np.array([q['y'] for q in anch])
        ok = np.array([q['ok'] for q in anch]) > 0
        W(X, Y, color='#3070ff', lw=1.5, label='추정 뒷축 경로')
        ax.scatter(X[ok], Y[ok], s=14, c='#20c040', label='칸 선 정합 성공 프레임', zorder=3)
        ax.scatter(X[~ok], Y[~ok], s=10, c='#ff5050', label='정합 실패/선 안 보임', zorder=3)
        q = anch[-1]
        th = np.radians(q['yaw'])
        fx, fy, lx, ly = np.cos(th), np.sin(th), -np.sin(th), np.cos(th)
        F, Rr, H = prm.get('body_front', 0.26), prm.get('body_rear', 0.06), prm.get('body_half_width', 0.11)
        cs = [(q['x'] + a1 * fx + b1 * lx, q['y'] + a1 * fy + b1 * ly) for a1, b1 in ((F, H), (F, -H), (-Rr, -H), (-Rr, H), (F, H))]
        W([c[0] for c in cs], [c[1] for c in cs], color='black', lw=2, label='마지막 추정 차체')
    ax.set_aspect('equal')
    ax.set_xlim(-1.3, 2.3)
    ax.set_ylim(-1.6, 0.5)
    ax.grid(alpha=.3)
    if anch:
        ax.legend(loc='lower left', fontsize=9)
    ax.set_title(f'주차 재생: {bag.name} (P 좌표: 원점 = 시작선 × 회랑 중심, x 동쪽, y 북쪽)')
    fig.tight_layout()
    fig.savefig(out / 'replay.png', dpi=110)
    print('saved', out / 'replay.png')


if __name__ == '__main__':
    main()
