#!/usr/bin/env python3
"""카메라 보정 도구: 체커보드 내부 보정(K, D)과 지면 표식 외부 보정(장착 위치, 자세).

결과는 fma_bev 형식이다. 왜곡 모델은 plumb_bob(D 5개), 차량 좌표는 x 앞, y 왼쪽, z 위,
장착 회전은 Rz(yaw)*Ry(pitch)*Rx(roll)이고 roll=0 에서 양의 pitch 가 하향이다.

  capture    영상에서 보드가 보이는 프레임 수집 (ROS 토픽 또는 bag)
  intrinsic  수집한 이미지로 K, D 계산, 따로 떼어 둔 이미지로 검증, YAML 저장
  points     영상에서 지면 표식을 클릭해 CSV 작성 (x_m, y_m 은 줄자 값을 직접 입력)
  board-points  바닥에 눕힌 체커보드의 교차점을 CSV 에 추가 (가까운 변의 양 끝 교차점만 줄자로 잰다)
  extrinsic  CSV 로 장착 위치·자세 계산, 표식을 하나씩 뺀 거리 오차 검증, BEV 확인 이미지 저장

내부 보정 오차가 작아도 외부 자세가 맞다는 뜻은 아니다. 거리 정확도는 extrinsic 의 검증 값으로 판단한다.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import yaml

# LIMO Pro 치수 (smoony0226/limo-viewer, WeGo Limo Wiki 공식 스펙). 원점은 뒷바퀴 축 중앙 바로 아래 바닥 [m]
# 뷰어에서 '실측 전 추정'으로 표시한 카메라 높이·위치는 쓰지 않는다. 카메라 값은 줄자 실측으로 넣는다
LIMO = dict(wheelbase=0.200, track=0.175, wheel_radius=0.045, wheel_width=0.045,
            length=0.322, width=0.220, height=0.251)
LIMO["front_axle_x"] = LIMO["wheelbase"]                                   # 대회 판정 기준: 앞바퀴
LIMO["front_bumper_x"] = LIMO["wheelbase"] / 2 + LIMO["length"] / 2        # 차체 중심이 두 축 가운데라고 가정 (뷰어와 같음)
LIMO["rear_bumper_x"] = LIMO["wheelbase"] / 2 - LIMO["length"] / 2
LIMO_CAMERA_INIT = dict(x=0.244, height=0.19, pitch=5.0)                  # 2026-11-05 줄자 cam_x 9.6인치, 높이 19cm, bag 피치

R_CAM_FROM_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
CB_FLAGS = cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
GUIDE_RMS_PX = 1.0       # 경험적 기준. 초과 시 경고만 한다
GUIDE_COVERAGE = 0.6


# ── 좌표 ──
def rotation_base_from_optical(roll_deg, pitch_deg, yaw_deg):
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx @ R_CAM_FROM_OPTICAL


def angles_from_rotation(r_base_from_optical):
    r = r_base_from_optical @ R_CAM_FROM_OPTICAL.T
    pitch = math.asin(float(np.clip(-r[2, 0], -1.0, 1.0)))
    roll = math.atan2(r[2, 1], r[2, 2])
    yaw = math.atan2(r[1, 0], r[0, 0])
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def project_base(points, intr, r_bo, t_base):
    """차량 좌표 점 Nx3 → 픽셀 Nx2. fma_bev CameraModel::project 와 같은 식이다."""
    q = (np.asarray(points, float) - t_base) @ r_bo
    rvec, _ = cv2.Rodrigues(np.eye(3))
    px, _ = cv2.projectPoints(q.reshape(-1, 1, 3), rvec, np.zeros(3), intr["K"], intr["D"])
    return px.reshape(-1, 2), q[:, 2]


def pixel_to_ground(pixels, intr, r_bo, t_base, ground_z):
    und = cv2.undistortPoints(np.asarray(pixels, float).reshape(-1, 1, 2), intr["K"], intr["D"]).reshape(-1, 2)
    rays = np.c_[und, np.ones(len(und))] @ r_bo.T
    s = (ground_z - t_base[2]) / rays[:, 2]
    return t_base + rays * s[:, None]


# ── 보정 파일 ──
def load_intrinsics(path):
    with open(path, encoding="utf8") as f:
        y = yaml.safe_load(f)
    if y["distortion_model"] != "plumb_bob" or len(y["distortion_coefficients"]["data"]) != 5:
        sys.exit("plumb_bob, 계수 5개 파일만 지원합니다")
    return {"width": int(y["image_width"]), "height": int(y["image_height"]),
            "K": np.array(y["camera_matrix"]["data"], float).reshape(3, 3),
            "D": np.array(y["distortion_coefficients"]["data"], float), "name": y.get("camera_name", "")}


def write_intrinsics(path, name, size, K, D, comment):
    k = ", ".join(repr(float(v)) for v in K.ravel())
    d = ", ".join(repr(float(v)) for v in D.ravel()[:5])
    text = (f"# {comment}\nimage_width: {size[0]}\nimage_height: {size[1]}\ncamera_name: {name}\n"
            f"camera_matrix:\n  rows: 3\n  cols: 3\n  data: [{k}]\ndistortion_model: plumb_bob\n"
            f"distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [{d}]\n")
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w", encoding="utf8") as f:
        f.write(text)


# ── 체커보드 ──
def board_points(cols, rows, square):
    p = np.zeros((cols * rows, 3), np.float32)
    p[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    return p


def find_board(gray, cols, rows):
    ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows), flags=CB_FLAGS)
    return corners.reshape(-1, 2).astype(np.float32) if ok else None


def find_board_on_ground(gray, cols, rows, intr, r_bo, t_base, ground_z=0.0, res=0.003):
    """바닥에 눕힌 보드는 낮은 카메라에서 납작해 그대로는 검출이 안 된다.
    대략적인 장착값으로 위에서 본 영상으로 펴서 찾고, 교차점을 원본 픽셀로 되돌려 다듬는다.
    장착값은 펴는 데만 쓰므로 최종 교차점 좌표에는 영향이 거의 없다."""
    xs = np.arange(2.3, 0.4, -res)
    ys = np.arange(0.8, -0.8, -res)
    gy, gx = np.meshgrid(ys, xs)
    px, qz = project_base(np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, ground_z)], intr, r_bo, t_base)
    mx = px[:, 0].reshape(gx.shape).astype(np.float32)
    my = px[:, 1].reshape(gx.shape).astype(np.float32)
    bad = (qz.reshape(gx.shape) <= 0)
    mx[bad] = -1
    my[bad] = -1
    top = cv2.remap(gray, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=128)
    c = find_board(top, cols, rows)
    if c is None:
        return None
    back = np.stack([cv2.remap(mx, c[:, 0].reshape(-1, 1), c[:, 1].reshape(-1, 1), cv2.INTER_LINEAR).ravel(),
                     cv2.remap(my, c[:, 0].reshape(-1, 1), c[:, 1].reshape(-1, 1), cv2.INTER_LINEAR).ravel()], axis=1).astype(np.float32)
    term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01)
    fine = cv2.cornerSubPix(gray, back.reshape(-1, 1, 2), (3, 3), (-1, -1), term).reshape(-1, 2).astype(np.float32)
    # 칸이 납작하면 보정이 옆 교차점으로 튈 수 있다. 많이 움직인 점은 펴진 영상의 위치를 그대로 쓴다
    moved = np.linalg.norm(fine - back, axis=1) > 1.5
    fine[moved] = back[moved]
    return fine


def pose_signature(corners, size, cols):
    """보드 위치·크기·기울기. 비슷한 자세만 쌓이지 않게 비교한다."""
    w, h = size
    c = corners.mean(axis=0)
    area = cv2.contourArea(cv2.convexHull(corners)) / (w * h)
    top = np.linalg.norm(corners[cols - 1] - corners[0])
    bottom = np.linalg.norm(corners[-1] - corners[-cols])
    left = np.linalg.norm(corners[-cols] - corners[0])
    right = np.linalg.norm(corners[-1] - corners[cols - 1])
    return np.array([c[0] / w, c[1] / h, 3 * math.sqrt(area), 3 * (top - bottom) / max(top, bottom),
                     3 * (left - right) / max(left, right)])


def coverage(corner_sets, size, grid=(6, 4)):
    hit = np.zeros(grid[::-1], bool)
    for c in corner_sets:
        ix = np.clip((c[:, 0] / size[0] * grid[0]).astype(int), 0, grid[0] - 1)
        iy = np.clip((c[:, 1] / size[1] * grid[1]).astype(int), 0, grid[1] - 1)
        hit[iy, ix] = True
    return float(hit.mean())


# ── 영상 입력 ──
def frames_from_bag(uri, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, Image
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = CompressedImage if topic.endswith("compressed") else Image
    while r.has_next():
        _, data, _ = r.read_next()
        yield msg_to_bgr(deserialize_message(data, cls))


def frames_from_topic(topic, seconds):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    rclpy.init()
    node = Node("calib_capture")
    box = {"msg": None, "n": 0}

    def cb(m):
        box["msg"] = m
        box["n"] += 1
    node.create_subscription(CompressedImage if topic.endswith("compressed") else Image, topic, cb, qos_profile_sensor_data)
    t0, warned = time.time(), False
    try:
        while not seconds or time.time() - t0 < seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
            if box["msg"] is not None:
                msg, box["msg"] = box["msg"], None
                yield msg_to_bgr(msg)
            elif box["n"] == 0 and not warned and time.time() - t0 > 5:
                print(f"{topic} 에서 영상이 안 들어옵니다. 카메라와 토픽 이름을 확인하세요", flush=True)
                warned = True
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def msg_to_bgr(m):
    if hasattr(m, "format"):
        return cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    if m.encoding == "rgb8":
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
    if m.encoding == "bgr8":
        return a.copy()
    raise ValueError(f"지원하지 않는 encoding: {m.encoding}")


# ── 명령 ──
def cmd_capture(a):
    os.makedirs(a.out, exist_ok=True)
    src = frames_from_bag(a.bag, a.topic) if a.bag else frames_from_topic(a.topic, a.seconds)
    saved, sigs, prev, last_t, seen, found = [], [], None, 0.0, 0, 0
    size = None
    # 이미 찍은 이미지는 덮어쓰지 않고 이어서 저장한다
    for path in sorted(glob.glob(os.path.join(a.out, f"{a.prefix}_*.png"))):
        img = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        c = find_board(img, a.cols, a.rows) if img is not None else None
        saved.append(path)
        if c is not None:
            sigs.append(pose_signature(c, (img.shape[1], img.shape[0]), a.cols))
    next_id = max((int(os.path.splitext(p)[0].rsplit("_", 1)[1]) for p in saved), default=-1) + 1
    if saved:
        print(f"기존 이미지 {len(saved)}장에 이어서 저장합니다", flush=True)
    print(f"보드 내부 교차점 {a.cols}x{a.rows} 를 찾습니다. 위치, 거리, 기울기를 바꿔 가며 잠깐씩 멈춰 주세요. 목표 {a.target}장", flush=True)
    for bgr in src:
        if bgr is None:
            continue
        seen += 1
        if seen % a.stride:
            continue
        size = (bgr.shape[1], bgr.shape[0])
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners = find_board(gray, a.cols, a.rows)
        status = "NO BOARD"
        if corners is not None:
            found += 1
            still = prev is not None and float(np.linalg.norm(corners - prev, axis=1).max()) < a.still_px
            sig = pose_signature(corners, size, a.cols)
            near = min((float(np.linalg.norm(sig - s)) for s in sigs), default=9.0)
            blur = cv2.Laplacian(gray, cv2.CV_64F).var()
            status = "HOLD STILL" if not still else "CHANGE POSE" if near < a.min_change else "SAVED"
            if a.bag:
                still = True
            if still and near >= a.min_change and time.time() - last_t >= (0 if a.bag else 0.5):
                path = os.path.join(a.out, f"{a.prefix}_{next_id:03d}.png")
                next_id += 1
                cv2.imwrite(path, bgr)
                saved.append(path)
                sigs.append(sig)
                last_t = time.time()
                print(f"  저장 {len(saved)}/{a.target}  선명도 {blur:.0f}", flush=True)
            prev = corners
        else:
            prev = None
        if a.show:
            view = bgr.copy()
            if corners is not None:
                cv2.drawChessboardCorners(view, (a.cols, a.rows), corners.reshape(-1, 1, 2), True)
            cv2.putText(view, f"{status} {len(saved)}/{a.target}", (10, 30), 0, 0.8, (0, 255, 255), 2)
            cv2.imshow("capture", view)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
        if len(saved) >= a.target:
            break
    print(f"처리 {seen}프레임, 보드 검출 {found}회, 저장 {len(saved)}장 → {a.out}")
    if size:
        print(f"해상도 {size[0]}x{size[1]}. 보정은 실제 주행과 같은 해상도로 해야 합니다")


def cmd_intrinsic(a):
    paths = sorted(p for e in ("png", "jpg", "jpeg") for p in glob.glob(os.path.join(a.images, f"*.{e}")))
    if not paths:
        sys.exit(f"이미지가 없습니다: {a.images}")
    obj0 = board_points(a.cols, a.rows, a.square)
    corners_all, used, size = [], [], None
    for p in paths:
        img = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
        s = (img.shape[1], img.shape[0])
        if size is None:
            size = s
        elif s != size:
            sys.exit(f"해상도가 섞여 있습니다: {p} {s} (기준 {size})")
        c = find_board(img, a.cols, a.rows)
        if c is not None:
            corners_all.append(c)
            used.append(p)
    n = len(corners_all)
    print(f"이미지 {len(paths)}장 중 보드 검출 {n}장, 해상도 {size[0]}x{size[1]}")
    if n < a.min_images:
        sys.exit(f"보드가 검출된 이미지가 {a.min_images}장 이상 필요합니다")

    test_idx = set(range(a.holdout - 1, n, a.holdout))
    train = [i for i in range(n) if i not in test_idx]
    flags = cv2.CALIB_FIX_K3 if a.fix_k3 else 0
    objs = [obj0.astype(np.float32).reshape(-1, 1, 3)] * len(train)
    pts = [corners_all[i].reshape(-1, 1, 2) for i in train]
    rms, K, D, _, _ = cv2.calibrateCamera(objs, pts, size, None, None, flags=flags)
    D = D.ravel()[:5]

    # 학습에 쓰지 않은 이미지: 보드 자세만 다시 풀고 재투영 오차를 잰다
    errs = {}
    for i in sorted(test_idx):
        ok, rv, tv = cv2.solvePnP(obj0, corners_all[i], K, D)
        px, _ = cv2.projectPoints(obj0, rv, tv, K, D)
        e = np.linalg.norm(px.reshape(-1, 2) - corners_all[i], axis=1)
        errs[os.path.basename(used[i])] = float(np.sqrt((e ** 2).mean()))
    hold = math.sqrt(np.mean(np.square(list(errs.values())))) if errs else float("nan")
    cov = coverage([corners_all[i] for i in train], size)
    hfov = 2 * math.degrees(math.atan(size[0] / (2 * K[0, 0])))

    print(f"K: fx {K[0, 0]:.2f}  fy {K[1, 1]:.2f}  cx {K[0, 2]:.2f}  cy {K[1, 2]:.2f}  (가로 화각 {hfov:.1f}°)")
    print(f"D: k1 {D[0]:+.4f}  k2 {D[1]:+.4f}  p1 {D[2]:+.5f}  p2 {D[3]:+.5f}  k3 {D[4]:+.4f}")
    print(f"재투영 RMS: 학습 {len(train)}장 {rms:.3f}px | 검증 {len(errs)}장 {hold:.3f}px")
    print(f"영상 영역 커버리지: {cov * 100:.0f}%")
    warns = []
    if hold > GUIDE_RMS_PX:
        worst = sorted(errs.items(), key=lambda kv: -kv[1])[:3]
        warns.append(f"검증 RMS 가 {GUIDE_RMS_PX}px 를 넘습니다. 오차가 큰 이미지: {worst}")
    if cov < GUIDE_COVERAGE:
        warns.append("보드가 영상 일부에만 찍혔습니다. 가장자리까지 더 찍으세요")
    if abs(K[0, 0] / K[1, 1] - 1) > 0.02:
        warns.append("fx 와 fy 가 2% 넘게 다릅니다. 보드 평탄도와 칸 크기를 확인하세요")
    for w in warns:
        print("경고:", w)
    comment = f"calib_tool {time.strftime('%Y-%m-%d')} 체커보드 {a.cols}x{a.rows} {a.square}m, 학습 {rms:.3f}px, 검증 {hold:.3f}px"
    write_intrinsics(a.out, a.name, size, K, D, comment)
    print("저장:", a.out)
    if a.report:
        with open(a.report, "w", encoding="utf8") as f:
            json.dump(dict(rms_train=rms, rms_holdout=hold, holdout=errs, coverage=cov, images=used, warnings=warns), f, ensure_ascii=False, indent=1)


def load_points(path):
    with open(path, encoding="utf8", newline="") as f:
        rows = [r for r in csv.DictReader(f) if not str(r.get("x_m", "")).startswith("#")]
    if not rows:
        sys.exit(f"표식이 없습니다: {path}")
    xy = np.array([[float(r["x_m"]), float(r["y_m"])] for r in rows])
    uv = np.array([[float(r["u"]), float(r["v"])] for r in rows])
    return xy, uv


def cmd_points(a):
    img = cv2.imread(a.image)
    if img is None:
        sys.exit(f"이미지를 열 수 없습니다: {a.image}")
    rows = []
    if os.path.exists(a.out):
        xy, uv = load_points(a.out)
        rows = [[*p, *q] for p, q in zip(xy, uv)]
    win = "points: click marker, type x y in terminal, q to quit"
    click = []
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, lambda e, x, y, *_: click.append((x, y)) if e == cv2.EVENT_LBUTTONDOWN else None)
    print("표식을 정확히 클릭한 뒤, 터미널에 차량 기준 거리 'x y'[m]를 입력하세요. 건너뛰기는 빈 줄입니다")
    while True:
        view = img.copy()
        for i, r in enumerate(rows):
            cv2.drawMarker(view, (int(r[2]), int(r[3])), (0, 0, 255), cv2.MARKER_CROSS, 14, 1)
            cv2.putText(view, f"{i}:{r[0]:.2f},{r[1]:.2f}", (int(r[2]) + 6, int(r[3]) - 6), 0, 0.45, (0, 255, 255), 1)
        cv2.imshow(win, view)
        k = cv2.waitKey(30) & 0xFF
        if k == ord("q"):
            break
        if click:
            u, v = click.pop()
            s = input(f"픽셀 ({u}, {v}) 의 x y [m]: ").split()
            if len(s) == 2:
                rows.append([float(s[0]), float(s[1]), float(u), float(v)])
                write_points(a.out, rows)
                print(f"  {len(rows)}개 저장")
    cv2.destroyAllWindows()


def ground_board_points(gray, cols, rows, left, right, square_nominal, intr, r_bo, t_base):
    """바닥에 눕힌 보드의 교차점 → (x, y, u, v). left, right 는 차에 가까운 쪽 변의 양 끝 교차점 실측값.
    영상 아래쪽이 차에 가까우므로, 검출한 격자를 그 변이 첫 행이 되도록 돌려서 맞춘다."""
    c = find_board_on_ground(gray, cols, rows, intr, r_bo, t_base)
    if c is None:
        return None, "보드를 찾지 못했습니다"
    g = c.reshape(rows, cols, 2)
    left, right = np.array(left, float), np.array(right, float)
    span = float(np.linalg.norm(right - left))
    best, best_gap = None, 0.0
    for k in range(4):
        r = np.rot90(g, k)
        if abs(span - (r.shape[1] - 1) * square_nominal) > 0.03:    # 잰 변의 길이로 긴 변, 짧은 변을 구분
            continue
        if r[0][-1, 0] < r[0][0, 0]:                                # 앞쪽 변을 영상 왼쪽→오른쪽 순서로
            r = r[:, ::-1]
        gap = float(r[0][:, 1].mean() - r[-1][:, 1].mean())         # 차에 가까운 변일수록 영상 아래쪽
        if gap > best_gap:
            best, best_gap = r, gap
    if best is None:
        return None, f"두 교차점 거리 {span:.3f}m 가 보드 변 길이와 맞지 않습니다. 교차점 위치와 좌우를 확인하세요"
    n_u = best.shape[1] - 1
    u = (right - left) / span
    v = np.array([-u[1], u[0]])
    if v[0] < 0:
        return None, "왼쪽과 오른쪽이 바뀐 것 같습니다 (y 는 왼쪽이 + 입니다)"
    sq = span / n_u
    out = []
    for i in range(best.shape[0]):
        for j in range(best.shape[1]):
            xy = left + u * j * sq + v * i * sq
            out.append([float(xy[0]), float(xy[1]), float(best[i, j, 0]), float(best[i, j, 1])])
    return out, None


def cmd_board_points(a):
    gray = cv2.imread(a.image, cv2.IMREAD_GRAYSCALE)
    if gray is None:
        sys.exit(f"이미지를 열 수 없습니다: {a.image}")
    intr = load_intrinsics(a.intrinsic)
    r_bo = rotation_base_from_optical(0, a.init_pitch, 0)
    t_base = np.array([a.init_x, 0.0, a.init_height])
    rows, err = ground_board_points(gray, a.cols, a.rows, a.left, a.right, a.square, intr, r_bo, t_base)
    if err:
        sys.exit(err)
    old = []
    if os.path.exists(a.out):
        xy, uv = load_points(a.out)
        old = [[*p, *q] for p, q in zip(xy, uv)]
    write_points(a.out, old + rows)
    xs = [r[0] for r in rows]
    print(f"교차점 {len(rows)}개 추가, x {min(xs):.2f}~{max(xs):.2f}m, 합계 {len(old) + len(rows)}개 → {a.out}")


def write_points(path, rows):
    with open(path, "w", encoding="utf8", newline="") as f:
        w = csv.writer(f)
        w.writerow(["x_m", "y_m", "u", "v"])
        w.writerows(rows)


def solve_extrinsic(xy, uv, intr, ground_z, near=None):
    """지면 표식으로 자세 계산. 평면은 해가 2개일 수 있어 IPPE 후보를 모두 다듬은 뒤 고른다."""
    obj = np.c_[xy, np.full(len(xy), ground_z)].astype(np.float64)
    center = obj.mean(axis=0)
    plane = (obj - center).astype(np.float64)
    n, rvs, tvs, _ = cv2.solvePnPGeneric(plane, uv.astype(np.float64), intr["K"], intr["D"], flags=cv2.SOLVEPNP_IPPE)
    cand = []
    for rv, tv in zip(rvs, tvs):
        rv, tv = cv2.solvePnPRefineLM(plane, uv.astype(np.float64), intr["K"], intr["D"], rv, tv)
        r_ob, _ = cv2.Rodrigues(rv)
        r_bo = r_ob.T
        t_base = center - r_bo @ tv.ravel()
        if t_base[2] <= ground_z:      # 카메라는 지면 위에 있어야 한다
            continue
        px, qz = project_base(obj, intr, r_bo, t_base)
        if (qz <= 0).any():
            continue
        err = np.linalg.norm(px - uv, axis=1)
        cand.append((float(np.sqrt((err ** 2).mean())), r_bo, t_base))
    if not cand:
        return None
    cand.sort(key=lambda c: c[0])
    best = cand[0]
    if near is not None and len(cand) > 1:
        # 재투영 차이가 작으면 초기 자세에 가까운 해를 고른다
        close = [c for c in cand if c[0] <= best[0] * 1.5 + 0.5]
        best = min(close, key=lambda c: np.linalg.norm(np.array(angles_from_rotation(c[1])) - near))
    return best, cand


def bev_image(bgr, intr, r_bo, t_base, ground_z, xy, xr, yr, res):
    xs = np.arange(xr[1] - res / 2, xr[0], -res)
    ys = np.arange(yr[1] - res / 2, yr[0], -res)
    gy, gx = np.meshgrid(ys, xs)
    pts = np.c_[gx.ravel(), gy.ravel(), np.full(gx.size, ground_z)]
    px, qz = project_base(pts, intr, r_bo, t_base)
    mx = px[:, 0].reshape(gx.shape).astype(np.float32)
    my = px[:, 1].reshape(gx.shape).astype(np.float32)
    # 왜곡 다항식은 시야 밖에서 다시 영상 안으로 접힌다. 영상 모서리의 정규화 반경보다 바깥은 버린다
    q = (pts - t_base) @ r_bo
    rn = np.hypot(q[:, 0], q[:, 1]) / np.maximum(q[:, 2], 1e-9)
    w0, h0 = bgr.shape[1], bgr.shape[0]
    corners = np.array([[0, 0], [w0 - 1, 0], [0, h0 - 1], [w0 - 1, h0 - 1]], np.float64).reshape(-1, 1, 2)
    r_max = float(np.hypot(*cv2.undistortPoints(corners, intr["K"], intr["D"]).reshape(-1, 2).T).max())
    bad = (qz <= 0) | (rn > r_max)
    mx[bad.reshape(gx.shape)] = -1
    out = cv2.remap(bgr, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
    h, w = out.shape[:2]
    step = 0.5 if res <= 0.02 else 1.0
    for x in np.arange(math.ceil(xr[0] / step) * step, xr[1] + 1e-6, step):
        r = int((xr[1] - x) / res)
        cv2.line(out, (0, r), (w - 1, r), (90, 90, 90), 1)
        cv2.putText(out, f"{x:.1f}", (3, max(r - 3, 11)), 0, 0.4, (255, 255, 255), 1, cv2.LINE_AA)
    for y in np.arange(math.ceil(yr[0] / step) * step, yr[1] + 1e-6, step):
        c = int((yr[1] - y) / res)
        cv2.line(out, (c, 0), (c, h - 1), (90, 90, 90), 1)
    def pt(x, y):
        return int(round((yr[1] - y) / res)), int(round((xr[1] - x) / res))
    v = LIMO
    hw = v["width"] / 2
    cv2.rectangle(out, pt(v["front_bumper_x"], hw), pt(v["rear_bumper_x"], -hw), (255, 200, 0), 1)
    for wx in (0.0, v["wheelbase"]):
        for sy in (1, -1):
            yc = sy * v["track"] / 2
            cv2.rectangle(out, pt(wx + v["wheel_radius"], yc + v["wheel_width"] / 2), pt(wx - v["wheel_radius"], yc - v["wheel_width"] / 2), (255, 200, 0), -1)
    fa = pt(v["front_axle_x"], 0)[1]
    cv2.line(out, (0, fa), (w - 1, fa), (0, 0, 255), 1)
    cv2.putText(out, "front axle", (3, max(fa - 3, 11)), 0, 0.4, (0, 0, 255), 1, cv2.LINE_AA)
    for x, y in xy:
        cv2.drawMarker(out, pt(x, y), (0, 0, 255), cv2.MARKER_CROSS, 13, 2)
    return out


def cmd_extrinsic(a):
    intr = load_intrinsics(a.intrinsic)
    xy, uv = load_points(a.points)
    n = len(xy)
    if n < 6:
        sys.exit(f"지면 표식이 최소 6개 필요합니다 (지금 {n}개). 검증까지 하려면 8개 이상을 권합니다")
    span = np.linalg.svd(xy - xy.mean(axis=0), compute_uv=False)
    if span[1] / max(span[0], 1e-9) < 0.1:
        sys.exit("표식이 거의 한 줄에 있습니다. 좌우와 앞뒤로 넓게 배치하세요")
    if a.image:
        img = cv2.imread(a.image)
        if img is not None and (img.shape[1], img.shape[0]) != (intr["width"], intr["height"]):
            sys.exit(f"이미지 해상도 {img.shape[1]}x{img.shape[0]} 가 보정 파일 {intr['width']}x{intr['height']} 와 다릅니다")
    near = np.array([a.init_roll, a.init_pitch, a.init_yaw]) if a.init_pitch is not None else None
    res = solve_extrinsic(xy, uv, intr, a.ground_z, near)
    if res is None:
        sys.exit("지면 위 카메라로 설명되는 해가 없습니다. 표식 좌표의 부호와 x, y 순서를 확인하세요")
    (rms, r_bo, t), cand = res
    roll, pitch, yaw = angles_from_rotation(r_bo)
    ground = pixel_to_ground(uv, intr, r_bo, t, a.ground_z)[:, :2]
    fit = np.linalg.norm(ground - xy, axis=1)

    loo = []
    for i in range(n):
        keep = np.arange(n) != i
        rr = solve_extrinsic(xy[keep], uv[keep], intr, a.ground_z, np.array([roll, pitch, yaw]))
        if rr is None:
            loo.append(float("nan"))
            continue
        _, r2, t2 = rr[0]
        loo.append(float(np.linalg.norm(pixel_to_ground(uv[[i]], intr, r2, t2, a.ground_z)[0, :2] - xy[i])))
    loo = np.array(loo)

    print(f"표식 {n}개, 재투영 RMS {rms:.2f}px")
    print(f"장착: x {t[0]:+.3f}  y {t[1]:+.3f}  z {t[2]:+.3f} m, 지면 위 높이 {t[2] - a.ground_z:.3f} m")
    print(f"자세: roll {roll:+.2f}°  pitch {pitch:+.2f}°  yaw {yaw:+.2f}°")
    print(f"표식 위치 오차: 평균 {fit.mean() * 100:.1f}cm, 최대 {fit.max() * 100:.1f}cm")
    print(f"하나씩 뺀 검증 오차: 평균 {np.nanmean(loo) * 100:.1f}cm, 최대 {np.nanmax(loo) * 100:.1f}cm  ← 거리 정확도는 이 값으로 판단")
    for i in np.argsort(-np.nan_to_num(loo))[:3]:
        print(f"  오차 큰 표식 #{i}: x={xy[i, 0]:.2f} y={xy[i, 1]:.2f} 검증 {loo[i] * 100:.1f}cm")
    if len(cand) > 1 and cand[1][0] < cand[0][0] * 1.5 + 0.5:
        print("경고: 비슷하게 맞는 다른 자세 해가 있습니다. 표식을 먼 곳까지 넓히거나 --init-pitch 로 초기 자세를 주세요")
        for c in cand[:2]:
            print(f"  RMS {c[0]:.2f}px, 자세 roll/pitch/yaw {np.round(angles_from_rotation(c[1]), 1).tolist()}")
    v = LIMO
    if not (v["rear_bumper_x"] - 0.05 <= t[0] <= v["front_bumper_x"] + 0.05) or abs(t[1]) > v["width"] / 2 + 0.05:
        print(f"경고: 카메라 위치 ({t[0]:.3f}, {t[1]:.3f})가 LIMO 차체(앞범퍼 x={v['front_bumper_x']:.3f}, 폭 ±{v['width'] / 2:.3f}) 밖입니다. 표식 좌표의 원점과 부호를 확인하세요")
    if not (0.05 <= t[2] - a.ground_z <= v["height"] + 0.15):
        print(f"경고: 카메라 높이 {t[2] - a.ground_z:.3f}m 가 LIMO 차체 높이({v['height']}m) 기준으로 맞지 않습니다")
    for key, val, ref in (("x", t[0], LIMO_CAMERA_INIT["x"]), ("높이", t[2] - a.ground_z, LIMO_CAMERA_INIT["height"])):
        print(f"  줄자 실측 {key} {ref:.3f}m 와 차이 {(val - ref) * 100:+.1f}cm")
    d = t[0] - v["front_axle_x"]
    print(f"  카메라는 앞바퀴 축(대회 판정 기준)보다 {abs(d):.3f}m {'앞' if d >= 0 else '뒤'}에 있습니다")
    extr = dict(x=round(float(t[0]), 4), y=round(float(t[1]), 4), height_above_ground=round(float(t[2] - a.ground_z), 4),
                roll_deg=round(roll, 3), pitch_deg=round(pitch, 3), yaw_deg=round(yaw, 3))
    print("\nfma_bev.yaml 값:\n" + yaml.safe_dump({a.name or intr["name"] or "camera": extr}, sort_keys=False))
    print("LIMO 제어(lane_follower.yaml) 값:")
    print(f"    cam_height: {t[2] - a.ground_z:.3f}\n    cam_x: {t[0]:.3f}\n    cam_pitch_deg: {pitch:.2f}")
    if abs(t[1]) > 0.01 or abs(roll) > 1.0 or abs(yaw) > 1.0:
        print(f"  주의: y {t[1]:+.3f}m, roll {roll:+.1f}°, yaw {yaw:+.1f}° 는 제어 코드에 해당 파라미터가 없습니다")
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w", encoding="utf8") as f:
            yaml.safe_dump({"camera": a.name or intr["name"], "ground_z": a.ground_z, **extr, "reprojection_rms_px": round(rms, 3),
                            "marker_error_mean_m": round(float(fit.mean()), 4), "leave_one_out_mean_m": round(float(np.nanmean(loo)), 4),
                            "leave_one_out_max_m": round(float(np.nanmax(loo)), 4), "markers": n}, f, sort_keys=False, allow_unicode=True)
        print("저장:", a.out)
    if a.image and a.bev_out:
        xr = (a.x_range[0], a.x_range[1])
        yr = (a.y_range[0], a.y_range[1])
        cv2.imwrite(a.bev_out, bev_image(cv2.imread(a.image), intr, r_bo, t, a.ground_z, xy, xr, yr, a.bev_res))
        print("BEV 확인 이미지:", a.bev_out, "(빨간 십자 = 줄자 값, 영상 속 표식과 겹쳐야 합니다)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("capture")
    c.add_argument("--topic", required=True)
    c.add_argument("--bag")
    c.add_argument("--cols", type=int, required=True, help="내부 교차점 가로 개수 (칸 수 아님)")
    c.add_argument("--rows", type=int, required=True, help="내부 교차점 세로 개수")
    c.add_argument("--out", required=True)
    c.add_argument("--prefix", default="board")
    c.add_argument("--target", type=int, default=30)
    c.add_argument("--seconds", type=float, default=0)
    c.add_argument("--stride", type=int, default=3)
    c.add_argument("--still-px", type=float, default=2.0)
    c.add_argument("--min-change", type=float, default=0.15)
    c.add_argument("--show", action="store_true")
    c.set_defaults(fn=cmd_capture)
    i = sub.add_parser("intrinsic")
    i.add_argument("--images", required=True)
    i.add_argument("--cols", type=int, required=True)
    i.add_argument("--rows", type=int, required=True)
    i.add_argument("--square", type=float, required=True, help="실측 칸 크기 [m]")
    i.add_argument("--name", required=True)
    i.add_argument("--out", required=True)
    i.add_argument("--report")
    i.add_argument("--holdout", type=int, default=5, help="N 장마다 1장을 검증용으로 뺀다")
    i.add_argument("--min-images", type=int, default=15)
    i.add_argument("--fix-k3", action="store_true", help="화각이 좁거나 이미지가 적을 때 k3=0 으로 고정")
    i.set_defaults(fn=cmd_intrinsic)
    p = sub.add_parser("points")
    p.add_argument("--image", required=True)
    p.add_argument("--out", required=True)
    p.set_defaults(fn=cmd_points)
    g = sub.add_parser("board-points", help="바닥에 눕힌 체커보드에서 지면 표식 자동 추출")
    g.add_argument("--image", required=True)
    g.add_argument("--cols", type=int, required=True)
    g.add_argument("--rows", type=int, required=True)
    g.add_argument("--square", type=float, required=True)
    g.add_argument("--left", type=float, nargs=2, required=True, metavar=("X", "Y"), help="차에 가까운 변의 왼쪽 끝 교차점 실측 [m]")
    g.add_argument("--right", type=float, nargs=2, required=True, metavar=("X", "Y"), help="차에 가까운 변의 오른쪽 끝 교차점 실측 [m]")
    g.add_argument("--out", required=True)
    g.add_argument("--intrinsic", required=True)
    g.add_argument("--init-x", type=float, default=LIMO_CAMERA_INIT["x"], help="대략적인 cam_x [m] (기본: LIMO 줄자 실측)")
    g.add_argument("--init-height", type=float, default=LIMO_CAMERA_INIT["height"], help="대략적인 카메라 높이 [m]")
    g.add_argument("--init-pitch", type=float, default=LIMO_CAMERA_INIT["pitch"], help="대략적인 피치 [deg]")
    g.set_defaults(fn=cmd_board_points)
    e = sub.add_parser("extrinsic")
    e.add_argument("--intrinsic", required=True)
    e.add_argument("--points", required=True)
    e.add_argument("--ground-z", type=float, default=0.0, help="base_link 기준 지면 z [m]. LIMO 는 뒷바퀴 축 아래 바닥이 원점이라 0")
    e.add_argument("--name", default="")
    e.add_argument("--image")
    e.add_argument("--out")
    e.add_argument("--bev-out")
    e.add_argument("--x-range", type=float, nargs=2, default=(-0.1, 2.5))
    e.add_argument("--y-range", type=float, nargs=2, default=(-1.0, 1.0))
    e.add_argument("--bev-res", type=float, default=0.005)
    e.add_argument("--init-roll", type=float, default=0.0)
    e.add_argument("--init-pitch", type=float, default=LIMO_CAMERA_INIT["pitch"])
    e.add_argument("--init-yaw", type=float, default=0.0)
    e.set_defaults(fn=cmd_extrinsic)
    a = ap.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
