#!/usr/bin/env python3
"""rosbag 카메라 영상에 인지 모델과 차선 추종을 다시 돌려 전체 시각화 영상을 만든다. 차에는 아무것도 보내지 않는다.

주행 중 시각화는 FPS 를 깎으므로, 주행 때는 녹화만 하고(ros2 bag record) 끝난 뒤 이 도구를 돌린다.
같은 bag 으로 모델끼리 비교할 수 있다.

  실행: source ~/autorace2026/install/setup.bash
            ~/miniconda3/envs/dl_env/bin/python tools/bag_viz.py <bag> --model yolop

결과 (<bag>_viz_<모델>)
  .mp4    전체 화면 영상
  .csv    프레임별 모드, 신뢰도, 오프셋, 폭, 속도, 조향
  폴더    /viz/composite/compressed 가 든 bag (ros2 bag play + rqt_image_view)

화면: 왼쪽 위 원본+da(초록)+ll(빨강), 가운데 BEV+중심선+목표점, 오른쪽 수치, 아래 da, ll, 시간 그래프.
제어값은 bag 영상을 그대로 넣어 계산한 값이라, 그 명령을 냈어도 차의 움직임에 반영되지는 않는다.
bag 에 /limo/ack_cmd 가 있으면 실제 주행 명령도 함께 표시한다.
"""
import argparse
import csv
import math
import os
import sys
import time
from array import array
from collections import deque

import cv2
import numpy as np
import rosbag2_py
import yaml
from ackermann_msgs.msg import AckermannDrive
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

REPO = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src", "autorace_control"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), "lane_model"))   # 모델 어댑터 (같은 저장소 tools/lane_model)
from autorace_control.follower import LaneFollower  # noqa: E402
from autorace_control.geometry import (BEV, OdomBuffer, Pose2D, ackermann_steer, mask_intrinsics,  # noqa: E402
                                       pinhole_ground_homography)
from autorace_control.lane import SRC_NAMES, LaneEstimator  # noqa: E402
from autorace_control.params import ACK, BEV_CFG, DEFAULTS, ctl_params, lane_params  # noqa: E402

RAW, JPG = "/camera/color/image_raw", "/camera/color/image_raw/compressed"
INFO, ACK_TOPIC, ODOM = "/camera/color/camera_info", "/limo/ack_cmd", "/odom"
VIZ_TOPIC = "/viz/composite/compressed"
DEFAULT_K = (902.07, 902.07, 648.33, 317.78, 1280, 720)     # lane_cam 실측 (bag 에 camera_info 가 없을 때)
W, H = 640, 360
DA, LL = np.array((0, 255, 0), np.float32), np.array((0, 0, 255), np.float32)
ALPHA = 0.45
FONT = cv2.FONT_HERSHEY_SIMPLEX
SRC_COLOR = {1: (255, 255, 255), 2: (255, 200, 0), 3: (255, 255, 255), 4: (255, 0, 255), 5: (0, 165, 255), 6: (255, 255, 0)}
MODE_COLOR = {"track": (0, 220, 0), "weak": (0, 200, 255), "corner": (255, 180, 0), "hold": (0, 120, 255),
              "lost": (60, 60, 255), "wait": (200, 200, 200)}


def bgr_of(topic, data):
    if topic == JPG:
        m = deserialize_message(data, CompressedImage)
        img = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        return img, m.header.stamp
    m = deserialize_message(data, Image)
    if m.encoding not in ("rgb8", "bgr8"):
        raise ValueError(f"지원하지 않는 encoding: {m.encoding}")
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    return (cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a.copy()), m.header.stamp


def to_input(bgr):
    """모델 입력 640x360. 예전 4:3 bag 은 노드와 달리 찌그러뜨리지 않고 가운데를 자른다 (mask_intrinsics 와 같은 가정)."""
    h, w = bgr.shape[:2]
    target = int(round(w * H / W))
    if h > target:
        top = (h - target) // 2
        bgr = bgr[top:top + target]
    elif h < target:
        raise ValueError(f"세로가 16:9 보다 짧은 영상은 지원하지 않음: {w}x{h}")
    return bgr if bgr.shape[1] == W else cv2.resize(bgr, (W, H), interpolation=cv2.INTER_AREA)


def text(img, s, x, y, color=(235, 235, 235), scale=0.5, thick=1):
    cv2.putText(img, s, (x, y), FONT, scale, color, thick, cv2.LINE_AA)


def mask_panel(mask, label, color):
    small = cv2.resize(mask, (W // 2, H // 2), interpolation=cv2.INTER_NEAREST) > 0
    p = np.zeros((H // 2, W // 2, 3), np.uint8)
    p[small] = color.astype(np.uint8)
    text(p, label, 6, 18, scale=0.55)
    return p


def bev_panel(bev, da, ll, lane, path, target):
    """BEV 위에 차로 점, 중심선, 목표점을 그린다. 위가 전방, 왼쪽이 차의 왼쪽."""
    img = np.full((bev.rows, bev.cols, 3), 30, np.uint8)
    img[bev.warp(np.ones(da.shape, np.uint8)) == 0] = (0, 0, 0)     # 카메라에 안 보이는 영역
    img[bev.warp((da > 0).astype(np.uint8)) > 0] = (0, 110, 0)
    img[bev.warp((ll > 0).astype(np.uint8)) > 0] = (0, 0, 230)
    s = 360.0 / bev.rows
    big = cv2.resize(img, (int(bev.cols * s), 360), interpolation=cv2.INTER_NEAREST)

    def px(x, y):
        return int((bev.y_half - y) / bev.res * s), int((bev.x_max - x) / bev.res * s)
    for x in (0.5, 1.0):
        cv2.line(big, px(x, bev.y_half), px(x, -bev.y_half), (90, 90, 90), 1)
        text(big, f"{x:.1f}m", 3, px(x, 0)[1] - 3, (170, 170, 170), 0.38)
    if lane is not None:
        for x, y, src in lane.points:
            cv2.circle(big, px(x, y), 3, SRC_COLOR.get(int(src), (128, 128, 128)), -1)
    if path is not None and len(path) > 1:
        pts = np.array([px(x, y) for x, y in path if bev.x_min <= x <= bev.x_max], np.int32)
        if len(pts) > 1:
            cv2.polylines(big, [pts], False, (0, 255, 255), 2, cv2.LINE_AA)
    if target is not None:
        cv2.circle(big, px(*target), 6, (255, 255, 255), 2, cv2.LINE_AA)
    text(big, "BEV", 3, 14, scale=0.45)
    return big


BEV_SCALE = 5       # 표시 px / BEV 칸(1cm)
BEV_NEAR = 0.40     # 화면이 시작하는 뒷바퀴 축 앞 거리 [m]. Ld_min 보다 짧게 잡아 목표점이 항상 보이게


def bev_view(bev, frame, da, lane, path, info, head):
    """한 화면: 카메라 영상을 바닥으로 펼친 BEV 위에 da, 차선 추정 점(출처별 색), 생성 경로, Ld 원, 목표점."""
    s = BEV_SCALE
    out_w, out_h = bev.cols * s, int(round((bev.x_max - BEV_NEAR) / bev.res * s))
    M = np.diag([s, s, 1.0]) @ bev.M                       # 마스크(=frame) px → 표시 px
    img = cv2.warpPerspective(frame, M, (out_w, out_h), flags=cv2.INTER_LINEAR)
    d = cv2.warpPerspective((da > 0).astype(np.uint8), M, (out_w, out_h), flags=cv2.INTER_NEAREST) > 0
    img[d] = (img[d].astype(np.float32) * 0.6 + DA * 0.4).astype(np.uint8)
    p = M @ np.array([da.shape[1] / 2.0, da.shape[0] - 1.0, 1.0])
    img[max(int(p[1] / p[2]), 0):] = 0                     # 카메라 화면 아래(안 보이는 바닥)

    def px(x, y):
        return int(round((bev.y_half - y) / bev.res * s)), int(round((bev.x_max - x) / bev.res * s))
    if lane is not None and len(lane.points):
        for x, y, src in lane.points:
            cv2.circle(img, px(x, y), 4, SRC_COLOR.get(int(src), (128, 128, 128)), -1, cv2.LINE_AA)
    if path is not None and len(path) > 1:
        cv2.polylines(img, [np.array([px(x, y) for x, y in path[:, :2]], np.int32)], False, (255, 0, 255), 3, cv2.LINE_AA)
    # 왼쪽 자: 뒷바퀴 축에서의 전방 거리 [m]
    cv2.rectangle(img, (0, 27), (44, out_h - 1), (0, 0, 0), -1)
    for k in range(int(np.ceil(BEV_NEAR * 10)), int(bev.x_max * 10) + 1):
        x = k / 10
        yy = px(x, 0)[1]
        cv2.line(img, (34, yy), (44, yy), (200, 200, 200), 1)
        if k % 2 == 0 or k == int(np.ceil(BEV_NEAR * 10)):
            text(img, f"{x:.1f}", 3, yy + 4, (200, 200, 200), 0.38)
    if info.get("target") is not None:
        axle = px(0.0, 0.0)
        Ld = info["Ld"]
        rr = int(round(Ld / bev.res * s))
        cv2.circle(img, axle, rr, (255, 255, 0), 2, cv2.LINE_AA)                 # Ld 원 (뒷바퀴 축 중심)
        ly = px(Ld, 0)[1]
        cv2.line(img, (30, ly), (60, ly), (255, 255, 0), 3)                       # 자 위의 Ld 위치
        text(img, f"Ld {Ld:.2f}m", px(Ld, 0)[0] + 8, ly - 8, (255, 255, 0), 0.5, 2)
        t = px(*info["target"])
        cv2.line(img, axle, t, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.circle(img, t, 8, (0, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(img, t, 8, (0, 0, 0), 1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (out_w - 1, 26), (0, 0, 0), -1)
    text(img, head, 6, 18, (255, 255, 255), 0.5)
    # 범례: 점 출처
    y = out_h - 10
    for k in (3, 6):
        cv2.circle(img, (56, y - 4), 5, SRC_COLOR[k], -1)
        text(img, {3: "band center", 6: "band center (cut by view)"}[k], 66, y, (230, 230, 230), 0.42)
        y -= 18
    text(img, "path", out_w - 130, out_h - 46, (255, 0, 255), 0.45)
    text(img, "Ld circle", out_w - 130, out_h - 28, (255, 255, 0), 0.45)
    text(img, "target point", out_w - 130, out_h - 10, (0, 255, 255), 0.45)
    return img


def info_panel(width, rows):
    p = np.full((360, width, 3), 22, np.uint8)
    y = 24
    for label, value, color in rows:
        text(p, label, 8, y, (160, 160, 160), 0.42)
        text(p, value, 92, y, color or (240, 240, 240), 0.5)
        y += 24
    return p


class Strip:
    """최근 10초 시간 그래프: 명령 조향(노랑), 실제 명령 조향(하양), 신뢰도(초록)."""

    def __init__(self, w, h, span=10.0):
        self.w, self.h, self.span = w, h, span
        self.buf = deque()

    def add(self, t, steer, conf, real):
        self.buf.append((t, steer, conf, real))
        while self.buf and t - self.buf[0][0] > self.span:
            self.buf.popleft()

    def draw(self, modes=None):
        p = np.full((self.h, self.w, 3), 18, np.uint8)
        mid = self.h // 2
        cv2.line(p, (0, mid), (self.w, mid), (70, 70, 70), 1)
        if len(self.buf) > 1:
            t1 = self.buf[-1][0]
            X = [int(self.w - 1 - (t1 - b[0]) / self.span * (self.w - 1)) for b in self.buf]

            def line(vals, color):
                pts = [(x, int(v)) for x, v in zip(X, vals) if v is not None]
                if len(pts) > 1:
                    cv2.polylines(p, [np.array(pts, np.int32)], False, color, 1, cv2.LINE_AA)
            k = (mid - 4) / ACK["steer_max"]
            line([mid - b[1] * k for b in self.buf], (0, 255, 255))
            line([None if b[3] is None else mid - b[3] * k for b in self.buf], (255, 255, 255))
            line([self.h - 2 - b[2] * (self.h - 4) for b in self.buf], (0, 200, 0))
        text(p, "steer (real: white)", 6, 15, (0, 255, 255), 0.4)
        text(p, "conf", self.w - 42, 15, (0, 200, 0), 0.4)
        return p


def load_yaml_params():
    """주행 설정 = ar_lane_planner·ar_lane_follower 의 YAML (실차와 같은 값). 옛 Python 로직 이름으로 맞춘다."""
    y = {}
    # 카메라 장착값은 공통 파일 (#28). 차선 플래너는 공장 내부값과 짝인 cam_pitch_deg_topic 을 쓴다
    for f in ("src/ar_bringup/config/vehicle.yaml", "src/ar_lane_planner/config/lane_planner.yaml",
              "src/ar_lane_follower/config/lane_follower.yaml"):
        with open(os.path.join(REPO, f), encoding="utf8") as fh:
            y.update(yaml.safe_load(fh)["/**"]["ros__parameters"])
    if "cam_pitch_deg_topic" in y:
        y["cam_pitch_deg"] = y["cam_pitch_deg_topic"]
    return {**DEFAULTS, **{k: v for k, v in y.items() if k in DEFAULTS}}

def load_params(args):
    P = load_yaml_params()
    for k in ("cam_height", "cam_x", "cam_pitch_deg", "lane_width", "v_max", "lookahead"):
        if getattr(args, k) is not None:
            P[k] = getattr(args, k)
    return P


def open_reader(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    return r


def run(args):
    from lane_model.adapters import make_adapter      # torch 를 쓰므로 필요할 때 불러온다

    bag = os.path.abspath(os.path.expanduser(args.bag)).rstrip("/")
    out = f"{bag}_{'bev' if args.layout == 'bev' else 'viz'}_{args.model}"
    if os.path.exists(out) or os.path.exists(out + ".mp4"):
        sys.exit(f"이미 결과가 있습니다: {out} (지우거나 옮긴 뒤 다시 실행)")
    r = open_reader(bag)
    topics = {t.name for t in r.get_all_topics_and_types()}
    image_topic = JPG if JPG in topics else RAW if RAW in topics else None
    if image_topic is None:
        sys.exit(f"카메라 토픽이 없습니다. 있는 토픽: {sorted(topics)}")
    if not args.fps:
        md = r.get_metadata()
        cnt = {t.topic_metadata.name: t.message_count for t in md.topics_with_message_count}.get(image_topic, 0)
        dur = md.duration.nanoseconds * 1e-9
        args.fps = round(cnt / dur, 1) if cnt and dur > 0 else 20.0
    P = load_params(args)
    print(f"{os.path.basename(bag)} | 영상 {image_topic} | 모델 {args.model} ({args.backend}) | "
          f"높이 {P['cam_height']} cam_x {P['cam_x']} 피치 {P['cam_pitch_deg']}", flush=True)
    adapter = make_adapter(args.model, args.backend)

    K, bev, est = None, None, None
    fol = LaneFollower(ctl_params(P))
    odom = OdomBuffer()
    strip = Strip(W, H // 2)
    writer, video, rows, real = None, None, [], None
    n, t_prev, t_first, wall0, infer_ms = 0, None, None, time.time(), []
    modes = {}
    if not args.no_bag:
        writer = rosbag2_py.SequentialWriter()
        writer.open(rosbag2_py.StorageOptions(uri=out, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
        writer.create_topic(rosbag2_py.TopicMetadata(name=VIZ_TOPIC, type="sensor_msgs/msg/CompressedImage", serialization_format="cdr"))
    csv_f = open(out + ".csv", "w", newline="")
    w_csv = csv.writer(csv_f)
    w_csv.writerow(["t", "mode", "conf", "src", "offset_m", "width_m", "v", "w", "steer", "real_v", "real_steer", "infer_ms"])

    fps_guess = 20.0
    while r.has_next():
        topic, data, t_ns = r.read_next()
        if topic == INFO:
            if K is None:
                m = deserialize_message(data, CameraInfo)
                if m.k[0] > 0:
                    K = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)
            continue
        if topic == ACK_TOPIC:
            real = deserialize_message(data, AckermannDrive)
            continue
        if topic == ODOM:
            m = deserialize_message(data, Odometry)
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            odom.push(t_ns * 1e-9, Pose2D(m.pose.pose.position.x, m.pose.pose.position.y, yaw), m.twist.twist.linear.x)
            continue
        if topic != image_topic:
            continue

        t = t_ns * 1e-9
        bgr, _ = bgr_of(topic, data)
        if bgr is None:
            continue
        src_shape = bgr.shape
        frame = to_input(bgr)
        if bev is None:
            K = K or DEFAULT_K
            fx, fy, cx, cy = mask_intrinsics(K, W, H)
            Hm = pinhole_ground_homography(fx, fy, cx, cy, P["cam_x"], BEV_CFG["cam_y"], P["cam_height"], math.radians(P["cam_pitch_deg"]))
            bev = BEV(Hm, BEV_CFG["x_min"], BEV_CFG["x_max"], BEV_CFG["y_half"], BEV_CFG["res"])
            est = LaneEstimator(lane_params(P), bev)
            print(f"입력 {src_shape[1]}x{src_shape[0]}, 내부 파라미터 fx={K[0]:.1f} ({K[4]}x{K[5]})", flush=True)
        t0 = time.perf_counter()
        raw = adapter.infer(adapter.preprocess(frame))
        da, ll = adapter.postprocess(raw)
        infer_ms.append((time.perf_counter() - t0) * 1000)

        pose_img = odom.at(t)
        lane = est.extract(da > 0, ll > 0, pose_img)
        fol.update_lane(lane, t)
        dt = 0.05 if t_prev is None else max(t - t_prev, 1e-3)
        if t_prev is not None:
            fps_guess = 0.9 * fps_guess + 0.1 / dt
        latest = odom.latest()
        (v, w_), info = fol.step(t, latest[1] if latest else None, lane, fps_guess, dt)
        t_prev = t
        t_first = t if t_first is None else t_first
        steer = ackermann_steer(v, w_, ACK["wheelbase"], ACK["steer_max"])
        real_v = None if real is None else real.speed
        real_s = None if real is None else real.steering_angle
        mode = fol.mode
        modes[mode] = modes.get(mode, 0) + 1
        src = SRC_NAMES.get(lane.source, "?")
        offset = lane.y(0.3)

        over = frame.astype(np.float32)
        d, l = da > 0, ll > 0
        over[d] = over[d] * (1 - ALPHA) + DA * ALPHA
        over[l] = over[l] * (1 - ALPHA) + LL * ALPHA
        over = over.astype(np.uint8)
        text(over, f"{args.model}  t={t - t_first:6.1f}s  #{n}", 6, 18, (255, 255, 255), 0.5)

        path = info.get("path")
        if args.layout == "bev":
            head = (f"t={t - t_first:5.1f}s  {mode}  {src}  conf {lane.conf:.2f}  "
                    f"steer {math.degrees(steer):+5.1f}" + (f"  Ld {info['Ld']:.2f}" if "Ld" in info else ""))
            comp = bev_view(bev, frame, da, lane, path, info, head)
        else:
            comp = None
        bv = None if comp is not None else bev_panel(bev, da, ll, lane, path, info.get("target"))
        info_rows = [
            ("mode", mode, MODE_COLOR.get(mode)),
            ("conf", f"{lane.conf:.2f}", (0, 220, 0) if lane.conf >= 0.5 else (0, 200, 255) if lane.conf >= 0.2 else (60, 60, 255)),
            ("source", src, None),
            ("offset", f"{offset:+.3f} m", None),
            ("width", f"{lane.width:.3f} m", None),
            ("v", f"{v:.2f} m/s", None),
            ("w", f"{w_:+.2f} rad/s", None),
            ("steer", f"{math.degrees(steer):+.1f} deg", (0, 255, 255)),
            ("Ld target", "-" if not info.get("target") else f"{info['target'][0]:.2f},{info['target'][1]:+.2f}", None),
            ("real v", "-" if real_v is None else f"{real_v:.2f} m/s", None),
            ("real steer", "-" if real_s is None else f"{math.degrees(real_s):+.1f} deg", None),
            ("infer", f"{infer_ms[-1]:.0f} ms", None),
            ("height", f"{P['cam_height']:.3f} m", (170, 170, 170)),
            ("cam_x", f"{P['cam_x']:.3f} m", (170, 170, 170)),
        ]
        strip.add(t, steer, lane.conf, real_s)
        if comp is None:
            ip = info_panel(max(1280 - W - bv.shape[1], 200), info_rows)
            top = np.hstack([over, bv, ip])
            bottom = np.hstack([mask_panel(da, "da", DA), mask_panel(ll, "ll", LL), strip.draw()])
            if bottom.shape[1] != top.shape[1]:
                bottom = cv2.copyMakeBorder(bottom, 0, 0, 0, top.shape[1] - bottom.shape[1], cv2.BORDER_CONSTANT, value=(18, 18, 18))
            comp = np.vstack([top, bottom])

        if video is None:
            video = cv2.VideoWriter(out + ".mp4", cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (comp.shape[1], comp.shape[0]))
            if not video.isOpened():
                sys.exit("mp4 파일을 만들 수 없습니다")
        video.write(comp)
        if writer is not None:
            ok, jpg = cv2.imencode(".jpg", comp, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                msg = CompressedImage()
                msg.header.stamp.sec, msg.header.stamp.nanosec = int(t_ns // 1_000_000_000), int(t_ns % 1_000_000_000)
                msg.format = "jpeg"
                msg.data = array("B", jpg.tobytes())
                writer.write(VIZ_TOPIC, serialize_message(msg), t_ns)
        w_csv.writerow([f"{t - t_first:.3f}", mode, f"{lane.conf:.3f}", src, f"{offset:.4f}", f"{lane.width:.3f}", f"{v:.3f}", f"{w_:.3f}", f"{steer:.3f}",
                        "" if real_v is None else f"{real_v:.3f}", "" if real_s is None else f"{real_s:.3f}", f"{infer_ms[-1]:.1f}"])
        n += 1
        if n % 100 == 0:
            print(f"  {n}프레임, 처리 {n / (time.time() - wall0):.1f}fps", flush=True)
        if args.limit and n >= args.limit:
            break

    if video is not None:
        video.release()
    csv_f.close()
    del writer
    if n == 0:
        sys.exit("처리한 프레임이 없습니다")
    print(f"완료: {n}프레임, 추론 평균 {np.mean(infer_ms):.1f}ms, 모드 {modes}")
    print(f"  영상 {out}.mp4\n  표   {out}.csv" + ("" if args.no_bag else f"\n  bag  {out}"))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--model", default="yolop", choices=["yolop", "yolopv2", "hybridnets", "hybridnets_v3", "tln"])
    ap.add_argument("--backend", default="trt", choices=["trt", "pt"])
    ap.add_argument("--limit", type=int, default=0, help="앞에서 N 프레임만 처리")
    ap.add_argument("--fps", type=float, default=0.0, help="mp4 재생 속도 (0 이면 bag 의 카메라 fps 그대로 = 실제 속도)")
    ap.add_argument("--no-bag", action="store_true", help="bag 은 만들지 않고 mp4, csv 만 만든다")
    ap.add_argument("--layout", default="full", choices=["full", "bev"],
                    help="full: 전체 패널 / bev: 카메라를 BEV 로 펼친 한 화면(da, 추정 점, 경로, Ld)")
    for k in ("cam_height", "cam_x", "cam_pitch_deg", "lane_width", "v_max", "lookahead"):
        ap.add_argument("--" + k, type=float, default=None)
    run(ap.parse_args())


if __name__ == "__main__":
    main()
