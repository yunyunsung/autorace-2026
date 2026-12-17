#!/usr/bin/env python3
"""라바콘 노드(/cones/bev, /cones/debug)를 띄운 상태에서 녹화한 bag → 라바콘 인지 영상 (mp4).

한 화면에 [카메라 | 라바콘 BEV(/cones/bev)] 를 붙이고, 아래에 /cones/debug 상태 줄과 시각을 쓴다.
BEV 그림: 노란 상자(쓰는 범위), 회색 점(라이다 전체), 흰 점(상자 안 점), 초록 선(중심선), 보라 십자(Pure Pursuit 목표점).

  ros2 launch ar_cones cones.launch.py standalone:=true debug_image:=true → ros2 bag record ... → (주행)
  python3 src/ar_cones/tools/bag_video.py ~/bags/cones_MMDD_HHMMSS [출력.mp4] [--speed 1.0]
"""
import argparse
import os
import sys

import cv2
import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

BEV = "/cones/bev"
CAM = "/camera/color/image_raw/compressed"
DBG = "/cones/debug"


def open_bag(path):
    with open(os.path.join(path, "metadata.yaml")) as f:
        storage = yaml.safe_load(f)["rosbag2_bagfile_information"]["storage_identifier"]
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
           rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[BEV, CAM, DBG]))
    return r


def bev_stats(path):
    """BEV 장수와 시간 범위 (출력 fps 를 실제 속도에 맞추려고), 카메라가 있는지."""
    r = open_bag(path)
    n, t0, t1, has_cam = 0, None, None, False
    while r.has_next():
        topic, _, t = r.read_next()
        if topic == BEV:
            n += 1
            t0 = t if t0 is None else t0
            t1 = t
        elif topic == CAM:
            has_cam = True
    return n, t0, t1, has_cam


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("out", nargs="?")
    ap.add_argument("--speed", type=float, default=1.0, help="재생 배속 (기본 1.0 = 실제 속도)")
    a = ap.parse_args()
    bag = a.bag.rstrip("/")
    out = a.out or bag + "_cones.mp4"

    n, t0, t1, has_cam = bev_stats(bag)
    if n == 0:
        sys.exit(f"{BEV} 가 bag 에 없습니다. 라바콘 노드를 debug_image:=true 로 띄운 상태에서 녹화했는지 확인하세요")
    fps = (n - 1) / ((t1 - t0) * 1e-9) if n > 1 and t1 > t0 else 10.0
    fps *= a.speed

    r = open_bag(bag)
    cam, dbg, writer, k = None, "", None, 0
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == CAM:
            cam = deserialize_message(data, CompressedImage)
            continue
        if topic == DBG:
            dbg = deserialize_message(data, String).data
            continue
        m = deserialize_message(data, Image)
        bev = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step // 3, 3)[:, :m.width]
        h = bev.shape[0]
        parts = []
        if has_cam:   # 카메라가 있는 bag 은 항상 [카메라 | BEV]. 첫 카메라 프레임 전에는 검은 화면
            c = None if cam is None else cv2.imdecode(np.frombuffer(bytes(cam.data), np.uint8), cv2.IMREAD_COLOR)
            cw = h * 16 // 9 if c is None else int(c.shape[1] * h / c.shape[0])
            parts.append(np.zeros((h, cw, 3), np.uint8) if c is None else cv2.resize(c, (cw, h)))
        parts.append(np.ascontiguousarray(bev))
        img = np.hstack(parts)
        bar = np.zeros((44, img.shape[1], 3), np.uint8)
        cv2.putText(bar, f"t={(t - t0) * 1e-9:6.2f}s  {dbg}", (8, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 1, cv2.LINE_AA)
        img = np.vstack([img, bar])
        if writer is None:
            size = (img.shape[1], img.shape[0])
            writer = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), fps, size)
        if (img.shape[1], img.shape[0]) != size:   # 카메라 해상도가 중간에 바뀌면 크기를 맞춘다
            img = cv2.resize(img, size)
        writer.write(img)
        k += 1
    writer.release()
    print(f"{out}: {k} 프레임, {fps:.1f} fps, {k / fps:.1f}초")


if __name__ == "__main__":
    main()
