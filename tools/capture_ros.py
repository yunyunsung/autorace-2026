#!/usr/bin/env python3
"""학습용 원본 프레임 수집 (ROS 카메라 토픽에서). python3 tools/capture_ros.py 로 실행한다.

dataset_tools/capture_raw.py 와 같은 저장 구조를 쓰지만 /dev/video0 대신 ROS 카메라 토픽을 받는다.
Orbbec 드라이버가 켜져 있으면 /dev/video0 이 사라져 capture_raw.py 가 열리지 않기 때문이다.
리모콘 주행이든 자율 주행이든 카메라만 켜져 있으면 된다.

키 (터미널, Enter 없이): 1 촬영 시작(새 세션 폴더), 2 촬영 종료, q 끝
저장: ~/dataset_raw/YYYYMMDD/session_HHMMSS/images/000000.jpg, timestamps.csv, meta.json
"""
import argparse
import csv
import json
import os
import queue
import select
import shutil
import sys
import termios
import threading
import time
import tty
from datetime import datetime

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

MIN_FREE_GB = 2.0


def log(msg):
    sys.stdout.write(f"\r[{datetime.now():%H:%M:%S}] {msg}\n")
    sys.stdout.flush()


def to_bgr(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else a


class Session:
    def __init__(self, root, args):
        now = datetime.now()
        base = os.path.join(root, now.strftime("%Y%m%d"), now.strftime("session_%H%M%S"))
        self.dir, n = base, 1
        while os.path.exists(self.dir):
            self.dir, n = f"{base}_{n}", n + 1
        self.img_dir = os.path.join(self.dir, "images")
        os.makedirs(self.img_dir)
        self.args = args
        self.ext = ".png" if args.png else ".jpg"
        self.q = queue.Queue(maxsize=300)
        self.saved = self.dropped = self.index = 0
        self.size = None
        self.started, self.ended = time.time(), None
        self.csv_file = open(os.path.join(self.dir, "timestamps.csv"), "w", newline="")
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(["index", "filename", "unix_time", "stamp"])
        self.writer = threading.Thread(target=self._loop, daemon=True)
        self.writer.start()
        self.write_meta("recording")

    def push(self, msg):
        try:
            self.q.put_nowait((self.index, msg, time.time()))
            self.index += 1
        except queue.Full:
            self.dropped += 1

    def _loop(self):
        params = [cv2.IMWRITE_PNG_COMPRESSION, 1] if self.args.png else [cv2.IMWRITE_JPEG_QUALITY, self.args.quality]
        while True:
            item = self.q.get()
            if item is None:
                break
            idx, msg, unix_t = item
            name = f"{idx:06d}{self.ext}"
            img = to_bgr(msg)
            self.size = (img.shape[1], img.shape[0])
            ok, buf = cv2.imencode(self.ext, img, params)
            if not ok:
                continue
            tmp = os.path.join(self.img_dir, name + ".tmp")
            with open(tmp, "wb") as f:
                f.write(buf.tobytes())
            os.replace(tmp, os.path.join(self.img_dir, name))
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.csv.writerow([idx, name, f"{unix_t:.6f}", f"{stamp:.6f}"])
            self.saved += 1

    def write_meta(self, status):
        meta = {
            "status": status, "source": f"ROS {self.args.topic}", "format": self.ext[1:],
            "jpeg_quality": None if self.args.png else self.args.quality,
            "width": self.size[0] if self.size else None, "height": self.size[1] if self.size else None,
            "save_fps": self.args.save_fps,
            "start_time": datetime.fromtimestamp(self.started).isoformat(timespec="seconds"),
            "end_time": datetime.fromtimestamp(self.ended).isoformat(timespec="seconds") if self.ended else None,
            "duration_sec": round((self.ended or time.time()) - self.started, 2),
            "frames_saved": self.saved, "frames_dropped": self.dropped,
        }
        with open(os.path.join(self.dir, "meta.json"), "w") as f:
            json.dump(meta, f, ensure_ascii=False, indent=2)

    def close(self):
        self.q.put(None)
        self.writer.join()
        self.ended = time.time()
        self.csv_file.close()
        self.write_meta("complete")
        os.sync()
        return self.saved, self.dropped


class Capture(Node):
    def __init__(self, args):
        super().__init__("capture_ros")
        self.args = args
        self.session = None
        self.last_save = 0.0
        self.last_msg = None
        self.interval = 1.0 / args.save_fps if args.save_fps > 0 else 0.0
        self.create_subscription(Image, args.topic, self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        now = time.monotonic()
        self.last_msg = now
        if self.session is not None and (self.interval == 0 or now - self.last_save >= self.interval):
            self.session.push(msg)
            self.last_save = now


def main():
    ap = argparse.ArgumentParser(description="ROS 카메라 원본 프레임 수집 (1 시작, 2 종료, q 끝)")
    ap.add_argument("--root", default=os.path.expanduser("~/dataset_raw"))
    ap.add_argument("--topic", default="/camera/color/image_raw")
    ap.add_argument("--save-fps", type=float, default=10.0, help="초당 저장 장수, 0 이면 들어오는 전부")
    ap.add_argument("--quality", type=int, default=95, help="JPEG 품질")
    ap.add_argument("--png", action="store_true", help="무손실 PNG 로 저장")
    args = ap.parse_args()
    os.makedirs(args.root, exist_ok=True)

    rclpy.init()
    node = Capture(args)
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    tty_in = sys.stdin.isatty()
    old = termios.tcgetattr(sys.stdin) if tty_in else None
    if tty_in:
        tty.setcbreak(sys.stdin.fileno())
    log(f"저장 위치 {args.root} (남은 용량 {shutil.disk_usage(args.root).free / 1e9:.1f}GB), 토픽 {args.topic}")
    log("1 = 촬영 시작, 2 = 촬영 종료, q = 끝")

    def stop(reason=""):
        if node.session is not None:
            s, node.session = node.session, None
            saved, dropped = s.close()
            log(f"■ 촬영 종료{reason}: {saved}장, 드롭 {dropped}장 → {s.dir}")

    last_status = time.monotonic()
    warned = False
    try:
        while True:
            key = None
            if tty_in and select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
            elif not tty_in:
                time.sleep(0.1)
            now = time.monotonic()
            if node.last_msg is None or now - node.last_msg > 2.0:
                if not warned and now - last_status > 3.0:
                    log("카메라 영상이 들어오지 않습니다 (카메라 노드 확인)")
                    warned = True
            else:
                warned = False
            if key == "1":
                if node.session is not None:
                    log("이미 촬영 중 (종료는 2)")
                elif shutil.disk_usage(args.root).free / 1e9 < MIN_FREE_GB:
                    log("디스크 부족, 시작 안 함")
                else:
                    node.session = Session(args.root, args)
                    node.last_save = 0.0
                    log(f"● 촬영 시작 → {node.session.dir}")
            elif key == "2":
                stop() if node.session is not None else log("촬영 중이 아님 (시작은 1)")
            elif key in ("q", "Q"):
                break
            if node.session is not None and now - last_status >= 5.0:
                last_status = now
                node.session.write_meta("recording")
                log(f"  REC {node.session.saved}장 / 대기 {node.session.q.qsize()} / 드롭 {node.session.dropped}")
    except KeyboardInterrupt:
        pass
    finally:
        stop(" (프로그램 종료)")
        if old is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        executor.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
        log("종료")


if __name__ == "__main__":
    main()
