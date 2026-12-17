#!/usr/bin/env python3
"""주행 중 BEV 웹 모니터. python3 tools/live_bev.py --port 8080 으로 띄운다. bag_viz.py --layout bev 와 같은 화면.

  카메라 영상을 바닥으로 펼친 BEV + da + 띠 중점 + 생성 경로 + Ld 원 + 목표점

주행 FPS 를 깎지 않게:
- 그림 재료는 주행 노드가 원래 내는 토픽에서 받는다: /ar/lane/path (띠 점·경로), /ar/lane/bev (BEV 변환),
  /ar/lane_follower/status (모드·조향·Ld·목표점).
- 카메라 영상과 da 마스크는 브라우저가 열려 있을 때만 구독하고, 닫히면 구독을 끊는다.
- 그리기는 최대 10fps.
"""
import argparse
import os
import sys
import threading
import time
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from types import SimpleNamespace

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from ar_msgs.msg import BevGrid, LaneFollowerStatus, LanePath
from rclpy.qos import QoSProfile, DurabilityPolicy

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from bag_viz import bev_view, to_input  # noqa: E402  (같은 그림을 쓰기 위해)

KEEP = 15            # stamp 짝을 기다리는 영상 수
JPEG_QUALITY = 75
PAGE = (b"<!doctype html><html><head><meta charset='utf-8'><title>LIMO BEV</title></head>"
        b"<body style='margin:0;background:#000'>"
        b"<img src='/stream' style='width:100vw;height:100vh;object-fit:contain;display:block'></body></html>")


def stamp_of(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def to_bgr(msg):
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else a


def to_mask(msg):
    return np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width] > 0


def message_img(text):
    img = np.zeros((500, 700, 3), np.uint8)
    cv2.putText(img, text, (20, 250), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
    return img


class Stream:
    """최신 JPEG 를 MJPEG 로 내보낸다. clients 가 0 이면 노드가 아무것도 하지 않는다."""

    def __init__(self, port):
        self.cond = threading.Condition()
        self.jpg, self.seq, self.clients = None, 0, 0
        st = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                if self.path != "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(PAGE)))
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-cache")
                self.end_headers()
                with st.cond:
                    st.clients += 1
                seen = -1
                try:
                    while True:
                        with st.cond:
                            st.cond.wait_for(lambda: st.seq != seen, timeout=5.0)
                            jpg, seen = st.jpg, st.seq
                        if jpg is not None:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                            self.wfile.write(jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with st.cond:
                        st.clients -= 1

        srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()

    def push(self, img):
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if ok:
            with self.cond:
                self.jpg, self.seq = buf.tobytes(), self.seq + 1
                self.cond.notify_all()


class LiveBev(Node):
    def __init__(self, stream):
        super().__init__("live_bev")
        self.stream = stream
        self.frames, self.das = OrderedDict(), OrderedDict()
        self.path, self.path_wall, self.bev, self.status = None, 0.0, None, None
        self.subs = []
        self.last_draw = 0.0
        self.create_subscription(LanePath, "/ar/lane/path", self.on_path, 2)
        self.create_subscription(BevGrid, "/ar/lane/bev", lambda m: setattr(self, "bev", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaneFollowerStatus, "/ar/lane_follower/status", lambda m: setattr(self, "status", m), 2)
        self.create_timer(0.1, self.tick)

    def _store(self, store, msg):
        store[round(stamp_of(msg), 4)] = msg
        while len(store) > KEEP:
            store.popitem(last=False)

    def on_path(self, msg):
        self.path, self.path_wall = msg, time.time()

    def tick(self):
        watching = self.stream.clients > 0
        # 브라우저가 있을 때만 영상 구독 (구독만으로도 1280x720 영상 전송 비용이 든다)
        if watching and not self.subs:
            self.subs = [
                self.create_subscription(Image, "/camera/color/image_raw", lambda m: self._store(self.frames, m), qos_profile_sensor_data),
                self.create_subscription(Image, "/ar/lane/da_mask", lambda m: self._store(self.das, m), qos_profile_sensor_data),
            ]
        elif not watching and self.subs:
            for s in self.subs:
                self.destroy_subscription(s)
            self.subs = []
            self.frames.clear()
            self.das.clear()
        if not watching:
            return
        self.stream.push(self.render())

    def render(self):
        p, g, st = self.path, self.bev, self.status
        if p is None or g is None or time.time() - self.path_wall > 1.0:
            return message_img("waiting for lane_planner ...")
        key = round(stamp_of(p), 4)
        if key not in self.frames or key not in self.das:      # 경로를 만든 그 영상이 없으면 가장 최근 짝
            common = [k for k in self.das if k in self.frames]
            if not common:
                return message_img("waiting for camera and da mask ...")
            key = common[-1]
        frame = to_input(to_bgr(self.frames[key]))
        da = to_mask(self.das[key])
        mw, mh = g.mask_width, g.mask_height
        if da.shape != (mh, mw) or frame.shape[:2] != (mh, mw):
            frame = cv2.resize(frame, (mw, mh), interpolation=cv2.INTER_AREA)
            da = cv2.resize(da.astype(np.uint8), (mw, mh), interpolation=cv2.INTER_NEAREST) > 0
        bev = SimpleNamespace(M=np.array(g.grid_m, np.float64).reshape(3, 3), rows=g.rows, cols=g.cols,
                              x_min=g.x_min, x_max=g.x_max, y_half=g.y_half, res=g.res)
        lane = SimpleNamespace(points=list(zip(p.band_x, p.band_y, p.band_source)))
        path = np.stack([p.x, p.y], axis=1).astype(np.float64) if len(p.x) else None
        src = {0: "none", 3: "da", 5: "da_ring", 6: "da_edge"}.get(p.source, "?")
        info, head = {}, f"{src}  conf {p.conf:.2f}"
        if st is not None:
            mode = ("stop", "wait", "track", "hold", "lost", "corner")[st.mode] if st.mode < 6 else "?"
            head = f"{mode}  " + head + f"  steer {np.degrees(st.steering_angle):+5.1f}"
            if st.lookahead > 0:
                info = {"target": (st.target_x, st.target_y), "Ld": st.lookahead}
                head += f"  Ld {st.lookahead:.2f}"
            head += f"  {st.path_fps:.0f}fps"
        return bev_view(bev, frame, da, lane, path, info, head)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8080)
    a = ap.parse_args()
    stream = Stream(a.port)
    rclpy.init()
    node = LiveBev(stream)
    node.get_logger().info(f"BEV 웹 모니터: http://<차 IP>:{a.port}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
