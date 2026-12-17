#!/usr/bin/env python3
"""미션 7(3차선) bag 재생 분석 영상. 차에는 아무것도 보내지 않는다 (별도 ROS 도메인에서 재생).

bag 의 카메라·라이다·odom·IMU·미션 상태를 천천히 재생하면서, 지금 코드·지금 설정의
인지(lane_perception) → 차선 계획(lane_planner) → 3차선 노드(static_obstacle)를 다시 돌리고,
3차선 노드가 그린 위에서 본 지도·상태 글·조향 명령을 모아 한 영상으로 합친다.

  실행: source ~/autorace2026/install/setup.bash
        python3 tools/three_lane_viz.py ~/bags/arall_1118_092434 [--rate 0.3] [--pre 3] [--post 2]

결과: <bag>_3lane.mp4 (bag 폴더 옆)
화면: 왼쪽 위 카메라 + da(초록)·ll(빨강) (재생 인지),
      왼쪽 아래 조향·속도 그래프 (하늘 = 재생 3차선 명령, 주황 = 실제 차에 들어간 /limo/ack_cmd),
      가운데 3차선 노드 디버그 지도 (재생), 오른쪽 상태 글 (위 = 재생, 아래 = 실제 주행 때 녹화된 것).
주의: 재생 중 차는 bag 대로 움직이므로, 재생 명령이 실제와 달라도 그 결과(차 위치)는 반영되지 않는다.
      주행 로직(up)이 떠 있으면 GPU 를 같이 써서 실차 FPS 가 떨어지므로, 주행 중에는 돌리지 않는다.
"""
import argparse
import bisect
import os
import pickle
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
from PIL import Image as PImage, ImageDraw, ImageFont

FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
DOMAIN = 77
PLAY_TOPICS = ["/camera/color/image_raw/compressed", "/camera/color/camera_info", "/ar/lidar/points_base",
               "/odom", "/imu", "/ar/mission_state", "/ar/perception/fork_signs", "/ar/perception/detections",
               "/ar/perception/start_line_geom"]
MISSION_NAME = {0: "구간 밖", 1: "신호등", 2: "갈림길", 3: "보행자", 4: "주차", 5: "과속방지턱", 6: "서행",
                7: "3차선", 8: "라바콘"}
W, H = 1920, 1080
LEFT_W, CAM_H = 600, 338        # 왼쪽 열: 카메라 + 그래프
MID_W, MAP_H = 1008, 756        # 가운데: 3차선 지도 (840x630 의 1.2 배), 아래는 상태 글 두 칸
RIGHT_X = LEFT_W + MID_W        # 오른쪽 열: 조향 막대


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def read_bag(bag, topics):
    """{topic: [(t_bag, msg)]} (t_bag = 녹화 시각)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    want = [t for t in topics if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=want))
    out = {t: [] for t in topics}
    cls = {t: get_message(types[t]) for t in want}
    while r.has_next():
        t, d, ts = r.read_next()
        out[t].append((ts * 1e-9, deserialize_message(d, cls[t])))
    return out


def mission7_window(states, pre, post):
    """미션 7 첫 구간 [시작 - pre, 끝 + post]. 끝 = 다음 미션으로 바뀐 때 (없으면 bag 끝)."""
    t_in = t_out = None
    for t, m in states:
        if t_in is None and m.mission_id == 7:
            t_in = t
        elif t_in is not None and m.mission_id != 7:
            t_out = t
            break
    if t_in is None:
        raise SystemExit("이 bag 에는 미션 7 구간이 없습니다")
    return t_in - pre, (t_out if t_out is not None else states[-1][0]) + post, t_in, t_out


# ── 재생 ─────────────────────────────────────────────────────────────

def replay(bag, rate, log_dir, extra=None):
    """별도 도메인에서 노드를 띄우고 bag 을 재생하며 결과를 모은다. extra(node, got): 더 모을 토픽 구독 (다른 도구용)."""
    os.environ["ROS_DOMAIN_ID"] = str(DOMAIN)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    import rclpy
    from ackermann_msgs.msg import AckermannDrive
    from ament_index_python.packages import get_package_share_directory as share
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    def cfg(pkg, name):
        return os.path.join(share(pkg), "config", name)

    sim = ["-p", "use_sim_time:=true"]
    cmds = {
        "republish": ["ros2", "run", "image_transport", "republish", "compressed", "raw", "--ros-args",
                      "-r", "in/compressed:=/camera/color/image_raw/compressed",
                      "-r", "out:=/camera/color/image_raw"] + sim,
        "perception": ["ros2", "run", "ar_lane_perception", "lane_perception_node", "--ros-args",
                       "-r", "__node:=lane_perception_node", "--params-file",
                       cfg("ar_lane_perception", "lane_perception.yaml")] + sim,
        "planner": ["ros2", "run", "ar_lane_planner", "lane_planner_node", "--ros-args", "-r", "__node:=lane_planner",
                    "--params-file", cfg("ar_bringup", "vehicle.yaml"),
                    "--params-file", cfg("ar_lane_planner", "lane_planner.yaml")] + sim,
        "static_obstacle": ["ros2", "run", "ar_static_obstacle", "static_obstacle_node", "--ros-args",
                            "-r", "__node:=static_obstacle", "--params-file",
                            cfg("ar_static_obstacle", "static_obstacle.yaml"), "-p", "odom_topic:=/odom"] + sim,
    }
    procs = {}
    os.makedirs(log_dir, exist_ok=True)
    rclpy.init()
    from rclpy.parameter import Parameter
    node = Node("three_lane_viz_collector", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    got = {"debug": [], "status": [], "cmd": [], "da": [], "ll": []}
    now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731

    def on_debug(m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
        got["debug"].append((stamp(m.header), cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1]))

    def on_mask(key):
        def cb(m):
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width]
            got[key].append((stamp(m.header), cv2.imencode(".png", img)[1]))
        return cb

    node.create_subscription(Image, "/ar/static_obstacle/debug", on_debug, 50)
    node.create_subscription(String, "/ar/static_obstacle/status", lambda m: got["status"].append((now(), m.data)), 50)
    node.create_subscription(AckermannDrive, "/ar/cmd/three_lane",
                             lambda m: got["cmd"].append((now(), m.speed, m.steering_angle)), 50)
    node.create_subscription(Image, "/ar/lane/da_mask", on_mask("da"), qos_profile_sensor_data)
    node.create_subscription(Image, "/ar/lane/ll_mask", on_mask("ll"), qos_profile_sensor_data)
    if extra:
        extra(node, got)
    stop = threading.Event()
    th = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.1) for _ in iter(stop.is_set, True)])
    th.start()
    try:
        for name, c in cmds.items():
            procs[name] = subprocess.Popen(c, stdout=open(os.path.join(log_dir, name + ".log"), "w"),
                                           stderr=subprocess.STDOUT, start_new_session=True)
        print("노드 준비 대기 (TensorRT 엔진 읽기)...", flush=True)
        t_end = time.time() + 60
        while time.time() < t_end and "ready:" not in open(os.path.join(log_dir, "perception.log")).read():
            time.sleep(1)
        time.sleep(3)
        for name, p in procs.items():
            if p.poll() is not None:
                raise SystemExit(f"{name} 노드가 죽었습니다: {log_dir}/{name}.log")
        print(f"재생 시작 (x{rate})", flush=True)
        play = subprocess.run(["ros2", "bag", "play", bag, "--clock", "100", "-r", str(rate), "--topics"]
                              + PLAY_TOPICS, stdout=open(os.path.join(log_dir, "play.log"), "w"),
                              stderr=subprocess.STDOUT)
        time.sleep(2)
    finally:
        # 오류가 나도 재생용 노드는 꼭 끈다
        stop.set()
        th.join()
        for p in procs.values():
            try:
                os.killpg(p.pid, 2)
            except ProcessLookupError:
                pass
        for p in procs.values():
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9)
        node.destroy_node()
        rclpy.shutdown()
    print("모음: " + ", ".join(f"{k} {len(v)}" for k, v in got.items()) + f" (재생 종료 코드 {play.returncode})")
    return got


# ── 그리기 ───────────────────────────────────────────────────────────

class Text:
    def __init__(self):
        self.f = {s: ImageFont.truetype(FONT, s) for s in (14, 15, 16, 18, 20, 22)}

    def put(self, img, xy, s, size=16, color=(230, 230, 230)):
        """BGR numpy 이미지에 한글을 쓴다. 쓴 글의 아래쪽 y 를 돌려준다."""
        pil = PImage.fromarray(img[..., ::-1])
        d = ImageDraw.Draw(pil)
        d.text(xy, s, font=self.f[size], fill=color)
        img[:] = np.asarray(pil)[..., ::-1]
        return xy[1] + size + 6

    def wrap(self, s, size, width):
        lines, cur = [], ""
        for ch in s:
            if self.f[size].getlength(cur + ch) > width:
                lines.append(cur)
                cur = ch
            else:
                cur += ch
        return lines + ([cur] if cur else [])


def latest(seq, t, key=lambda e: e[0]):
    """seq(시간순)에서 t 이하 마지막 원소."""
    i = bisect.bisect_right([key(e) for e in seq], t) - 1 if seq else -1
    return seq[i] if i >= 0 else None


def steer_bar(img, x, y, w, val, color, lim=0.5):
    cv2.rectangle(img, (x, y), (x + w, y + 22), (90, 90, 90), 1)
    cv2.line(img, (x + w // 2, y - 3), (x + w // 2, y + 25), (150, 150, 150), 1)
    if val is not None:
        # + = 왼쪽 → 막대는 왼쪽으로 (참고 영상과 같게 "왼쪽 ← → 오른쪽")
        cx = int(x + w / 2 - np.clip(val / lim, -1, 1) * (w / 2 - 8))
        cv2.rectangle(img, (cx - 7, y + 3), (cx + 7, y + 19), color, -1)


def graph(img, x0, y0, w, h, t, series, lo, hi, title, tx, span=10.0):
    """series: [(이름, [(t, v)], BGR)]. 지금부터 span 초 전까지."""
    cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), (70, 70, 70), 1)
    yz = int(y0 + h * hi / (hi - lo))
    cv2.line(img, (x0, yz), (x0 + w, yz), (90, 90, 90), 1)
    for name, pts, col in series:
        p = [(int(x0 + w * (1 - (t - ts) / span)), int(y0 + h * (hi - v) / (hi - lo)))
             for ts, v in pts if t - span <= ts <= t]
        if len(p) > 1:
            cv2.polylines(img, [np.array(p, np.int32)], False, col, 2)
    tx.put(img, (x0 + 6, y0 + 2), title, 14, (200, 200, 200))


def compose(bag, got, rec, win, out_path, fps=10.0):
    tx = Text()
    t0, t1, t_in, t_out = win
    cams = [(t, m) for t, m in rec["/camera/color/image_raw/compressed"] if t0 <= t <= t1]
    ack = [(t, m.speed, m.steering_angle) for t, m in rec["/limo/ack_cmd"]]
    rec_status = [(t, m.data) for t, m in rec["/ar/static_obstacle/status"]]
    states = rec["/ar/mission_state"]
    dbg = sorted(got["debug"], key=lambda e: e[0])
    da, ll = sorted(got["da"], key=lambda e: e[0]), sorted(got["ll"], key=lambda e: e[0])
    st, cmd = got["status"], got["cmd"]
    vw = cv2.VideoWriter(out_path, cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    name = os.path.basename(os.path.normpath(bag))
    cam_t = [c[0] for c in cams]
    n = 0
    for k in range(int((t1 - t0) * fps) + 1):
        t = t0 + k / fps
        i = min(max(bisect.bisect_left(cam_t, t), 0), len(cams) - 1)
        if not cams:
            break
        frame = np.full((H, W, 3), 22, np.uint8)

        # 왼쪽 위: 카메라 + 재생 마스크
        cam = cv2.imdecode(np.frombuffer(bytes(cams[i][1].data), np.uint8), cv2.IMREAD_COLOR)
        cam = cv2.resize(cam, (LEFT_W, CAM_H), interpolation=cv2.INTER_AREA)
        for seq, col in ((da, (0, 200, 0)), (ll, (0, 0, 255))):
            e = latest(seq, t + 0.05)
            if e is not None and t - e[0] < 0.5:
                m = cv2.resize(cv2.imdecode(e[1], cv2.IMREAD_GRAYSCALE), (LEFT_W, CAM_H)) > 127
                cam[m] = (0.55 * cam[m] + 0.45 * np.array(col)).astype(np.uint8)
        frame[:CAM_H, :LEFT_W] = cam
        ms = latest(states, t)
        mid = ms[1].mission_id if ms else 0
        cv2.rectangle(frame, (0, 0), (LEFT_W, 54), (25, 25, 25), -1)
        y = tx.put(frame, (10, 2), f"{name}   bag {t - states[0][0]:.1f} s", 18, (60, 230, 255))
        tx.put(frame, (10, y - 2), f"미션 {mid} {MISSION_NAME.get(mid, '')}" + (f"  (구간 {t - t_in:.1f} s)" if
               mid == 7 else ""), 18, (60, 230, 255) if mid == 7 else (200, 200, 200))
        cv2.rectangle(frame, (0, CAM_H - 24), (300, CAM_H), (25, 25, 25), -1)
        tx.put(frame, (8, CAM_H - 23), "카메라 + 재생 인지 (초록 da, 빨강 ll)", 14, (220, 220, 220))

        # 왼쪽 아래: 그래프
        gy = CAM_H + 12
        gh = (H - gy - 24) // 2
        graph(frame, 8, gy, LEFT_W - 16, gh, t,
              [("ack", [(a[0], a[2]) for a in ack], (0, 140, 255)),
               ("cmd", [(c[0], c[2]) for c in cmd], (255, 200, 0))],
              -0.6, 0.6, "조향 [rad] (+ 왼쪽)  하늘 = 재생 3차선 명령, 주황 = 실제 차 (최근 10 s)", tx)
        graph(frame, 8, gy + gh + 12, LEFT_W - 16, gh, t,
              [("ack", [(a[0], a[1]) for a in ack], (0, 140, 255)),
               ("cmd", [(c[0], c[1]) for c in cmd], (255, 200, 0))],
              -0.1, 1.3, "속도 [m/s]  하늘 = 재생 3차선 명령, 주황 = 실제 차", tx)

        # 가운데 위: 재생 3차선 지도
        e = latest(dbg, t + 0.05)
        if e is not None and t - e[0] < 1.0:
            d = cv2.imdecode(e[1], cv2.IMREAD_COLOR)
            s = min(MID_W / d.shape[1], MAP_H / d.shape[0])
            d = cv2.resize(d, (int(d.shape[1] * s), int(d.shape[0] * s)), interpolation=cv2.INTER_LINEAR)
            x = LEFT_W + (MID_W - d.shape[1]) // 2
            frame[:d.shape[0], x:x + d.shape[1]] = d
        else:
            tx.put(frame, (LEFT_W + 20, 20), "재생 지도 없음 (3차선 노드가 켜지기 전·후)", 20, (150, 150, 150))

        # 가운데 아래: 상태 글 (왼쪽 재생, 오른쪽 실제)
        cw = MID_W // 2
        for j, (title, seq, col) in enumerate((("재생 상태 (지금 코드·설정)", st, (230, 230, 230)),
                                               ("실제 주행 때 상태 (녹화)", rec_status, (200, 200, 160)))):
            sx = LEFT_W + j * cw + 10
            cv2.line(frame, (LEFT_W + j * cw, MAP_H), (LEFT_W + j * cw, H), (60, 60, 60), 1)
            y = tx.put(frame, (sx, MAP_H + 6), title, 18, (120, 220, 255))
            e = latest(seq, t)
            if e is None or t - e[0] > 1.0:
                tx.put(frame, (sx, y), "없음", 16, (140, 140, 140))
                continue
            for part in e[1].split(" | "):
                for line in tx.wrap(part.strip(), 15, cw - 20):
                    if y > H - 22:
                        break
                    hit = "HIT" in line or "OVER" in line or "STOP" in line
                    y = tx.put(frame, (sx, y), line, 15, (90, 90, 255) if hit else col) - 3

        # 오른쪽: 조향 막대
        rx, rw = RIGHT_X + 14, W - RIGHT_X - 28
        c = latest(cmd, t)
        on = c is not None and t - c[0] < 0.5
        a = latest(ack, t)
        y = tx.put(frame, (rx, 8), "조향 명령", 22)
        steer_bar(frame, rx, y + 2, rw, c[2] if on else None, (255, 200, 0))
        y = tx.put(frame, (rx, y + 30), "재생 3차선", 16, (255, 200, 0))
        y = tx.put(frame, (rx, y - 2), f"{c[2]:+.2f} rad, {c[1]:.2f} m/s" if on else "없음 (꺼짐)", 16, (255, 200, 0))
        steer_bar(frame, rx, y + 4, rw, a[2] if a else None, (0, 140, 255))
        y = tx.put(frame, (rx, y + 32), "실제 차 (/limo/ack_cmd)", 16, (0, 140, 255))
        y = tx.put(frame, (rx, y - 2), f"{a[2]:+.2f} rad, {a[1]:.2f} m/s" if a else "-", 16, (0, 140, 255))
        y = tx.put(frame, (rx, y + 4), "왼쪽 ← → 오른쪽, 끝 = ±0.50", 14, (160, 160, 160))
        if on and a is not None:
            diff = c[2] - a[2]
            tx.put(frame, (rx, y + 10), f"차이 {diff:+.2f} rad", 18, (90, 90, 255) if abs(diff) > 0.2 else
                   (200, 200, 200))
        vw.write(frame)
        n += 1
    vw.release()
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--rate", type=float, default=0.3, help="재생 배속 (인지가 프레임을 놓치지 않게 느리게)")
    ap.add_argument("--pre", type=float, default=3.0, help="미션 7 시작 전 몇 초부터")
    ap.add_argument("--post", type=float, default=2.0, help="미션 7 끝 뒤 몇 초까지")
    ap.add_argument("-o", "--out", default="")
    ap.add_argument("--reuse", action="store_true", help="재생은 건너뛰고 지난번 모은 결과로 영상만 다시 만든다")
    a = ap.parse_args()
    bag = os.path.abspath(os.path.expanduser(a.bag)).rstrip("/")
    out = a.out or bag + "_3lane.mp4"
    rec = read_bag(bag, ["/camera/color/image_raw/compressed", "/limo/ack_cmd", "/ar/static_obstacle/status",
                         "/ar/mission_state"])
    win = mission7_window(rec["/ar/mission_state"], a.pre, a.post)
    t_s = rec["/ar/mission_state"][0][0]
    print(f"미션 7: {win[2] - t_s:.1f} ~ " + (f"{win[3] - t_s:.1f}" if win[3] else "bag 끝") + " s", flush=True)
    logs = bag + "_3lane_logs"
    cache = os.path.join(logs, "collected.pkl")
    if a.reuse and os.path.exists(cache):
        got = pickle.load(open(cache, "rb"))
    else:
        got = replay(bag, a.rate, logs)
        pickle.dump(got, open(cache, "wb"))
    n = compose(bag, got, rec, win, out)
    print(f"영상: {out} ({n} 프레임)")


if __name__ == "__main__":
    sys.exit(main())
