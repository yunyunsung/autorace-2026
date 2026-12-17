"""bag 전체에서 영상·인지·판단·제어·미션 토픽을 뽑는다. 사용: python extract_all.py <bag> <msg_dir> <out>"""
import json, sys, struct
from pathlib import Path
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

bag, msg_dir, out = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
(out / "img").mkdir(parents=True, exist_ok=True)
ts = get_typestore(Stores.ROS2_HUMBLE)
add = {}
for f in msg_dir.glob("*.msg"):
    add.update(get_types_from_msg(f.read_text(), f"ar_msgs/msg/{f.stem}"))
add.update(get_types_from_msg("float32 steering_angle\nfloat32 steering_angle_velocity\nfloat32 speed\nfloat32 acceleration\nfloat32 jerk", "ackermann_msgs/msg/AckermannDrive"))
ts.register(add)
SKIP = {"/limo_status", "/ar/lane/sl_mask"}
rec = {}
def put(k, v): rec.setdefault(k, []).append(v)
def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 if hasattr(m, "header") else None
with AnyReader([Path(bag)], default_typestore=ts) as r:
    start = r.start_time
    conns = [c for c in r.connections if c.topic not in SKIP]
    got_info = False
    for c, t, raw in r.messages(connections=conns):
        tp = c.topic
        if tp == "/camera/color/camera_info":
            if not got_info:
                m = r.deserialize(raw, c.msgtype)
                rec[tp] = [{"K": list(map(float, m.k)), "w": m.width, "h": m.height}]; got_info = True
            continue
        tb = (t - start) / 1e9
        m = r.deserialize(raw, c.msgtype)
        st = stamp(m)
        T = c.msgtype
        if tp.endswith("compressed"):
            fn = f"img/{len(rec.get(tp, [])):05d}.jpg"
            (out / fn).write_bytes(bytes(m.data)); put(tp, {"t": tb, "stamp": st, "file": fn})
        elif T == "ar_msgs/msg/DetectionArray":
            put(tp, {"t": tb, "stamp": st, "d": [{"c": int(d.class_id), "n": d.class_name, "s": float(d.score), "b": [float(d.x1), float(d.y1), float(d.x2), float(d.y2)]} for d in m.detections]})
        elif tp == "/ar/lane/path":
            put(tp, {"t": tb, "stamp": st, "src": int(m.source), "conf": float(m.conf), "width": float(m.width), "x": list(map(float, m.x)), "y": list(map(float, m.y)), "bx": list(map(float, m.band_x)), "by": list(map(float, m.band_y))})
        elif tp == "/ar/plan/path":
            put(tp, {"t": tb, "stamp": st, "frame": m.header.frame_id, "mid": int(m.mission_id), "prof": int(m.profile), "pname": m.profile_name, "x": list(map(float, m.x)), "y": list(map(float, m.y)), "speed": float(m.speed), "conf": float(m.conf)})
        elif tp == "/ar/lane_follower/status":
            put(tp, {"t": tb, "mode": int(m.mode), "speed": float(m.speed), "steer": float(m.steering_angle), "Ld": float(m.lookahead), "tx": float(m.target_x), "ty": float(m.target_y), "latched": bool(m.latched), "mp": bool(m.mission_path)})
        elif tp == "/ar/mission_state":
            put(tp, {"t": tb, "mid": int(m.mission_id), "next": int(m.next_mission_id), "name": m.mission_name, "s": float(m.s), "sm": float(m.s_in_mission), "tm": float(m.t_in_mission), "run": int(m.run_state), "why": m.last_transition})
        elif T == "ackermann_msgs/msg/AckermannDrive":
            put(tp, {"t": tb, "v": float(m.speed), "steer": float(m.steering_angle)})
        elif tp == "/odom":
            put(tp, {"t": tb, "v": float(m.twist.twist.linear.x), "w": float(m.twist.twist.angular.z), "x": float(m.pose.pose.position.x), "y": float(m.pose.pose.position.y), "qz": float(m.pose.pose.orientation.z), "qw": float(m.pose.pose.orientation.w)})
        elif tp == "/imu":
            put(tp, {"t": tb, "ax": float(m.linear_acceleration.x), "ay": float(m.linear_acceleration.y), "az": float(m.linear_acceleration.z), "gx": float(m.angular_velocity.x), "gy": float(m.angular_velocity.y), "gz": float(m.angular_velocity.z)})
        elif tp == "/scan":
            put(tp, {"t": tb, "a0": float(m.angle_min), "da": float(m.angle_increment), "r": [round(float(x), 3) for x in m.ranges]})
        elif tp == "/ar/lidar/points_base":
            n = m.width * m.height; a = np.frombuffer(bytes(m.data), np.uint8).reshape(n, m.point_step)
            offs = {f.name: f.offset for f in m.fields}
            xs = a[:, offs["x"]:offs["x"] + 4].copy().view(np.float32).ravel(); ys = a[:, offs["y"]:offs["y"] + 4].copy().view(np.float32).ravel()
            put(tp, {"t": tb, "stamp": st, "x": [round(float(v), 3) for v in xs], "y": [round(float(v), 3) for v in ys]})
        elif tp == "/ar/perception/start_line_geom":
            put(tp, {"t": tb, "stamp": st, "p": [[float(p.x), float(p.y)] for p in m.polygon.points]})
        elif T in ("std_msgs/msg/Bool", "std_msgs/msg/Float32", "std_msgs/msg/String", "std_msgs/msg/UInt8"):
            put(tp, {"t": tb, "v": (m.data if T == "std_msgs/msg/String" else float(m.data))})
json.dump(rec, open(out / "data.json", "w"))
# bag 정보·race.log (렌더러가 이름·시각·로그 판단 기록을 여기서 읽는다)
import shutil, yaml
meta = yaml.safe_load(open(Path(bag) / "metadata.yaml"))["rosbag2_bagfile_information"]
json.dump({"name": Path(bag).name, "start_epoch": meta["starting_time"]["nanoseconds_since_epoch"] / 1e9,
           "duration": meta["duration"]["nanoseconds"] / 1e9}, open(out / "meta.json", "w"))
if (Path(bag) / "race.log").exists():
    shutil.copy(Path(bag) / "race.log", out / "race.log")
# IMU 자세 피치 (방지턱 판단 그림용)
import math
pitch = []
with AnyReader([Path(bag)], default_typestore=ts) as r2:
    for c, t, raw in r2.messages(connections=[c for c in r2.connections if c.topic == "/imu"]):
        q = r2.deserialize(raw, c.msgtype).orientation
        pitch.append({"t": (t - r2.start_time) / 1e9, "p": math.degrees(math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x)))))})
json.dump(pitch, open(out / "imu_pitch.json", "w"))
print({k: len(v) for k, v in rec.items()})
