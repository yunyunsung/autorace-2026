#!/usr/bin/env python3
"""토픽 여러 개를 한 프로세스에서 동시에 받아 Hz 를 본다 (ros2 topic echo 를 토픽마다 띄우면 하나에 2~5초씩 걸린다).

  python3 topic_check.py [초] [토픽 ...]     기본 3초, 기본 토픽 = 센서 + 차선 경로
"""
import importlib
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data

TYPES = {
    '/camera/color/image_raw/compressed': 'sensor_msgs.msg/CompressedImage',
    '/camera/color/image_raw': 'sensor_msgs.msg/Image',
    '/scan': 'sensor_msgs.msg/LaserScan',
    '/imu': 'sensor_msgs.msg/Imu',
    '/odom': 'nav_msgs.msg/Odometry',
    '/limo_status': 'limo_msgs.msg/LimoStatus',
    '/ar/lane/da_mask': 'sensor_msgs.msg/Image',
    '/ar/lane/path': 'ar_msgs.msg/LanePath',
    '/ar/cmd/lane': 'ackermann_msgs.msg/AckermannDrive',
    '/limo/ack_cmd': 'ackermann_msgs.msg/AckermannDrive',
    '/ar/lidar/points_base': 'sensor_msgs.msg/PointCloud2',
    '/ar/cmd/cones': 'ackermann_msgs.msg/AckermannDrive',
}
DEFAULT = ['/camera/color/image_raw/compressed', '/scan', '/imu', '/odom', '/limo_status', '/ar/lane/path']


def load(name):
    mod, cls = name.split('/')
    return getattr(importlib.import_module(mod), cls)


def main():
    argv = sys.argv[1:]
    sec = 3.0
    if argv and argv[0].replace('.', '', 1).isdigit():
        sec = float(argv.pop(0))
    topics = argv or DEFAULT
    rclpy.init()
    node = rclpy.create_node('topic_check')
    # 토픽별 [받은 수, 첫 수신 시각, 마지막 수신 시각]. Hz 는 첫~마지막 사이로 잰다 (발견에 걸린 시간 제외)
    seen = {t: [0, 0.0, 0.0] for t in topics}

    def on_msg(t):
        s = seen[t]
        now = time.monotonic()
        if s[0] == 0:
            s[1] = now
        s[0] += 1
        s[2] = now

    subs = []
    skipped = {}
    for t in topics:
        try:
            subs.append(node.create_subscription(
                load(TYPES[t]), t, lambda _m, t=t: on_msg(t), qos_profile_sensor_data))
        except (KeyError, ImportError, AttributeError) as e:
            skipped[t] = f'형식 모름 ({e})'
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.05)
    bad = 0
    for t in topics:
        n, first, last = seen[t]
        if t in skipped:
            print(f'  ???  {t} {skipped[t]}')
        elif n >= 2:
            print(f'  OK   {t}  {(n - 1) / max(last - first, 1e-6):5.1f} Hz')
        elif n == 1:
            print(f'  OK   {t}  (1개만 받음)')
        else:
            print(f'  ---  {t} (안 나옴)')
            bad += 1
    node.destroy_node()
    rclpy.shutdown()
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
