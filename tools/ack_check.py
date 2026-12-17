#!/usr/bin/env python3
"""Ackermann 조향 실측: 일정 속도·조향각으로 달리며 자이로로 실제 곡률을 잰다. 차가 실제로 움직인다.

준비: 약 3m×3m 빈 바닥, limo_base_ackerman.launch.py 실행, 다른 제어 노드 없음.
  python3 tools/ack_check.py
합계 약 15초 동안 3m 정도 달린다. Ctrl+C 를 누르면 바로 정지한다.
실제/기대 곡률 비가 1에서 크게 벗어나면 params.py ACK 를 다시 봐야 한다.
"""
import math
import time

import rclpy
from ackermann_msgs.msg import AckermannDrive
from limo_msgs.msg import LimoStatus
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

WHEELBASE = 0.20
V = 0.20
STEERS = (0.15, -0.15, 0.30, -0.30, 0.45, -0.45)
T_SETTLE, T_MEAS = 1.2, 1.3


def main():
    rclpy.init()
    n = Node("ack_check")
    st = {"mode": None, "gyro": [], "v": []}
    n.create_subscription(LimoStatus, "/limo_status", lambda m: st.__setitem__("mode", m.motion_mode), 10)
    n.create_subscription(Imu, "/imu", lambda m: st["gyro"].append(m.angular_velocity.z), 50)
    n.create_subscription(Odometry, "/odom", lambda m: st["v"].append(m.twist.twist.linear.x), 50)
    pub = n.create_publisher(AckermannDrive, "/limo/ack_cmd", 10)

    def run(v, steer, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            pub.publish(AckermannDrive(speed=float(v), steering_angle=float(steer)))
            rclpy.spin_once(n, timeout_sec=0.05)

    try:
        run_end = time.monotonic() + 2.0
        while time.monotonic() < run_end:
            rclpy.spin_once(n, timeout_sec=0.05)
        if st["mode"] != 1:
            print(f"중단: Ackermann 모드가 아니거나 드라이버가 꺼져 있음 (motion_mode={st['mode']})")
            return
        if pub.get_subscription_count() != 1:
            print(f"중단: /limo/ack_cmd 구독자가 1개가 아님 ({pub.get_subscription_count()})")
            return
        if input("차가 움직입니다. 주변을 비우고 'go' 입력: ").strip() != "go":
            return
        print(" 조향[rad]  기대 곡률  실제 곡률   비율   기대 R[m]  실제 R[m]  odom v")
        for s in STEERS:
            run(V, s, T_SETTLE)
            st["gyro"].clear()
            st["v"].clear()
            run(V, s, T_MEAS)
            g = sum(st["gyro"]) / max(len(st["gyro"]), 1)
            v_odom = sum(st["v"]) / max(len(st["v"]), 1)
            k_real = g / V
            k_exp = math.tan(s) / WHEELBASE
            print(f"{s:+9.2f}  {k_exp:+9.2f}  {k_real:+9.2f}  {k_real / k_exp:5.2f}  "
                  f"{abs(1 / k_exp):9.2f}  {abs(1 / k_real) if k_real else float('inf'):9.2f}  {v_odom:6.3f}")
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            pub.publish(AckermannDrive())
            time.sleep(0.05)
        n.destroy_node()
        rclpy.shutdown()
        print("정지 명령 전송 완료")


if __name__ == "__main__":
    main()
