#!/usr/bin/env python3
"""준비 확인: 센서·인지·구동부·주행 노드가 다 살아 있는지 보고, 다 되면 휠·odom 초기화 후 '준비 완료' 한 줄.

full.launch.py 가 같이 띄운다 (ar.bash up 의 확인·초기화와 같은 일). 직접: ros2 run ar_bringup ar_ready.py
  볼 것: 카메라 영상, 차선 마스크, 검출, odom, 라이다 /scan, 구동부 Ackermann 모드(control_mode 1), 미션 상태,
         그리고 --nodes 로 받은 노드 이름 (주행 로직·미션 노드·분류기)
  다 되면 /limo/reset_odom (바퀴 정지·조향 가운데 + odom 0) 을 한 번 부르고 끝난다 (종료 코드 0).
  --timeout 초 안에 안 되면 무엇이 안 들어오는지 대고 끝난다 (종료 코드 1). 주행 노드는 그대로 떠 있다.
"""
import argparse
import sys
import time

import rclpy
from ar_msgs.msg import DetectionArray, MissionState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_srvs.srv import Trigger

try:
    from limo_msgs.msg import LimoStatus
except ImportError:
    LimoStatus = None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--timeout', type=float, default=120.0, help='이 시간 [s] 안에 준비 안 되면 실패')
    ap.add_argument('--nodes', default='', help='떠 있어야 할 노드 이름 (쉼표)')
    ap.add_argument('--no-reset', action='store_true', help='휠·odom 초기화 안 함')
    args, _ = ap.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('ar_ready')
    seen = {}
    status = {}

    def mark(name):
        return lambda m: seen.__setitem__(name, True)

    def on_status(m):
        status['mode'] = m.control_mode
        if m.control_mode == 1:
            seen['구동부 Ackermann 모드 (/limo_status control_mode 1)'] = True

    checks = [('카메라 /camera/color/image_raw', Image, '/camera/color/image_raw', qos_profile_sensor_data),
              ('차선 인지 /ar/lane/da_mask', Image, '/ar/lane/da_mask', qos_profile_sensor_data),
              ('검출 /ar/perception/detections', DetectionArray, '/ar/perception/detections', qos_profile_sensor_data),
              ('odom /odom', Odometry, '/odom', qos_profile_sensor_data),
              ('라이다 /scan', LaserScan, '/scan', qos_profile_sensor_data),
              ('미션 상태 /ar/mission_state', MissionState, '/ar/mission_state', 10)]
    subs = [node.create_subscription(t, topic, mark(name), q) for name, t, topic, q in checks]
    want = [name for name, *_ in checks]
    if LimoStatus is not None:
        subs.append(node.create_subscription(LimoStatus, '/limo_status', on_status, 10))
        want.append('구동부 Ackermann 모드 (/limo_status control_mode 1)')
    else:
        print('[ar_ready] limo_msgs 없음 → 구동부 모드는 안 봄', flush=True)
    nodes = [n for n in args.nodes.split(',') if n]

    t0 = time.monotonic()
    last_print = t0
    while True:
        rclpy.spin_once(node, timeout_sec=0.05)
        have = {n for n, _ in node.get_node_names_and_namespaces()}
        missing = [w for w in want if w not in seen] + [f'노드 {n}' for n in nodes if n not in have]
        if 'mode' in status and status['mode'] != 1:
            missing = [m if 'control_mode' not in m else f'{m}: 지금 {status["mode"]} (리모컨·모드 확인)' for m in missing]
        now = time.monotonic()
        if not missing:
            break
        if now - t0 > args.timeout:
            print(f'[ar_ready] 준비 실패 ({args.timeout:.0f} s): 안 들어오는 것 → ' + ', '.join(missing), flush=True)
            return 1
        if now - last_print > 3.0:
            last_print = now
            print(f'[ar_ready] 기다리는 중 ({now - t0:.0f} s): ' + ', '.join(missing), flush=True)

    reset = '안 함'
    if not args.no_reset:
        cli = node.create_client(Trigger, '/limo/reset_odom')
        reset = '실패 (서비스 없음)'
        if cli.wait_for_service(timeout_sec=3.0):
            f = cli.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, f, timeout_sec=5.0)
            reset = '함' if f.result() is not None and f.result().success else '실패'
    print(f'[ar_ready] 준비 완료 ({time.monotonic() - t0:.1f} s, 휠·odom 초기화 {reset}). '
          f'출발: ros2 run ar_bringup go.py   정지: ros2 run ar_bringup stop.py', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
