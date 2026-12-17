#!/usr/bin/env python3
"""출발·정지·다음 미션을 신호로 받아 미션 매니저·cmd_switch 토픽으로 바로 낸다.

ros2 topic pub 은 ROS 환경 로드·발견에 1~3초 걸린다. 이 노드는 미리 떠 있어서 신호를 받는 즉시 발행한다.
  SIGUSR2  출발   /ar/estop false → /ar/start
  SIGUSR1  정지   /ar/estop true   (cmd_switch 가 다음 주기에 정지 명령. 재출발은 SIGUSR2)
  SIGHUP   다음   /ar/mission/manual_next  (차선 주행 중이면 다음 미션으로 진입, 미션 중이면 끝냄)
  SIGRTMIN+n (n=1..8)  미션 n 시작점에서 대기  /ar/mission/set n

  --mission N  단일 미션·차선만 런치용: 출발(SIGUSR2)마다 먼저 /ar/mission/set N 으로 그 미션 시작점에 세우고
               0.3 s 뒤 출발한다 (ar.bash go 가 RTMIN+N 뒤 0.3 s 쉬고 USR2 를 보내는 것과 같음). 없으면 그냥 출발

ros2 topic pub --once 로 보내면 노드가 많을 때 자주 사라진다 (실측: 실제 주행 노드를 다 띄우면 8번 중 5번).
  잠깐 떴다 꺼지는 발행기를 받는 쪽이 아직 못 알아본 사이에 보내고 꺼지기 때문 (-w 는 보내는 쪽 기준이라 못 막는다).
  이 노드는 처음부터 떠 있어 이미 연결돼 있다.

  pkill -USR2 -f 'python3 [^ ]*lib/ar_bringup/drive_signals.py'
"""
import argparse
import signal
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Bool, Empty, UInt8


def main():
    # 신호 처리기는 맨 먼저 단다. ROS 노드가 그래프에 보인 뒤 처리기를 달기 전에 SIGUSR2 가 오면 기본 동작으로
    # 프로세스가 죽었다 (exit -12: 출발 안 됨, 그래프에 이름이 남음). 일찍 온 신호는 쌓아 뒀다가 타이머가 처리한다
    pending = []   # 신호 처리기에서는 기록만, 발행은 타이머에서 (rclpy 호출을 신호 처리기 밖에서)
    signal.signal(signal.SIGUSR2, lambda *_: pending.append('go'))
    signal.signal(signal.SIGUSR1, lambda *_: pending.append('stop'))
    signal.signal(signal.SIGHUP, lambda *_: pending.append('next'))
    for n in range(1, 9):
        signal.signal(signal.SIGRTMIN + n, lambda *_, n=n: pending.append(n))
    parser = argparse.ArgumentParser()
    parser.add_argument('--mission', type=int, choices=range(1, 9), default=None)
    args, _ = parser.parse_known_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = rclpy.create_node('drive_signals')
    estop = node.create_publisher(Bool, '/ar/estop', 10)
    start = node.create_publisher(Empty, '/ar/start', 10)
    manual = node.create_publisher(Empty, '/ar/mission/manual_next', 10)
    mission_set = node.create_publisher(UInt8, '/ar/mission/set', 10)
    go_at = [None]  # --mission: set 을 보낸 뒤 출발할 시각

    wait_since = [None]

    def linked():
        """set·start 를 받는 쪽(미션 매니저)과 연결됐나. 막 뜬 직후엔 노드는 보여도 토픽 연결이 덜 돼 첫 메시지가 사라진다."""
        if mission_set.get_subscription_count() > 0 and start.get_subscription_count() > 0:
            wait_since[0] = None
            return True
        now = time.monotonic()
        if wait_since[0] is None:
            wait_since[0] = now
            node.get_logger().warn('미션 매니저와 연결 대기 중 (출발은 연결되면 바로)')
        if now - wait_since[0] > 3.0:   # 끝내 안 되면 그냥 보낸다 (전과 같음)
            wait_since[0] = None
            return True
        return False

    def tick():
        if go_at[0] is not None and time.monotonic() >= go_at[0]:
            go_at[0] = None
            estop.publish(Bool(data=False))
            start.publish(Empty())
            node.get_logger().info('go')
        while pending:
            if pending[0] == 'go' and args.mission is not None and not linked():
                return   # 미션 매니저와 아직 연결 전: 보내면 사라진다. 연결되면 (최대 3 s) 보낸다
            what = pending.pop(0)
            if what == 'go' and args.mission is not None:
                mission_set.publish(UInt8(data=args.mission))   # 그 미션 시작점에 세운 뒤
                go_at[0] = time.monotonic() + 0.3               # 0.3 s 뒤 출발 (위)
                what = f'set {args.mission} → go'
            elif what == 'go':
                estop.publish(Bool(data=False))
                start.publish(Empty())
            elif isinstance(what, int):
                mission_set.publish(UInt8(data=what))
                what = f'set {what}'
            elif what == 'stop':
                go_at[0] = None   # 출발 대기 중이던 것도 취소
                for _ in range(3):
                    estop.publish(Bool(data=True))
            else:
                manual.publish(Empty())
            node.get_logger().info(what)

    node.create_timer(0.01, tick)
    node.get_logger().info('drive_signals: go SIGUSR2, stop SIGUSR1, next SIGHUP'
                           + (f' (출발마다 미션 {args.mission} 시작점에서)' if args.mission else ''))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
