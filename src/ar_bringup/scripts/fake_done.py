#!/usr/bin/env python3
"""미션 완료 신호를 한 번 보낸다: /ar/mission/<이름>/done true.

ros2 run ar_bringup fake_done.py pedestrian
"""
import sys
import time

import rclpy
from std_msgs.msg import Bool


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)
    if len(args) < 2:
        print('사용법: fake_done.py <미션 이름>')
        return 1
    rclpy.init()
    node = rclpy.create_node('fake_done')
    pub = node.create_publisher(Bool, f'/ar/mission/{args[1]}/done', 10)
    time.sleep(0.5)  # 서로 찾을 때까지 대기
    pub.publish(Bool(data=True))
    time.sleep(0.2)
    node.get_logger().info(f'sent /ar/mission/{args[1]}/done true')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
