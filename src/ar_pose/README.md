# ar_pose

2D 포즈(`Pose2D`: base_link ↔ world 변환)와 odom 링버퍼(`OdomBuffer`: 영상 시각의 포즈를 선형 보간). ROS 를 모르는 라이브러리, 토픽·파라미터 없음.
ar_lane_planner(직전 경로 예측을 차 이동만큼 보정)와 ar_lane_follower(지연 보상)가 함께 쓴다.

좌표: base_link x 전방, y 왼쪽, yaw CCW +, 원점 = 뒷바퀴 축 중앙. world = /odom.
