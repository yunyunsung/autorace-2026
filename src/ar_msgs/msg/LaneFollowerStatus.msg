# 차선 추종 상태. ar_lane_follower → /ar/lane_follower/status (5Hz)

# mode 값
uint8 MODE_STOP = 0        # 정지 상태 (출발 전)
uint8 MODE_WAIT = 1        # 주행 중이지만 경로를 아직 받지 못함
uint8 MODE_TRACK = 2       # 최신 경로를 따라감
uint8 MODE_HOLD = 3        # 경로가 stale_time 보다 오래됨: 직전 경로(odom 고정)로 계속
uint8 MODE_LOST = 4        # 경로가 hold_time 보다 오래됨: 정지
uint8 MODE_CORNER = 5      # 코너에서 인식이 끊김: 래치 최소 곡률로 저속 회전

std_msgs/Header header
bool enabled               # true = 주행, false = 정지
uint8 mode                 # 위 MODE_* 값
uint8 source               # 마지막 경로의 근거 (ar_msgs/LanePath SOURCE_* 값)
float32 conf               # 마지막 경로 신뢰도 0~1
float32 offset             # 마지막 경로의 0.3m 앞 횡위치 [m], 왼쪽 +
float32 width              # 추정 차로 폭 [m]
float32 speed              # 명령 속도 [m/s]
float32 steering_angle     # 명령 조향각 [rad], 왼쪽 +
float32 lookahead          # 전방주시 거리 Ld [m] (TRACK·HOLD 일 때, 아니면 0)
float32 target_x           # 전방주시점 [m] (base_link)
float32 target_y
bool latched               # 코너 래치 중
bool imu_yaw               # true = 자이로 적분 요 사용, false = odom 요
float32 path_fps           # 경로 수신 주기 [Hz]
float32 latency_ms         # 영상 시각 → 경로 수신 [ms]

# true = 미션 경로(PlanPath PROFILE_MISSION, ar_path_tracker 프로파일)를 따라가는 중, false = 차선 경로.
# true 동안 source·conf·offset·width·path_fps·latency_ms 는 마지막 차선 경로 값에 멈춰 있고,
# lookahead·target_x·target_y 는 0, latched 는 false, mode 는 추종기 상태를 옮긴 값이다 (TRACK·WAIT·LOST·STOP)
bool mission_path
