# 따라갈 경로 하나. 미션 노드(/ar/plan/<이름>)·plan_switch(/ar/plan/path) → control(ar_lane_follower)
#
# 규칙: 미션 결과는 경로로 내고, 어느 경로를 따라갈지는 ar_plan_switch 가 고른다.
# 경로로 못 하는 동작만 /ar/control/stop, /ar/control/slow (std_msgs/Bool) 로 control 에 직접 보낸다.
#
# header.stamp    : 이 경로를 만든 순간 (영상·스캔 시각). control 이 그 시각 odom 으로 고정해 지연을 보정한다
# header.frame_id : "base_link"(기본, 그 시각의 차 기준: x 전방, y 왼쪽, 원점 = 뒷바퀴 축 중앙) 또는 "odom"
#   "odom" 경로 약속: control 은 위치(x, y)는 /odom, 방향(yaw)은 IMU 로 보정한 값으로 기록한다. odom 경로를 원본 /odom
#   방향으로 만들면 두 방향 차이만큼 경로가 돌아가 보인다. 그러니 될 수 있으면 base_link + 그 시각 stamp 로 내고,
#   odom 으로 낼 땐 control 과 같은 IMU 보정 방향으로 만든다 (ar_lane_follower ImuYaw 와 같은 방식).

# profile 값: control 이 어느 추종기·어떤 값으로 따라갈지
uint8 PROFILE_LANE = 0       # 차선 경로: 실차 튜닝된 차선 추종 (코너 래치·끊김 처리 포함)
uint8 PROFILE_MISSION = 1    # 미션 경로(라이다·odom 으로 만든 실제 기하): 공용 경로 추종 + profile_name 의 값

std_msgs/Header header
uint8 mission_id             # 이 경로를 낸 미션 번호 (MissionState 상수, 차선 = 0)
uint8 profile
string profile_name          # PROFILE_MISSION 일 때 control 설정 profiles.<이름> (예: "cones"). 차선이면 비움

float32[] x                  # 경로 점 [m]
float32[] y

float32 speed                # 이 경로의 속도 [m/s]. 0 이면 프로파일 기본값
bool stop_at_end             # true: 끝에서 감속·정지. false: 계속 갱신되는 경로 (끊기면 정지)

float32 conf                 # 신뢰도 0~1 (차선 경로는 LanePath.conf 그대로, 미션 경로는 보통 1)
uint8 source                 # 차선 경로의 LanePath.SOURCE_* (상태 표시용), 미션 경로는 0
float32 width                # 차선 경로의 추정 차로 폭 [m] (상태 표시용), 미션 경로는 0
