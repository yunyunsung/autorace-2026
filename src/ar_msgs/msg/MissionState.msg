# 미션 매니저가 20Hz로 계속 보내는 현재 미션 상태 (/ar/mission_state)

# 미션 번호 = 규정집 미션 번호
uint8 MISSION_NONE=0          # 미션 구간 밖 (일반 차선 주행)
uint8 MISSION_TRAFFIC_LIGHT=1
uint8 MISSION_FORK=2
uint8 MISSION_PEDESTRIAN=3
uint8 MISSION_PARKING=4
uint8 MISSION_BUMP=5
uint8 MISSION_SLOW_GUIDE=6
uint8 MISSION_THREE_LANE=7
uint8 MISSION_CONES=8

uint8 RUN_WAITING=0           # 출발 신호 전. 스위치는 정지 명령만 낸다
uint8 RUN_DRIVING=1
uint8 RUN_FINISHED=2          # 주차 완료. 정지 유지

std_msgs/Header header
uint8 run_state
uint8 mission_id              # 지금 구간 (0이면 구간 밖)
uint8 next_mission_id         # 다음 구간 (미리 인식을 켤 수 있게)
string mission_name           # 사람이 읽는 이름 (로그·rviz용)
uint8 seq_index               # 순서표 위치 0~7
float32 s                     # 출발선부터 코스 위 진행 거리 [m]
float32 s_in_mission          # 이번 구간 진입 후 거리 [m]
float32 t_in_mission          # 이번 구간 진입 후 시간 [s]
string last_transition        # 마지막 전환 이유: start_line / distance / manual / done / timeout / set / start
