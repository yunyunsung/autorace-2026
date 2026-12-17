# 차로 중심 경로. ar_lane_planner → ar_lane_follower (/ar/lane/path)
#
# header.stamp    : 이 경로를 만든 카메라 영상의 시각 (DA 마스크 stamp 그대로)
# header.frame_id : "base_link" — 그 영상 시각의 차 기준. x 전방, y 왼쪽, 원점 = 뒷바퀴 축 중앙

# source 값: 경로를 무엇으로 만들었나
uint8 SOURCE_NONE = 0      # 경로 없음 (x, y 비어 있음)
uint8 SOURCE_DA = 3        # DA 띠 무게중심, 대부분 띠가 카메라 시야 안
uint8 SOURCE_DA_RING = 5   # 고리 폴백: 띠 점이 모자라 차 앞 고리 안 DA 무게중심으로 가는 직선
uint8 SOURCE_DA_EDGE = 6   # DA 띠 무게중심, 대부분 띠가 시야 경계에 닿음 (곡선 진입 등)

std_msgs/Header header
uint8 source
float32 conf               # 신뢰도 0~1. 띠 방식 = 유효 띠 수 / 띠 수, 고리 폴백 = conf_ring 설정값
float32 width              # 추정 차로 폭 [m]

# 경로 점 [m]. 전방 path_x_min ~ path_x_max 를 path_step 간격 (고리 폴백은 원점에서의 거리 기준)
float32[] x
float32[] y

# 경로를 만든 띠 점 [m] (화면 확인용). band_source 는 위 SOURCE_* 값
float32[] band_x
float32[] band_y
uint8[] band_source
