# 객체 검출 하나. HybridNets multitask 검출 머리 (ar_lane_perception, 엔진 출력 det_boxes·det_scores)
#
# 박스는 인지 입력 영상 좌표 [px]: 카메라 1280x720 을 640x360 으로 줄인 것 (DetectionArray.image_width/height).
# score 는 그 클래스 확률 (sigmoid, 온도 보정 전). 학습 평가와 같은 후처리: 앵커마다 가장 높은 클래스, 문턱, 클래스별 NMS.

# class_id (Vision 레포 dataset classes.txt 순서, multitask-v2·v3 같음)
uint8 PEDESTRIAN = 0
uint8 SIGN_A = 1
uint8 SIGN_B = 2
uint8 BUMP = 3
uint8 SLOW = 4
uint8 PARKING = 5
uint8 TRAFFIC_LIGHT = 6      # 신호등 몸체
uint8 LIGHT_RED = 7          # 불빛 (몸체 박스 안에서 색 판정)
uint8 LIGHT_YELLOW = 8
uint8 LIGHT_GREEN = 9
uint8 LIMO = 10
uint8 CONE = 11

uint8 class_id
string class_name            # 사람이 읽는 이름 (로그·rviz용)
float32 score
float32 x1                   # 왼쪽 위
float32 y1
float32 x2                   # 오른쪽 아래
float32 y2
