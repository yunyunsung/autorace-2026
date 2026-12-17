# 한 영상의 검출 전부. ar_lane_perception → 미션 노드 (/ar/perception/detections)
#
# header        : 입력 카메라 영상 header 그대로 (마스크와 같은 시각)
# image_width·height : 박스 좌표계 크기 [px] (640x360)
# detections    : 점수 내림차순

std_msgs/Header header
uint16 image_width
uint16 image_height
Detection[] detections
