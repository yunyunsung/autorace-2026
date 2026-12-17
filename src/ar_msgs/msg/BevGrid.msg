# DA 마스크를 바닥 조감도로 펴는 변환 (화면 확인용). ar_lane_planner → /ar/lane/bev
# 카메라·설정이 바뀔 때만 보낸다 (transient local: 나중에 구독해도 마지막 값을 받는다)

std_msgs/Header header
uint16 mask_width          # 이 변환이 기준으로 삼는 마스크 크기 [px]
uint16 mask_height
float64[9] ground_h        # 마스크 픽셀 (u, v, 1) → 바닥 base_link (x, y, 1) 호모그래피, 행 우선
float64[9] grid_m          # 마스크 픽셀 → BEV 격자 칸 (col, row, 1), 행 우선. cv::warpPerspective 에 그대로 쓴다
uint16 rows                # 격자 크기. row 0 = x_max(먼 쪽), col 0 = +y_half(왼쪽)
uint16 cols
float32 x_min              # 격자 범위 [m]
float32 x_max
float32 y_half
float32 res                # 한 칸 [m]
