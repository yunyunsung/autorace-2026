"""파라미터 정의.

TUNABLE: YAML 로 바꾸는 값 (토픽 제외 6개). 나머지는 INTERNAL 상수 또는 TUNABLE 에서 자동 유도.

  재는 값 (줄자 / 보정 스크립트)
    cam_height    바닥→카메라 렌즈 높이 [m]
    cam_x         뒷바퀴 축 중앙→카메라 전방 거리 [m] (Ackermann 의 회전 기준점은 뒷바퀴 축)
    cam_pitch_deg 카메라가 아래로 숙인 각 → `ros2 run autorace_control calib_pitch` 결과를 넣는다
    lane_width    차로 폭 [m] (도면값 0.52 사용. 규정 0.55 와 다르며 bag 측정은 도면과 일치)
  주행 튜닝
    v_max         직선 최고 속도 [m/s] (규정 권고 0.3~0.4). 코너·인식 약화 시 속도는 이 값에 비례해 자동 결정
    lookahead     v_max 일 때 전방주시거리 [m]. 속도에 비례해 줄어든다(RPP). 크면 부드럽지만 코너 안쪽을 깎음
"""

TOPICS = {
    "da_topic": "/ar/lane/da_mask",
    "ll_topic": "/ar/lane/ll_mask",
    "odom_topic": "/odom",
    "camera_info_topic": "/camera/color/camera_info",
    "ack_cmd_topic": "/limo/ack_cmd",   # limo_base_ackerman.launch.py (/cmd_vel 경로는 조향이 절반, R0.82 에서 포화)
}

SWITCHES = {
    "autostart": False,     # false 면 /lane_follower/enable 로 출발
    "debug": False,         # BEV 디버그 영상 (경기 때는 끄기)
}

TUNABLE = {
    "cam_height": 0.19,       # 줄자 19cm (2026-11-04)
    "cam_x": 0.255,           # 2026-11-10 바닥 스티커 보정 (ar_lane_planner/config/lane_planner.yaml 과 같게)
    "cam_pitch_deg": 6.5,     # 2026-11-14 공장 내부값과 짝인 6.5 로 통일 (ar_lane_planner·ar_parking 과 같게. 옛 4.4 는 축퇴로 과소)
    "lane_width": 0.52,       # 도면값 (DXF 선 중심 간격 500+20). 규정 0.55 아님. bag 측정(높이 0.19 환산) 0.52 와 일치
    "v_max": 1.1,
    "lookahead": 0.52,        # v_max 일 때 전방주시 (0.4 × 1.3초)
    "k_gain": 3.1,            # 조향 이득: 곡률 κ = k_gain·2y/Ld². Ld_min 0.70 으로 올리며 1/Ld² 이득이 0.52 때의 55% 로
                              # 줄어 11-06 19:52 실차에서 경로가 오른쪽인데 덜 꺾음 → 2.0, 사용자 요청으로 2.2→2.7→2.2→2.7→2.9→3.1→3.2→3.3→3.1. 크면 좌우로 흔들림
    "steer_scale": 1.4,       # 차로 보내는 조향각 배율 (곡률·경로·래치 판단은 그대로, 마지막 각도만). 덜 꺾으면 ↑
}

DEFAULTS = {**TOPICS, **SWITCHES, **TUNABLE}

# ── 내부 상수 (보통 건드리지 않음) ──────────────────────────────────────────
NODE = {
    "rate": 20.0,           # 제어 주기 [Hz]
    "debug_rate": 5.0,
    "mask_thr": 127,
    "pair_slop": 0.001,     # da/ll stamp 는 원본 프레임과 같다. 프레임 간격(46ms)보다 크면 직전 프레임과 짝지어진다
    "use_odom": True,
    "imu_topic": "/imu",    # 자이로 z 적분 요 (코너 창·각도 종료의 방향 기준). 없으면 odom 요를 쓴다
    "imu_bias_sec": 2.0,    # 정지 중(출발 전) 이 시간 평균으로 자이로 바이어스 보정
}

ACK = {
    "wheelbase": 0.20,      # limo_base 드라이버 값 [m]
    "steer_max": 0.50,      # 드라이버 한계 0.42×1.215=0.51 rad (이론 R≈0.36m) 바로 안쪽
}

BEV_CFG = {"x_min": 0.10, "x_max": 1.40, "y_half": 0.70, "res": 0.01, "cam_y": 0.0}

LANE = {
    "width_alpha": 0.2,     # 차로 폭 추정 이동평균 비율
    "jump_max": 0.12, "conf_pred_min": 0.3,
    "conf_strong": 0.8,     # 이 이상이면 직전 프레임과 달라도 감점 안 함 (회복 막힘 방지)
    "conf_ring": 0.35,      # 띠 점이 모자랄 때 da 고리 폴백의 신뢰도 (conf_min 이상이면 경로로 씀)
    "ring_below": 0.2,      # 띠 방식 신뢰도가 이보다 낮을 때만 고리 폴백 (자주 쓰면 코너 안쪽을 깎음)
    "ring_r0": 0.40, "ring_dr": 0.35, "ring_min_area": 0.02,
    "ring_touch": 0.08,     # 고리 폴백 da 덩어리는 보이기 시작하는 거리 + 이 값 안까지 이어져야 함
}

CTL = {
    # Regulated Pure Pursuit (follower.py). 전방주시 L = v·lookahead_time, lookahead_time = lookahead / v_max
    "conf_min": 0.2,        # 이 신뢰도 이상 인식만 경로로 받음
    "stale_time": 0.35,     # 이보다 오래된 인식이면 hold 모드 [s]
    "hold_time": 0.8,       # 인식이 끊겨도 직전 경로로 가는 시간 [s], 이후 정지 (코너 안은 보조 2)
    # 코너 래치 (실차 성공 코너: 반경 약 0.6m, 0.21m/s)
    "k_on": 0.6, "on_ticks": 3,             # 경로 우회전 곡률(R≤1.67m)이 3틱 연속이면 래치
    "k_floor": 1.0 / 0.56,                  # 래치 중 반경 0.56m 보다 완만하게 돌지 않음
    "k_straight": 0.2, "off_ticks": 2,      # 풀림: 경로가 래치 최소 곡률보다 완만하게(또는 거의 직선·왼쪽) 2틱(0.1초) 이어지면.
                                            # 11-06: 예전(직선 5틱)은 늦게 풀려 인코스로 들어갔다가 경로로 튐
    "lost_turn_max": 100.0,                 # 코너에서 인식이 끊기면 최대 이만큼 저속 회전 [deg]
    # 실차 튜닝 (11-07, steer_scale 1.4·띠 무게중심·감속 없음): 속도별로 맞는 Ld 와 k_gain
    #   v_max 0.40 → Ld 0.80, k_gain 2.9 | 0.90 이상 → Ld 1.10, k_gain 3.1 | 1.10 → Ld 1.20, k_gain 3.1
    # 지금은 1.10 m/s 조합. 속도를 바꾸면 Ld_min 과 TUNABLE 의 k_gain 을 위 표대로 맞춘다
    "Ld_min": 1.20, "Ld_max": 1.35,
    "a_max": 0.6, "d_max": 1.5, "k_max": 2.6, "dk_max": 8.0,   # 2.0 은 11-06 실차 곡선3 과회전 후 좌측 복구가 21.8° 캡에 막혀 6초 걸림 → 2.6 복귀
}


def lane_params(P):
    return {**LANE, "W": P["lane_width"]}


def ctl_params(P):
    v = P["v_max"]
    return {
        **CTL,
        "v_max": v,
        "v_min": 0.5 * v,                        # 인식이 끊긴 코너에서 저속 회전 속도 (0.4 → 0.20)
        "lookahead_time": P["lookahead"] / v,    # v_max 에서 전방주시 = lookahead
        "k_gain": P["k_gain"],
    }
