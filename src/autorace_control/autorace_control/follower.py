"""차선 추종 제어기 (ROS 의존 없음): Pure Pursuit (속도 비례 전방주시) + 코너 래치.

경로 → 전방주시점(L = 현재 속도·lookahead_time, [Ld_min, Ld_max]) → 곡률 κ = 2y/L² → ω = v·κ
속도: v_max 그대로 (곡률 감속·신뢰도 감속 없음, 11-07 삭제).

코너 래치: 저피치 카메라는 R0.6 코너에서 차로가 시야 밖으로 빠져 늘려 그린 경로의 곡률이 작게 나온다.
  - 경로 우회전 곡률이 on_ticks 연속 k_on 이상이면 래치: 곡률을 k_floor 이상(우회전)으로 유지.
  - 경로 곡률이 off_ticks 연속 k_straight 미만(직선·왼쪽)이면 해제. 요(yaw)는 쓰지 않는다.
  - 코너에서(래치 중이거나 직전이 우회전) 인식이 끊기면 정지하지 않고 k_floor 로 lost_turn_max 까지 저속 회전.
인식 끊김(직선): hold_time 동안 직전 경로(odom 고정)를 따라가고, 그 뒤 정지.
출력 제한: 가속 a_max, 감속 d_max, 곡률 |κ| ≤ k_max, 곡률 변화율 dk_max. 출력 ω = v·κ 라 가감속 중에도 곡률이 유지된다.

비교 실험(2026-11-05, 도면 시뮬): 인식(lane.py)은 그대로 두고 이 제어기로 교체한 '1안'.
"""
import math

import numpy as np


class LaneFollower:
    def __init__(self, p):
        self.p = p
        self.last = None             # (경로 점열, world 고정 여부)
        self.last_t = None
        self.v_prev = 0.0
        self.k_prev = 0.0
        self.w_prev = 0.0            # 노드가 enable 때 v_prev, w_prev 를 0 으로 되돌린다
        self.mode = "wait"
        self.conf_now = 1.0
        self.k_last = 0.0            # 마지막으로 인식이 있을 때 낸 곡률
        self.on_cnt = 0
        self.off_cnt = 0
        self.latched = False
        self.lost_turn = 0.0         # 코너에서 인식이 끊긴 뒤 명령으로 돈 각도 [deg]

    def update_lane(self, lane, t):
        """새 인식 결과 반영."""
        self.conf_now = lane.conf
        if lane.conf >= self.p["conf_min"]:
            path = lane.sample()
            if lane.pose_img is not None:
                path = lane.pose_img.pts_to_world(path)
            self.last = (path, lane.pose_img is not None)
            self.last_t = t

    def step(self, t, pose, lane, fps, dt):
        """반환 ((v, ω), info)"""
        p = self.p
        if self.v_prev == 0.0 and self.w_prev == 0.0:
            self.k_prev = 0.0                       # 노드가 enable 로 초기화했을 때
        if self.last is None:
            self.mode = "wait"
            return self._out(0.0, 0.0, dt), {}
        age = t - self.last_t
        path, world = self.last
        pb = pose.pts_to_base(path) if (world and pose is not None) else path
        pb = pb[pb[:, 0] > 0.05]

        if age > p["hold_time"] and (self.latched or self.k_last <= -p["k_on"]):
            # 코너에서 인식이 끊김 → 정지하지 않고 최소 곡률로 저속 회전
            self.latched = True
            if self.lost_turn < p["lost_turn_max"]:
                self.mode = "corner"
                self.lost_turn += math.degrees(abs(self.w_prev)) * dt
                return self._out(p["v_min"], -p["k_floor"], dt), {}
            self.latched, self.on_cnt, self.k_last = False, 0, 0.0
        else:
            self.lost_turn = 0.0
        if age > p["hold_time"] or len(pb) == 0:
            self.mode = "lost"
            return self._out(0.0, 0.0, dt), {}

        self.mode = "track" if age <= p["stale_time"] else "hold"
        v = p["v_max"]
        # 속도 비례 전방주시 (Nav2 RPP use_velocity_scaled_lookahead_dist): 현재 속도(직전 명령) × lookahead_time
        Ld = min(max(self.v_prev * p["lookahead_time"], p["Ld_min"]), p["Ld_max"])
        d = np.hypot(pb[:, 0], pb[:, 1])
        i = int(np.argmax(d >= Ld)) if (d >= Ld).any() else len(pb) - 1
        x, y = pb[i]
        k_path = 2.0 * y / max(x * x + y * y, 1e-4)       # 순수 추종 곡률 (경로가 실제로 휜 정도)
        k = p["k_gain"] * k_path                           # 조향 명령 곡률 = 이득 × 경로 곡률
        k = self._latch(k_path, k)                          # 코너 래치
        if self.mode == "track":
            self.k_last = k_path
        return self._out(v, k, dt), {"kappa": k, "Ld": Ld, "target": (float(x), float(y)), "path": pb}

    def _latch(self, k_path, k):
        """걸림은 경로 곡률 k_path 로(k_gain 과 무관), 래치 중이면 명령 곡률 k 에 최소 곡률을 건다.
        풀림: 명령 곡률이 최소 곡률보다 완만하거나 경로가 거의 직선이면 off_ticks 연속."""
        p = self.p
        if not self.latched:
            self.on_cnt = self.on_cnt + 1 if k_path <= -p["k_on"] else 0
            if self.on_cnt >= p["on_ticks"]:
                self.latched, self.off_cnt = True, 0
        else:
            # 경로가 래치 최소 곡률보다 덜 꺾으라고 하면(인코스로 들어옴, 코너 끝) 바로 푼다
            gentler = k > -p["k_floor"] or k_path > -p["k_straight"]
            self.off_cnt = self.off_cnt + 1 if gentler else 0
            if self.off_cnt >= p["off_ticks"]:
                self.latched, self.on_cnt = False, 0
        return min(k, -p["k_floor"]) if self.latched else k

    def _out(self, v, k, dt):
        p = self.p
        dv = (p["a_max"] if v > self.v_prev else p["d_max"]) * dt
        v = min(max(v, self.v_prev - dv), self.v_prev + dv)
        k = min(max(k, -p["k_max"]), p["k_max"])
        dk = p["dk_max"] * dt
        k = min(max(k, self.k_prev - dk), self.k_prev + dk)
        self.v_prev, self.k_prev = v, k
        self.w_prev = v * k
        return v, v * k
