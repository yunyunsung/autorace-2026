#!/usr/bin/env python3
"""ar_lane_follower 테스트 기준값 생성. 옛 Python 제어기(autorace_control/follower.py)를 정답으로 쓴다.

시나리오마다 20Hz 로 경로를 넣고 매 틱 명령(v, ω, 모드)을 reference_cases.hpp 로 남긴다.
  python3 ar_lane_follower/test/make_fixtures.py
"""
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "autorace_control"))
from autorace_control.follower import LaneFollower  # noqa: E402
from autorace_control.geometry import Pose2D  # noqa: E402

c = yaml.safe_load(open(os.path.join(HERE, "..", "config", "lane_follower.yaml")))["/**"]["ros__parameters"]
P = {k: c[k] for k in ("conf_min", "stale_time", "hold_time", "k_on", "on_ticks", "k_straight", "off_ticks",
                       "lost_turn_max", "Ld_min", "Ld_max", "a_max", "d_max", "k_max", "dk_max", "v_max", "k_gain")}
P["k_floor"] = 1.0 / c["latch_radius"]
P["v_min"] = c["v_min_ratio"] * c["v_max"]
P["lookahead_time"] = c["lookahead"] / c["v_max"]
DT = 1.0 / c["rate"]
XS = np.arange(0.05, 1.30 + 1e-9, 0.05)
MODES = {"wait": 1, "track": 2, "hold": 3, "lost": 4, "corner": 5}


def path_of(f):
    return np.stack([XS, f(XS)], axis=1)


def scenario(ticks, path_at, pose_at=None):
    """path_at(i) → (경로 점, conf) 또는 None(이번 틱에 새 경로 없음). pose_at(i) → Pose2D (지금 포즈, 영상 포즈 동일)."""
    fol = LaneFollower(P)
    rows, inputs = [], []
    for i in range(ticks):
        t = i * DT
        pose = pose_at(i) if pose_at else None
        p = path_at(i)
        if p is not None:
            pts, conf = p
            lane = SimpleNamespace(conf=conf, pose_img=pose, sample=lambda pts=pts: pts)
            fol.update_lane(lane, t)
        (v, w), info = fol.step(t, pose, None, 20.0, DT)
        rows.append((v, w, MODES[fol.mode], int(fol.latched)))
        inputs.append((p, pose))
    return rows, inputs


straight = path_of(lambda x: 0 * x)
right = path_of(lambda x: -0.6 * x * x)
left_off = path_of(lambda x: 0.10 + 0 * x)
CASES = {
    # 직선: 가속만
    "straight": scenario(40, lambda i: (straight, 1.0)),
    # 왼쪽으로 치우친 경로: 왼쪽 조향
    "left_offset": scenario(30, lambda i: (left_off, 1.0)),
    # 우회전 경로 → 래치 걸림 → 직선 경로 → 래치 풀림
    "right_latch": scenario(60, lambda i: (right, 1.0) if i < 30 else (straight, 1.0)),
    # 우회전 중 인식 끊김 → 코너 저속 회전 → 한도 넘으면 정지
    "lost_corner": scenario(200, lambda i: (right, 1.0) if i < 20 else None),
    # 직선 중 인식 끊김 → HOLD → LOST 정지
    "lost_straight": scenario(60, lambda i: (straight, 1.0) if i < 20 else None),
    # 신뢰도 낮은 경로는 받지 않음
    "low_conf": scenario(10, lambda i: (right, 0.1)),
    # odom 지연 보상: 첫 경로를 world 에 고정한 채 차가 0.5m/s 로 앞·왼쪽으로 움직인다
    "odom": scenario(40, lambda i: (left_off, 1.0) if i == 0 else None,
                     lambda i: Pose2D(0.5 * i * DT, 0.02 * i * DT, 0.1 * i * DT)),
}

out = ["// make_fixtures.py 가 만든 파일. 직접 고치지 않는다.", "#pragma once", "#include <vector>", "",
       "// 틱마다: 입력 경로(없으면 has_path=false), 포즈, 기대 출력", "struct RefTick { bool has_path; int path_id; double conf;",
       "  bool has_pose; double px, py, pyaw; double v, w; int mode; int latched; };",
       "struct RefCase { const char* name; std::vector<RefTick> ticks; };", "",
       "static const std::vector<double> kRefPathX = {" + ", ".join(f"{x:.2f}" for x in XS) + "};",
       "// path_id: 0 straight y=0, 1 right y=-0.6x², 2 left_off y=0.10", "",
       "static const std::vector<RefCase> kRefCases = {"]
ids = {id(straight): 0, id(right): 1, id(left_off): 2}
for name, (rows, inputs) in CASES.items():
    ticks = []
    for (v, w, mode, lat), (p, pose) in zip(rows, inputs):
        pid, conf = (ids[id(p[0])], p[1]) if p is not None else (-1, 0.0)
        pz = (1, pose.x, pose.y, pose.yaw) if pose is not None else (0, 0.0, 0.0, 0.0)
        ticks.append(f"    {{{'true' if p is not None else 'false'}, {pid}, {conf}, {'true' if pz[0] else 'false'}, "
                     f"{pz[1]:.12f}, {pz[2]:.12f}, {pz[3]:.12f}, {v:.12f}, {w:.12f}, {mode}, {lat}}}")
    out.append(f'  {{"{name}", {{\n' + ",\n".join(ticks) + "}},")
    last = rows[-1]
    modes = sorted(set(r[2] for r in rows))
    print(f"{name}: {len(rows)} 틱, 마지막 v={last[0]:.3f} w={last[1]:+.3f}, 모드 {modes}, 래치 {max(r[3] for r in rows)}")
out.append("};")
open(os.path.join(HERE, "reference_cases.hpp"), "w").write("\n".join(out) + "\n")
