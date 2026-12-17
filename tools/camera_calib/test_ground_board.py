#!/usr/bin/env python3
"""바닥 보드 시험: LIMO 실제 값으로 영상을 합성해 검출 한계와 복원 정확도를 잰다."""
import math, os, sys
import cv2, numpy as np, yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_tool as ct
y = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "result/limo.yaml"), encoding="utf8"))
intr = dict(K=np.array(y["camera_matrix"]["data"]).reshape(3, 3), D=np.array(y["distortion_coefficients"]["data"]))
W, H = 1280, 720; R = ct.rotation_base_from_optical(0, 5, 0); T = np.array([0.244, 0, 0.19]); SQ = 0.04; NU, NV = 12, 8   # 긴 변 가로
R0 = ct.rotation_base_from_optical(0, 7, 0); T0 = np.array([0.22, 0, 0.20])   # 펴는 데 쓰는 대략값: 일부러 조금 틀리게
rng = np.random.default_rng(1)
uu, vv = np.meshgrid(np.arange(W), np.arange(H))
G = ct.pixel_to_ground(np.stack([uu, vv], -1).reshape(-1, 2).astype(np.float64), intr, R, T, 0.0)[:, :2]
und = cv2.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2).astype(np.float64), intr["K"], intr["D"]).reshape(-1, 2)
up = (np.c_[und, np.ones(len(und))] @ R.T)[:, 2] >= 0
def render(left, yaw):
    u = np.array([math.sin(yaw) * 1.0, -math.cos(yaw)]); v = np.array([-u[1], u[0]])
    d = G - left; a = d @ u / SQ; b = d @ v / SQ
    i, j = np.floor(a + 1), np.floor(b + 1)
    img = np.full(len(G), 70.0)
    img[(a > -2) & (a < NU + 2) & (b > -2) & (b < NV + 2)] = 235.0
    img[(i >= 0) & (i <= NU + 1) & (j >= 0) & (j <= NV + 1) & ((i + j) % 2 == 0)] = 15.0
    img[up] = 150.0
    # 간단한 초점 흐림과 잡음
    return np.clip(cv2.GaussianBlur(img.reshape(H, W).astype(np.float32), (0, 0), 0.9) + rng.normal(0, 1.5, (H, W)), 0, 255).astype(np.uint8), u
print("가까운 변 x | 뒤쪽 변 x | 보드 검출")
res = {}
for x0 in (.55, .60, .70, .80, .90, 1.0, 1.1, 1.2, 1.4, 1.6, 1.8):
    left = np.array([x0, NU * SQ / 2])
    img, u = render(left, 0.0)
    c = ct.find_board_on_ground(img, 13, 9, intr, R0, T0); res[x0] = c is not None
    err = ""
    if c is not None:
        g = np.array(sorted(c.tolist(), key=lambda q: q[1]))
        w = ct.pixel_to_ground(c, intr, R, T, 0.0)[:, :2]; a = (w - left) / SQ
        err = f" 교차점 오차 {np.abs((a - np.round(a)) * SQ).max() * 1000:.1f}mm"
    print(f"  {x0:.2f} | {x0 + NV * SQ:.2f} | {'검출' + err if c is not None else '실패'}")
    if abs(x0 - .7) < 1e-6: cv2.imwrite(os.environ.get("OUT", "/tmp") + "/ground_sim.png", img)
# 복원: 보드 2위치 + 먼 십자 조합과 보드만
def solve(places, far):
    rows = []
    for x0, y0, yaw in places:
        left = np.array([x0, y0]); img, u = render(left, yaw); right = left + u * NU * SQ
        r, err = ct.ground_board_points(img, 13, 9, left + rng.normal(0, .003, 2), right + rng.normal(0, .003, 2), SQ, intr, R0, T0); assert not err, err
        rows += r
    if far:
        xy = np.array(far); px, _ = ct.project_base(np.c_[xy, np.zeros(len(xy))], intr, R, T)
        rows += [[*(a + rng.normal(0, .005, 2)), *(b + rng.normal(0, .7, 2))] for a, b in zip(xy, px)]
    a = np.array(rows); (rms, r2, t2), _ = ct.solve_extrinsic(a[:, :2], a[:, 2:], intr, 0.0, np.array([0, 5, 0]))
    ang = ct.angles_from_rotation(r2)
    return rms, t2, ang, len(a)
for name, places, far in (("보드 1위치", [(.7, .24, 0)], []), ("보드 2위치(비스듬)", [(.65, .24, 0), (.85, .30, .35)], []), ("보드 1위치 + 먼 십자 4개", [(.7, .24, 0)], [[1.6, .35], [1.6, -.35], [2.1, .45], [2.1, -.45]])):
    E = []
    for _ in range(4):
        rms, t2, ang, n = solve(places, far); E.append((t2[0], t2[2], ang[1], ang[2]))
    E = np.array(E)
    print(f"{name}: 점 {n}개 x {E[:,0].mean():.3f}±{E[:,0].std()*100:.1f}cm(정답 .244) 높이 {E[:,1].mean():.3f}±{E[:,1].std()*100:.1f}cm(정답 .190) pitch {E[:,2].mean():.2f}±{E[:,2].std():.2f}°(정답 5) yaw {E[:,3].mean():+.2f}±{E[:,3].std():.2f}°")
