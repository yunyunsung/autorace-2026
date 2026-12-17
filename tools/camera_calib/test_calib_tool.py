#!/usr/bin/env python3
"""합성 영상으로 보정 도구를 시험한다. 정답을 알고 있으므로 복원 정확도를 직접 잰다."""
import math, os, subprocess, sys, tempfile
import cv2, numpy as np, yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_tool as ct
TOOL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "calib_tool.py")

# fma_bev test_camera_model.cpp 와 같은 값: 좌표 규칙이 C++ 코드와 일치하는지 확인
intr = dict(K=np.array([[400., 0, 319.5], [0, 400, 239.5], [0, 0, 1]]), D=np.zeros(5), width=640, height=480)
px, _ = ct.project_base([[2, 0, 0]], intr, ct.rotation_base_from_optical(0, 0, 0), np.zeros(3))
assert np.allclose(px, [[319.5, 239.5]], atol=1e-6), px
px, _ = ct.project_base([[0, 0, 0]], intr, ct.rotation_base_from_optical(0, 90, 0), np.array([0, 0, 1.34]))
assert np.allclose(px, [[319.5, 239.5]], atol=1e-6), "양의 pitch 는 하향"
for ang in [(0, 5, 0), (0, 60, 90), (0, 60, -90), (2, 33, 17), (-3, 12, -120)]:
    assert np.allclose(ct.angles_from_rotation(ct.rotation_base_from_optical(*ang)), ang, atol=1e-9), ang
print("좌표 규칙 통과")

W, H = 1280, 720
K0 = np.array([[905., 0, 648.], [0, 902., 330.], [0, 0, 1]])
D0 = np.array([0.08, -0.12, 0.0006, -0.0004, 0.03])
cols, rows, sq = 9, 6, 0.03

def render(rv, tv, rng):
    r, _ = cv2.Rodrigues(rv)
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    und = cv2.undistortPoints(np.stack([uu, vv], -1).reshape(-1, 1, 2).astype(np.float64), K0, D0).reshape(-1, 2)
    d = np.c_[und, np.ones(len(und))]
    n = r[:, 2]; s = (n @ tv) / (d @ n)
    p = (d * s[:, None] - tv) @ r
    i = np.floor(p[:, 0] / sq + 1); j = np.floor(p[:, 1] / sq + 1)
    inside = (i >= 0) & (i <= cols) & (j >= 0) & (j <= rows)
    m = (p[:, 0] > -2.5 * sq) & (p[:, 0] < (cols + 1.5) * sq) & (p[:, 1] > -2.5 * sq) & (p[:, 1] < (rows + 1.5) * sq)
    img = np.full(len(d), 90.0); img[m] = 240.0
    img[inside & ((i + j) % 2 == 0)] = 10.0
    img = cv2.GaussianBlur(img.reshape(H, W).astype(np.float32), (0, 0), 0.8) + rng.normal(0, 1.5, (H, W))
    return np.clip(img, 0, 255).astype(np.uint8)

tmp = tempfile.mkdtemp(prefix="calib_test_", dir=os.environ.get("CALIB_TMP"))
rng = np.random.default_rng(0)
imgdir = os.path.join(tmp, "imgs"); os.makedirs(imgdir)
for i in range(25):
    tv = np.array([rng.uniform(-.28, .1), rng.uniform(-.16, .03), rng.uniform(.42, .72)])
    rv = rng.uniform(-.45, .45, 3) * np.array([1, 1, .3])
    cv2.imwrite(f"{imgdir}/b{i:02d}.png", render(rv, tv, rng))
out = os.path.join(tmp, "front.yaml"); rep = os.path.join(tmp, "rep.json")
r = subprocess.run([sys.executable, TOOL, "intrinsic", "--images", imgdir, "--cols", str(cols), "--rows", str(rows), "--square", str(sq),
                    "--name", "front", "--out", out, "--report", rep], capture_output=True, text=True)
print(r.stdout, r.stderr[-400:]); assert r.returncode == 0
y = yaml.safe_load(open(out, encoding="utf8")); K = np.array(y["camera_matrix"]["data"]).reshape(3, 3); D = np.array(y["distortion_coefficients"]["data"])
assert y["distortion_model"] == "plumb_bob" and y["image_width"] == W and len(D) == 5 and K[2, 0] == 0 and K[2, 1] == 0 and K[2, 2] == 1
print(f"K 오차: fx {abs(K[0,0]-K0[0,0]):.2f}px fy {abs(K[1,1]-K0[1,1]):.2f}px cx {abs(K[0,2]-K0[0,2]):.2f}px cy {abs(K[1,2]-K0[1,2]):.2f}px")
assert abs(K[0, 0] - K0[0, 0]) < 9 and abs(K[1, 1] - K0[1, 1]) < 9 and abs(K[0, 2] - K0[0, 2]) < 6 and abs(K[1, 2] - K0[1, 2]) < 6
print("내부 보정 통과")

def ext_case(name, truth, ground_z, xy, noise, init):
    r_bo = ct.rotation_base_from_optical(truth["r"], truth["p"], truth["y"]); t = np.array([truth["x"], truth["yy"], ground_z + truth["h"]])
    i0 = dict(K=K0, D=D0, width=W, height=H)
    obj = np.c_[xy, np.full(len(xy), ground_z)]
    uv, qz = ct.project_base(obj, i0, r_bo, t); assert (qz > 0).all() and (uv[:, 0] > 0).all() and (uv[:, 0] < W).all() and (uv[:, 1] > 0).all() and (uv[:, 1] < H).all(), (name, uv)
    uv = uv + rng.normal(0, noise, uv.shape)
    (rms, r2, t2), _ = ct.solve_extrinsic(xy, uv, i0, ground_z, init)
    a = ct.angles_from_rotation(r2)
    print(f"{name}: 위치오차 {np.linalg.norm(t2-t)*100:.1f}cm 자세오차 {[round(v-w,2) for v,w in zip(a,(truth['r'],truth['p'],truth['y']))]}도 RMS {rms:.2f}px")
    assert np.linalg.norm(t2 - t) < 0.08 and max(abs(a[0]-truth["r"]), abs(a[1]-truth["p"]), abs(((a[2]-truth["y"]+180)%360)-180)) < 2.0, name

gx = lambda xs, ys: np.array([[x, y] for x in xs for y in ys], float)
ext_case("front", dict(x=.07, yy=0, h=1.26, r=0, p=5, y=0), -1.18, gx([3, 4.5, 7, 10], [-2, -.6, .6, 2]), .5, np.array([0, 5, 0]))
ext_case("left", dict(x=0, yy=.225, h=1.34, r=0, p=25, y=60), -1.18,
         np.array([[.6+1.0*c+.6*s, .225+1.732*c-.3*s] for c in (1.2, 1.8, 2.6) for s in (-.8, 0, .8)], float), .5, np.array([0, 25, 60]))
ext_case("limo", dict(x=.20, yy=0, h=.19, r=0, p=5, y=0), 0.0, gx([.8, 1.1, 1.6, 2.4], [-.3, 0, .3]), .4, np.array([0, 5, 0]))
print("외부 보정 통과")

# 명령줄 전체: CSV → extrinsic → yaml, bev
xy = gx([3, 4.5, 7, 10], [-2, -.6, .6, 2]); gz = -1.18
r_bo = ct.rotation_base_from_optical(0, 5, 0); t = np.array([.07, 0, gz + 1.26]); i0 = dict(K=K0, D=D0)
uv, _ = ct.project_base(np.c_[xy, np.full(len(xy), gz)], i0, r_bo, t)
pts = os.path.join(tmp, "p.csv"); ct.write_points(pts, [[*a, *b] for a, b in zip(xy, uv + rng.normal(0, .5, uv.shape))])
gray = os.path.join(tmp, "g.png"); cv2.imwrite(gray, np.full((H, W, 3), 120, np.uint8))
e = os.path.join(tmp, "e.yaml"); b = os.path.join(tmp, "b.png")
r = subprocess.run([sys.executable, TOOL, "extrinsic", "--intrinsic", out, "--points", pts, "--ground-z", str(gz), "--name", "front", "--image", gray, "--out", e, "--bev-out", b, "--x-range", "0", "12", "--y-range", "-5", "5", "--bev-res", "0.05", "--init-pitch", "5"], capture_output=True, text=True)
print(r.stdout[-700:], r.stderr[-300:]); assert r.returncode == 0
v = yaml.safe_load(open(e, encoding="utf8")); assert abs(v["pitch_deg"] - 5) < 2 and abs(v["height_above_ground"] - 1.26) < .1, v
assert cv2.imread(b) is not None and cv2.imread(b).shape[:2] == (240, 200)
# 거부 동작
ct.write_points(pts, [[3, 0, 100, 100]] * 3)
r = subprocess.run([sys.executable, TOOL, "extrinsic", "--intrinsic", out, "--points", pts, "--ground-z", "0"], capture_output=True, text=True); assert r.returncode != 0
print("명령줄과 거부 동작 통과\n전부 통과"); print(tmp)
