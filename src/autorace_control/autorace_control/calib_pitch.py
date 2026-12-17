"""카메라 피치 자동 보정.

직선 구간 차로 가운데에 차를 (대략) 똑바로 세우고 실행한다. 세그 노드가 돌고 있어야 한다.
  ros2 run autorace_control calib_pitch --ros-args --params-file ~/autorace2026/src/ar_lane_planner/config/lane_planner.yaml
  결과 피치는 ar_bringup/config/vehicle.yaml 의 cam_pitch_deg_topic 에 넣는다 (모든 노드 공통, #28).

원리: 피치가 틀리면 BEV 에서 좌우 차선이 평행하지 않고(멀수록 벌어지거나 좁아짐) 폭이 x 에 따라 변한다.
      피치 후보 0~45° 를 훑어 '폭의 x 기울기'가 0 에 가장 가까운 값을 고른다.
      그 피치에서 잰 차로 폭과 lane_width 를 비교해 cam_height 보정값도 알려 준다(폭은 높이에 비례).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .geometry import BEV, mask_intrinsics, pinhole_ground_homography, runs_1d
from .params import BEV_CFG, DEFAULTS, NODE


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _img_to_bool(msg, thr):
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ("mono8", "8uc1"):
        return buf.reshape(h, step)[:, :w] > thr
    ch = 3 if enc in ("rgb8", "bgr8", "8uc3") else 4 if enc in ("rgba8", "bgra8") else None
    if ch is None:
        raise ValueError(f"지원하지 않는 마스크 encoding: {msg.encoding}")
    return buf.reshape(h, step)[:, :w * ch].reshape(h, w, ch)[..., :3].max(axis=2) > thr

N_FRAMES = 12


def lane_widths(bev, da, ll):
    """행별 (x, 좌우 ll 간격). 차는 차로 가운데 근처에 있다고 가정."""
    da_b = bev.warp(da.astype(np.uint8)) > 0
    ll_b = bev.warp(ll.astype(np.uint8)) > 0
    out = []
    for x in np.arange(0.30, 1.10, 0.05):
        r = bev.row_of(x)
        row = ll_b[max(r - 1, 0):r + 2].any(axis=0)
        ys = [bev.y_of((s + e - 1) / 2) for s, e in runs_1d(row)]
        cols = np.nonzero(da_b[r])[0]
        c0 = bev.y_of(cols.mean()) if len(cols) else 0.0
        left = [y for y in ys if y > c0]
        right = [y for y in ys if y < c0]
        if left and right:
            out.append((x, min(left) - max(right)))
    return out


def score(widths):
    if len(widths) < 5:
        return None, None
    a = np.array(widths)
    slope, _ = np.polyfit(a[:, 0], a[:, 1], 1)
    return abs(slope), float(np.median(a[:, 1]))


class Calib(Node):
    def __init__(self):
        super().__init__("calib_pitch")
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.P = {k: self.get_parameter(k).value for k in DEFAULTS}
        self.K = None
        self.pending = {}
        self.frames = []
        self.create_subscription(Image, self.P["da_topic"], lambda m: self._mask("da", m), qos_profile_sensor_data)
        self.create_subscription(Image, self.P["ll_topic"], lambda m: self._mask("ll", m), qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.P["camera_info_topic"], self._info, qos_profile_sensor_data)
        self.get_logger().info(f"마스크 {N_FRAMES} 프레임 수집 중... (직선 구간, 차로 가운데, 정지 상태)")

    def _info(self, m):
        if m.k[0] > 0:
            self.K = (m.k[0], m.k[4], m.k[2], m.k[5], m.width, m.height)

    def _mask(self, kind, m):
        self.pending[kind] = (_stamp(m), _img_to_bool(m, 127))
        if "da" in self.pending and "ll" in self.pending:
            (ta, a), (tl, l) = self.pending["da"], self.pending["ll"]
            if abs(ta - tl) < NODE["pair_slop"] and len(self.frames) < N_FRAMES:
                self.frames.append((a, l))
                self.pending = {}

    def done(self):
        return self.K is not None and len(self.frames) >= N_FRAMES

    def solve(self):
        P = self.P
        h_img, w_img = self.frames[0][0].shape
        fx, fy, cx, cy = mask_intrinsics(self.K, w_img, h_img)
        best = None
        for pitch in np.arange(0.0, 45.01, 0.25):
            Hm = pinhole_ground_homography(fx, fy, cx, cy, P["cam_x"], 0.0,
                                           P["cam_height"], math.radians(pitch))
            bev = BEV(Hm, BEV_CFG["x_min"], BEV_CFG["x_max"], BEV_CFG["y_half"], BEV_CFG["res"])
            sl, wd = [], []
            for da, ll in self.frames:
                s, w = score(lane_widths(bev, da, ll))
                if s is not None:
                    sl.append(s)
                    wd.append(w)
            if len(sl) >= N_FRAMES // 2:
                cand = (float(np.median(sl)), pitch, float(np.median(wd)))
                if best is None or cand[0] < best[0]:
                    best = cand
        return best


def main():
    rclpy.init()
    node = Calib()
    try:
        while rclpy.ok() and not node.done():
            rclpy.spin_once(node, timeout_sec=0.1)
        best = node.solve()
        P = node.P
        if best is None:
            print("\n[실패] 좌우 ll 선을 동시에 충분히 못 찾음. 직선 구간 가운데에 세웠는지, 세그 토픽이 맞는지 확인.")
        else:
            slope, pitch, width = best
            h_fix = P["cam_height"] * P["lane_width"] / width
            print("\n===== 피치 보정 결과 =====")
            print(f"cam_pitch_deg: {pitch:.2f}      (좌우 차선 평행도: 폭 기울기 {slope * 100:.1f} cm/m)")
            print(f"측정 차로폭  : {width:.3f} m    (cam_height={P['cam_height']} 기준)")
            print(f"lane_width {P['lane_width']} 가 맞다면 cam_height ≈ {h_fix:.3f} m 가 일관됨"
                  " (줄자 값과 3cm 이상 차이 나면 둘 다 다시 확인)")
            print("→ ar_bringup/config/vehicle.yaml 의 cam_pitch_deg_topic 을 위 값으로 바꾸고 노드를 다시 띄우세요.")
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
