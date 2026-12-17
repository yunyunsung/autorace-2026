#pragma once

#include <array>
#include <string>

namespace ar_ground_vision
{

// 카메라 모델: 내부 파라미터 + 장착값 (lane-control ar_lane_planner 와 같은 식).
// 구조체 기본값은 체커보드 교정 내부값(tools/camera_calib/result/limo.yaml, 2026-11-05, 재투영 0.384/0.443 px)과
// 그 짝 pitch(5.6°, cam_pitch_deg_yaml)다. 노드·재생은 camera_intrinsics_source(노드 기본 "topic" = camera_info
// 공장값)에 맞춰 내부값과 pitch 를 한 쌍으로 덮어쓴다 (pitch_for_source). 공장값은 cy 가 12.9 px 높아 짝 pitch 가 6.5°
// (ar_parking/config/parking.yaml 설명).
struct CameraModel
{
  double fx = 915.5676604376551, fy = 915.886717746674;
  double cx = 640.740180963267, cy = 304.9204190392459;
  // k1 k2 p1 p2 k3 (k4 k5 k6 = 0). 체커보드 교정값
  std::array<double, 8> d{{0.12412820056754428, -0.20032223539401411, -0.006012395226057269,
    -0.0029489188463282003, -0.005925371395923599, 0.0, 0.0, 0.0}};
  int width = 1280, height = 720;
  double cam_x = 0.255;          // 뒷축 중앙 → 카메라 전방 [m]
  double cam_y = 0.0;            // 왼쪽 + [m]
  double cam_h = 0.19;           // 바닥 → 렌즈 [m]
  double pitch_deg = 5.6;        // 아래로 숙인 각. 체커보드 내부값과 짝 (옛 4.4 는 축퇴로 과소, 작업 14·15)
};

// 내부값 출처에 맞는 pitch 를 고른다 (cy↔pitch 축퇴라 한 쌍으로 관리). 노드·재생이 같이 쓴다.
inline double pitch_for_source(const std::string & source, double pitch_topic, double pitch_yaml)
{
  return source == "yaml" ? pitch_yaml : pitch_topic;
}

// 바닥점 (base_link x 앞, y 왼쪽) → 픽셀. 카메라 뒤이거나 화면 밖이면 false
bool project_ground(const CameraModel & cam, double x, double y, double & u, double & v);

}  // namespace ar_ground_vision
