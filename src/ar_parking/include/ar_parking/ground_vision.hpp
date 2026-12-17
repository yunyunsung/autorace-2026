#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "ar_ground_vision/camera.hpp"
#include "ar_parking/parking_map.hpp"

namespace ar_parking
{

// 카메라 모델·바닥 투영은 공용 패키지 ar_ground_vision 으로 옮겼다 (M3·M1 정지선도 같이 씀).
// 이 패키지 코드는 ar_parking:: 이름 그대로 쓴다.
using ar_ground_vision::CameraModel;
using ar_ground_vision::pitch_for_source;
using ar_ground_vision::project_ground;

struct VisionParams
{
  // BEV 격자 (base_link)
  double x_min = 0.55, x_max = 1.60, y_half = 0.60, res = 0.01;
  // 테이프 판정 (색 무관: 검은 매트 위 밝은 테이프). 밝기 L = max(r,g,b)
  //   행(거리)마다 바닥 밝기 L_floor = 그 행 유효 칸의 floor_percentile 분위
  //   테이프: L >= max(tape_abs_min, tape_ratio · L_floor)
  // 대회장 조명이 파랑·노랑·빨강으로 바뀌어도 바닥 대비 밝기비는 유지되므로 RGB 절대값을 쓰지 않는다.
  double tape_ratio = 1.5;       // 바닥 밝기의 몇 배 이상이면 테이프
  double tape_abs_min = 60.0;    // 절대 밝기 하한 (아주 어두운 바닥에서 잡음 배제)
  double floor_percentile = 30.0;  // 행 바닥 밝기 분위 [%]
  // 가로선 (시작선) 판정
  double line_x_min = 0.60, line_x_max = 1.10;   // 가까운 거리에서만 (먼 거리는 피치 변화로 오차 큼).
                                                 // 0.62→0.60: 새 pitch 6.5 에서 영상 아래끝 ~0.58 m 라 near 재확정(0.72 안)용으로 조금 낮춤 (작업 16)
  double line_center_half = 0.18;  // 차 중앙 ±이 폭의 테이프 비율
  double line_fill = 0.6;
  double line_max_thick = 0.09;
  // 시작선다움 판정 (작업 19: 옆 치우침에 강인하게). 작업 5 의 'ymin≤−0.20 && ymax≥+0.20' 은 차가 옆으로
  // 치우치면(띠가 비대칭 −0.28~+0.20) 한쪽이 경계라 떨어져 시작선을 못 잡았다(대회 현수막 트랙 실패).
  // 대신 ① 총 span ≥ start_span_min, ② 띠가 차 중앙(±start_center_half)을 덮음, ③ 중앙 띠 채움률 ≥ start_fill_min.
  //   칸 세로선(한쪽 y 범위)·부분 띠·노란 옆선은 중앙 미포함·span 부족으로 걸러진다.
  double start_span_min = 0.33;     // 띠 ymax−ymin 가 이 이상 [m] (옆 치우침 ±0.15 에서도 fit 창 ±0.24 안에 ~0.34 보임)
  double start_center_half = 0.05;  // 차 중앙 ±이 안에 테이프 점이 있어야 (회랑 가로지름) [m]
  double start_fill_min = 0.6;      // 중앙 띠(±line_center_half) 테이프 채움률 하한
  double lane_width = 0.52;      // 노란 차선 안쪽 가장자리 폭 정규화
  double clear_before_max = 0.05;  // 가로선 바로 앞(차 쪽) 중앙 띠 테이프 비율이 이보다 작아야 "앞이 비어 있음"
  int point_stride = 2;          // 정합용 테이프 점을 격자 몇 칸마다 하나씩
};

// 시작선다움 판정 (작업 19): 띠의 총 span·중앙포함·중앙채움으로. process() 와 테스트가 같이 쓴다.
inline bool is_start_line_band(double span, bool has_center, double center_fill, const VisionParams & p)
{
  return span >= p.start_span_min && has_center && center_fill >= p.start_fill_min;
}

enum class PixelOrder { kRGB, kBGR };

// 영상 한 장에서 얻은 것 (모두 base_link, 영상 시각 기준)
struct VisionObs
{
  double stamp = 0.0;
  bool has_line = false;     // 차 앞을 가로지르는 흰 선
  double line_x_near = 0.0;  // 뒷축 → 선 가까운 가장자리 [m]
  double line_alpha = 0.0;   // 선에 수직인 방향 대비 차 방향 (반시계 +) [rad]
  bool line_clear_before = false;  // 선 바로 앞(차 쪽) 바닥이 비어 있음. 주차 구역 시작선은 true,
                                   // 횡단보도 선은 줄무늬·글자가 앞에 있어 false
  bool has_offset = false;   // 양쪽 노란 차선이 보임
  double offset = 0.0;       // 차가 차로 중앙보다 왼쪽(+) [m]
  std::vector<Point2> white;  // 흰 바닥점 (정합용)
};

// camera_info 가 오면 한 번 만들고, 영상마다 process. ROS·OpenCV 없음
class GroundVision
{
public:
  GroundVision(const CameraModel & cam, const VisionParams & p);
  // data: 8비트 3채널, step: 한 줄 바이트 수
  VisionObs process(const uint8_t * data, int width, int height, int step, PixelOrder order,
    double stamp) const;
  // HybridNets 마스크로 테이프를 정한다 (밝기 문턱 대신). ll = 차선 채널, sl = 흰 가로선 채널 (mono8, 0 이 아니면 선).
  // 둘 다 width x height, 한 줄 step 바이트. 카메라 영상을 그대로 줄인 것이라 가로세로비가 같아야 한다.
  // 테이프 = ll | sl 이고, 시작선 판정·옆 위치·정합 점은 process() 와 같다. sl 이 nullptr 이면 ll 만 쓴다.
  VisionObs process_masks(const uint8_t * ll, const uint8_t * sl, int width, int height, int step,
    double stamp) const;
  const VisionParams & params() const {return p_;}
  int nx() const {return nx_;}
  int ny() const {return ny_;}

private:
  double gx(int i) const {return p_.x_min + i * p_.res;}
  double gy(int j) const {return p_.y_half - j * p_.res;}   // j=0 이 왼쪽 끝
  // BEV 칸별 유효(화면 안)·테이프 판정으로 시작선·옆 위치·정합 점을 만든다 (process·process_masks 공통)
  VisionObs observe(const std::vector<uint8_t> & valid, const std::vector<uint8_t> & tape, double stamp) const;

  CameraModel cam_;
  VisionParams p_;
  int nx_, ny_;
  std::vector<int> u_, v_;   // 격자 → 픽셀 (화면 밖 −1)
};

}  // namespace ar_parking
