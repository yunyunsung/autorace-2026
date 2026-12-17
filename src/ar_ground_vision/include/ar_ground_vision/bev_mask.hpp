#pragma once

#include <cstdint>
#include <vector>

#include "ar_ground_vision/camera.hpp"

namespace ar_ground_vision
{

// 바닥 격자 (base_link: x 앞, y 왼쪽, 뒷축 중앙 원점)
struct BevParams
{
  double x_min = 0.50, x_max = 1.60;   // 카메라가 보는 가장 가까운 바닥은 뒷축 앞 약 0.58 m (pitch 6.5)
  double y_half = 0.30;
  double res = 0.01;
};

// 차 앞을 가로지르는 흰 띠 판정
struct BandParams
{
  double center_half = 0.18;  // 차 중앙 ±이 폭(칸)으로 판정
  double min_valid = 0.8;     // 중앙 폭 중 화면 안 칸 비율이 이 이상인 행만 본다
  double fill = 0.6;          // 화면 안 칸 중 켜진 비율이 이 이상이면 가로선 행 (줄무늬 4개는 약 0.5 라 걸러짐)
  double max_thick = 0.12;    // 이보다 두꺼운 띠는 버림 (글자·마름모 덩어리)
};

// 비스듬한 흰 띠 (커브 직후 시작선: 차가 기운 채 다가가 선이 차 앞 오른쪽에 비스듬히 보인다, 11-15 bag).
// 켜진 칸을 이어 붙인 덩어리마다 주축을 구해, 가늘고 길며 가로에 가까운 덩어리를 선으로 보고
// 차 중심선(y = 0)과 만나는 곳까지 늘여 위치를 낸다. find_bands(가운데 가로 띠)가 놓친 선만 더하는 용도
struct ObliqueParams
{
  double min_len = 0.20;        // 보이는 선 길이 하한 [m]
  double min_thick = 0.03;      // 두께 하한 [m] (가는 잡티)
  double max_thick = 0.12;      // 두께 상한 [m] (글자·마름모 덩어리)
  double max_angle_deg = 50.0;  // 가로(y 축)에서 기운 각 상한. 넘으면 차선 방향 선으로 보고 버림
  double max_extrap = 0.25;     // 보이는 선 중심에서 y = 0 까지 늘이는 x 거리 상한 [m] (멀리 늘이면 위치가 틀어진다)
  int min_cells = 8;            // 덩어리 칸 수 하한
};

struct Band
{
  double x_near = 0.0;   // 뒷축 → 띠 가까운 가장자리 [m]
  double x_far = 0.0;    // 뒷축 → 띠 먼 가장자리 [m]
  double fill = 0.0;     // 띠 행들의 중앙 폭 채움률
  bool clipped = false;  // 가까운 가장자리가 화면 아래끝에 걸림 (x_near 를 믿을 수 없음)
  double angle = 0.0;    // 선에 수직인 방향(차로 축)이 차 앞 방향에서 기운 각 [rad], 왼쪽 + (find_oblique_bands 만)
  double length = 0.0;   // 보이는 선 길이 [m] (find_oblique_bands 만)
  double cx = 0.0, cy = 0.0;   // 보이는 선 덩어리의 가운데 점 (base_link) [m] (find_oblique_bands 만)
  // 보이는 선의 두 끝점 (base_link) 과 그 끝이 화면·격자 가장자리에 걸려 잘렸는지 (find_oblique_bands 만)
  double e1x = 0.0, e1y = 0.0, e2x = 0.0, e2y = 0.0;
  bool e1_clip = true, e2_clip = true;
};

// 마스크(카메라 영상을 그대로 줄인 mono8)를 바닥 격자로 펴고 가로 띠를 찾는다. ROS 없음.
// camera_info 가 오면 한 번 만든다 (격자 → 원 영상 픽셀 표).
class BevMask
{
public:
  BevMask(const CameraModel & cam, const BevParams & p);

  // mask: w x h, 한 줄 step 바이트, 0 이 아니면 켜짐. 가로세로비가 카메라와 다르면 false.
  // valid[i*ny+j] = 화면 안, on[i*ny+j] = 켜짐 (i: x 행, j: y 열, j=0 이 왼쪽 끝)
  bool sample(const uint8_t * mask, int w, int h, int step,
    std::vector<uint8_t> & valid, std::vector<uint8_t> & on) const;

  // 가까운 쪽부터 모든 띠
  std::vector<Band> find_bands(const std::vector<uint8_t> & valid, const std::vector<uint8_t> & on,
    const BandParams & bp) const;

  // 비스듬한 선까지 (y = 0 에서 x). 가로 선도 나온다 (중복은 부르는 쪽이 거른다)
  std::vector<Band> find_oblique_bands(const std::vector<uint8_t> & valid, const std::vector<uint8_t> & on,
    const ObliqueParams & op) const;

  int nx() const {return nx_;}
  int ny() const {return ny_;}
  double x(int i) const {return p_.x_min + i * p_.res;}
  double y(int j) const {return p_.y_half - j * p_.res;}

private:
  CameraModel cam_;
  BevParams p_;
  int nx_, ny_;
  std::vector<int> u_, v_;   // 격자 → 원 영상 픽셀 (화면 밖 −1)
};

}  // namespace ar_ground_vision
