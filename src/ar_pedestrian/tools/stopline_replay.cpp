// bag 재생 (ROS 없음): odom + 흰 가로선 마스크(sl) → 노드와 같은 로직 (BevMask → PedestrianMission) 을 열린 루프로 돌린다.
// bag 의 차는 서지 않으므로 '어느 선을 언제 정지선으로 확정했나, 그때 남은 거리'를 본다.
// 한 바퀴 bag 의 횡단보도 여럿을 보도록, 정지 명령 뒤 그 선을 0.8 m 지나면 미션을 다시 시작한다.
//
// 입력 (scripts/replay_stopline_bag.py 가 만든다)
//   events.txt : 시각순. "O t x y v" (odom), "M t idx" (sl 마스크 idx 번째, t = 영상 header 시각)
//   masks.bin  : mono8 w*h 바이트 마스크를 idx 순으로 이어 붙인 것
//   camera.txt : "fx fy cx cy width height d0 d1 d2 d3 d4"   (camera_info)
// 사용: stopline_replay <events.txt> <masks.bin> <camera.txt> <mask_w> <mask_h> [pitch_deg] [mission_id] [stop_line_s]
// 출력 (stdout): 프레임마다 "F t s_odom n_bands [x_near..] | phase target_pos conf remaining limit", 사건은 "E ..."
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "ar_ground_vision/bev_mask.hpp"
#include "ar_pedestrian/pedestrian_mission.hpp"

using ar_ground_vision::BandParams;
using ar_ground_vision::BevMask;
using ar_ground_vision::BevParams;
using ar_ground_vision::CameraModel;
using ar_pedestrian::PedestrianMission;
using ar_pedestrian::PedestrianParams;

int main(int argc, char ** argv)
{
  if (argc < 6) {
    std::cerr << "사용: stopline_replay <events.txt> <masks.bin> <camera.txt> <mask_w> <mask_h> "
      "[pitch_deg=6.5] [mission_id=3] [stop_line_s=0]\n";
    return 2;
  }
  const int mw = std::stoi(argv[4]), mh = std::stoi(argv[5]);
  CameraModel cam;
  {
    std::ifstream f(argv[3]);
    cam.d.fill(0.0);
    f >> cam.fx >> cam.fy >> cam.cx >> cam.cy >> cam.width >> cam.height >> cam.d[0] >> cam.d[1] >> cam.d[2] >>
    cam.d[3] >> cam.d[4];
    if (!f) {std::cerr << "camera.txt 읽기 실패\n"; return 2;}
  }
  cam.pitch_deg = argc > 6 ? std::stod(argv[6]) : 6.5;
  PedestrianParams p;
  p.mission_id = static_cast<uint8_t>(argc > 7 ? std::stoi(argv[7]) : 3);
  p.stop_line_s = argc > 8 ? std::stod(argv[8]) : 0.0;
  p.give_up_dist = 1e9;   // 열린 루프: 끝까지 본다
  const BevMask bev(cam, BevParams{});
  const BandParams bp;
  PedestrianMission m(p);
  std::ifstream masks(argv[2], std::ios::binary);
  std::ifstream ev(argv[1]);
  std::vector<uint8_t> buf(static_cast<size_t>(mw) * mh), valid, on;
  std::string line, last_event;
  double hold_pos = -1.0;   // 정지 명령을 낸 선 위치 (다시 시작 판단)
  while (std::getline(ev, line)) {
    std::istringstream is(line);
    char kind;
    double t;
    is >> kind >> t;
    if (kind == 'O') {
      double x, y, v;
      is >> x >> y >> v;
      m.on_odom(t, x, y, v);
      if (hold_pos >= 0.0 && m.s_odom() > hold_pos + 0.8) {
        m.on_state(0, 0, true, 0.0);   // 미션 끝 → 추적 비움
        hold_pos = -1.0;
        std::printf("E %.3f (재생) 다시 시작\n", t);
      }
      m.on_state(p.mission_id, 0, true, 0.0);
      continue;
    }
    if (kind != 'M') {continue;}
    long idx;
    is >> idx;
    masks.seekg(static_cast<std::streamoff>(idx) * mw * mh);
    masks.read(reinterpret_cast<char *>(buf.data()), static_cast<std::streamsize>(buf.size()));
    if (!masks || !bev.sample(buf.data(), mw, mh, mw, valid, on)) {continue;}
    const auto bands = bev.find_bands(valid, on, bp);
    m.on_bands(t, bands);
    const auto o = m.step();
    if (o.phase == ar_pedestrian::PedPhase::kHold && hold_pos < 0.0) {
      hold_pos = m.s_odom() + p.front_x + p.stop_offset + o.remaining;
    }
    const auto g = m.tracker().target(m.s_odom() + p.front_x - p.pass_margin);
    std::printf("F %.3f %.3f %zu", t, m.s_odom(), bands.size());
    for (const auto & b : bands) {std::printf(" %.2f%s", b.x_near, b.clipped ? "c" : "");}
    std::printf(" | %s %.3f %d %.3f %.3f\n", ar_pedestrian::phase_name(o.phase), g.has ? g.pos : 0.0,
      o.confirmed ? 1 : 0, o.remaining, o.speed_limit);
    if (m.last_event() != last_event) {
      last_event = m.last_event();
      std::printf("E %.3f %s\n", t, last_event.c_str());
    }
  }
  std::printf("C");
  for (const auto & c : m.tracker().clusters()) {std::printf(" %.3f/%d", c.pos, c.hits);}
  std::printf("\n");
  return 0;
}
