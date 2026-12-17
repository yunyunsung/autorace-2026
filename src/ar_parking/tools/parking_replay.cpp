// 주차 bag 재생 (ROS 없음): scripts/replay_parking_bag.py 가 뽑은 파일로 ar_parking 로직을 실차와 같은 순서로 다시 돌린다.
// 입력 폴더: params.txt (key value), camera.txt, events.txt
//   (시간순: O t vx gz | S t amin inc n r... | F t file | M t w h ll파일 sl파일(없으면 -) | A t)
//   F 는 RGB 영상(밝기로 테이프), M 은 HybridNets 차선·흰 가로선 마스크(mono8 w x h)
// 출력(stdout): 영상 프레임마다 CSV 한 줄 + 단계 전환 줄 (#EV)
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "ar_parking/front_guard.hpp"
#include "ar_parking/ground_vision.hpp"
#include "ar_parking/gyro_bias.hpp"
#include "ar_parking/parking_mission.hpp"

using namespace ar_parking;

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "사용: parking_replay <replay_parking_bag.py 가 만든 폴더>\n");
    return 1;
  }
  const std::string dir = argv[1];
  std::map<std::string, double> P;
  {
    std::ifstream f(dir + "/params.txt");
    std::string k;
    double v;
    while (f >> k >> v) {P[k] = v;}
  }
  auto get = [&](const char * k, double d) {return P.count(k) ? P[k] : d;};
  ParkingConfig c;
  c.map.target_col = static_cast<int>(get("target_col", 2));
  c.map.extra_lines = get("map_extra_lines", 1.0) > 0.5;
  c.l_eff = get("l_eff", c.l_eff);
  c.steer_max = get("steer_max", c.steer_max);
  c.front = get("body_front", c.front);
  c.rear = get("body_rear", c.rear);
  c.half_width = get("body_half_width", c.half_width);
  c.radius_plan = get("radius_plan", c.radius_plan);
  c.lane_offset = get("lane_offset", c.lane_offset);
  c.shift_len = get("shift_len", c.shift_len);
  c.goal_dx = get("goal_dx", c.goal_dx);
  c.min_shift_len = get("min_shift_len", c.min_shift_len);
  c.v_approach = get("v_approach", c.v_approach);
  c.v_track = get("v_track", c.v_track);
  c.v_corridor = get("v_corridor", c.v_track);
  c.a_dec = get("a_dec", c.a_dec);
  c.turn_slow_margin = get("turn_slow_margin", c.turn_slow_margin);
  c.v_final = get("v_final", c.v_final);
  c.final_dist = get("final_dist", c.final_dist);
  c.stop_lead = get("stop_lead", c.stop_lead);
  c.k_lat = get("k_lat", c.k_lat);
  c.k_head = get("k_head", c.k_head);
  c.latency = get("latency", c.latency);
  c.use_map_match = get("use_map_match", 1.0) > 0.5;
  c.vision_gain = get("vision_gain", c.vision_gain);
  c.anchor_x_offset = get("anchor_x_offset", c.anchor_x_offset);
  c.fallback_x = get("fallback_x", c.fallback_x);
  c.fallback_consec = static_cast<int>(get("fallback_consec", c.fallback_consec));
  c.fallback_agree = get("fallback_agree", c.fallback_agree);
  c.fallback_odom_tol = get("fallback_odom_tol", c.fallback_odom_tol);
  c.fallback_cell_period = get("fallback_cell_period", c.fallback_cell_period);
  c.fallback_ambig_ratio = get("fallback_ambig_ratio", c.fallback_ambig_ratio);
  c.search_dist = get("search_dist", c.search_dist);
  c.max_lat_error = get("max_lat_error", c.max_lat_error);
  c.timeout = get("timeout", c.timeout);
  c.match.gate = get("match_gate", c.match.gate);
  c.match.min_inliers = static_cast<int>(get("match_min_inliers", c.match.min_inliers));
  c.vision_budget_xy = get("vision_budget_xy", c.vision_budget_xy);
  c.vision_budget_yaw = get("vision_budget_yaw", c.vision_budget_yaw);
  c.vision_info_full_x = get("vision_info_full_x", c.vision_info_full_x);
  c.vision_info_zero_x = get("vision_info_zero_x", c.vision_info_zero_x);
  c.vision_info_full_y = get("vision_info_full_y", c.vision_info_full_y);
  c.vision_info_zero_y = get("vision_info_zero_y", c.vision_info_zero_y);
  c.vision_info_full_yaw = get("vision_info_full_yaw", c.vision_info_full_yaw);
  c.vision_info_zero_yaw = get("vision_info_zero_yaw", c.vision_info_zero_yaw);
  c.consec_window = get("consec_window", c.consec_window);
  c.reanchor_tol = get("reanchor_tol", c.reanchor_tol);
  c.reanchor_consec = static_cast<int>(get("reanchor_consec", c.reanchor_consec));
  c.reanchor_agree = get("reanchor_agree", c.reanchor_agree);
  c.reanchor_before_start = get("reanchor_before_start", 1.0) > 0.5;
  c.anchor_x_max = get("anchor_x_max", c.anchor_x_max);
  c.anchor_near_max = get("anchor_near_max", c.anchor_near_max);
  c.anchor_near_min = get("anchor_near_min", c.anchor_near_min);
  c.anchor_near_consec = static_cast<int>(get("anchor_near_consec", c.anchor_near_consec));
  c.anchor_near_agree = get("anchor_near_agree", c.anchor_near_agree);
  c.guard_enabled = get("guard_enabled", 1.0) > 0.5;
  c.guard_near_goal = get("guard_near_goal", c.guard_near_goal);
  GuardParams gp;
  gp.lidar_x = get("lidar_x", gp.lidar_x);
  gp.lidar_y = get("lidar_y", gp.lidar_y);
  gp.lidar_yaw_deg = get("lidar_yaw_deg", gp.lidar_yaw_deg);
  gp.stop_gap = get("guard_stop_gap", gp.stop_gap);
  gp.side_margin = get("guard_side_margin", gp.side_margin);
  gp.min_points = static_cast<int>(get("guard_min_points", gp.min_points));
  gp.front = c.front;
  gp.half_width = c.half_width;

  CameraModel cam;
  // 내부값 출처: camera_intrinsics_source ("topic" 기본 = camera.txt=camera_info 공장값, 노드와 같음.
  // "yaml" = 체커보드 교정값). source.txt 가 있으면 그 값을 쓴다.
  // 영상 크기가 cam_width/height 와 다르면 노드처럼 topic 으로 물러선다.
  std::string intr_source = "topic";
  {
    std::ifstream sf(dir + "/source.txt");   // python 이 camera_intrinsics_source 문자열을 여기에 씀
    std::string s;
    if (sf >> s) {intr_source = s;}
  }
  CameraModel topic_cam;
  {
    std::ifstream f(dir + "/camera.txt");
    f >> topic_cam.fx >> topic_cam.fy >> topic_cam.cx >> topic_cam.cy >> topic_cam.width >> topic_cam.height;
    for (auto & d : topic_cam.d) {f >> d;}
  }
  if (intr_source == "yaml") {
    // params.txt 의 cam_* 체커보드 값 (기본은 CameraModel 기본값 = 체커보드)
    cam.fx = get("cam_fx", cam.fx);
    cam.fy = get("cam_fy", cam.fy);
    cam.cx = get("cam_cx", cam.cx);
    cam.cy = get("cam_cy", cam.cy);
    cam.width = static_cast<int>(get("cam_width", cam.width));
    cam.height = static_cast<int>(get("cam_height_px", cam.height));
    // cam_dist 는 params.txt 에 벡터로 못 담으므로 source.txt 둘째 줄~ 에서 읽음 (python 이 씀). 없으면 기본(체커보드)
    std::ifstream df(dir + "/source.txt");
    std::string s;
    df >> s;
    cam.d.fill(0.0);
    for (size_t i = 0; i < 5 && (df >> cam.d[i]); ++i) {}
    // 영상 크기가 다르면 topic 으로 물러섬 (노드와 같은 규칙)
    if (cam.width != topic_cam.width || cam.height != topic_cam.height) {
      std::fprintf(stderr, "영상 크기 %dx%d 가 체커보드 내부값 %dx%d 와 다름 → topic 으로 물러섬\n",
        topic_cam.width, topic_cam.height, cam.width, cam.height);
      cam = topic_cam;
      intr_source = "topic";
    }
  } else {
    cam = topic_cam;
  }
  cam.cam_x = get("cam_x", cam.cam_x);
  cam.cam_y = get("cam_y", cam.cam_y);
  cam.cam_h = get("cam_height", cam.cam_h);
  // pitch 는 내부값과 한 쌍 (작업 16). source 에 맞는 쪽을 쓴다. 옛 cam_pitch_deg 는 폴백.
  cam.pitch_deg = pitch_for_source(intr_source,
    get("cam_pitch_deg_topic", get("cam_pitch_deg", 6.5)),
    get("cam_pitch_deg_yaml", get("cam_pitch_deg", 5.6)));
  VisionParams vp;
  vp.tape_ratio = get("tape_ratio", vp.tape_ratio);
  vp.tape_abs_min = get("tape_abs_min", vp.tape_abs_min);
  vp.floor_percentile = get("floor_percentile", vp.floor_percentile);
  vp.line_fill = get("line_fill", vp.line_fill);
  vp.start_span_min = get("start_span_min", vp.start_span_min);
  vp.start_center_half = get("start_center_half", vp.start_center_half);
  vp.start_fill_min = get("start_fill_min", vp.start_fill_min);
  GroundVision gv(cam, vp);

  ParkingMission m(c);
  GyroBias bias;
  std::printf("#INTR source=%s fx=%.2f fy=%.2f cx=%.2f cy=%.2f %dx%d\n",
    intr_source.c_str(), cam.fx, cam.fy, cam.cx, cam.cy, cam.width, cam.height);
  std::printf("#PATH_LEN %.4f TURN_X %.4f\n", m.path().length(), m.path().turn_start_x());
  std::ifstream ev(dir + "/events.txt");
  std::string line, last_event;
  double last_odom_t = -1, next_step = -1;
  bool active = false;
  std::vector<uint8_t> buf(cam.width * cam.height * 3);
  while (std::getline(ev, line)) {
    std::istringstream is(line);
    char k;
    double t;
    is >> k >> t;
    // 명령 주기(50 Hz) step: 실차 노드 타이머와 같이 (출력은 버림, 단계 전환만 봄)
    if (active) {
      if (next_step < 0) {next_step = t;}
      while (next_step <= t) {
        m.step(next_step);
        if (m.last_event() != last_event) {
          last_event = m.last_event();
          std::printf("#EV %.3f %s\n", next_step, last_event.c_str());
        }
        next_step += 0.02;
      }
    }
    if (k == 'A') {
      m.on_state(4, 0, true);
      active = true;
      std::printf("#EV %.3f activate\n", t);
    } else if (k == 'O') {
      double vx, gz;
      is >> vx >> gz;
      if (last_odom_t > 0) {bias.add(gz, vx, t - last_odom_t);}
      last_odom_t = t;
      m.on_motion(t, vx, gz - bias.bias());
    } else if (k == 'S') {
      double amin, inc;
      int n;
      is >> amin >> inc >> n;
      std::vector<float> r(n);
      for (auto & x : r) {is >> x;}
      const GuardResult g = front_guard(r, amin, inc, gp);
      m.on_front(t, g.blocked, g.min_gap);
    } else if (k == 'F' || k == 'M') {
      VisionObs ob;
      if (k == 'F') {
        std::string file;
        is >> file;
        std::ifstream im(file, std::ios::binary);
        im.read(reinterpret_cast<char *>(buf.data()), buf.size());
        ob = gv.process(buf.data(), cam.width, cam.height, cam.width * 3, PixelOrder::kRGB, t);
      } else {
        int w = 0, h = 0;
        std::string fl, fs;
        is >> w >> h >> fl >> fs;
        std::vector<uint8_t> ll(static_cast<size_t>(w) * h), sl(ll.size());
        std::ifstream(fl, std::ios::binary).read(reinterpret_cast<char *>(ll.data()), ll.size());
        if (fs != "-") {std::ifstream(fs, std::ios::binary).read(reinterpret_cast<char *>(sl.data()), sl.size());}
        ob = gv.process_masks(ll.data(), fs != "-" ? sl.data() : nullptr, w, h, w, t);
      }
      const bool was = m.anchored();
      m.on_vision(ob);
      const Pose2D p = m.pose();
      const auto & r = m.last_match();
      const CellFit cf = m.fit_now();
      std::printf("F,%.3f,%s,%d,%.4f,%.4f,%.3f,%d,%d,%.3f,%.4f,%d,%d,%.4f,%.4f,%.3f,%.0f,%.0f,%.0f,%.4f,%.4f,%d\n",
        t, to_string(m.phase()).c_str(), m.anchored(), p.x, p.y, p.yaw * 57.29578, static_cast<int>(ob.white.size()),
        ob.has_line, ob.line_x_near, ob.has_offset ? ob.offset : 0.0, r.ok, r.inliers, r.delta.x, r.delta.y,
        r.delta.yaw * 57.29578, r.info[0], r.info[1], r.info[2], m.progress(), cf.min_margin, (!was && m.anchored()));
      if (!was && m.anchored()) {std::printf("#EV %.3f %s\n", t, m.last_event().c_str());}
    }
  }
  const Pose2D p = m.pose();
  const CellFit f = m.fit_now();
  const StopPoseReport sr = m.stop_report();
  std::printf("#FINAL phase=%s x=%.4f y=%.4f yaw=%.2f margins=%.4f,%.4f,%.4f,%.4f out=%d "
    "cx=%.4f dyaw=%.2f dy=%.4f\n",
    to_string(m.phase()).c_str(), p.x, p.y, p.yaw * 57.29578, f.margins[0], f.margins[1], f.margins[2],
    f.margins[3], f.corners_out, sr.cx, sr.dyaw, sr.dy);
}
