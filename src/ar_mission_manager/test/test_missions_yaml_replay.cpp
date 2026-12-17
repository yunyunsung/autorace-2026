// missions.yaml 재생 시험 (이슈 #19 3번): 실차 차선 주행 bag 8개에서 ar_start_line 이 알린 흰 선을
// 실제 MissionSequencer 와 ar_bringup/config/missions.yaml 로 다시 돌려, 미션이 제자리에서 들어가는지 본다.
//
// 지키는 것 (실제 위치 = 차선 주행 odom 기준):
//   1. 흰 선 진입은 그 미션의 시작선에서만 (정지선·횡단보도 건너편 선·라바콘 끝 선으로 들어가면 안 됨)
//   2. M3 은 정지선 0.5 m 넘게 앞에서 들어간다 (멈출 거리)
//   3. M8 은 라바콘 구간 시작선 근처에서 들어가고, M1 시작선 전에 끝난다
//   4. M1 은 시작선 근처 ~ 정지선 0.3 m 앞 사이에서 들어간다
//   5. M4 는 주차 구간선 근처에서 들어간다
// 재생 조건: 녹화 그대로 / 실제 미션 주행 가정(M7 회피·A/B 경로로 odom 이 더 쌓임) / odom 배율 ±3% / 선 놓침.
//   odom 배율은 bag 마다 −1.5%~+2.2% (평균 0.951 기준) 흩어졌다. 그 1.5 배를 본다. REPLAY_SCALE 로 다른 배율도 볼 수 있다.
// 차선 주행만 한 bag 이라 done 은 가정한다: M3·M1 은 횡단보도 건너편 선 0.3 m 뒤, M7 은 섬 시작.
// 시간 종료(max_duration, 예: M5 2초)는 재생하지 않는다: 거리로 들어가는 다음 미션(M6)의 진입 위치는 같다.
// 다른 missions.yaml 을 보려면 환경 변수 MISSIONS_YAML, 표를 보려면 REPLAY_PRINT=1.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "ar_mission_manager/mission_sequencer.hpp"
#include "ar_mission_manager/mission_table.hpp"

using namespace ar_mission_manager;  // NOLINT

namespace
{
// 차선 주행 odom 기준 거리 (M5 선을 1.52 로 맞춘 실측, 커브가 든 구간은 도면의 0.951 배)
constexpr double kIslandAfterM3Stop = 6.04;   // M3 정지선 → 섬 시작 (섬 도면 17.77 환산 16.97 − 정지선 실측 10.93)
constexpr double kM7Zone = 4.14;              // 3차선 진입 → 섬 시작 (도면 4.36 × 0.951)
constexpr double kIslandToMerge = 2.13;       // 섬 시작 → 합류, 차선 중심 (도면 20.0 − 17.77 = 2.23 × 0.951)
constexpr double kConesZone = 2.17;           // 라바콘 시작선 → 끝 선 (실측 끝 선 23.03 − 도면 시작선 환산 20.86)
constexpr double kConesEndToM1 = 1.81;        // 라바콘 끝 선 → M1 시작선 (실측 평균)

struct Line
{
  double p;            // 실제 위치 (shift 적용한 odom 거리)
  std::string what;
};

struct Run
{
  std::string name;
  double shift = 0.0;
  double end = 0.0;
  std::vector<Line> lines;

  std::optional<double> find(const std::string & what, double after = -1e9) const
  {
    for (const auto & l : lines) {
      if (l.what == what && l.p > after) {return l.p;}
    }
    return std::nullopt;
  }
};

struct Variant
{
  std::string name;
  double scale = 1.0;       // 실제 1 m 를 odom 이 몇 m 로 세는지
  double m7_extra = 0.0;    // M7 회피로 더 쌓이는 odom [m] (3차선 구간에 고르게)
  double ab_extra = 0.0;    // A/B 경로가 차선 중심보다 긴 만큼 [m] (섬 → 합류에 고르게)
  std::set<std::string> drop;   // 놓친 셈 칠 선
};

std::string missions_path()
{
  const char * env = std::getenv("MISSIONS_YAML");
  return env && *env ? std::string(env) : std::string(MISSIONS_YAML);
}

std::vector<Run> load_runs()
{
  std::vector<Run> runs;
  const YAML::Node root = YAML::LoadFile(std::string(FIXTURE_DIR) + "/real_runs_1109_1112.yaml");
  for (const auto & r : root["runs"]) {
    Run run;
    run.name = r["name"].as<std::string>();
    const double shift = r["shift"].as<double>();
    run.shift = shift;
    run.end = r["end"].as<double>() + shift;
    for (const auto & l : r["lines"]) {
      const double p = l["s"].as<double>() + shift;
      if (p >= 0.0) {run.lines.push_back({p, l["what"].as<std::string>()});}
    }
    runs.push_back(run);
  }
  return runs;
}

struct Visit
{
  std::optional<double> enter, exit;
  std::string how;        // 진입 이유 (start_line / distance)
  std::string by_line;    // start_line 이면 그 선
  std::optional<double> s_err;   // 흰 선 진입 때 그 순간 s − s_start (보정 전 오차)
};

struct Result
{
  std::map<int, Visit> visits;   // 미션 번호 → 첫 방문
};

Result replay(const std::vector<MissionSpec> & table, const Run & run, const Variant & v)
{
  const auto m3_stop = run.find("M3_stop");
  const double island = *m3_stop + kIslandAfterM3Stop;
  // 실제 위치 p 에서 odom 이 센 거리
  auto odom = [&](double p) {
      const double m7 = v.m7_extra * std::clamp((p - (island - kM7Zone)) / kM7Zone, 0.0, 1.0);
      const double ab = v.ab_extra * std::clamp((p - island) / kIslandToMerge, 0.0, 1.0);
      return v.scale * (p + m7 + ab);
    };

  // 사건: (실제 위치, 종류, 선 이름 또는 done 미션)
  struct Ev {double p; int done_id; std::string line;};
  std::vector<Ev> evs;
  for (const auto & l : run.lines) {
    if (!v.drop.count(l.what)) {evs.push_back({l.p, 0, l.what});}
  }
  const auto far3 = run.find("crosswalk_far", *m3_stop);
  evs.push_back({(far3 ? *far3 : *m3_stop + 0.55) + 0.3, 3, ""});
  evs.push_back({island, 7, ""});
  if (const auto m1_stop = run.find("M1_stop")) {
    const auto far1 = run.find("crosswalk_far", *m1_stop);
    evs.push_back({(far1 ? *far1 : *m1_stop + 0.55) + 0.3, 1, ""});
  }
  std::stable_sort(evs.begin(), evs.end(), [](const Ev & a, const Ev & b) {return a.p < b.p;});

  MissionSequencer seq(table);
  seq.start();
  Result res;
  int inside = 0;
  double p = 0.0;
  auto note = [&](const std::string & line) {
      const auto & st = seq.state();
      if (inside != 0 && st.mission_id != inside) {   // 나감
        Visit & vis = res.visits[inside];
        if (!vis.exit) {vis.exit = p;}
        inside = 0;
      }
      if (inside == 0 && st.mission_id != 0) {        // 들어감
        inside = st.mission_id;
        Visit & vis = res.visits[inside];
        if (!vis.enter) {
          vis.enter = p;
          vis.how = st.last_transition;
          vis.by_line = line;
        }
      }
    };
  auto go_to = [&](double target) {
      constexpr double kStep = 0.005;
      while (p < target) {
        const double next = std::min(target, p + kStep);
        const bool changed = seq.add_distance(odom(next) - odom(p));
        p = next;
        if (changed) {note("");}
      }
    };
  for (const auto & e : evs) {
    if (e.p > run.end) {break;}
    go_to(e.p);
    if (e.done_id) {
      if (seq.on_done(static_cast<uint8_t>(e.done_id))) {note("");}
    } else {
      const double s_before = seq.state().s;
      const uint8_t next_id = seq.state().next_mission_id;
      if (seq.on_start_line()) {
        note(e.line);
        for (const auto & m : table) {
          if (m.id == next_id) {res.visits[next_id].s_err = s_before - m.s_start;}
        }
      }
    }
  }
  go_to(run.end);
  return res;
}

std::vector<Variant> variants()
{
  const Variant race{"race", 1.0, 0.4, 0.26, {}};
  if (const char * sc = std::getenv("REPLAY_SCALE")) {   // 보고용: 이 배율 하나만
    Variant v = race;
    v.scale = std::atof(sc);
    v.name = std::string("race_odom×") + sc;
    return {v};
  }
  std::vector<Variant> out = {{"lane", 1.0, 0.0, 0.0, {}}, race};
  Variant v = race;
  v.name = "race_odom-3%";
  v.scale = 0.97;
  out.push_back(v);
  v.name = "race_odom+3%";
  v.scale = 1.03;
  out.push_back(v);
  v = race;
  v.name = "race_M1start_missed";
  v.drop = {"M1_start"};
  out.push_back(v);
  v = race;
  v.name = "race_M5_missed";
  v.drop = {"M5_start", "unknown"};
  out.push_back(v);
  return out;
}

const char * fmt(const std::optional<double> & x, char * buf)
{
  if (x) {std::snprintf(buf, 16, "%6.2f", *x);} else {std::snprintf(buf, 16, "%6s", "-");}
  return buf;
}
}  // namespace

TEST(MissionsYamlReplay, RealRunsEnterMissionsInPlace)
{
  std::ifstream probe(missions_path());
  if (!probe) {GTEST_SKIP() << "missions.yaml 없음: " << missions_path();}
  const auto table = load_mission_table(missions_path());
  const auto runs = load_runs();
  ASSERT_EQ(runs.size(), 8u);
  const bool print = std::getenv("REPLAY_PRINT") != nullptr;
  const std::map<std::string, int> start_line_of = {{"M5_start", 5}, {"unknown", 5}, {"M1_start", 1}, {"M4_start", 4}};

  for (const auto & v : variants()) {
    for (const auto & run : runs) {
      SCOPED_TRACE(run.name + " / " + v.name);
      const Result r = replay(table, run, v);
      [&]() {   // ASSERT 는 이 경우만 끝내고 다음 경우로
      auto vis = [&](int id) {
          const auto it = r.visits.find(id);
          return it == r.visits.end() ? Visit{} : it->second;
        };
      if (print) {
        char a[16], b[16], c[16], d[16], e[16], f[16];
        const Visit m8 = vis(8), m1 = vis(1), m4 = vis(4);
        std::printf("%-12s %-20s M3 in %s | M8 in %s out %s | M1 in %s (%s%s e %s) | M4 in %s (%s)\n",
          run.name.c_str(), v.name.c_str(), fmt(vis(3).enter, a), fmt(m8.enter, b), fmt(m8.exit, c),
          fmt(m1.enter, d), m1.how.c_str(), m1.by_line.empty() ? "" : (":" + m1.by_line).c_str(), fmt(m1.s_err, e),
          fmt(m4.enter, f), m4.how.c_str());
      }

      // 1. 흰 선 진입은 그 미션의 시작선에서만
      for (const auto & [id, visit] : r.visits) {
        if (visit.how != "start_line") {continue;}
        const auto it = start_line_of.find(visit.by_line);
        EXPECT_TRUE(it != start_line_of.end() && it->second == id)
          << "미션 " << id << " 이 '" << visit.by_line << "' 알림으로 들어감 (" << *visit.enter << ")";
      }
      // 2. M3 은 정지선 0.5 m 넘게 앞에서. 체커기에서 출발하지 않았고 M5 알림도 없는 run(17·19)은 M3 까지의 s 가
      //    추정한 출발 위치에 달려 있어 보지 않는다 (대회는 늘 체커기 출발이고, 이 둘은 M3 정지선이 0.3 m 일찍 나온다)
      const double m3_stop = *run.find("M3_stop");
      ASSERT_TRUE(vis(3).enter.has_value());
      if (run.shift == 0.0 || run.find("M5_start")) {
        EXPECT_LT(*vis(3).enter, m3_stop - 0.5) << "M3 진입이 정지선에 너무 가까움";
      }
      // 3. M8: 라바콘 시작선 근처에서 들어가고 M1 시작선 전에 끝남
      const auto m1_start = run.find("M1_start");
      const auto cones_end = run.find("cones_end");
      const double cones_start = cones_end ? *cones_end - kConesZone : *m1_start - kConesEndToM1 - kConesZone;
      ASSERT_TRUE(vis(8).enter.has_value());
      // M8 은 시작선을 기다린다 (2026-11-15). 이 bag 들엔 M8 시작선 알림이 없어 강제 진입(+0.5)으로 들어가고,
      // odom 이 덜 세는 만큼(최대 약 0.4) 더 늦다
      EXPECT_NEAR(*vis(8).enter, cones_start, 1.0) << "M8 진입 위치 (라바콘 시작선 " << cones_start << ")";
      if (m1_start) {
        ASSERT_TRUE(vis(8).exit.has_value());
        EXPECT_LT(*vis(8).exit, *m1_start - 0.2) << "M8 이 M1 시작선 근처까지 이어짐";
      }
      // 4. M1: 시작선 0.6 m 앞 ~ 정지선 0.3 m 앞
      const auto m1_stop = run.find("M1_stop");
      if (m1_stop) {
        const double m1_line = m1_start ? *m1_start : *m1_stop - 0.9;
        ASSERT_TRUE(vis(1).enter.has_value()) << "M1 에 안 들어감";
        EXPECT_GT(*vis(1).enter, m1_line - 0.6) << "M1 진입이 너무 이름";
        EXPECT_LT(*vis(1).enter, *m1_stop - 0.3) << "M1 진입이 정지선에 너무 가깝거나 지남";
      }
      // 5. M4: 주차 구간선 1 m 앞 ~ 0.3 m 뒤
      if (const auto m4 = run.find("M4_start")) {
        ASSERT_TRUE(vis(4).enter.has_value()) << "M4 에 안 들어감";
        EXPECT_GT(*vis(4).enter, *m4 - 1.0);
        EXPECT_LT(*vis(4).enter, *m4 + 0.3);
      }
      }();
    }
  }
}
