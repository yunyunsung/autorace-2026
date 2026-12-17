#include "ar_mission_manager/mission_manager_node.hpp"

#include <string>

#include "ar_mission_manager/mission_table.hpp"

namespace ar_mission_manager
{

MissionManagerNode::MissionManagerNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("mission_manager", options),
  odom_(declare_parameter("max_odom_jump", 1.0))
{
  const std::string missions_file = declare_parameter("missions_file", std::string());
  const std::string odom_topic = declare_parameter("odom_topic", std::string("/odom"));
  const double rate_hz = declare_parameter("rate_hz", 20.0);
  const std::string enable_topic =
    declare_parameter("lane_enable_topic", std::string("/lane_follower/enable"));
  if (missions_file.empty()) {
    throw std::runtime_error("parameter 'missions_file' is required");
  }
  const auto table = load_mission_table(missions_file);
  seq_ = std::make_unique<MissionSequencer>(table);
  const auto lines = load_line_table(missions_file);
  seq_->set_lines(lines);

  state_pub_ = create_publisher<ar_msgs::msg::MissionState>("/ar/mission_state", 10);
  enable_pub_ = create_publisher<std_msgs::msg::Bool>(enable_topic, 10);

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, 50, [this](nav_msgs::msg::Odometry::SharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음");   // up 이 이 줄로 구동부 연결을 확인한다 (tools/ar.bash)
        const double ds = odom_.update(m->pose.pose.position.x, m->pose.pose.position.y);
      seq_->set_speed(m->twist.twist.linear.x);
      const auto before = seq_->state();
      after_event(seq_->add_distance(ds), before);
    });
  start_sub_ = create_subscription<std_msgs::msg::Empty>(
    "/ar/start", 10, [this](std_msgs::msg::Empty::SharedPtr) {
      const auto before = seq_->state();
      after_event(seq_->start(), before);
    });
  manual_sub_ = create_subscription<std_msgs::msg::Empty>(
    "/ar/mission/manual_next", 10, [this](std_msgs::msg::Empty::SharedPtr) {
      const auto before = seq_->state();
      after_event(seq_->on_manual_next(), before);
    });
  start_line_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/ar/perception/start_line", 10, [this](std_msgs::msg::Bool::SharedPtr m) {
      if (!m->data) {return;}
      const auto before = seq_->state();
      if (seq_->on_start_line()) {
        after_event(true, before);
        return;
      }
      // 미션 진입이 아닌 흰 선: 위치표의 가까운 선으로 진행 거리만 다시 맞춘다
      double s0, s1;
      if (seq_->snap_to_line(s0, s1)) {
        RCLCPP_INFO(get_logger(), "[mission] 흰 선 보정 s %.2f -> %.2f (%+.2f)", s0, s1, s1 - s0);
        publish_state();
      } else {
        RCLCPP_INFO(get_logger(), "[mission] 흰 선 (위치표에 가까운 선 없음) s=%.2f", seq_->state().s);
      }
    });
  ahead_sub_ = create_subscription<std_msgs::msg::Float32>(
    declare_parameter("ahead_topic", std::string("/ar/perception/start_line_ahead")), 10,
    [this](std_msgs::msg::Float32::SharedPtr m) {
      const auto before = seq_->state();
      const double lead = seq_->state().run == RunState::kDriving ? seq_->lead_of_next() : 0.0;
      if (seq_->on_line_ahead(m->data)) {
        RCLCPP_INFO(get_logger(), "[mission] 선 %.2f m 앞에서 미리 진입 (계산 거리 %.2f m, 속도 %.2f m/s)",
          m->data, lead, seq_->speed());
        after_event(true, before);
      }
    });
  set_sub_ = create_subscription<std_msgs::msg::UInt8>(
    "/ar/mission/set", 10, [this](std_msgs::msg::UInt8::SharedPtr m) {
      const auto before = seq_->state();
      const bool changed = seq_->set_mission(m->data);
      if (!changed) {
        RCLCPP_WARN(get_logger(), "[mission] set %u ignored: not in table", m->data);
        return;
      }
      odom_.reset();
      after_event(true, before);
    });
  for (const auto & spec : table) {
    const uint8_t id = spec.id;
    done_subs_.push_back(create_subscription<std_msgs::msg::Bool>(
        "/ar/mission/" + spec.name + "/done", 10, [this, id](std_msgs::msg::Bool::SharedPtr m) {
          if (!m->data) {return;}
          const auto before = seq_->state();
          after_event(seq_->on_done(id), before);
        }));
  }

  last_tick_ = std::chrono::steady_clock::now();
  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate_hz), [this]() {on_timer();});
  RCLCPP_INFO(get_logger(), "[mission] loaded %zu missions, %zu lines (gate %.2f) from %s", table.size(),
    lines.s.size(), lines.gate, missions_file.c_str());
}

void MissionManagerNode::on_timer()
{
  const auto now = std::chrono::steady_clock::now();
  const double dt = std::chrono::duration<double>(now - last_tick_).count();
  last_tick_ = now;
  const auto before = seq_->state();
  const bool changed = seq_->tick(dt);
  if (changed) {
    after_event(true, before);  // publish 포함
  } else {
    publish_state();
  }
}

void MissionManagerNode::after_event(bool changed, const SequencerState & before)
{
  if (!changed) {
    return;
  }
  const SequencerState & st = seq_->state();
  RCLCPP_INFO(get_logger(), "[mission] %s -> %s (%s) s=%.2f",
    before.mission_name.c_str(), st.mission_name.c_str(), st.last_transition.c_str(), st.s);
  if (st.run != before.run) {
    std_msgs::msg::Bool en;
    en.data = st.run == RunState::kDriving;
    enable_pub_->publish(en);
  }
  publish_state();
}

void MissionManagerNode::publish_state()
{
  const SequencerState & st = seq_->state();
  ar_msgs::msg::MissionState m;
  m.header.stamp = now();
  m.run_state = static_cast<uint8_t>(st.run);
  m.mission_id = st.mission_id;
  m.next_mission_id = st.next_mission_id;
  m.mission_name = st.mission_name;
  m.seq_index = st.seq_index;
  m.s = static_cast<float>(st.s);
  m.s_in_mission = static_cast<float>(st.s_in_mission);
  m.t_in_mission = static_cast<float>(st.t_in_mission);
  m.last_transition = st.last_transition;
  state_pub_->publish(m);
}

}  // namespace ar_mission_manager
