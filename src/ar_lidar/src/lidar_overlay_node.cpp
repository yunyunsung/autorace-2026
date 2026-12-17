// lidar_overlay 노드: 라이다 ↔ 카메라 BEV 정합 확인 화면. 보정·점검할 때만 띄운다 (주행 루프에 넣지 않는다).
// 그리기는 draw_overlay (lidar_overlay.cpp), 여기서는 토픽·파라미터만 잇는다.
//
// 구독  points_topic  sensor_msgs/PointCloud2 base_link (float32 x, y, range)
//       image_topic   sensor_msgs/Image (rgb8/bgr8, 원본 해상도)
//       bev_topic     ar_msgs/BevGrid (transient local)
//       da_topic      sensor_msgs/Image mono8 (선택, 빈 문자열이면 끔)
// 발행  overlay_topic sensor_msgs/Image bgr8: 왼쪽 마스크 해상도 영상, 오른쪽 BEV
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <ar_msgs/msg/bev_grid.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "ar_lidar/lidar_overlay.hpp"

using ar_lidar::BevView;
using ar_lidar::OverlayStyle;

namespace
{
constexpr double kPointsStaleS = 0.5;   // 라이다 점과 영상 시각이 이보다 벌어지면 화면에 표시

double stamp_s(const builtin_interfaces::msg::Time & t)
{
  return t.sec + t.nanosec * 1e-9;
}
}  // namespace

class LidarOverlayNode : public rclcpp::Node
{
public:
  LidarOverlayNode()
  : Node("lidar_overlay")
  {
    style_.color_range_min = declare_parameter<double>("color_range_min");
    style_.color_range_max = declare_parameter<double>("color_range_max");
    style_.bev_scale = static_cast<int>(declare_parameter<int>("bev_scale"));
    period_ = 1.0 / std::max(declare_parameter<double>("overlay_hz"), 0.1);

    pub_ = create_publisher<sensor_msgs::msg::Image>(declare_parameter<std::string>("overlay_topic"), 1);
    sub_points_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      declare_parameter<std::string>("points_topic"), 10,
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {on_points(*m);});
    sub_image_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter<std::string>("image_topic"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_image(*m);});
    sub_bev_ = create_subscription<ar_msgs::msg::BevGrid>(
      declare_parameter<std::string>("bev_topic"), rclcpp::QoS(1).transient_local(),
      [this](ar_msgs::msg::BevGrid::ConstSharedPtr m) {on_bev(*m);});
    const auto da_topic = declare_parameter<std::string>("da_topic");
    if (!da_topic.empty()) {
      sub_da_ = create_subscription<sensor_msgs::msg::Image>(da_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
          if (m->encoding == "mono8") {
            da_ = cv::Mat(m->height, m->width, CV_8UC1, const_cast<uint8_t *>(m->data.data()), m->step).clone();
          }
        });
    }
    RCLCPP_INFO(get_logger(), "lidar_overlay 시작: 라이다 %s, BEV %s 대기 → %s",
      sub_points_->get_topic_name(), sub_bev_->get_topic_name(), pub_->get_topic_name());
  }

private:
  void on_bev(const ar_msgs::msg::BevGrid & m)
  {
    cv::Matx33d h, g;
    for (int i = 0; i < 9; ++i) {
      h.val[i] = m.ground_h[i];
      g.val[i] = m.grid_m[i];
    }
    bev_ = BevView{m.mask_width, m.mask_height, m.rows, m.cols, m.x_min, m.x_max, m.y_half, m.res, h.inv(), g};
    RCLCPP_INFO(get_logger(), "BEV 수신: 마스크 %dx%d, 격자 %dx%d, x %.2f~%.2f m, y ±%.2f m",
      m.mask_width, m.mask_height, m.cols, m.rows, m.x_min, m.x_max, m.y_half);
  }

  void on_points(const sensor_msgs::msg::PointCloud2 & m)
  {
    int ox = -1, oy = -1, orange = -1;
    for (const auto & f : m.fields) {
      if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) {continue;}
      if (f.name == "x") {ox = static_cast<int>(f.offset);}
      else if (f.name == "y") {oy = static_cast<int>(f.offset);}
      else if (f.name == "range") {orange = static_cast<int>(f.offset);}
    }
    if (ox < 0 || oy < 0 || orange < 0 || m.is_bigendian) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "PointCloud2 에 float32 x, y, range 필드가 없다");
      return;
    }
    const size_t n = static_cast<size_t>(m.width) * m.height;
    points_stamp_ = stamp_s(m.header.stamp);
    points_.clear();
    range_.clear();
    points_.reserve(n);
    range_.reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const uint8_t * b = m.data.data() + i * m.point_step;
      float x, y, r;
      std::memcpy(&x, b + ox, 4);
      std::memcpy(&y, b + oy, 4);
      std::memcpy(&r, b + orange, 4);
      points_.emplace_back(x, y);
      range_.push_back(r);
    }
    have_points_ = true;
  }

  void on_image(const sensor_msgs::msg::Image & m)
  {
    const double now = this->now().seconds();
    if (now - last_draw_ < period_) {
      return;
    }
    if (!bev_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "BEV 대기 중: ar_lane_planner 가 /ar/lane/bev 를 보내야 한다");
      return;
    }
    if (!have_points_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "라이다 점 대기 중: lidar_points 노드 확인");
      return;
    }
    if (m.encoding != "rgb8" && m.encoding != "bgr8") {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "지원하지 않는 encoding: %s", m.encoding.c_str());
      return;
    }
    last_draw_ = now;
    const cv::Mat raw(m.height, m.width, CV_8UC3, const_cast<uint8_t *>(m.data.data()), m.step);
    cv::Mat bgr;
    if (m.encoding == "rgb8") {
      cv::cvtColor(raw, bgr, cv::COLOR_RGB2BGR);
    } else {
      bgr = raw;
    }
    std::string caption = "lidar points n=" + std::to_string(points_.size()) +
      "  (mount: ros2 param get /lidar_points lidar_x ...)";
    const double dt = std::abs(stamp_s(m.header.stamp) - points_stamp_);
    if (dt > kPointsStaleS) {
      char buf[48];
      std::snprintf(buf, sizeof(buf), "  points-image dt %.2fs", dt);
      caption += buf;
    }
    const cv::Mat out = ar_lidar::draw_overlay(bgr, da_, *bev_, points_, range_, style_, caption);

    sensor_msgs::msg::Image msg;
    msg.header = m.header;
    msg.height = out.rows;
    msg.width = out.cols;
    msg.encoding = "bgr8";
    msg.step = out.cols * 3;
    msg.data.assign(out.data, out.data + out.total() * 3);
    pub_->publish(msg);
  }

  OverlayStyle style_{};
  double period_ = 0.1;
  double last_draw_ = 0.0;
  std::optional<BevView> bev_;
  bool have_points_ = false;
  double points_stamp_ = 0.0;
  std::vector<cv::Point2d> points_;
  std::vector<float> range_;
  cv::Mat da_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_points_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_, sub_da_;
  rclcpp::Subscription<ar_msgs::msg::BevGrid>::SharedPtr sub_bev_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarOverlayNode>());
  rclcpp::shutdown();
  return 0;
}
