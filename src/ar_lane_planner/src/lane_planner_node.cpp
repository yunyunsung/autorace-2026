// lane_planner 노드: DA 마스크 → 차로 중심 경로. 판단은 LanePlanner, 여기서는 토픽·파라미터만 잇는다.
//
// 구독  da_topic          sensor_msgs/Image (mono8. rgb8/bgr8 이면 아무 채널이나 > mask_thr 를 da 로)
//       camera_info_topic sensor_msgs/CameraInfo
//       odom_topic        nav_msgs/Odometry  (use_odom 일 때. 직전 경로 예측을 차 이동만큼 보정)
// 발행  path_topic        ar_msgs/LanePath   (마스크마다)
//       bev_topic         ar_msgs/BevGrid    (BEV 를 새로 만들 때, transient local)
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "ar_lane_planner/lane_planner.hpp"
#include "ar_msgs/msg/bev_grid.hpp"
#include "ar_msgs/msg/lane_path.hpp"

using ar_lane_planner::CameraIntrinsics;
using ar_lane_planner::LanePlanner;
using ar_lane_planner::PlannerConfig;

class LanePlannerNode : public rclcpp::Node
{
public:
  LanePlannerNode()
  : Node("lane_planner"), planner_(declare_config())
  {
    mask_thr_ = declare_parameter<int>("mask_thr");
    const auto qos = rclcpp::SensorDataQoS();
    sub_da_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter<std::string>("da_topic"), qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_mask(*m);});
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter<std::string>("camera_info_topic"), qos,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(*m);});
    use_odom_ = declare_parameter<bool>("use_odom");
    if (use_odom_) {
      sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(declare_parameter<std::string>("odom_topic"), 50,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {RCLCPP_INFO_ONCE(get_logger(), "odom 받음"); on_odom(*m);});
    }
    pub_path_ = create_publisher<ar_msgs::msg::LanePath>(declare_parameter<std::string>("path_topic"), 10);
    pub_bev_ = create_publisher<ar_msgs::msg::BevGrid>(
      declare_parameter<std::string>("bev_topic"), rclcpp::QoS(1).transient_local());
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {return on_params(ps);});
    RCLCPP_INFO(get_logger(), "lane_planner 시작: camera_info 와 DA 마스크 대기");
  }

private:
  PlannerConfig declare_config()
  {
    PlannerConfig c;
    auto d = [this](const char * n) {return declare_parameter<double>(n);};
    c.cam_height = d("cam_height");
    c.cam_x = d("cam_x");
    c.cam_y = d("cam_y");
    c.cam_pitch_deg = d("cam_pitch_deg_topic");   // 공장 내부값과 짝 (ar_bringup/config/vehicle.yaml)
    c.lane_width = d("lane_width");
    c.bev_x_min = d("bev_x_min");
    c.bev_x_max = d("bev_x_max");
    c.bev_y_half = d("bev_y_half");
    c.bev_res = d("bev_res");
    c.band_n = declare_parameter<int>("band_n");
    c.band_crop = d("band_crop");
    c.band_min = declare_parameter<int>("band_min");
    c.band_min_fill = d("band_min_fill");
    c.comp_min_area = d("comp_min_area");
    c.fit_tol = d("fit_tol");
    c.width_alpha = d("width_alpha");
    c.jump_max = d("jump_max");
    c.conf_pred_min = d("conf_pred_min");
    c.conf_strong = d("conf_strong");
    c.conf_ring = d("conf_ring");
    c.ring_below = d("ring_below");
    c.ring_r0 = d("ring_r0");
    c.ring_dr = d("ring_dr");
    c.ring_min_area = d("ring_min_area");
    c.ring_touch = d("ring_touch");
    c.path_x_min = d("path_x_min");
    c.path_x_max = d("path_x_max");
    c.path_step = d("path_step");
    return c;
  }

  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & ps)
  {
    PlannerConfig c = planner_.config();
    for (const auto & p : ps) {
      const std::string & n = p.get_name();
      if (n == "band_n") {c.band_n = p.as_int();} else if (n == "band_min") {c.band_min = p.as_int();} else if (
        n == "mask_thr") {mask_thr_ = p.as_int();} else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE)
      {
        double * f = field(c, n);
        if (f) {*f = p.as_double();}
      }
    }
    const bool was_ready = planner_.ready();
    const auto before = was_ready ? planner_.bev().ground_h() : cv::Matx33d();
    planner_.set_config(c);
    if (planner_.ready() && (!was_ready || planner_.bev().ground_h() != before)) {
      announce_bev();
    }
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    return r;
  }

  static double * field(PlannerConfig & c, const std::string & n)
  {
    if (n == "cam_height") {return &c.cam_height;}
    if (n == "cam_x") {return &c.cam_x;}
    if (n == "cam_y") {return &c.cam_y;}
    if (n == "cam_pitch_deg_topic") {return &c.cam_pitch_deg;}
    if (n == "lane_width") {return &c.lane_width;}
    if (n == "bev_x_min") {return &c.bev_x_min;}
    if (n == "bev_x_max") {return &c.bev_x_max;}
    if (n == "bev_y_half") {return &c.bev_y_half;}
    if (n == "bev_res") {return &c.bev_res;}
    if (n == "band_crop") {return &c.band_crop;}
    if (n == "band_min_fill") {return &c.band_min_fill;}
    if (n == "comp_min_area") {return &c.comp_min_area;}
    if (n == "fit_tol") {return &c.fit_tol;}
    if (n == "width_alpha") {return &c.width_alpha;}
    if (n == "jump_max") {return &c.jump_max;}
    if (n == "conf_pred_min") {return &c.conf_pred_min;}
    if (n == "conf_strong") {return &c.conf_strong;}
    if (n == "conf_ring") {return &c.conf_ring;}
    if (n == "ring_below") {return &c.ring_below;}
    if (n == "ring_r0") {return &c.ring_r0;}
    if (n == "ring_dr") {return &c.ring_dr;}
    if (n == "ring_min_area") {return &c.ring_min_area;}
    if (n == "ring_touch") {return &c.ring_touch;}
    if (n == "path_x_min") {return &c.path_x_min;}
    if (n == "path_x_max") {return &c.path_x_max;}
    if (n == "path_step") {return &c.path_step;}
    return nullptr;
  }

  void on_info(const sensor_msgs::msg::CameraInfo & m)
  {
    if (m.k[0] <= 0.0) {return;}
    const CameraIntrinsics k{m.k[0], m.k[4], m.k[2], m.k[5], static_cast<int>(m.width), static_cast<int>(m.height)};
    if (!cam_ || cam_->fx != k.fx || cam_->fy != k.fy || cam_->cx != k.cx || cam_->cy != k.cy ||
      cam_->width != k.width || cam_->height != k.height)
    {
      cam_ = k;
      camera_dirty_ = true;
    }
  }

  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    double t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    if (t == 0.0) {t = now().seconds();}
    const auto & q = m.pose.pose.orientation;
    odom_.push(t, {m.pose.pose.position.x, m.pose.pose.position.y,
        std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))});
  }

  void on_mask(const sensor_msgs::msg::Image & m)
  {
    cv::Mat da;
    if (!to_mask(m, da)) {return;}
    if (!cam_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info 대기 중 (camera_info_topic 확인)");
      return;
    }
    if (camera_dirty_ || da.cols != mask_w_ || da.rows != mask_h_) {
      mask_w_ = da.cols;
      mask_h_ = da.rows;
      planner_.set_camera(*cam_, mask_w_, mask_h_);
      camera_dirty_ = false;
      announce_bev();
    }
    double t_img = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    if (t_img == 0.0) {t_img = now().seconds();}
    const auto r = planner_.plan(da, use_odom_ ? odom_.at(t_img) : std::nullopt);
    ar_msgs::msg::LanePath out;
    out.header.stamp = m.header.stamp;
    out.header.frame_id = "base_link";
    out.source = static_cast<uint8_t>(r.source);
    out.conf = static_cast<float>(r.conf);
    out.width = static_cast<float>(r.width);
    for (const auto & p : r.path) {
      out.x.push_back(static_cast<float>(p.x));
      out.y.push_back(static_cast<float>(p.y));
    }
    for (const auto & p : r.points) {
      out.band_x.push_back(static_cast<float>(p.x));
      out.band_y.push_back(static_cast<float>(p.y));
      out.band_source.push_back(static_cast<uint8_t>(p.source));
    }
    pub_path_->publish(out);
  }

  bool to_mask(const sensor_msgs::msg::Image & m, cv::Mat & out)
  {
    const std::string & e = m.encoding;
    int ch = 0;
    if (e == "mono8" || e == "8UC1") {ch = 1;} else if (e == "rgb8" || e == "bgr8" || e == "8UC3") {
      ch = 3;
    } else if (e == "rgba8" || e == "bgra8") {ch = 4;}
    if (ch == 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "지원하지 않는 마스크 encoding: %s", e.c_str());
      return false;
    }
    const cv::Mat img(m.height, m.width, CV_8UC(ch), const_cast<uint8_t *>(m.data.data()), m.step);
    cv::Mat gray;
    if (ch == 1) {gray = img;} else {
      std::vector<cv::Mat> planes;
      cv::split(img, planes);
      gray = cv::max(cv::max(planes[0], planes[1]), planes[2]);
    }
    out = gray > mask_thr_;
    return true;
  }

  void announce_bev()
  {
    const auto & b = planner_.bev();
    const auto & c = planner_.config();
    RCLCPP_INFO(get_logger(), "BEV 생성: 마스크 %dx%d, pitch %.2f°, h %.3fm", mask_w_, mask_h_, c.cam_pitch_deg,
      c.cam_height);
    ar_msgs::msg::BevGrid g;
    g.header.stamp = now();
    g.header.frame_id = "base_link";
    g.mask_width = mask_w_;
    g.mask_height = mask_h_;
    for (int i = 0; i < 9; ++i) {
      g.ground_h[i] = b.ground_h().val[i];
      g.grid_m[i] = b.grid_m().val[i];
    }
    g.rows = b.rows();
    g.cols = b.cols();
    g.x_min = b.x_min();
    g.x_max = b.x_max();
    g.y_half = b.y_half();
    g.res = b.res();
    pub_bev_->publish(g);
  }

  LanePlanner planner_;
  int mask_thr_ = 127;
  bool use_odom_ = true;
  ar_pose::OdomBuffer odom_{1.5};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  std::optional<CameraIntrinsics> cam_;
  bool camera_dirty_ = true;
  int mask_w_ = 0, mask_h_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_da_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Publisher<ar_msgs::msg::LanePath>::SharedPtr pub_path_;
  rclcpp::Publisher<ar_msgs::msg::BevGrid>::SharedPtr pub_bev_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LanePlannerNode>());
  rclcpp::shutdown();
  return 0;
}
