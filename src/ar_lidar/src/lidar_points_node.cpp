// lidar_points 노드: /scan 을 base_link 점으로 옮겨 PointCloud2 로 낸다.
// 변환은 scan_to_base, 여기서는 토픽·파라미터만 잇는다.
//
// 구독  scan_topic    sensor_msgs/LaserScan
// 발행  points_topic  sensor_msgs/PointCloud2, frame_id = base_link, 필드 x y z range (float32, z = 0)
//
// 장착값은 실행 중 바꿀 수 있다 (rqt_reconfigure 슬라이더 또는 ros2 param set /lidar_points lidar_x 0.2).
// 바꿀 때마다 config 에 붙여 넣을 줄을 로그로 남긴다. 파일은 자동으로 고치지 않는다.
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "ar_lidar/lidar_points.hpp"

using ar_lidar::BasePoint;
using ar_lidar::LidarMount;
using ar_lidar::RangeLimit;

namespace
{
// step 은 0 (제한 없음): rclcpp 는 값이 from_value + n·step 에 정확히 걸려야 받는데, 부동소수 오차로 0.0 같은 값도 거부한다
rcl_interfaces::msg::ParameterDescriptor slider(double lo, double hi, const std::string & text)
{
  rcl_interfaces::msg::ParameterDescriptor d;
  d.description = text;
  rcl_interfaces::msg::FloatingPointRange r;
  r.from_value = lo;
  r.to_value = hi;
  r.step = 0.0;
  d.floating_point_range.push_back(r);
  return d;
}

sensor_msgs::msg::PointField field(const std::string & name, uint32_t offset)
{
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = sensor_msgs::msg::PointField::FLOAT32;
  f.count = 1;
  return f;
}
}  // namespace

class LidarPointsNode : public rclcpp::Node
{
public:
  LidarPointsNode()
  : Node("lidar_points")
  {
    frame_id_ = declare_parameter<std::string>("frame_id");
    mount_.x = declare_parameter<double>("lidar_x", slider(-0.20, 0.50, "뒷바퀴 축 중앙 → 라이다 회전축 [m], 전방 +"));
    mount_.y = declare_parameter<double>("lidar_y", slider(-0.15, 0.15, "라이다 좌우 [m], 왼쪽 +"));
    mount_.yaw_deg = declare_parameter<double>("lidar_yaw_deg", slider(-15.0, 15.0, "라이다 yaw [deg], CCW +"));
    limit_.min = declare_parameter<double>("range_min");
    limit_.max = declare_parameter<double>("range_max");

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(declare_parameter<std::string>("points_topic"), 10);
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      declare_parameter<std::string>("scan_topic"), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {on_scan(*m);});
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & ps) {return on_params(ps);});
    RCLCPP_INFO(get_logger(), "lidar_points 시작: %s → %s (%s), 장착 x=%.3f y=%.3f yaw=%.2f°",
      sub_->get_topic_name(), pub_->get_topic_name(), frame_id_.c_str(), mount_.x, mount_.y, mount_.yaw_deg);
  }

private:
  void on_scan(const sensor_msgs::msg::LaserScan & m)
  {
    const auto pts = ar_lidar::scan_to_base(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
      mount_, limit_);
    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp = m.header.stamp;
    out.header.frame_id = frame_id_;
    out.height = 1;
    out.width = static_cast<uint32_t>(pts.size());
    out.fields = {field("x", 0), field("y", 4), field("z", 8), field("range", 12)};
    out.is_bigendian = false;
    out.point_step = 16;
    out.row_step = out.point_step * out.width;
    out.is_dense = true;
    out.data.resize(out.row_step);
    uint8_t * p = out.data.data();
    for (const auto & q : pts) {
      const float v[4] = {q.x, q.y, 0.0f, q.range};
      std::memcpy(p, v, sizeof(v));
      p += sizeof(v);
    }
    pub_->publish(out);
  }

  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & ps)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    LidarMount m = mount_;
    RangeLimit l = limit_;
    bool mount_changed = false;
    for (const auto & p : ps) {
      const auto & n = p.get_name();
      if (n == "lidar_x") {m.x = p.as_double(); mount_changed = true;}
      else if (n == "lidar_y") {m.y = p.as_double(); mount_changed = true;}
      else if (n == "lidar_yaw_deg") {m.yaw_deg = p.as_double(); mount_changed = true;}
      else if (n == "range_min") {l.min = p.as_double();}
      else if (n == "range_max") {l.max = p.as_double();}
      else if (n == "frame_id" || n == "scan_topic" || n == "points_topic") {
        res.successful = false;
        res.reason = n + " 는 실행 중 바꿀 수 없다";
        return res;
      }
    }
    if (l.min < 0.0 || l.max <= l.min) {
      res.successful = false;
      res.reason = "range_min < range_max 이어야 한다";
      return res;
    }
    mount_ = m;
    limit_ = l;
    if (mount_changed) {
      RCLCPP_INFO(get_logger(), "장착값 변경 → config/lidar_points.yaml 에 반영: lidar_x: %.3f  lidar_y: %.3f  lidar_yaw_deg: %.2f",
        mount_.x, mount_.y, mount_.yaw_deg);
    }
    return res;
  }

  std::string frame_id_;
  LidarMount mount_{};
  RangeLimit limit_{};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarPointsNode>());
  rclcpp::shutdown();
  return 0;
}
