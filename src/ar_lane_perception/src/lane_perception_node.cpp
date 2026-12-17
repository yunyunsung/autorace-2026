// lane_perception 노드: 카메라 영상 → 주행 가능 영역(da)·차선(ll) 마스크. 추론은 TrtSegmenter, 여기서는 토픽·파라미터만.
//
// 구독  input_topic    sensor_msgs/Image (rgb8 / bgr8, 16:9. 640x360 이 아니면 INTER_AREA 로 줄임)
// 발행  da_topic       sensor_msgs/Image mono8 640x360 (0/255, 입력 header 그대로 → 영상과 stamp 로 짝지을 수 있음)
//       ll_topic       같은 형식
//       sl_topic       같은 형식, 흰 가로선 (엔진에 sl_prob 출력이 있을 때만: hybridnets_mt_v2·v3·v3real 새 export. ar_parking 시작선용)
//       overlay_topic  sensor_msgs/Image bgr8 (publish_overlay 일 때만, 디버그)
//       det_topic      ar_msgs/DetectionArray (엔진에 det_boxes·det_scores 출력이 있을 때만: multitask 새 export.
//                      박스는 640x360 영상 좌표, 입력 header 그대로. 신호등·표지판 미션이 쓴다)
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "ar_msgs/msg/detection_array.hpp"

#include "ar_lane_perception/trt_segmenter.hpp"

using ar_lane_perception::Detection;
using ar_lane_perception::SegmenterConfig;
using ar_lane_perception::TrtSegmenter;
using sensor_msgs::msg::Image;

namespace
{
double now_ms()
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string expand_home(const std::string & p)
{
  const char * home = std::getenv("HOME");
  return p.rfind("~/", 0) == 0 && home ? std::string(home) + p.substr(1) : p;
}
}  // namespace

class LanePerceptionNode : public rclcpp::Node
{
public:
  LanePerceptionNode()
  : Node("lane_perception_node")
  {
    const std::string model = declare_parameter<std::string>("model");
    SegmenterConfig c;
    c.engine_path = expand_home(declare_parameter<std::string>("engine_dir")) + "/" + model + "_fp16.engine";
    c.input_tensor = declare_parameter<std::string>("input_tensor");
    c.da_tensor = declare_parameter<std::string>("da_tensor");
    c.ll_tensor = declare_parameter<std::string>("ll_tensor");
    c.spec.width = declare_parameter<int>("in_width");
    c.spec.height = declare_parameter<int>("in_height");
    c.spec.pad = declare_parameter<int>("pad");
    c.spec.pad_value = static_cast<uint8_t>(declare_parameter<int>("pad_value"));
    c.spec.rgb = declare_parameter<bool>("models." + model + ".rgb");
    c.spec.norm = declare_parameter<bool>("models." + model + ".norm");
    const auto mean = declare_parameter<std::vector<double>>("imagenet_mean");
    const auto std_ = declare_parameter<std::vector<double>>("imagenet_std");
    for (int i = 0; i < 3; ++i) {
      c.spec.mean[i] = static_cast<float>(mean.at(i));
      c.spec.std[i] = static_cast<float>(std_.at(i));
    }
    c.da_thresh = static_cast<float>(declare_parameter<double>("da_thresh"));
    c.ll_thresh = static_cast<float>(declare_parameter<double>("ll_thresh"));
    c.sl_tensor = declare_parameter<std::string>("sl_tensor");
    c.sl_thresh = static_cast<float>(declare_parameter<double>("sl_thresh"));
    c.det_boxes_tensor = declare_parameter<std::string>("det_boxes_tensor");
    c.det_scores_tensor = declare_parameter<std::string>("det_scores_tensor");
    c.det.score_thresh = static_cast<float>(declare_parameter<double>("det_score_thresh"));
    c.det.iou_thresh = static_cast<float>(declare_parameter<double>("det_iou_thresh"));
    c.det.max_dets = declare_parameter<int>("det_max");
    for (const int64_t k : declare_parameter<std::vector<int64_t>>("det_ignore_classes")) {
      c.det.ignore_classes.push_back(static_cast<int>(k));
    }
    c.det.pad = c.spec.pad;
    c.det.width = c.spec.width;
    c.det.height = c.spec.height;
    class_names_ = declare_parameter<std::vector<std::string>>("det_class_names");
    // 모델마다 검출 칸 뜻이 다를 수 있다 (v4: 1번 fork_sign, 2번 비움). 있으면 이 모델 이름표를 쓴다
    const auto per_model = declare_parameter<std::vector<std::string>>(
      "det_class_names_by_model." + model, std::vector<std::string>{});
    if (!per_model.empty()) {class_names_ = per_model;}
    seg_ = std::make_unique<TrtSegmenter>(c);

    allow_mismatch_ = declare_parameter<bool>("allow_aspect_mismatch");
    overlay_on_ = declare_parameter<bool>("publish_overlay");
    const std::string timing = declare_parameter<std::string>("timing_csv");
    if (!timing.empty()) {
      timing_ = std::fopen(timing.c_str(), "w");
      if (timing_) {
        std::fprintf(timing_, "wall,transport,decode,resize,preprocess,infer,postprocess,overlay,publish,total\n");
      }
    }
    const rclcpp::QoS out(1);
    pub_da_ = create_publisher<Image>(declare_parameter<std::string>("da_topic"), out);
    pub_ll_ = create_publisher<Image>(declare_parameter<std::string>("ll_topic"), out);
    const std::string sl_topic = declare_parameter<std::string>("sl_topic");
    if (seg_->has_sl()) {pub_sl_ = create_publisher<Image>(sl_topic, out);}
    const std::string det_topic = declare_parameter<std::string>("det_topic");
    if (seg_->has_det()) {pub_det_ = create_publisher<ar_msgs::msg::DetectionArray>(det_topic, out);}
    pub_overlay_ = create_publisher<Image>(declare_parameter<std::string>("overlay_topic"), out);
    const std::string input = declare_parameter<std::string>("input_topic");
    sub_ = create_subscription<Image>(input, rclcpp::SensorDataQoS().keep_last(1),
        [this](Image::ConstSharedPtr m) {on_image(*m);});
    RCLCPP_INFO(get_logger(), "ready: model=%s backend=trt topic=%s", model.c_str(), input.c_str());
    if (seg_->has_sl()) {
      RCLCPP_INFO(get_logger(), "흰 가로선 출력 있음 → %s (ar_parking 시작선)", sl_topic.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "엔진에 %s 출력이 없음 → %s 안 냄. 주차(tape_source: mask)는 시작선을 못 잡는다. "
        "multitask 엔진(hybridnets_mt_v2·v3·v3real)이면 다시 export: python -m lane_model.export_trt --model %s",
        c.sl_tensor.c_str(), sl_topic.c_str(), model.c_str());
    }
    if (seg_->has_det()) {
      RCLCPP_INFO(get_logger(), "검출 출력 있음 → %s (앵커 %d, 클래스 %d, 점수 > %.2f)", det_topic.c_str(),
        seg_->det_anchors(), seg_->det_classes(), c.det.score_thresh);
      if (static_cast<int>(class_names_.size()) != seg_->det_classes()) {
        RCLCPP_WARN(get_logger(), "det_class_names %zu 개 ≠ 엔진 클래스 %d 개 → 이름이 틀릴 수 있음",
          class_names_.size(), seg_->det_classes());
      }
    } else {
      RCLCPP_WARN(get_logger(), "엔진에 %s·%s 출력이 없음 → %s 안 냄 (신호등·표지판 검출 없음). "
        "multitask 엔진이면 다시 export: python -m lane_model.export_trt --model %s", c.det_boxes_tensor.c_str(),
        c.det_scores_tensor.c_str(), det_topic.c_str(), model.c_str());
    }
  }

  ~LanePerceptionNode() override
  {
    if (timing_) {std::fclose(timing_);}
  }

private:
  void on_image(const Image & m)
  {
    const double t0 = now_ms();
    const double wall = now().seconds();
    const double transport = wall - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9);
    bool rgb;
    if (m.encoding == "rgb8") {rgb = true;} else if (m.encoding == "bgr8") {rgb = false;} else {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "unsupported encoding: %s", m.encoding.c_str());
      return;
    }
    const auto & s = seg_->config().spec;
    const cv::Mat src(m.height, m.width, CV_8UC3, const_cast<uint8_t *>(m.data.data()), m.step);
    if (std::abs(static_cast<double>(m.width) / m.height - static_cast<double>(s.width) / s.height) > 0.01) {
      if (!allow_mismatch_) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
          "input %ux%u is not 16:9, training input is. Skipping (allow_aspect_mismatch=false).", m.width, m.height);
        return;
      }
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 30000, "input %ux%u squashed to %dx%d: accuracy is not valid",
        m.width, m.height, s.width, s.height);
    }
    const double t1 = now_ms();
    cv::Mat buf = seg_->input_buffer();          // pinned 메모리에 바로 줄여 넣는다
    if (src.cols == s.width && src.rows == s.height) {
      src.copyTo(buf);
    } else {
      cv::resize(src, buf, buf.size(), 0, 0, cv::INTER_AREA);
    }
    const double t2 = now_ms();
    cv::Mat da, ll, sl;
    std::vector<Detection> dets;
    seg_->run(buf, rgb, da, ll, timing_ != nullptr, pub_sl_ ? &sl : nullptr, pub_det_ ? &dets : nullptr);
    const double t5 = now_ms();
    cv::Mat overlay;
    if (overlay_on_) {overlay = draw_overlay(buf, rgb, da, ll);}
    const double t6 = now_ms();
    pub_da_->publish(to_msg(da, "mono8", m.header));
    pub_ll_->publish(to_msg(ll, "mono8", m.header));
    if (pub_sl_ && !sl.empty()) {pub_sl_->publish(to_msg(sl, "mono8", m.header));}
    if (pub_det_) {pub_det_->publish(to_det_msg(dets, m.header, s.width, s.height));}
    if (!overlay.empty()) {pub_overlay_->publish(to_msg(overlay, "bgr8", m.header));}
    const double t7 = now_ms();
    if (timing_) {
      const auto & tm = seg_->timing();
      std::fprintf(timing_, "%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", wall, transport * 1000.0, 0.0,
        t2 - t1, tm.preprocess, tm.infer, tm.postprocess, t6 - t5, t7 - t6, t7 - t0);
      std::fflush(timing_);
    }
  }

  static Image to_msg(const cv::Mat & img, const char * encoding, const std_msgs::msg::Header & header)
  {
    Image m;
    m.header = header;
    m.height = img.rows;
    m.width = img.cols;
    m.encoding = encoding;
    m.step = img.cols * img.elemSize();
    m.data.assign(img.data, img.data + img.total() * img.elemSize());
    return m;
  }

  ar_msgs::msg::DetectionArray to_det_msg(
    const std::vector<Detection> & dets, const std_msgs::msg::Header & header, int width, int height) const
  {
    ar_msgs::msg::DetectionArray a;
    a.header = header;
    a.image_width = static_cast<uint16_t>(width);
    a.image_height = static_cast<uint16_t>(height);
    a.detections.reserve(dets.size());
    for (const auto & d : dets) {
      ar_msgs::msg::Detection o;
      o.class_id = static_cast<uint8_t>(d.class_id);
      o.class_name = d.class_id < static_cast<int>(class_names_.size()) ? class_names_[d.class_id] : "";
      o.score = d.score;
      o.x1 = d.x1;
      o.y1 = d.y1;
      o.x2 = d.x2;
      o.y2 = d.y2;
      a.detections.push_back(o);
    }
    return a;
  }

  static cv::Mat draw_overlay(const cv::Mat & img, bool rgb, const cv::Mat & da, const cv::Mat & ll)
  {
    cv::Mat bgr;
    if (rgb) {cv::cvtColor(img, bgr, cv::COLOR_RGB2BGR);} else {bgr = img.clone();}
    cv::Mat out = bgr.clone();
    out.setTo(cv::Scalar(0, 255, 0), da);
    out.setTo(cv::Scalar(0, 0, 255), ll);
    cv::addWeighted(bgr, 0.55, out, 0.45, 0.0, out);
    return out;
  }

  std::unique_ptr<TrtSegmenter> seg_;
  std::vector<std::string> class_names_;
  rclcpp::Publisher<ar_msgs::msg::DetectionArray>::SharedPtr pub_det_;
  bool allow_mismatch_ = false, overlay_on_ = false;
  std::FILE * timing_ = nullptr;
  rclcpp::Publisher<Image>::SharedPtr pub_da_, pub_ll_, pub_sl_, pub_overlay_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LanePerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
