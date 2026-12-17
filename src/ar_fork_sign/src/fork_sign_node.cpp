// 갈림길 표지판 확인 노드. M7(3차선) 동안만 원본 영상·검출을 받아, 표지판류 후보를 원본에서 잘라 분류기(A/B/없음)로
// 확인하고 프레임당 최대 1개를 /ar/perception/fork_signs 로 낸다. M7(ar_static_obstacle)은 detections_topic 을 이 토픽으로 둔다.
// 모델을 못 읽으면 통과 모드: 인지의 sign_A·sign_B 검출을 그대로 낸다. 분류기가 있어도 그 프레임을 분류하지 못하면
// (짝 영상 없음·인코딩·추론 실패) 그 프레임만 통과 모드로 낸다. 분류기가 "없음"이라고 한 프레임은 빈 결과다(인지 오답을 막으려고).
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "ar_fork_sign/fork_sign_logic.hpp"
#include "ar_fork_sign/sign_classifier.hpp"
#include "ar_msgs/msg/detection.hpp"
#include "ar_msgs/msg/detection_array.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace ar_fork_sign
{

using ar_msgs::msg::Detection;
using ar_msgs::msg::DetectionArray;
using ar_msgs::msg::MissionState;
using sensor_msgs::msg::Image;

namespace
{
int64_t to_ns(const builtin_interfaces::msg::Time & t) {return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;}

std::string expand_home(const std::string & p)
{
  if (p.rfind("~/", 0) != 0) {return p;}
  const char * home = std::getenv("HOME");
  return (home ? std::string(home) : std::string()) + p.substr(1);
}
}  // namespace

class ForkSignNode : public rclcpp::Node
{
public:
  ForkSignNode()
  : Node("fork_sign"), images_(8)
  {
    mission_topic_ = declare_parameter<std::string>("mission_topic");
    det_topic_ = declare_parameter<std::string>("det_topic");
    image_topic_ = declare_parameter<std::string>("image_topic");
    const auto out_topic = declare_parameter<std::string>("out_topic");
    for (const int64_t m : declare_parameter<std::vector<int64_t>>("active_missions")) {active_.push_back(static_cast<int>(m));}
    classes_ = declare_parameter<std::vector<std::string>>("candidate_classes");
    min_score_ = static_cast<float>(declare_parameter<double>("candidate_min_score"));
    max_cand_ = static_cast<int>(declare_parameter<int64_t>("max_candidates"));
    crop_.margin = declare_parameter<double>("crop_margin");
    crop_.min_px = static_cast<int>(declare_parameter<int64_t>("crop_min_px"));
    input_size_ = static_cast<int>(declare_parameter<int64_t>("input_size"));
    min_prob_ = static_cast<float>(declare_parameter<double>("min_prob"));
    min_margin_ = static_cast<float>(declare_parameter<double>("min_margin"));
    images_ = StampBuffer<Image::ConstSharedPtr>(static_cast<size_t>(declare_parameter<int64_t>("image_buffer")));
    stamp_tol_ns_ = static_cast<int64_t>(declare_parameter<double>("stamp_tol") * 1e9);
    image_timeout_ = declare_parameter<double>("image_timeout");
    const auto model = expand_home(declare_parameter<std::string>("model_path"));
    const auto engine = expand_home(declare_parameter<std::string>("engine_path", ""));
    debug_on_ = declare_parameter<bool>("publish_debug");

    // TensorRT 엔진(GPU)이 있으면 그걸, 못 읽으면 ONNX(cv::dnn CPU), 둘 다 안 되면 통과 모드
    if (!engine.empty() && clf_.load(engine, input_size_)) {
      RCLCPP_INFO(get_logger(), "분류기 읽음 (%s): %s", clf_.backend().c_str(), engine.c_str());
    } else if (clf_.load(model, input_size_)) {
      if (!engine.empty()) {RCLCPP_WARN(get_logger(), "TensorRT 엔진을 못 읽음 (%s) → ONNX 로", engine.c_str());}
      RCLCPP_INFO(get_logger(), "분류기 읽음 (%s): %s", clf_.backend().c_str(), model.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "분류기를 못 읽음 (%s) → 통과 모드: 인지의 sign_A·sign_B 를 그대로 낸다", model.c_str());
    }
    pub_ = create_publisher<DetectionArray>(out_topic, 10);
    if (debug_on_) {pub_debug_ = create_publisher<Image>("~/debug", 1);}
    sub_mission_ = create_subscription<MissionState>(mission_topic_, 10,
      [this](MissionState::ConstSharedPtr m) {on_mission(*m);});
    // 현장 튜닝: 고르기·후보·크롭 값은 ros2 param set 으로 바로 바뀐다 (토픽·모델·버퍼 크기는 다시 시작해야 함)
    param_cb_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & ps) {return on_params(ps);});
  }

private:
  rcl_interfaces::msg::SetParametersResult on_params(const std::vector<rclcpp::Parameter> & ps)
  {
    rcl_interfaces::msg::SetParametersResult res;
    res.successful = true;
    for (const auto & p : ps) {
      const auto & n = p.get_name();
      if (n == "min_prob" || n == "min_margin" || n == "candidate_min_score" || n == "crop_margin") {
        const double v = p.as_double();
        if (v < 0.0 || v > 1.0) {res.successful = false; res.reason = n + " 는 0~1"; return res;}
      } else if (n == "max_candidates" || n == "crop_min_px") {
        if (p.as_int() < 1) {res.successful = false; res.reason = n + " 는 1 이상"; return res;}
      } else if (n == "stamp_tol") {
        if (p.as_double() < 0.0) {res.successful = false; res.reason = "stamp_tol 은 0 이상"; return res;}
      }
    }
    for (const auto & p : ps) {
      const auto & n = p.get_name();
      if (n == "min_prob") {min_prob_ = static_cast<float>(p.as_double());}
      else if (n == "min_margin") {min_margin_ = static_cast<float>(p.as_double());}
      else if (n == "candidate_min_score") {min_score_ = static_cast<float>(p.as_double());}
      else if (n == "crop_margin") {crop_.margin = p.as_double();}
      else if (n == "max_candidates") {max_cand_ = static_cast<int>(p.as_int());}
      else if (n == "crop_min_px") {crop_.min_px = static_cast<int>(p.as_int());}
      else if (n == "stamp_tol") {stamp_tol_ns_ = static_cast<int64_t>(p.as_double() * 1e9);}
      else {continue;}
      RCLCPP_INFO(get_logger(), "파라미터 %s = %s", n.c_str(), p.value_to_string().c_str());
    }
    return res;
  }

  void on_mission(const MissionState & m)
  {
    // 팀 규칙: 자기 미션 번호 + RUN_DRIVING 일 때만 (출발 대기 중에는 영상·분류기를 돌리지 않는다)
    const bool on = m.run_state == MissionState::RUN_DRIVING &&
      std::find(active_.begin(), active_.end(), static_cast<int>(m.mission_id)) != active_.end();
    if (on == (sub_det_ != nullptr)) {return;}
    if (on) {
      images_.clear();
      pending_.reset();
      have_image_ = false;
      n_sign_ = n_pass_ = n_miss_ = 0;
      active_id_ = m.mission_id;
      if (clf_.loaded()) {   // 통과 모드면 원본 영상이 필요 없다
        sub_image_ = create_subscription<Image>(image_topic_, rclcpp::SensorDataQoS(),
          [this](Image::ConstSharedPtr im) {on_image(im);});
      }
      // 검출은 가장 최근 것만: 분류가 밀려도 오래된 검출(짝 영상이 이미 버퍼에서 빠진)을 붙잡지 않는다
      sub_det_ = create_subscription<DetectionArray>(det_topic_, rclcpp::QoS(1),
        [this](DetectionArray::ConstSharedPtr d) {on_detections(*d);});
      RCLCPP_INFO(get_logger(), "미션 %u: 표지판 확인 켬 (%s)", m.mission_id, clf_.loaded() ? "분류기" : "통과 모드");
    } else {
      sub_image_.reset();
      sub_det_.reset();
      images_.clear();   // 다시 켜질 때 예전 영상과 짝짓지 않게
      pending_.reset();
      RCLCPP_INFO(get_logger(), "미션 %u 끝: 표지판 확인 끔 (분류기로 확인 %d 프레임, 짝 영상 못 찾아 비운 프레임 %d, "
        "통과 모드로 대신 낸 프레임 %d)", active_id_, n_sign_, n_miss_, n_pass_);
    }
  }

  // 영상이 오면 버퍼에 넣고, 그 영상을 기다리던 검출이 있으면 지금 분류한다 (검출은 작아서 큰 영상보다 먼저 도착할 수 있다)
  void on_image(const Image::ConstSharedPtr & im)
  {
    const int64_t st = to_ns(im->header.stamp);
    images_.push(st, im);
    have_image_ = true;
    last_image_ = std::chrono::steady_clock::now();
    if (pending_ && std::llabs(to_ns(pending_->header.stamp) - st) <= stamp_tol_ns_) {
      const DetectionArray d = *pending_;
      pending_.reset();
      classify_with(d, *im);
    }
  }

  // 영상이 image_timeout 넘게 안 오면 (토픽 이름 오류·카메라 끊김) 분류를 못 한다
  bool image_stream_dead() const
  {
    return !have_image_ ||
           std::chrono::duration<double>(std::chrono::steady_clock::now() - last_image_).count() > image_timeout_;
  }

  // 기다리던 검출을 짝 영상 없이 끝낸다: 그 프레임은 빈 결과 (M7 은 그 프레임을 세지 않는다)
  void drop_pending()
  {
    if (!pending_) {return;}
    DetectionArray out;
    out.header = pending_->header;
    out.image_width = pending_->image_width;
    out.image_height = pending_->image_height;
    pub_->publish(out);
    ++n_miss_;
    pending_.reset();
  }

  // 분류를 못 하는 상황 (영상이 아예 안 옴·인코딩·크기 0·추론 실패): 인지의 sign_A/B 를 그대로 낸다. M7 이 표지판을 통째로 못 받지 않게
  void publish_passthrough(DetectionArray & out, const std::vector<Box> & boxes, const char * why)
  {
    for (const auto & b : passthrough(boxes)) {out.detections.push_back(to_msg(b, b.class_id, b.class_name, b.score));}
    pub_->publish(out);
    ++n_pass_;
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "분류 못 함 (%s) → 이 프레임은 인지 sign_A/B 그대로 (누적 %d)", why, n_pass_);
  }

  static DetectionArray empty_like(const DetectionArray & d)
  {
    DetectionArray out;
    out.header = d.header;
    out.image_width = d.image_width;
    out.image_height = d.image_height;
    return out;
  }

  static std::vector<Box> to_boxes(const DetectionArray & d)
  {
    std::vector<Box> boxes;
    boxes.reserve(d.detections.size());
    for (const auto & o : d.detections) {boxes.push_back(Box{o.class_id, o.class_name, o.score, o.x1, o.y1, o.x2, o.y2});}
    return boxes;
  }

  void on_detections(const DetectionArray & d)
  {
    DetectionArray out = empty_like(d);
    const auto boxes = to_boxes(d);
    if (!clf_.loaded()) {
      for (const auto & b : passthrough(boxes)) {out.detections.push_back(to_msg(b, b.class_id, b.class_name, b.score));}
      pub_->publish(out);
      return;
    }
    drop_pending();   // 앞 프레임이 아직 짝 영상을 못 만났으면 그 프레임은 비운다 (검출은 한 번에 하나만 기다린다)
    if (select_candidates(boxes, classes_, min_score_, max_cand_).empty()) {pub_->publish(out); return;}
    if (d.image_width == 0 || d.image_height == 0) {publish_passthrough(out, boxes, "검출 image_width/height 0"); return;}
    const auto im = images_.find(to_ns(d.header.stamp), stamp_tol_ns_);
    if (im) {classify_with(d, **im); return;}
    if (image_stream_dead()) {publish_passthrough(out, boxes, "영상이 안 옴"); return;}
    pending_ = d;   // 짝 영상이 곧 올 것: 영상이 오면 on_image 에서 분류
  }

  // 검출 d 와 같은 stamp 영상 img 로 분류해 1개(또는 빈 결과)를 낸다
  void classify_with(const DetectionArray & d, const Image & img)
  {
    DetectionArray out = empty_like(d);
    const auto boxes = to_boxes(d);
    const auto cand = select_candidates(boxes, classes_, min_score_, max_cand_);
    if (cand.empty()) {pub_->publish(out); return;}
    const bool rgb = img.encoding == "rgb8";
    if (!rgb && img.encoding != "bgr8") {publish_passthrough(out, boxes, "영상 인코딩이 rgb8·bgr8 아님"); return;}
    const cv::Mat src(img.height, img.width, CV_8UC3, const_cast<uint8_t *>(img.data.data()), img.step);
    std::vector<cv::Mat> gray;
    for (const int i : cand) {
      const Rect r = crop_rect(boxes[i], d.image_width, d.image_height, src.cols, src.rows, crop_);
      gray.push_back(preprocess(src(cv::Rect(r.x, r.y, r.w, r.h)), rgb, input_size_));
    }
    const auto probs = clf_.classify(gray);
    if (probs.size() != gray.size()) {publish_passthrough(out, boxes, "분류기 추론 실패"); return;}
    const Pick p = pick_sign(probs, min_prob_, min_margin_);
    if (p.index >= 0) {
      const Box & b = boxes[cand[p.index]];
      out.detections.push_back(to_msg(b, p.class_id, p.class_id == Detection::SIGN_A ? "sign_A" : "sign_B", p.prob));
      ++n_sign_;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "표지판 %s %.2f (후보 %zu, 인지 %s %.2f)",
        p.class_id == Detection::SIGN_A ? "A" : "B", p.prob, cand.size(), b.class_name.c_str(), b.score);
    }
    pub_->publish(out);
    if (debug_on_) {publish_debug(d, gray, probs);}
  }

  static Detection to_msg(const Box & b, int class_id, const std::string & name, float score)
  {
    Detection o;
    o.class_id = static_cast<uint8_t>(class_id);
    o.class_name = name;
    o.score = score;
    o.x1 = b.x1;
    o.y1 = b.y1;
    o.x2 = b.x2;
    o.y2 = b.y2;
    return o;
  }

  // 후보 크롭(분류기 입력)을 가로로 붙이고 위에 A/B/없음 확률
  void publish_debug(const DetectionArray & d, const std::vector<cv::Mat> & gray, const std::vector<Probs> & probs)
  {
    std::vector<cv::Mat> tiles;
    for (size_t i = 0; i < gray.size(); ++i) {
      cv::Mat t;
      cv::cvtColor(gray[i], t, cv::COLOR_GRAY2BGR);
      cv::resize(t, t, cv::Size(160, 160), 0, 0, cv::INTER_NEAREST);
      char buf[64];
      std::snprintf(buf, sizeof(buf), "A%.2f B%.2f N%.2f", probs[i].a, probs[i].b, probs[i].none);
      cv::putText(t, buf, cv::Point(2, 14), cv::FONT_HERSHEY_SIMPLEX, 0.4, cv::Scalar(0, 255, 255), 1);
      tiles.push_back(t);
    }
    cv::Mat all;
    cv::hconcat(tiles, all);
    Image m;
    m.header = d.header;
    m.height = all.rows;
    m.width = all.cols;
    m.encoding = "bgr8";
    m.step = all.cols * 3;
    m.data.assign(all.data, all.data + all.total() * 3);
    pub_debug_->publish(m);
  }

  std::string mission_topic_, det_topic_, image_topic_;
  std::vector<int> active_;
  std::vector<std::string> classes_;
  float min_score_ = 0.05f, min_prob_ = 0.6f, min_margin_ = 0.2f;
  int max_cand_ = 5, input_size_ = 96;
  CropParams crop_{0.3, 64};
  StampBuffer<Image::ConstSharedPtr> images_;
  int64_t stamp_tol_ns_ = 5000000;
  bool debug_on_ = false;
  int n_sign_ = 0, n_pass_ = 0, n_miss_ = 0;
  uint8_t active_id_ = 0;
  std::optional<DetectionArray> pending_;   // 짝 영상을 기다리는 검출 (한 개)
  bool have_image_ = false;
  std::chrono::steady_clock::time_point last_image_;
  double image_timeout_ = 0.5;
  SignClassifier clf_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Publisher<DetectionArray>::SharedPtr pub_;
  rclcpp::Publisher<Image>::SharedPtr pub_debug_;
  rclcpp::Subscription<MissionState>::SharedPtr sub_mission_;
  rclcpp::Subscription<Image>::SharedPtr sub_image_;
  rclcpp::Subscription<DetectionArray>::SharedPtr sub_det_;
};

}  // namespace ar_fork_sign

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ar_fork_sign::ForkSignNode>());
  rclcpp::shutdown();
  return 0;
}
