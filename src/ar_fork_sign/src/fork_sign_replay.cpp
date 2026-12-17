// 가상 주행: 실차 bag 을 fork_sign 노드에 녹화 시각대로 재생하고, M7 규칙(ForkVote: 점수 0.3 이상 sign_A/B 프레임, 먼저 6)으로
// "분류기 방식(/ar/perception/fork_signs)"과 "예전 방식(인지 검출 그대로)"의 확정 방향·시각을 비교한다.
//
// bag 의 /ar/mission_state, /ar/perception/detections 와 압축 영상(→ rgb8 로 풀어 /camera/color/image_raw)을 보낸다.
// --mirror: 영상과 검출 박스를 좌우로 뒤집는다 (B 주행 bag 으로 A 주행 흉내). 예전 방식 비교에서는 인지 sign_A/B 도 맞바꾼다.
// 확정 시각은 header.stamp 기준(M7 진입 후 초)이라 --rate 와 상관없다.
// 한계: --mirror 는 글자(거울 B)와 배경(노트북 흰 막대 등)까지 뒤집으므로 실물 A 의 증거가 아니다. 뒤집은 B 로 학습한 모델에는 유리하다.
//       --frames·--score 는 static_obstacle.yaml 의 fork_sign_frames(6)·kSignMinScore(0.3)와 맞춰 준다. M7 이 시작선에서
//       세던 수를 지우는 것(start_tracking)은 흉내 내지 않아 확정 시각이 조금 이르게 나올 수 있다.
//
// 먼저 노드:  ros2 run ar_fork_sign fork_sign_node --ros-args --params-file <fork_sign.yaml> -p model_path:=<onnx>
// 그다음:     ros2 run ar_fork_sign fork_sign_replay <bag 폴더> [--mirror] [--rate 1.0] [--frames 6] [--score 0.3]
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "ar_fork_sign/fork_sign_logic.hpp"
#include "ar_msgs/msg/detection_array.hpp"
#include "ar_msgs/msg/mission_state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rosbag2_cpp/reader.hpp"
#include "rosbag2_storage/storage_filter.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

using ar_fork_sign::Box;
using ar_fork_sign::ForkVote;
using ar_fork_sign::VoteResult;
using ar_msgs::msg::DetectionArray;
using ar_msgs::msg::MissionState;
using sensor_msgs::msg::CompressedImage;
using sensor_msgs::msg::Image;

namespace
{
const char * kMission = "/ar/mission_state";
const char * kDet = "/ar/perception/detections";
const char * kImg = "/camera/color/image_raw/compressed";

double stamp(const std_msgs::msg::Header & h) {return h.stamp.sec + h.stamp.nanosec * 1e-9;}

std::vector<Box> boxes(const DetectionArray & m)
{
  std::vector<Box> out;
  for (const auto & d : m.detections) {out.push_back(Box{d.class_id, d.class_name, d.score, d.x1, d.y1, d.x2, d.y2});}
  return out;
}

void mirror(DetectionArray & m)
{
  for (auto & d : m.detections) {
    const float x1 = d.x1;
    d.x1 = m.image_width - d.x2;
    d.x2 = m.image_width - x1;
    if (d.class_name == "sign_A") {d.class_name = "sign_B"; d.class_id = 2;} else if (d.class_name == "sign_B") {d.class_name = "sign_A"; d.class_id = 1;}
  }
}

template<class T>
T deserialize(const rosbag2_storage::SerializedBagMessage & bm)
{
  rclcpp::SerializedMessage sm(*bm.serialized_data);
  T msg;
  rclcpp::Serialization<T>().deserialize_message(&sm, &msg);
  return msg;
}

std::string fmt(const std::optional<VoteResult> & d, double m7)
{
  if (!d) {return "확정 못 함";}
  char buf[160];
  std::snprintf(buf, sizeof(buf), "%s 확정, M7 진입 후 %5.2f s (그때 A %d / B %d 프레임)",
    d->class_id == 1 ? "A" : "B", d->t - m7, d->n_a, d->n_b);
  return buf;
}
}  // namespace

int main(int argc, char ** argv)
{
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  if (args.size() < 2) {
    std::fprintf(stderr, "사용: fork_sign_replay <bag> [--mirror] [--rate 1.0] [--frames 6] [--score 0.3]\n");
    return 2;
  }
  const std::string bag = args[1];
  bool mir = false;
  double rate = 1.0;
  int frames = 6;
  float score = 0.3f;
  for (size_t i = 2; i < args.size(); ++i) {
    if (args[i] == "--mirror") {mir = true;}
    else if (args[i] == "--rate" && i + 1 < args.size()) {rate = std::atof(args[++i].c_str());}
    else if (args[i] == "--frames" && i + 1 < args.size()) {frames = std::atoi(args[++i].c_str());}
    else if (args[i] == "--score" && i + 1 < args.size()) {score = static_cast<float>(std::atof(args[++i].c_str()));}
  }

  auto node = std::make_shared<rclcpp::Node>("fork_sign_replay");
  auto pub_m = node->create_publisher<MissionState>(kMission, 10);
  auto pub_d = node->create_publisher<DetectionArray>(kDet, 10);
  auto pub_i = node->create_publisher<Image>("/camera/color/image_raw", rclcpp::SensorDataQoS());
  std::mutex mu;
  ForkVote vote_new(frames, score), vote_old(frames, score);
  int n_out = 0, n_a = 0, n_b = 0;
  auto sub = node->create_subscription<DetectionArray>("/ar/perception/fork_signs", 100,
    [&](DetectionArray::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lk(mu);
      ++n_out;
      for (const auto & d : m->detections) {(d.class_name == "sign_A" ? n_a : n_b)++;}
      vote_new.feed(boxes(*m), stamp(m->header));
    });
  rclcpp::executors::SingleThreadedExecutor ex;
  ex.add_node(node);
  std::thread spin([&ex] {ex.spin();});
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));

  rosbag2_cpp::Reader reader;
  rosbag2_storage::StorageOptions so;
  so.uri = bag;
  so.storage_id = "sqlite3";
  reader.open(so, rosbag2_cpp::ConverterOptions{"cdr", "cdr"});
  rosbag2_storage::StorageFilter filter;
  filter.topics = {kMission, kDet, kImg};
  reader.set_filter(filter);

  int64_t t0 = -1;
  auto w0 = std::chrono::steady_clock::now();
  bool in_m7 = false;
  double m7_start = 0.0;
  int n_det_m7 = 0, n_img = 0;
  double decode_ms = 0.0;
  while (reader.has_next() && rclcpp::ok()) {
    const auto bm = reader.read_next();
    if (t0 < 0) {t0 = bm->time_stamp; w0 = std::chrono::steady_clock::now();}
    std::this_thread::sleep_until(w0 + std::chrono::nanoseconds(static_cast<int64_t>((bm->time_stamp - t0) / rate)));
    if (bm->topic_name == kMission) {
      const auto m = deserialize<MissionState>(*bm);
      if (m.mission_id == 7 && !in_m7 && m7_start == 0.0) {m7_start = stamp(m.header);}
      in_m7 = m.mission_id == 7;
      pub_m->publish(m);
    } else if (bm->topic_name == kDet) {
      auto m = deserialize<DetectionArray>(*bm);
      if (mir) {mirror(m);}
      if (in_m7) {
        std::lock_guard<std::mutex> lk(mu);
        vote_old.feed(boxes(m), stamp(m.header));
        ++n_det_m7;
      }
      pub_d->publish(m);
    } else {
      const auto t_dec = std::chrono::steady_clock::now();
      const auto c = deserialize<CompressedImage>(*bm);
      cv::Mat bgr = cv::imdecode(cv::Mat(1, static_cast<int>(c.data.size()), CV_8UC1, const_cast<uint8_t *>(c.data.data())),
        cv::IMREAD_COLOR);
      if (bgr.empty()) {continue;}
      if (mir) {cv::flip(bgr, bgr, 1);}
      Image o;
      o.header = c.header;
      o.height = bgr.rows;
      o.width = bgr.cols;
      o.encoding = "rgb8";
      o.step = bgr.cols * 3;
      o.data.resize(o.step * o.height);
      cv::Mat rgb(bgr.rows, bgr.cols, CV_8UC3, o.data.data());
      cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
      decode_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_dec).count();
      ++n_img;
      pub_i->publish(o);
    }
  }
  std::this_thread::sleep_for(std::chrono::seconds(2));
  {
    std::lock_guard<std::mutex> lk(mu);
    std::printf("%s%s  (M7 검출 프레임 %d, 영상 %d장 평균 %.1f ms 풀기, fork_signs 받음 %d: sign_A %d, sign_B %d)\n",
      mir ? "[거울] " : "", bag.c_str(), n_det_m7, n_img, n_img ? decode_ms / n_img : 0.0, n_out, n_a, n_b);
    std::printf("  분류기 (fork_signs): %s\n", fmt(vote_new.decided(), m7_start).c_str());
    std::printf("  예전 (인지 그대로):  %s\n", fmt(vote_old.decided(), m7_start).c_str());
    if (vote_new.decided() && vote_old.decided()) {
      std::printf("  → 분류기가 %+.2f s 빨리 확정\n", vote_old.decided()->t - vote_new.decided()->t);
    }
  }
  ex.cancel();
  spin.join();
  rclcpp::shutdown();
  return 0;
}
