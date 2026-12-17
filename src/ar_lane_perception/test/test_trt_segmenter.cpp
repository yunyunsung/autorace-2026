// TrtSegmenter 테스트: 실제 엔진으로 검증 프레임 3장을 돌려 옛 Python 인지 노드 마스크와 비교 (make_fixtures.py).
// 엔진은 저장소 밖(engine_dir)에 있어서, 없으면 건너뛴다.
#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <string>

#include "ar_lane_perception/trt_segmenter.hpp"

using ar_lane_perception::SegmenterConfig;
using ar_lane_perception::TrtSegmenter;

namespace
{
const std::string kDir = TEST_DIR;
const YAML::Node kParams = YAML::LoadFile(kDir + "/../config/lane_perception.yaml")["/**"]["ros__parameters"];
const char * kFrames[] = {"f0000", "f0210", "f0420"};

std::string expand_home(const std::string & p)
{
  return p.rfind("~/", 0) == 0 ? std::string(std::getenv("HOME")) + p.substr(1) : p;
}

// 패키지 YAML 을 그대로 읽는다 (노드와 같은 설정)
SegmenterConfig load_yaml(const std::string & model)
{
  const YAML::Node & p = kParams;
  SegmenterConfig c;
  c.engine_path = expand_home(p["engine_dir"].as<std::string>()) + "/" + model + "_fp16.engine";
  c.input_tensor = p["input_tensor"].as<std::string>();
  c.da_tensor = p["da_tensor"].as<std::string>();
  c.ll_tensor = p["ll_tensor"].as<std::string>();
  c.spec.width = p["in_width"].as<int>();
  c.spec.height = p["in_height"].as<int>();
  c.spec.pad = p["pad"].as<int>();
  c.spec.pad_value = static_cast<uint8_t>(p["pad_value"].as<int>());
  c.spec.rgb = p["models"][model]["rgb"].as<bool>();
  c.spec.norm = p["models"][model]["norm"].as<bool>();
  for (int i = 0; i < 3; ++i) {
    c.spec.mean[i] = p["imagenet_mean"][i].as<float>();
    c.spec.std[i] = p["imagenet_std"][i].as<float>();
  }
  c.da_thresh = p["da_thresh"].as<float>();
  c.ll_thresh = p["ll_thresh"].as<float>();
  c.sl_tensor = p["sl_tensor"].as<std::string>();
  c.sl_thresh = p["sl_thresh"].as<float>();
  return c;
}

size_t diff_pixels(const cv::Mat & a, const std::string & png)
{
  const cv::Mat ref = cv::imread(kDir + "/data/" + png, cv::IMREAD_GRAYSCALE);
  EXPECT_FALSE(ref.empty()) << png;
  EXPECT_EQ(a.size(), ref.size());
  return static_cast<size_t>(cv::countNonZero(a != ref));
}

void check_model(const std::string & model)
{
  const SegmenterConfig cfg = load_yaml(model);
  if (!std::filesystem::exists(cfg.engine_path)) {
    GTEST_SKIP() << "엔진 없음: " << cfg.engine_path;
  }
  TrtSegmenter seg(cfg);
  for (const char * f : kFrames) {
    SCOPED_TRACE(model + " " + f);
    const cv::Mat bgr = cv::imread(kDir + "/data/" + f + ".png");
    ASSERT_FALSE(bgr.empty());
    cv::Mat da, ll;
    seg.run(bgr, false, da, ll);
    const size_t d_da = diff_pixels(da, model + "_" + f + "_da.png");
    const size_t d_ll = diff_pixels(ll, model + "_" + f + "_ll.png");
    std::printf("  %s %s: Python 과 다른 픽셀 da %zu, ll %zu\n", model.c_str(), f, d_da, d_ll);
    // 같은 엔진·같은 전처리라 같아야 한다. FP16 엔진 실행 순서 차이로 경계 몇 픽셀까지만 허용 (0.01%)
    EXPECT_LE(d_da, 23u) << "da 다른 픽셀 " << d_da;
    EXPECT_LE(d_ll, 23u) << "ll 다른 픽셀 " << d_ll;
    // 카메라가 rgb8 로 보내도 같은 결과
    cv::Mat rgb, da2, ll2;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    seg.run(rgb, true, da2, ll2);
    EXPECT_EQ(cv::countNonZero(da2 != da), 0);
    EXPECT_EQ(cv::countNonZero(ll2 != ll), 0);
  }
}
}  // namespace

TEST(TrtSegmenter, HybridNetsV3MatchesPython) {check_model("hybridnets_v3");}
TEST(TrtSegmenter, YolopMatchesPython) {check_model("yolop");}       // BGR + norm
TEST(TrtSegmenter, TlnMatchesPython) {check_model("tln");}           // RGB, norm 없음

TEST(TrtSegmenter, MissingEngineThrows)
{
  SegmenterConfig cfg = load_yaml("hybridnets_v3");
  cfg.engine_path = "/nonexistent.engine";
  EXPECT_THROW(TrtSegmenter seg(cfg), std::runtime_error);
}

// 흰 가로선 출력(sl_prob): hybridnets_mt_v2 를 새로 export 한 엔진은 sl 마스크를 낸다 (ar_parking 시작선용).
// sl 은 학습 채널 [bg, 도로, 차선, 흰가로선] 의 마지막이고 da(도로+차선+가로선) 안에 들어 있어야 한다.
TEST(TrtSegmenter, MtV2EngineOutputsSlMask)
{
  const SegmenterConfig cfg = load_yaml("hybridnets_mt_v2");
  if (!std::filesystem::exists(cfg.engine_path)) {GTEST_SKIP() << "엔진 없음: " << cfg.engine_path;}
  TrtSegmenter seg(cfg);
  if (!seg.has_sl()) {GTEST_SKIP() << "옛 엔진 (sl_prob 없음): python -m lane_model.export_trt --model hybridnets_mt_v2 로 다시 만들 것";}
  const cv::Mat bgr = cv::imread(kDir + "/data/f0000.png");
  ASSERT_FALSE(bgr.empty());
  cv::Mat da, ll, sl;
  seg.run(bgr, false, da, ll, false, &sl);
  ASSERT_EQ(sl.size(), da.size());
  ASSERT_EQ(sl.type(), CV_8U);
  // sl 픽셀은 거의 모두 da 안 (da = 도로+차선+가로선 확률 합 ≥ 가로선 확률)
  const int in_da = cv::countNonZero(sl & da), total = cv::countNonZero(sl);
  std::printf("  hybridnets_mt_v2 f0000: sl %d px (da 안 %d)\n", total, in_da);
  EXPECT_GE(in_da, total - 5);
}

// sl_prob 가 없는 엔진은 예전처럼 돌고, sl 을 달라고 해도 빈 Mat 을 준다
TEST(TrtSegmenter, TwoOutputEngineLeavesSlEmpty)
{
  const SegmenterConfig cfg = load_yaml("hybridnets_v3");
  if (!std::filesystem::exists(cfg.engine_path)) {GTEST_SKIP() << "엔진 없음: " << cfg.engine_path;}
  TrtSegmenter seg(cfg);
  EXPECT_FALSE(seg.has_sl());
  const cv::Mat bgr = cv::imread(kDir + "/data/f0000.png");
  cv::Mat da, ll, sl(1, 1, CV_8U);
  seg.run(bgr, false, da, ll, false, &sl);
  EXPECT_TRUE(sl.empty());
  EXPECT_FALSE(da.empty());
}
