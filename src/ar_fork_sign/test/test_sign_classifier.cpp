#include <gtest/gtest.h>

#include <cstdlib>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "ar_fork_sign/sign_classifier.hpp"

using ar_fork_sign::SignClassifier;
using ar_fork_sign::preprocess;

namespace
{
// 왼쪽 반 (255,0,0), 오른쪽 반 (0,0,255). RGB 로 읽으면 왼쪽(빨강)이 밝고, BGR 로 읽으면 왼쪽(파랑)이 어둡다
cv::Mat two_tone(int w, int h)
{
  cv::Mat m(h, w, CV_8UC3, cv::Scalar(0, 0, 255));
  m(cv::Rect(0, 0, w / 2, h)).setTo(cv::Scalar(255, 0, 0));
  return m;
}
double half_mean(const cv::Mat & g, bool left)
{
  return cv::mean(g(cv::Rect(left ? 0 : g.cols / 2, 0, g.cols / 2, g.rows)))[0];
}
}  // namespace

TEST(Preprocess, ShapeType)
{
  const cv::Mat g = preprocess(two_tone(50, 30), true, 96);
  EXPECT_EQ(g.rows, 96);
  EXPECT_EQ(g.cols, 96);
  EXPECT_EQ(g.type(), CV_8UC1);
}

TEST(Preprocess, ChannelOrder)
{
  const cv::Mat as_rgb = preprocess(two_tone(96, 96), true, 96);
  const cv::Mat as_bgr = preprocess(two_tone(96, 96), false, 96);
  EXPECT_GT(half_mean(as_rgb, true), half_mean(as_rgb, false));   // RGB: 빨강(0.299) > 파랑(0.114)
  EXPECT_LT(half_mean(as_bgr, true), half_mean(as_bgr, false));
}

TEST(SignClassifier, LoadMissingFileReturnsFalse)
{
  SignClassifier c;
  EXPECT_FALSE(c.load("/nonexistent/fork_sign.onnx", 96));
  EXPECT_FALSE(c.loaded());
  EXPECT_TRUE(c.classify({cv::Mat(96, 96, CV_8UC1, cv::Scalar(0))}).empty());
}

TEST(SignClassifier, RealModelIfPresent)
{
  const char * path = std::getenv("AR_FORK_SIGN_MODEL");
  if (path == nullptr) {GTEST_SKIP() << "AR_FORK_SIGN_MODEL 없음";}
  SignClassifier c;
  ASSERT_TRUE(c.load(path, 96));
  const auto p = c.classify({preprocess(two_tone(60, 60), true, 96), preprocess(two_tone(40, 80), false, 96)});
  ASSERT_EQ(p.size(), 2u);
  for (const auto & q : p) {EXPECT_NEAR(q.a + q.b + q.none, 1.0f, 1e-4f);}
}

// 리뷰 #1: 입력 크기가 모델과 안 맞으면 읽을 때 거절해야 한다 (첫 M7 프레임에서 예외로 노드가 죽지 않게)
TEST(SignClassifier, WrongInputSizeRejectedAtLoad)
{
  const char * path = std::getenv("AR_FORK_SIGN_MODEL");
  if (path == nullptr) {GTEST_SKIP() << "AR_FORK_SIGN_MODEL 없음";}
  SignClassifier c;
  EXPECT_FALSE(c.load(path, 64));   // 모델은 96 으로 내보냄
  EXPECT_FALSE(c.loaded());
  EXPECT_TRUE(c.classify({cv::Mat(64, 64, CV_8UC1, cv::Scalar(0))}).empty());
}
