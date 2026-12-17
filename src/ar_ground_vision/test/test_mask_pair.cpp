#include <gtest/gtest.h>

#include <memory>

#include "ar_ground_vision/mask_pair.hpp"

using ar_ground_vision::MaskPairer;
using P = std::shared_ptr<const int>;

namespace
{
P msg(int v) {return std::make_shared<const int>(v);}
constexpr int64_t kMs = 1000000;   // 1 ms [ns]
}  // namespace

// 차선 노드는 같은 영상에서 ll 과 sl 을 잇달아 낸다 (header 같음). 짝이 맞으면 그때 한 번 내보낸다.
TEST(MaskPairer, PairsLlThenSlWithSameStamp)
{
  MaskPairer<P> mp(1.0);
  EXPECT_FALSE(mp.on_sl(msg(0), 0, 0.0).ll);   // 앞선 sl (짝 없음) 로 'sl 이 온다' 를 안다
  const auto a = mp.on_ll(msg(1), 100 * kMs, 0.10);
  EXPECT_FALSE(a.ll) << "sl 이 오는 중인데 ll 만 먼저 내보냄";
  const auto b = mp.on_sl(msg(2), 100 * kMs, 0.11);
  ASSERT_TRUE(b.ll);
  ASSERT_TRUE(b.sl);
  EXPECT_EQ(*b.ll, 1);
  EXPECT_EQ(*b.sl, 2);
  EXPECT_EQ(b.stamp_ns, 100 * kMs);
}

TEST(MaskPairer, PairsSlThenLlWithSameStamp)
{
  MaskPairer<P> mp(1.0);
  EXPECT_FALSE(mp.on_sl(msg(2), 100 * kMs, 0.10).ll);
  const auto b = mp.on_ll(msg(1), 100 * kMs, 0.11);
  ASSERT_TRUE(b.ll);
  ASSERT_TRUE(b.sl);
  EXPECT_EQ(*b.ll, 1);
  EXPECT_EQ(*b.sl, 2);
}

// 한 번 내보낸 짝은 다시 안 나온다 (같은 프레임을 두 번 처리하지 않음)
TEST(MaskPairer, EmitsEachPairOnce)
{
  MaskPairer<P> mp(1.0);
  mp.on_sl(msg(2), 100 * kMs, 0.10);
  ASSERT_TRUE(mp.on_ll(msg(1), 100 * kMs, 0.11).ll);
  EXPECT_FALSE(mp.on_ll(msg(3), 100 * kMs, 0.12).ll);
}

// 처리가 밀려 ll 이 새로 오면 옛 ll 은 버리고 새 것과 짝짓는다
TEST(MaskPairer, NewerLlReplacesOlder)
{
  MaskPairer<P> mp(1.0);
  mp.on_sl(msg(0), 0, 0.0);
  mp.on_ll(msg(1), 100 * kMs, 0.10);
  mp.on_ll(msg(3), 133 * kMs, 0.13);
  EXPECT_FALSE(mp.on_sl(msg(2), 100 * kMs, 0.14).ll) << "버린 옛 ll 과 짝지음";
  const auto b = mp.on_sl(msg(4), 133 * kMs, 0.15);
  ASSERT_TRUE(b.ll);
  EXPECT_EQ(*b.ll, 3);
  EXPECT_EQ(*b.sl, 4);
}

// sl 이 아예 안 오면(흰 가로선 출력이 없는 옛 엔진) ll 만 내보낸다: 칸 선 정합은 되고 시작선은 못 잡는다
TEST(MaskPairer, LlAloneWhenSlNeverArrives)
{
  MaskPairer<P> mp(1.0);
  const auto a = mp.on_ll(msg(1), 100 * kMs, 0.10);
  ASSERT_TRUE(a.ll);
  EXPECT_FALSE(a.sl);
  EXPECT_TRUE(mp.sl_missing(0.10));
}

// sl 이 sl_timeout 넘게 끊기면 ll 만으로 넘어가고, 다시 오면 짝짓기로 돌아온다
TEST(MaskPairer, FallsBackToLlAfterSlTimeoutAndRecovers)
{
  MaskPairer<P> mp(1.0);
  mp.on_sl(msg(2), 100 * kMs, 0.10);
  EXPECT_FALSE(mp.on_ll(msg(1), 200 * kMs, 0.20).ll);   // 1 s 안: sl 을 기다림
  EXPECT_FALSE(mp.sl_missing(0.20));
  const auto a = mp.on_ll(msg(3), 1300 * kMs, 1.30);    // 마지막 sl 뒤 1.2 s
  ASSERT_TRUE(a.ll);
  EXPECT_FALSE(a.sl);
  EXPECT_TRUE(mp.sl_missing(1.30));
  mp.on_sl(msg(4), 1400 * kMs, 1.40);
  EXPECT_FALSE(mp.sl_missing(1.40));
  const auto b = mp.on_ll(msg(5), 1400 * kMs, 1.41);
  ASSERT_TRUE(b.ll);
  ASSERT_TRUE(b.sl);
  EXPECT_EQ(*b.sl, 4);
}
