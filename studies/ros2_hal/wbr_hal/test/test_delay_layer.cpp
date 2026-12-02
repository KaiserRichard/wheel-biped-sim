#include "wbr_hal/delay_layer.hpp"

#include <gtest/gtest.h>

namespace wbr_hal
{

TEST(DelayLayer, ExactAgeAndDeadlineAtLargeTimestamp)
{
  DelayLayer layer({{"hip", 1'000'000}});
  constexpr Nanoseconds source = 1'800'000'000'000'000'000;
  layer.submit("hip", 2.5, source);
  EXPECT_TRUE(layer.apply(source + 999'999).empty());
  const auto ready = layer.apply(source + 1'000'007);
  ASSERT_EQ(ready.size(), 1u);
  EXPECT_EQ(ready.front().source_time_ns, source);
  EXPECT_EQ(ready.front().apply_time_ns, source + 1'000'007);
  EXPECT_EQ(ready.front().age_ns, 1'000'007);
  EXPECT_TRUE(layer.empty());
}

TEST(DelayLayer, ReadyCommandsCanPassDelayedCommandsAndDrain)
{
  DelayLayer layer({{"slow", 2'000'000}, {"fast", 0}});
  layer.submit("slow", 1.0, 0);
  layer.submit("fast", 2.0, 0);
  const auto fast = layer.apply(0);
  ASSERT_EQ(fast.size(), 1u);
  EXPECT_EQ(fast.front().sequence, 1u);
  EXPECT_EQ(fast.front().age_ns, 0);
  EXPECT_FALSE(layer.empty());
  const auto slow = layer.apply(2'000'000);
  ASSERT_EQ(slow.size(), 1u);
  EXPECT_EQ(slow.front().sequence, 0u);
  EXPECT_EQ(slow.front().age_ns, 2'000'000);
  EXPECT_TRUE(layer.empty());
  layer.submit("slow", 1.0, 3'000'000);
  layer.reset();
  EXPECT_TRUE(layer.apply(10'000'000).empty());
  layer.submit("fast", 0.0, 0);
  EXPECT_EQ(layer.apply(0).at(0).sequence, 0u);
}

}
