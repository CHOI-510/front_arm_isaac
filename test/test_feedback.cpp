#include <gtest/gtest.h>

#include <limits>

#include "feedback.hpp"

using namespace front_arm_isaac;

static const std::vector<std::string> kExpected{"a", "b", "c"};
static const auto kNow = Clock::now();

TEST(MapFeedback, ReordersByName)
{
  const auto s = map_feedback(kExpected, {"c", "x", "a", "b"}, {3, 9, 1, 2}, kNow);
  ASSERT_TRUE(s);
  EXPECT_EQ(s->positions, (std::vector<double>{1, 2, 3}));
}

TEST(MapFeedback, RejectsMissingDuplicateNanAndSizeMismatch)
{
  EXPECT_FALSE(map_feedback(kExpected, {"a", "b"}, {1, 2}, kNow));
  EXPECT_FALSE(map_feedback(kExpected, {"a", "b", "c", "c"}, {1, 2, 3, 4}, kNow));
  EXPECT_FALSE(map_feedback(kExpected, {"a", "b", "c"}, {1, 2}, kNow));
  EXPECT_FALSE(map_feedback(kExpected, {"a", "b", "c"},
                            {1, std::numeric_limits<double>::quiet_NaN(), 3}, kNow));
  EXPECT_FALSE(map_feedback(kExpected, {"a", "b", "c"},
                            {1, std::numeric_limits<double>::infinity(), 3}, kNow));
}

TEST(Fresh, HonoursTimeout)
{
  const auto s = map_feedback(kExpected, {"a", "b", "c"}, {1, 2, 3}, kNow);
  EXPECT_TRUE(fresh(s, kNow + std::chrono::milliseconds(499)));
  EXPECT_FALSE(fresh(s, kNow + std::chrono::milliseconds(501)));
  EXPECT_TRUE(fresh(s, kNow + std::chrono::milliseconds(900), 1000));
  EXPECT_FALSE(fresh(std::nullopt, kNow));
}

TEST(Stamp, FrozenFrameIsNotNew)
{
  std::optional<std::int64_t> last;
  bool rewound = false;
  EXPECT_TRUE(is_new_stamp(last, 100, rewound));
  EXPECT_FALSE(is_new_stamp(last, 100, rewound));
  EXPECT_TRUE(is_new_stamp(last, 200, rewound));
  EXPECT_FALSE(rewound);
}

TEST(Stamp, BackwardsJumpAcceptedAndFlagged)
{
  std::optional<std::int64_t> last;
  bool rewound = false;
  is_new_stamp(last, 500, rewound);
  EXPECT_TRUE(is_new_stamp(last, 10, rewound));
  EXPECT_TRUE(rewound);
}

TEST(Stamp, ZeroStampAlwaysNew)
{
  std::optional<std::int64_t> last;
  bool rewound = false;
  EXPECT_TRUE(is_new_stamp(last, 0, rewound));
  EXPECT_TRUE(is_new_stamp(last, 0, rewound));
}

TEST(Limits, Bounds)
{
  EXPECT_TRUE(within_limits(0.0, -1, 1));
  EXPECT_TRUE(within_limits(1.0000001, -1, 1));
  EXPECT_FALSE(within_limits(1.1, -1, 1));
  EXPECT_FALSE(within_limits(std::numeric_limits<double>::quiet_NaN(), -1, 1));
  EXPECT_FALSE(within_limits(90.0, -6.28, 6.28));  // degrees sent as radians
}
