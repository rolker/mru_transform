// mru_transform#55: the pure stamp-matching helpers behind /odom.

#include <deque>
#include <optional>

#include <gtest/gtest.h>

#include "mru_transform/odom_matching.hpp"

using namespace mru_transform::odom_matching;

namespace
{
struct Sample
{
  Nanoseconds stamp;
  int id;
};

constexpr Nanoseconds kMs = 1000000;
}  // namespace

TEST(OdomMatching, InsertKeepsStampOrder)
{
  std::deque<Sample> h;
  insertSorted(h, {30 * kMs, 3});
  insertSorted(h, {10 * kMs, 1});
  insertSorted(h, {20 * kMs, 2});
  ASSERT_EQ(h.size(), 3u);
  EXPECT_EQ(h[0].id, 1);
  EXPECT_EQ(h[1].id, 2);
  EXPECT_EQ(h[2].id, 3);
}

TEST(OdomMatching, NearestTiesToTheEarlier)
{
  std::deque<Sample> h;
  EXPECT_EQ(nearest(h, 0), nullptr);
  insertSorted(h, {100 * kMs, 1});
  insertSorted(h, {200 * kMs, 2});
  EXPECT_EQ(nearest(h, 140 * kMs)->id, 1);
  EXPECT_EQ(nearest(h, 160 * kMs)->id, 2);
  EXPECT_EQ(nearest(h, 150 * kMs)->id, 1);
  EXPECT_EQ(nearest(h, 0)->id, 1);
  EXPECT_EQ(nearest(h, 900 * kMs)->id, 2);
}

TEST(OdomMatching, AtOrAfter)
{
  std::deque<Sample> h;
  EXPECT_FALSE(hasAtOrAfter(h, 0));
  insertSorted(h, {100 * kMs, 1});
  EXPECT_TRUE(hasAtOrAfter(h, 100 * kMs));
  EXPECT_FALSE(hasAtOrAfter(h, 101 * kMs));
}

TEST(OdomMatching, PruneByAgeKeepsAtLeastTwo)
{
  std::deque<Sample> h;
  for (int i = 0; i < 10; ++i) {
    insertSorted(h, {i * 100 * kMs, i});
  }
  pruneByAge(h, 250 * kMs);
  ASSERT_EQ(h.size(), 3u);  // 700, 800, 900
  EXPECT_EQ(h.front().id, 7);

  std::deque<Sample> slow{{0, 0}, {1000 * kMs, 1}, {2000 * kMs, 2}};
  pruneByAge(slow, 600 * kMs);
  ASSERT_EQ(slow.size(), 2u);
  EXPECT_EQ(slow.front().id, 1);
}

TEST(OdomMatching, MedianGapNeedsTwoAndIsTheLowerMedian)
{
  std::deque<Nanoseconds> gaps;
  EXPECT_FALSE(medianGap(gaps).has_value());
  gaps.push_back(1000 * kMs);
  EXPECT_FALSE(medianGap(gaps).has_value());
  gaps.push_back(100 * kMs);
  EXPECT_EQ(*medianGap(gaps), 100 * kMs);
  gaps.push_back(1000 * kMs);
  EXPECT_EQ(*medianGap(gaps), 1000 * kMs);
}

TEST(OdomMatching, StreamHistorySlowStaleAndWarmingUp)
{
  StreamHistory<Sample> s;
  EXPECT_FALSE(s.delivered());
  EXPECT_FALSE(s.stale(10 * 1000 * kMs, 1000 * kMs));  // never delivered is not stale
  s.add({0, 0}, 0, 600 * kMs);
  EXPECT_TRUE(s.warmingUp());
  EXPECT_FALSE(s.slow(300 * kMs));
  s.add({1000 * kMs, 1}, 1000 * kMs, 600 * kMs);
  s.add({2000 * kMs, 2}, 2000 * kMs, 600 * kMs);
  EXPECT_FALSE(s.warmingUp());
  EXPECT_TRUE(s.slow(300 * kMs));
  EXPECT_FALSE(s.stale(3000 * kMs, 1000 * kMs));
  EXPECT_TRUE(s.stale(3001 * kMs, 1000 * kMs));
  // Out-of-order and repeated stamps add no gap.
  s.add({1500 * kMs, 3}, 2100 * kMs, 600 * kMs);
  s.add({2000 * kMs, 4}, 2200 * kMs, 600 * kMs);
  EXPECT_EQ(s.gaps.size(), 2u);
}

TEST(OdomMatching, ThrottleDue)
{
  std::optional<Nanoseconds> last;
  EXPECT_TRUE(throttleDue(last, 100, 50));
  EXPECT_FALSE(throttleDue(last, 120, 50));
  EXPECT_TRUE(throttleDue(last, 150, 50));
  EXPECT_TRUE(throttleDue(last, 10, 50));  // clock went back
}

TEST(OdomMatching, ReceiptInTheFutureIsStale)
{
  StreamHistory<Sample> s;
  s.add({0, 0}, 100 * kMs, 600 * kMs);
  EXPECT_FALSE(s.stale(100 * kMs, 1000 * kMs));
  EXPECT_TRUE(s.stale(50 * kMs, 1000 * kMs));  // the clock stepped back
}

TEST(OdomMatching, PruneKeepsTheSampleAtOrBeforeAWaitingStamp)
{
  std::deque<Sample> h;
  for (int i = 0; i < 10; ++i) {
    insertSorted(h, {i * 100 * kMs, i});
  }
  pruneByAge(h, 250 * kMs, 350 * kMs);  // a velocity at 350 still waits
  ASSERT_FALSE(h.empty());
  EXPECT_EQ(h.front().id, 3);  // 300: the last sample at or before 350
  pruneByAge(h, 250 * kMs, std::nullopt);
  EXPECT_EQ(h.front().id, 7);
}
