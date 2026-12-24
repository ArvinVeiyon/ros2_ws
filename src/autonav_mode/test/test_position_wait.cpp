#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "autonav_mode/position_wait.hpp"

using autonav_mode::PositionWait;
using autonav_mode::PositionWaitConfig;

// Explicit, so the tests do not move with the defaults.
static const PositionWaitConfig C{3.5, 2.5, 3.0, 0.5};

static PositionWait released()
{
  PositionWait w(C);
  w.update(0.0, 0.1, 1.0, true);
  w.update(3.0, 0.1, 1.0, true);
  return w;
}

TEST(PositionWait, StartsHoldingUntilGoodForReleaseHold)
{
  PositionWait w(C);
  EXPECT_TRUE(w.holding());
  EXPECT_TRUE(w.update(0.0, -1.0, 1.0, true));     // never received
  EXPECT_TRUE(w.update(1.0, 0.1, 1.0, true));
  EXPECT_TRUE(w.update(3.9, 0.1, 1.0, true));
  EXPECT_FALSE(w.update(4.0, 0.1, 1.0, true));
}

TEST(PositionWait, HoldsAboveStop)
{
  auto w = released();
  EXPECT_FALSE(w.update(10.0, 0.1, 3.5, true));    // at the limit: still fine
  EXPECT_TRUE(w.update(10.1, 0.1, 3.51, true));
}

TEST(PositionWait, HysteresisBetweenReleaseAndStop)
{
  auto w = released();
  w.update(10.0, 0.1, 4.0, true);
  EXPECT_TRUE(w.update(20.0, 0.1, 3.0, true));     // below stop, above release: keep holding
  EXPECT_TRUE(w.update(30.0, 0.1, 3.0, true));
  EXPECT_TRUE(w.update(31.0, 0.1, 2.4, true));
  EXPECT_TRUE(w.update(33.0, 0.1, 2.6, true));     // went above release: the timer restarts
  EXPECT_TRUE(w.update(34.0, 0.1, 2.0, true));
  EXPECT_TRUE(w.update(36.9, 0.1, 2.0, true));
  EXPECT_FALSE(w.update(37.0, 0.1, 2.0, true));
}

TEST(PositionWait, StaleInvalidOrNanHolds)
{
  auto w = released();
  EXPECT_TRUE(w.update(10.0, 0.6, 1.0, true));
  w = released();
  EXPECT_TRUE(w.update(10.0, 0.1, 1.0, false));
  w = released();
  EXPECT_TRUE(w.update(10.0, 0.1, std::numeric_limits<double>::quiet_NaN(), true));
  w = released();
  EXPECT_TRUE(w.update(10.0, 0.1, std::numeric_limits<double>::infinity(), true));
}

TEST(PositionWait, ABadSampleDuringReleaseRestartsIt)
{
  auto w = released();
  w.update(10.0, 0.1, 6.0, true);
  w.update(11.0, 0.1, 1.0, true);
  w.update(13.0, 0.1, 1.0, true);
  EXPECT_TRUE(w.update(13.5, 0.7, 1.0, true));     // one stale sample
  EXPECT_TRUE(w.update(14.0, 0.1, 1.0, true));
  EXPECT_TRUE(w.update(16.9, 0.1, 1.0, true));
  EXPECT_FALSE(w.update(17.0, 0.1, 1.0, true));
}
