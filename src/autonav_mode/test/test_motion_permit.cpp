#include <gtest/gtest.h>

#include <limits>

#include "autonav_mode/motion_permit.hpp"

using autonav_mode::MotionPermit;

TEST(MotionPermit, ClosedUntilTheFirstPermit)
{
  MotionPermit p(0.3);
  EXPECT_FALSE(p.allows(10.0, 10.0));
}

TEST(MotionPermit, OpenWhileFreshThenExpires)
{
  MotionPermit p(0.3);
  EXPECT_TRUE(p.onPermit(10.0, 0.0, "a:1"));
  EXPECT_TRUE(p.allows(10.29, 10.2));
  EXPECT_FALSE(p.allows(10.31, 10.3));
}

TEST(MotionPermit, DelayCountsAgainstTheLease)
{
  MotionPermit p(0.3);
  EXPECT_TRUE(p.onPermit(10.0, 0.2, "a:1"));
  EXPECT_TRUE(p.allows(10.09, 10.05));
  EXPECT_FALSE(p.allows(10.11, 10.05));
  EXPECT_FALSE(p.onPermit(10.2, 0.31, "a:1"));
  EXPECT_FALSE(p.onPermit(10.2, -0.3, "a:1"));
  EXPECT_FALSE(p.onPermit(10.2, std::numeric_limits<double>::quiet_NaN(), "a:1"));
  EXPECT_FALSE(p.allows(10.2, 10.2));
}

TEST(MotionPermit, CommandFromBeforeThePermitStaysDead)
{
  MotionPermit p(0.3);
  p.onPermit(10.0, 0.0, "a:1");
  EXPECT_FALSE(p.allows(10.1, 9.95));
  EXPECT_TRUE(p.allows(10.1, 10.02));
  p.onPermit(10.2, 0.0, "a:1");            // renewed: the same command stays valid
  EXPECT_TRUE(p.allows(10.25, 10.02));
  p.onPermit(11.0, 0.0, "a:1");            // expired in between = re-opened
  EXPECT_FALSE(p.allows(11.05, 10.9));
}

TEST(MotionPermit, NextGoalWithinTheLeaseNeedsItsOwnCommand)
{
  MotionPermit p(0.3);
  p.onPermit(10.0, 0.0, "a:1");
  EXPECT_TRUE(p.allows(10.05, 10.04));
  p.onPermit(10.1, 0.0, "a:3");            // Stop -> Start in 100 ms, even if the revoke was lost
  EXPECT_FALSE(p.allows(10.12, 10.04));
  EXPECT_TRUE(p.allows(10.15, 10.13));
}

TEST(MotionPermit, RevokeClosesAtOnce)
{
  MotionPermit p(0.3);
  p.onPermit(10.0, 0.0, "a:1");
  EXPECT_TRUE(p.onPermit(10.05, 5.0, "revoke"));      // obeyed whatever its stamp
  EXPECT_FALSE(p.allows(10.06, 10.06));
  p.onPermit(10.1, 0.0, "a:1");
  EXPECT_FALSE(p.allows(10.12, 10.06));
}
