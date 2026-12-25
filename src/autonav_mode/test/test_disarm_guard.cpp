#include <gtest/gtest.h>
#include "autonav_mode/disarm_guard.hpp"
using autonav_mode::DisarmGuard;
using R = DisarmGuard::Reason;

static DisarmGuard driving()
{
  DisarmGuard g{{}};
  g.updateStatus(0.0, true, true, true);
  g.updatePosition(0.0, true, false);
  return g;
}

TEST(DisarmGuard, HeartbeatSource)
{
  DisarmGuard g{{}};
  EXPECT_TRUE(g.heartbeatFromTimer());                 // needed to be allowed into AutoNav
  g.updateStatus(0.0, true, false, false);             // armed in Manual
  EXPECT_TRUE(g.heartbeatFromTimer());
  EXPECT_FALSE(g.heartbeatFromLoop());
  g.updateStatus(1.0, true, true, true);               // AutoNav
  EXPECT_FALSE(g.heartbeatFromTimer());                // a timer must not hide a dead loop
  EXPECT_TRUE(g.heartbeatFromLoop());
}

TEST(DisarmGuard, PositionLostThreeSeconds)
{
  auto g = driving();
  g.updatePosition(10.0, false, true);
  g.updatePosition(12.9, false, true);
  EXPECT_FALSE(g.wantDisarm());
  g.updatePosition(13.0, false, true);
  EXPECT_EQ(g.reason(), R::PositionLost);
  EXPECT_FALSE(g.heartbeatFromLoop());
  g.updatePosition(13.1, true, false);                 // back too late: stays
  EXPECT_TRUE(g.wantDisarm());
  g.updateStatus(13.2, false, true, true);             // disarmed: done
  EXPECT_FALSE(g.wantDisarm());
}

TEST(DisarmGuard, PositionBackInTime)
{
  auto g = driving();
  g.updatePosition(10.0, false, true);
  g.updatePosition(12.0, false, false);                // usable again, the wait still holds zero
  g.updatePosition(14.0, false, true);
  g.updatePosition(16.9, false, true);
  EXPECT_FALSE(g.wantDisarm());
}

TEST(DisarmGuard, NeverGoodDoesNotDisarm)
{
  DisarmGuard g{{}};
  g.updateStatus(0.0, true, true, true);
  g.updatePosition(0.0, false, true);
  g.updatePosition(60.0, false, true);
  EXPECT_FALSE(g.wantDisarm());
}

TEST(DisarmGuard, Px4LeftAutoNav)
{
  auto g = driving();
  g.updateStatus(5.0, true, true, false);              // Land, AutoNav still chosen
  EXPECT_FALSE(g.heartbeatFromLoop());
  EXPECT_FALSE(g.heartbeatFromTimer());
  g.updateStatus(5.4, true, true, false);
  EXPECT_EQ(g.reason(), R::LeftMode);
}

TEST(DisarmGuard, ManualIsNeverDisarmed)
{
  auto g = driving();
  g.updateStatus(5.0, true, true, false);
  g.updateStatus(5.4, true, true, false);
  EXPECT_TRUE(g.wantDisarm());
  g.updateStatus(5.5, true, false, false);             // the pilot takes over
  EXPECT_FALSE(g.wantDisarm());
  g.updatePosition(6.0, false, true);
  g.updatePosition(60.0, false, true);
  g.updateStatus(60.0, true, false, false);
  EXPECT_FALSE(g.wantDisarm());
}
