#include <gtest/gtest.h>
#include "autonav_mode/disarm_guard.hpp"
using autonav_mode::DisarmGuard;
using R = DisarmGuard::Reason;

static DisarmGuard driving()
{
  DisarmGuard g{{}};
  g.onStatus(0.0, true, true, true);
  g.onPosition(0.0, false);
  return g;
}

TEST(DisarmGuard, HeartbeatSource)
{
  DisarmGuard g{{}};
  EXPECT_FALSE(g.heartbeatFromTimer(0.0));             // nothing heard from PX4 yet
  g.onStatus(0.0, true, false, false);                 // armed in Manual: needed to be let into AutoNav
  EXPECT_TRUE(g.heartbeatFromTimer(0.1));
  EXPECT_FALSE(g.heartbeatFromLoop(0.1));
  g.onStatus(1.0, true, true, true);                   // AutoNav: a timer must not hide a dead loop
  EXPECT_FALSE(g.heartbeatFromTimer(1.1));
  EXPECT_TRUE(g.heartbeatFromLoop(1.1));
}

TEST(DisarmGuard, StaleStatusEndsBoth)
{
  auto g = driving();
  EXPECT_TRUE(g.heartbeatFromLoop(1.9));
  EXPECT_FALSE(g.heartbeatFromLoop(2.0));
  g.onStatus(3.0, true, false, false);
  EXPECT_TRUE(g.heartbeatFromTimer(4.9));
  EXPECT_FALSE(g.heartbeatFromTimer(5.0));
}

TEST(DisarmGuard, PositionLostThreeSeconds)
{
  auto g = driving();
  g.onPosition(10.0, true);
  g.onPosition(12.9, true);
  EXPECT_FALSE(g.tripped());
  g.onPosition(13.0, true);
  EXPECT_EQ(g.reason(), R::PositionLost);
  g.onPosition(13.1, false);                           // back too late: stays
  g.onStatus(13.1, true, true, true);
  EXPECT_FALSE(g.heartbeatFromLoop(13.2));
  g.onStatus(14.0, false, true, true);                 // disarmed: over
  EXPECT_FALSE(g.tripped());
  EXPECT_TRUE(g.heartbeatFromTimer(14.1));
}

TEST(DisarmGuard, PositionBackInTime)
{
  auto g = driving();
  g.onPosition(10.0, true);
  g.onPosition(12.0, false);
  g.onPosition(14.0, true);
  g.onPosition(16.9, true);
  EXPECT_FALSE(g.tripped());
}

TEST(DisarmGuard, PositionBadFromTheStart)
{
  DisarmGuard g{{}};
  g.onStatus(0.0, true, true, true);
  g.onPosition(0.0, true);
  g.onPosition(3.0, true);
  EXPECT_EQ(g.reason(), R::PositionLost);
}

TEST(DisarmGuard, Px4LeftAutoNav)                       // Land, Descend, or PX4 dropped the mode (internal Offboard)
{
  auto g = driving();
  g.onStatus(5.0, true, true, false);
  EXPECT_EQ(g.reason(), R::LeftMode);
  EXPECT_FALSE(g.heartbeatFromLoop(5.0));
  EXPECT_FALSE(g.heartbeatFromTimer(5.0));
  g.onStatus(5.5, true, true, true);                   // flaps back: stays tripped, PX4 disarms
  EXPECT_FALSE(g.heartbeatFromLoop(5.5));
}

TEST(DisarmGuard, PilotTakesOver)
{
  auto g = driving();
  g.onStatus(5.0, true, true, false);
  g.onStatus(5.5, true, false, false);
  EXPECT_FALSE(g.tripped());
  g.onPosition(6.0, true);
  g.onPosition(60.0, true);
  EXPECT_FALSE(g.tripped());
}
