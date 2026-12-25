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

TEST(DisarmGuard, WheelFault)
{
  auto g = driving();
  g.onWheelFault();
  EXPECT_EQ(g.reason(), R::WheelFault);
  EXPECT_FALSE(g.heartbeatFromLoop(0.1));
  g.onStatus(1.0, false, true, true);                  // disarmed: a new session starts clean
  EXPECT_FALSE(g.tripped());
  DisarmGuard m{{}};
  m.onStatus(0.0, true, false, false);                 // Manual: never the guard's business
  m.onWheelFault();
  EXPECT_FALSE(m.tripped());
}

TEST(DisarmGuard, BridgeEnds)
{
  auto g = driving();
  for (double t = 0.0; t < 1.0; t += 0.2) {g.onSpeedSource(true); g.onBridge(t, true); g.checkBridge(t);}
  g.checkBridge(3.0);                                  // this program stood still: no verdict
  EXPECT_FALSE(g.tripped());
  g.onBridge(3.0, true);
  for (double t = 3.1; t < 3.75; t += 0.1) {g.checkBridge(t);}
  EXPECT_FALSE(g.tripped());
  for (double t = 3.8; t < 4.05; t += 0.1) {g.checkBridge(t);}      // killed
  EXPECT_EQ(g.reason(), R::WheelsEnded);
  auto h = driving();
  h.onSpeedSource(true);
  h.onBridge(0.1, true);
  h.onBridge(0.3, false);                              // restarted or stopped
  EXPECT_TRUE(h.tripped());
}

TEST(DisarmGuard, NoBridgeIsNoFault)
{
  auto g = driving();                                  // outdoors, or the old bridge program
  for (int i = 0; i < 100; ++i) {g.checkBridge(i * 0.1);}
  g.onBridge(10.0, false);
  for (int i = 100; i < 200; ++i) {g.checkBridge(i * 0.1);}
  EXPECT_FALSE(g.tripped());
  DisarmGuard m{{}};                                   // disarmed: the bridge may end
  m.onStatus(0.0, false, true, true);
  m.onSpeedSource(true);
  m.onBridge(0.0, true);
  m.onBridge(0.2, false);
  EXPECT_FALSE(m.tripped());
}

TEST(DisarmGuard, BridgeEndsBeforeAutoNav)
{
  DisarmGuard g{{}};
  g.onStatus(10.0, true, false, false);                // armed in Manual: untouched
  g.onSpeedSource(true);
  g.onBridge(10.0, true);
  EXPECT_TRUE(g.heartbeatFromTimer(10.0));
  g.onBridge(10.2, false);
  EXPECT_FALSE(g.tripped());
  EXPECT_FALSE(g.heartbeatFromTimer(10.5));            // PX4 does not let AutoNav in
  g.onStatus(11.0, true, true, true);                  // let in all the same: out again
  g.checkBridge(11.1);
  EXPECT_EQ(g.reason(), R::WheelsEnded);
  DisarmGuard d{{}};                                   // AutoNav chosen while disarmed: the loop beats, not here
  d.onStatus(10.0, false, true, true);
  d.onSpeedSource(true);
  d.onBridge(10.0, true);
  EXPECT_TRUE(d.heartbeatFromLoop(10.1));
  d.onBridge(10.2, false);
  EXPECT_FALSE(d.heartbeatFromLoop(10.3));
  DisarmGuard h{{}};
  h.onStatus(17.0, true, false, false);
  h.onSpeedSource(true);
  h.onBridge(10.0, true);
  h.onBridge(10.2, false);
  EXPECT_TRUE(h.heartbeatFromTimer(18.3));             // over: PX4 itself knows by now
  h.onSpeedSource(true);
  h.onBridge(10.4, true);                              // or it is back
  EXPECT_TRUE(h.heartbeatFromTimer(17.1));
}

TEST(DisarmGuard, PX4MustUseTheWheelSpeed)
{
  auto run = [](DisarmGuard & g, double from, double s) {
      for (double t = from; t < from + s; t += 0.1) {
        g.onStatus(t, true, true, true);
        g.onBridge(t, true);
        g.checkBridge(t);
        if (g.tripped()) {return t - from;}
      }
      return -1.0;
    };
  auto g = driving();
  g.onSpeedSource(true);
  EXPECT_LT(run(g, 0.1, 3.0), 0);
  g.onSpeedSource(false);                              // PX4 dropped it, the bridge still sends
  EXPECT_NEAR(run(g, 3.1, 3.0), 0.5, 0.11);
  EXPECT_EQ(g.reason(), R::WheelsNotUsed);

  auto h = driving();                                  // PX4 says nothing any more
  h.onSpeedSource(true);
  EXPECT_NEAR(run(h, 0.1, 9.0), 4.0, 0.25);

  auto o = driving();                                  // outdoors: no bridge, nothing to watch
  for (double t = 0.1; t < 9.0; t += 0.1) {o.checkBridge(t);}
  EXPECT_FALSE(o.tripped());
}
