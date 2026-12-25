#include <gtest/gtest.h>
#include "rover_ekf_bridge/gate.hpp"
using rover_ekf_bridge::Gate;

struct Sim
{
  Gate g{{}};
  double t{0.0}, v{0.0};
  bool armed{false}, manual{false}, status{true}, odom{true}, link{true};
  std::string what{"on"}, id{"a"};
  bool run(double s)
  {
    for (int i = 0; i < static_cast<int>(s * 50 + 0.5); ++i) {
      t += 0.02;
      if (status) {g.onStatus(t, armed, manual);}
      if (odom && std::isfinite(v)) {g.onOdom(t, v, 0.0);}
      if (link && i % 25 == 0) {g.onRequest(t, what, id);}
      if (g.update(t) && odom && std::isfinite(v)) {g.onSent();}
    }
    return g.sending();
  }
};

TEST(Gate, SilentWithoutRequest) {Sim s; s.link = false; EXPECT_FALSE(s.run(60)); EXPECT_EQ(s.g.why(), "not_asked");}
TEST(Gate, SilentOnOff) {Sim s; s.what = "off"; EXPECT_FALSE(s.run(10));}
TEST(Gate, SilentWithoutId) {Sim s; s.id = ""; EXPECT_FALSE(s.run(10));}
TEST(Gate, BeginsAfterStanding) {Sim s; EXPECT_FALSE(s.run(1.8)); EXPECT_TRUE(s.run(1));}
TEST(Gate, NotWhileMoving) {Sim s; s.v = 0.1; EXPECT_FALSE(s.run(10)); EXPECT_EQ(s.g.why(), "moving"); s.v = 0; EXPECT_TRUE(s.run(3));}
TEST(Gate, NanNeverBegins) {Sim s; s.v = NAN; EXPECT_FALSE(s.run(10)); EXPECT_EQ(s.g.why(), "no_wheel_data");}
TEST(Gate, NeverBeginsArmed) {Sim s; s.armed = true; EXPECT_FALSE(s.run(10)); EXPECT_EQ(s.g.why(), "armed");}
TEST(Gate, NeedsStatus) {Sim s; s.status = false; EXPECT_FALSE(s.run(10)); EXPECT_EQ(s.g.why(), "no_px4_status");}
TEST(Gate, NeedsOdom) {Sim s; s.odom = false; EXPECT_FALSE(s.run(10)); EXPECT_EQ(s.g.why(), "no_wheel_data");}
TEST(Gate, CancelDisarmedEnds) {Sim s; s.run(5); s.what = "off"; EXPECT_FALSE(s.run(1));}
TEST(Gate, ManagerDeadDisarmedEnds) {Sim s; s.run(5); s.link = false; EXPECT_TRUE(s.run(2)); EXPECT_FALSE(s.run(2));}
TEST(Gate, ArmedKeepsWithoutLink)
{
  Sim s; s.run(5); s.armed = true; s.link = false; s.v = 0.3;
  EXPECT_TRUE(s.run(120));
  s.armed = false; EXPECT_FALSE(s.run(0.1));
}
TEST(Gate, WheelsSilentIsAFault)
{
  Sim s; s.run(5); s.armed = true; s.v = 0.3; s.run(1); s.odom = false;
  s.run(0.6); EXPECT_FALSE(s.g.fault()); s.run(0.4); EXPECT_TRUE(s.g.fault()); EXPECT_EQ(s.g.lastFault(), "wheel_data_lost");
  Sim m; m.run(5); m.armed = m.manual = true; m.odom = false; m.run(5); EXPECT_FALSE(m.g.fault());
}
TEST(Gate, OwnStallIsNoFault)
{
  Sim s; s.run(5); s.armed = true; s.v = 0.3; s.run(1); s.t += 3.0; s.g.update(s.t); s.run(2);
  EXPECT_TRUE(s.g.sending()); EXPECT_FALSE(s.g.fault());
}
TEST(Gate, ArmedKeepsOnOff) {Sim s; s.run(5); s.armed = true; s.what = "off"; EXPECT_TRUE(s.run(10));}
TEST(Gate, AnotherIdStartsFresh)
{
  Sim s; s.run(5); s.id = "b"; s.v = 0.1; EXPECT_FALSE(s.run(1)); s.v = 0; EXPECT_TRUE(s.run(3)); EXPECT_EQ(s.g.id(), "b");
}
TEST(Gate, FcSilentWhileArmedIsAFault)
{
  Sim s; s.run(5); s.armed = true; s.run(1); s.status = false;
  s.run(4); EXPECT_FALSE(s.g.fault()); EXPECT_TRUE(s.run(30)); EXPECT_EQ(s.g.lastFault(), "px4_silent");
  s.status = true; s.armed = false; EXPECT_FALSE(s.run(5));        // back and disarmed; not again on this confirmation
}
TEST(Gate, FcSilentDisarmedMayHaveBeenArmedSince)
{
  Sim s; s.run(5); s.status = false; s.run(3); s.what = "off"; EXPECT_TRUE(s.run(20)); EXPECT_EQ(s.g.lastFault(), "px4_silent");
  s.status = true; EXPECT_FALSE(s.run(0.1));
}
TEST(Gate, BrokenWheelDataDisarmedEnds) {Sim s; s.run(5); s.v = NAN; EXPECT_FALSE(s.run(1.5)); s.v = 0; EXPECT_TRUE(s.run(4));}
TEST(Gate, BrokenWheelDataIsAFault) {Sim s; s.run(5); s.armed = true; s.v = NAN; s.run(1); EXPECT_EQ(s.g.lastFault(), "wheel_data_lost");}
TEST(Gate, SlipDisarmsFirst)
{
  Sim s; s.run(5); s.armed = true; s.run(1); s.what = "fault";
  EXPECT_TRUE(s.run(1)); EXPECT_TRUE(s.g.fault());
  s.armed = false; EXPECT_FALSE(s.run(0.1)); EXPECT_FALSE(s.g.fault()); EXPECT_EQ(s.g.why(), "wheels_slip");
  s.what = "on"; EXPECT_FALSE(s.run(30)); EXPECT_EQ(s.g.why(), "wheels_slip");     // the same confirmation never again
  s.id = "b"; EXPECT_TRUE(s.run(5));
}
TEST(Gate, SpeedStaysUntilDisarmed) {Sim s; s.run(5); s.armed = true; s.run(1); s.what = "fault"; EXPECT_TRUE(s.run(60)); s.armed = false; EXPECT_FALSE(s.run(0.1));}
TEST(Gate, FaultOfAnotherIdIgnored) {Sim s; s.run(5); s.armed = true; s.run(1); s.what = "fault"; s.id = "x"; EXPECT_TRUE(s.run(5));}

static bool swing(Sim & s, double period, int n, double v = 0.2)
{
  for (int i = 0; i < n && !s.g.fault(); ++i) {s.v = i % 2 ? -v : v; s.run(period);}
  return s.g.fault();
}
TEST(Gate, SwingIsAFault) {Sim s; s.run(5); s.armed = true; EXPECT_TRUE(swing(s, 0.5, 8)); EXPECT_EQ(s.g.lastFault(), "wheels_swing");}
TEST(Gate, ManualRockingIsNot) {Sim s; s.run(5); s.armed = s.manual = true; EXPECT_FALSE(swing(s, 0.5, 20));}
TEST(Gate, SmallNoiseIsNot) {Sim s; s.run(5); s.armed = true; EXPECT_FALSE(swing(s, 0.1, 100, 0.04));}
TEST(Gate, StopAndGoIsNot)
{
  Sim s; s.run(5); s.armed = true;
  for (int i = 0; i < 20; ++i) {s.v = 0.3; s.run(1); s.v = -0.02; s.run(0.3);}
  EXPECT_FALSE(s.g.fault());
}
