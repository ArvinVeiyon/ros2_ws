#include <gtest/gtest.h>
#include <cmath>
#include <string>
#include "autonav_mode/speed_guard.hpp"
using autonav_mode::SpeedGuard;

struct Sim
{
  SpeedGuard g{{}};
  double t{100.0};
  // seconds until a verdict, or -1
  double run(double s, double v, double out, bool driving = true, double dt = 0.01)
  {
    for (double k = 0.0; k < s; k += dt) {
      t += dt;
      if (const char * w = g.update(t, driving, v, 0.15, out)) {why = w; return k;}
    }
    return -1.0;
  }
  std::string why;
};

TEST(SpeedGuard, NormalDriveAndStop)
{
  Sim s;
  EXPECT_LT(s.run(5, 0.0, 0.0), 0);
  EXPECT_LT(s.run(20, 0.15, 0.15), 0);
  EXPECT_LT(s.run(20, 0.24, 0.15), 0);
  EXPECT_LT(s.run(1.4, 0.15, 0.0), 0);                 // coming to rest
  EXPECT_LT(s.run(60, 0.0, 0.0), 0);
}
TEST(SpeedGuard, TooFast)
{
  Sim s; s.run(3, 0.1, 0.15);
  EXPECT_LT(s.run(0.25, 0.30, 0.15), 0);               // a short peak
  s.run(1, 0.15, 0.15);
  EXPECT_NEAR(s.run(2, 0.30, 0.15), 0.3, 0.02);
  EXPECT_EQ(s.why, "overspeed");
}
TEST(SpeedGuard, MuchTooFastAtOnce)
{
  Sim s; s.run(3, 0.1, 0.15);
  EXPECT_LT(s.run(0.01, 0.60, 0.15), 0);               // one message proves nothing
  s.run(0.1, 0.1, 0.15);
  EXPECT_NEAR(s.run(1, -0.60, 0.15), 0.01, 0.011);
}
TEST(SpeedGuard, Backwards)
{
  Sim s; s.run(3, 0.0, 0.15);
  EXPECT_NEAR(s.run(2, -0.10, 0.15), 0.3, 0.02);
  EXPECT_EQ(s.why, "rolling_back");
}
TEST(SpeedGuard, DoesNotStop)
{
  Sim s; s.run(5, 0.15, 0.15);
  EXPECT_NEAR(s.run(5, 0.15, 0.0), 1.6, 0.03);
  EXPECT_EQ(s.why, "not_stopping");
}
TEST(SpeedGuard, OnlyWhileAutoNavDrives)
{
  Sim s;
  EXPECT_LT(s.run(20, 0.8, 0.0, false), 0);            // by hand
  const double w = s.run(3.0, 0.8, 0.0);               // entered at 0.8 and it does not get slower
  EXPECT_GT(w, 0.3);
  EXPECT_LT(w, 1.0);
}
TEST(SpeedGuard, FromTheFirstMoment)                   // Codex 12-26
{
  Sim b; b.run(1, 0.0, 0.0, false); b.run(0.02, 0.0, 0.15);
  EXPECT_NEAR(b.run(1, 0.60, 0.15), 0.01, 0.011); EXPECT_EQ(b.why, "overspeed");      // two messages are enough
  Sim c; c.run(1, 0.0, 0.0, false); c.run(0.02, 0.0, 0.15);
  EXPECT_NEAR(c.run(1, 0.30, 0.15), 0.3, 0.02);
  Sim d; d.run(1, 0.0, 0.0, false); d.run(0.02, 0.0, 0.15);
  EXPECT_NEAR(d.run(1, -0.15, 0.15), 0.3, 0.02); EXPECT_EQ(d.why, "rolling_back");
}
TEST(SpeedGuard, EnteredWhileRolling)
{
  for (double v0 : {0.8, 0.35, -0.4}) {                                         // slows down as PX4 does (RO_DECEL_LIM or slower)
    Sim s; s.run(1, v0, 0.0, false);
    double v = v0;
    for (int k = 0; k < 300; ++k) {
      EXPECT_LT(s.run(0.01, v, 0.0), 0) << v0 << " " << k << " " << s.why;
      v -= std::copysign(std::min(std::fabs(v), 0.008), v0);                      // 0.8 m/s^2
    }
  }
  Sim s; s.run(1, 0.3, 0.0, false); s.run(0.02, 0.3, 0.15);
  EXPECT_GE(s.run(0.5, 0.75, 0.15), 0);                                         // faster than at the entry: never excused
}
TEST(SpeedGuard, OneNoisyMessageAfterTheStop)
{
  Sim s; s.run(5, 0.15, 0.15); s.run(3, 0.0, 0.0);
  EXPECT_LT(s.run(0.01, 0.12, 0.0), 0);
  EXPECT_LT(s.run(3, 0.0, 0.0), 0);
}
TEST(SpeedGuard, NotANumberIsWrong)
{
  Sim s; s.run(3, 0.1, 0.15);
  EXPECT_GE(s.run(1, std::nan(""), 0.15), 0);
}
TEST(SpeedGuard, AStallOfThisProgramIsNoTime)
{
  Sim s; s.run(3, 0.1, 0.15);
  s.t += 2.0;
  EXPECT_LT(s.run(0.05, 0.30, 0.15), 0);
}
