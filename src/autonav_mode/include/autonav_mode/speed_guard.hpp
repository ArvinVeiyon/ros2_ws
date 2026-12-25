#pragma once
// SPEED GUARD (2026-12-26, Codex: "the cap limits commands, there is no measured-speed cutoff"). Pure logic, no ROS (test/test_speed_guard.cpp).
// The wheels' own speed against what AutoNav may do. A verdict makes the disarm guard stop the heartbeat: PX4 disarms about 1 s later.
// It uses the same wheel speed as the speed loop, so it cannot see a wrong scale or slipping wheels: the manager compares those with the map.

#include <algorithm>
#include <cmath>

namespace autonav_mode
{

struct SpeedGuardConfig
{
  double margin{0.10};      // [m/s] above the cap ...
  double for_s{0.3};        // [s] ... this long
  double hard{0.30};        // [m/s] above the cap: at once (two messages)
  double back{0.08};        // [m/s] backwards, for_s long. AutoNav never backs up
  double still{0.08};       // [m/s] still rolling ...
  double stop_s{1.5};       // [s] ... this long after the command became zero
  double settle_s{1.5};     // [s] after entering AutoNav: the pilot may have been driving
};

class SpeedGuard
{
public:
  explicit SpeedGuard(const SpeedGuardConfig & c) : _c(c) {}

  // On every wheel message. driving: armed and AutoNav is running. out: the speed AutoNav sends now. -> nullptr, or what is wrong
  const char * update(double now, bool driving, double v, double cap, double out)
  {
    // Counted in steps: when this program stood still, its messages were waiting.
    const double dt = std::clamp(now - _t, 0.0, 0.15);
    _t = now;
    if (!driving) {
      _in = _fast = _back = _zero = 0.0;
      _hard = 0;
      return nullptr;
    }
    _in += dt;
    _zero = out == 0.0 ? _zero + dt : 0.0;
    if (_in < _c.settle_s) {return nullptr;}
    // written so that a NaN counts as wrong
    _hard = !(std::fabs(v) <= cap + _c.hard) ? _hard + 1 : 0;
    _fast = !(std::fabs(v) <= cap + _c.margin) ? _fast + dt : 0.0;
    _back = v < -_c.back ? _back + dt : 0.0;
    if (_hard >= 2 || _fast >= _c.for_s) {return "overspeed";}
    if (_back >= _c.for_s) {return "rolling_back";}
    if (_zero >= _c.stop_s && std::fabs(v) > _c.still) {return "not_stopping";}
    return nullptr;
  }

private:
  SpeedGuardConfig _c;
  double _t{0.0}, _in{0.0}, _fast{0.0}, _back{0.0}, _zero{0.0};
  int _hard{0};
};

}  // namespace autonav_mode
