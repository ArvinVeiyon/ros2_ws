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
  double noise_s{0.1};      // [s] ... and not only in one message
  double settle_s{1.5};     // [s] entered while rolling (the pilot was driving): the entry speed is allowed, sinking to the normal limits in this time.
  double entry_max{1.0};    // [m/s] ... at most this much. From standstill the full limits hold at once (Codex 12-26: they were off for 1.5 s)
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
      _in = _fast = _back = _zero = _roll = 0.0;
      _hard = 0;
      _entered = false;
      return nullptr;
    }
    if (!_entered) {
      _entered = true;
      _entry = std::isfinite(v) ? std::clamp(v, -_c.entry_max, _c.entry_max) : 0.0;
    }
    _in += dt;
    _zero = out == 0.0 ? _zero + dt : 0.0;
    const double left = std::max(0.0, 1.0 - _in / _c.settle_s);          // 1 at the entry, 0 after settle_s
    const double was = std::fabs(_entry) * left;                         // what the pilot's drive still excuses
    const double was_back = std::max(0.0, -_entry) * left;
    // written so that a NaN counts as wrong
    _hard = !(std::fabs(v) <= std::max(cap, was) + _c.hard) ? _hard + 1 : 0;
    _fast = !(std::fabs(v) <= std::max(cap, was) + _c.margin) ? _fast + dt : 0.0;
    _back = v < -(_c.back + was_back) ? _back + dt : 0.0;
    _roll = _zero >= _c.stop_s && std::fabs(v) > _c.still ? _roll + dt : 0.0;
    if (_hard >= 2 || _fast >= _c.for_s) {return "overspeed";}
    if (_back >= _c.for_s) {return "rolling_back";}
    if (_roll >= _c.noise_s) {return "not_stopping";}
    return nullptr;
  }

private:
  SpeedGuardConfig _c;
  double _t{0.0}, _in{0.0}, _fast{0.0}, _back{0.0}, _zero{0.0}, _roll{0.0}, _entry{0.0};
  bool _entered{false};
  int _hard{0};
};

}  // namespace autonav_mode
