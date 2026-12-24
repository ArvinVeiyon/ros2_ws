#pragma once
// MOTION PERMIT GATE (2026-12-24, Codex review finding 6). Pure logic, no ROS, unit-tested
// (test/test_motion_permit.cpp). What the permit is and why it lives downstream: mode.hpp kPermitTimeout.
//
// /cmd_vel passes only while the permit is fresh, AND only a /cmd_vel received after this permit opened.
//  * Fresh counts from the permit's own STAMP, so one delivered late buys no extra time. The stamp is
//    ROZ-NAV2's clock, the age is taken on the companion's: both follow NTP (~1 ms apart, 12-24). If they
//    drift apart by more than the timeout, every permit is dead on arrival: the rover stands still.
//  * Every goal has its own permit id. A new id re-opens the gate, so the last command of the previous
//    goal cannot come back to life, however quickly Start follows Stop. "revoke" closes it at once.

#include <algorithm>
#include <string>

namespace autonav_mode
{

class MotionPermit
{
public:
  static constexpr double kFutureTolerance = 0.2;  // [s] stamp ahead of our clock

  explicit MotionPermit(double timeout_s) : _timeout(timeout_s) {}

  // Returns false if the permit was rejected for its stamp. now_s is a steady clock.
  bool onPermit(double now_s, double stamp_age_s, const std::string & id)
  {
    if (id.empty() || id == "revoke") {
      _open = false;
      return true;
    }
    if (!(stamp_age_s >= -kFutureTolerance && stamp_age_s < _timeout)) {  // NaN => rejected
      return false;
    }
    if (!fresh(now_s) || id != _id) {
      _open_since = now_s;
      _id = id;
    }
    _open = true;
    _issued = now_s - std::max(0.0, stamp_age_s);
    return true;
  }

  bool fresh(double now_s) const {return _open && now_s - _issued < _timeout;}

  bool allows(double now_s, double cmd_time_s) const {return fresh(now_s) && cmd_time_s >= _open_since;}

private:
  double _timeout;
  bool _open{false};
  double _issued{0.0};
  double _open_since{0.0};
  std::string _id;
};

}  // namespace autonav_mode
