#pragma once
// POSITION WAIT (2026-12-24, operator requirement: "GPS degrades mid-mission => WAIT, never drive on a
// bad position"). Pure logic, no ROS, so it is unit-tested (test/test_position_wait.cpp).
//
// Why it must exist and why HERE (px4_rover_control_scope 12-24, read from firmware a52c38b07d,
// untested): AutoNav needs STRICT local position (eph < COM_POS_FS_EPH = 5 m). Above it PX4 falls to
// Land, RoverDifferential has no Land case, and its reset() does NOT clear DifferentialActControl --
// the LAST THROTTLE IS HELD and the rover may keep driving. PX4 never "waits". So the wait must bring
// the throttle to zero BEFORE eph reaches 5 m: then the throttle PX4 holds is zero. rover_nav_manager
// also stops at eph 3 m (the polite path); this latch is the guaranteed one -- it works with the manager
// dead, Nav2 still publishing, or no manager at all.
//
// Rule: hold zero when eph > eph_stop, eph is not finite, xy is not valid, or the position message is
// stale. Release only after eph <= eph_release (and fresh, valid) for release_hold seconds. Release
// does NOT make the rover drive by itself: something upstream still has to command motion (the nav
// manager holds in `holding` until the operator presses Start).

#include <cmath>

namespace autonav_mode
{

struct PositionWaitConfig
{
  double eph_stop{3.5};      // [m] < COM_POS_FS_EPH 5 with margin for the ramp to zero
  double eph_release{3.0};   // [m] hysteresis; = rover_nav_manager eph_max, so a Start it allows is not clamped
  double release_hold{3.0};  // [s] good this long before releasing
  double timeout{0.5};       // [s] position message older => treated as bad
};

class PositionWait
{
public:
  explicit PositionWait(const PositionWaitConfig & c) : _c(c) {}

  // Starts HOLDING: until a fresh, good position proves otherwise (never initialise optimistically).
  // msg_age_s < 0 means "never received".
  bool update(double now_s, double msg_age_s, double eph, bool xy_valid)
  {
    const bool fresh = msg_age_s >= 0.0 && msg_age_s < _c.timeout;
    const bool bad = !fresh || !xy_valid || !std::isfinite(eph) || eph > _c.eph_stop;
    const bool good = fresh && xy_valid && std::isfinite(eph) && eph <= _c.eph_release;
    _bad = bad;
    if (bad) {
      _holding = true;
      _good_since = -1.0;
    } else if (_holding) {
      if (!good) {
        _good_since = -1.0;                       // between release and stop: stay holding
      } else if (_good_since < 0.0) {
        _good_since = now_s;
      } else if (now_s - _good_since >= _c.release_hold) {
        _holding = false;
        _good_since = -1.0;
      }
    }
    return _holding;
  }

  bool holding() const {return _holding;}
  bool bad() const {return _bad;}   // unusable at the last update, without the release delay

private:
  PositionWaitConfig _c;
  bool _holding{true};
  bool _bad{true};
  double _good_since{-1.0};
};

}  // namespace autonav_mode
