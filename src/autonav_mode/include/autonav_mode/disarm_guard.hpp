#pragma once
// DISARM GUARD (2026-12-25, operator: "better option is disarmed"; the FC firmware is not to be changed).
// Pure logic, no ROS, unit-tested in test/test_disarm_guard.cpp.
//
// Two ways to a disarm:
//  1. The companion goes SILENT (hung, no power, cable). AutoNav is registered in the place of PX4's Offboard mode, so
//     PX4 checks the offboard signal: no /fmu/in/offboard_control_mode for COM_OF_LOSS_T => COM_OBL_RC_ACT.
//     That FC parameter MUST be 7 (Disarm) or this does not stop the rover.
//  2. The companion WORKS but AutoNav cannot go on: position lost for position_lost_s, or PX4 left AutoNav by itself
//     (Land / Descend, where the rover code may keep the last throttle). Then it sends the disarm command
//     and withholds the heartbeat, so PX4 also gets there alone if the command does not arrive.
//
// "Session" = armed AND the pilot's chosen mode is AutoNav. Switching to Manual ends it at once: this guard never
// disarms a rover that somebody drives by hand.

namespace autonav_mode
{

struct DisarmGuardConfig
{
  double position_lost_s{3.0};   // [s] position bad this long (output already zero) => disarm
  double left_mode_s{0.3};       // [s] PX4 runs another mode although AutoNav is chosen => disarm
};

class DisarmGuard
{
public:
  enum class Reason {None, PositionLost, LeftMode};

  explicit DisarmGuard(const DisarmGuardConfig & c) : _c(c) {}

  // From vehicle_status and from the guard timer.
  void updateStatus(double now_s, bool armed, bool chosen, bool active)
  {
    _session = armed && chosen;
    _active = active;
    if (!_session) {
      _reason = Reason::None;
      _bad_since = _left_since = -1.0;
      _was_good = false;
      return;
    }
    if (active) {
      _left_since = -1.0;
    } else if (_left_since < 0.0) {
      _left_since = now_s;
    } else if (_reason == Reason::None && now_s - _left_since >= _c.left_mode_s) {
      _reason = Reason::LeftMode;
    }
  }

  // From the control loop only. released: position wait lets the rover drive. bad: position unusable now.
  // A position that was never good in this session does not disarm: the output has been zero all the time.
  void updatePosition(double now_s, bool released, bool bad)
  {
    if (!_session) {
      return;
    }
    if (!bad) {
      _bad_since = -1.0;
      _was_good = _was_good || released;
    } else if (_was_good) {
      if (_bad_since < 0.0) {
        _bad_since = now_s;
      } else if (_reason == Reason::None && now_s - _bad_since >= _c.position_lost_s) {
        _reason = Reason::PositionLost;
      }
    }
  }

  // Latched until disarmed or another mode is chosen.
  bool wantDisarm() const {return _reason != Reason::None;}
  Reason reason() const {return _reason;}

  // Outside a session the heartbeat comes from the timer: PX4 refuses to enter AutoNav without it.
  // In a session ONLY the control loop may send it: a timer would keep a dead loop alive.
  bool heartbeatFromTimer() const {return !_session;}
  bool heartbeatFromLoop() const {return _session && _active && _reason == Reason::None;}

private:
  DisarmGuardConfig _c;
  bool _session{false};
  bool _active{false};
  bool _was_good{false};
  double _bad_since{-1.0};
  double _left_since{-1.0};
  Reason _reason{Reason::None};
};

}  // namespace autonav_mode
