#pragma once
// DISARM GUARD (2026-12-25, operator: "better option is disarmed"; the FC firmware is not to be changed).
// Pure logic, no ROS, unit-tested in test/test_disarm_guard.cpp.
//
// One mechanism only: the heartbeat (/fmu/in/offboard_control_mode). AutoNav is registered in the place of PX4's
// Offboard mode, so PX4 checks the offboard signal: silent for COM_OF_LOSS_T (1 s) => COM_OBL_RC_ACT, which
// MUST be 7 (Disarm) on the FC or this does not stop the rover.
//  - Companion hung, no power, cable off: the heartbeat ends by itself.
//  - Companion works but AutoNav cannot go on: this guard withholds it. Position bad for position_lost_s, PX4 runs
//    another mode although AutoNav is chosen (Land / Descend / its own Offboard, where the rover code may keep
//    the last throttle), or vehicle_status is stale.
// No disarm COMMAND is sent (Codex 12-25): one still on its way could hit a pilot who has just taken Manual. The signal
// check applies to Offboard only, so it can never disarm a rover that is driven by hand.

namespace autonav_mode
{

struct DisarmGuardConfig
{
  double position_lost_s{3.0};   // [s] position bad this long (output already zero) => no heartbeat
  double status_timeout{2.0};    // [s] vehicle_status older than this proves nothing (PX4 sends it at >= 2 Hz)
};

class DisarmGuard
{
public:
  enum class Reason {None, PositionLost, LeftMode};

  explicit DisarmGuard(const DisarmGuardConfig & c) : _c(c) {}

  // On every vehicle_status. chosen: the pilot's mode is AutoNav, OR PX4's internal Offboard: that is where PX4 puts the
  // choice when it drops AutoNav, so it is a fault and no takeover. active: AutoNav is running.
  void onStatus(double now_s, bool armed, bool chosen, bool active)
  {
    _status_at = now_s;
    const bool was_active = _active;
    _session = armed && chosen;
    _active = active;
    if (!_session) {
      _reason = Reason::None;
      _bad_since = -1.0;
    } else if (!active && _reason == Reason::None) {
      _reason = Reason::LeftMode;
    } else if (active && !was_active) {
      _bad_since = -1.0;
    }
  }

  // Control loop only. bad: position unusable now; the output is zero from the first moment.
  void onPosition(double now_s, bool bad)
  {
    if (!_session || !bad) {
      _bad_since = -1.0;
    } else if (_bad_since < 0.0) {
      _bad_since = now_s;
    } else if (_reason == Reason::None && now_s - _bad_since >= _c.position_lost_s) {
      _reason = Reason::PositionLost;
    }
  }

  // Latched until disarmed or another mode is chosen.
  bool tripped() const {return _reason != Reason::None;}
  Reason reason() const {return _reason;}

  // Outside a session the heartbeat comes from a timer: PX4 refuses to enter AutoNav without it.
  // In a session ONLY the control loop may send it: a timer would keep a dead loop alive.
  bool heartbeatFromTimer(double now_s) const {return fresh(now_s) && !_session;}
  bool heartbeatFromLoop(double now_s) const {return fresh(now_s) && _active && _reason == Reason::None;}

private:
  bool fresh(double now_s) const {return _status_at >= 0.0 && now_s - _status_at < _c.status_timeout;}

  DisarmGuardConfig _c;
  double _status_at{-1.0};
  bool _session{false};
  bool _active{false};
  double _bad_since{-1.0};
  Reason _reason{Reason::None};
};

}  // namespace autonav_mode
