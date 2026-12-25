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

#include <algorithm>

namespace autonav_mode
{

struct DisarmGuardConfig
{
  double position_lost_s{3.0};   // [s] position bad this long (output already zero) => no heartbeat
  double bridge_timeout{0.8};    // [s] the position bridge silent this long
  double unused_s{0.5};          // [s] the bridge sends, but PX4 says it does not use it (it says so at once; Codex 12-26)
  double flags_timeout{3.5};     // [s] PX4 repeats it at 1 Hz
  double guess_s{8.0};           // [s] after its end EKF2 still calls a guessed speed valid for 5 s: AutoNav may not begin
  double status_timeout{2.0};    // [s] vehicle_status older than this proves nothing (PX4 sends it at >= 2 Hz)
};

class DisarmGuard
{
public:
  enum class Reason {None, PositionLost, LeftMode, WheelFault, WheelsEnded, WheelsNotUsed};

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

  // rover_ekf_bridge: the wheels swing or slip, so the speed it reports is not the rover's. The loop runs on that speed: end it.
  void onWheelFault(Reason r = Reason::WheelFault)
  {
    if (_session && _reason == Reason::None) {_reason = r;}
  }

  // rover_ekf_bridge says at 5 Hz whether it feeds the speed. When that ends in a drive that began with it, EKF2 guesses the
  // speed for 5 s and the rover ran at twice its command (SITL 12-25). Outdoors (GPS) it never sends, so nothing is watched.
  void onBridge(double now_s, bool sending)
  {
    if (_bridge && !sending) {bridgeEnded(now_s);}
    if (sending) {_guess_until = -1.0;}
    _bridge = sending;
    _bridge_silent = 0.0;
    _checked_at = now_s;
  }
  void checkBridge(double now_s)
  {
    // Counted in steps: when this program (or the whole Pi) stood still for a second, its messages are still in the queue.
    _bridge_silent += std::min(now_s - _checked_at, 0.15);
    const double dt = std::min(now_s - _flags_at, 0.15);     // its own clock: a bridge message in between must not take time away
    _flags_at = now_s;
    _flags_silent += dt;
    _unused = _bridge && _session && (!_used || _flags_silent > _c.flags_timeout) ? _unused + dt : 0.0;
    if (_unused >= _c.unused_s) {onWheelFault(Reason::WheelsNotUsed);}
    _checked_at = now_s;
    if (_bridge && _bridge_silent > _c.bridge_timeout) {
      _bridge = false;
      bridgeEnded(now_s);
    }
    // Entered (or came back from Manual) on a guessed speed.
    if (now_s < _guess_until) {onWheelFault(Reason::WheelsEnded);}
  }

  // estimator_status_flags: does EKF2 have a real speed, from the wheels or from GPS?
  void onSpeedSource(bool used) {_used = used; _flags_silent = 0.0;}

  // Latched until disarmed or another mode is chosen.
  bool driving() const {return _session && _active;}
  bool tripped() const {return _reason != Reason::None;}
  Reason reason() const {return _reason;}

  // Outside a session the heartbeat comes from a timer: PX4 refuses to enter AutoNav without it.
  // In a session ONLY the control loop may send it: a timer would keep a dead loop alive.
  bool heartbeatFromTimer(double now_s) const {return fresh(now_s) && !_session && now_s >= _guess_until;}
  bool heartbeatFromLoop(double now_s) const {return fresh(now_s) && _active && _reason == Reason::None && now_s >= _guess_until;}

private:
  bool fresh(double now_s) const {return _status_at >= 0.0 && now_s - _status_at < _c.status_timeout;}

  DisarmGuardConfig _c;
  double _status_at{-1.0};
  bool _session{false};
  bool _active{false};
  double _bad_since{-1.0};
  Reason _reason{Reason::None};
  void bridgeEnded(double now_s)
  {
    _guess_until = now_s + _c.guess_s;
    onWheelFault(Reason::WheelsEnded);
  }

  bool _bridge{false};
  double _guess_until{-1.0};
  double _bridge_silent{0.0}, _checked_at{0.0};
  bool _used{false};
  double _flags_silent{0.0}, _unused{0.0}, _flags_at{0.0};
};

}  // namespace autonav_mode
