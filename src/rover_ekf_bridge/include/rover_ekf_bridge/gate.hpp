#pragma once
// BRIDGE GATE (2026-12-25): may the wheel speed go to EKF2 now? Pure logic, no ROS (test/test_gate.cpp).
//
// The program runs from boot but sends NOTHING until rover_nav_manager asks for it, which it does only for a loaded
// goal, a valid map position and the operator's "Terra is on the floor". Nothing on the rover can prove the floor, and with the
// wheels in the air the closed speed loop swings back and forth until a disarm (07-22).
//
//  begin    disarmed, fresh vehicle_status and /odom, standing still_s, a request with an id that never had a fault.
//  keep     while ARMED whatever happens to the request: a lost link or a dead manager must not take the velocity
//           away from a driving rover (autonav_mode's motion permit stops it then, on a good velocity).
//  end      ONLY on a fresh "disarmed" from PX4: no fresh request any more, a fault, or no usable wheel data.
//  fault    wheels swinging, nothing usable sent, vehicle_status silent (seen here) or slipping (seen by the manager against the map). fault() makes autonav_mode's
//           disarm guard let PX4 disarm FIRST; the speed is still sent until then, because EKF2 would hold the last one for seconds
//           and the speed loop would push against it.

#include <algorithm>
#include <cmath>
#include <deque>
#include <string>

namespace rover_ekf_bridge
{

struct GateConfig
{
  double request_timeout{3.0};   // [s] the manager repeats it at 2 Hz
  double status_timeout{2.0};    // [s] older proves nothing: no begin
  double status_lost_s{5.0};     // [s] FC silent: a fault. It may have been armed since
  double odom_timeout{0.5};      // [s]
  double odom_lost_s{0.8};       // [s] no usable speed sent this long while the speed loop runs: a fault, EKF2 would guess the speed for 5 s
  double still_s{2.0};           // [s] standing this long before it begins
  double still_mps{0.03};
  double swing_mps{0.05};        // a turn of direction counts from this speed on
  int swing_turns{4};            // this many ...
  double swing_window_s{5.0};    // ... within this time. AutoNav never backs up, so a drive has none
};

class Gate
{
public:
  explicit Gate(const GateConfig & c) : _c(c) {}

  // what: "on" / "off" / "fault", id: the confirmation it belongs to
  void onRequest(double now, const std::string & what, const std::string & id)
  {
    _req_t = now;
    _want = what == "on" && !id.empty();
    if (_want) {_req_id = id;}
    if (what == "fault" && _sending && id == _id) {fail("wheels_slip");}
  }

  // manual: the pilot drives the motors directly, no speed loop, so nothing can swing by itself
  void onStatus(double now, bool armed, bool manual)
  {
    _status_t = now;
    _armed = armed;
    _manual = manual;
    if (!armed || manual) {_turns.clear(); _sign = 0;}
    if (!armed && !_fault.empty()) {stop();}
  }

  // Only usable messages: finite and fresh (main.cpp)
  void onOdom(double now, double vx, double wz)
  {
    const bool gap = _odom_t < 0.0 || now - _odom_t > _c.odom_timeout;
    _odom_t = now;
    // written so that a NaN counts as moving
    if (gap || !(std::fabs(vx) <= _c.still_mps && std::fabs(wz) <= 0.1)) {_still_since = now;}
    if (!_sending || !_armed || _manual || !(std::fabs(vx) >= _c.swing_mps)) {return;}
    const int s = vx > 0.0 ? 1 : -1;
    if (_sign != 0 && s != _sign) {
      _turns.push_back(now);
      while (!_turns.empty() && now - _turns.front() > _c.swing_window_s) {_turns.pop_front();}
      if (static_cast<int>(_turns.size()) >= _c.swing_turns) {fail("wheels_swing");}
    }
    _sign = s;
  }

  // A fresh, finite speed has really gone out. Broken wheel data that keeps coming is as bad as none (Codex 12-25).
  void onSent() {_silent = 0.0;}

  // Call often. true = send the wheel speed.
  bool update(double now)
  {
    // Counted in steps: when this program stood still, the wheel data waits in its queue.
    _silent += std::min(now - _checked, 0.15);
    _checked = now;
    const bool asked = _want && now - _req_t < _c.request_timeout && _req_id != _bad_id;
    if (_sending) {
      const double deaf = now - _status_t;
      if (!_armed && deaf <= _c.status_timeout) {
        if (!_fault.empty() || !asked || _req_id != _id || _silent > _c.odom_lost_s) {stop();}
      } else if (deaf > _c.status_lost_s) {
        fail("px4_silent");
      } else if (_armed && !_manual && _silent > _c.odom_lost_s) {
        fail("wheel_data_lost");
      }
      return _sending;
    }
    if (!asked) {
      _why = _bad_id.empty() ? "not_asked" : _last_fault;     // said until another confirmation comes
    } else if (_status_t < 0.0 || now - _status_t > _c.status_timeout) {
      _why = "no_px4_status";
    } else if (_armed) {
      _why = "armed";
    } else if (_odom_t < 0.0 || now - _odom_t > _c.odom_timeout) {
      _why = "no_wheel_data";
    } else if (now - _still_since < _c.still_s) {
      _why = "moving";
    } else {
      _sending = true;
      _silent = 0.0;
      _id = _req_id;
      _why = "";
      _turns.clear();
      _sign = 0;
    }
    return _sending;
  }

  bool sending() const {return _sending;}
  bool fault() const {return !_fault.empty();}
  const std::string & lastFault() const {return _last_fault;}
  const std::string & why() const {return _why;}     // why nothing is sent
  // whom the state is about: the confirmation in use, or the one that ended in a fault
  const std::string & id() const {return !_sending && !_bad_id.empty() && _why == _last_fault ? _bad_id : _id;}

private:
  void fail(const char * what)
  {
    if (_sending && _fault.empty()) {
      _fault = _last_fault = what;
      _bad_id = _id;                                  // never again on this confirmation
    }
  }

  void stop()
  {
    _sending = false;
    _why = _fault.empty() ? "not_asked" : _fault;
    _fault.clear();
    _id.clear();
    _turns.clear();
    _sign = 0;
  }

  GateConfig _c;
  bool _want{false}, _armed{true}, _manual{false}, _sending{false};     // armed until PX4 says otherwise
  double _req_t{-1e9}, _status_t{-1.0}, _odom_t{-1.0}, _still_since{0.0};
  double _silent{0.0}, _checked{0.0};
  std::string _req_id, _id, _bad_id, _fault, _last_fault, _why{"not_asked"};
  std::deque<double> _turns;
  int _sign{0};
};

}  // namespace rover_ekf_bridge
