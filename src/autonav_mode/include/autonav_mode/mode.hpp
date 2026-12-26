#pragma once

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/control/setpoint_types/experimental/rover/speed_rate.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/estimator_status_flags.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <stdexcept>

#include "autonav_mode/motion_permit.hpp"
#include "autonav_mode/disarm_guard.hpp"
#include "autonav_mode/position_wait.hpp"
#include "autonav_mode/speed_guard.hpp"

static const std::string kModeName = "AutoNav";

// Indoor safety envelope (R3/R5 of docs/rover_autonav_requirements.md).
// Below RO_YAW_RATE_LIM=1.57 on the FC.
static constexpr float kMaxSpeed = 0.8f;      // [m/s]
static constexpr float kMaxYawRate = 1.0f;    // [rad/s]
// cmd_vel older than this -> zero setpoint (R5.3 watchdog)
static constexpr double kCmdVelTimeout = 0.5;  // [s]

// MOTION PERMIT (2026-12-24, Codex review of rover_nav_manager, critical #1). With
// motion_permit.required, /cmd_vel is obeyed ONLY while rover_nav_manager's
// /nav_manager/motion_permit (std_msgs/Header, 10 Hz while a leg is driven) is fresher than
// motion_permit.timeout. Why it must live HERE: cancelling a Nav2 goal is asynchronous and
// unconfirmed, and the velocity smoother keeps /cmd_vel fresh, so the 0.5 s watchdog above
// cannot catch a dead manager, a lost cancel or an orphaned goal. The permit expires by itself.
// Default OFF so the odom-frame stack (nav2_forward_flat, no manager) behaves exactly as before;
// the map-frame stack (nav2_map_nav + manager) must run with it ON.
static constexpr double kPermitTimeout = 0.3;    // [s] 3 missed permits at 10 Hz
static constexpr double kPermitMaxSpeed = 0.30;  // [m/s] hard cap while the permit is required (indoor limit)

// POSITION WAIT (2026-12-24): zero output while PX4's eph is near COM_POS_FS_EPH, so the throttle PX4
// holds after its Land fallback is zero. Logic + rationale: position_wait.hpp. Default OFF (deploying it
// is the operator's go): indoors eph can sit between 3.5 and 5 m, where AutoNav runs today.

// Reflex collision-stop defaults (overridable via ROS params, "collision.*").
// This is the last line of defence: it sits inside the executor — the single
// funnel to the motors — so it applies no matter who publishes /cmd_vel
// (a test script, Nav2, a joystick). It REMOVES forward motion and, when
// blocked, also CAPS yaw; reverse always passes through so the vehicle can
// back off.
//
// Distances below are CLEARANCE AT THE FRONT BUMPER, not raw /scan range.
// Getting this wrong is what put the rover into a wall on 2026-07-28: 0.60 m of
// raw range was only 0.255 m of actual bumper clearance. Since 2026-12-20 both
// sources are placed in base_link with their mount pose and the clearance is
// x - kFootprintFront (the real bumper); see kCameraX and kLidarX.
static constexpr double kStopDistance = 0.35;    // [m] block forward if bumper closer than this
static constexpr double kClearDistance = 0.50;   // [m] release only once farther than this (hysteresis)
// Outer bound only, cheap reject; the CORRIDOR decides what is in the path. Was 0.35
// (~20 deg). After the 2026-12-19 move of the camera to the front edge that cut the
// front corners: an obstacle at a corner, 0.35 m ahead, sits ~23 deg off the lens
// axis and was rejected before the corridor test ever ran. +/-90 deg = "in front".
static constexpr double kSectorHalfAngle = 1.57; // [rad]
// Half the width of the corridor the body sweeps. The top plate is 0.450 m wide
// (the wheels sit INBOARD of it, so the 0.31 m track is the wrong number), giving
// a half-width of 0.225 m; 0.275 adds ~5 cm of margin per side for heading error.
// This, not the sector angle, is what decides whether an obstacle is in the path.
// CORRECTED 2026-08-01: was 0.25, derived from a plate width of 0.405 m that
// docs/rover_autonav_requirements.md:75 supersedes ("07-21 said 0.405 - wrong").
// 0.25 still covered the body, so nothing in the path was missed, but it left
// 2.5 cm of heading-error margin per side rather than the 5 cm claimed here.
static constexpr double kCorridorHalfWidth = 0.275;  // [m]
static constexpr double kScanTimeout = 0.5;      // [s] /scan older than this -> perception stale
// PERCEPTION-HEALTH GATE. Fraction of the WHOLE scan that must carry a valid
// range before the clearance test is allowed to run at all.
//
// This exists because of the 2026-08-10 00:30 wall contact. A fresh scan that
// returns ZERO valid rays in the corridor yields min_x = inf => clearance = inf
// => "farther than clear_distance" => UNBLOCKED. The rover ratcheted into a wall
// through alternating glimpses, each blocking correctly and each released by the
// blind frame that followed:
//     BLOCK 0.35 -> clear inf -> BLOCK 0.11 -> clear 0.38 -> BLOCK 0.26 -> clear inf -> BLOCK 0.08
// scan_fresh was "yes" the whole way. The stale-scan fail-safe below covers a
// scan that stops ARRIVING; it did not cover one that arrives EMPTY. "Cannot
// see" was being read as "nothing there" — the same fail-open class as the
// dropped-ray bug already fixed at the footprint, missed here.
//
// It cannot be gated on "0 rays in the corridor": a genuinely empty room gives
// that too. The discriminator is validity across the FULL scan, which does not
// depend on where the rover is pointed. MEASURED 2026-08-10 on this camera:
// healthy = 560/640 = 87.5% (corridor 222/276), stable to <0.5% run to run;
// blind ~= 0%. 0.35 sits ~2.5x below healthy and far above blind.
//
// FAILS SAFE BY CONSTRUCTION: anything that destroys returns — a starved camera,
// a surface with no IR return, an obstacle inside the 0.308 m depth minimum —
// drives the fraction DOWN and therefore blocks. The cost is that a genuinely
// open space larger than range_max also reads as low-validity and blocks; that
// is the correct direction to be wrong, and indoors it does not arise.
static constexpr double kMinValidFraction = 0.35;  // [0-1] of the whole scan
// CAMERA MOUNT in base_link. Replaces kFrontOverhang (0.337, measured 2026-07-28 with
// the camera at the rotation centre). The 2026-12-19 remount put the lens at the front
// edge, and the reflex was never updated: it kept subtracting 0.337 (stopping ~0.32 m
// early) and its sensor-relative footprint reject treated the first ~0.39 m past the
// bumper as the rover's own body -- a fail-open strip, found 2026-12-20. Same values as
// depth_to_scan.launch.py (cam_x/cam_y, live since 2026-12-19). Pitch (1.8 deg) ignored
// as before: it moves a 1 m return by < 1 mm in x. Re-check if the camera is remounted.
static constexpr double kCameraX = 0.331;        // [m] base_link -> lens, forward
static constexpr double kCameraY = 0.0475;       // [m] base_link -> lens, left
// The depth MINIMUM, from the lens. At the front-edge mount it ends only
// kCameraX + 0.308 - kFootprintFront = 0.294 m past the bumper, just inside the 0.35 m
// stop: coast a few cm past the stop and the obstacle's pixels go INVALID, the corridor
// reads empty (inf) and a plain hysteresis would RELEASE -- the 2026-08-10 ratchet again.
// Hence the camera's own block is never released by an empty corridor; see forwardBlocked().
static constexpr double kCameraMinRange = 0.308; // [m] (documentation; the scan range_min applies)
// Vehicle footprint in base_link, used to reject the rover's own bodywork from a
// height-aware scan. The top plate is 0.730 x 0.450 m with the rotation centre
// 0.345 m back from the tip => x in [-0.385, +0.345], |y| <= 0.225.
// Full derivation and the consumer list: docs/rover_geometry.md.
static constexpr double kFootprintFront = 0.345;      // [m] base_link -> front plate tip
static constexpr double kFootprintHalfWidth = 0.225;  // [m] half of the 0.450 m plate
// Grown before the reject test, for two reasons.
//
// 1. The plate's own edges lie EXACTLY on the footprint boundary, so a bare strict
//    inequality lets the edge itself leak through as an obstacle (observed at
//    bearing 35 deg / range 0.392 m, precisely where the side edge sits). It also
//    absorbs static-TF and measurement error, ~1 cm on front_overhang.
//
// 2. MIXED PIXELS AT THE PLATE EDGE. The depth camera interpolates across the
//    discontinuity between the deck edge and the distant floor, producing points
//    that belong to NEITHER surface. Confirmed visually 2026-08-01: flush with the
//    plate edge, nothing physically there. They are NOT removable by filtering:
//      - the SDK's DispOutliersFilter and FalsePositiveFilter are NOT SUPPORTED by
//        this device; TemporalFilter and SpatialAdvancedFilter were measured and
//        changed nothing (38.6 +/-7.3 baseline vs 41.0 +/-14.3 and 32.1 +/-9.8);
//      - a temporal-persistence test does not discriminate either, because these
//        beams are present in EVERY frame and merely jitter in range.
//    They are, however, BOUNDED. Measured extent past the 0.345 m edge:
//        x 0.35-0.40  71 pts   |   x 0.40-0.50  ZERO   |   x 0.50+ unrelated
//    so 0.06 clears the skirt with a 10 cm clean gap beyond it.
//
// COST of 0.06: blind from 0.345 to 0.405 m, i.e. the first 60 mm past the bumper.
// Operationally irrelevant for this reflex, which blocks at 0.35 m of bumper
// clearance (x = 0.687) and so has already stopped long before anything reaches
// 0.405 m. It matters only if the vehicle is placed inside its own stop distance.
static constexpr double kFootprintMargin = 0.06;      // [m]
// While blocked, yaw is capped rather than freed: enough authority to turn away,
// not enough to lunge. An asymmetric skid-steer spin TRANSLATES, which is how an
// ungated yaw leg reached the wall despite the forward brake working correctly.
static constexpr double kBlockedYawRate = 0.3;   // [rad/s] max |yaw| while blocked
// NO-PIVOT GUARD, added 2026-11-29 (operator: "no pivots from rest"). The rover has
// NO side or rear sensing, so a turn on the spot swings the 0.73 m body through space
// nothing on it can see. Nav2's PreferForward critic does NOT prevent this: measured
// disarmed 11-29, 198/200 /cmd_vel samples were in-place rotation with it loaded.
// So the funnel enforces a minimum turning radius: |yaw| <= |speed| / radius.
// Zero speed => zero yaw. Applied AFTER the reflex, so a blocked rover STOPS rather
// than rotating away at kBlockedYawRate (that rotation is exactly the blind pivot).
// 0.30 m > half the 0.31 m track => the inner wheels still roll forward in a turn.
// The floor (0.155 = track/2) is what makes "no pivot" true; it cannot be disabled.
static constexpr double kMinTurnRadius = 0.30;   // [m]
// LIDAR, added 2026-12-20: the D500 360 lidar on ROZ-NAV2 (/scan_lidar_raw since 12-21 -- the
// mast pillars + GPS antenna are kept as the self-witness) is a SECOND reflex source. Either
// source can block; the lidar can never release a block the camera holds.
// Unlike the camera path, the lidar path works in base_link: each ray is placed with
// the lidar's mount pose (same values as the static TF in d500_lidar.launch.py,
// verified against camera depth to a 0.05 m median), so clearance is measured from
// the real bumper (kFootprintFront) with no overhang constant and no blind strip.
static constexpr double kLidarX = 0.331;         // [m] base_link -> lidar, forward
static constexpr double kLidarY = 0.0475;        // [m] base_link -> lidar, left
static constexpr double kLidarYaw = -1.5708;     // [rad] lidar 0 deg faces the rover's right
// ~8-9 Hz, gaps ~0.12 s => 0.5 s is four missed scans.
static constexpr double kLidarTimeout = 0.5;     // [s]
// A COMPLETE scan, not a SEEING one. The camera's valid-fraction gate does not
// transfer: time-of-flight returns nothing where nothing is in range, so an open
// field is a near-empty scan by right. What a lidar can fail at is arriving short
// (driver hiccup, partial revolution); a full D500 scan is ~500 beams.
static constexpr int kLidarMinBeams = 300;
// SELF-WITNESS, added 2026-12-21 (review finding 3). The driver writes NaN both for "no return"
// and for a fault, so a full-length scan of nothing but NaN looked like open space and released
// the lidar block. But the lidar ALWAYS sees the rover's own mast pillars + GPS antenna behind
// it: measured 12-21, 14-18 returns per scan, min 14 over 119 scans. Fewer than this many
// returns inside the body outline => the lidar is not seeing => treated as stale (fail closed).
// Hence the reflex reads /scan_lidar_RAW (the self-filter removes exactly these); it already
// ignores everything behind the bumper, and in front of it raw == filtered (margin_front 0).
static constexpr int kLidarMinSelfReturns = 5;
static constexpr double kFootprintRear = -0.385;  // [m] base_link -> rear, nav2_forward_flat.yaml
static constexpr double kStampRebaseline = 2.0;   // [s] see newStamp()
// CAMERA HOLD RELEASE BY MEASURED RETREAT, added 2026-12-21 (review finding 1). A reverse
// COMMAND used to clear the camera hold, and so did re-activation -- neither proves the
// rover moved, and an obstacle inside the camera's depth minimum is invisible, so the hold
// is the only memory of it. Now the hold releases only on a MEASURED camera clearance
// > clear_distance, or once /odom (wheel ERPM) has integrated this much reverse travel since
// the hold was last (re)asserted. It must exceed the camera blind zone past the bumper
// (kCameraX + kCameraMinRange - kFootprintFront = 0.294 m): a smaller retreat (0.10 m, as first
// written -- caught by the Codex re-review) leaves an obstacle that was at the bumper still
// invisible, and forward would be released into it. 0.35 m = the stop distance: whatever is
// there is back in view and re-blocks normally; the margin also absorbs reverse wheel slip.
// No /odom => no release by retreat (fail closed).
static constexpr double kCamRetreatRelease = 0.35;  // [m]
static constexpr double kOdomMaxGap = 0.25;         // [s] longer gaps are not integrated

class AutoNavMode : public px4_ros2::ModeBase {
 public:
  // activateEvenWhileDisarmed: without it px4_ros2 sets is_active only when
  // (nav_state matches AND armed) -- see ModeBase::vehicleStatusUpdated -- so a
  // DISARMED mode switch moves nav_state to 23 while updateSetpoint() is never
  // called at all. The mode looks selected and is not running. That cost a test
  // run on 2026-08-11: the acting path could not be observed disarmed, because
  // there was no acting path executing to observe.
  //
  // With it, the full control loop (including the collision reflex) runs while
  // disarmed, so the brake can be validated against a REAL setpoint with the
  // wheels physically unable to turn. Disarmed setpoints reach no actuator.
  explicit AutoNavMode(rclcpp::Node& node)
      : ModeBase(node, makeSettings(node)),
        _node(node)
  {
    _rover_setpoint = std::make_shared<px4_ros2::RoverSpeedRateSetpointType>(*this);

    // --- reflex collision-stop parameters ---
    // All READ-ONLY and range-checked. They are read once, here, so a later
    // `ros2 param set` used to report success while the old value stayed active --
    // an operator tuning on the floor was told 0.6 and got 0.35. Now it is refused.
    // An out-of-range override at launch throws, so the node never starts on a
    // value that silently disables the reflex (e.g. min_valid_fraction 0).
    _collision_enabled = node.declare_parameter<bool>("collision.enabled", true, readOnly());
    _stop_distance = node.declare_parameter<double>("collision.stop_distance", kStopDistance,
        readOnly(0.10, 1.50));
    _clear_distance = node.declare_parameter<double>("collision.clear_distance", kClearDistance,
        readOnly(0.10, 2.00));
    _sector_half = node.declare_parameter<double>("collision.sector_half_angle", kSectorHalfAngle,
        readOnly(0.05, 1.57));
    // Floor is the body half-width: a narrower corridor would miss obstacles in the path.
    _corridor_half_width = node.declare_parameter<double>("collision.corridor_half_width",
        kCorridorHalfWidth, readOnly(kFootprintHalfWidth, 0.60));
    _scan_timeout = node.declare_parameter<double>("collision.scan_timeout", kScanTimeout,
        readOnly(0.05, 1.00));
    _min_valid_fraction = node.declare_parameter<double>("collision.min_valid_fraction",
        kMinValidFraction, readOnly(0.10, 0.95));
    _camera_x = node.declare_parameter<double>("collision.camera_x", kCameraX, readOnly(0.0, 0.80));
    _camera_y = node.declare_parameter<double>("collision.camera_y", kCameraY, readOnly(-0.30, 0.30));
    _footprint_front = node.declare_parameter<double>("collision.footprint_front", kFootprintFront,
        readOnly(0.0, 0.60));
    _footprint_half_width = node.declare_parameter<double>("collision.footprint_half_width",
        kFootprintHalfWidth, readOnly(0.10, 0.40));
    _footprint_margin = node.declare_parameter<double>("collision.footprint_margin", kFootprintMargin,
        readOnly(0.0, 0.15));
    _blocked_yaw_rate = node.declare_parameter<double>("collision.blocked_yaw_rate", kBlockedYawRate,
        readOnly(0.0, 1.00));
    _min_turn_radius = node.declare_parameter<double>("guard.min_turn_radius", kMinTurnRadius,
        readOnly(0.155, 2.00));
    // When /scan is stale/absent: true = fail-safe (block forward, no blind driving),
    // false = permit forward with no perception (drivetrain-only bench runs).
    _require_scan = node.declare_parameter<bool>("collision.require_scan", true, readOnly());
    // Lidar source. Empty topic = lidar path OFF (camera-only, the pre-12-20 behaviour).
    _lidar_topic = node.declare_parameter<std::string>("collision.lidar_topic", "/scan_lidar_raw",
        readOnly());
    _lidar_x = node.declare_parameter<double>("collision.lidar_x", kLidarX, readOnly(0.0, 0.80));
    _lidar_y = node.declare_parameter<double>("collision.lidar_y", kLidarY, readOnly(-0.30, 0.30));
    _lidar_yaw = node.declare_parameter<double>("collision.lidar_yaw", kLidarYaw,
        readOnly(-M_PI, M_PI));
    _lidar_timeout = node.declare_parameter<double>("collision.lidar_timeout", kLidarTimeout,
        readOnly(0.15, 1.00));
    // true = a stale/short lidar blocks forward exactly like a stale camera does.
    _require_lidar = node.declare_parameter<bool>("collision.require_lidar", true, readOnly());
    // 0 disables the self-witness (e.g. masts removed) -- flagged as WEAKENED below.
    _lidar_min_self = static_cast<int>(node.declare_parameter<int64_t>("collision.lidar_min_self_returns",
        kLidarMinSelfReturns, readOnly()));
    _cam_retreat_release = node.declare_parameter<double>("collision.camera_retreat_release",
        kCamRetreatRelease, readOnly(0.30, 1.00));  // floor: never inside the blind zone

    // Cross-parameter checks a per-value range cannot express.
    if (!(_stop_distance < _clear_distance)) {
      throw std::invalid_argument(
          "collision.stop_distance must be < collision.clear_distance (hysteresis would vanish)");
    }
    if (!(_corridor_half_width >= _footprint_half_width)) {
      throw std::invalid_argument(
          "collision.corridor_half_width must be >= collision.footprint_half_width");
    }
    if (!_collision_enabled || !_require_scan ||
        (lidarEnabled() && (!_require_lidar || _lidar_min_self <= 0))) {
      RCLCPP_WARN(_node.get_logger(),
          "⚠️ collision reflex WEAKENED: enabled=%s require_scan=%s require_lidar=%s "
          "lidar_min_self_returns=%d -- bench use only",
          _collision_enabled ? "true" : "false", _require_scan ? "true" : "false",
          _require_lidar ? "true" : "false", _lidar_min_self);
    }

    _permit_required = node.declare_parameter<bool>("motion_permit.required", false, readOnly());
    _permit_timeout = node.declare_parameter<double>("motion_permit.timeout", kPermitTimeout,
        readOnly(0.1, 1.0));
    _permit_max_speed = node.declare_parameter<double>("motion_permit.max_speed", kPermitMaxSpeed,
        readOnly(0.05, 0.5));
    _permit = std::make_unique<autonav_mode::MotionPermit>(_permit_timeout);
    if (_permit_required) {
      _permit_sub = node.create_subscription<std_msgs::msg::Header>(
          "/nav_manager/motion_permit", rclcpp::QoS(1),
          [this](std_msgs::msg::Header::UniquePtr m) {
            const double age = (_node.get_clock()->now() -
                rclcpp::Time(m->stamp, _node.get_clock()->get_clock_type())).seconds();
            if (!_permit->onPermit(_steady.now().seconds(), age, m->frame_id)) {
              RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
                  "motion permit ignored: stamp %.2f s old (clocks out of sync?)", age);
            }
          });
      RCLCPP_INFO(_node.get_logger(), "motion permit REQUIRED (timeout %.2fs, cap %.2fm/s)",
          _permit_timeout, _permit_max_speed);
    }

    _pos_wait_enabled = node.declare_parameter<bool>("position_wait.enabled", false, readOnly());
    autonav_mode::PositionWaitConfig pw;
    pw.eph_stop = node.declare_parameter<double>("position_wait.eph_stop", pw.eph_stop, readOnly(1.0, 4.8));
    pw.eph_release = node.declare_parameter<double>("position_wait.eph_release", pw.eph_release,
        readOnly(0.5, 4.5));
    pw.release_hold = node.declare_parameter<double>("position_wait.release_hold", pw.release_hold,
        readOnly(0.0, 30.0));
    pw.timeout = node.declare_parameter<double>("position_wait.timeout", pw.timeout, readOnly(0.1, 2.0));
    if (!(pw.eph_release < pw.eph_stop)) {
      throw std::invalid_argument("position_wait.eph_release must be < position_wait.eph_stop");
    }
    _pos_wait = std::make_unique<autonav_mode::PositionWait>(pw);
    setupDisarmGuard();
    if (_pos_wait_enabled) {
      _lpos_sub = node.create_subscription<px4_msgs::msg::VehicleLocalPosition>(
          "/fmu/out/vehicle_local_position_v1", rclcpp::SensorDataQoS(),
          [this](px4_msgs::msg::VehicleLocalPosition::UniquePtr m) {
            if (m->timestamp == _lpos_stamp) {
              return;   // the same sample again proves nothing
            }
            _lpos_stamp = m->timestamp;
            _eph = m->eph;
            _xy_valid = m->xy_valid;
            _last_lpos_time = _steady.now();
          });
      RCLCPP_INFO(_node.get_logger(), "position wait ON: zero above eph %.2f m, release below %.2f m for %.1f s",
          pw.eph_stop, pw.eph_release, pw.release_hold);
    }

    _cmd_vel_sub = node.create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(1),
        [this](geometry_msgs::msg::Twist::UniquePtr msg) {
          // NaN must be caught BEFORE clamp: std::clamp(NaN) returns NaN, and NaN fails
          // every comparison in the reflex (`speed > 0`, `abs(yaw) > cap`), so it would
          // reach PX4 untouched. A non-finite command is treated as a fresh STOP.
          if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->angular.z)) {
            _speed = 0.f;
            _yaw_rate = 0.f;
            _last_cmd_time = _steady.now();
            RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
                "non-finite /cmd_vel (x=%f z=%f) -- holding zero", msg->linear.x, msg->angular.z);
            return;
          }
          _speed = std::clamp(static_cast<float>(msg->linear.x), -kMaxSpeed, kMaxSpeed);
          // FRAME CONVERSION, added 2026-09-19. ROS REP-103 is FLU: +angular.z is
          // counter-clockwise = LEFT. PX4 is FRD: +yaw rate is clockwise = RIGHT.
          // This was passed through unnegated, so every Nav2 turn went the WRONG WAY --
          // proven on the floor: commanded +0.4 rad/s, the rover turned right.
          // T3 would have steered INTO the obstacle it was routing around.
          _yaw_rate = std::clamp(-static_cast<float>(msg->angular.z), -kMaxYawRate, kMaxYawRate);
          _last_cmd_time = _steady.now();
        });

    // Which scan feeds the brake. Default stays /scan (depthimage_to_laserscan, a
    // single horizontal row) so behaviour is unchanged unless someone opts in.
    //
    // /scan_3d is the height-aware alternative from rover-scan-3d.service. It is
    // faster (29.2 Hz / 99 ms worst gap vs 23.5 / 233) and sees the class of
    // obstacle a horizontal row cannot -- table tops, low boxes, overhangs.
    // Measured 2026-08-08, rover parked ~3 cm off a rack: the two agree to 6 mm
    // (/scan 0.028 m bumper clearance, /scan_3d 0.034 m), so /scan_3d is not
    // worse on a plain obstacle dead ahead -- but note it reads marginally LESS
    // conservative, and that test cannot show the height-awareness that is the
    // whole point. ⛔ Do NOT flip this until /scan_3d is shown to catch a low or
    // overhanging object that /scan misses; see docs/rover_autonav_collision_stop.md.
    //
    // ⚠️ /scan_3d contains the rover's own top plate BY DESIGN. The footprint
    // rejection in onScan() is what makes that safe -- do not bypass it.
    _scan_topic = node.declare_parameter<std::string>("collision.scan_topic", "/scan");

    // Wheel odometry, for the camera hold's retreat release only. Integrated whether or not
    // the mode is active, so backing off under RC in Manual counts too.
    _odom_sub = node.create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(10),
        [this](nav_msgs::msg::Odometry::UniquePtr msg) { onOdom(*msg); watchSpeed(msg->twist.twist.linear.x); });

    // Sensor data QoS (best-effort) matches typical LaserScan publishers.
    _scan_sub = node.create_subscription<sensor_msgs::msg::LaserScan>(
        _scan_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::LaserScan::UniquePtr msg) { onScan(*msg); });
    if (lidarEnabled()) {
      _lidar_sub = node.create_subscription<sensor_msgs::msg::LaserScan>(
          _lidar_topic, rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::LaserScan::UniquePtr msg) { onLidar(*msg); });
      RCLCPP_INFO(_node.get_logger(),
          "AutoNav collision-stop LIDAR ON on %s: pose base_link (%.3f, %.4f) yaw %.1fdeg, same "
          "bumper stop/clear, corridor=+/-%.2fm about the centreline, timeout=%.2fs min_beams=%d min_self=%d "
          "require_lidar=%s",
          _lidar_topic.c_str(), _lidar_x, _lidar_y, _lidar_yaw * 180.0 / M_PI,
          _corridor_half_width, _lidar_timeout, kLidarMinBeams, _lidar_min_self, _require_lidar ? "yes" : "no");
    } else {
      RCLCPP_WARN(_node.get_logger(), "AutoNav collision-stop LIDAR OFF (collision.lidar_topic empty)");
    }

    RCLCPP_INFO(_node.get_logger(),
        "AutoNav collision-stop %s on %s: bumper stop<%.2fm clear>%.2fm (camera base_link (%.3f, "
        "%.4f), bumper x=%.3f; camera block releases only on measured clear or %.2fm odom retreat) "
        "corridor=+/-%.2fm "
        "sector<=+/-%.0fdeg scan_timeout=%.2fs require_scan=%s "
        "min_valid=%.0f%% footprint x<%.3f&|y|<%.3f (+%.3f margin) rejected blocked_yaw<=%.2frad/s",
        _collision_enabled ? "ON" : "OFF", _scan_topic.c_str(),
        _stop_distance, _clear_distance, _camera_x, _camera_y, _footprint_front,
        _cam_retreat_release, _corridor_half_width, _sector_half * 180.0 / M_PI, _scan_timeout,
        _require_scan ? "yes" : "no", _min_valid_fraction * 100.0,
        _footprint_front, _footprint_half_width, _footprint_margin,
        _blocked_yaw_rate);
    RCLCPP_INFO(_node.get_logger(), "AutoNav no-pivot guard ON: |yaw| <= |speed| / %.3fm",
        _min_turn_radius);

    // Passive diagnostic: reports the collision-stop decision continuously,
    // even while disarmed/inactive, so the brake can be validated on stands
    // (wheels up, NOT armed, no EKF bridge -> no limit-cycle hazard). Edge-
    // triggered: only logs on clear<->BLOCK transitions, so it is not spammy.
    _diag_timer = node.create_wall_timer(std::chrono::milliseconds(200),
        [this]() { diagTick(); });
  }

  void onActivate() override
  {
    // never reuse a stale command from a previous activation
    _speed = 0.f;
    _yaw_rate = 0.f;
    _out_speed = 0.f;
    _last_cmd_time = rclcpp::Time(0, 0, RCL_STEADY_TIME);
    // _blocked_cam is deliberately NOT cleared: it may be the only record of an obstacle
    // now inside the camera's depth minimum. See kCamRetreatRelease.
    _blocked_lidar = false;
    _blocked = _blocked_cam;
    RCLCPP_INFO(_node.get_logger(), "AutoNav activated — holding zero until /cmd_vel arrives%s",
        _blocked_cam ? " (camera hold carried over)" : "");
  }

  void onDeactivate() override
  {
    RCLCPP_INFO(_node.get_logger(), "AutoNav deactivated");
  }

  void updateSetpoint(float /*dt_s*/) override
  {
    const bool cmd_fresh = _last_cmd_time.nanoseconds() > 0 &&
        (_steady.now() - _last_cmd_time).seconds() < kCmdVelTimeout;

    float speed = cmd_fresh ? _speed : 0.f;
    float yaw_rate = cmd_fresh ? _yaw_rate : 0.f;

    // Motion permit (see kPermitTimeout): no fresh permit => zero, whatever /cmd_vel says.
    if (_permit_required) {
      if (!_permit->allows(_steady.now().seconds(), _last_cmd_time.seconds())) {
        if (speed != 0.f || yaw_rate != 0.f) {
          RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
              "motion permit stale, or newer than the command -- /cmd_vel (%.2f m/s, %.2f rad/s) zeroed", speed, yaw_rate);
        }
        speed = 0.f;
        yaw_rate = 0.f;
      }
      // Never backwards on a saved map: nothing looks there and the collision stop is for the front only (Codex 12-26).
      if (speed < 0.f) {
        RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000, "backwards command %.2f m/s zeroed", speed);
        speed = 0.f;
        yaw_rate = 0.f;
      }
      const float cap = static_cast<float>(_permit_max_speed);
      if (speed > cap) {       // the same curve, only slower
        yaw_rate *= cap / speed;
        speed = cap;
      }
    }

    // Position wait (see position_wait.hpp): evaluated every tick, so it tracks eph while idle too.
    if (_pos_wait_enabled) {
      const double age = _last_lpos_time.nanoseconds() > 0 ? (_steady.now() - _last_lpos_time).seconds() : -1.0;
      const bool was = _pos_wait->holding();
      const bool hold = _pos_wait->update(_steady.now().seconds(), age, _eph, _xy_valid);
      if (hold != was) {
        RCLCPP_WARN(_node.get_logger(), "position wait %s (eph %.2f m, xy_valid %d, age %.2f s)",
            hold ? "HOLDING ZERO" : "released", _eph, _xy_valid ? 1 : 0, age);
      }
      if (hold) {
        if (speed != 0.f || yaw_rate != 0.f) {
          RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
              "position wait: /cmd_vel (%.2f m/s, %.2f rad/s) zeroed -- eph %.2f m", speed, yaw_rate, _eph);
        }
        speed = 0.f;
        yaw_rate = 0.f;
      }
      if (_guard) {
        const bool tripped = _guard->tripped();
        _guard->onPosition(_steady.now().seconds(), _pos_wait->bad());
        if (!tripped && _guard->tripped()) {
          tell("position_lost");
        }
      }
    }
    if (_guard && _guard->tripped()) {
      speed = 0.f;
      yaw_rate = 0.f;
    }

    // Second NaN guard at the funnel itself, independent of where the value came from.
    if (!std::isfinite(speed) || !std::isfinite(yaw_rate)) {
      speed = 0.f;
      yaw_rate = 0.f;
    }

    // Reflex collision-stop. Evaluated every tick (not only when driving forward) so
    // the hysteresis state tracks reality continuously and yaw can be capped too.
    // Reverse always passes through so the vehicle can back off.
    if (_collision_enabled && forwardBlocked()) {
      if (!(speed <= 0.f)) {  // written so that NaN, too, counts as forward and is zeroed
        RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
            "collision-stop: forward blocked (bumper camera=%.2fm lidar=%.2fm cam_x=%.2fm)",
            frontClearance(), lidarClearance(), _front_min_range);
        speed = 0.f;
      }
      // Cap, don't cancel: a skid-steer must still be able to rotate away, but an
      // asymmetric spin translates, so unlimited yaw next to an obstacle is a lunge.
      const float cap = static_cast<float>(_blocked_yaw_rate);
      if (std::abs(yaw_rate) > cap) {
        RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
            "collision-stop: yaw capped %.2f -> %.2f rad/s (bumper=%.2fm)",
            yaw_rate, std::copysign(cap, yaw_rate), frontClearance());
        yaw_rate = std::copysign(cap, yaw_rate);
      }
    }

    // No-pivot guard: last, so it also sees the speed the reflex left. See kMinTurnRadius.
    const float max_yaw = std::abs(speed) / static_cast<float>(_min_turn_radius);
    if (std::abs(yaw_rate) > max_yaw) {
      RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
          "no-pivot guard: yaw %.2f -> %.2f rad/s at speed %.2f m/s",
          yaw_rate, std::copysign(max_yaw, yaw_rate), speed);
      yaw_rate = std::copysign(max_yaw, yaw_rate);
    }

    _rover_setpoint->update(speed, yaw_rate);
    _out_speed = speed;

    // LAST, after the setpoint: the sign of life stands for a finished control cycle.
    if (_guard && _guard->heartbeatFromLoop(_steady.now().seconds())) {
      publishHeartbeat();
    }
  }

 private:
  // Disarm guard (disarm_guard.hpp). Read here because it decides the registration: in the place of Offboard,
  // PX4 applies its offboard signal check to AutoNav.
  static px4_ros2::ModeBase::Settings makeSettings(rclcpp::Node & node)
  {
    px4_ros2::ModeBase::Settings s{kModeName};
    s.activateEvenWhileDisarmed(true);
    if (node.declare_parameter<bool>("disarm_guard.enabled", false, readOnly())) {
      s.replaceInternalMode(px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD);
    }
    return s;
  }

  void setupDisarmGuard()
  {
    autonav_mode::DisarmGuardConfig c;
    c.position_lost_s = _node.declare_parameter<double>("disarm_guard.position_lost_s", c.position_lost_s,
        readOnly(0.5, 30.0));
    if (!_node.get_parameter("disarm_guard.enabled").as_bool()) {
      return;
    }
    if (!_pos_wait_enabled) {
      throw std::invalid_argument("disarm_guard.enabled needs position_wait.enabled");
    }
    _guard = std::make_unique<autonav_mode::DisarmGuard>(c);
    _heartbeat_pub = _node.create_publisher<px4_msgs::msg::OffboardControlMode>(
        "/fmu/in/offboard_control_mode", rclcpp::QoS(1).best_effort());
    _status_sub = _node.create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
        [this](px4_msgs::msg::VehicleStatus::UniquePtr m) {
          using VS = px4_msgs::msg::VehicleStatus;
          if (m->timestamp == _status_stamp) {
            return;   // the same sample again proves nothing
          }
          _status_stamp = m->timestamp;
          const bool was = _guard->tripped();
          _guard->onStatus(_steady.now().seconds(), m->arming_state == VS::ARMING_STATE_ARMED,
              m->nav_state_user_intention == id() || m->nav_state_user_intention == VS::NAVIGATION_STATE_OFFBOARD,
              m->nav_state == id());
          if (!was && _guard->tripped()) {
            RCLCPP_ERROR(_node.get_logger(), "PX4 left AutoNav (nav_state %d)", m->nav_state);
            tell("px4_left_autonav");
          }
        });
    _fault_sub = _node.create_subscription<std_msgs::msg::Header>(
        "/rover_ekf_bridge/fault", 1, [this](std_msgs::msg::Header::UniquePtr m) {
          const bool was = _guard->tripped();
          _guard->onWheelFault();
          if (!was && _guard->tripped()) {
            tell(m->frame_id);
          }
        });
    _bridge_sub = _node.create_subscription<std_msgs::msg::String>(
        "/rover_ekf_bridge/state", 1, [this](std_msgs::msg::String::UniquePtr m) {
          watchBridge([&]() {
              _guard->onBridge(_steady.now().seconds(), m->data.find("\"sending\":true") != std::string::npos);
            });
        });
    _flags_sub = _node.create_subscription<px4_msgs::msg::EstimatorStatusFlags>(
        "/fmu/out/estimator_status_flags", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::EstimatorStatusFlags::UniquePtr m) {
          _guard->onSpeedSource(m->cs_ev_vel);      // looked at only while the bridge sends: then it must be the wheels, whatever GPS says
        });
    _stop_pub = _node.create_publisher<std_msgs::msg::String>("/autonav_mode/safety_stop", 10);
    _guard_timer = _node.create_wall_timer(std::chrono::milliseconds(100), [this]() {
        if (_stop_repeat > 0) {
          --_stop_repeat;
          _stop_pub->publish(_stop_msg);
        }
        watchBridge([&]() {_guard->checkBridge(_steady.now().seconds());});
        if (_guard->heartbeatFromTimer(_steady.now().seconds())) {
          publishHeartbeat();
        }
      });
    RCLCPP_INFO(_node.get_logger(), "disarm guard ON: position lost %.1f s => disarm; silent companion => PX4 "
        "disarms ONLY if COM_OBL_RC_ACT = 7", c.position_lost_s);
  }

  // The one place where a safety stop is made known: log, and for rover_nav_manager (it ends the floor confirmation and shows the reason).
  // Zero speed goes out from the next control cycle on (updateSetpoint), the disarm follows about 1 s later.
  void tell(const std::string & reason)
  {
    RCLCPP_ERROR(_node.get_logger(), "disarm guard: %s (wheels %.2f m/s, sent %.2f m/s) -- zero speed, heartbeat stopped", reason.c_str(), _wheel_speed, _out_speed);
    char speed[24] = "null";
    if (std::isfinite(_wheel_speed)) {
      std::snprintf(speed, sizeof(speed), "%.2f", _wheel_speed);
    }
    _stop_msg.data = "{\"id\":\"" + std::to_string(_steady.now().nanoseconds()) + "\",\"reason\":\"" + reason + "\",\"speed\":" + speed + "}";
    _stop_repeat = 50;                   // 5 s: one lost message must not hide it
    _stop_pub->publish(_stop_msg);
  }

  void watchSpeed(double v)
  {
    _wheel_speed = v;
    if (!_guard) {
      return;
    }
    const char * wrong = _speed_guard.update(_steady.now().seconds(), _guard->driving(), v, _permit_required ? _permit_max_speed : kMaxSpeed, _out_speed);
    if (wrong && !_guard->tripped()) {
      _guard->onWheelFault();
      tell(wrong);
    }
  }

  template<typename F> void watchBridge(F && step)
  {
    const bool was = _guard->tripped();
    step();
    if (!was && _guard->tripped()) {
      tell(_guard->reason() == autonav_mode::DisarmGuard::Reason::WheelsNotUsed ? "wheel_speed_not_used" : "wheel_speed_ended");
    }
  }

  void publishHeartbeat()
  {
    px4_msgs::msg::OffboardControlMode m{};
    m.timestamp = 0;                // PX4 sets it
    m.thrust_and_torque = true;     // the only kind that needs no position: this is a sign of life, nothing more
    _heartbeat_pub->publish(m);
  }

  static rcl_interfaces::msg::ParameterDescriptor readOnly()
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only = true;
    return d;
  }

  static rcl_interfaces::msg::ParameterDescriptor readOnly(double lo, double hi)
  {
    auto d = readOnly();
    rcl_interfaces::msg::FloatingPointRange range;
    range.from_value = lo;
    range.to_value = hi;
    range.step = 0.0;
    d.floating_point_range.push_back(range);
    return d;
  }

  // Nearest obstacle inside the CORRIDOR THE BODY WILL SWEEP.
  //
  // This used to test an angular sector, which is the wrong shape. The rover is
  // a fixed 0.450 m wide, but a cone narrows as it approaches the sensor, so an
  // obstacle could sit inside the body width and still fall outside the cone.
  // That happens whenever the forward distance is less than
  //     half_width / tan(sector_half) = 0.225 / tan(20 deg) = 0.618 m
  // i.e. a box just in front of a front wheel was invisible to the brake while
  // being exactly the thing the brake exists to stop for.
  //
  // So each ray is resolved into forward (x) and lateral (y) components and kept
  // only if it lies within the corridor. Clearance is then measured along x --
  // the direction of travel -- not along the slant range r. For an off-centre
  // obstacle r > x, so the old test also OVER-reported clearance. Using x is
  // both correct and conservative. Since 2026-12-20 x is a base_link x (lens pose
  // added), so it is compared with the bumper line directly; see kCameraX.
  void onScan(const sensor_msgs::msg::LaserScan& scan)
  {
    if (!newStamp(scan.header.stamp, _last_scan_stamp, "camera")) {
      return;
    }
    float min_x = std::numeric_limits<float>::infinity();
    size_t valid_total = 0;
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float ang = scan.angle_min + static_cast<float>(i) * scan.angle_increment;
      const float r = scan.ranges[i];
      const bool valid = std::isfinite(r) && r > 0.f && r >= scan.range_min && r <= scan.range_max;
      // Health is counted over the WHOLE scan, BEFORE the sector reject, because
      // it must answer "can the camera see?" independently of where the rover is
      // pointed. Counting only the corridor would conflate an empty room with a
      // blind one — the exact confusion that put the rover into a wall.
      if (valid) {
        ++valid_total;
      }
      if (ang < -_sector_half || ang > _sector_half) {
        continue;  // outer bound only, cheap reject
      }
      if (!valid) {
        continue;  // 0 / inf / nan / out-of-spec are not valid obstacles
      }
      // base_link, not lens-relative (2026-12-20): see kCameraX.
      const float x = static_cast<float>(_camera_x) + r * std::cos(ang);   // forward, along travel
      const float y = static_cast<float>(_camera_y) + r * std::sin(ang);   // lateral, about the centreline
      if (x <= static_cast<float>(_footprint_front) || std::fabs(y) > _corridor_half_width) {
        continue;  // at/behind the bumper line, or beside the rover: not in its path
      }
      // Returns from INSIDE the vehicle footprint are the vehicle. The depth
      // camera sees a 45 mm sliver of the rover's own top plate at 0.300-0.345 m
      // (docs/rover_geometry.md S4); nothing external can be inside the bumper.
      //
      // This is a POLYGON test, not a radial one, and both terms matter. The
      // corridor is +/-0.275 m but the body is only +/-0.225 m half-width, so a
      // return at x=0.32, y=0.26 is BESIDE the rover -- a real obstacle -- and a
      // bare `x < front` cut would silently discard it.
      //
      // Doing it here rather than with a blanket scan range_min is what lets
      // range_min drop to the sensor floor: a constant 0.40 m cut also erased
      // genuine obstacles between the 0.337 m bumper and 0.40 m, and a dropped
      // ray is indistinguishable from empty space, so the reflex read those as
      // INFINITE clearance. That was a ~6 cm fail-open strip at the bumper.
      if (x < _footprint_front + _footprint_margin &&
          std::fabs(y) < _footprint_half_width + _footprint_margin) {
        continue;  // the rover's own bodywork
      }
      min_x = std::min(min_x, x);
    }
    _front_min_range = min_x;  // inf => nothing in the corridor OR nothing visible; see the gate
    _scan_valid_fraction = scan.ranges.empty()
        ? 0.f
        : static_cast<float>(valid_total) / static_cast<float>(scan.ranges.size());
    _last_scan_time = _steady.now();
  }

  // Lidar ray -> base_link; keep it only if it lies in the corridor AHEAD OF THE BUMPER.
  // The corridor here is centred on the rover's centreline (base_link y = 0), not on the
  // sensor, because these are true body coordinates. Anything at or behind the bumper
  // line is either the rover (counted as the self-witness, kLidarMinSelfReturns) or beside/behind it.
  void onLidar(const sensor_msgs::msg::LaserScan& scan)
  {
    if (!newStamp(scan.header.stamp, _last_lidar_stamp, "lidar")) {
      return;
    }
    float min_x = std::numeric_limits<float>::infinity();
    int self = 0;
    const double c0 = std::cos(_lidar_yaw), s0 = std::sin(_lidar_yaw);
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!(std::isfinite(r) && r > 0.f && r >= scan.range_min && r <= scan.range_max)) {
        continue;
      }
      const double ang = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const double ca = std::cos(ang), sa = std::sin(ang);
      const double x = _lidar_x + r * (ca * c0 - sa * s0);   // cos(ang + yaw)
      const double y = _lidar_y + r * (sa * c0 + ca * s0);   // sin(ang + yaw)
      if (x <= _footprint_front) {
        // Behind the bumper: not an obstacle. Inside the body outline it is the rover itself --
        // the self-witness count (kLidarMinSelfReturns).
        if (x >= kFootprintRear - _footprint_margin &&
            std::fabs(y) <= _footprint_half_width + _footprint_margin) {
          ++self;
        }
        continue;
      }
      if (std::fabs(y) > _corridor_half_width) {
        continue;
      }
      min_x = std::min(min_x, static_cast<float>(x));
    }
    _lidar_min_x = min_x;
    _lidar_beams = static_cast<int>(scan.ranges.size());
    _lidar_self = self;
    _last_lidar_time = _steady.now();
  }

  // Integrates reverse travel while the camera hold is set. Signed, so forward creep
  // takes it back. Receipt time on a steady clock, so a wall-clock step cannot inflate it.
  void onOdom(const nav_msgs::msg::Odometry& odom)
  {
    const rclcpp::Time now = _steady.now();
    const double dt = _last_odom_time.nanoseconds() > 0 ? (now - _last_odom_time).seconds() : 0.0;
    _last_odom_time = now;
    const double v = odom.twist.twist.linear.x;
    if (!_blocked_cam) {
      return;
    }
    if (!std::isfinite(v) || dt <= 0.0 || dt > kOdomMaxGap) {
      // Unobserved motion (gap or bad sample) may have been FORWARD: retreat already counted
      // no longer proves net distance from the obstacle. Start over (Codex final review).
      _cam_retreat = 0.0;
      return;
    }
    _cam_retreat = std::max(0.0, _cam_retreat - v * dt);
    if (_cam_retreat >= _cam_retreat_release) {
      _blocked_cam = false;
      _cam_retreat = 0.0;
      RCLCPP_INFO(_node.get_logger(), "collision-stop: camera hold released after %.2fm measured "
          "retreat", _cam_retreat_release);
    }
  }

  // A scan only counts as NEW evidence if its acquisition stamp moved forward (review finding
  // 2): a re-delivered old frame must not refresh freshness. A backward jump of more than
  // kStampRebaseline is a publisher restart or clock step on ROZ-NAV2: accept it and re-baseline,
  // or the reflex would block forever. (No absolute age test: the stamp is ROZ-NAV2's clock.)
  bool newStamp(const builtin_interfaces::msg::Time& st, rclcpp::Time& last, const char* src)
  {
    if (st.sec < 0) {
      // rclcpp::Time throws on a negative stamp, and nothing above us catches it: a malformed
      // frame would terminate AutoNav. Reject it here instead (Codex final review).
      RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000,
          "collision-stop: %s frame has a negative stamp -- ignored", src);
      return false;
    }
    const rclcpp::Time t(st, RCL_ROS_TIME);
    if (t.nanoseconds() == 0) {
      // Unstamped frames would bypass the progression check entirely; ours are always stamped.
      RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000,
          "collision-stop: %s frame has a zero stamp -- ignored", src);
      return false;
    }
    if (last.nanoseconds() > 0 && t <= last) {
      if ((last - t).seconds() < kStampRebaseline) {
        RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 2000,
            "collision-stop: %s frame not newer than the last (re-delivered?) -- ignored", src);
        return false;
      }
      RCLCPP_WARN(_node.get_logger(), "collision-stop: %s stamp jumped back %.1fs -- re-baselined",
          src, (last - t).seconds());
    }
    last = t;
    return true;
  }

  bool lidarEnabled() const { return !_lidar_topic.empty(); }

  // Fresh, a complete revolution, AND it can see the rover's own masts (kLidarMinSelfReturns).
  bool lidarHealthy() const
  {
    const bool fresh = _last_lidar_time.nanoseconds() > 0 &&
        (_steady.now() - _last_lidar_time).seconds() < _lidar_timeout;
    return fresh && _lidar_beams >= kLidarMinBeams && _lidar_self >= _lidar_min_self;
  }

  // Bumper clearance by lidar; infinity = nothing in the corridor ahead (or lidar off).
  float lidarClearance() const
  {
    return _lidar_min_x - static_cast<float>(_footprint_front);
  }

  // The clearance the reflex acts on: the nearer of the two sources.
  float combinedClearance() const
  {
    return lidarEnabled() ? std::min(frontClearance(), lidarClearance()) : frontClearance();
  }

  // Can the camera see at all? A scan that ARRIVES is not a scan that SEES.
  bool perceptionHealthy() const
  {
    return _scan_valid_fraction >= static_cast<float>(_min_valid_fraction);
  }

  // Camera clearance at the front BUMPER, which is what the thresholds mean.
  // _front_min_range is a base_link x. Infinity (nothing in the corridor) stays infinity.
  float frontClearance() const
  {
    return _front_min_range - static_cast<float>(_footprint_front);
  }

  // Hysteretic forward-block decision. Fail-safe when perception is stale.
  bool forwardBlocked()
  {
    const bool scan_fresh = _last_scan_time.nanoseconds() > 0 &&
        (_steady.now() - _last_scan_time).seconds() < _scan_timeout;
    if (!scan_fresh) {
      // No trustworthy perception: fail-safe blocks forward unless explicitly permitted.
      return _require_scan;
    }
    if (!perceptionHealthy()) {
      // Fresh but BLIND. Treated exactly like stale, and deliberately placed
      // BEFORE the clearance test so a blind frame can never reach the release
      // branch below and clear a block earned by the last frame that could see.
      RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
          "collision-stop: perception BLIND (valid %.0f%% < %.0f%%) — forward blocked",
          _scan_valid_fraction * 100.f, _min_valid_fraction * 100.0);
      return _require_scan;
    }
    // One hysteresis per source; forward is blocked if EITHER holds a block.
    //
    // The camera hold is updated BEFORE the lidar gate (2026-12-21, Codex re-review): the gate
    // returns early, and an obstacle seen close while the lidar was down could otherwise slip
    // into the camera blind zone with no hold recorded.
    //
    // CAMERA: an EMPTY corridor (inf) never releases its block. At the front-edge mount
    // the depth minimum ends 0.294 m past the bumper, so an obstacle the rover has
    // stopped (or coasted) close to VANISHES rather than moving away -- see
    // kCameraMinRange. Release needs a MEASURED clearance > clear_distance, or measured
    // reverse travel (onOdom, kCamRetreatRelease). Re-seeing it close restarts the retreat.
    const float cam = frontClearance();
    if (cam < _stop_distance) {
      _blocked_cam = true;
      _cam_retreat = 0.0;
    } else if (std::isfinite(cam) && cam > _clear_distance) {
      _blocked_cam = false;
    }  // between stop and clear, or empty: hold
    // Lidar fail-safe AFTER the camera gates and BEFORE the clearance test, for the same
    // reason as BLIND above: a dead lidar must never reach the release branch.
    // With require_lidar=false a dead lidar falls back to CAMERA-ONLY clearance -- it must
    // not return "clear", which would skip the camera's test as well.
    const bool lidar_ok = lidarEnabled() && lidarHealthy();
    if (lidarEnabled() && !lidar_ok) {
      RCLCPP_WARN_THROTTLE(_node.get_logger(), *_node.get_clock(), 1000,
          "collision-stop: lidar %s (%d beams, %d self) — %s",
          _last_lidar_time.nanoseconds() > 0 ? "stale/short/blind" : "never received", _lidar_beams,
          _lidar_self,
          _require_lidar ? "forward blocked" : "camera only");
      if (_require_lidar) {
        return true;
      }
    }
    // LIDAR: time of flight, so empty really is empty and releases normally.
    // A dead lidar (require_lidar=false) holds no block of its own.
    if (lidar_ok) {
      const float lid = lidarClearance();
      if (lid < _stop_distance) {
        _blocked_lidar = true;
      } else if (lid > _clear_distance) {
        _blocked_lidar = false;
      }
    } else {
      _blocked_lidar = false;
    }
    _blocked = _blocked_cam || _blocked_lidar;
    return _blocked;
  }

  enum class DiagState { Clear, Block, BlockStale, ClearStale, BlockBlind, ClearBlind, BlockLidar,
                         BlockHold };

  static const char* diagLabel(DiagState s)
  {
    switch (s) {
      case DiagState::Block:      return "BLOCK forward";
      case DiagState::BlockStale: return "BLOCK forward (stale)";
      case DiagState::ClearStale: return "clear (stale, permitted)";
      case DiagState::BlockBlind: return "BLOCK forward (BLIND)";
      case DiagState::ClearBlind: return "clear (blind, permitted)";
      case DiagState::BlockLidar: return "BLOCK forward (lidar stale/blind)";
      case DiagState::BlockHold:  return "BLOCK forward (camera hold: obstacle went inside depth min)";
      case DiagState::Clear:      break;
    }
    return "clear";
  }

  // Passive, stateless view of the block decision for on-stands validation.
  // Uses the raw stop_distance (no hysteresis) so the flip point is a clean
  // ~stop_distance in both directions, easy to read while waving a wall.
  void diagTick()
  {
    const bool scan_fresh = _last_scan_time.nanoseconds() > 0 &&
        (_steady.now() - _last_scan_time).seconds() < _scan_timeout;
    // Three states, not two: a BLIND report must be distinguishable from a
    // clear one in the log, otherwise the ratchet that caused the 08-10 contact
    // is invisible during on-stands validation — it printed "clear" both times.
    DiagState state;
    if (!scan_fresh) {
      state = _require_scan ? DiagState::BlockStale : DiagState::ClearStale;
    } else if (!perceptionHealthy()) {
      state = _require_scan ? DiagState::BlockBlind : DiagState::ClearBlind;
    } else if (lidarEnabled() && !lidarHealthy() && _require_lidar) {
      state = DiagState::BlockLidar;
    } else {
      const float c = (lidarEnabled() && lidarHealthy()) ? combinedClearance() : frontClearance();
      if (c < _stop_distance) {
        state = DiagState::Block;
      } else if (_blocked_cam && !std::isfinite(frontClearance())) {
        state = DiagState::BlockHold;   // live state from forwardBlocked(), only while active
      } else {
        state = DiagState::Clear;
      }
    }
    if (!_diag_inited || state != _diag_last) {
      RCLCPP_INFO(_node.get_logger(),
          "collision-diag: %s  (scan_fresh=%s valid=%.0f%% bumper=%.2fm cam_x=%.2fm | lidar %s "
          "bumper=%.2fm beams=%d self=%d)",
          diagLabel(state), scan_fresh ? "yes" : "no", _scan_valid_fraction * 100.f,
          frontClearance(), _front_min_range,
          !lidarEnabled() ? "off" : (lidarHealthy() ? "ok" : "STALE"), lidarClearance(), _lidar_beams, _lidar_self);
      _diag_last = state;
      _diag_inited = true;
    }
  }

  rclcpp::Node& _node;
  std::shared_ptr<px4_ros2::RoverSpeedRateSetpointType> _rover_setpoint;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr _cmd_vel_sub;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr _permit_sub;
  bool _permit_required{false};
  double _permit_timeout{kPermitTimeout};
  double _permit_max_speed{kPermitMaxSpeed};
  std::unique_ptr<autonav_mode::MotionPermit> _permit;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr _lpos_sub;
  bool _pos_wait_enabled{false};
  std::unique_ptr<autonav_mode::PositionWait> _pos_wait;
  std::unique_ptr<autonav_mode::DisarmGuard> _guard;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr _heartbeat_pub;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _status_sub;
  rclcpp::TimerBase::SharedPtr _guard_timer;
  rclcpp::Subscription<px4_msgs::msg::EstimatorStatusFlags>::SharedPtr _flags_sub;
  autonav_mode::SpeedGuard _speed_guard{{}};
  float _out_speed{0.f};      // what the last control cycle sent
  double _wheel_speed{0.0};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _stop_pub;
  std_msgs::msg::String _stop_msg;
  int _stop_repeat{0};
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr _fault_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr _bridge_sub;
  double _eph{std::numeric_limits<double>::quiet_NaN()};
  uint64_t _lpos_stamp{0};
  uint64_t _status_stamp{0};
  bool _xy_valid{false};
  rclcpp::Time _last_lpos_time{0, 0, RCL_STEADY_TIME};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _scan_sub;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _lidar_sub;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odom_sub;

  // ALL freshness deadlines (cmd_vel, /scan, lidar, odom) run on a STEADY clock (2026-12-21,
  // review finding 2): the ROS clock is wall time, and a backward step made every
  // upper-bound-only age test read fresh until the clock caught up.
  rclcpp::Clock _steady{RCL_STEADY_TIME};

  float _speed{0.f};
  float _yaw_rate{0.f};
  rclcpp::Time _last_cmd_time{0, 0, RCL_STEADY_TIME};

  // collision-stop config
  bool _collision_enabled{true};
  bool _require_scan{true};
  std::string _scan_topic{"/scan"};
  double _stop_distance{kStopDistance};
  double _clear_distance{kClearDistance};
  double _sector_half{kSectorHalfAngle};
  double _corridor_half_width{kCorridorHalfWidth};
  double _footprint_front{kFootprintFront};
  double _footprint_half_width{kFootprintHalfWidth};
  double _footprint_margin{kFootprintMargin};
  double _scan_timeout{kScanTimeout};
  double _min_valid_fraction{kMinValidFraction};
  double _camera_x{kCameraX};
  double _camera_y{kCameraY};
  double _blocked_yaw_rate{kBlockedYawRate};
  double _min_turn_radius{kMinTurnRadius};
  std::string _lidar_topic{"/scan_lidar"};
  double _lidar_x{kLidarX};
  double _lidar_y{kLidarY};
  double _lidar_yaw{kLidarYaw};
  double _lidar_timeout{kLidarTimeout};
  bool _require_lidar{true};
  int _lidar_min_self{kLidarMinSelfReturns};

  // collision-stop state
  float _front_min_range{std::numeric_limits<float>::infinity()};
  // Starts at 0 => BLIND until the first scan proves otherwise. Never initialise
  // this optimistically: the window between activation and the first scan would
  // then be a fail-open hole of exactly the kind this gate exists to close.
  float _scan_valid_fraction{0.f};
  rclcpp::Time _last_scan_time{0, 0, RCL_STEADY_TIME};
  rclcpp::Time _last_scan_stamp{0, 0, RCL_ROS_TIME};
  bool _blocked{false};
  bool _blocked_cam{false};
  bool _blocked_lidar{false};
  // Camera hold retreat release (kCamRetreatRelease).
  double _cam_retreat_release{kCamRetreatRelease};
  double _cam_retreat{0.0};
  rclcpp::Time _last_odom_time{0, 0, RCL_STEADY_TIME};
  // Lidar state. Never-received => lidarHealthy() false => fail-safe, same rule as the camera.
  float _lidar_min_x{std::numeric_limits<float>::infinity()};
  int _lidar_beams{0};
  rclcpp::Time _last_lidar_time{0, 0, RCL_STEADY_TIME};
  rclcpp::Time _last_lidar_stamp{0, 0, RCL_ROS_TIME};
  int _lidar_self{0};

  // passive on-stands diagnostic
  rclcpp::TimerBase::SharedPtr _diag_timer;
  DiagState _diag_last{DiagState::Clear};
  bool _diag_inited{false};
};
