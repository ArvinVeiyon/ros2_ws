#include <px4_ros2/navigation/experimental/local_position_measurement_interface.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

#include <Eigen/Core>

#include "rover_ekf_bridge/gate.hpp"

using namespace std::chrono_literals;

// Feeds wheel odometry velocity to EKF2 as an external-vision measurement so
// that local position/velocity become valid indoors (no GPS). Velocity only:
// wheel-integrated position drifts without bound, so we never send it as a
// position fix — EKF2 dead-reckons from the velocity aiding instead.
//
// Silent until rover_nav_manager asks (gate.hpp). Topics:
//   /nav_manager/bridge_request  Header, frame_id "on:<id>" | "off:<id>" | "fault:<id>", 2 Hz
//   /rover_ekf_bridge/state      String, JSON {"id","sending","reason"}, 5 Hz and at every change: autonav_mode disarms when it ends in a drive
//   /rover_ekf_bridge/fault      Header, 10 Hz while a fault is on: autonav_mode's disarm guard acts on it
class OdomToEkf : public rclcpp::Node
{
public:
  OdomToEkf()
  : Node("rover_ekf_bridge")
  {
    _velocity_variance = declare_parameter<double>("velocity_variance", 0.05);
    _velocity_z_variance = declare_parameter<double>("velocity_z_variance", 0.05);
    _publish_rate_hz = declare_parameter<double>("publish_rate_hz", 50.0);
    _odom_timeout = declare_parameter<double>("odom_timeout", 0.5);

    _interface = std::make_unique<px4_ros2::LocalPositionMeasurementInterface>(
      *this, px4_ros2::PoseFrame::Unknown, px4_ros2::VelocityFrame::BodyFRD);

    _min_interval = rclcpp::Duration::from_seconds(1.0 / _publish_rate_hz);

    _state_pub = create_publisher<std_msgs::msg::String>("/rover_ekf_bridge/state", 1);
    _fault_pub = create_publisher<std_msgs::msg::Header>("/rover_ekf_bridge/fault", 1);
    _request_sub = create_subscription<std_msgs::msg::Header>(
      "/nav_manager/bridge_request", 1, [this](std_msgs::msg::Header::UniquePtr m) {
        const auto cut = m->frame_id.find(':');
        if (cut != std::string::npos) {
          _gate.onRequest(mono(), m->frame_id.substr(0, cut), m->frame_id.substr(cut + 1));
        }
      });
    _status_sub = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(), [this](px4_msgs::msg::VehicleStatus::UniquePtr m) {
        using VS = px4_msgs::msg::VehicleStatus;
        if (m->timestamp != _status_stamp) {       // the same sample again proves nothing
          _status_stamp = m->timestamp;
          _gate.onStatus(mono(), m->arming_state == VS::ARMING_STATE_ARMED, m->nav_state == VS::NAVIGATION_STATE_MANUAL);
        }
      });
    _gate_timer = create_wall_timer(100ms, [this]() {tick();});

    _odom_sub = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::UniquePtr msg) {odomCallback(std::move(msg));});

    _watchdog = create_wall_timer(1s, [this]() {checkOdom();});

    RCLCPP_INFO(
      get_logger(), "rover_ekf_bridge up, SILENT until asked: /odom -> EKF2 (velocity only, BodyFRD) "
      "at %.0f Hz, variance %.3f", _publish_rate_hz, _velocity_variance);
  }

private:
  double mono() {return _steady.now().seconds();}

  void tick()
  {
    const bool sending = _gate.update(mono());
    const std::string text = std::string("{\"id\":\"") + _gate.id() + "\",\"sending\":" + (sending ? "true" : "false") +
      ",\"reason\":\"" + (_gate.fault() ? _gate.lastFault() : sending ? "" : _gate.why()) + "\"}";
    if (text != _told) {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
    if (text != _told || ++_ticks % 2 == 0) {
      std_msgs::msg::String m;
      m.data = _told = text;
      _state_pub->publish(m);
    }
    if (_gate.fault()) {
      std_msgs::msg::Header m;
      m.stamp = get_clock()->now();
      m.frame_id = _gate.lastFault();
      _fault_pub->publish(m);
    }
  }

  void odomCallback(nav_msgs::msg::Odometry::UniquePtr msg)
  {
    const rclcpp::Time now = get_clock()->now();
    _last_odom_time = now;
    const auto & t = msg->twist.twist;
    const bool usable = std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.angular.z) &&
      std::fabs((now - rclcpp::Time(msg->header.stamp)).seconds()) <= _odom_timeout;
    if (usable) {
      _gate.onOdom(mono(), t.linear.x, t.angular.z);
    } else {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "/odom is old or not a number, dropping");
    }
    if (!_gate.update(mono()) || !usable) {
      return;
    }

    if (_last_publish_time.nanoseconds() > 0 && (now - _last_publish_time) < _min_interval) {
      return;
    }
    _last_publish_time = now;

    // /odom twist is body frame FLU (x forward, y left); EKF2 wants FRD, so y flips.
    const float vx = static_cast<float>(msg->twist.twist.linear.x);
    const float vy = static_cast<float>(-msg->twist.twist.linear.y);

    px4_ros2::LocalPositionMeasurement measurement{};
    measurement.timestamp_sample = msg->header.stamp;
    measurement.velocity_xy = Eigen::Vector2f{vx, vy};
    measurement.velocity_xy_variance = Eigen::Vector2f{
      static_cast<float>(_velocity_variance), static_cast<float>(_velocity_variance)};
    // EKF2 drops the whole EV sample unless the velocity vector is all-finite
    // (ev_vel_control.cpp: ev._sample.vel.isAllFinite()), so z must be sent.
    // A wheeled rover on the ground has no vertical velocity.
    measurement.velocity_z = 0.0f;
    measurement.velocity_z_variance = static_cast<float>(_velocity_z_variance);

    try {
      _interface->update(measurement);
      ++_published;
      _gate.onSent();
    } catch (const px4_ros2::NavigationInterfaceInvalidArgument & e) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "rejected by interface: %s", e.what());
    }
  }

  void checkOdom()
  {
    if (!_gate.sending()) {
      return;
    }
    if (_last_odom_time.nanoseconds() == 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no /odom received yet");
      return;
    }

    if ((get_clock()->now() - _last_odom_time).seconds() > _odom_timeout) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "/odom stale — EKF2 aiding has stopped");
    }
  }

  std::unique_ptr<px4_ros2::LocalPositionMeasurementInterface> _interface;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odom_sub;
  rclcpp::TimerBase::SharedPtr _watchdog, _gate_timer;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr _request_sub;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr _status_sub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr _state_pub;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr _fault_pub;
  rover_ekf_bridge::Gate _gate{rover_ekf_bridge::GateConfig{}};
  rclcpp::Clock _steady{RCL_STEADY_TIME};
  uint64_t _status_stamp{0};
  std::string _told;
  unsigned _ticks{0};

  double _velocity_variance{};
  double _velocity_z_variance{};
  double _publish_rate_hz{};
  double _odom_timeout{};
  rclcpp::Duration _min_interval{0, 0};
  rclcpp::Time _last_publish_time{0, 0, RCL_ROS_TIME};
  rclcpp::Time _last_odom_time{0, 0, RCL_ROS_TIME};
  uint64_t _published{0};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomToEkf>());
  rclcpp::shutdown();
  return 0;
}
