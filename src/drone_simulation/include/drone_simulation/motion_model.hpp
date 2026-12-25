// Abstract six-degree-of-freedom motion model for a made-up drone.
// Velocity request -> tilted thrust + torque. No Gazebo or ROS types here, so it can be unit-tested.
// All numbers are generic simulation values, not tuning for any real aircraft.
#pragma once
#include <Eigen/Dense>

namespace drone_simulation
{
struct MotionParams
{
  double mass = 2.0;
  Eigen::Vector3d inertia{0.05, 0.05, 0.08};
  double gravity = 9.8;
  double drag = 0.35;            // N per (m/s) of airspeed
  double max_accel_xy = 5.0;     // m/s^2
  double max_accel_z = 4.0;
  double max_tilt = 0.6;         // rad
  double max_speed_xy = 9.0;     // m/s
  double max_climb = 4.0;
  double max_descent = 3.0;
  double max_altitude = 95.0;    // m, world frame
};

struct BodyState
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();          // world frame
  Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();  // world frame
};

struct Wrench
{
  Eigen::Vector3d force = Eigen::Vector3d::Zero();   // world frame
  Eigen::Vector3d torque = Eigen::Vector3d::Zero();  // world frame
};

class MotionModel
{
public:
  explicit MotionModel(const MotionParams & p = {}) : p_(p) {}
  void reset() {integral_.setZero(); yaw_set_ = false;}
  /// Drag from moving through air that itself moves (wind). Applies with motors on or off.
  Eigen::Vector3d dragForce(const BodyState & s, const Eigen::Vector3d & wind) const
  {
    return -p_.drag * (s.velocity - wind);
  }
  /// Force and torque needed to follow the requested world-frame velocity and yaw rate.
  Wrench update(const BodyState & s, Eigen::Vector3d v_req, double yaw_rate, double dt);
  const MotionParams & params() const {return p_;}

private:
  MotionParams p_;
  Eigen::Vector3d integral_ = Eigen::Vector3d::Zero();
  double yaw_ = 0.0;
  bool yaw_set_ = false;
};
}  // namespace drone_simulation
