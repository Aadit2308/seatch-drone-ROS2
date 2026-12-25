#include "drone_simulation/motion_model.hpp"

#include <algorithm>
#include <cmath>

namespace drone_simulation
{
Wrench MotionModel::update(const BodyState & s, Eigen::Vector3d v, double yaw_rate, double dt)
{
  if (!v.allFinite()) {v.setZero();}
  if (!std::isfinite(yaw_rate)) {yaw_rate = 0.0;}
  const double vh = v.head<2>().norm();
  if (vh > p_.max_speed_xy) {v.head<2>() *= p_.max_speed_xy / vh;}
  v.z() = std::clamp(v.z(), -p_.max_descent, p_.max_climb);
  if (s.position.z() > p_.max_altitude) {v.z() = std::min(v.z(), -1.0);}

  // velocity loop with a small integral term that learns the wind
  const Eigen::Vector3d err = v - s.velocity;
  integral_ += err * 0.8 * dt;
  integral_ = integral_.cwiseMax(-3.0).cwiseMin(3.0);
  Eigen::Vector3d a = 2.2 * err + integral_;
  const double ah = a.head<2>().norm();
  if (ah > p_.max_accel_xy) {a.head<2>() *= p_.max_accel_xy / ah;}
  a.z() = std::clamp(a.z(), -p_.max_accel_z, p_.max_accel_z);

  // thrust direction, limited in tilt
  Eigen::Vector3d f = p_.mass * (a + Eigen::Vector3d(0, 0, p_.gravity));
  const double fh = f.head<2>().norm(), fh_max = f.z() * std::tan(p_.max_tilt);
  if (fh > fh_max) {f.head<2>() *= fh_max / fh;}
  const Eigen::Vector3d zb = s.orientation * Eigen::Vector3d::UnitZ();
  const double thrust = std::clamp(f.dot(zb), 0.0, 2.0 * p_.mass * p_.gravity);

  // attitude: align body z with the wanted thrust, hold the integrated yaw
  const Eigen::Vector3d xb = s.orientation * Eigen::Vector3d::UnitX();
  if (!yaw_set_) {yaw_ = std::atan2(xb.y(), xb.x()); yaw_set_ = true;}
  yaw_ += std::clamp(yaw_rate, -1.6, 1.6) * dt;
  const Eigen::Vector3d zd = f.normalized();
  const Eigen::Vector3d yd = zd.cross(Eigen::Vector3d(std::cos(yaw_), std::sin(yaw_), 0)).normalized();
  Eigen::Matrix3d Rd;
  Rd.col(0) = yd.cross(zd); Rd.col(1) = yd; Rd.col(2) = zd;
  Eigen::AngleAxisd e(Rd * s.orientation.toRotationMatrix().transpose());
  const Eigen::Vector3d rot = e.angle() * e.axis();
  Eigen::Vector3d alpha = 70.0 * rot - 14.0 * s.angular_velocity;
  const double an = alpha.norm();
  if (an > 60.0) {alpha *= 60.0 / an;}

  Wrench w;
  w.force = thrust * zb;
  const Eigen::Matrix3d R = s.orientation.toRotationMatrix();
  w.torque = R * (p_.inertia.asDiagonal() * (R.transpose() * alpha));
  return w;
}
}  // namespace drone_simulation
