#include <gtest/gtest.h>

#include "drone_simulation/motion_model.hpp"
using namespace drone_simulation;
using Eigen::Vector3d;

// integrate the rigid body with the model's own force and torque
static BodyState fly(MotionModel & m, BodyState s, Vector3d v, Vector3d wind, double T, double * max_tilt = nullptr)
{
  const auto & p = m.params();
  const double dt = 0.004;
  for (double t = 0; t < T; t += dt) {
    Wrench w = m.update(s, v, 0.0, dt);
    w.force += m.dragForce(s, wind);
    s.velocity += dt * (w.force / p.mass - Vector3d(0, 0, p.gravity));
    s.position += dt * s.velocity;
    Eigen::Matrix3d R = s.orientation.toRotationMatrix();
    s.angular_velocity += dt * (R * (p.inertia.cwiseInverse().asDiagonal() * (R.transpose() * w.torque)));
    const double a = s.angular_velocity.norm() * dt;
    if (a > 1e-12) {s.orientation = Eigen::Quaterniond(Eigen::AngleAxisd(a, s.angular_velocity.normalized())) * s.orientation;}
    s.orientation.normalize();
    if (max_tilt) {*max_tilt = std::max(*max_tilt, std::acos((s.orientation * Vector3d::UnitZ()).z()));}
  }
  return s;
}

TEST(MotionModel, HoversInStill) {
  MotionModel m; auto s = fly(m, {}, {0, 0, 0}, {0, 0, 0}, 5);
  EXPECT_LT(s.position.norm(), 0.05);
}
TEST(MotionModel, HasInertia) {
  MotionModel m; auto s = fly(m, {}, {6, 0, 0}, {0, 0, 0}, 0.2);
  EXPECT_LT(s.velocity.x(), 1.5);           // cannot jump to the requested speed
  s = fly(m, s, {6, 0, 0}, {0, 0, 0}, 8);
  EXPECT_NEAR(s.velocity.x(), 6, 0.3);
}
TEST(MotionModel, RejectsSteadyWind) {
  MotionModel m; auto s = fly(m, {}, {0, 0, 0}, {8, 3, 0}, 12);
  EXPECT_LT(s.velocity.norm(), 0.1);
}
TEST(MotionModel, RespectsLimits) {
  MotionModel m; double tilt = 0; auto s = fly(m, {}, {100, 0, 100}, {0, 0, 0}, 10, &tilt);
  EXPECT_LT(s.velocity.head<2>().norm(), 9.5); EXPECT_LT(s.velocity.z(), 4.3);
  EXPECT_LT(tilt, m.params().max_tilt + 0.12);
}
TEST(MotionModel, IgnoresBadInput) {
  MotionModel m; auto s = fly(m, {}, {NAN, 0, 0}, {0, 0, 0}, 1);
  EXPECT_TRUE(s.position.allFinite());
}
