#include "safe_navigation/local_avoidance.hpp"

#include <cmath>

namespace safe_navigation
{
using Eigen::Vector3d;

double LocalAvoidance::cost(const Vector3d & c, const Vector3d & pos, const Vector3d & vel,
  const Vector3d & wanted, const std::vector<Neighbour> & others, const std::vector<Zone> & zones) const
{
  constexpr double tau = 0.6;    // the drone needs time to reach a new velocity
  double total = (c - wanted).norm() + 0.15 * (c - vel).norm();
  for (double t : {0.3, 0.7, 1.2, 1.8, 2.4, 3.0}) {
    const Vector3d p = pos + c * t + (vel - c) * tau * (1 - std::exp(-t / tau));
    const double urgent = 1.3 - 0.3 * t;
    const double d = map_.distance(p);
    if (d < p_.obstacle_margin) {
      const double k = 1 - d / p_.obstacle_margin;
      total += urgent * (14 * k * k + (d < 0.7 ? 30 : 0));
    }
    if (!map_.inside(p.x(), p.y(), 3)) {total += 20 * urgent;}
    for (const auto & z : zones) {
      const double in = z.radius + 2.0 - std::hypot(p.x() - z.x, p.y() - z.y);
      if (in > 0) {total += urgent * (6 + in);}
    }
    for (const auto & o : others) {
      const double r = (o.position + o.velocity * std::min(t, 2.4) - p).norm();
      if (r < p_.separation) {
        const double k = 1 - r / p_.separation;
        total += urgent * (25 * k * k + 12 * k + (r < 2.5 ? 40 : 0));
      }
    }
  }
  return total;
}

Vector3d LocalAvoidance::choose(const Vector3d & pos, const Vector3d & vel, const Vector3d & wanted,
  const std::vector<Neighbour> & others, const std::vector<Zone> & zones) const
{
  std::vector<Neighbour> close;
  for (const auto & o : others) {if ((o.position - pos).norm() < 35) {close.push_back(o);}}
  Vector3d best = wanted; double best_cost = cost(wanted, pos, vel, wanted, close, zones);
  if (best_cost < 0.15 * (wanted - vel).norm() + 1e-6) {return best;}   // nothing in the way
  auto test = [&](const Vector3d & c) {
      const double k = cost(c, pos, vel, wanted, close, zones);
      if (k < best_cost) {best_cost = k; best = c;}
    };
  const double heading = wanted.head<2>().norm() > 0.2 ? std::atan2(wanted.y(), wanted.x()) : 0.0;
  test(Vector3d::Zero());
  for (double vz : {-2.5, -1.2, 1.5, 3.0}) {test({0, 0, vz});}
  // turning right is tried first, so two drones meeting head-on both pass on the right
  for (int a = 0; a < 16; ++a) {
    const double th = heading - a * M_PI / 8;
    for (double s : {1.0, 0.5}) {
      for (double vz : {0.0, 2.5, -2.0}) {
        test({s * p_.max_speed * std::cos(th), s * p_.max_speed * std::sin(th), vz});
      }
    }
  }
  return best;
}
}  // namespace safe_navigation
