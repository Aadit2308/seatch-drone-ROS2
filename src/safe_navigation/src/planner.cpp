#include "safe_navigation/planner.hpp"

#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>
#include <ompl/util/Console.h>
#include <ompl/util/RandomNumbers.h>

#include <cmath>
#include <mutex>

namespace ob = ompl::base;
namespace og = ompl::geometric;

namespace safe_navigation
{
using Eigen::Vector3d;

bool RoutePlanner::valid(const Vector3d & p, const std::vector<Zone> & zones, double slack) const
{
  if (!map_.inside(p.x(), p.y()) || p.z() > VoxelMap::kCeiling - 2) {return false;}
  if (p.z() - map_.ground(p.x(), p.y()) > p_.max_agl) {return false;}
  for (const auto & z : zones) {
    if (std::hypot(p.x() - z.x, p.y() - z.y) < z.radius + p_.zone_margin - slack) {return false;}
  }
  return map_.distance(p) >= p_.clearance - slack;
}

std::optional<Vector3d> RoutePlanner::nearestValid(const Vector3d & p, const std::vector<Zone> & zones) const
{
  for (double up = 0; up <= 25; up += 1.0) {          // straight up first: this is also take-off
    const Vector3d q = p + Vector3d(0, 0, up);
    if (valid(q, zones)) {return q;}
  }
  for (double r = 2; r <= 60; r += 2) {               // then sideways, e.g. out of a new no-fly zone
    for (int a = 0; a < 24; ++a) {
      const double th = a * M_PI / 12;
      for (double up : {0.0, 5.0, 10.0, 20.0}) {
        const Vector3d q = p + Vector3d(r * std::cos(th), r * std::sin(th), up);
        if (valid(q, zones)) {return q;}
      }
    }
  }
  return std::nullopt;
}

std::vector<Vector3d> RoutePlanner::plan(const Vector3d & start, const Vector3d & goal,
  const std::vector<Zone> & zones) const
{
  const auto s = nearestValid(start, zones);
  if (!s || !valid(goal, zones)) {return {};}
  static std::once_flag quiet;
  std::call_once(quiet, [] {ompl::msg::setLogLevel(ompl::msg::LOG_ERROR); ompl::RNG::setSeed(1);});

  auto space = std::make_shared<ob::RealVectorStateSpace>(3);
  ob::RealVectorBounds b(3);
  b.setLow(-VoxelMap::kHalf + 4); b.setHigh(VoxelMap::kHalf - 4);
  b.setLow(2, 0); b.setHigh(2, VoxelMap::kCeiling - 2);
  space->setBounds(b);
  og::SimpleSetup ss(space);
  auto vec = [](const ob::State * st) {
      const auto * v = st->as<ob::RealVectorStateSpace::StateType>();
      return Vector3d(v->values[0], v->values[1], v->values[2]);
    };
  ss.setStateValidityChecker([&](const ob::State * st) {return valid(vec(st), zones);});
  ss.getSpaceInformation()->setStateValidityCheckingResolution(1.0 / space->getMaximumExtent());
  ob::ScopedState<> qs(space), qg(space);
  for (int i = 0; i < 3; ++i) {qs[i] = (*s)[i]; qg[i] = goal[i];}
  ss.setStartAndGoalStates(qs, qg);
  auto rrt = std::make_shared<og::RRTConnect>(ss.getSpaceInformation());
  rrt->setRange(25.0);
  ss.setPlanner(rrt);
  if (ss.solve(p_.time_limit) != ob::PlannerStatus::EXACT_SOLUTION) {return {};}
  ss.simplifySolution(0.25);

  std::vector<Vector3d> out;
  auto append = [&](const Vector3d & q) {
      if (!out.empty()) {
        const Vector3d a = out.back(); const int n = std::ceil((q - a).norm() / 2.0);
        for (int i = 1; i < n; ++i) {out.push_back(a + (q - a) * i / n);}
      }
      out.push_back(q);
    };
  append(start);
  for (const auto * st : ss.getSolutionPath().getStates()) {append(vec(st));}
  return out;
}

std::optional<Vector3d> RoutePlanner::resolveGoal(double x, double y, double agl, bool landing,
  const std::vector<Zone> & zones, const std::vector<Vector3d> & taken, double radius) const
{
  for (double r = 0; r <= radius; r += 1.5) {
    const int n = r == 0 ? 1 : std::max(8, int(2 * M_PI * r / 1.5));
    for (int a = 0; a < n; ++a) {
      const double gx = x + r * std::cos(2 * M_PI * a / n), gy = y + r * std::sin(2 * M_PI * a / n);
      if (!map_.inside(gx, gy, 6)) {continue;}
      if (landing && (map_.slope(gx, gy) > 0.5 || map_.horizontalObstacleDistance(gx, gy) < 3.2)) {continue;}
      bool free = true;
      for (const auto & t : taken) {if (std::hypot(t.x() - gx, t.y() - gy) < 4.6) {free = false; break;}}
      if (!free) {continue;}
      const Vector3d g(gx, gy, map_.ground(gx, gy) + agl);
      for (double up = 0; up <= 12; up += 1.5) {
        if (valid(g + Vector3d(0, 0, up), zones)) {return g + Vector3d(0, 0, up);}
      }
    }
  }
  return std::nullopt;
}
}  // namespace safe_navigation
