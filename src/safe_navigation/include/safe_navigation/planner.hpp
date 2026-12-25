// Global 3D route planning with OMPL, plus picking a safe hover/landing point near a request.
#pragma once
#include <optional>
#include <vector>

#include "safe_navigation/voxel_map.hpp"

namespace safe_navigation
{
struct PlannerParams
{
  double clearance = 2.6;       // m from anything solid
  double zone_margin = 4.0;     // m outside no-fly zones
  double max_agl = 40.0;        // stay reasonably close to the ground
  double time_limit = 1.0;      // s
};

class RoutePlanner
{
public:
  RoutePlanner(const VoxelMap & map, PlannerParams p = {}) : map_(map), p_(p) {}
  bool valid(const Eigen::Vector3d & p, const std::vector<Zone> & zones, double slack = 0.0) const;
  /// Collision-free polyline with ~2 m spacing, or empty when no route exists.
  std::vector<Eigen::Vector3d> plan(const Eigen::Vector3d & start, const Eigen::Vector3d & goal,
    const std::vector<Zone> & zones) const;
  /// Closest usable point to (x, y). With landing=true the ground must also be open and not steep.
  /// `taken` holds goals of other drones. Returns nothing when there is no spot within `radius`.
  std::optional<Eigen::Vector3d> resolveGoal(double x, double y, double agl, bool landing,
    const std::vector<Zone> & zones, const std::vector<Eigen::Vector3d> & taken, double radius = 25.0) const;

private:
  std::optional<Eigen::Vector3d> nearestValid(const Eigen::Vector3d & p, const std::vector<Zone> & z) const;
  const VoxelMap & map_;
  PlannerParams p_;
};
}  // namespace safe_navigation
