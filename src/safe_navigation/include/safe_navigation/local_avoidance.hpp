// Short-range steering. Tries ~100 velocities, predicts 3 seconds of each, keeps the cheapest safe one.
#pragma once
#include <vector>

#include "safe_navigation/voxel_map.hpp"

namespace safe_navigation
{
struct Neighbour {Eigen::Vector3d position, velocity;};

struct AvoidanceParams
{
  double max_speed = 8.0;
  double separation = 5.0;       // wanted distance between drones, m
  double obstacle_margin = 2.0;  // wanted distance from solids, m
};

class LocalAvoidance
{
public:
  LocalAvoidance(const VoxelMap & map, AvoidanceParams p = {}) : map_(map), p_(p) {}
  Eigen::Vector3d choose(const Eigen::Vector3d & pos, const Eigen::Vector3d & vel,
    const Eigen::Vector3d & wanted, const std::vector<Neighbour> & others,
    const std::vector<Zone> & zones) const;
  double cost(const Eigen::Vector3d & candidate, const Eigen::Vector3d & pos, const Eigen::Vector3d & vel,
    const Eigen::Vector3d & wanted, const std::vector<Neighbour> & others, const std::vector<Zone> & zones) const;

private:
  const VoxelMap & map_;
  AvoidanceParams p_;
};
}  // namespace safe_navigation
