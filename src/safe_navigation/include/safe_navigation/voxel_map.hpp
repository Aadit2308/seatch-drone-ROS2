// 3D occupancy grid with a distance field: distance(x,y,z) = metres to the nearest solid thing.
#pragma once
#include <Eigen/Dense>
#include <string>
#include <vector>

namespace safe_navigation
{
struct Obstacle {bool round; double x, y, base, top, sx, sy, yaw;};
struct Zone {double x, y, radius;};

class VoxelMap
{
public:
  static constexpr double kHalf = 150.0;      // map is 300 x 300 m, origin at the centre
  static constexpr double kTerrainMax = 45.0;
  static constexpr double kCeiling = 90.0;

  /// Load heightmap.pgm and obstacles.csv. Throws std::runtime_error with a readable reason.
  void load(const std::string & dir, double resolution = 1.5);
  /// Flat ground plus given obstacles, for tests.
  void makeFlat(const std::vector<Obstacle> & obstacles, double resolution = 1.5);

  double ground(double x, double y) const;
  double slope(double x, double y) const;
  double distance(const Eigen::Vector3d & p) const;               // trilinear, metres
  double horizontalObstacleDistance(double x, double y) const;    // buildings/trees only
  bool inside(double x, double y, double margin = 4.0) const
  {
    return std::abs(x) < kHalf - margin && std::abs(y) < kHalf - margin;
  }
  size_t memoryBytes() const {return dist_.size() * sizeof(float);}

private:
  void build(double resolution);
  std::vector<float> h_; int hn_ = 0;
  std::vector<Obstacle> obs_;
  std::vector<float> dist_;
  int nx_ = 0, nz_ = 0; double res_ = 1.5;
  float at(int i, int j, int k) const {return dist_[(static_cast<size_t>(k) * nx_ + j) * nx_ + i];}
};
}  // namespace safe_navigation
