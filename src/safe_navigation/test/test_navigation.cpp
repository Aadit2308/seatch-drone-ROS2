#include <gtest/gtest.h>

#include <chrono>

#include "safe_navigation/local_avoidance.hpp"
#include "safe_navigation/planner.hpp"
using namespace safe_navigation;
using Eigen::Vector3d;

static const VoxelMap & realMap() {static VoxelMap m = [] {VoxelMap v; v.load(MAP_DIR); return v;}(); return m;}

TEST(VoxelMap, DistanceFieldMatchesGeometry) {
  VoxelMap m; m.makeFlat({{false, 0, 0, 0, 20, 10, 10, 0}});
  // the grid may under-estimate free space (safe side) but must never over-estimate it
  EXPECT_LE(m.distance({15, 0, 10}), 10.1);
  EXPECT_GE(m.distance({15, 0, 10}), 7.9);
  EXPECT_LE(m.distance({60, 60, 10}), 10.1);
  EXPECT_GE(m.distance({60, 60, 10}), 7.9);
  EXPECT_LT(m.distance({0, 0, 10}), 0.1);
}
TEST(VoxelMap, RealMapMatchesHeightmap) {
  EXPECT_NEAR(realMap().ground(64, 63), 45, 0.6);        // the highest summit
  EXPECT_NEAR(realMap().ground(-120, 0), 0, 0.01);       // launch pad
}
TEST(VoxelMap, MissingFilesGiveClearError) {
  VoxelMap m; EXPECT_THROW(m.load("/does/not/exist"), std::runtime_error);
}
TEST(Planner, RoutesStayClear) {
  RoutePlanner p(realMap());
  const std::vector<Zone> zones{{20, -8, 16}};
  const double targets[][2] = {{120, 0}, {0, -120}, {64, 40}, {-10, 130}, {130, 130}, {-60, 60}};
  for (const auto & t : targets) {
    const auto g = p.resolveGoal(t[0], t[1], 10, false, zones, {});
    ASSERT_TRUE(g);
    const auto path = p.plan({-120, 0, 0.2}, *g, zones);
    ASSERT_GT(path.size(), 3u) << t[0] << "," << t[1];
    size_t bad = 0;
    for (const auto & q : path) {if ((q - path[0]).head<2>().norm() > 0.5 && !p.valid(q, zones, 0.8)) {++bad;}}
    EXPECT_EQ(bad, 0u);
    EXPECT_LT((path.back() - *g).norm(), 0.1);
  }
}
TEST(Planner, GoalOnBuildingMovesToOpenGround) {
  RoutePlanner p(realMap());
  const auto g = p.resolveGoal(121, 6, 8, true, {}, {});   // the 18 m tower block
  ASSERT_TRUE(g);
  EXPECT_GE(realMap().horizontalObstacleDistance(g->x(), g->y()), 3.2);
}
TEST(Planner, GoalOutsideMapIsRefused) {
  RoutePlanner p(realMap()); EXPECT_FALSE(p.resolveGoal(400, 0, 10, false, {}, {}));
}
TEST(Planner, GoalInsideZoneMovesOut) {
  RoutePlanner p(realMap()); const std::vector<Zone> z{{0, -40, 12}};
  const auto g = p.resolveGoal(0, -40, 10, false, z, {});
  ASSERT_TRUE(g); EXPECT_GT(std::hypot(g->x(), g->y() + 40), 15.9);
}
TEST(Avoidance, HeadOnDronesKeepApart) {
  VoxelMap m; m.makeFlat({}); LocalAvoidance a(m);
  Vector3d p1(-25, 0, 20), p2(25, 0, 20), v1(0, 0, 0), v2(0, 0, 0); double closest = 1e9;
  for (int i = 0; i < 150; ++i) {
    const Vector3d c1 = a.choose(p1, v1, {7, 0, 0}, {{p2, v2}}, {});
    const Vector3d c2 = a.choose(p2, v2, {-7, 0, 0}, {{p1, v1}}, {});
    v1 += (c1 - v1) * 0.1 / 0.6; v2 += (c2 - v2) * 0.1 / 0.6; p1 += v1 * 0.1; p2 += v2 * 0.1;
    closest = std::min(closest, (p1 - p2).norm());
  }
  EXPECT_GT(closest, 3.0); EXPECT_GT(p1.x(), 20); EXPECT_LT(p2.x(), -20);
}
TEST(Avoidance, DoesNotHitWall) {
  VoxelMap m; m.makeFlat({{false, 0, 0, 0, 60, 6, 40, 0}}); LocalAvoidance a(m);
  Vector3d p(-30, 0, 20), v(0, 0, 0); double closest = 1e9;
  for (int i = 0; i < 200; ++i) {
    v += (a.choose(p, v, {7, 0, 0}, {}, {}) - v) * 0.1 / 0.6; p += v * 0.1;
    if (std::abs(p.y()) < 20) {closest = std::min(closest, std::abs(p.x()) - 3);}
  }
  EXPECT_GT(closest, 0.6);
}
