#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "../test_helpers.hpp"
#include "odometry/filtering/segment_ground.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
// Flat ground at z = -1.7 (+- 2 cm noise) on a 20 x 20 m grid, then `extra` appended.
Points ground_plus(const Points& extra) {
  std::mt19937 rng(1);
  std::normal_distribution<double> noise(0.0, 0.02);
  Points out(400 + extra.rows(), 3);
  Eigen::Index k = 0;
  for (int i = 0; i < 20; ++i) {
    for (int j = 0; j < 20; ++j) out.row(k++) << i - 10.0, j - 10.0, -1.7 + noise(rng);
  }
  out.bottomRows(extra.rows()) = extra;
  return out;
}
}  // namespace

TEST(SegmentGround, FindsAHorizontalPlane) {
  const auto r = segment_ground(ground_plus(Points(0, 3)));
  EXPECT_NEAR(r.plane.normal.z(), 1.0, 1e-2);
  EXPECT_NEAR(r.plane.d, 1.7, 0.05);
  for (std::size_t i = 0; i < r.ground_mask.size(); ++i) EXPECT_TRUE(r.ground_mask[i]);
}

TEST(SegmentGround, ObjectsAboveTheGroundAreNotGround) {
  const Points box = make_points({{0, 0, 0.5}, {1, 1, 1.0}, {2, 0, 0.3}});
  const auto r = segment_ground(ground_plus(box));
  ASSERT_EQ(r.ground_mask.size(), 403u);
  EXPECT_TRUE(r.ground_mask[0]);
  EXPECT_FALSE(r.ground_mask[400]);
  EXPECT_FALSE(r.ground_mask[401]);
  EXPECT_FALSE(r.ground_mask[402]);
}

TEST(SegmentGround, ALargeWallIsNotChosenAsGround) {
  // 1000 wall points (plane x = 5) against 400 ground points.
  Points wall(1000, 3);
  for (int i = 0; i < 1000; ++i) wall.row(i) << 5.0, (i % 40) * 0.5, (i / 40) * 0.2;
  const auto r = segment_ground(ground_plus(wall));
  EXPECT_NEAR(r.plane.normal.z(), 1.0, 1e-2);
  EXPECT_TRUE(r.ground_mask[0]);
  EXPECT_FALSE(r.ground_mask[500]);
}

TEST(SegmentGround, FewerThanThreePointsGivesNaNAndNoGround) {
  for (const Points& p : {Points(0, 3), make_points({{0, 0, 0}}), make_points({{0, 0, 0}, {1, 0, 0}})}) {
    const auto r = segment_ground(p);
    EXPECT_TRUE(std::isnan(r.plane.d));
    EXPECT_TRUE(r.plane.normal.array().isNaN().all());
    ASSERT_EQ(r.ground_mask.size(), static_cast<std::size_t>(p.rows()));
    for (bool g : r.ground_mask) EXPECT_FALSE(g);
  }
}

TEST(SegmentGround, SceneWithOnlyAWallHasNoGround) {
  Points wall(200, 3);
  for (int i = 0; i < 200; ++i) wall.row(i) << 5.0, (i % 20) * 0.5, (i / 20) * 0.3;
  const auto r = segment_ground(wall);
  EXPECT_TRUE(std::isnan(r.plane.d));
  for (bool g : r.ground_mask) EXPECT_FALSE(g);
}

TEST(SegmentGround, SameSeedGivesSameResultAndInputIsNotModified) {
  const Points cloud = ground_plus(make_points({{0, 0, 0.5}, {1, 1, 1.0}}));
  const Points copy = cloud;
  const auto a = segment_ground(cloud);
  const auto b = segment_ground(cloud);
  EXPECT_EQ(a.ground_mask, b.ground_mask);
  EXPECT_TRUE(cloud.isApprox(copy));
}

TEST(SegmentGround, RejectsInvalidOptions) {
  const Points p = ground_plus(Points(0, 3));
  GroundOptions o;
  o.iterations = 0;
  EXPECT_THROW(segment_ground(p, o), std::invalid_argument);
  o = {};
  o.distance_tolerance = 0.0;
  EXPECT_THROW(segment_ground(p, o), std::invalid_argument);
  o = {};
  o.max_tilt_deg = 0.0;
  EXPECT_THROW(segment_ground(p, o), std::invalid_argument);
  o.max_tilt_deg = 91.0;
  EXPECT_THROW(segment_ground(p, o), std::invalid_argument);
}
