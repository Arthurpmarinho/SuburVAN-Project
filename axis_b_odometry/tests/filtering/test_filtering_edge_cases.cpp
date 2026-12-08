// Tests that try to break the filtering package: non-finite values, extreme numbers,
// boundaries of the parameters and degenerate clouds.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "../test_helpers.hpp"
#include "odometry/filtering/crop_range.hpp"
#include "odometry/filtering/scan_filter.hpp"
#include "odometry/filtering/segment_ground.hpp"
#include "odometry/filtering/voxel_downsample.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
const Eigen::Vector3d kOrigin = Eigen::Vector3d::Zero();

// Flat ground at z = height on a 20 x 20 grid (1 m spacing), no noise.
Points flat_ground(double height) {
  Points p(400, 3);
  for (int i = 0; i < 400; ++i) p.row(i) << (i % 20) - 10.0, (i / 20) - 10.0, height;
  return p;
}
}  // namespace

// ---------- crop_range ----------

TEST(CropRangeEdge, NanPointIsDroppedNotKept) {
  Points out = crop_range(make_points({{1, 0, 0}, {kNaN, 0, 0}, {2, 0, 0}}), kOrigin, 0.0, 80.0);
  EXPECT_TRUE(out.isApprox(make_points({{1, 0, 0}, {2, 0, 0}})));
}

TEST(CropRangeEdge, InfinitePointIsDropped) {
  Points out = crop_range(make_points({{kInf, 0, 0}, {1, 0, 0}}), kOrigin, 0.0, 80.0);
  EXPECT_TRUE(out.isApprox(make_points({{1, 0, 0}})));
}

TEST(CropRangeEdge, PointsExactlyOnTheLimitsAreKept) {
  Points out = crop_range(make_points({{2, 0, 0}, {80, 0, 0}}), kOrigin, 2.0, 80.0);
  EXPECT_EQ(out.rows(), 2);
}

TEST(CropRangeEdge, NanMaxRangeThrows) {
  EXPECT_THROW(crop_range(make_points({{1, 0, 0}}), kOrigin, 0.0, kNaN), std::invalid_argument);
}

TEST(CropRangeEdge, NanMinRangeThrows) {
  EXPECT_THROW(crop_range(make_points({{1, 0, 0}}), kOrigin, kNaN, 80.0), std::invalid_argument);
}

// ---------- voxel_downsample ----------

TEST(VoxelDownsampleEdge, NanPointDoesNotContaminateTheOutput) {
  // A NaN point must either be dropped or rejected, never produce a NaN in the result.
  Points out;
  try {
    out = voxel_downsample(make_points({{1, 1, 1}, {kNaN, 0, 0}, {5, 5, 5}}), 1.0);
  } catch (const std::invalid_argument&) {
    SUCCEED();
    return;
  }
  EXPECT_TRUE(out.allFinite());
}

TEST(VoxelDownsampleEdge, InfinitePointDoesNotContaminateTheOutput) {
  Points out;
  try {
    out = voxel_downsample(make_points({{1, 1, 1}, {kInf, 0, 0}}), 1.0);
  } catch (const std::invalid_argument&) {
    SUCCEED();
    return;
  }
  EXPECT_TRUE(out.allFinite());
}

TEST(VoxelDownsampleEdge, NanVoxelSizeThrows) {
  EXPECT_THROW(voxel_downsample(make_points({{1, 1, 1}}), kNaN), std::invalid_argument);
}

TEST(VoxelDownsampleEdge, VoxelIndexOverflowIsRejectedNotUndefined) {
  // 1e3 m / 1e-18 m = 1e21 does not fit in a 64-bit voxel index.
  Points out;
  try {
    out = voxel_downsample(make_points({{1000, 0, 0}, {-1000, 0, 0}}), 1e-18);
  } catch (const std::exception&) {
    SUCCEED();
    return;
  }
  // If it does not throw, the two far-apart points must stay apart.
  EXPECT_EQ(out.rows(), 2);
}

TEST(VoxelDownsampleEdge, HugeVoxelMergesEverythingIntoOnePoint) {
  Points out = voxel_downsample(make_points({{0, 0, 0}, {10, 0, 0}, {20, 0, 0}}), 1e9);
  ASSERT_EQ(out.rows(), 1);
  EXPECT_NEAR(out(0, 0), 10.0, 1e-9);
}

TEST(VoxelDownsampleEdge, PointOnAVoxelBoundaryGoesToExactlyOneVoxel) {
  // x = 1.0 with voxel 1.0 is the lower edge of voxel 1, not of voxel 0.
  Points out = voxel_downsample(make_points({{0.999, 0, 0}, {1.0, 0, 0}}), 1.0);
  EXPECT_EQ(out.rows(), 2);
}

TEST(VoxelDownsampleEdge, ManyIdenticalPointsGiveThatPoint) {
  Points cloud(1000, 3);
  for (int i = 0; i < 1000; ++i) cloud.row(i) << 3.3, -4.4, 5.5;
  Points out = voxel_downsample(cloud, 0.2);
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.row(0).isApprox(cloud.row(0), 1e-9));
}

// ---------- segment_ground ----------

TEST(SegmentGroundEdge, ExactlyThreeGroundPointsAreEnough) {
  Points p = make_points({{0, 0, -1.7}, {3, 0, -1.7}, {0, 3, -1.7}});
  const auto r = segment_ground(p);
  EXPECT_FALSE(std::isnan(r.plane.d));
  for (bool g : r.ground_mask) EXPECT_TRUE(g);
}

TEST(SegmentGroundEdge, ThreePointsOnALineHaveNoPlane) {
  const auto r = segment_ground(make_points({{0, 0, 0}, {1, 0, 0}, {2, 0, 0}}));
  EXPECT_TRUE(std::isnan(r.plane.d));
  for (bool g : r.ground_mask) EXPECT_FALSE(g);
}

TEST(SegmentGroundEdge, AllPointsIdenticalHaveNoPlane) {
  Points p(50, 3);
  for (int i = 0; i < 50; ++i) p.row(i) << 1, 2, 3;
  const auto r = segment_ground(p);
  EXPECT_TRUE(std::isnan(r.plane.d));
  for (bool g : r.ground_mask) EXPECT_FALSE(g);
}

TEST(SegmentGroundEdge, NanPointsNeverBecomeGroundAndDoNotBreakTheResult) {
  Points p = flat_ground(-1.7);
  p.row(0) << kNaN, kNaN, kNaN;
  p.row(1) << kInf, 0, 0;
  const auto r = segment_ground(p);
  ASSERT_FALSE(std::isnan(r.plane.d));
  EXPECT_NEAR(r.plane.d, 1.7, 1e-6);
  EXPECT_FALSE(r.ground_mask[0]);
  EXPECT_FALSE(r.ground_mask[1]);
  EXPECT_TRUE(r.ground_mask[2]);
}

TEST(SegmentGroundEdge, GroundAboveTheVehicleIsStillFoundAsAPlane) {
  const auto r = segment_ground(flat_ground(+3.0));
  EXPECT_NEAR(r.plane.normal.z(), 1.0, 1e-9);
  EXPECT_NEAR(r.plane.d, -3.0, 1e-6);
}

TEST(SegmentGroundEdge, TiltedGroundInsideTheLimitIsFound) {
  // A ramp of 10 degrees (limit is 20).
  const double slope = std::tan(10.0 * M_PI / 180.0);
  Points p = flat_ground(0.0);
  for (int i = 0; i < 400; ++i) p(i, 2) = p(i, 0) * slope - 1.7;
  const auto r = segment_ground(p);
  ASSERT_FALSE(std::isnan(r.plane.d));
  EXPECT_NEAR(r.plane.normal.z(), std::cos(10.0 * M_PI / 180.0), 1e-6);
  for (bool g : r.ground_mask) EXPECT_TRUE(g);
}

TEST(SegmentGroundEdge, TiltedGroundBeyondTheLimitIsRejected) {
  const double slope = std::tan(30.0 * M_PI / 180.0);
  Points p = flat_ground(0.0);
  for (int i = 0; i < 400; ++i) p(i, 2) = p(i, 0) * slope - 1.7;
  const auto r = segment_ground(p);
  EXPECT_TRUE(std::isnan(r.plane.d));
}

TEST(SegmentGroundEdge, TheNormalAlwaysPointsUp) {
  const auto r = segment_ground(flat_ground(-1.7));
  EXPECT_GE(r.plane.normal.z(), 0.0);
  EXPECT_NEAR(r.plane.normal.norm(), 1.0, 1e-12);
}

TEST(SegmentGroundEdge, MaxTiltOf90AcceptsAVerticalWall) {
  // The documented range is (0, 90]: at 90 degrees nothing is "too tilted".
  Points wall(400, 3);
  for (int i = 0; i < 400; ++i) wall.row(i) << 5.0, (i % 20) * 0.5, (i / 20) * 0.5;
  GroundOptions o;
  o.max_tilt_deg = 90.0;
  const auto r = segment_ground(wall, o);
  EXPECT_FALSE(std::isnan(r.plane.d));
}

TEST(SegmentGroundEdge, AFloorMuchBelowAnotherLevelIsSeparatedFromIt) {
  // Two levels 0.5 m apart (more than the 0.3 m band of the tolerance): only the bigger is ground.
  Points p(400, 3);
  for (int i = 0; i < 400; ++i) p.row(i) << (i % 20) - 10.0, (i / 20) - 10.0, (i < 300) ? -1.7 : -1.2;
  const auto r = segment_ground(p);
  int ground = 0;
  for (bool g : r.ground_mask) ground += g;
  EXPECT_EQ(ground, 300);
}

TEST(SegmentGroundEdge, TheResultDoesNotDependOnThePointOrder) {
  Points p = flat_ground(-1.7);
  Points reversed = p.colwise().reverse();
  const auto a = segment_ground(p);
  const auto b = segment_ground(reversed);
  EXPECT_NEAR(a.plane.d, b.plane.d, 1e-6);
}

// DISABLED: known open design question, see the note in the thread. segment_ground does not
// know where the sensor is, so a big horizontal ceiling can win over the floor.
TEST(SegmentGroundEdge, DISABLED_ACeilingBiggerThanTheFloorIsNotChosenAsGround) {
  // A tunnel: 300 ceiling points at z = +3 and 100 floor points at z = -1.7.
  // The ground must be below the sensor, so the ceiling must not win.
  Points p(400, 3);
  for (int i = 0; i < 400; ++i) p.row(i) << (i % 20) - 10.0, (i / 20) - 10.0, (i < 300) ? 3.0 : -1.7;
  const auto r = segment_ground(p);
  ASSERT_FALSE(std::isnan(r.plane.d));
  EXPECT_FALSE(r.ground_mask[0]);
}

TEST(SegmentGroundEdge, DifferentSeedsGiveTheSameGroundOnAClearScene) {
  GroundOptions o1, o2;
  o2.seed = 12345;
  const Points p = flat_ground(-1.7);
  EXPECT_EQ(segment_ground(p, o1).ground_mask, segment_ground(p, o2).ground_mask);
}

TEST(SegmentGroundEdge, NanOptionsAreRejected) {
  GroundOptions o;
  o.distance_tolerance = kNaN;
  EXPECT_THROW(segment_ground(flat_ground(0), o), std::invalid_argument);
  o = {};
  o.max_tilt_deg = kNaN;
  EXPECT_THROW(segment_ground(flat_ground(0), o), std::invalid_argument);
}

// ---------- ScanFilter ----------

TEST(ScanFilterEdge, NanParametersAreRejected) {
  EXPECT_THROW(ScanFilter(kNaN, 80.0, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(0.0, kNaN, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(0.0, 80.0, false, kNaN, kOrigin), std::invalid_argument);
}

TEST(ScanFilterEdge, NanCenterIsRejected) {
  EXPECT_THROW(ScanFilter(0.0, 80.0, false, 0.2, Eigen::Vector3d(kNaN, 0, 0)),
               std::invalid_argument);
}

TEST(ScanFilterEdge, CloudOfOnlyGroundBecomesEmptyWhenGroundIsRemoved) {
  const Points out = ScanFilter(0.0, 80.0, true, 0.05, kOrigin).apply(flat_ground(-1.7));
  EXPECT_EQ(out.rows(), 0);
}

TEST(ScanFilterEdge, CloudWithoutGroundKeepsEverythingWhenGroundIsRemoved) {
  // Only a wall: no ground plane exists, so nothing may be removed.
  Points wall(200, 3);
  for (int i = 0; i < 200; ++i) wall.row(i) << 5.0, (i % 20) * 0.5, (i / 20) * 0.5;
  const Points out = ScanFilter(0.0, 80.0, true, 0.01, kOrigin).apply(wall);
  EXPECT_EQ(out.rows(), 200);
}

TEST(ScanFilterEdge, GroundRemovalIsRepeatableOnTheSameCloud) {
  Points cloud(403, 3);
  cloud.topRows(400) = flat_ground(-1.7);
  cloud.row(400) << 0, 0, 0.5;
  cloud.row(401) << 1, 1, 1.0;
  cloud.row(402) << 2, 0, 0.3;
  const ScanFilter f(0.0, 80.0, true, 0.05, kOrigin);
  EXPECT_TRUE(f.apply(cloud).isApprox(f.apply(cloud)));
}

TEST(ScanFilterEdge, VehicleBodyPointsNearTheCenterAreRemoved) {
  // Points at 0.5 m from the sensor (the van itself) go away with min_range = 1.
  const Points out = ScanFilter(1.0, 80.0, false, 0.05, kOrigin)
                         .apply(make_points({{0.5, 0, 0}, {0, 0.5, 0}, {10, 0, 0}}));
  EXPECT_EQ(out.rows(), 1);
}
