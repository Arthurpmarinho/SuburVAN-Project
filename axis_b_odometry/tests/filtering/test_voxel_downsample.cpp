#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/filtering/voxel_downsample.hpp"

using namespace odometry;
using namespace odometry::testing;

TEST(VoxelDownsample, PointsInTheSameVoxelBecomeTheirMean) {
  Points out = voxel_downsample(make_points({{0.1, 0.1, 0.1}, {0.3, 0.3, 0.3}}), 1.0);
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.isApprox(make_points({{0.2, 0.2, 0.2}})));
}

TEST(VoxelDownsample, PointsInDifferentVoxelsAreKept) {
  Points out = voxel_downsample(make_points({{0.5, 0.5, 0.5}, {2.5, 0.5, 0.5}}), 1.0);
  EXPECT_EQ(out.rows(), 2);
}

TEST(VoxelDownsample, NegativeCoordinatesUseFloorNotTruncation) {
  // -0.5 is in voxel -1 and +0.5 in voxel 0: they must not be merged.
  Points out = voxel_downsample(make_points({{-0.5, 0, 0}, {0.5, 0, 0}}), 1.0);
  EXPECT_EQ(out.rows(), 2);
}

TEST(VoxelDownsample, OutputIsNeverLargerThanInputAndDenseCloudIsReduced) {
  Points dense = Points::Random(5000, 3) * 0.5;  // all inside a 1 m cube
  Points out = voxel_downsample(dense, 0.2);
  EXPECT_LE(out.rows(), dense.rows());
  EXPECT_LE(out.rows(), 216);  // at most 6 voxels per axis in a 1 m cube
  EXPECT_GT(out.rows(), 0);
}

TEST(VoxelDownsample, OutputIsSortedByVoxelIndex) {
  Points out = voxel_downsample(make_points({{5.5, 0, 0}, {-3.5, 0, 0}, {1.5, 0, 0}}), 1.0);
  ASSERT_EQ(out.rows(), 3);
  EXPECT_LT(out(0, 0), out(1, 0));
  EXPECT_LT(out(1, 0), out(2, 0));
}

TEST(VoxelDownsample, EmptyCloudReturnsEmpty) {
  EXPECT_EQ(voxel_downsample(Points(0, 3), 0.2).rows(), 0);
}

TEST(VoxelDownsample, NonPositiveVoxelSizeThrows) {
  const Points p = make_points({{1, 1, 1}});
  EXPECT_THROW(voxel_downsample(p, 0.0), std::invalid_argument);
  EXPECT_THROW(voxel_downsample(p, -0.2), std::invalid_argument);
}
