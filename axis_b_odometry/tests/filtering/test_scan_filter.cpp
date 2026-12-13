#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/filtering/scan_filter.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
const Eigen::Vector3d kOrigin = Eigen::Vector3d::Zero();
}

TEST(ScanFilter, RemovesPointsOutsideTheRange) {
  const ScanFilter filter(2.0, 10.0, false, 0.1, kOrigin);
  Points out = filter.apply(make_points({{1, 0, 0}, {5, 0, 0}, {50, 0, 0}}));
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.isApprox(make_points({{5, 0, 0}})));
}

TEST(ScanFilter, MergesPointsInTheSameVoxel) {
  const ScanFilter filter(0.0, 80.0, false, 1.0, kOrigin);
  Points out = filter.apply(make_points({{5.1, 0.1, 0.1}, {5.3, 0.3, 0.3}}));
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.isApprox(make_points({{5.2, 0.2, 0.2}})));
}

TEST(ScanFilter, CropsBeforeTheVoxelGrid) {
  // Both points fall in the same 4 m voxel, and only the first is within 10 m.
  // Voxel first would give their mean, (10, 0, 0), which the crop would keep.
  const ScanFilter filter(0.0, 10.0, false, 4.0, kOrigin);
  Points out = filter.apply(make_points({{9, 0, 0}, {11, 0, 0}}));
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.isApprox(make_points({{9, 0, 0}})));
}

TEST(ScanFilter, RangeIsMeasuredFromTheCenter) {
  // The sensor is 10 m ahead of the vehicle origin. The points stay in the vehicle frame.
  const ScanFilter filter(2.0, 80.0, false, 0.1, Eigen::Vector3d(10, 0, 0));
  Points out = filter.apply(make_points({{0, 0, 0}, {10, 1, 0}}));
  ASSERT_EQ(out.rows(), 1);
  EXPECT_TRUE(out.isApprox(make_points({{0, 0, 0}})));
}

TEST(ScanFilter, InputIsNotModified) {
  const ScanFilter filter(2.0, 10.0, false, 1.0, kOrigin);
  const Points points = make_points({{1, 0, 0}, {5.1, 0, 0}, {5.3, 0, 0}});
  Points input = points;
  filter.apply(input);
  ASSERT_EQ(input.rows(), points.rows());
  EXPECT_TRUE(input.isApprox(points));
}

TEST(ScanFilter, EmptyCloudReturnsEmpty) {
  const ScanFilter filter(0.0, 80.0, false, 0.2, kOrigin);
  EXPECT_EQ(filter.apply(Points(0, 3)).rows(), 0);
}

TEST(ScanFilter, CloudEntirelyOutOfRangeReturnsEmpty) {
  const ScanFilter filter(0.0, 10.0, false, 0.2, kOrigin);
  EXPECT_EQ(filter.apply(make_points({{50, 0, 0}, {0, 60, 0}})).rows(), 0);
}

TEST(ScanFilter, ZeroMinRangeIsAccepted) {
  EXPECT_NO_THROW(ScanFilter(0.0, 80.0, false, 0.2, kOrigin));
}

TEST(ScanFilter, InvalidRangesThrowOnConstruction) {
  EXPECT_THROW(ScanFilter(-1.0, 10.0, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(0.0, 0.0, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(0.0, -1.0, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(10.0, 10.0, false, 0.2, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(20.0, 10.0, false, 0.2, kOrigin), std::invalid_argument);
}

TEST(ScanFilter, NonPositiveVoxelSizeThrowsOnConstruction) {
  EXPECT_THROW(ScanFilter(0.0, 80.0, false, 0.0, kOrigin), std::invalid_argument);
  EXPECT_THROW(ScanFilter(0.0, 80.0, false, -0.2, kOrigin), std::invalid_argument);
}

TEST(ScanFilter, GroundIsKeptWhenRemoveGroundIsFalse) {
  Points cloud(400, 3);
  for (int i = 0; i < 400; ++i) cloud.row(i) << (i % 20) - 10.0, (i / 20) - 10.0, -1.7;
  EXPECT_GT(ScanFilter(0.0, 80.0, false, 0.5, kOrigin).apply(cloud).rows(), 0);
}

TEST(ScanFilter, GroundIsRemovedWhenRemoveGroundIsTrue) {
  Points cloud(403, 3);
  for (int i = 0; i < 400; ++i) cloud.row(i) << (i % 20) - 10.0, (i / 20) - 10.0, -1.7;
  cloud.row(400) << 0, 0, 0.5;
  cloud.row(401) << 1, 1, 1.0;
  cloud.row(402) << 2, 0, 0.3;
  const Points out = ScanFilter(0.0, 80.0, true, 0.05, kOrigin).apply(cloud);
  EXPECT_EQ(out.rows(), 3);
  EXPECT_GT(out.col(2).minCoeff(), 0.0);
}
