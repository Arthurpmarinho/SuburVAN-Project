#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/filtering/crop_range.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
const Eigen::Vector3d kOrigin = Eigen::Vector3d::Zero();
}

TEST(CropRange, FarPointsAreRemoved) {
  Points out = crop_range(make_points({{1, 0, 0}, {50, 0, 0}, {100, 0, 0}}), kOrigin, 0.0, 80.0);
  EXPECT_TRUE(out.isApprox(make_points({{1, 0, 0}, {50, 0, 0}})));
}

TEST(CropRange, DistanceUsesAllThreeCoordinates) {
  // (3, 4, 12) is exactly 13 m away.
  EXPECT_EQ(crop_range(make_points({{3, 4, 12}}), kOrigin, 0.0, 13.0).rows(), 1);
  EXPECT_EQ(crop_range(make_points({{3, 4, 12}}), kOrigin, 0.0, 12.9).rows(), 0);
}

TEST(CropRange, CloseAreRemovedWithMinRange) {
  Points out = crop_range(make_points({{0.5, 0, 0}, {3, 0, 0}}), kOrigin, 2.0, 80.0);
  EXPECT_TRUE(out.isApprox(make_points({{3, 0, 0}})));
}

TEST(CropRange, DistanceIsMeasuredFromTheCenter) {
  // The sensor is 10 m ahead of the vehicle origin: a point at the origin is 10 m away.
  Eigen::Vector3d sensor(10, 0, 0);
  Points pts = make_points({{0, 0, 0}, {10, 1, 0}});
  Points out = crop_range(pts, sensor, 2.0, 80.0);
  EXPECT_TRUE(out.isApprox(make_points({{0, 0, 0}})));
}

TEST(CropRange, OrderIsPreservedAndInputIsNotModified) {
  Points pts = make_points({{5, 0, 0}, {1, 0, 0}, {3, 0, 0}});
  const Points copy = pts;
  Points out = crop_range(pts, kOrigin, 0.0, 80.0);
  EXPECT_TRUE(out.isApprox(copy));
  EXPECT_TRUE(pts.isApprox(copy));
}

TEST(CropRange, EmptyCloudReturnsEmpty) {
  EXPECT_EQ(crop_range(Points(0, 3), kOrigin, 0.0, 80.0).rows(), 0);
}

TEST(CropRange, InvalidRangesThrow) {
  const Points p = make_points({{1, 0, 0}});
  EXPECT_THROW(crop_range(p, kOrigin, 0.0, 0.0), std::invalid_argument);
  EXPECT_THROW(crop_range(p, kOrigin, 0.0, -1.0), std::invalid_argument);
  EXPECT_THROW(crop_range(p, kOrigin, -1.0, 10.0), std::invalid_argument);
  EXPECT_THROW(crop_range(p, kOrigin, 10.0, 10.0), std::invalid_argument);
  EXPECT_THROW(crop_range(p, kOrigin, 20.0, 10.0), std::invalid_argument);
}
