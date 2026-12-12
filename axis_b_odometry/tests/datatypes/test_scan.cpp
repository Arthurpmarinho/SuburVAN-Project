#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/scan.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
Scan make_scan() {
  TimesNs t(2);
  t << 0, 50;
  std::vector<ImuSample> imu{ImuSample(5, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero())};
  return Scan(1000, make_points({{1, 2, 3}, {4, 5, 6}}), t, imu);
}
}  // namespace

TEST(Scan, KeepsItsFields) {
  Scan s = make_scan();
  EXPECT_EQ(s.timestamp_ns(), 1000);
  EXPECT_TRUE(s.points().isApprox(make_points({{1, 2, 3}, {4, 5, 6}})));
  EXPECT_EQ(s.point_times_ns()(1), 50);
  ASSERT_EQ(s.imu_samples().size(), 1u);
  EXPECT_EQ(s.imu_samples()[0].timestamp_ns(), 5);
}

TEST(Scan, EmptyImuListIsValid) {
  EXPECT_NO_THROW(Scan(0, make_points({{1, 2, 3}}), TimesNs::Zero(1), {}));
}

TEST(Scan, EmptyScanIsValid) {
  Scan s(0, Points(0, 3), TimesNs(0), {});
  EXPECT_EQ(s.points().rows(), 0);
}

TEST(Scan, RejectsNonFinitePoints) {
  EXPECT_THROW(Scan(0, make_points({{kNaN, 0, 0}}), TimesNs::Zero(1), {}), std::invalid_argument);
  EXPECT_THROW(Scan(0, make_points({{0, kInf, 0}}), TimesNs::Zero(1), {}), std::invalid_argument);
}

TEST(Scan, RejectsPointTimesWithWrongLength) {
  EXPECT_THROW(Scan(0, make_points({{1, 2, 3}, {4, 5, 6}}), TimesNs::Zero(3), {}),
               std::invalid_argument);
  EXPECT_THROW(Scan(0, make_points({{1, 2, 3}}), TimesNs(0), {}), std::invalid_argument);
}

TEST(Scan, OwnsACopyOfTheCallersData) {
  // Fixes a bug of the Python version: it froze the caller's own array. Here the Scan takes
  // its own copy and the caller's matrix stays editable and does not change the Scan.
  Points mine = make_points({{1, 2, 3}});
  Scan s(0, mine, TimesNs::Zero(1), {});
  mine(0, 0) = 99.0;
  EXPECT_DOUBLE_EQ(s.points()(0, 0), 1.0);
}

TEST(Scan, GettersAreReadOnly) {
  Scan s = make_scan();
  static_assert(std::is_const_v<std::remove_reference_t<decltype(s.points())>>);
  static_assert(std::is_const_v<std::remove_reference_t<decltype(s.point_times_ns())>>);
  static_assert(std::is_const_v<std::remove_reference_t<decltype(s.imu_samples())>>);
  Points copy = s.points();
  copy(0, 0) = 5.0;  // a copy can be edited
  EXPECT_DOUBLE_EQ(s.points()(0, 0), 1.0);
}
