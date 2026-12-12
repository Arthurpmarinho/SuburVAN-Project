#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/imu_sample.hpp"

using namespace odometry;
using namespace odometry::testing;

TEST(ImuSample, KeepsItsFields) {
  ImuSample s(123, Eigen::Vector3d(1, 2, 3), Eigen::Vector3d(0, 0, 9.81));
  EXPECT_EQ(s.timestamp_ns(), 123);
  EXPECT_TRUE(s.angular_velocity().isApprox(Eigen::Vector3d(1, 2, 3)));
  EXPECT_TRUE(s.linear_acceleration().isApprox(Eigen::Vector3d(0, 0, 9.81)));
}

TEST(ImuSample, RejectsNanAndInf) {
  const Eigen::Vector3d ok = Eigen::Vector3d::Zero();
  EXPECT_THROW(ImuSample(0, Eigen::Vector3d(kNaN, 0, 0), ok), std::invalid_argument);
  EXPECT_THROW(ImuSample(0, ok, Eigen::Vector3d(0, kInf, 0)), std::invalid_argument);
}

TEST(ImuSample, IsImmutableThroughItsInterface) {
  // The accessors return const references and there are no setters, so (unlike the Python
  // version, whose arrays could still be edited) a sample cannot change after construction.
  ImuSample s(0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  static_assert(std::is_const_v<std::remove_reference_t<decltype(s.angular_velocity())>>);
  static_assert(std::is_const_v<std::remove_reference_t<decltype(s.linear_acceleration())>>);
  SUCCEED();
}
