#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/registration_result.hpp"

using namespace odometry;
using namespace odometry::testing;

TEST(RegistrationResult, KeepsItsFields) {
  RegistrationResult r(Pose::identity(), 0.8, 1200, 0.05, 12, true);
  EXPECT_DOUBLE_EQ(r.fitness(), 0.8);
  EXPECT_EQ(r.inliers(), 1200);
  EXPECT_DOUBLE_EQ(r.residual(), 0.05);
  EXPECT_EQ(r.iterations(), 12);
  EXPECT_TRUE(r.converged());
  EXPECT_TRUE(r.pose().as_matrix().isApprox(Eigen::Matrix4d::Identity()));
}

TEST(RegistrationResult, BoundaryValuesAreValid) {
  EXPECT_NO_THROW(RegistrationResult(Pose::identity(), 0.0, 0, 0.0, 0, false));
  EXPECT_NO_THROW(RegistrationResult(Pose::identity(), 1.0, 0, 0.0, 0, false));
}

TEST(RegistrationResult, RejectsBadFitness) {
  for (double bad : {-0.1, 1.1, kNaN, kInf}) {
    EXPECT_THROW(RegistrationResult(Pose::identity(), bad, 0, 0.0, 0, true), std::invalid_argument);
  }
}

TEST(RegistrationResult, RejectsBadInliersAndIterations) {
  EXPECT_THROW(RegistrationResult(Pose::identity(), 0.5, -1, 0.0, 0, true), std::invalid_argument);
  EXPECT_THROW(RegistrationResult(Pose::identity(), 0.5, 0, 0.0, -1, true), std::invalid_argument);
}

TEST(RegistrationResult, RejectsBadResidual) {
  for (double bad : {-0.1, kNaN, kInf}) {
    EXPECT_THROW(RegistrationResult(Pose::identity(), 0.5, 0, bad, 0, true), std::invalid_argument);
  }
}
