#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/pose.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
constexpr double kPi = 3.14159265358979323846;
}

TEST(Pose, IdentityIsIdentityMatrix) {
  EXPECT_TRUE(Pose::identity().as_matrix().isApprox(Eigen::Matrix4d::Identity()));
  EXPECT_TRUE(Pose::from_matrix(translation(1, 2, 3)).translation().isApprox(
      Eigen::Vector3d(1, 2, 3)));
}

TEST(Pose, RejectsInvalidMatrices) {
  Eigen::Matrix4d bad = Eigen::Matrix4d::Identity();
  bad(3, 3) = 2.0;
  EXPECT_THROW(Pose{bad}, std::invalid_argument);
  bad = Eigen::Matrix4d::Identity();
  bad(0, 0) = 2.0;  // not a rotation
  EXPECT_THROW(Pose{bad}, std::invalid_argument);
  bad = Eigen::Matrix4d::Identity();
  bad(1, 3) = kNaN;
  EXPECT_THROW(Pose{bad}, std::invalid_argument);
}

TEST(Pose, ApplyTranslationOnly) {
  Pose p(translation(10, 0, 0));
  EXPECT_TRUE(p.apply(make_points({{5, 0, 0}})).isApprox(make_points({{15, 0, 0}})));
}

TEST(Pose, ApplyRotation90DegreesAboutZ) {
  Pose p(rotation_z(kPi / 2));
  Points out = p.apply(make_points({{1, 0, 0}}));
  EXPECT_LT((out - make_points({{0, 1, 0}})).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_NEAR(p.rotation()(1, 0), 1.0, 1e-12);
}

TEST(Pose, ComposeWalksForward) {
  Pose p = Pose::identity().compose(Motion(translation(1, 0, 0)));
  p = p.compose(Motion(translation(1, 0, 0)));
  EXPECT_TRUE(p.translation().isApprox(Eigen::Vector3d(2, 0, 0)));
}

TEST(Pose, ComposeReturnsANewPose) {
  Pose start = Pose::identity();
  Pose next = start.compose(Motion(translation(1, 0, 0)));
  EXPECT_TRUE(start.translation().isApprox(Eigen::Vector3d::Zero()));
  EXPECT_TRUE(next.translation().isApprox(Eigen::Vector3d(1, 0, 0)));
}

TEST(Pose, MotionToSimple) {
  Pose a(translation(1, 0, 0)), b(translation(4, 0, 0));
  EXPECT_TRUE(a.motion_to(b).as_matrix().isApprox(translation(3, 0, 0)));
}

TEST(Pose, MotionToWithRotationIsSeenFromTheVehicle) {
  // Vehicle at the origin facing +y; the other pose is 2 m further along +y, so in the
  // vehicle frame that is 2 m straight ahead (+x).
  Pose a(rotation_z(kPi / 2));
  Eigen::Matrix4d other = rotation_z(kPi / 2);
  other.topRightCorner<3, 1>() = Eigen::Vector3d(0, 2, 0);
  Motion m = a.motion_to(Pose(other));
  EXPECT_LT((m.as_matrix().topRightCorner<3, 1>() - Eigen::Vector3d(2, 0, 0)).norm(), 1e-12);
}

TEST(Pose, ComposeAndMotionToAreInverseOperations) {
  Eigen::Matrix4d am = rotation_z(0.7);
  am.topRightCorner<3, 1>() = Eigen::Vector3d(3, -1, 2);
  Pose a(am);
  Motion m(rotation_z(-0.2) * translation(1, 2, 0));
  Pose b = a.compose(m);
  EXPECT_TRUE(a.motion_to(b).as_matrix().isApprox(m.as_matrix(), 1e-12));
}

TEST(Pose, MotionToItselfIsIdentity) {
  Eigen::Matrix4d m = rotation_z(1.1);
  m.topRightCorner<3, 1>() = Eigen::Vector3d(5, 6, 7);
  Pose p(m);
  EXPECT_TRUE(p.motion_to(p).as_matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12));
}
