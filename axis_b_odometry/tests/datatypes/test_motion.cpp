#include <gtest/gtest.h>

#include <cmath>

#include "../test_helpers.hpp"
#include "odometry/datatypes/motion.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
constexpr double kPi = 3.14159265358979323846;
const Eigen::Matrix4d kSample = [] {
  Eigen::Matrix4d m = rotation_z(0.3);
  m.topRightCorner<3, 1>() = Eigen::Vector3d(1.0, 2.0, 3.0);
  return m;
}();
}  // namespace

TEST(Motion, AsMatrixReturnsTheSameMatrix) {
  EXPECT_TRUE(Motion(kSample).as_matrix().isApprox(kSample));
}

TEST(Motion, AsMatrixReturnsACopy) {
  Motion m(kSample);
  Eigen::Matrix4d out = m.as_matrix();
  out(0, 3) = 99.0;
  EXPECT_TRUE(m.as_matrix().isApprox(kSample));
}

TEST(Motion, RejectsNonFiniteValues) {
  Eigen::Matrix4d bad = Eigen::Matrix4d::Identity();
  bad(0, 3) = kNaN;
  EXPECT_THROW(Motion{bad}, std::invalid_argument);
  bad(0, 3) = kInf;
  EXPECT_THROW(Motion{bad}, std::invalid_argument);
}

TEST(Motion, RejectsBadLastRow) {
  Eigen::Matrix4d bad = Eigen::Matrix4d::Identity();
  bad(3, 0) = 1.0;
  EXPECT_THROW(Motion{bad}, std::invalid_argument);
}

TEST(Motion, RejectsMatrixThatIsNotARotation) {
  // Fixes a bug of the Python version: inverse() uses R^T, which is wrong for a scaled matrix.
  Eigen::Matrix4d scaled = Eigen::Matrix4d::Identity();
  scaled(0, 0) = 2.0;
  EXPECT_THROW(Motion{scaled}, std::invalid_argument);
  Eigen::Matrix4d mirror = Eigen::Matrix4d::Identity();
  mirror(2, 2) = -1.0;  // det = -1
  EXPECT_THROW(Motion{mirror}, std::invalid_argument);
}

TEST(Motion, Identity) {
  EXPECT_TRUE(Motion::identity().as_matrix().isApprox(Eigen::Matrix4d::Identity()));
}

TEST(Motion, FromMatrixRoundTrip) {
  EXPECT_TRUE(Motion::from_matrix(kSample).as_matrix().isApprox(kSample));
}

TEST(Motion, ComposeTwoTranslationsAddUp) {
  Motion a(translation(1, 0, 0)), b(translation(0, 2, 0));
  EXPECT_TRUE(a.compose(b).as_matrix().isApprox(translation(1, 2, 0)));
}

TEST(Motion, ComposeWithIdentityChangesNothing) {
  Motion m(kSample);
  EXPECT_TRUE(m.compose(Motion::identity()).as_matrix().isApprox(kSample));
  EXPECT_TRUE(Motion::identity().compose(m).as_matrix().isApprox(kSample));
}

TEST(Motion, ComposeOrderMatters) {
  Motion turn(rotation_z(kPi / 2)), go(translation(1, 0, 0));
  EXPECT_FALSE(turn.compose(go).as_matrix().isApprox(go.compose(turn).as_matrix()));
}

TEST(Motion, InverseUndoesMotion) {
  Motion m(kSample);
  EXPECT_TRUE(m.compose(m.inverse()).as_matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12));
  EXPECT_TRUE(m.inverse().compose(m).as_matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12));
}

TEST(Motion, InverseMatchesGeneralInverse) {
  Motion m(kSample);
  EXPECT_TRUE(m.inverse().as_matrix().isApprox(kSample.inverse(), 1e-12));
}

TEST(Motion, ApplyTranslationOnly) {
  Points out = Motion(translation(1, 2, 3)).apply(make_points({{0, 0, 0}, {1, 1, 1}}));
  EXPECT_TRUE(out.isApprox(make_points({{1, 2, 3}, {2, 3, 4}})));
}

TEST(Motion, ApplyRotation90Degrees) {
  Points out = Motion(rotation_z(kPi / 2)).apply(make_points({{1, 0, 0}}));
  EXPECT_TRUE(out.isApprox(make_points({{0, 1, 0}}), 1e-12) ||
              (out - make_points({{0, 1, 0}})).cwiseAbs().maxCoeff() < 1e-12);
}

TEST(Motion, ApplyManyPointsAndEmpty) {
  Points many = Points::Random(1000, 3);
  Points out = Motion(kSample).apply(many);
  ASSERT_EQ(out.rows(), 1000);
  const Eigen::Vector3d expected =
      kSample.topLeftCorner<3, 3>() * many.row(7).transpose() + kSample.topRightCorner<3, 1>();
  EXPECT_LT((out.row(7).transpose() - expected).norm(), 1e-12);
  EXPECT_EQ(Motion(kSample).apply(Points(0, 3)).rows(), 0);
}

TEST(Motion, DistanceAndAngle) {
  EXPECT_DOUBLE_EQ(Motion(translation(3, 4, 0)).distance(), 5.0);
  EXPECT_DOUBLE_EQ(Motion::identity().distance(), 0.0);
  EXPECT_DOUBLE_EQ(Motion::identity().angle(), 0.0);
  EXPECT_NEAR(Motion(rotation_z(kPi / 2)).angle(), kPi / 2, 1e-12);
  EXPECT_NEAR(Motion(rotation_z(kPi)).angle(), kPi, 1e-7);
  EXPECT_TRUE(std::isfinite(Motion(rotation_z(1e-9)).angle()));
  Eigen::Matrix4d moved = rotation_z(0.5);
  moved.topRightCorner<3, 1>() = Eigen::Vector3d(10, 20, 30);
  EXPECT_NEAR(Motion(moved).angle(), 0.5, 1e-12);
}

// ---- scale / apply_scaled (new in the UML of 2026-11-16) ----

TEST(MotionScale, FactorOneIsTheSameMotion) {
  EXPECT_TRUE(Motion(kSample).scale(1.0).as_matrix().isApprox(kSample, 1e-10));
}

TEST(MotionScale, FactorZeroIsIdentity) {
  EXPECT_TRUE(Motion(kSample).scale(0.0).as_matrix().isApprox(Eigen::Matrix4d::Identity(), 1e-12));
}

TEST(MotionScale, FactorTwoIsTheMotionTwice) {
  Motion m(kSample);
  EXPECT_TRUE(m.scale(2.0).as_matrix().isApprox(m.compose(m).as_matrix(), 1e-10));
}

TEST(MotionScale, HalfTwiceGivesBackTheMotion) {
  Motion m(kSample);
  Motion half = m.scale(0.5);
  EXPECT_TRUE(half.compose(half).as_matrix().isApprox(kSample, 1e-10));
}

TEST(MotionScale, FactorMinusOneIsTheInverse) {
  Motion m(kSample);
  EXPECT_TRUE(m.scale(-1.0).as_matrix().isApprox(m.inverse().as_matrix(), 1e-10));
}

TEST(MotionScale, PureTranslationScalesLinearly) {
  Motion m(translation(2, 0, 0));
  EXPECT_TRUE(m.scale(0.25).as_matrix().isApprox(translation(0.5, 0, 0), 1e-12));
}

TEST(MotionScale, TinyRotationDoesNotBlowUp) {
  Eigen::Matrix4d tiny = rotation_z(1e-9);
  tiny.topRightCorner<3, 1>() = Eigen::Vector3d(1, 0, 0);
  Eigen::Matrix4d out = Motion(tiny).scale(3.0).as_matrix();
  EXPECT_TRUE(out.allFinite());
  EXPECT_NEAR(out(0, 3), 3.0, 1e-6);
}

TEST(MotionScale, RejectsNonFiniteFactor) {
  EXPECT_THROW(Motion(kSample).scale(kNaN), std::invalid_argument);
}

TEST(MotionApplyScaled, MatchesScaleThenApplyForEachPoint) {
  Motion m(kSample);
  Points pts = Points::Random(20, 3) * 10.0;
  Eigen::VectorXd f = Eigen::VectorXd::LinSpaced(20, 0.0, 1.0);
  Points out = m.apply_scaled(pts, f);
  for (Eigen::Index i = 0; i < 20; ++i) {
    Points one = m.scale(f(i)).apply(pts.row(i));
    EXPECT_LT((out.row(i) - one.row(0)).norm(), 1e-10);
  }
}

TEST(MotionApplyScaled, FactorsZeroLeavePointsAndOneMovesThem) {
  Motion m(kSample);
  Points pts = Points::Random(5, 3);
  EXPECT_TRUE(m.apply_scaled(pts, Eigen::VectorXd::Zero(5)).isApprox(pts, 1e-12));
  EXPECT_TRUE(m.apply_scaled(pts, Eigen::VectorXd::Ones(5)).isApprox(m.apply(pts), 1e-10));
}

TEST(MotionApplyScaled, RejectsWrongNumberOfFactors) {
  EXPECT_THROW(Motion(kSample).apply_scaled(Points::Zero(4, 3), Eigen::VectorXd::Zero(3)),
               std::invalid_argument);
}
