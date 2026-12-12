#include <gtest/gtest.h>

#include "../test_helpers.hpp"
#include "odometry/datatypes/keyframe.hpp"

using namespace odometry;
using namespace odometry::testing;

namespace {
Keyframe make(std::int64_t id = 0, std::optional<double> fitness = 0.9,
              KeyframeStatus st = KeyframeStatus::OK) {
  return Keyframe(id, 1000, Pose::identity(), make_points({{1, 2, 3}}), st, fitness);
}
}  // namespace

TEST(Keyframe, KeepsItsFields) {
  Keyframe k = make(3);
  EXPECT_EQ(k.id(), 3);
  EXPECT_EQ(k.timestamp_ns(), 1000);
  EXPECT_TRUE(k.cloud().isApprox(make_points({{1, 2, 3}})));
  EXPECT_EQ(k.status(), KeyframeStatus::OK);
  ASSERT_TRUE(k.fitness().has_value());
  EXPECT_DOUBLE_EQ(*k.fitness(), 0.9);
}

TEST(Keyframe, FitnessDefaultsToEmpty) {
  Keyframe k(0, 0, Pose::identity(), Points(0, 3), KeyframeStatus::RESET);
  EXPECT_FALSE(k.fitness().has_value());
}

TEST(Keyframe, EmptyCloudIsValidAndEveryStatusIsAccepted) {
  EXPECT_NO_THROW(Keyframe(0, 0, Pose::identity(), Points(0, 3), KeyframeStatus::OK));
  for (auto st : {KeyframeStatus::OK, KeyframeStatus::DEGRADED, KeyframeStatus::RESET}) {
    EXPECT_NO_THROW(make(0, 0.5, st));
  }
}

TEST(Keyframe, RejectsNegativeId) { EXPECT_THROW(make(-1), std::invalid_argument); }

TEST(Keyframe, RejectsNonFiniteCloud) {
  EXPECT_THROW(Keyframe(0, 0, Pose::identity(), make_points({{kNaN, 0, 0}}), KeyframeStatus::OK),
               std::invalid_argument);
}

TEST(Keyframe, AcceptsAndRejectsFitness) {
  for (double good : {0.0, 0.5, 1.0}) EXPECT_NO_THROW(make(0, good));
  for (double bad : {-0.01, 1.01, kNaN, kInf}) EXPECT_THROW(make(0, bad), std::invalid_argument);
}

TEST(Keyframe, OwnsACopyOfTheCloud) {
  Points mine = make_points({{1, 2, 3}});
  Keyframe k(0, 0, Pose::identity(), mine, KeyframeStatus::OK);
  mine(0, 0) = 99.0;
  EXPECT_DOUBLE_EQ(k.cloud()(0, 0), 1.0);
}
