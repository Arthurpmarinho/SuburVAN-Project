#include <gtest/gtest.h>

#include "odometry/datatypes/scan_result.hpp"

using namespace odometry;

TEST(ScanResult, DefaultsMeanNothingHappenedYet) {
  ScanResult r;
  EXPECT_EQ(r.tracking, TrackingStatus::INITIALISING);
  EXPECT_FALSE(r.pose.has_value());
  EXPECT_FALSE(r.degraded);
  EXPECT_FALSE(r.reset);
  EXPECT_FALSE(r.registration.has_value());
  EXPECT_FALSE(r.keyframe.has_value());
  EXPECT_TRUE(r.timings_ms.empty());
}

TEST(ScanResult, CarriesAKeyframeAndTimings) {
  ScanResult r;
  r.scan_id = 7;
  r.tracking = TrackingStatus::TRACKING;
  r.pose = Pose::identity();
  r.timings_ms["icp"] = 12.5;
  r.keyframe = Keyframe(0, 0, Pose::identity(), Points(0, 3), KeyframeStatus::RESET);
  EXPECT_EQ(r.scan_id, 7);
  EXPECT_DOUBLE_EQ(r.timings_ms.at("icp"), 12.5);
  ASSERT_TRUE(r.keyframe.has_value());
  EXPECT_EQ(r.keyframe->status(), KeyframeStatus::RESET);
}
