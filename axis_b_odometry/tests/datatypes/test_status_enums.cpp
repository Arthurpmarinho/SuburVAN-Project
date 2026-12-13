#include <gtest/gtest.h>

#include "odometry/datatypes/keyframe_status.hpp"
#include "odometry/datatypes/tracking_status.hpp"

using namespace odometry;

TEST(KeyframeStatus, NamesAndOrder) {
  EXPECT_EQ(to_string(KeyframeStatus::OK), "OK");
  EXPECT_EQ(to_string(KeyframeStatus::DEGRADED), "DEGRADED");
  EXPECT_EQ(to_string(KeyframeStatus::RESET), "RESET");
  // The order is the severity order used for "worst status since the last keyframe".
  EXPECT_LT(static_cast<int>(KeyframeStatus::OK), static_cast<int>(KeyframeStatus::DEGRADED));
  EXPECT_LT(static_cast<int>(KeyframeStatus::DEGRADED), static_cast<int>(KeyframeStatus::RESET));
}

TEST(KeyframeStatus, LookupByNameAndUnknownThrows) {
  for (auto s : {KeyframeStatus::OK, KeyframeStatus::DEGRADED, KeyframeStatus::RESET}) {
    EXPECT_EQ(keyframe_status_from_string(to_string(s)), s);
  }
  EXPECT_THROW(keyframe_status_from_string("ok"), std::invalid_argument);
  EXPECT_THROW(keyframe_status_from_string("NOPE"), std::invalid_argument);
}

TEST(TrackingStatus, NamesAndOrder) {
  EXPECT_EQ(to_string(TrackingStatus::INITIALISING), "INITIALISING");
  EXPECT_EQ(to_string(TrackingStatus::FIRST_SCAN), "FIRST_SCAN");
  EXPECT_EQ(to_string(TrackingStatus::TRACKING), "TRACKING");
  EXPECT_EQ(to_string(TrackingStatus::LOST), "LOST");
  EXPECT_LT(static_cast<int>(TrackingStatus::INITIALISING), static_cast<int>(TrackingStatus::FIRST_SCAN));
  EXPECT_LT(static_cast<int>(TrackingStatus::FIRST_SCAN), static_cast<int>(TrackingStatus::TRACKING));
  EXPECT_LT(static_cast<int>(TrackingStatus::TRACKING), static_cast<int>(TrackingStatus::LOST));
}

TEST(TrackingStatus, LookupByNameAndUnknownThrows) {
  for (auto s : {TrackingStatus::INITIALISING, TrackingStatus::FIRST_SCAN, TrackingStatus::TRACKING,
                 TrackingStatus::LOST}) {
    EXPECT_EQ(tracking_status_from_string(to_string(s)), s);
  }
  EXPECT_THROW(tracking_status_from_string("tracking"), std::invalid_argument);
}
