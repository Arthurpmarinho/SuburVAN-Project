#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>

#include "odometry/datatypes/keyframe.hpp"
#include "odometry/datatypes/pose.hpp"
#include "odometry/datatypes/registration_result.hpp"
#include "odometry/datatypes/tracking_status.hpp"

namespace odometry {

/** @brief What Odometry::process() returns for every scan. Plain data. */
struct ScanResult {
  std::int64_t scan_id = 0;
  std::int64_t timestamp_ns = 0;
  TrackingStatus tracking = TrackingStatus::INITIALISING;  ///< state at the end of the call
  std::optional<Pose> pose;
  bool degraded = false;
  bool reset = false;
  std::optional<RegistrationResult> registration;          ///< empty when ICP did not run
  std::map<std::string, double> timings_ms;                ///< time spent in each stage
  std::optional<Keyframe> keyframe;                        ///< set when this scan made one
};

}  // namespace odometry
