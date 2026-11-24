#pragma once

#include <stdexcept>
#include <string>

namespace odometry {

/** @brief Phase of the odometry. */
enum class TrackingStatus {
  INITIALISING,  ///< waiting for the vehicle to be still, no map yet
  FIRST_SCAN,    ///< ready to seed the local map with the next good scan
  TRACKING,      ///< every scan is aligned with ICP
  LOST,          ///< too many bad scans in a row; the map will be reset
};

inline std::string to_string(TrackingStatus s) {
  switch (s) {
    case TrackingStatus::INITIALISING: return "INITIALISING";
    case TrackingStatus::FIRST_SCAN: return "FIRST_SCAN";
    case TrackingStatus::TRACKING: return "TRACKING";
    case TrackingStatus::LOST: return "LOST";
  }
  throw std::invalid_argument("unknown TrackingStatus");
}

/** @throws std::invalid_argument If `name` is not a TrackingStatus. */
inline TrackingStatus tracking_status_from_string(const std::string& name) {
  if (name == "INITIALISING") return TrackingStatus::INITIALISING;
  if (name == "FIRST_SCAN") return TrackingStatus::FIRST_SCAN;
  if (name == "TRACKING") return TrackingStatus::TRACKING;
  if (name == "LOST") return TrackingStatus::LOST;
  throw std::invalid_argument("unknown TrackingStatus: " + name);
}

}  // namespace odometry
