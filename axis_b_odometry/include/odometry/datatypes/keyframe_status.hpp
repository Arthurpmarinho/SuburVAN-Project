#pragma once

#include <stdexcept>
#include <string>

namespace odometry {

/** @brief Worst status since the previous keyframe: RESET > DEGRADED > OK. */
enum class KeyframeStatus {
  OK,        ///< every scan since the previous keyframe was aligned well
  DEGRADED,  ///< at least one scan since the previous keyframe was degraded
  RESET,     ///< the local map was reset: do not trust the link to the previous keyframe
};

inline std::string to_string(KeyframeStatus s) {
  switch (s) {
    case KeyframeStatus::OK: return "OK";
    case KeyframeStatus::DEGRADED: return "DEGRADED";
    case KeyframeStatus::RESET: return "RESET";
  }
  throw std::invalid_argument("unknown KeyframeStatus");
}

/** @throws std::invalid_argument If `name` is not a KeyframeStatus. */
inline KeyframeStatus keyframe_status_from_string(const std::string& name) {
  if (name == "OK") return KeyframeStatus::OK;
  if (name == "DEGRADED") return KeyframeStatus::DEGRADED;
  if (name == "RESET") return KeyframeStatus::RESET;
  throw std::invalid_argument("unknown KeyframeStatus: " + name);
}

}  // namespace odometry
