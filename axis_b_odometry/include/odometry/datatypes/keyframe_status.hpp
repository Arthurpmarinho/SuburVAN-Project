#pragma once

#include <stdexcept>
#include <string>

namespace odometry {

// Status of the link from the previous keyframe to this one (worst status since then:
// RESET > DEGRADED > OK). Values are internal to Axis B.
enum class KeyframeStatus {
  OK,        // every scan since the previous keyframe was aligned well
  DEGRADED,  // at least one scan since the previous keyframe was degraded
  RESET,     // the local map was reset since the previous keyframe: do not trust the link
};

inline std::string to_string(KeyframeStatus s) {
  switch (s) {
    case KeyframeStatus::OK: return "OK";
    case KeyframeStatus::DEGRADED: return "DEGRADED";
    case KeyframeStatus::RESET: return "RESET";
  }
  throw std::invalid_argument("unknown KeyframeStatus");
}

// Throws std::invalid_argument for an unknown name.
inline KeyframeStatus keyframe_status_from_string(const std::string& name) {
  if (name == "OK") return KeyframeStatus::OK;
  if (name == "DEGRADED") return KeyframeStatus::DEGRADED;
  if (name == "RESET") return KeyframeStatus::RESET;
  throw std::invalid_argument("unknown KeyframeStatus: " + name);
}

}  // namespace odometry
