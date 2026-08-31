#pragma once

#include <cerrno>
#include <cstdlib>
#include <limits>

namespace uav_delivery::ipc_interface {

inline int FastDdsDomainIdFromEnvironment(int fallback = 0) {
  const char* text = std::getenv("ROS_DOMAIN_ID");
  if (text == nullptr || text[0] == '\0') return fallback;
  errno = 0;
  char* end = nullptr;
  const long value = std::strtol(text, &end, 10);
  if (errno != 0 || end == text || *end != '\0' || value < 0 ||
      value > std::numeric_limits<int>::max()) {
    return fallback;
  }
  return static_cast<int>(value);
}

}  // namespace uav_delivery::ipc_interface
