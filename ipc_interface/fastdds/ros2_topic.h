#pragma once

#include <string>

namespace ipc_interface {

inline std::string ToFastDdsTopic(const std::string& topic) {
  if (topic.rfind("rt/", 0) == 0) return topic;
  if (!topic.empty() && topic.front() == '/') return "rt" + topic;
  return "rt/" + topic;
}

inline std::string FromFastDdsTopic(const std::string& topic) {
  if (topic.rfind("rt/", 0) == 0) return "/" + topic.substr(3);
  return topic;
}

}  // namespace ipc_interface
