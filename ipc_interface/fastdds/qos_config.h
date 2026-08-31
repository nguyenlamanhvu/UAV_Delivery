#pragma once

#include <cstddef>
#include <string>

#include <fastdds/dds/core/policy/QosPolicies.hpp>

namespace ipc_interface {

struct FastDdsQosConfig {
  std::string topic = "/quadrotor_state";
  size_t history_depth = 1;
  eprosima::fastdds::dds::ReliabilityQosPolicyKind reliability =
      eprosima::fastdds::dds::BEST_EFFORT_RELIABILITY_QOS;
  eprosima::fastdds::dds::DurabilityQosPolicyKind durability =
      eprosima::fastdds::dds::VOLATILE_DURABILITY_QOS;
};

}  // namespace ipc_interface
