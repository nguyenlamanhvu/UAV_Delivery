#pragma once

#include <cstddef>

#include <quadrotor_msgs/msg/detail/quadrotor_state__rosidl_typesupport_fastrtps_cpp.hpp>
#include <quadrotor_msgs/msg/quadrotor_state.hpp>

#include "ipc_interface/fastdds/ros2_topic_data_type.h"

namespace ipc_interface {

template <>
struct Ros2TypeSupport<quadrotor_msgs::msg::QuadrotorState> {
  using Message = quadrotor_msgs::msg::QuadrotorState;

  static constexpr const char* kTypeName =
      "quadrotor_msgs::msg::dds_::QuadrotorState_";

  static bool Serialize(const Message& message, eprosima::fastcdr::Cdr& cdr) {
    return quadrotor_msgs::msg::typesupport_fastrtps_cpp::cdr_serialize(
        message, cdr);
  }

  static bool Deserialize(eprosima::fastcdr::Cdr& cdr, Message* message) {
    return quadrotor_msgs::msg::typesupport_fastrtps_cpp::cdr_deserialize(
        cdr, *message);
  }

  static size_t GetSerializedSize(const Message& message) {
    return quadrotor_msgs::msg::typesupport_fastrtps_cpp::get_serialized_size(
        message, 0);
  }

  static size_t GetMaxSerializedSize(bool& full_bounded, bool& is_plain) {
    return quadrotor_msgs::msg::typesupport_fastrtps_cpp::
        max_serialized_size_QuadrotorState(full_bounded, is_plain, 0);
  }
};

}  // namespace ipc_interface
