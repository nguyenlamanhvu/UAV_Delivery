#pragma once

#include <memory>

#include "ipc_interface/fastdds/quadrotor_state_type_support.h"
#include "ipc_interface/fastdds/ros2_subscriber.h"

namespace ipc_interface {

using QuadrotorStateSubscriber =
    FastDdsSubscriber<quadrotor_msgs::msg::QuadrotorState>;

std::unique_ptr<QuadrotorStateSubscriber> MakeQuadrotorStateSubscriber(
    FastDdsQosConfig config,
    QuadrotorStateSubscriber::Callback callback);

}  // namespace ipc_interface
