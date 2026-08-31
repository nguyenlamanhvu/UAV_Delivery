#include "ipc_interface/fastdds/quadrotor_state_subscriber.h"

#include <memory>
#include <utility>

namespace ipc_interface {

std::unique_ptr<QuadrotorStateSubscriber> MakeQuadrotorStateSubscriber(
    FastDdsQosConfig config,
    QuadrotorStateSubscriber::Callback callback) {
  return std::make_unique<QuadrotorStateSubscriber>(
      std::move(config), std::move(callback));
}

}  // namespace ipc_interface
