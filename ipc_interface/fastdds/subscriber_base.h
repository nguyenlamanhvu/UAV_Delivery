#pragma once

#include <functional>
#include <string>

namespace ipc_interface {

template <class Message>
class SubscriberBase {
 public:
  using Callback = std::function<void(const Message&)>;
  virtual ~SubscriberBase() = default;
  virtual bool Start(std::string* error) = 0;
  virtual std::string topic_name() const = 0;
};

}  // namespace ipc_interface
