#pragma once

#include <string>

namespace ipc_interface {

template <class Message>
class PublisherBase {
 public:
  virtual ~PublisherBase() = default;
  virtual bool Start(std::string* error) = 0;
  virtual bool Publish(const Message& message, std::string* error) = 0;
  virtual std::string topic_name() const = 0;
};

}  // namespace ipc_interface
