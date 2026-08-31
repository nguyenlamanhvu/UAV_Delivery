#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>

#include <fastcdr/Cdr.h>
#include <fastcdr/FastBuffer.h>
#include <fastdds/dds/topic/TopicDataType.hpp>

namespace ipc_interface {

// Specialize this trait for each ROS 2 message used with Fast DDS.
template <class Message>
struct Ros2TypeSupport;

template <class Message>
class Ros2TopicDataType final : public eprosima::fastdds::dds::TopicDataType {
 public:
  Ros2TopicDataType() {
    setName(Ros2TypeSupport<Message>::kTypeName);
    bool full_bounded = false;
    bool is_plain = false;
    m_typeSize = static_cast<uint32_t>(
        Ros2TypeSupport<Message>::GetMaxSerializedSize(full_bounded, is_plain) + 4);
    m_isGetKeyDefined = false;
  }

  bool serialize(
      void* data,
      eprosima::fastrtps::rtps::SerializedPayload_t* payload) override {
    eprosima::fastcdr::FastBuffer buffer(
        reinterpret_cast<char*>(payload->data), payload->max_size);
    eprosima::fastcdr::Cdr cdr(
        buffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN,
        eprosima::fastcdr::CdrVersion::XCDRv1);
    payload->encapsulation =
        cdr.endianness() == eprosima::fastcdr::Cdr::BIG_ENDIANNESS
            ? CDR_BE
            : CDR_LE;
    cdr.serialize_encapsulation();
    if (!Ros2TypeSupport<Message>::Serialize(
            *static_cast<const Message*>(data), cdr)) {
      return false;
    }
    payload->length =
        static_cast<uint32_t>(cdr.get_serialized_data_length());
    return true;
  }

  bool deserialize(
      eprosima::fastrtps::rtps::SerializedPayload_t* payload,
      void* data) override {
    eprosima::fastcdr::FastBuffer buffer(
        reinterpret_cast<char*>(payload->data), payload->length);
    eprosima::fastcdr::Cdr cdr(
        buffer, eprosima::fastcdr::Cdr::DEFAULT_ENDIAN,
        eprosima::fastcdr::CdrVersion::XCDRv1);
    cdr.read_encapsulation();
    return Ros2TypeSupport<Message>::Deserialize(
        cdr, static_cast<Message*>(data));
  }

  std::function<uint32_t()> getSerializedSizeProvider(void* data) override {
    const auto* message = static_cast<const Message*>(data);
    return [message]() {
      return static_cast<uint32_t>(
          Ros2TypeSupport<Message>::GetSerializedSize(*message) + 4);
    };
  }

  void* createData() override { return new Message(); }
  void deleteData(void* data) override { delete static_cast<Message*>(data); }
  bool getKey(void*, eprosima::fastrtps::rtps::InstanceHandle_t*, bool) override {
    return false;
  }
};

}  // namespace ipc_interface
