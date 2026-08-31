#pragma once

#include <memory>
#include <string>

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include "ipc_interface/fastdds/domain_id.h"
#include "ipc_interface/fastdds/publisher_base.h"
#include "ipc_interface/fastdds/qos_config.h"
#include "ipc_interface/fastdds/ros2_topic.h"

namespace ipc_interface {

template <class Message, class PubSubType>
class FastDdsPublisher final : public PublisherBase<Message> {
 public:
  explicit FastDdsPublisher(FastDdsQosConfig config) : config_(std::move(config)) {}
  ~FastDdsPublisher() final {
    if (participant_ != nullptr) {
      if (writer_ != nullptr) publisher_->delete_datawriter(writer_);
      if (topic_ != nullptr) participant_->delete_topic(topic_);
      if (publisher_ != nullptr) participant_->delete_publisher(publisher_);
      eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->delete_participant(participant_);
    }
  }
  bool Start(std::string* error) final {
    using namespace eprosima::fastdds::dds;
    DomainParticipantQos participant_qos = PARTICIPANT_QOS_DEFAULT;
    participant_qos.name("uav_delivery_ipc_interface_publisher");
    participant_ = DomainParticipantFactory::get_instance()->create_participant(uav_delivery::ipc_interface::FastDdsDomainIdFromEnvironment(), participant_qos);
    if (participant_ == nullptr) {
      *error = "Failed to create FastDDS participant";
      return false;
    }
    type_ = eprosima::fastdds::dds::TypeSupport(new PubSubType());
    if (type_.register_type(participant_) != ReturnCode_t::RETCODE_OK) {
      *error = "Failed to register FastDDS message type";
      return false;
    }
    publisher_ = participant_->create_publisher(PUBLISHER_QOS_DEFAULT, nullptr);
    if (publisher_ == nullptr) {
      *error = "Failed to create FastDDS publisher";
      return false;
    }
    topic_ = participant_->create_topic(ToFastDdsTopic(config_.topic), type_.get_type_name(), TOPIC_QOS_DEFAULT);
    if (topic_ == nullptr) {
      *error = "Failed to create FastDDS topic " + ToFastDdsTopic(config_.topic);
      return false;
    }
    DataWriterQos writer_qos = DATAWRITER_QOS_DEFAULT;
    writer_qos.history().depth = static_cast<int32_t>(config_.history_depth);
    writer_qos.reliability().kind = config_.reliability;
    writer_qos.durability().kind = config_.durability;
    writer_ = publisher_->create_datawriter(topic_, writer_qos, nullptr);
    if (writer_ == nullptr) {
      *error = "Failed to create FastDDS data writer";
      return false;
    }
    return true;
  }
  bool Publish(const Message& message, std::string* error) final {
    if (writer_ == nullptr) {
      *error = "FastDDS publisher was not started";
      return false;
    }
    if (writer_->write(const_cast<Message*>(&message)) != eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK) {
      *error = "FastDDS write failed";
      return false;
    }
    return true;
  }
  std::string topic_name() const final { return config_.topic; }
 private:
  FastDdsQosConfig config_;
  eprosima::fastdds::dds::DomainParticipant* participant_{nullptr};
  eprosima::fastdds::dds::Publisher* publisher_{nullptr};
  eprosima::fastdds::dds::Topic* topic_{nullptr};
  eprosima::fastdds::dds::DataWriter* writer_{nullptr};
  eprosima::fastdds::dds::TypeSupport type_{nullptr};
};

}  // namespace ipc_interface
