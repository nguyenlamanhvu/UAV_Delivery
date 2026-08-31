#pragma once

#include <functional>
#include <memory>
#include <string>

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/DataReaderListener.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/Topic.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include "ipc_interface/fastdds/domain_id.h"
#include "ipc_interface/fastdds/qos_config.h"
#include "ipc_interface/fastdds/ros2_topic.h"
#include "ipc_interface/fastdds/ros2_topic_data_type.h"
#include "ipc_interface/fastdds/subscriber_base.h"

namespace ipc_interface {

template <class Message>
class FastDdsSubscriber final : public SubscriberBase<Message> {
 public:
  using Callback = typename SubscriberBase<Message>::Callback;
  FastDdsSubscriber(FastDdsQosConfig config, Callback callback)
      : config_(std::move(config)), callback_(std::move(callback)) {}
  ~FastDdsSubscriber() final {
    if (participant_ != nullptr) {
      if (reader_ != nullptr) subscriber_->delete_datareader(reader_);
      if (topic_ != nullptr) participant_->delete_topic(topic_);
      if (subscriber_ != nullptr) participant_->delete_subscriber(subscriber_);
      eprosima::fastdds::dds::DomainParticipantFactory::get_instance()->delete_participant(participant_);
    }
  }
  bool Start(std::string* error) final {
    using namespace eprosima::fastdds::dds;
    DomainParticipantQos participant_qos = PARTICIPANT_QOS_DEFAULT;
    participant_qos.name("uav_delivery_ipc_interface_subscriber");
    participant_ = DomainParticipantFactory::get_instance()->create_participant(uav_delivery::ipc_interface::FastDdsDomainIdFromEnvironment(), participant_qos);
    if (participant_ == nullptr) {
      *error = "Failed to create FastDDS participant";
      return false;
    }
    type_ = eprosima::fastdds::dds::TypeSupport(new Ros2TopicDataType<Message>());
    if (type_.register_type(participant_) != ReturnCode_t::RETCODE_OK) {
      *error = "Failed to register FastDDS message type";
      return false;
    }
    subscriber_ = participant_->create_subscriber(SUBSCRIBER_QOS_DEFAULT, nullptr);
    if (subscriber_ == nullptr) {
      *error = "Failed to create FastDDS subscriber";
      return false;
    }
    topic_ = participant_->create_topic(ToFastDdsTopic(config_.topic), type_.get_type_name(), TOPIC_QOS_DEFAULT);
    if (topic_ == nullptr) {
      *error = "Failed to create FastDDS topic " + ToFastDdsTopic(config_.topic);
      return false;
    }
    DataReaderQos reader_qos = DATAREADER_QOS_DEFAULT;
    reader_qos.history().depth = static_cast<int32_t>(config_.history_depth);
    reader_qos.reliability().kind = config_.reliability;
    reader_qos.durability().kind = config_.durability;
    reader_ = subscriber_->create_datareader(topic_, reader_qos, &listener_);
    if (reader_ == nullptr) {
      *error = "Failed to create FastDDS data reader";
      return false;
    }
    return true;
  }
  std::string topic_name() const final { return config_.topic; }
 private:
  class Listener final : public eprosima::fastdds::dds::DataReaderListener {
   public:
    explicit Listener(Callback callback) : callback_(std::move(callback)) {}
    void on_data_available(eprosima::fastdds::dds::DataReader* reader) final {
      if (reader == nullptr) return;
      Message message;
      eprosima::fastdds::dds::SampleInfo info;
      if (reader->take_next_sample(&message, &info) == eprosima::fastrtps::types::ReturnCode_t::RETCODE_OK && info.valid_data) callback_(message);
    }
   private:
    Callback callback_;
  };
  FastDdsQosConfig config_;
  Callback callback_;
  Listener listener_{callback_};
  eprosima::fastdds::dds::DomainParticipant* participant_{nullptr};
  eprosima::fastdds::dds::Subscriber* subscriber_{nullptr};
  eprosima::fastdds::dds::Topic* topic_{nullptr};
  eprosima::fastdds::dds::DataReader* reader_{nullptr};
  eprosima::fastdds::dds::TypeSupport type_{nullptr};
};

}  // namespace ipc_interface
