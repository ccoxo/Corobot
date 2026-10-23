#include "ProbePubSubTypes.hpp"

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/publisher/Publisher.hpp>
#include <fastdds/dds/publisher/DataWriter.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>

#include <chrono>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

namespace fd = eprosima::fastdds::dds;
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

// 以固定截止时间验证单次跨语言往返；例如正常回包时返回 0，超时抛出运行时异常。
int run()
{
    const auto cleanup = [](fd::DomainParticipant* participant) {
        participant->delete_contained_entities();
        fd::DomainParticipantFactory::get_instance()->delete_participant(participant);
    };
    std::unique_ptr<fd::DomainParticipant, decltype(cleanup)> participant(
        fd::DomainParticipantFactory::get_instance()->create_participant(
            77, fd::PARTICIPANT_QOS_DEFAULT), cleanup);
    if (!participant) {
        throw std::runtime_error("Cannot create DDS participant");
    }
    fd::TypeSupport type(new ProbePubSubType());
    if (type.register_type(participant.get()) != fd::RETCODE_OK) {
        throw std::runtime_error("Cannot register Probe type");
    }
    auto* request_topic = participant->create_topic(
        "corobot/smoke/request", type.get_type_name(), fd::TOPIC_QOS_DEFAULT);
    auto* reply_topic = participant->create_topic(
        "corobot/smoke/reply", type.get_type_name(), fd::TOPIC_QOS_DEFAULT);
    auto* publisher = participant->create_publisher(fd::PUBLISHER_QOS_DEFAULT);
    auto* subscriber = participant->create_subscriber(fd::SUBSCRIBER_QOS_DEFAULT);
    if (!request_topic || !reply_topic || !publisher || !subscriber) {
        throw std::runtime_error("Cannot create DDS entities");
    }
    fd::DataWriterQos writer_qos;
    writer_qos.reliability().kind = fd::RELIABLE_RELIABILITY_QOS;
    writer_qos.reliability().max_blocking_time = {0, 200000000};
    writer_qos.data_sharing().off();
    fd::DataReaderQos reader_qos;
    reader_qos.reliability().kind = fd::RELIABLE_RELIABILITY_QOS;
    reader_qos.data_sharing().off();
    auto* writer = publisher->create_datawriter(request_topic, writer_qos);
    auto* reader = subscriber->create_datareader(reply_topic, reader_qos);
    if (!writer || !reader) {
        throw std::runtime_error("Cannot create DDS endpoints");
    }

    // 15 秒只为首次进程启动与 DDS 发现预留预算，不作为正式协议默认超时。
    const auto deadline = Clock::now() + 15s;
    while (true) {
        fd::PublicationMatchedStatus published;
        fd::SubscriptionMatchedStatus subscribed;
        writer->get_publication_matched_status(published);
        reader->get_subscription_matched_status(subscribed);
        if (published.current_count > 0 && subscribed.current_count > 0) {
            break;
        }
        if (Clock::now() >= deadline) {
            throw std::runtime_error("DDS discovery timed out");
        }
        std::this_thread::sleep_for(10ms);
    }
    Probe request;
    request.request_id(41);
    request.value(1.25);
    request.message("cpp");
    if (writer->write(&request) != fd::RETCODE_OK) {
        throw std::runtime_error("DDS write failed");
    }
    while (Clock::now() < deadline) {
        Probe reply;
        fd::SampleInfo info;
        if (reader->take_next_sample(&reply, &info) == fd::RETCODE_OK && info.valid_data) {
            if (reply.request_id() != 42 || reply.value() != 2.5 ||
                std::string(reply.message().c_str()) != "python") {
                throw std::runtime_error("Python reply did not preserve expected values");
            }
            std::cout << "C++ -> Python -> C++: 41/1.25/cpp -> 42/2.5/python\n";
            return 0;
        }
        std::this_thread::sleep_for(10ms);
    }
    throw std::runtime_error("Python reply timed out");
}

/// 执行跨语言冒烟实验，失败时输出原因并返回非零退出码。
int main()
{
    try {
        return run();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
