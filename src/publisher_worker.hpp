#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include <rclcpp/rclcpp.hpp>

#include "sensorstream_driver/bounded_queue.hpp"
#include "sensorstream_driver/messages.hpp"

namespace sensorstream {

struct PublicationStats {
  std::atomic<uint64_t> received{0};
  std::atomic<uint64_t> published{0};
  std::atomic<uint64_t> dropped{0};
  std::atomic<uint64_t> invalid{0};
  std::atomic<uint64_t> errors{0};
  std::atomic<int64_t> latency_us{0};
};

inline rclcpp::PublisherOptions publisher_options() {
  rclcpp::PublisherOptions options;
  options.qos_overriding_options = rclcpp::QosOverridingOptions::with_default_policies();
  return options;
}

// Keep conversion and DDS backpressure off the transport threads. Move the
// protobuf into the queue and copy its bytes only once, if it gets published.
template <typename Wire, typename Ros>
class PublisherWorker {
public:
  using OnPublish = std::function<void(const Wire&, const Ros&)>;

  PublisherWorker(rclcpp::Node& node, const char* topic, const rclcpp::QoS& qos,
                  std::string frame_id, std::size_t capacity = 1, OnPublish on_publish = {})
      : logger_(node.get_logger()),
        publisher_(node.create_publisher<Ros>(topic, qos, publisher_options())),
        frame_id_(std::move(frame_id)),
        on_publish_(std::move(on_publish)),
        queue_(capacity),
        thread_([this] { run(); }) {}

  ~PublisherWorker() {
    queue_.close();
    thread_.join();
  }

  bool enqueue(Wire&& data, TimestampMapper& mapper, int64_t receipt_ns) {
    ++stats_.received;
    if (!valid(data)) {
      ++stats_.invalid;
      return false;
    }
    auto stamp = mapper.map(data.timestamp(), receipt_ns);
    if (!stamp) {
      ++stats_.invalid;
      return false;
    }
    if (!queue_.push({std::move(data), *stamp})) ++stats_.dropped;
    return true;
  }

  const PublicationStats& stats() const { return stats_; }
  QueueStatus queue_status() const { return queue_.status(); }

private:
  using Clock = std::chrono::steady_clock;
  struct Sample {
    Wire data;
    builtin_interfaces::msg::Time stamp;
  };

  void run() {
    while (auto entry = queue_.pop()) {
      try {
        const auto& sample = entry->value;
        auto msg = std::make_unique<Ros>();
        msg->header.stamp = sample.stamp;
        msg->header.frame_id = frame_id_.empty() ? sample.data.frame_id() : frame_id_;
        convert(sample.data, *msg);
        if (on_publish_) on_publish_(sample.data, *msg);
        publisher_->publish(std::move(msg));
        ++stats_.published;
        stats_.latency_us =
            std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - entry->arrival)
                .count();
      } catch (const std::exception& e) {
        ++stats_.errors;
        RCLCPP_ERROR(logger_, "Cannot publish %s: %s", publisher_->get_topic_name(), e.what());
      }
    }
  }

  PublicationStats stats_;
  rclcpp::Logger logger_;
  typename rclcpp::Publisher<Ros>::SharedPtr publisher_;
  const std::string frame_id_;
  const OnPublish on_publish_;
  BoundedQueue<Sample> queue_;
  std::thread thread_;
};

}  // namespace sensorstream
