#pragma once

#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include <rclcpp/logger.hpp>

#include "sensorstream_driver/protocol_handler.hpp"

namespace sensorstream {

bool usb_available();

struct TransportConfig {
  bool wifi_enabled{true};
  bool usb_enabled{usb_available()};
  uint16_t wifi_port{5678};
  uint16_t usb_port{2345};
  std::string wifi_bind_address{"0.0.0.0"};
  std::string usb_udid;
  std::size_t max_wifi_clients{4};
};

// Opens the listener synchronously. A successful constructor owns all receive
// threads and guarantees that no handlers run after destruction.
class Transports {
public:
  Transports(TransportConfig config, MessageHandler handler, rclcpp::Logger logger);
  ~Transports();

  const TransportStats& wifi_stats() const { return wifi_stats_; }
  const TransportStats& usb_stats() const { return usb_stats_; }

private:
  void stop();
  void wifi_loop(int listener);
  void usb_loop();
  void wait_retry(std::chrono::seconds delay);

  const TransportConfig config_;
  const MessageHandler handler_;
  const rclcpp::Logger logger_;
  TransportStats wifi_stats_, usb_stats_;
  std::atomic<bool> stopping_{false};
  std::mutex mutex_;
  std::condition_variable retry_;
  std::thread wifi_, usb_;
};

}  // namespace sensorstream
