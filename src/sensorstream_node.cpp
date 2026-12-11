#include "sensorstream_driver/sensorstream_node.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include <camera_calibration_parsers/parse.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "publisher_worker.hpp"
#include "sensorstream_driver/banner.hpp"
#include "sensorstream_driver/transports.hpp"

namespace sensorstream {
namespace {

using CameraInfo = sensor_msgs::msg::CameraInfo;
using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;

template <typename T>
T setting(rclcpp::Node& node, const char* name, const T& value) {
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.read_only = true;
  return node.declare_parameter<T>(name, value, descriptor);
}

std::string text_setting(rclcpp::Node& node, const char* name, const char* value = "") {
  return setting(node, name, std::string(value));
}

int64_t positive(rclcpp::Node& node, const char* name, int64_t value, int64_t max) {
  const auto result = setting(node, name, value);
  if (result < 1 || result > max) {
    throw std::invalid_argument(std::string(name) + " must be in [1, " + std::to_string(max) + "]");
  }
  return result;
}

TransportConfig transport_config(rclcpp::Node& node) {
  TransportConfig config;
  config.wifi_enabled = setting(node, "wifi_enabled", true);
  config.usb_enabled = setting(node, "usb_enabled", usb_available());
  config.wifi_port = static_cast<uint16_t>(positive(node, "wifi_port", config.wifi_port, 65535));
  config.usb_port = static_cast<uint16_t>(positive(node, "usb_port", config.usb_port, 65535));
  config.wifi_bind_address = setting(node, "wifi_bind_address", config.wifi_bind_address);
  config.usb_udid = text_setting(node, "usb_udid");
  config.max_wifi_clients = static_cast<std::size_t>(positive(node, "max_wifi_clients", 4, 32));
  return config;
}

rclcpp::QoS image_qos() {
  return rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
}

template <typename T>
void metric(Status& status, const char* name, T value) {
  auto& item = status.values.emplace_back();
  item.key = name;
  item.value = std::to_string(value);
}

}  // namespace

struct SensorStreamNode::Driver {
  explicit Driver(SensorStreamNode& node)
      : node(node),
        config(transport_config(node)),
        camera(node, "color_image/compressed", image_qos(), text_setting(node, "camera_frame_id"),
               1, [this](const auto& data, const auto& msg) { publish_camera_info(data, msg); }),
        depth(node, "depth_image", rclcpp::QoS(10), text_setting(node, "depth_frame_id")),
        imu(node, "imu/data", rclcpp::QoS(10), text_setting(node, "imu_frame_id"),
            static_cast<std::size_t>(positive(node, "imu_queue_size", 64, 4096))),
        gps(node, "gps/fix", rclcpp::QoS(10), text_setting(node, "gps_frame_id")),
        cloud(node, "pointcloud", image_qos(), text_setting(node, "pointcloud_frame_id")) {
    const auto file = text_setting(node, "camera_calibration_file");
    if (!file.empty()) {
      std::string name;
      if (!camera_calibration_parsers::readCalibration(file, name, calibration) ||
          !calibration.width || !calibration.height || !std::isfinite(calibration.k[0]) ||
          !std::isfinite(calibration.k[4]) || calibration.k[0] <= 0 || calibration.k[4] <= 0) {
        throw std::invalid_argument("Cannot load camera calibration from " + file);
      }
      info_pub = node.create_publisher<CameraInfo>("camera_info", image_qos(), publisher_options());
    }

    const bool banner = setting(node, "show_banner", true);
    if (setting(node, "diagnostics_enabled", true)) {
      diagnostics = node.create_publisher<Diagnostics>("diagnostics", 10);
      timer = node.create_wall_timer(std::chrono::seconds(1), [this] { report(); });
    }
    TimestampMapper mapper(text_setting(node, "timestamp_mode", "device"),
                           setting(node, "timestamp_offset_ns", int64_t{0}));
    transports = std::make_unique<Transports>(
        config,
        [this, mapper](sensor::SensorMessage&& sample) mutable {
          return receive(std::move(sample), mapper);
        },
        node.get_logger());
    if (banner) print_banner(config);
  }

  bool receive(sensor::SensorMessage&& sample, TimestampMapper& mapper) {
    const auto now = node.now().nanoseconds();
    switch (sample.sensor_data_case()) {
      case sensor::SensorMessage::kCamera: {
        auto& data = *sample.mutable_camera();
        if (data.frame_id().empty()) data.set_frame_id("color_image");
        return camera.enqueue(std::move(data), mapper, now);
      }
      case sensor::SensorMessage::kDepth:
        return depth.enqueue(std::move(*sample.mutable_depth()), mapper, now);
      case sensor::SensorMessage::kImu:
        return imu.enqueue(std::move(*sample.mutable_imu()), mapper, now);
      case sensor::SensorMessage::kGps:
        return gps.enqueue(std::move(*sample.mutable_gps()), mapper, now);
      case sensor::SensorMessage::kPointcloud:
        return cloud.enqueue(std::move(*sample.mutable_pointcloud()), mapper, now);
      default:
        return false;
    }
  }

  void publish_camera_info(const sensor::CameraData& data,
                           const sensor_msgs::msg::CompressedImage& msg) {
    if (!info_pub) return;
    if (data.width() != calibration.width || data.height() != calibration.height) {
      RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 5000,
                           "Camera dimensions differ from calibration, skipping CameraInfo");
      return;
    }
    calibration.header = msg.header;
    info_pub->publish(calibration);
  }

  void report() {
    const auto now = Clock::now();
    const double elapsed = std::chrono::duration<double>(now - previous_report).count();
    previous_report = now;
    Diagnostics message;
    message.header.stamp = node.now();
    auto& transport = message.status.emplace_back();
    const auto& wifi = transports->wifi_stats();
    const auto& usb = transports->usb_stats();
    if (config.wifi_enabled) metric(transport, "wifi_clients", wifi.connected.load());
    if (config.usb_enabled) metric(transport, "usb_connected", usb.connected.load());
    const auto rejected = wifi.rejected + usb.rejected;
    const auto errors = wifi.errors + usb.errors;
    metric(transport, "rejected", rejected);
    metric(transport, "errors", errors);
    const bool connected = wifi.connected || usb.connected;
    transport.name = std::string(node.get_fully_qualified_name()) + ": transport";
    transport.level = connected ? Status::OK : Status::WARN;
    transport.message = connected ? "Connected" : "Waiting for a connection";
    if (wifi.failed || usb.failed) {
      transport.level = Status::ERROR;
      transport.message = wifi.failed ? "WiFi listener stopped" : "USB client stopped";
    } else if (errors + rejected != previous_transport_errors) {
      transport.level = Status::WARN;
      transport.message = "Transport errors or rejected input in the last interval";
    }
    previous_transport_errors = errors + rejected;

    std::size_t i = 0;
    auto add = [&](const char* name, const auto& worker) {
      const auto& stats = worker.stats();
      const auto queue = worker.queue_status();
      auto& status = message.status.emplace_back();
      status.name = std::string(node.get_fully_qualified_name()) + ": " + name;
      const auto published = stats.published.load();
      const auto lost = stats.dropped + stats.invalid + stats.errors;
      const bool warning = lost != previous_lost[i];
      status.level = warning ? Status::WARN : Status::OK;
      status.message = warning ? "Samples lost in the last interval" : "OK";
      metric(status, "received", stats.received.load());
      metric(status, "published", published);
      metric(status, "published_hz",
             static_cast<double>(published - previous_published[i]) / elapsed);
      metric(status, "dropped", stats.dropped.load());
      metric(status, "invalid", stats.invalid.load());
      metric(status, "errors", stats.errors.load());
      metric(status, "queue_pending", queue.pending);
      metric(status, "oldest_pending_us", queue.oldest_age.count());
      metric(status, "last_enqueue_to_publish_us", stats.latency_us.load());
      previous_published[i] = published;
      previous_lost[i++] = lost;
    };
    add("camera", camera);
    add("depth", depth);
    add("imu", imu);
    add("gps", gps);
    add("pointcloud", cloud);
    diagnostics->publish(message);
  }

  SensorStreamNode& node;
  const TransportConfig config;
  CameraInfo calibration;
  rclcpp::Publisher<CameraInfo>::SharedPtr info_pub;
  PublisherWorker<sensor::CameraData, sensor_msgs::msg::CompressedImage> camera;
  PublisherWorker<sensor::DepthImage, sensor_msgs::msg::Image> depth;
  PublisherWorker<sensor::IMUData, sensor_msgs::msg::Imu> imu;
  PublisherWorker<sensor::NavSatFix, sensor_msgs::msg::NavSatFix> gps;
  PublisherWorker<sensor::PointCloud2, sensor_msgs::msg::PointCloud2> cloud;
  Clock::time_point previous_report{Clock::now()};
  uint64_t previous_transport_errors{0};
  std::array<uint64_t, 5> previous_published{}, previous_lost{};
  rclcpp::Publisher<Diagnostics>::SharedPtr diagnostics;
  // Destruction order matters. Stop callbacks before the publishers they use.
  std::unique_ptr<Transports> transports;
  rclcpp::TimerBase::SharedPtr timer;
};

SensorStreamNode::SensorStreamNode(const rclcpp::NodeOptions& options)
    : Node("sensorstream_driver", options),
      driver_(std::make_unique<Driver>(*this)) {}

SensorStreamNode::~SensorStreamNode() = default;

}  // namespace sensorstream

RCLCPP_COMPONENTS_REGISTER_NODE(sensorstream::SensorStreamNode)
