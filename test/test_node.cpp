#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "frames.hpp"
#include "publisher_worker.hpp"
#include "sensorstream_driver/sensorstream_node.hpp"

namespace sensorstream::test {
using namespace std::chrono_literals;

struct TcpSocket {
  int fd{socket(AF_INET, SOCK_STREAM, 0)};
  ~TcpSocket() {
    if (fd >= 0) close(fd);
  }
};

class NodeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override {
    TcpSocket temporary;
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ASSERT_EQ(bind(temporary.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0);
    socklen_t len = sizeof(address);
    ASSERT_EQ(getsockname(temporary.fd, reinterpret_cast<sockaddr*>(&address), &len), 0);
    options.use_intra_process_comms(true);
    options.append_parameter_override("wifi_port", int64_t{ntohs(address.sin_port)});
    options.append_parameter_override("wifi_bind_address", "127.0.0.1");
    options.append_parameter_override("usb_enabled", false);
    options.append_parameter_override("show_banner", false);
  }

  void connect_client(const TcpSocket& client) {
    ASSERT_EQ(connect(client.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)), 0)
        << std::strerror(errno);
  }

  sockaddr_in address{};
  rclcpp::NodeOptions options;
};

TEST_F(NodeTest, RefusesBadParametersAndReportsBusyPort) {
  for (const int64_t port : {-1, 0, 65536}) {
    auto invalid = options;
    invalid.append_parameter_override("usb_port", port);
    EXPECT_THROW(std::make_shared<SensorStreamNode>(invalid), std::invalid_argument);
  }
  auto driver = std::make_shared<SensorStreamNode>(options);
  EXPECT_FALSE(driver->set_parameter(rclcpp::Parameter("wifi_port", 7000)).successful);
  auto conflicting = options;
  conflicting.arguments({"--ros-args", "-r", "__node:=other_phone"});
  EXPECT_THROW(std::make_shared<SensorStreamNode>(conflicting), std::system_error);
  driver.reset();
  EXPECT_NO_THROW(std::make_shared<SensorStreamNode>(options));
}

TEST_F(NodeTest, EnforcesClientLimitAndReusesSlotAfterDisconnect) {
  options.append_parameter_override("max_wifi_clients", 1);
  auto driver = std::make_shared<SensorStreamNode>(options);
  TcpSocket first, second;
  ASSERT_NO_FATAL_FAILURE(connect_client(first));
  ASSERT_NO_FATAL_FAILURE(connect_client(second));
  pollfd rejected{second.fd, POLLIN, 0};
  ASSERT_EQ(poll(&rejected, 1, 2000), 1);
  char byte;
  EXPECT_EQ(recv(second.fd, &byte, 1, MSG_DONTWAIT), 0);
  EXPECT_EQ(recv(first.fd, &byte, 1, MSG_DONTWAIT), -1);
  EXPECT_EQ(errno, EAGAIN);
  ASSERT_EQ(shutdown(first.fd, SHUT_WR), 0);
  pollfd closed{first.fd, POLLIN, 0};
  ASSERT_EQ(poll(&closed, 1, 2000), 1);
  TcpSocket next;
  ASSERT_NO_FATAL_FAILURE(connect_client(next));
  pollfd active{next.fd, POLLIN, 0};
  EXPECT_EQ(poll(&active, 1, 150), 0);
}

TEST_F(NodeTest, SlowPublisherCountsOverflowAndRejectsBadSamplesBeforeQueueing) {
  rclcpp::Node node("slow_publisher");
  TimestampMapper mapper("device", 0);
  std::promise<void> started, resume;
  auto ready = started.get_future();
  auto wait = resume.get_future();
  std::vector<uint32_t> stamps;
  {
    // Pause the first publication so the test can fill the queue deterministically.
    PublisherWorker<sensor::IMUData, sensor_msgs::msg::Imu> worker(
        node, "test_imu", rclcpp::QoS(10), "", 2, [&](const auto&, const auto& msg) {
          stamps.push_back(msg.header.stamp.nanosec);
          if (stamps.size() == 1) {
            started.set_value();
            wait.wait_for(3s);
          }
        });
    auto enqueue = [&](uint64_t timestamp) {
      sensor::IMUData sample;
      sample.set_timestamp(timestamp);
      return worker.enqueue(std::move(sample), mapper, 0);
    };
    ASSERT_TRUE(enqueue(1));
    ASSERT_EQ(ready.wait_for(2s), std::future_status::ready);
    EXPECT_TRUE(enqueue(2));
    EXPECT_TRUE(enqueue(3));
    EXPECT_TRUE(enqueue(4));
    EXPECT_FALSE(enqueue(0));
    std::this_thread::sleep_for(1ms);
    const auto backlog = worker.queue_status();
    EXPECT_EQ(backlog.pending, 2u);
    EXPECT_GE(backlog.oldest_age, 1ms);
    EXPECT_EQ(worker.stats().dropped.load(), 1u);
    EXPECT_EQ(worker.stats().invalid.load(), 1u);
    resume.set_value();
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (worker.stats().published < 3 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_EQ(worker.stats().published.load(), 3u);
    EXPECT_EQ(worker.queue_status().pending, 0u);
  }
  EXPECT_EQ(stamps, (std::vector<uint32_t>{1, 3, 4}));
}

TEST_F(NodeTest, DeliversImuBurstAndCalibratedCameraWithDiagnostics) {
  using Imu = sensor_msgs::msg::Imu;
  using Image = sensor_msgs::msg::CompressedImage;
  using Info = sensor_msgs::msg::CameraInfo;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  options.append_parameter_override("imu_frame_id", "custom_imu");
  options.append_parameter_override("timestamp_offset_ns", int64_t{20});
  options.append_parameter_override("camera_calibration_file", TEST_CALIBRATION);
  options.append_parameter_override("qos_overrides./imu/data.publisher.depth", int64_t{64});
  auto driver = std::make_shared<SensorStreamNode>(options);
  auto observer = std::make_shared<rclcpp::Node>(
      "driver_test", rclcpp::NodeOptions().use_intra_process_comms(true));
  EXPECT_EQ(driver->get_parameter("qos_overrides./imu/data.publisher.depth").as_int(), 64);
  std::vector<Imu::ConstSharedPtr> samples;
  Image::ConstSharedPtr image;
  Info::ConstSharedPtr info;
  Diagnostics::ConstSharedPtr diagnostics;
  auto imu_sub = observer->create_subscription<Imu>(
      "imu/data", 64, [&](Imu::ConstSharedPtr msg) { samples.push_back(msg); });
  auto camera_sub =
      observer->create_subscription<Image>("color_image/compressed", rclcpp::SensorDataQoS(),
                                           [&](Image::ConstSharedPtr msg) { image = msg; });
  auto info_sub = observer->create_subscription<Info>(
      "camera_info", rclcpp::SensorDataQoS(), [&](Info::ConstSharedPtr msg) { info = msg; });
  auto diag_sub = observer->create_subscription<Diagnostics>(
      "diagnostics", 10, [&](Diagnostics::ConstSharedPtr msg) { diagnostics = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(driver);
  executor.add_node(observer);

  TcpSocket client;
  ASSERT_NO_FATAL_FAILURE(connect_client(client));
  std::string burst;
  for (uint32_t i = 0; i < 40; ++i) burst += wifi(i, 0, true, imu(100 + i));
  sensor::SensorMessage photo;
  auto* camera = photo.mutable_camera();
  camera->set_timestamp(300);
  camera->set_width(2);
  camera->set_height(2);
  camera->set_frame_id("original_camera");
  camera->set_image_data("\xff\xd8\xff\xd9");
  burst += wifi(41, 0, true, photo.SerializeAsString());
  burst += wifi(42, 0, true, imu(0));
  ASSERT_EQ(send(client.fd, burst.data(), burst.size(), 0), static_cast<ssize_t>(burst.size()));

  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while ((!info || !image || !diagnostics || samples.size() < 40) &&
         std::chrono::steady_clock::now() < deadline) {
    executor.spin_some();
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(samples.size(), 40u);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    EXPECT_EQ(samples[i]->header.stamp.nanosec, 120u + i);
    EXPECT_EQ(samples[i]->header.frame_id, "custom_imu");
    EXPECT_EQ(samples[i]->orientation_covariance[0], -1);
  }
  ASSERT_TRUE(image);
  ASSERT_TRUE(info);
  EXPECT_EQ(info->header, image->header);
  EXPECT_EQ(image->header.frame_id, "original_camera");
  EXPECT_EQ(info->header.stamp.nanosec, 320u);
  EXPECT_EQ(info->k[0], 20.);
  ASSERT_TRUE(diagnostics);
  bool saw_invalid = false;
  for (const auto& status : diagnostics->status) {
    if (status.name.find(": imu") == std::string::npos) continue;
    for (const auto& item : status.values) {
      if (item.key == "invalid" && item.value == "1") saw_invalid = true;
    }
  }
  EXPECT_TRUE(saw_invalid);
  executor.remove_node(driver);
  const auto start = std::chrono::steady_clock::now();
  driver.reset();  // A WiFi client remains connected during component teardown.
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  char byte;
  EXPECT_EQ(recv(client.fd, &byte, 1, MSG_DONTWAIT), 0);
}

}  // namespace sensorstream::test
