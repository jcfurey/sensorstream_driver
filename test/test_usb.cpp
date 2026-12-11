#include <sys/socket.h>
#include <unistd.h>
#include <usbmuxd.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <future>
#include <memory>
#include <thread>

#include <gtest/gtest.h>
#include <rclcpp/logging.hpp>

#include "frames.hpp"
#include "sensorstream_driver/transports.hpp"

namespace {

using namespace std::chrono_literals;

// Link only this test against these stand-ins for the USB-only device lookup,
// connection and disconnect calls. No daemon or attached device is used.
std::atomic<int> attempts{0};
std::atomic<int> disconnects{0};
std::atomic<int> next_socket{-1};
std::atomic<uint32_t> selected_handle{0};
std::atomic<uint16_t> selected_port{0};

}  // namespace

extern "C" int usbmuxd_get_device_by_udid(const char* udid, usbmuxd_device_info_t* device) {
  if (udid && std::strcmp(udid, "second") != 0) return 0;
  device->handle = udid ? 2 : 1;
  return 1;
}

extern "C" int usbmuxd_connect(uint32_t handle, unsigned short port) {
  selected_handle = handle;
  selected_port = port;
  ++attempts;
  return next_socket.exchange(-1);
}

extern "C" int usbmuxd_disconnect(int fd) {
  ++disconnects;
  return close(fd);
}

namespace sensorstream::test {

class UsbTransport : public ::testing::Test {
protected:
  TransportConfig config;
  int sender{-1};

  void SetUp() override {
    attempts = disconnects = 0;
    config.wifi_enabled = false;
    config.usb_enabled = true;
    int endpoints[2];
    ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, endpoints), 0);
    next_socket = endpoints[0];
    sender = endpoints[1];
  }

  void TearDown() override {
    if (sender >= 0) close(sender);
    if (next_socket >= 0) close(next_socket.exchange(-1));
  }
};

TEST_F(UsbTransport, SelectsRequestedUdidAndDeliversPeerTalk) {
  config.usb_udid = "second";
  config.usb_port = 4321;
  std::promise<uint64_t> timestamp;
  auto delivered = timestamp.get_future();
  const auto frame = peertalk(201, "") + usb(imu(123));
  ASSERT_EQ(send(sender, frame.data(), frame.size(), 0), static_cast<ssize_t>(frame.size()));
  auto transport = std::make_unique<Transports>(
      config,
      [&](sensor::SensorMessage&& msg) {
        timestamp.set_value(msg.imu().timestamp());
        return true;
      },
      rclcpp::get_logger("test_usb"));
  ASSERT_EQ(delivered.wait_for(2s), std::future_status::ready);
  EXPECT_EQ(delivered.get(), 123u);
  EXPECT_EQ(selected_handle.load(), 2u);
  EXPECT_EQ(selected_port.load(), 4321u);
  EXPECT_EQ(transport->usb_stats().connected.load(), 1u);
  auto start = std::chrono::steady_clock::now();
  transport.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  EXPECT_EQ(disconnects.load(), 1);
}

TEST_F(UsbTransport, ImmediateEofBacksOffAndShutdownInterruptsWait) {
  close(sender);
  sender = -1;
  auto transport = std::make_unique<Transports>(
      config, [](auto&&) { return true; }, rclcpp::get_logger("test_usb"));
  const auto deadline = std::chrono::steady_clock::now() + 2s;
  while (!disconnects && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(5ms);
  }
  ASSERT_EQ(disconnects.load(), 1);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(attempts.load(), 1);
  EXPECT_EQ(selected_handle.load(), 1u);
  auto start = std::chrono::steady_clock::now();
  transport.reset();
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
}

}  // namespace sensorstream::test
