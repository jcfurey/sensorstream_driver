#include "sensorstream_driver/transports.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#ifdef SENSORSTREAM_HAS_USB
#include <usbmuxd.h>
#endif

#include <array>
#include <cerrno>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <utility>
#include <vector>

#include <rclcpp/logging.hpp>

namespace sensorstream {
namespace {

constexpr int kPollMs = 100;

class Socket {
public:
  explicit Socket(int fd, int (*release)(int) = ::close)
      : fd_(fd),
        release_(release) {}
  Socket(Socket&& other) noexcept
      : fd_(std::exchange(other.fd_, -1)),
        release_(other.release_) {}
  ~Socket() {
    if (fd_ >= 0) release_(fd_);
  }
  int fd() const { return fd_; }

private:
  int fd_;
  int (*release_)(int);
};

Socket listen_wifi(const TransportConfig& config) {
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(config.wifi_port);
  if (inet_pton(AF_INET, config.wifi_bind_address.c_str(), &address.sin_addr) != 1) {
    throw std::invalid_argument("wifi_bind_address must be an IPv4 address");
  }
  Socket listener(socket(AF_INET, SOCK_STREAM, 0));
  int enabled = 1;
  if (listener.fd() < 0 ||
      setsockopt(listener.fd(), SOL_SOCKET, SO_REUSEADDR, &enabled, sizeof(enabled)) < 0 ||
      fcntl(listener.fd(), F_SETFL, O_NONBLOCK) < 0 ||
      bind(listener.fd(), reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0 ||
      listen(listener.fd(), static_cast<int>(config.max_wifi_clients)) < 0) {
    const int error = errno;
    throw std::system_error(
        error, std::generic_category(),
        "Cannot listen on " + config.wifi_bind_address + ":" + std::to_string(config.wifi_port));
  }
  return listener;
}

struct Client {
  Client(Socket socket, Transport type, const MessageHandler& handler, TransportStats& stats)
      : socket(std::move(socket)),
        decoder(type, handler, stats),
        stats(stats) {}

  bool receive(short events) {
    if (!events) return decoder.expire();
    std::array<uint8_t, 65536> data;
    const ssize_t n = recv(socket.fd(), data.data(), data.size(), MSG_DONTWAIT);
    if (n < 0) {
      if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) return true;
      ++stats.errors;
      return false;
    }
    return n > 0 && decoder.feed(data.data(), static_cast<std::size_t>(n));
  }

  Socket socket;
  StreamDecoder decoder;
  TransportStats& stats;
};

}  // namespace

bool usb_available() {
#ifdef SENSORSTREAM_HAS_USB
  return true;
#else
  return false;
#endif
}

Transports::Transports(TransportConfig config, MessageHandler handler, rclcpp::Logger logger)
    : config_(std::move(config)),
      handler_(std::move(handler)),
      logger_(std::move(logger)) {
  if (config_.usb_enabled && !usb_available()) {
    throw std::invalid_argument(
        "USB support was disabled at build time. Install libusbmuxd and rebuild.");
  }
  if (!config_.wifi_enabled && !config_.usb_enabled) {
    throw std::invalid_argument("Enable at least one of wifi_enabled and usb_enabled");
  }
  if (config_.wifi_enabled) {
    auto listener = listen_wifi(config_);
    wifi_ = std::thread([this, listener = std::move(listener)] {
      try {
        wifi_loop(listener.fd());
      } catch (const std::exception& e) {
        ++wifi_stats_.errors;
        wifi_stats_.connected = 0;
        wifi_stats_.failed = true;
        RCLCPP_ERROR(logger_, "WiFi listener stopped: %s", e.what());
      }
    });
  }
  try {
    if (config_.usb_enabled) {
      usb_ = std::thread([this] {
        try {
          usb_loop();
        } catch (const std::exception& e) {
          ++usb_stats_.errors;
          usb_stats_.connected = 0;
          usb_stats_.failed = true;
          RCLCPP_ERROR(logger_, "USB client stopped: %s", e.what());
        }
      });
    }
  } catch (...) {
    stop();
    throw;
  }
}

Transports::~Transports() {
  stop();
}

void Transports::stop() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  retry_.notify_all();
  if (wifi_.joinable()) wifi_.join();
  if (usb_.joinable()) usb_.join();
}

void Transports::wifi_loop(int listener) {
  // One poll loop owns every socket and decoder. Read at most one buffer per
  // ready client per pass so a busy stream cannot starve other clients.
  std::vector<std::unique_ptr<Client>> clients;
  std::vector<pollfd> fds;
  fds.reserve(config_.max_wifi_clients + 1);
  while (!stopping_) {
    fds.clear();
    fds.push_back({listener, POLLIN, 0});
    for (const auto& client : clients) fds.push_back({client->socket.fd(), POLLIN, 0});
    if (poll(fds.data(), fds.size(), kPollMs) < 0) {
      if (errno == EINTR) continue;
      throw std::system_error(errno, std::generic_category(), "poll");
    }
    if (stopping_) break;
    for (auto i = clients.size(); i > 0; --i) {
      if (!clients[i - 1]->receive(fds[i].revents)) {
        clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(i - 1));
        --wifi_stats_.connected;
        RCLCPP_INFO(logger_, "WiFi client disconnected");
      }
    }
    if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw std::runtime_error("listener socket closed");
    }
    if (!(fds[0].revents & POLLIN)) continue;
    Socket socket(accept(listener, nullptr, nullptr));
    if (socket.fd() < 0) {
      if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        ++wifi_stats_.errors;
        wait_retry(std::chrono::seconds(1));
      }
      continue;
    }
    if (clients.size() >= config_.max_wifi_clients) {
      ++wifi_stats_.rejected;
      continue;
    }
    clients.push_back(
        std::make_unique<Client>(std::move(socket), Transport::WiFi, handler_, wifi_stats_));
    ++wifi_stats_.connected;
    RCLCPP_INFO(logger_, "WiFi client connected");
  }
}

void Transports::wait_retry(std::chrono::seconds delay) {
  std::unique_lock<std::mutex> lock(mutex_);
  retry_.wait_for(lock, delay, [this] { return stopping_.load(); });
}

void Transports::usb_loop() {
#ifdef SENSORSTREAM_HAS_USB
  bool warned = false;
  while (!stopping_) {
    usbmuxd_device_info_t device{};
    // This lookup is USB-only. A null UDID selects the first physical device.
    const char* udid = config_.usb_udid.empty() ? nullptr : config_.usb_udid.c_str();
    const int found = usbmuxd_get_device_by_udid(udid, &device);
    if (found <= 0) {
      if (found < 0) ++usb_stats_.errors;
      warned = false;
      wait_retry(std::chrono::seconds(1));
      continue;
    }

    if (stopping_) break;
    {
      Socket socket(usbmuxd_connect(device.handle, config_.usb_port), usbmuxd_disconnect);
      if (socket.fd() < 0) {
        ++usb_stats_.errors;
        if (!warned) RCLCPP_WARN(logger_, "USB connection failed on port %u", config_.usb_port);
        warned = true;
      } else {
        warned = false;
        Client client(std::move(socket), Transport::USB, handler_, usb_stats_);
        usb_stats_.connected = 1;
        RCLCPP_INFO(logger_, "USB connected on port %u", config_.usb_port);
        pollfd fd{client.socket.fd(), POLLIN, 0};
        while (!stopping_) {
          if (poll(&fd, 1, kPollMs) < 0) {
            if (errno == EINTR) continue;
            ++usb_stats_.errors;
            break;
          }
          if (!client.receive(fd.revents)) break;
        }
        usb_stats_.connected = 0;
      }
    }
    // Also back off when a peer accepts and closes without sending a byte.
    wait_retry(std::chrono::seconds(3));
  }
#endif
}

}  // namespace sensorstream
