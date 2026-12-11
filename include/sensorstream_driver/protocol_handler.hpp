#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <vector>

#include "sensor.pb.h"

namespace sensorstream {

enum class Transport { WiFi, USB };

// The handler returns false for an invalid sensor sample. Each decoder owns a
// copy of the handler, including any state specific to the sender's clock.
using MessageHandler = std::function<bool(sensor::SensorMessage&&)>;

struct TransportStats {
  std::atomic<uint32_t> connected{0};
  std::atomic<uint64_t> rejected{0};
  std::atomic<uint64_t> errors{0};
  std::atomic<bool> failed{false};
};

class StreamDecoder {
public:
  using Clock = std::chrono::steady_clock;
  static constexpr std::size_t kMaxMessageBytes = 32 * 1024 * 1024;
  static constexpr std::size_t kMaxPending = 8;
  static constexpr uint32_t kMaxChunks = 4096;
  static constexpr auto kTimeout = std::chrono::seconds(5);

  StreamDecoder(Transport transport, MessageHandler handler, TransportStats& stats);

  // False means framing has been lost and the connection must be closed.
  bool feed(const uint8_t* data, std::size_t size, Clock::time_point now = Clock::now());
  bool expire(Clock::time_point now = Clock::now());

private:
  struct Assembly {
    Clock::time_point started;
    // Most frames arrive in order over TCP. Only allocate separate chunks for gaps.
    std::vector<uint8_t> data;
    uint32_t next{0};
    std::map<uint32_t, std::vector<uint8_t>> later;
    std::optional<uint32_t> last;
    std::size_t bytes{0};
  };

  void wifi_chunk(const uint8_t* header, const uint8_t* data, std::size_t size,
                  Clock::time_point now);
  void usb_frame(const uint8_t* header, const uint8_t* data, std::size_t size);
  void dispatch(const uint8_t* data, std::size_t size);
  void discard(uint32_t id);

  Transport transport_;
  MessageHandler handler_;
  TransportStats& stats_;
  std::vector<uint8_t> buffer_, spare_;
  std::optional<Clock::time_point> partial_since_;
  std::map<uint32_t, Assembly> pending_;
  std::size_t pending_bytes_{0};
};

}  // namespace sensorstream
