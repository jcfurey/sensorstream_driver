#include "sensorstream_driver/protocol_handler.hpp"

#include <algorithm>
#include <utility>

namespace sensorstream {
namespace {

constexpr std::size_t kWifiHeader = 13;  // id, sequence, final flag, size
constexpr std::size_t kUsbHeader = 16;   // version, type, tag, size
constexpr uint32_t kUsbData = 200;
constexpr uint32_t kUsbHeartbeat = 201;
constexpr std::size_t kMaxRetainedBytes = 2 * 1024 * 1024;

uint32_t read_be32(const uint8_t* p) {
  return (uint32_t{p[0]} << 24) | (uint32_t{p[1]} << 16) | (uint32_t{p[2]} << 8) | p[3];
}

}  // namespace

StreamDecoder::StreamDecoder(Transport transport, MessageHandler handler, TransportStats& stats)
    : transport_(transport),
      handler_(std::move(handler)),
      stats_(stats) {}

void StreamDecoder::dispatch(const uint8_t* data, std::size_t size) {
  sensor::SensorMessage message;
  // Both frame parsers bound the payload well below protobuf's int limit.
  if (!size || !message.ParseFromArray(data, static_cast<int>(size)) ||
      message.sensor_data_case() == sensor::SensorMessage::SENSOR_DATA_NOT_SET ||
      !handler_(std::move(message))) {
    ++stats_.rejected;
  }
}

void StreamDecoder::discard(uint32_t id) {
  auto it = pending_.find(id);
  if (it == pending_.end()) return;
  pending_bytes_ -= it->second.bytes;
  pending_.erase(it);
  ++stats_.rejected;
}

void StreamDecoder::wifi_chunk(const uint8_t* header, const uint8_t* data, std::size_t size,
                               Clock::time_point now) {
  const uint32_t id = read_be32(header);
  const uint32_t seq = read_be32(header + 4);
  const bool final = header[8] != 0;
  if (seq == 0 && final) {
    discard(id);
    dispatch(data, size);  // The receive buffer is valid until dispatch returns.
    return;
  }

  auto it = pending_.find(id);
  if (seq == 0 && it != pending_.end() && it->second.next != 0) {
    // A fresh first chunk starts a new message after ID reuse.
    discard(id);
    it = pending_.end();
  }
  if (it == pending_.end()) {
    if (pending_.size() == kMaxPending) {
      ++stats_.rejected;
      return;
    }
    it = pending_.try_emplace(id).first;
    it->second.started = now;
    it->second.data.swap(spare_);
  }

  auto& msg = it->second;
  if ((msg.last && (seq > *msg.last || final != (seq == *msg.last))) ||
      (final && (seq < msg.next || (!msg.later.empty() && seq < msg.later.rbegin()->first)))) {
    discard(id);
    return;
  }
  if (seq < msg.next || msg.later.count(seq)) return;
  if (size > kMaxMessageBytes - pending_bytes_) {
    discard(id);
    return;
  }
  msg.bytes += size;
  pending_bytes_ += size;
  if (final) msg.last = seq;
  if (seq != msg.next) {
    msg.later.try_emplace(seq, data, data + size);
    return;
  }
  msg.data.insert(msg.data.end(), data, data + size);
  ++msg.next;
  while (!msg.later.empty() && msg.later.begin()->first == msg.next) {
    const auto& chunk = msg.later.begin()->second;
    msg.data.insert(msg.data.end(), chunk.begin(), chunk.end());
    msg.later.erase(msg.later.begin());
    ++msg.next;
  }
  if (!msg.last || msg.next <= *msg.last) return;

  pending_bytes_ -= msg.bytes;
  dispatch(msg.data.data(), msg.data.size());
  if (msg.data.capacity() <= kMaxRetainedBytes && msg.data.capacity() > spare_.capacity()) {
    msg.data.clear();
    spare_.swap(msg.data);
  }
  pending_.erase(it);
}

void StreamDecoder::usb_frame(const uint8_t* header, const uint8_t* data, std::size_t size) {
  const uint32_t type = read_be32(header + 4);
  if (type == kUsbHeartbeat) return;
  // The inner protobuf length excludes its own four bytes.
  if (type != kUsbData || size < 4 || read_be32(data) != size - 4) {
    ++stats_.rejected;
    return;
  }
  dispatch(data + 4, size - 4);
}

bool StreamDecoder::expire(Clock::time_point now) {
  for (auto it = pending_.begin(); it != pending_.end();) {
    auto entry = it++;
    if (now - entry->second.started >= kTimeout) discard(entry->first);
  }
  // A partial framing header or payload cannot be skipped safely on TCP.
  if (partial_since_ && now - *partial_since_ >= kTimeout) {
    ++stats_.rejected;
    return false;
  }
  return true;
}

bool StreamDecoder::feed(const uint8_t* data, std::size_t size, Clock::time_point now) {
  if (!expire(now)) return false;
  const bool wifi = transport_ == Transport::WiFi;
  const std::size_t header_size = wifi ? kWifiHeader : kUsbHeader;
  const std::size_t max_size = wifi ? kMaxMessageBytes : kMaxMessageBytes + 4;
  while (size) {
    // Bound transient storage even when a caller supplies many frames at once.
    const auto count = std::min<std::size_t>(size, 65536);
    buffer_.insert(buffer_.end(), data, data + count);
    data += count;
    size -= count;
    std::size_t offset = 0;
    while (buffer_.size() - offset >= header_size) {
      const auto* h = buffer_.data() + offset;
      const std::size_t length = read_be32(h + header_size - 4);
      if (length > max_size ||
          (wifi && (h[8] > 1 || read_be32(h + 4) >= kMaxChunks || length == 0))) {
        ++stats_.rejected;
        return false;
      }
      if (length > buffer_.size() - offset - header_size) break;
      if (wifi)
        wifi_chunk(h, h + header_size, length, now);
      else
        usb_frame(h, h + header_size, length);
      offset += header_size + length;
    }
    if (offset) {
      buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(offset));
      // A single unusually large frame should not pin its full receive buffer
      // for the lifetime of the connection. Only a partial next frame remains.
      if (buffer_.capacity() > kMaxRetainedBytes) {
        std::vector<uint8_t>(buffer_).swap(buffer_);
      }
      partial_since_.reset();
    }
    if (!buffer_.empty() && !partial_since_) partial_since_ = now;
  }
  return true;
}

}  // namespace sensorstream
