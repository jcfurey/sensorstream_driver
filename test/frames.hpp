#pragma once

#include <cstdint>
#include <string>

#include "sensor.pb.h"

namespace sensorstream::test {

inline std::string be32(uint32_t value) {
  return {static_cast<char>(value >> 24), static_cast<char>(value >> 16),
          static_cast<char>(value >> 8), static_cast<char>(value)};
}

inline std::string wifi(uint32_t id, uint32_t seq, bool last, const std::string& payload) {
  return be32(id) + be32(seq) + static_cast<char>(last) +
         be32(static_cast<uint32_t>(payload.size())) + payload;
}

inline std::string peertalk(uint32_t type, const std::string& payload) {
  return be32(1) + be32(type) + be32(0) + be32(static_cast<uint32_t>(payload.size())) + payload;
}

inline std::string usb(const std::string& payload) {
  return peertalk(200, be32(static_cast<uint32_t>(payload.size())) + payload);
}

inline std::string imu(uint64_t timestamp) {
  sensor::SensorMessage msg;
  msg.mutable_imu()->set_timestamp(timestamp);
  msg.mutable_imu()->set_frame_id("imu_sensor");
  msg.mutable_imu()->mutable_gyro()->set_x(1);
  return msg.SerializeAsString();
}

}  // namespace sensorstream::test
