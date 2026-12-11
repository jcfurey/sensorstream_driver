#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "sensor.pb.h"

namespace sensorstream {

// Each connection gets its own copy, so reconnecting resets the time anchor.
class TimestampMapper {
public:
  TimestampMapper(const std::string& mode, int64_t offset_ns);
  std::optional<builtin_interfaces::msg::Time> map(uint64_t device_ns, int64_t receipt_ns);

private:
  enum class Mode { Device, Receipt, Aligned };
  Mode mode_;
  int64_t offset_ns_;
  std::optional<int64_t> anchor_;
};

// Check layouts before enqueueing. A bad frame must not replace a good one.
bool valid(const sensor::CameraData& image);
bool valid(const sensor::DepthImage& image);
bool valid(const sensor::PointCloud2& cloud);
bool valid(const sensor::IMUData& imu);
bool valid(const sensor::NavSatFix& fix);

void convert(const sensor::CameraData& src, sensor_msgs::msg::CompressedImage& dst);
void convert(const sensor::DepthImage& src, sensor_msgs::msg::Image& dst);
void convert(const sensor::PointCloud2& src, sensor_msgs::msg::PointCloud2& dst);
void convert(const sensor::IMUData& src, sensor_msgs::msg::Imu& dst);
void convert(const sensor::NavSatFix& src, sensor_msgs::msg::NavSatFix& dst);

}  // namespace sensorstream
