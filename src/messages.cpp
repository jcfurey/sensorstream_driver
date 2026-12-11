#include "sensorstream_driver/messages.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <stdexcept>

namespace sensorstream {
namespace {

constexpr int64_t kSecond = 1'000'000'000;
constexpr int64_t kMaxTime = (int64_t{INT32_MAX} + 1) * kSecond - 1;

std::string lower(std::string encoding) {
  std::transform(encoding.begin(), encoding.end(), encoding.begin(),
                 [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
  return encoding;
}

bool finite(const sensor::Vector3& v) {
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

double norm_squared(const sensor::Quaternion& q) {
  return double(q.x()) * q.x() + double(q.y()) * q.y() + double(q.z()) * q.z() +
         double(q.w()) * q.w();
}

}  // namespace

TimestampMapper::TimestampMapper(const std::string& mode, int64_t offset_ns)
    : offset_ns_(offset_ns) {
  if (mode == "device")
    mode_ = Mode::Device;
  else if (mode == "receipt")
    mode_ = Mode::Receipt;
  else if (mode == "aligned")
    mode_ = Mode::Aligned;
  else
    throw std::invalid_argument("timestamp_mode must be device, receipt or aligned");
  if (offset_ns < -kMaxTime || offset_ns > kMaxTime) {
    throw std::invalid_argument("timestamp_offset_ns exceeds the ROS time range");
  }
}

std::optional<builtin_interfaces::msg::Time> TimestampMapper::map(uint64_t device_ns,
                                                                  int64_t receipt_ns) {
  // Bound all operands before signed arithmetic or narrowing to ROS seconds.
  if (device_ns == 0 || device_ns > static_cast<uint64_t>(kMaxTime)) return std::nullopt;
  int64_t ns = static_cast<int64_t>(device_ns);
  if (mode_ != Mode::Device) {
    if (receipt_ns <= 0 || receipt_ns > kMaxTime) return std::nullopt;
    if (mode_ == Mode::Receipt) {
      ns = receipt_ns;
    } else {
      ns += anchor_.value_or(receipt_ns - ns);
    }
  }
  ns += offset_ns_;
  if (ns <= 0 || ns > kMaxTime) return std::nullopt;
  if (mode_ == Mode::Aligned && !anchor_) {
    anchor_ = receipt_ns - static_cast<int64_t>(device_ns);
  }
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(ns / kSecond);
  stamp.nanosec = static_cast<uint32_t>(ns % kSecond);
  return stamp;
}

bool valid(const sensor::CameraData& image) {
  const auto encoding = lower(image.encoding());
  // Preserve compatibility with omitted encoding and compressed image dimensions.
  return !image.image_data().empty() &&
         (encoding.empty() || encoding == "jpeg" || encoding == "jpg" || encoding == "image/jpeg");
}

bool valid(const sensor::DepthImage& image) {
  const auto encoding = lower(image.encoding());
  if (!encoding.empty() && encoding != "16uc1" && encoding != "mono16") return false;
  if (image.width() == 0 || image.height() == 0 || image.width() > UINT32_MAX / 2) return false;
  return uint64_t{image.width()} * 2 * image.height() == image.depth_data().size();
}

bool valid(const sensor::PointCloud2& cloud) {
  if (cloud.width() == 0 || cloud.height() == 0 || cloud.point_step() == 0 ||
      cloud.fields().empty() || uint64_t{cloud.width()} * cloud.point_step() > cloud.row_step() ||
      uint64_t{cloud.row_step()} * cloud.height() != cloud.data().size()) {
    return false;
  }
  // PointField types defined in sensor.proto. Rows may have trailing padding.
  constexpr std::array<uint32_t, 9> sizes{0, 1, 1, 2, 2, 4, 4, 4, 8};
  for (const auto& field : cloud.fields()) {
    if (field.datatype() == 0 || field.datatype() >= sizes.size() || field.count() == 0 ||
        field.offset() + uint64_t{field.count()} * sizes[field.datatype()] > cloud.point_step()) {
      return false;
    }
  }
  return true;
}

bool valid(const sensor::IMUData& imu) {
  return (!imu.has_accel() || finite(imu.accel())) && (!imu.has_gyro() || finite(imu.gyro())) &&
         (!imu.has_orientation() || std::isfinite(norm_squared(imu.orientation())));
}

bool valid(const sensor::NavSatFix& fix) {
  const auto& s = fix.status();
  if (s.status() < -1 || s.status() > 2 || s.service() > UINT16_MAX) return false;
  return !fix.has_status() || s.status() < 0 ||
         (std::abs(fix.latitude()) <= 90 && std::abs(fix.longitude()) <= 180 &&
          !std::isinf(fix.altitude()));
}

void convert(const sensor::CameraData& src, sensor_msgs::msg::CompressedImage& dst) {
  dst.format = "jpeg";
  dst.data.assign(src.image_data().begin(), src.image_data().end());
}

void convert(const sensor::DepthImage& src, sensor_msgs::msg::Image& dst) {
  dst.width = src.width();
  dst.height = src.height();
  dst.encoding = "16UC1";
  dst.is_bigendian = false;
  dst.step = src.width() * 2;
  dst.data.assign(src.depth_data().begin(), src.depth_data().end());
}

void convert(const sensor::PointCloud2& src, sensor_msgs::msg::PointCloud2& dst) {
  dst.width = src.width();
  dst.height = src.height();
  dst.is_bigendian = src.is_bigendian();
  dst.point_step = src.point_step();
  dst.row_step = src.row_step();
  dst.is_dense = src.is_dense();
  dst.data.assign(src.data().begin(), src.data().end());
  dst.fields.reserve(static_cast<std::size_t>(src.fields_size()));
  for (const auto& field : src.fields()) {
    auto& f = dst.fields.emplace_back();
    f.name = field.name();
    f.offset = field.offset();
    f.datatype = static_cast<uint8_t>(field.datatype());
    f.count = field.count();
  }
}

void convert(const sensor::IMUData& src, sensor_msgs::msg::Imu& dst) {
  const auto& q = src.orientation();
  const auto norm = std::sqrt(norm_squared(q));
  if (src.has_orientation() && norm > 0) {
    dst.orientation.x = q.x() / norm;
    dst.orientation.y = q.y() / norm;
    dst.orientation.z = q.z() / norm;
    dst.orientation.w = q.w() / norm;
  } else {
    dst.orientation.w = 1;
    dst.orientation_covariance[0] = -1;
  }
  if (!src.has_gyro()) dst.angular_velocity_covariance[0] = -1;
  dst.angular_velocity.x = src.gyro().x();
  dst.angular_velocity.y = src.gyro().y();
  dst.angular_velocity.z = src.gyro().z();
  if (!src.has_accel()) dst.linear_acceleration_covariance[0] = -1;
  dst.linear_acceleration.x = src.accel().x();
  dst.linear_acceleration.y = src.accel().y();
  dst.linear_acceleration.z = src.accel().z();
}

void convert(const sensor::NavSatFix& src, sensor_msgs::msg::NavSatFix& dst) {
  dst.status.status = src.has_status() ? static_cast<int8_t>(src.status().status())
                                       : sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
  dst.status.service = static_cast<uint16_t>(src.status().service());
  dst.latitude = src.latitude();
  dst.longitude = src.longitude();
  dst.altitude = src.altitude();
  const auto& covariance = src.position_covariance();
  const int type = src.position_covariance_type();
  if (type > 0 && type <= sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN &&
      covariance.size() == 9 && covariance[0] >= 0 && covariance[4] >= 0 && covariance[8] >= 0 &&
      std::all_of(covariance.begin(), covariance.end(),
                  [](double d) { return std::isfinite(d); })) {
    std::copy(covariance.begin(), covariance.end(), dst.position_covariance.begin());
    dst.position_covariance_type = static_cast<uint8_t>(type);
  }
}

}  // namespace sensorstream
