#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "sensorstream_driver/messages.hpp"

namespace sensorstream::test {

TEST(Timestamps, DeviceTimeAndOffset) {
  TimestampMapper mapper("device", -2);
  auto t = mapper.map(2'000'000'001, 8);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->sec, 1);
  EXPECT_EQ(t->nanosec, 999999999u);
  EXPECT_FALSE(mapper.map(0, 8));
  EXPECT_FALSE(mapper.map(1, 8));
  EXPECT_FALSE(mapper.map(UINT64_MAX, 8));
  EXPECT_THROW(TimestampMapper("system", 0), std::invalid_argument);
  EXPECT_THROW(TimestampMapper("device", INT64_MIN), std::invalid_argument);
}

TEST(Timestamps, ReceiptAndPerConnectionAlignment) {
  TimestampMapper receipt("receipt", 5);
  ASSERT_TRUE(receipt.map(100, 200));
  EXPECT_EQ(receipt.map(100, 200)->nanosec, 205u);
  EXPECT_FALSE(receipt.map(100, 0));
  TimestampMapper original("aligned", 0);
  auto first = original;
  auto second = original;
  ASSERT_TRUE(first.map(30, 1000));
  EXPECT_EQ(first.map(40, 1500)->nanosec, 1010u);
  EXPECT_EQ(second.map(40, 1500)->nanosec, 1500u);
  TimestampMapper delayed("aligned", -100);
  EXPECT_FALSE(delayed.map(100, 50));
  ASSERT_TRUE(delayed.map(110, 400));
  EXPECT_EQ(delayed.map(120, 800)->nanosec, 310u);
}

TEST(Conversion, CameraSupportsJpegAndLegacyEncoding) {
  sensor::CameraData data;
  EXPECT_FALSE(valid(data));
  data.set_image_data("\xff\xd8\xff\xd9");
  EXPECT_TRUE(valid(data));
  data.set_encoding("JPEG");
  ASSERT_TRUE(valid(data));
  sensor_msgs::msg::CompressedImage image;
  convert(data, image);
  EXPECT_EQ(image.format, "jpeg");
  EXPECT_EQ(image.data, (std::vector<uint8_t>{255, 216, 255, 217}));
  data.set_encoding("png");
  EXPECT_FALSE(valid(data));
}

TEST(Conversion, DepthRequiresExactLayoutAndPreservesBytes) {
  sensor::DepthImage data;
  data.set_width(2);
  data.set_height(2);
  data.set_encoding("16UC1");
  data.set_depth_data("12");
  EXPECT_FALSE(valid(data));
  data.set_depth_data("12345678");
  ASSERT_TRUE(valid(data));
  sensor_msgs::msg::Image image;
  convert(data, image);
  EXPECT_EQ(image.encoding, "16UC1");
  EXPECT_EQ(image.step, 4u);
  EXPECT_EQ(image.is_bigendian, 0);
  EXPECT_EQ(std::string(image.data.begin(), image.data.end()), data.depth_data());
  data.set_encoding("32FC1");
  EXPECT_FALSE(valid(data));
  data.clear_encoding();
  data.set_width(0);
  EXPECT_FALSE(valid(data));
  data.set_width(UINT32_MAX);
  data.set_height(UINT32_MAX);
  EXPECT_FALSE(valid(data));
}

TEST(Conversion, CloudAllowsRowPaddingAndBoundsFields) {
  sensor::PointCloud2 cloud;
  cloud.set_width(2);
  cloud.set_height(1);
  cloud.set_point_step(12);
  cloud.set_row_step(28);
  auto* field = cloud.add_fields();
  field->set_name("xyz");
  field->set_count(3);
  field->set_datatype(7);
  cloud.set_data(std::string(12, 'x'));
  EXPECT_FALSE(valid(cloud));
  cloud.set_data(std::string(28, 'y'));
  ASSERT_TRUE(valid(cloud));
  sensor_msgs::msg::PointCloud2 msg;
  convert(cloud, msg);
  EXPECT_EQ(msg.data.size(), 28u);
  EXPECT_EQ(msg.row_step, 28u);
  ASSERT_EQ(msg.fields.size(), 1u);
  EXPECT_EQ(msg.fields[0].count, 3u);
  field->set_offset(1);
  EXPECT_FALSE(valid(cloud));
  field->set_offset(0);
  field->set_count(UINT32_MAX);
  EXPECT_FALSE(valid(cloud));
  field->set_count(0);
  EXPECT_FALSE(valid(cloud));
  field->set_count(1);
  field->set_datatype(263);
  EXPECT_FALSE(valid(cloud));
  field->set_datatype(7);
  cloud.set_width(3);
  EXPECT_FALSE(valid(cloud));
  cloud.set_width(UINT32_MAX);
  EXPECT_FALSE(valid(cloud));
}

TEST(Conversion, MissingImuEstimatesAreUnavailable) {
  sensor::IMUData data;
  data.mutable_accel()->set_x(1);
  sensor_msgs::msg::Imu imu;
  ASSERT_TRUE(valid(data));
  convert(data, imu);
  EXPECT_EQ(imu.orientation_covariance[0], -1);
  EXPECT_EQ(imu.orientation.w, 1);
  EXPECT_EQ(imu.angular_velocity_covariance[0], -1);
  EXPECT_EQ(imu.linear_acceleration_covariance[0], 0);
  EXPECT_EQ(imu.linear_acceleration.x, 1);
  data.mutable_orientation()->set_w(2);
  data.mutable_gyro()->set_z(3);
  sensor_msgs::msg::Imu complete;
  convert(data, complete);
  EXPECT_EQ(complete.orientation.w, 1);
  EXPECT_EQ(complete.orientation_covariance[0], 0);
  EXPECT_EQ(complete.angular_velocity.z, 3);
  data.mutable_accel()->set_z(std::numeric_limits<float>::quiet_NaN());
  EXPECT_FALSE(valid(data));
}

TEST(Conversion, GpsRequiresExplicitFixAndUsableCovariance) {
  sensor::NavSatFix data;
  data.set_position_covariance_type(2);
  data.add_position_covariance(1);
  sensor_msgs::msg::NavSatFix missing;
  convert(data, missing);
  EXPECT_EQ(missing.status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_EQ(missing.position_covariance_type, missing.COVARIANCE_TYPE_UNKNOWN);
  data.mutable_status()->set_status(0);
  data.mutable_status()->set_service(1);
  data.set_latitude(45);
  for (int i = 1; i < 9; ++i) data.add_position_covariance(i == 4 || i == 8 ? 2 : 0);
  sensor_msgs::msg::NavSatFix fix;
  ASSERT_TRUE(valid(data));
  convert(data, fix);
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(fix.position_covariance_type, fix.COVARIANCE_TYPE_DIAGONAL_KNOWN);
  EXPECT_EQ(fix.position_covariance[8], 2);
  data.set_latitude(95);
  EXPECT_FALSE(valid(data));
  data.set_latitude(30);
  data.mutable_status()->set_service(UINT32_MAX);
  EXPECT_FALSE(valid(data));
}

}  // namespace sensorstream::test
