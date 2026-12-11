#pragma once

#include <memory>

#include <rclcpp/node.hpp>

namespace sensorstream {

class SensorStreamNode : public rclcpp::Node {
public:
  explicit SensorStreamNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  ~SensorStreamNode() override;

private:
  struct Driver;
  std::unique_ptr<Driver> driver_;
};

}  // namespace sensorstream
