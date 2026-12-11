#include <cstdio>
#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "sensorstream_driver/sensorstream_node.hpp"

int main(int argc, char* argv[]) {
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sensorstream::SensorStreamNode>());
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "sensorstream_driver: %s\n", e.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
