cmake_minimum_required(VERSION 3.16)
project(sensorstream_driver)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(camera_calibration_parsers REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Protobuf REQUIRED)

# libusbmuxd has no standard rosdep key. Support WiFi-only installations
# while allowing deployments that require USB to fail at configure time.
set(SENSORSTREAM_USB AUTO CACHE STRING "Build USB transport (AUTO, ON or OFF)")
set_property(CACHE SENSORSTREAM_USB PROPERTY STRINGS AUTO ON OFF)
if(NOT SENSORSTREAM_USB MATCHES "^(AUTO|ON|OFF)$")
  message(FATAL_ERROR "SENSORSTREAM_USB must be AUTO, ON or OFF")
endif()
if(NOT SENSORSTREAM_USB STREQUAL "OFF")
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(USBMUXD QUIET IMPORTED_TARGET libusbmuxd-2.0)
  if(NOT TARGET PkgConfig::USBMUXD)
    if(SENSORSTREAM_USB STREQUAL "ON")
      message(FATAL_ERROR "USB requires libusbmuxd-2.0 and its pkg-config dependencies")
    endif()
    message(WARNING "libusbmuxd-2.0 unavailable. Building a WiFi-only driver.")
  endif()
endif()

protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS proto/sensor.proto)

# Keep the generated protocol private to the installed component. Lyrical
# defaults to shared libraries, so make the internal archive explicitly static.
add_library(protocol_handler STATIC
  src/protocol_handler.cpp
  src/messages.cpp
  src/transports.cpp
  ${PROTO_SRCS}
)
set_target_properties(protocol_handler PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(protocol_handler PUBLIC include ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(protocol_handler PUBLIC
  protobuf::libprotobuf
  rclcpp::rclcpp
  ${builtin_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
)
if(TARGET PkgConfig::USBMUXD)
  target_compile_definitions(protocol_handler PRIVATE SENSORSTREAM_HAS_USB)
  target_link_libraries(protocol_handler PRIVATE PkgConfig::USBMUXD)
endif()

add_library(sensorstream_component SHARED
  src/sensorstream_node.cpp
  src/banner.cpp
  src/qrcodegen.cpp
)
target_include_directories(sensorstream_component PUBLIC include)
target_link_libraries(sensorstream_component
  PUBLIC rclcpp::rclcpp
  PRIVATE protocol_handler
    camera_calibration_parsers::camera_calibration_parsers
    rclcpp_components::component
    ${diagnostic_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
)
rclcpp_components_register_nodes(sensorstream_component "sensorstream::SensorStreamNode")

add_executable(sensorstream_node src/main.cpp)
target_link_libraries(sensorstream_node PRIVATE sensorstream_component)
# Resolve the installed component from lib/<package>/sensorstream_node even
# when launching directly without an overlay's library search path.
if(APPLE)
  set_target_properties(sensorstream_node PROPERTIES INSTALL_RPATH "@loader_path/..")
elseif(UNIX)
  set_target_properties(sensorstream_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")
endif()
install(TARGETS sensorstream_component LIBRARY DESTINATION lib)
install(TARGETS sensorstream_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol test/test_protocol.cpp test/test_messages.cpp)
  if(TARGET test_protocol)
    target_link_libraries(test_protocol protocol_handler)
  endif()
  # Keep synthetic test samples local, even on a live ROS network.
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(test_discovery ROS_LOCALHOST_ONLY=1)
  else()
    set(test_discovery ROS_AUTOMATIC_DISCOVERY_RANGE=OFF)
  endif()
  ament_add_gtest(test_node test/test_node.cpp TIMEOUT 30 ENV "${test_discovery}")
  if(TARGET test_node)
    target_include_directories(test_node PRIVATE src ${CMAKE_CURRENT_BINARY_DIR})
    target_compile_definitions(test_node PRIVATE
      TEST_CALIBRATION="${CMAKE_CURRENT_SOURCE_DIR}/test/calibration.yaml")
    target_link_libraries(test_node sensorstream_component protobuf::libprotobuf
      ${sensor_msgs_TARGETS} ${diagnostic_msgs_TARGETS})
  endif()
  if(TARGET PkgConfig::USBMUXD)
    ament_add_gtest(test_usb test/test_usb.cpp)
    if(TARGET test_usb)
      target_link_libraries(test_usb protocol_handler PkgConfig::USBMUXD)
    endif()
  endif()
endif()

ament_package()
