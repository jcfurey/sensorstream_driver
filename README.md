# sensorstream_driver

Stream camera, depth, IMU, GPS and point-cloud data from an iPhone running [SensorStream](https://github.com/martijnhabers/SensorStream) into ROS 2. The driver accepts chunked TCP over WiFi and connects through usbmuxd over USB. It runs as a standalone node or a composable component.

## Build and test

Source your ROS 2 environment (Humble, Jazzy or Lyrical). From a colcon workspace with this package under `src/`, install the ROS and Protobuf dependencies.

```bash
rosdep install --from-paths src --ignore-src -r -y
```

For USB on Ubuntu or Debian, install the optional [libusbmuxd](https://github.com/libimobiledevice/libusbmuxd#prerequisites) development library and daemon before building. Ubuntu 26.04 also needs `libimobiledevice-glue-dev` for the libusbmuxd 2.1 pkg-config dependencies.

```bash
sudo apt install libusbmuxd-dev usbmuxd
# Also on Ubuntu 26.04
sudo apt install libimobiledevice-glue-dev
```

Build an optimized executable and run the tests.

```bash
colcon build --packages-select sensorstream_driver --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select sensorstream_driver --return-code-on-test-failure
colcon test-result --verbose
```

The default `-DSENSORSTREAM_USB=AUTO` builds a WiFi-only driver with a warning if `libusbmuxd-2.0` is unavailable. Use `-DSENSORSTREAM_USB=ON` to require USB at configure time or `-DSENSORSTREAM_USB=OFF` to omit it. For a custom prefix, put its pkg-config directory on `PKG_CONFIG_PATH`. The tests use synthetic protobuf messages, local sockets and simulated USB discovery. They require no phone.

## Run

```bash
ros2 run sensorstream_driver sensorstream_node
```

For WiFi, scan the terminal QR code in the app or enter the host address and port. Specify `wifi_bind_address` to select the interface on a machine with multiple addresses. The listener defaults to all IPv4 interfaces. Use a trusted network or restrict the listener to the desired address.

```bash
# WiFi only
ros2 run sensorstream_driver sensorstream_node --ros-args \
  -p usb_enabled:=false -p wifi_port:=9000

# USB only, using the first USB-connected device
ros2 run sensorstream_driver sensorstream_node --ros-args \
  -p wifi_enabled:=false -p usb_port:=2345
```

### Multiple devices

All connections to one node share its output topics and queues. To isolate phones, run one instance per phone with separate namespaces. For WiFi, choose different listening ports. For USB, replace the example device IDs with the actual UDIDs. The port selects the app service on the chosen phone.

```bash
# Terminal 1
ros2 run sensorstream_driver sensorstream_node --ros-args \
  -r __ns:=/iphone_1 -p wifi_enabled:=false -p usb_udid:=FIRST_PHONE_UDID

# Terminal 2
ros2 run sensorstream_driver sensorstream_node --ros-args \
  -r __ns:=/iphone_2 -p wifi_enabled:=false -p usb_udid:=SECOND_PHONE_UDID
```

### Composition

```bash
# Terminal 1
ros2 run rclcpp_components component_container --ros-args -r __node:=sensor_container

# Terminal 2
ros2 component load /sensor_container sensorstream_driver sensorstream::SensorStreamNode \
  -p usb_enabled:=false -p show_banner:=false
```

Unloading the component stops its transports and publication workers and releases the listening port.

## Published topics

All topics are relative to the node namespace.

| Topic | Type | Default QoS | Content |
|---|---|---|---|
| `color_image/compressed` | `sensor_msgs/msg/CompressedImage` | Best effort, last 5 | JPEG frames |
| `camera_info` | `sensor_msgs/msg/CameraInfo` | Best effort, last 5 | Color calibration, when configured and dimensions match |
| `depth_image` | `sensor_msgs/msg/Image` | Reliable, last 10 | Little-endian `16UC1` depth in millimeters |
| `imu/data` | `sensor_msgs/msg/Imu` | Reliable, last 10 | Acceleration, angular velocity and orientation |
| `gps/fix` | `sensor_msgs/msg/NavSatFix` | Reliable, last 10 | GPS fix and covariance |
| `pointcloud` | `sensor_msgs/msg/PointCloud2` | Best effort, last 5 | 3D points, preserving field layout and row padding |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Reliable, last 10 | Connection and per-stream statistics at 1 Hz |

IMU samples use a bounded first-in, first-out queue. On overflow the oldest pending sample is dropped. At 200 Hz the default 64 slots hold 320 ms of samples. Other streams keep only the newest pending sample to limit latency. These queues operate before ROS publication, independently of DDS history.

Missing IMU estimates have `-1` in the first entry of their covariance matrix. Missing GPS status produces `STATUS_NO_FIX`. Unsupported or incomplete position covariance produces `COVARIANCE_TYPE_UNKNOWN`. Invalid layouts and unusable timestamps are discarded before entering the publishing queues.

## Parameters

These settings are read at startup. Restart the node or reload the component to change them. Enable at least one transport.

| Parameter | Default | Behavior |
|---|---|---|
| `wifi_enabled` | `true` | Start the TCP listener |
| `wifi_bind_address` | `0.0.0.0` | Local IPv4 address to listen on |
| `wifi_port` | `5678` | Listening port, 1–65535 |
| `max_wifi_clients` | `4` | Simultaneous clients, 1–32 |
| `usb_enabled` | USB build availability | Discover and reconnect to a physical USB device |
| `usb_udid` | Empty | Select a specific device, otherwise use the first USB phone |
| `usb_port` | `2345` | PeerTalk port on the phone, 1–65535 |
| `imu_queue_size` | `64` | Pending IMU samples, 1–4096 |
| `camera_frame_id`, `depth_frame_id`, `imu_frame_id`, `gps_frame_id`, `pointcloud_frame_id` | Empty | Override the sender's frame ID per stream. Missing camera IDs fall back to `color_image` |
| `camera_calibration_file` | Empty | Path to a ROS camera calibration YAML or INI file |
| `timestamp_mode` | `device` | Select `device`, `aligned` or `receipt` |
| `timestamp_offset_ns` | `0` | Signed nanoseconds added after timestamp mapping |
| `diagnostics_enabled` | `true` | Publish connection and stream statistics |
| `show_banner` | `true` | Print the enabled transports and WiFi pairing QR code |

### Timestamps and calibration

- `device` preserves sensor timestamps in nanoseconds. Use this when the phone's clock is synchronized with the ROS host.
- `aligned` matches the first valid sample on each connection to ROS time, then preserves the device's intervals across all streams on that connection. Reconnecting resets this offset. This one-way estimate includes the first sample's network delay and cannot compensate for clock drift.
- `receipt` stamps each decoded sample with the current ROS clock. Network jitter and sample batching affect the intervals.

Zero or out-of-range device timestamps are rejected in all modes. When using simulated time, `receipt` and `aligned` need a running ROS clock.

The wire format does not carry camera intrinsics. Supply a calibration file for the active camera, lens and resolution. The driver pairs `camera_info` with the JPEG's frame ID and timestamp. It skips calibration for frames with missing or mismatched dimensions, and rejects unreadable calibration files at startup.

### QoS overrides

Use standard ROS publisher overrides for reliability, history or depth on sensor topics. In a namespace, use the fully resolved topic name. For example, save this as `qos.yaml` and run `ros2 run sensorstream_driver sensorstream_node --ros-args --params-file qos.yaml`.

```yaml
sensorstream_driver:
  ros__parameters:
    imu_queue_size: 128
    qos_overrides:
      /imu/data:
        publisher:
          reliability: reliable
          history: keep_last
          depth: 64
```

## Diagnostics and limits

Use `ros2 topic echo /diagnostics` to check active clients, USB connection state, rejected messages and transport errors. Each stream reports received and published counts, publication rate, queue drops, invalid samples and publication errors.

Check `queue_pending` and `oldest_pending_us` for a backlog. They show the number of samples waiting and the age of the oldest one in microseconds. Both are zero when the queue is empty. The `last_enqueue_to_publish_us` measurement includes queueing, conversion and publication. It excludes network transit and subscriber processing.

Each connection accepts protobuf messages up to 32 MiB. A WiFi connection can hold up to eight incomplete messages totaling 32 MiB of payload, with at most 4,096 chunks per message. Incomplete assemblies expire after five seconds. A partial TCP header or payload that outlives this deadline closes the connection, since the next frame boundary is unknown. A rejected sensor sample with intact framing does not interrupt the stream.
