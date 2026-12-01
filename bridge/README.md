# bridge

BlueROV2 MAVLink bridge with optional Jetson-optimized camera ingest.

## Camera stream

Camera support is excluded from the default build, so the bridge does not create or
publish `/auv/camera/image_raw` or `/auv/camera/camera_info` during normal
startup and does not require GStreamer development packages. The bridge can
optionally publish the BlueROV camera stream from
`udp://192.168.2.3:5600` as
`sensor_msgs/msg/Image` on `/auv/camera/image_raw`.

`camera_source_uri` can also point at an `rtsp://...` source if you want to test
an RTSP stream from BlueOS instead of UDP RTP.

By default it uses the Jetson hardware H.264 decoder:

- `nvv4l2decoder`
- `nvvidconv`
- `appsink`

If the Jetson pipeline cannot start, the bridge falls back to a CPU decode path.

## Configuration

Bridge connection settings and every ROS topic/service name live in
`bridge/param/bridge.yaml` as ordinary ROS parameters.

The bridge publishes `sensor_msgs/msg/MagneticField` on two topics:

| ROS topic | MAVLink message | Default requested rate |
| --- | --- | --- |
| `/auv/imu/data_raw` | `RAW_IMU` (27), instance 0 | 200 Hz |
| `/auv/imu/magnetic_field` | `RAW_IMU` (27), instance 0 | 200 Hz |
| `/auv/imu/magnetic_field2` | `SCALED_IMU2` (116) | 200 Hz |

Both requests use `imu_rate_hz` (5,000 µs at 200 Hz); the actual rate depends
on the autopilot stream configuration and whether it accepts the request. The bridge publishes
in tesla with ROS FLU axes and timestamps derived from ArduSub boot time.
`SCALED_IMU2` uses ArduSub's second compass instance. The bridge skips
all-zero magnetic vectors because ArduSub can send this packet for a second
accelerometer or gyro with no second compass. The received rate depends on
the firmware, link, and hardware. Check it with
`ros2 topic hz /auv/imu/magnetic_field2`.

## Vehicle command services

After the bridge discovers the ArduSub heartbeat, it provides:

- `/auv/service/arming` (`std_srvs/srv/SetBool`): `true` arms and `false`
  disarms the vehicle.
- `/auv/service/flight_mode` (`bleurov_core_helper/srv/SetFlightMode`): accepts
  `MANUAL`, `STABILIZE`, `ALT_HOLD`, `GUIDED`, `SURFACE`, `POSHOLD`, or
  `SURFTRAK`.

A successful service response means the MAVLink command was transmitted.
ArduSub's later `COMMAND_ACK` is reported in the bridge log.

## KCL velocity control in POSHOLD

The bridge listens on UDP `14551`; UDP `14550` is reserved for
QGroundControl. This separation applies both to the SITL launch file and to a
plain `ros2 run bridge bridge_node` invocation.

The bridge subscribes to the `bleurov_core_helper::topicnames::velocity_desired`
topic (`/auv/velocity_desired`) as `geometry_msgs/msg/TwistStamped`. Commands
must use `frame_id: auv_base_link` and ROS FLU axes. The bridge converts them to
ArduSub conventions and sends `RC_CHANNELS_OVERRIDE` at 100 Hz while ArduSub is
in `POSHOLD`:

- FLU forward is mapped to the ArduSub forward channel.
- FLU left is negated and mapped to the lateral/right channel.
- FLU up is mapped to ArduSub's climb-positive throttle channel.
- FLU counter-clockwise yaw rate is negated and mapped to clockwise yaw.
- Roll and pitch are always held at their neutral PWM values.

The shared configuration is
`bleurov_core_helper/param/ctrl/velocity_rc_override.conf`. Its
`velocity_min_flu` and `velocity_max_flu` values must match KCL's configured
velocity limits. Each command is saturated to that range and mapped piecewise
through neutral to `pwm_min`, `pwm_neutral`, and `pwm_max`. Those four PWM
arrays are ordered as forward, lateral/right, vertical/up, and yaw/clockwise.

`rc_channels` is ordered as roll, pitch, throttle, yaw, forward, and lateral. It
must match the vehicle's `RCMAP_*` parameters. The shared configuration uses
the ArduSub defaults selected by this SITL build: `[2, 1, 3, 4, 5, 6]`.

For ArduSub to accept `RC_CHANNELS_OVERRIDE`, its `SYSID_MYGCS` parameter must
equal the bridge `system_id` parameter (42 by default). If no fresh KCL command
arrives within `command_timeout_s`, the bridge continuously sends neutral
controls so POSHOLD holds position, depth, and heading. Overrides are released
when the vehicle leaves POSHOLD. Set `enabled = false` in the shared config to
disable this command path completely.

The bridge also publishes `sensor_msgs/msg/CameraInfo` on
`/auv/camera/camera_info` so RViz camera displays can subscribe cleanly.

The same camera settings can also be overridden with the ROS parameter file at
`param/bridge.yaml`.

The ROS image topic is a preview stream. The bridge keeps the original H.264
transport compressed, decodes with the Jetson hardware decoder when available,
and limits the raw ROS preview by resize and maximum publish rate. The default
publish path now uses `rgba8` so the Jetson path stays on a straight row copy
instead of repacking every pixel on the CPU.

Available camera parameters:

- `camera_enabled`
- `camera_source_uri`
- `camera_rtp_caps`
- `camera_topic`
- `camera_info_topic`
- `camera_frame_id`
- `camera_use_hw_decoder`
- `camera_qos_reliable`
- `camera_enable_max_performance`
- `camera_preview_width`
- `camera_preview_height`
- `camera_preview_max_fps`
- `camera_output_encoding`
- `camera_info_publish_rate_hz`
- `camera_rtp_latency_ms`
- `camera_udp_buffer_size_bytes`
- `camera_appsink_max_buffers`
- `camera_appsink_drop`
- `camera_pipeline_override`

## Build

```bash
colcon build --packages-select bridge
```

To explicitly compile camera support, pass
`--cmake-args -DBRIDGE_ENABLE_CAMERA=ON`; it remains disabled at runtime unless
`camera_enabled` is also set to `true`.

The standalone UDP video viewer is also available in the `bridge` package.
Build and install it with `--cmake-args -DBRIDGE_ENABLE_VIDEO_VIEWER=ON`.
This option defaults to `OFF`. See the [viewer guide](docs/video_viewer.md)
for OpenCV and GStreamer dependencies and configuration.
Use a fresh install directory when switching from `ON` to `OFF` if you
want to exclude previously installed viewer files.

## Launch bridge and sensors

The combined launch starts the MAVLink bridge, Sonar 3D-15 driver, A50 DVL
driver, and Water Linked UGPS G2 interface:

```bash
ros2 launch bridge bluerov_sensors.launch.py
```

It uses the existing driver defaults: host Ethernet `192.168.2.1`, BlueOS
`192.168.2.2`, sonar `192.168.2.50`, and DVL `192.168.2.95`. The sonar is
also reachable at its fallback address `192.168.194.96`. The UGPS driver
polls `http://192.168.2.94` directly. Override addresses with
`sonar_ip:=<address>`, `dvl_ip:=<address>`, and `ugps_url:=http://<address>`.

The UGPS publishes the G2-computed locator position without a BlueOS
extension. Its topics are `/auv/ugps/position_relative`
(`geometry_msgs/msg/Vector3Stamped`), `/auv/ugps/position_ned`
(`geometry_msgs/msg/Vector3Stamped`), and `/auv/ugps/position_global`
(`geographic_msgs/msg/GeoPointStamped`). To omit it from a launch, set
`ugps_enabled:=false`.

To start the optional UDP viewer headlessly, build it with
`BRIDGE_ENABLE_VIDEO_VIEWER=ON` and run:

```bash
ros2 launch bridge bluerov_sensors.launch.py camera_enabled:=true
```

The viewer listens on UDP port `5601` by default, leaving `5600` available for
QGroundControl. Override it with `camera_port:=<port>` when launching.
For a display window, run `ros2 launch bridge bluerov_video_viewer.launch.py`.

The combined launch publishes viewer images on `/camera/image_raw`.
To also publish `sensor_msgs/msg/CameraInfo` on `/camera/camera_info`, set
`publish_camera_info: true` under `bluerov_video_viewer.ros__parameters` in
[`param/bluerov_video.yaml`](param/bluerov_video.yaml) and restart the launch.
Each pair shares a timestamp, frame ID, and image dimensions. The viewer
publishes zero intrinsics to indicate an uncalibrated camera.
`bag_recored` records both compass topics, all three UGPS position topics,
the sonar point cloud, and `/sonar/imu/data_raw` by default.

Camera recording is enabled by default and includes `CameraInfo` when the
viewer publishes it. Disable or explicitly enable camera recording with:

```bash
ros2 run bridge bag_recored --no-camera -o bag_without_camera
ros2 run bridge bag_recored --camera -o bag_with_camera
```
