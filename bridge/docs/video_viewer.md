# BlueROV UDP video viewer

An optional executable in the `bridge` package receives the BlueROV H.264 camera
stream over RTP/UDP, decodes it with GStreamer, and displays it through OpenCV.
It can optionally publish every decoded frame as a ROS 2 image topic for use by
recording, perception, or visualization nodes.

## Features

- Receives the standard H.264/RTP BlueROV stream on a configurable UDP port.
- Displays decoded video in a resizable OpenCV window.
- Optionally publishes `sensor_msgs/msg/Image` frames on `/image_raw` using
  sensor-data QoS.
- Drops old buffered frames to keep latency low.
- Accepts a completely custom GStreamer pipeline, including NVIDIA Jetson
  hardware decoding.
- Press `q` or Escape in the video window to stop the node.

## Requirements

- Ubuntu with ROS 2 Jazzy
- A C++17 compiler
- OpenCV (core and highgui)
- GStreamer H.264/RTP plugins

Install the required Ubuntu packages:

```bash
sudo apt update
sudo apt install libopencv-dev gstreamer1.0-tools \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
  gstreamer1.0-plugins-bad gstreamer1.0-libav
```

## Build

From the ROS 2 workspace containing `bluerov_core`:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select bridge --cmake-args -DBRIDGE_ENABLE_VIDEO_VIEWER=ON
source install/setup.bash
```

## Configuration

Edit [`param/bluerov_video.yaml`](../param/bluerov_video.yaml):

```yaml
bluerov_video_viewer:
  ros__parameters:
    port: 5601
    pipeline: ""
    window_name: "BlueROV camera"
    frame_id: "bluerov_camera"
    show_window: true
    publish_ros_topic: true
    publish_camera_info: false
```

| Parameter | Launch default | Description |
| --- | --- | --- |
| `port` | `5601` | Local UDP port carrying the H.264/RTP stream. |
| `auto_port_fallback` | `true` | Try the other standard port (5600 or 5601) if binding fails or no frames arrive. |
| `pipeline` | empty | Complete custom GStreamer pipeline. Empty uses the generated default pipeline. |
| `window_name` | `BlueROV camera` | Title of the display window. |
| `frame_id` | `bluerov_camera` | Frame ID assigned to published image messages. |
| `frame_timeout` | `2.0` | Seconds without a decoded frame before restarting the pipeline. |
| `reconnect_interval` | `1.0` | Seconds to wait before retrying a failed pipeline. |
| `show_window` | `true` | Enables or disables the OpenCV display window. |
| `publish_ros_topic` | `true` | Enables or disables publication of `/image_raw`. |
| `publish_camera_info` | `false` | Publishes `/camera_info` alongside `/image_raw` when both publication options are enabled. |

The receiver listens on all local network interfaces. In BlueOS, configure the
video stream destination to use the current PC's IP address and the same UDP
`port` specified in `param/bluerov_video.yaml`. The stream will not arrive if
BlueOS points to another computer, an old DHCP address, or a different port.
With fallback enabled, the generated pipeline alternates between 5601 and 5600
on errors or frame timeouts. BlueOS must send to the port selected. Disable
`auto_port_fallback` to use only the configured port. Custom pipelines manage
their own ports and are not changed by fallback.

To find the current PC network addresses, run:

```bash
ip -brief address
```

## Run

Start the BlueROV camera stream, source the workspace, and launch the node:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch bridge bluerov_video_viewer.launch.py
```

Parameters can also be overridden from the command line. For example, use port
`5601`, show the video, and disable ROS image publication. BlueOS must also be
configured to stream to port `5601` on this PC:

```bash
ros2 run bridge bluerov_video_viewer_node --ros-args \
  -p port:=5601 \
  -p publish_ros_topic:=false
```

For a headless ROS image bridge without a display window:

```bash
ros2 run bridge bluerov_video_viewer_node --ros-args \
  -p port:=5601 \
  -p show_window:=false \
  -p publish_ros_topic:=true
```

## ROS 2 interface

When `publish_ros_topic` is enabled, the node publishes:

```text
/image_raw  sensor_msgs/msg/Image  (BGR8)
```

Set `publish_camera_info: true` to also publish `sensor_msgs/msg/CameraInfo`
on `/camera_info`. It carries the decoded image dimensions, timestamp, and
frame ID. Its intrinsics are zero because no camera calibration is loaded.

Confirm that frames are being published:

```bash
ros2 topic hz /image_raw
```

The stream can also be viewed with a ROS image viewer:

```bash
ros2 run rqt_image_view rqt_image_view /image_raw
```

## Jetson hardware decoding

On a Jetson with the NVIDIA GStreamer plugins installed, replace the generated
pipeline by setting `pipeline` in the YAML file, or pass one directly:

```bash
ros2 run bridge bluerov_video_viewer_node --ros-args \
  -p pipeline:='udpsrc port=5600 caps="application/x-rtp,media=video,encoding-name=H264,payload=96" ! rtph264depay ! nvv4l2decoder ! nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink max-buffers=1 drop=true sync=false'
```

Any custom pipeline must end with an `appsink` that supplies BGR frames.

## Troubleshooting

Check whether UDP packets are reaching the computer:

```bash
sudo tcpdump -ni any udp port 5600
```

Check the required GStreamer elements:

```bash
gst-inspect-1.0 udpsrc
gst-inspect-1.0 rtph264depay
gst-inspect-1.0 avdec_h264
```

If there is no video:

1. Confirm that BlueOS is sending H.264/RTP to the current PC's IP address and
   the port configured in `param/bluerov_video.yaml`.
2. Allow the UDP port through the computer firewall.
3. Verify that another application is not already using the same UDP port.

## License

The viewer is licensed under the [MIT License](video_viewer_LICENSE).
