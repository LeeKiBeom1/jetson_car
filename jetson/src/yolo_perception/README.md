# yolo_perception

ROS 2 Jazzy package that runs YOLO11n on synchronized RealSense RGB and aligned
Depth images.

## Start the camera

In a first terminal, enable Depth-to-Color alignment on the running camera:

```bash
source /opt/ros/jazzy/setup.bash
ros2 param set /camera/camera align_depth.enable true
```

For a new camera session, source ROS 2 Jazzy and, if the driver was built in an
overlay workspace, source that workspace before launching with alignment
enabled. The example below uses a driver installed in `~/ros2_ws`. If the
driver is installed in the team workspace, source
`~/jetson_car/jetson/install/setup.bash`. If the driver is available from Jazzy,
source just the Jazzy setup.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

## Build and run on Jetson

Follow the [Jetson deployment steps](../../README.md#jetson에서-실기-확인)
for the build commands. Use `~/ros2_ws` for validation with the existing Jetson
sensor setup, or `~/jetson_car/jetson` to build directly in the team workspace.

In a fresh terminal, source Jazzy and the install setup for the workspace where
you built the package. This example uses `~/ros2_ws` and `~/yolo_venv`. For the
team workspace, use `source ~/jetson_car/jetson/install/setup.bash` as the
workspace setup command.

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 pkg prefix yolo_perception
ros2 run --prefix "$HOME/yolo_venv/bin/python" yolo_perception yolo_node
```

The `--prefix` selects the Python interpreter that has Ultralytics and
CUDA-enabled PyTorch installed. The default model path is
`~/yolo_venv/yolo11n.pt`; override it with the `model_path` ROS parameter if the
model is stored elsewhere.

For WSL2 rosbag validation, follow the [WSL2 replay steps](../../README.md#센서-없이-yolo-확인)
and set `device:=cpu` and `model_path` to the local weights file.

## Topics

- Input: `/camera/camera/color/image_raw` (`sensor_msgs/msg/Image`)
- Aligned Depth: `/camera/camera/aligned_depth_to_color/image_raw` (`sensor_msgs/msg/Image`)
- Camera calibration: `/camera/camera/aligned_depth_to_color/camera_info` (`sensor_msgs/msg/CameraInfo`)
- Annotated output: `/perception/annotated_image` (`sensor_msgs/msg/Image`)
- Detection output: `/perception/detections` (`vision_msgs/msg/Detection2DArray`)

The detection array is published for every input frame, including frames with
no detections. Each detection includes its class name and confidence score.
When valid Depth is available, `detection.results[0].pose.pose.position` contains the
object center in meters in the camera optical frame. The annotated image also
shows the Euclidean range. Depth is sampled as the median of valid values in a
5-by-5 pixel region around the bounding-box center.
