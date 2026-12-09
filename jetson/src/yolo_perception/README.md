# yolo_perception

ROS 2 Jazzy package that runs YOLO11n on synchronized RealSense RGB and aligned
Depth images.

## Start the camera

In a first terminal, enable Depth-to-Color alignment on the running camera:

```bash
source /opt/ros/jazzy/setup.bash
ros2 param set /camera/camera align_depth.enable true
```

For a new camera session, start the driver with alignment enabled instead:

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

## Build and run the perception node

In a second terminal, run the build command from the workspace root
(`jetson/` in the team repository). Activating `yolo_venv` ensures the node uses the Python
environment that contains Ultralytics and CUDA-enabled PyTorch.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
source ~/yolo_venv/bin/activate
colcon build --packages-select yolo_perception
source install/setup.bash
ros2 run --prefix "$HOME/yolo_venv/bin/python" yolo_perception yolo_node
```

The `--prefix` selects the Python interpreter that has Ultralytics and
CUDA-enabled PyTorch installed. The default model path is
`~/yolo_venv/yolo11n.pt`; override it with the `model_path` ROS parameter if the
model is stored elsewhere.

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
