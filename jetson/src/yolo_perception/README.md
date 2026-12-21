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

The node publishes a detection array for each successfully processed synchronized
RGB and aligned depth pair, even when there are no detections. Conversion errors,
unsupported depth encodings and mismatched dimensions skip the pair. Each detection includes its class name and confidence score.
When valid depth and camera intrinsics are available, `detection.results[0].pose.pose.position` contains the
object center in meters in the camera optical frame. The annotated image also
shows the Euclidean range. Depth is sampled as the median of valid values in a
5-by-5 pixel region around the bounding-box center.

## Jetson에서 확인한 동작

- ROS 2 Jazzy에서 패키지가 빌드되고, 깊이 샘플링 단위 테스트 4개가 통과했다.
- 실제 D435 영상으로 `/perception/detections`와 `/perception/annotated_image` 발행을 확인했다.
- 검증 당시 RGB와 정렬 깊이는 640×480이었고, 인코딩은 각각 `rgb8`과 `16UC1`이었다. 두 영상의 프레임은 `camera_color_optical_frame`이었다.

## 거리 계산

검출 상자 중앙의 5×5 영역에서 유효한 깊이의 중앙값을 사용한다. 카메라 내부 파라미터 `fx`, `fy`, `cx`, `cy`로 픽셀 좌표 `(u, v)`를 카메라 좌표계의 미터 단위로 변환한다.

- `X = (u - cx) × Z / fx`이며 오른쪽이 양의 방향이다.
- `Y = (v - cy) × Z / fy`이며 아래쪽이 양의 방향이다.
- `Z`는 카메라 전방의 깊이다.

유효한 깊이나 카메라 내부 파라미터가 없으면 검출 결과의 XYZ는 기본값 `(0, 0, 0)`이다. 후속 노드는 이 값을 거리 미측정으로 처리해야 한다. 현재 통합 주행 코드에서는 이 결과를 구독하는 노드를 확인하지 못했다.

## 남은 검증

컵을 대상으로 한 단일 실기 검증에서 계산한 직선거리 약 0.181 m와 실측 약 0.25 m 사이에 약 0.07 m 차이가 있었다. 검출 상자 중심의 깊이 샘플링 정확도를 추가로 검증해야 한다. 객체 추적 ID는 아직 구현되지 않았다.
