# Jetson ROS 2 작업공간

`src/yolo_perception`은 Intel RealSense D435의 RGB 영상과 정렬된 깊이 영상에서 YOLO11n으로 물체를 검출하고 카메라 기준 XYZ를 계산한다. 입력과 출력 토픽은 [패키지 문서](src/yolo_perception/README.md)에, Jetson에서 확인한 동작은 [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md)에 있다.

## Windows VS Code와 WSL2

WSL2 Ubuntu 24.04에 [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)를 준비한다. 팀 저장소의 `jetson/` 디렉터리를 VS Code WSL 확장으로 연다.

```bash
git clone https://github.com/LeeKiBeom1/jetson_car.git ~/jetson_car
cd ~/jetson_car/jetson
code .
```

ROS 2 Jazzy 설치 후 작업공간의 빌드와 센서 녹화 재생에 필요한 패키지를 준비한다.

```bash
sudo apt install python3-colcon-common-extensions python3-venv \
  python3-numpy python3-opencv ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-vision-msgs \
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select yolo_perception
source install/setup.bash
```

WSL에서 사용할 CPU용 Python 환경을 구성하고 깊이 계산 단위 테스트를 실행한다.

```bash
python3 -m venv --system-site-packages "$HOME/.venvs/jetson-car"
yolo_python="$HOME/.venvs/jetson-car/bin/python"
"$yolo_python" -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
"$yolo_python" -m pip install 'numpy<2' 'opencv-python==4.11.0.86' ultralytics
"$yolo_python" -m unittest discover -s src/yolo_perception/test
```

## 센서 없이 YOLO 확인

YOLO11n 가중치와 MCAP 녹화 폴더를 별도로 준비한다. 녹화 폴더에는 `metadata.yaml`과 `.mcap` 파일이 필요하다. 녹화에 RGB, 정렬 깊이, 정렬 깊이의 CameraInfo 토픽이 포함돼 있어야 한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run --prefix "$HOME/.venvs/jetson-car/bin/python" yolo_perception yolo_node \
  --ros-args -p device:=cpu -p model_path:="$HOME/models/yolo11n.pt" -p use_sim_time:=true
```

별도 WSL 터미널에서 `source /opt/ros/jazzy/setup.bash`를 실행한 뒤 `ros2 bag play /path/to/bag --clock --rate 0.5`로 녹화를 재생한다. `/perception/detections`와 `/perception/annotated_image`에서 결과를 확인한다.

## Jetson에서 실기 확인

팀 저장소의 `jetson/`에서 위와 같이 `yolo_perception`을 빌드한다. 실제 D435를 연결한 뒤 [패키지 문서](src/yolo_perception/README.md)에 따라 정렬 깊이를 활성화한다. 추론에는 Jetson용 PyTorch가 설치된 Python과 로컬 YOLO11n 가중치를 사용한다.

## Jetson에서 STM32 브리지 실행

ROS 2 소스는 팀 저장소의 `jetson/src/`에서 수정한다. Jetson에서 STM32 브리지를 빌드하고 실행한다.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select stm32_bridge
source install/setup.bash
ros2 run stm32_bridge serial_bridge
```

맥의 무선 키보드 조작 도구는 이 작업공간에서 빌드한 `keyboard_relay`를 SSH로 실행한다. 브리지는 STM32의 기본 USB 포트 `/dev/ttyACM0`을 사용한다.

## LiDAR와 레이저 오도메트리 의존성

LiDAR 드라이버(`sllidar_ros2`)와 레이저 오도메트리(`rf2o_laser_odometry`)는 `src/`에 포함돼 있다. 원본 저장소 주소와 포함한 버전은 [third_party.repos](third_party.repos)에 기록한다.

ROS 2 Jazzy 환경과 패키지의 시스템 의존성을 준비한 뒤, 작업공간 루트에서 네 패키지를 함께 빌드한다.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
