# Jetson ROS 2 작업공간

`src/yolo_perception`은 Intel RealSense D435의 RGB 영상과 정렬된 깊이 영상에서 YOLO11n으로 물체를 검출하고 카메라 기준 XYZ를 계산한다. 입력과 출력 토픽은 [패키지 문서](src/yolo_perception/README.md)에, Jetson에서 확인한 동작은 [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md)에 있다.

Jetson에서 `~/ros2_ws`는 기존 센서 환경을 사용하는 YOLO 실기 검증용이고, `~/jetson_car/jetson`은 STM32 브리지·SSH 키보드 릴레이와 팀 ROS 2 패키지의 빌드용이다. 팀 작업공간에서 YOLO를 직접 빌드하는 절차도 아래에 있다. 각 터미널에서 먼저 `source /opt/ros/jazzy/setup.bash`를 실행한 뒤, 해당 작업공간의 `install/setup.bash`를 불러온다.

## Windows VS Code와 WSL2

WSL2 Ubuntu 24.04에 [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)를 준비한다. 개인 Fork 클론의 `jetson/` 디렉터리를 VS Code WSL 확장으로 연다. 이미 클론했다면 기존 디렉터리를 사용한다.

```bash
git clone --branch feature/jetson-vision https://github.com/yhsys0429-create/jetson_car.git ~/jetson_car
cd ~/jetson_car/jetson
code .
```

팀 원본에서 직접 작업하는 경우에는 `git clone https://github.com/LeeKiBeom1/jetson_car.git ~/jetson_car`로 클론할 수 있다. 개인 Fork를 클론한 경우 `origin`은 개인 Fork이고, 팀 원본은 `upstream`으로 등록해 사용한다.

ROS 2 Jazzy 설치 후 빌드와 녹화 재생에 필요한 패키지를 확인하고, 아래 목록에서 빠진 항목만 설치한다.

```bash
sudo apt install python3-colcon-common-extensions python3-venv \
  python3-numpy python3-opencv ros-jazzy-cv-bridge \
  ros-jazzy-message-filters ros-jazzy-vision-msgs \
  ros-jazzy-rosbag2 ros-jazzy-rosbag2-storage-mcap
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select yolo_perception
source install/setup.bash
```

WSL에서는 ROS 2 모듈, `cv_bridge`, PyTorch, Ultralytics를 함께 사용할 수 있는 기존 Python 환경을 우선 사용한다. 아래는 호환되는 환경이 없을 때 프로젝트 전용 CPU 환경을 만드는 예다.

```bash
python3 -m venv --system-site-packages "$HOME/.venvs/jetson-car"
yolo_python="$HOME/.venvs/jetson-car/bin/python"
"$yolo_python" -m pip install torch torchvision --index-url https://download.pytorch.org/whl/cpu
"$yolo_python" -m pip install 'numpy<2' 'opencv-python==4.11.0.86' ultralytics
"$yolo_python" -m unittest discover -s src/yolo_perception/test
```

위 경로는 새 환경을 만드는 예시다. 기존에 검증한 `jetson/.venv`와 시스템 OpenCV 구성은 [PROJECT_CONTEXT.md](PROJECT_CONTEXT.md#wsl2-개발-환경-및-cpu-검증)에 기록돼 있다.

## 센서 없이 YOLO 확인

YOLO11n 가중치와 MCAP 녹화 폴더를 별도로 준비한다. 녹화 폴더에는 `metadata.yaml`과 `.mcap` 파일이 필요하다. 녹화에 RGB, 정렬 깊이, 정렬 깊이의 CameraInfo 토픽이 포함돼 있어야 한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run --prefix "$HOME/.venvs/jetson-car/bin/python" yolo_perception yolo_node \
  --ros-args -p device:=cpu -p model_path:="$HOME/models/yolo11n.pt" -p use_sim_time:=true
```

기존 환경을 사용하는 경우 위 명령의 Python과 `model_path`를 실제 경로로 바꾼다.

별도 WSL 터미널에서 `source /opt/ros/jazzy/setup.bash`를 실행한 뒤 `ros2 bag play /path/to/bag --clock --rate 0.5`로 녹화를 재생한다. `/perception/detections`와 `/perception/annotated_image`에서 결과를 확인한다.

## Jetson에서 실기 확인

### 기존 Jetson 작업공간에서 YOLO 배포

WSL에서 검증한 커밋을 개인 Fork에 Push한다. Jetson에 SSH로 접속한 뒤 Git 클론에서 작업 트리와 브랜치를 확인하고 Pull한다. 아래 예시는 클론이 `~/jetson_car`에 있고, `origin`이 개인 Fork이며, 현재 브랜치가 `feature/jetson-vision`인 경우다.

```bash
cd ~/jetson_car
git status --short --branch
```

작업 트리가 깨끗하고 브랜치가 맞으면 다음을 실행한다.

```bash
git pull --ff-only origin feature/jetson-vision
git rev-parse HEAD
```

Pull 결과가 WSL에서 검증한 커밋인지 확인한다. 첫 배포 전에 `~/ros2_ws/src`에서 기존 `yolo_perception` 소스와 로컬 변경을 확인한다. 기존 패키지가 있으면 변경 내용을 비교하고 보존한 뒤 연결 방식을 결정한다. 같은 이름의 패키지가 없고 대상 경로가 비어 있으면 다음과 같이 패키지 폴더를 연결할 수 있다.

```bash
ln -sT "$HOME/jetson_car/jetson/src/yolo_perception" "$HOME/ros2_ws/src/yolo_perception"
```

이 링크는 최초 연결 시 사용한다. 이후 Pull은 링크 대상 소스를 갱신한다. `~/ros2_ws`에서 `colcon list --base-paths src`를 실행해 `yolo_perception`이 한 번만 발견되는지 확인하고, 기존 빌드 옵션으로 해당 패키지만 빌드한다. 기본 colcon 설치 레이아웃을 사용하는 예시는 다음과 같다.

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select yolo_perception
```

새 실행 터미널에서 Jazzy를 불러온 뒤 `source ~/ros2_ws/install/setup.bash`를 실행한다.

### 팀 저장소 작업공간에서 YOLO 직접 빌드

팀 저장소의 작업공간에서 YOLO를 직접 사용한다면 다음과 같이 빌드한다.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select yolo_perception
```

새 실행 터미널에서 Jazzy를 불러온 뒤 `source ~/jetson_car/jetson/install/setup.bash`를 실행한다. 공용 브랜치의 패키지 문서에는 빌드 전 `source ~/yolo_venv/bin/activate`도 포함돼 있었다. 아래 패키지 문서의 실행 명령은 `--prefix`로 Jetson용 Python을 지정한다.

두 작업공간 모두 [패키지 문서](src/yolo_perception/README.md)에 따라 D435 정렬 깊이를 활성화하고, Jetson용 PyTorch가 설치된 Python과 로컬 YOLO11n 가중치로 노드를 실행한 뒤 두 출력 토픽을 확인한다.

## Jetson에서 STM32 브리지 실행

ROS 2 소스는 팀 저장소의 `jetson/src/`에서 수정한다. Jetson에서 STM32 브리지를 빌드하고 실행한다.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select stm32_bridge
source install/setup.bash
ros2 run stm32_bridge serial_bridge
```

맥의 무선 키보드 조작 도구는 이 작업공간에서 빌드한 `keyboard_relay`를 SSH로 실행한다. SSH 릴레이는 `~/jetson_car/jetson/install/setup.bash`와 `~/jetson_car/jetson/install/stm32_bridge/lib/stm32_bridge/keyboard_relay`를 사용하므로 이 작업공간의 패키지별 설치 경로를 사용한다. 브리지는 STM32의 기본 USB 포트 `/dev/ttyACM0`을 사용한다.

## LiDAR와 레이저 오도메트리 의존성

팀 작업공간 `~/jetson_car/jetson`에서 외부 패키지가 필요한 경우 `vcs import src < third_party.repos`로 지정된 커밋을 내려받는다. 이 명령에는 `vcstool`이 필요하다. 이후 같은 작업공간에서 `colcon build --symlink-install`로 빌드한다. 외부 소스와 빌드 결과는 `.gitignore`로 제외한다.
