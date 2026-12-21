# Jetson ROS 2 작업공간

Jetson은 ROS 2 Jazzy에서 센서와 주행 노드를 실행한다. Mac은 SSH로 세션을 시작하고 키보드 입력을 전달한다. [시스템 설계](../docs/architecture.md)에서 모드별 데이터 흐름을 확인할 수 있다.

## Jetson 준비 및 빌드

- 기본 경로는 `~/jetson_car/jetson`이다. [src](src/)에는 `stm32_bridge`, `yolo_perception`, `sllidar_ros2`, `rf2o_laser_odometry`가 포함된다. 외부 패키지의 기준 버전은 [third_party.repos](third_party.repos)에 있다.
- ROS 2 Jazzy, colcon과 각 패키지 의존성을 준비한다. 통합 실행에는 SLAM Toolbox, Nav2와 RViz 플러그인, robot_state_publisher 및 TF 도구도 필요하다. RViz는 Jetson의 그래픽 세션 `:1.0`을 사용한다.
- [통합 실행 코드](launch/jetson_car.launch.py)는 LiDAR `/dev/ttyUSB0`과 STM32 `/dev/ttyACM0`을 확인한다. 장치 권한과 다른 세션의 점유 여부를 확인한다.

```bash
cd ~/jetson_car/jetson
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

브리지만 다시 빌드하려면 빌드 명령에 `--packages-select stm32_bridge`를 추가한다. 새 Jetson 터미널에서는 위 작업 경로와 두 setup 파일을 다시 적용한다.

## Mac에서 주행 모드 선택

Mac에서 저장소 루트를 열고 아래를 준비한다. 주소는 기존 차량 예시이며 SSH 호스트 키가 확인된 상태여야 한다. [키보드 조작법](../firmware/README.md)과 정지 방법을 먼저 확인한다.

```bash
cd firmware/f411
host=jetson@10.10.16.180
```

> 주행 모드는 한 번에 하나만 실행한다. 통합 모드는 브리지를 직접 시작한다. 별도로 실행한 브리지를 먼저 종료한다. 차량의 이동 공간을 확보하고 출력과 바퀴가 정지한 상태에서 시작한다.

### 수동 주행만 실행

Jetson에서 빌드 환경을 적용한 뒤 `ros2 run stm32_bridge serial_bridge`를 실행한다. Mac에서 다음 명령으로 `keyboard_relay`와 조작 창을 연결한다.

```bash
python3 keyboard_drive.py --ssh "$host"
```

### 매핑과 지도 저장

Mac에서 다음 명령으로 SLAM과 수동 주행을 시작한다. RViz에서 스캔과 지도를 확인한다.

```bash
python3 keyboard_drive.py --ssh "$host" --mapping
```

지도는 자동 저장되지 않는다. 매핑을 유지한 채 **별도 Mac 터미널**에서 같은 작업 폴더와 host 변수를 준비하고 새 이름을 지정한다.

```bash
python3 keyboard_drive.py --ssh "$host" --save-map hallway_new
```

Jetson의 [maps](maps/)에 PGM과 YAML이 생긴다. 첫 글자는 영숫자, 이후에는 영숫자·밑줄·하이픈만 허용한다. 둘 중 하나라도 이미 존재하면 저장을 거부한다. 저장소의 `hallway`는 기존 복도 지도다.

### 저장 지도에서 수동으로 위치 추정

```bash
python3 keyboard_drive.py --ssh "$host" --localization hallway
```

RViz의 **2D Pose Estimate**로 현재 위치와 방향을 지정한다. 지도와 스캔 정렬, 차량 표시를 확인한다. 센서 데이터, STM32 응답과 지도 기준 좌표 변환이 준비되면 키보드 창이 열린다.

### Nav2 목표점 주행

```bash
python3 keyboard_drive.py --ssh "$host" --navigation hallway
```

RViz에서 **2D Pose Estimate**를 지정한다. 위치와 스캔 정렬, Navigation 2 활성화 및 주변 상태를 확인한 뒤 **Nav2 Goal**로 목표를 지정한다. 이 모드는 키보드 주행 창을 열지 않는다. [단거리 시험과 남은 검증](../docs/history/10-nav2-navigation.md)을 참고한다.

### 종료 및 확인

수동 주행은 키를 놓고 정지를 확인한 뒤 창을 닫는다. 단독 브리지는 Jetson에서 따로 종료한다. 자율주행은 RViz에서 목표를 취소하고 정지를 확인한 뒤 Mac의 실행 터미널에서 Ctrl+C로 세션을 끝낸다. 실제 바퀴 정지, PWM·RPM 0과 관련 프로세스 및 장치 해제를 확인한다. SSH가 끊겼다는 사실만으로 정지를 판단하지 않는다.

## 속도 변환 단독 시험

[단독 Launch](launch/cmd_vel_control.launch.py)는 자동 브리지와 속도 변환기만 시작한다. **Collision Monitor가 없으며 외부 `/cmd_vel` 입력이 모터 명령으로 이어질 수 있다.** 기존 발행자와 주행 세션을 확인하고 모터 구동을 차단한 시험 환경에서 시작한다. Jetson 작업공간에서 실행한다.

```bash
ros2 launch launch/cmd_vel_control.launch.py
```

## D435와 YOLO

Jetson의 카메라 정렬, 모델 경로, 실행 명령과 기존 거리 측정 결과는 [패키지 안내](src/yolo_perception/README.md)에 있다. 아래는 센서 녹화본으로 개발할 때 사용하는 별도 환경이다.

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
