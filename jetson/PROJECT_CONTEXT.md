# YOLO 인식 프로젝트 기록

`jetson/`의 `yolo_perception`은 RealSense D435의 RGB 영상에서 YOLO11n으로 물체를 검출하고 정렬 깊이 영상으로 카메라 기준 거리를 계산한다. 환경 구성과 실행 방법은 [README.md](README.md)에 있다.

## Jetson에서 확인한 동작

- ROS 2 Jazzy에서 패키지가 빌드되고, 깊이 샘플링 단위 테스트 4개가 통과했다.
- 실제 D435 영상으로 `/perception/detections`와 `/perception/annotated_image` 발행을 확인했다.
- 검증 당시 RGB와 정렬 깊이는 640×480이었고, 인코딩은 각각 `rgb8`과 `16UC1`이었다. 두 영상의 프레임은 `camera_color_optical_frame`이었다.

## 거리 계산

검출 상자 중앙의 5×5 영역에서 유효한 깊이의 중앙값을 사용한다. 카메라 내부 파라미터 `fx`, `fy`, `cx`, `cy`로 픽셀 좌표 `(u, v)`를 카메라 좌표계의 미터 단위로 변환한다.

- `X = (u - cx) × Z / fx`이며 오른쪽이 양의 방향이다.
- `Y = (v - cy) × Z / fy`이며 아래쪽이 양의 방향이다.
- `Z`는 카메라 전방의 깊이다.

유효한 깊이가 없으면 검출 결과의 XYZ는 기본값 `(0, 0, 0)`이다. 후속 노드는 이 값을 거리 미측정으로 처리한다.

## 남은 검증

컵을 대상으로 한 단일 실기 검증에서 계산한 직선거리 약 0.181 m와 실측 약 0.25 m 사이에 약 0.07 m 차이가 있었다. 검출 상자 중심의 깊이 샘플링 정확도를 추가로 검증해야 한다. 객체 추적 ID는 아직 구현되지 않았다.

## 주행 및 지도 작업 (2026-12-18)

- 맥의 `firmware/f411/keyboard_drive.py`와 젯슨의 `launch/jetson_car.launch.py`로 STM32 브리지, LiDAR, RF2O, RViz, SLAM 또는 AMCL을 통합 실행한다.
- RViz는 `config/jetson_car.urdf`로 차체 및 네 바퀴를 표시한다. 차량의 위치와 방향은 기존 TF를 사용한다.
- 복도 지도는 젯슨의 `maps/hallway.pgm`, `maps/hallway.yaml`에 저장했다. Map Server 및 AMCL 위치 추정 모드의 실차 주행을 확인했다. 실행 중인 매핑의 저장은 `--save-map hallway`, 기존 지도 위치 추정은 `--localization hallway`로 실행한다.
- 관련 작업 기록은 [매핑 통합 실행](../docs/05-mapping-drive-launch.md), [지도 저장 및 위치 추정](../docs/07-map-save-localization.md)에 있다. Nav2 자율주행 모드는 아래 작업 기록을 참고한다.

## PI 속도 제어 (2026-12-18)

- STM32 내부에 바퀴별 PI 속도 제어를 추가하고 기존 PWM 모드와 RPM 모드를 `M` 키로 전환한다. 젯슨은 `/stm32/pwm` 및 `/stm32/rpm`을 중계한다.
- 초기 시험 범위는 목표 0~15 RPM, PI 출력 상한 20%이다. 바퀴를 공중에 띄운 상태에서 5·10·15 RPM 목표 추종, 기존 PWM 제어 및 정지 동작을 확인했다.
- 전원 켠 바닥 주행에서 전진·후진 목표 5·10·15 RPM 추종과 정지를 확인했다. 최대 적용 PWM은 19.8%였으며 더 높은 목표 RPM 또는 다른 부하 조건은 추가 검증 대상이다. 자세한 결과는 [PI 속도 제어 작업 기록](../docs/08-pi-speed-control.md)에 있다.
- 추가 바닥 시험으로 최대 목표 RPM을 35, PI 출력 상한을 40%로 확장했다. 최종 전진·후진 35 RPM 시험(각 5초 이상)에서 네 바퀴 목표 추종과 정지를 확인했으며 사용자 주행 속도 만족을 확인했다.

## 차량 속도 명령 변환 (2026-12-18)

- `stm32_bridge/cmd_vel_to_rpm`이 `/cmd_vel`의 차량 기준 전후·좌우·회전 속도를 메카넘 운동학으로 바퀴별 목표 RPM으로 변환한다. 35 RPM을 넘는 조합은 동일 비율로 제한하며 자동 입력 `/stm32/auto_rpm`을 사용한다.
- `serial_bridge`의 `control_source`로 수동 입력과 자동 입력을 배타적으로 선택한다. 자동 변환은 `launch/cmd_vel_control.launch.py`로 실행한다. 입력 타임아웃과 명시적 STOP 처리를 모의 및 실기 시험했다.
- 바퀴를 띄운 실기에서 전후진·횡이동·회전·복합 명령을 검증했다. 바닥 주행에서 Nav2 목표점 연동을 확인했다. [작업 기록](../docs/09-cmd-vel-control.md)

## Nav2 목표점 자율주행 (2026-12-18)

- 맥에서 `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --navigation hallway`를 실행하면 저장 지도, 위치 추정, RViz와 Nav2를 통합 실행한다. RViz 2D Pose Estimate로 초기 위치를 지정한 뒤 Nav2 Goal로 목표를 지정한다.
- NavFn 경로 계획, 메카넘 DWB 제어, 라이다 기반 Collision Monitor, 자동 모터 제어를 연결했다. RF2O의 차량 기준 횡이동 속도를 발행하도록 수정했다.
- 복도 실차에서 약 0.59 m 떨어진 지도 목표까지 주행하여 Nav2 성공 결과와 사용자의 실제 도착 확인을 얻었다. 장거리·장애물 회피 및 정량 오차 검증은 남아 있다. [작업 기록](../docs/10-nav2-navigation.md)
