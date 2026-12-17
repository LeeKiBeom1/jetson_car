# 작업 5번. 매핑 및 키보드 주행 통합 실행

- 작성일 2026-12-17
- 목적: 젯슨을 부팅한 후 맥에서 명령어 한 번으로 매핑과 키보드 주행을 실행한다.

## 협의한 동작

- 실행 명령: `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --mapping`
- 기존 VNC 서버의 자동 시작 설정을 사용한다. RViz는 젯슨의 VNC 표시 화면 `:1`에서 실행한다.
- TF(앞쪽 0.07 m), RF2O, 라이다, SLAM Toolbox(작업 4번 YAML), RViz, STM32 Bridge를 시작한다. TF 및 RF2O의 스캔 구독을 확인한 뒤 라이다를 실행한다.
- 실제 `/scan`, `/odom_rf2o`, `/map` 데이터와 STM32의 PING/PONG 및 STOP 응답을 확인한 뒤 기존 키보드 주행 창을 연다.
- 기존 PWM 초기값 0%와 키보드 조작 방식을 사용한다.
- 키보드 주행 창을 닫거나 SSH 연결이 끊기면 주행 정지 후 이번 실행에서 시작한 노드를 종료한다. 지도 자동 저장은 이번 범위에 포함하지 않는다.

## 구현 범위

- `jetson/launch/jetson_car.launch.py`: ROS 2 Launch 구성 및 SSH 세션 수명 관리.
- `firmware/f411/keyboard_drive.py`: 기존 SSH 실행 경로에 `--mapping` 옵션 추가.
- 작업 4번 설정과 기존 ROS 2 패키지를 사용한다.

## 종료 검증 후 협의한 보완

- RF2O의 루프가 ROS 종료 신호를 받는 시점에 rate.sleep()에서 예외가 발생한다. ROS가 종료된 경우에만 루프를 끝내도록 기존 소스의 종료 처리를 수정하고 RF2O 패키지를 다시 빌드한다.
- Launch 종료가 시작된 후 중복 종료 이벤트를 발생시키지 않는다.
- RViz 화면은 지도, 라이다 스캔, 격자만 표시하도록 기존 설정을 실행 중 임시 파일로 결합한다. RF2O의 반복 로그는 Launch 로그 파일에 기록한다.

## 검증

- 매핑 옵션을 실행하여 각 노드와 지도 데이터, STM32 응답, 주행 창 초기 상태를 확인한다.
- 주행 창을 닫고 이번 실행에서 시작한 노드가 종료됐는지 확인한다.

## 실기 검증 결과

- 맥에서 통합 명령어로 TF, RF2O, 라이다, SLAM, RViz, STM32 Bridge와 키보드 주행 창을 실행했다. `/scan`, `/odom_rf2o`, `/map` 및 STM32 PONG·STOP 응답을 확인했다.
- 초기 PWM과 바퀴별 실측 RPM이 모두 0인 상태를 확인했다. 실제 주행은 이번 실행 시험에서 진행하지 않았다.
- RF2O 종료 예외를 수정한 뒤 `colcon build --symlink-install --packages-select rf2o_laser_odometry`에 성공했다.
- 사용자가 키보드 창을 닫은 뒤 통합 명령어가 종료 코드 0으로 끝났고, 여섯 ROS 프로세스가 모두 정상 종료됐다. 라이다의 Stop motor 로그 및 두 USB 포트 해제, VNC 서버 유지도 확인했다.
- 지도 생성 초기의 TF 지연 및 RViz OpenGL 경고는 일부 남아 있다. 지도 데이터 수신은 확인했다.
