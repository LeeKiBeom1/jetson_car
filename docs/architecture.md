# 시스템 아키텍처

현재 소스와 설정을 기준으로 작성했다. [펌웨어 실행](../firmware/README.md)과 [Jetson 실행](../jetson/README.md)은 각 작업공간에서 관리한다. [이력](history/)의 수치와 명령은 시험 당시 조건을 따른다.

## 주행 명령은 어디에서 오는가?

[Mac 실행기](../firmware/f411/keyboard_drive.py)는 SSH 세션이나 직접 연결한 USB 포트를 열고 수동 모드에서 Swift 창에 연결을 넘긴다. Jetson의 [통합 실행기](../jetson/launch/jetson_car.launch.py)는 모드에 맞춰 센서, 지도, RViz와 브리지를 시작한다.

```text
수동   Swift → SSH → keyboard_relay → /stm32/pwm 또는 /stm32/rpm
자동   RViz 목표 → NavFn → DWB → /cmd_vel_nav → Collision Monitor
       → /cmd_vel → cmd_vel_to_rpm → /stm32/auto_rpm

선택된 입력 → serial_bridge → USB → STM32 → 모터
                                       ↑       │
                                       └ 엔코더 ┘
```

[serial_bridge](../jetson/src/stm32_bridge/src/serial_bridge.cpp)는 실행 시 읽기 전용 매개변수 `control_source`로 `manual`(기본) 또는 `cmd_vel`을 선택한다. 같은 포트를 두 브리지가 열지 않도록 잠금을 시도한다. Mac의 직접 USB 경로는 Jetson을 거치지 않는다.

> 자동 입력 선택은 발행자의 신원을 검사하지 않는다. 별도 [변환 시험](../jetson/launch/cmd_vel_control.launch.py)에는 충돌 감시가 없고, 통합 실행 중에도 다른 노드가 최종 `/cmd_vel`에 직접 발행하면 감시 경로를 거치지 않는다.

## ROS 2 인터페이스

| 토픽 | 메시지 | 경로 |
|---|---|---|
| `/scan` | sensor_msgs/msg/LaserScan | SLLIDAR → RF2O, 지도·위치 추정, Nav2 장애물층과 충돌 감시 |
| `/odom_rf2o` | nav_msgs/msg/Odometry | RF2O → 주행 상태 및 제어 |
| `/map` | nav_msgs/msg/OccupancyGrid | SLAM 또는 Map Server → 지도 소비 노드 |
| `/cmd_vel_nav` → `/cmd_vel` | geometry_msgs/msg/Twist | DWB 출력 → 충돌 감시 → 속도 변환 |
| `/stm32/pwm`, `/stm32/rpm` | std_msgs/msg/Int32MultiArray | [keyboard_relay](../jetson/src/stm32_bridge/src/keyboard_relay.cpp) → 수동 브리지 |
| `/stm32/auto_rpm` | std_msgs/msg/Int32MultiArray | [cmd_vel_to_rpm](../jetson/src/stm32_bridge/src/cmd_vel_to_rpm.cpp) → 자동 브리지 |
| `/stm32/request` | std_msgs/msg/String | PING·STOP 요청 → 브리지, STOP은 변환기도 감시 |
| `/stm32/reply`, `/stm32/telemetry` | std_msgs/msg/String | 브리지 → 응답·오류 및 측정값 소비자 |

QoS는 메시지를 얼마나 보관하고 전달할지 정한다. 주행 배열은 발행과 구독 모두 깊이 1이다. 발행 측 lifespan은 150 ms, 브리지 구독 코드의 설정은 200 ms다. 변환기의 속도 구독 깊이는 1, 요청·응답과 측정 토픽의 깊이는 10이다. 큐 설정과 프로그램의 입력 만료 검사는 별개다.

## USB 명령과 모터 제어

[STM32 코드](../firmware/f411/Core/Src/main.c)의 USART2는 115200 baud를 사용한다. 줄 단위 명령이며 배열 순서는 **앞왼쪽, 앞오른쪽, 뒤왼쪽, 뒤오른쪽**이다. 양수는 전진 방향이다.

| 명령 예시 | 의미 | 정상 응답 또는 효과 |
|---|---|---|
| `PING` | 통신 확인 | `PONG` |
| `PWM 100 100 100 100` | 각 10%, 0.1% 단위 정수 −1000…1000 | `OK PWM` |
| `RPM 50 50 50 50` | 각 5 RPM, 0.1 RPM 단위 정수 −350…350 | `OK RPM` |
| `HOLD` | 활성 명령 유지 | 마지막 수신 시각 갱신 |
| `STOP` | 출력 정지 요청 | `OK STOP` |

직접 PWM의 허용 범위와 PI 제어의 출력 상한은 다르다. 엔코더는 바퀴당 4,320 카운트로 계산한다. RPM 모드에서는 약 50 ms 간격으로 실측 속도와 목표의 차이를 구하고 실제 경과 시간으로 적분한다. Kp 0.7, Ki 2.0, 출력 상한 40%를 사용한다. [PI 시험](history/08-pi-speed-control.md)의 초기 15 RPM·20%는 이전 단계다.

### 차체 기준 속도 변환

[차체 실측 기록](history/05-mapping-drive-launch.md)에서 외곽은 0.30 × 0.25 × 0.24 m, 바퀴 중심 간격은 앞뒤 0.20 m, 좌우 0.21 m다. [URDF](../jetson/config/jetson_car.urdf)의 중앙 차체 폭 0.16 m는 화면 표시용이다.

전방 +X, 왼쪽 +Y, 반시계 +Z 기준이다. vx, vy는 m/s, ω는 rad/s다. 바퀴 반지름은 0.04 m다.

```text
회전 성분 t = (0.20 + 0.21) / 2 × ω
바퀴 선속도 = [vx−vy−t, vx+vy+t, vx+vy−t, vx−vy+t]
RPM = 선속도 × 60 / (2π × 0.04)
```

한 바퀴라도 절댓값이 35 RPM을 넘으면 네 값을 같은 비율로 줄인 뒤 0.1 RPM 단위로 반올림한다. [변환 시험](history/09-cmd-vel-control.md)에서 방향과 실측 속도를 비교했다.

## 정지와 재개

| 감시 위치 | 코드상 시간 기준 | 처리 |
|---|---|---|
| [Swift 창](../firmware/f411/KeyboardDrive.swift) → 키보드 중계 | HOLD 50 ms, 중계 입력 만료 220 ms | 키 해제·Space 또는 입력 만료 시 정지 요청 |
| 속도 변환기 | 발행 주기 50 ms, 입력 만료 200 ms | 활성 입력 만료 시 목표 0 전송 |
| 브리지 | 입력 만료 250 ms, 응답 제한 180 ms, HOLD 간격 100 ms | 만료 또는 쓰기 오류 시 정지 처리 |
| STM32 | 통신 만료 350 ms | STOP, 활성 중 보드 버튼, 통신 만료 또는 주행 중 모드 교체 시 출력 정지 |
| Nav2 SSH 세션 | Mac 신호 200 ms, Jetson 만료 1.5 s | 연결 유지 실패 시 세션 종료 절차 시작 |

키보드 중계는 입력 만료 후 STOP을 받아야 다시 명령을 처리한다. 브리지는 네 목표가 모두 0이면 STOP을 보낸다. 범위 오류나 입력 만료로 브리지의 `require_zero_`가 설정되면 0 배열을 받아야 다시 구동한다. 변환기도 명시적 STOP, 비정상 속도, 연결 중 ERR 응답 후에는 0 속도 입력을 기다린다. 단순 속도 만료는 변환기에서 이 잠금을 설정하지 않는다. 0 입력은 프로그램 상태를 해제하며 운전자 재승인이나 물리적 정지를 입증하지 않는다. 위 시간은 설정값이며 실제 정지 지연·거리의 측정값이 아니다.

## 센서와 지도

- **좌표 변환(TF)** — `map → odom`은 매핑에서 [SLAM Toolbox](../jetson/config/slam_toolbox.yaml), 저장 지도에서는 [AMCL](../jetson/config/localization.yaml)이 담당한다. RF2O가 `odom → base_link`를 제공한다. 차체 중심에서 `laser`까지 전방 0.07 m이며 높이와 기울기 0은 [초기 임시값](history/04-slam-mapping-accuracy.md)이다.
- **위치 추정** — [복도 지도](../jetson/maps/hallway.yaml)는 0.05 m/격자다. Map Server와 AMCL의 OmniMotionModel을 사용한다. [저장 및 위치 추정 기록](history/07-map-save-localization.md)에 지도 원점과 검증 조건이 있다.
- **목표점 주행** — [행동 트리](../jetson/config/navigate_to_pose.xml)는 1 Hz 경로 재계획과 경로 추종을 구성한다. [저속 설정](../jetson/config/navigation.yaml)은 x/y 각 0.08 m/s, 합성 0.10 m/s, 회전 0.25 rad/s를 상한으로 둔다. 충돌 감시는 스캔 만료 0.5 s, 정지 영역 내 최소 3점, `base_shift_correction: false`를 사용한다. [실차 기록](history/10-nav2-navigation.md)에 시간 보정 오류와 영역 확장 근거가 있다. 장거리·회피·단절·정량 오차는 미검증이다.
- **객체 인식** — [YOLO 패키지](../jetson/src/yolo_perception/README.md)는 D435 RGB와 정렬 깊이를 동기화한다. 영상 QoS는 KEEP_LAST 1, BEST_EFFORT, VOLATILE이며 동기화 큐 크기는 5, 기본 허용 시간차는 0.1 s다. 검출 결과를 주행 판단에 사용하는 연결은 현재 저장소에서 확인되지 않는다.

## 외부 코드와 자체 수정

[원본 기준 버전](../jetson/third_party.repos)과 [소스 편입 기록](history/02-jetson-src-tracking.md)을 함께 본다. RF2O에는 종료 중 예외 처리(`112248b`)와 차량 기준 횡속도 반영(`e23d67c`)이 추가됐다. 원본 교체 전에 이 차이를 확인한다. [과거 저장소 정리 기록](history/06-git-state-cleanup.md)의 브랜치와 커밋은 당시 상태다.
