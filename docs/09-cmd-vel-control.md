# 작업 9번. 차량 속도 명령과 바퀴별 RPM 변환

- 작성일 2026-12-18
- 목적: Nav2의 차량 기준 속도 명령을 현재 STM32 PI 제어기의 바퀴별 목표 RPM으로 전달한다.

## 협의 및 구현 계획

- ROS 2 Jazzy Nav2의 기본 속도 메시지인 `geometry_msgs/msg/Twist`를 `/cmd_vel`에서 수신한다. `linear.x`, `linear.y`는 m/s, `angular.z`는 rad/s이다. 차량 전방 +X, 왼쪽 +Y, 반시계 회전 +Z를 사용한다.
- 바퀴 반지름 0.04 m, 앞뒤 바퀴 중심 간격 0.20 m, 좌우 바퀴 중심 간격 0.21 m를 사용한다. 기존 차량 중심 기준 `base_link` 및 주행 방향 조합을 유지한다.
- 메카넘 휠의 선속도는 FL=vx−vy−0.205ω, FR=vx+vy+0.205ω, RL=vx+vy−0.205ω, RR=vx−vy+0.205ω로 계산한다. 각 값을 `60/(2π×0.04)`로 곱해 RPM으로 변환하며 0.1 RPM 단위 부호 있는 정수로 전달한다.
- 어느 바퀴라도 35 RPM을 초과하면 네 바퀴 목표를 같은 비율로 축소한다. 바퀴별 PI 출력 상한 40%와 펌웨어는 유지한다.
- 기존 `stm32_bridge` 패키지에 `cmd_vel_to_rpm` 노드를 추가한다. 자동 입력은 `/stm32/auto_rpm`, 수동 입력은 기존 `/stm32/rpm` 및 `/stm32/pwm`을 사용한다. STM32 브리지는 실행 시 `control_source` 매개변수로 두 입력 경로 중 하나만 선택한다. 기본은 기존 수동 모드이며 별도 Launch에서 자동 모드를 실행한다. 시리얼 포트 중복 브리지 실행도 거부한다.
- `/cmd_vel` 새 명령이 200ms 이상 수신되지 않으면 목표 0을 발행한다. 50ms 주기로 최신 목표를 발행하며 연결 및 시작 시 주행하지 않는다. 비정상 명령, STM32 오류, 명시적 STOP 이후에는 0 속도 명령으로 재개를 승인받는다. 기존 STM32 및 브리지 타임아웃도 유지한다.
- 별도 `cmd_vel_control.launch.py`로 자동 변환 노드와 자동 모드 STM32 브리지를 함께 실행한다. 전진, 후진, 횡이동, 회전, 복합 이동, 출력 제한 및 정지를 먼저 모의 시험하고 승인된 실기 조건에서 검증한다. Nav2 경로 계획 및 장애물 회피는 다음 작업에서 연동한다.

참고: [Nav2 Jazzy Controller Server](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/controller_server/), [ROS 2 메카넘 휠 제어기](https://control.ros.org/jazzy/doc/ros2_controllers/mecanum_drive_controller/doc/userdoc.html).
