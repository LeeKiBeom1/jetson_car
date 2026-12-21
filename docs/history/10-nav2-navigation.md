# 작업 10번. Nav2 목표점 자율주행

> 과거 개발 기록입니다. 당시의 설정값과 실행 절차가 포함되어 있습니다. 현재 동작은 [시스템 설계](../architecture.md), 실행 방법은 [펌웨어](../../firmware/README.md)와 [Jetson](../../jetson/README.md)을 참고하세요.

- 작성일 2026-12-18
- 목적: 저장된 복도 지도에서 차량 위치를 추정하고 RViz에서 지정한 목표까지 자동 주행한다.

## 협의 및 구현 계획

- 기존 지도 `hallway`와 AMCL 위치 추정, LiDAR, RF2O, 차량 모델, STM32 PI 제어 및 `cmd_vel_to_rpm`을 재사용한다. 맥의 `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --navigation hallway`로 통합 실행한다.
- 수동 주행과 독립된 자동 제어 모드를 사용한다. 2D Pose Estimate를 지정하고 실제 지도, 센서·오도메트리, STM32 PONG·STOP 및 `map → base_link` TF를 확인한 뒤 Nav2를 시작한다. RViz Nav2 Goal로 가까운 목표를 지정한다.
- NavFn으로 전역 경로를 계산하고 메카넘 차량에 맞춘 DWB 제어기로 전후·좌우·회전 속도를 만든다. 지도 격자 0.05 m, 차량 실제 외곽 0.30×0.25 m 및 여유 0.02 m를 반영한다. 초기 시험 속도 상한은 x/y 절대값 0.08 m/s, 합성 이동 속도 0.10 m/s, 각속도 0.25 rad/s이다. 목표 위치 허용 오차 0.10 m, 방향 허용 오차 0.20 rad이다.
- 이전 RF2O 코드가 횡이동 속도를 항상 0으로 발행한다는 점을 확인했다. 기존 차량 중심 위치·방향 TF를 유지하고, 서로 다른 스캔 시점의 `base_link` 위치 변화에서 차량 기준 전후 및 좌우 속도를 계산한다. 잘못된 스캔 시간 차에서는 0 속도를 발행한다.
- 전역·국소 Costmap에 LiDAR 장애물층과 차량 외곽을 적용한다. 초기 Nav2 시험에는 경로 추종과 1 Hz 경로 재계획을 사용하고, 별도 자동 복구 이동은 설정하지 않는다. Collision Monitor를 최종 `/cmd_vel` 앞에 두고 차량 주변에 가까운 장애물이 있거나 스캔이 끊기면 속도를 0으로 제한한다.
- 자율주행 세션은 맥에서 200ms마다 연결 유지 신호를 보내며 젯슨에서 1.5초간 수신되지 않거나 SSH 세션 종료 시 실행한 노드를 종료한다. 기존 변환 노드와 STM32의 속도 입력 타임아웃을 유지한다. RViz Nav2 패널에서 주행 취소할 수 있게 한다.
- 모의 환경 또는 실제 센서에서 모터 출력 없이 Nav2 경로 계산 및 속도 명령을 확인한 뒤 사용자가 준비한 실제 공간에서 짧은 목표를 실차 시험한다. 정량 위치 오차 및 장애물 회피 성능은 별도 실험이 필요하다.

참고: [Nav2 DWB 설정](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/dwb_controller/), [Collision Monitor 설정](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/configuring_collision_monitor_node/), [Nav2 Behavior Trees](https://docs.nav2.org/jazzy/getting_started/nav2_behavior_trees/).

## 1차 실기 및 수정 계획

- Nav2 4개 관리 노드 활성화, AMCL 초기 위치 지정 및 0.4 m 전방 경로 계산 성공(14개 경로점, 결과 코드 0). RViz 목표 입력 후 STM32 RPM 전송을 확인했다.
- 주행 중 RF2O TF의 낮은 갱신률로 Collision Monitor 시간 보정이 반복 실패하고 스캔 지연 경고(약 0.53~0.65초)와 속도 입력 타임아웃이 발생했다. 실기 세션을 종료했다.
- 저속 시험 조건에서 고정된 라이다의 차량 기준 변환을 사용하도록 base_shift_correction을 false로 바꾼다. 스캔 유효 시간 0.5초를 유지하고 보정 생략에 따른 이동 여유를 반영해 정지 영역을 각 방향 0.05 m 확장한다. 고속 적용 전에는 별도 검증이 필요하다.

## 2차 실기 결과

- 수정한 설정으로 통합 실행하고 사용자 초기 위치 및 스캔 정렬 확인 후 RViz Nav2 Goal을 입력했다. 지도 좌표 (-2.54, -0.70)에서 (-3.13, -0.64)까지 약 0.59 m 떨어진 목표를 지정했다.
- 약 9.75초 후 controller_server의 Reached the goal! 및 bt_navigator의 Goal succeeded를 확인했다. 사용자도 목표 도착과 정상 주행을 확인했다. 해당 구간에서 1차 시험의 Collision Monitor 시간 보정 오류 및 cmd_vel 타임아웃은 발생하지 않았다.
- 실제 위치 오차 정량 측정, 장애물 회피 및 장거리 반복 주행, 통신 단절 시험은 추가 검증 범위이다.


---

> 아래는 기존 Jetson 프로젝트 기록에서 이관한 당시 요약이다.

## Nav2 목표점 자율주행 (2026-12-18)

- 맥에서 `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --navigation hallway`를 실행하면 저장 지도, 위치 추정, RViz와 Nav2를 통합 실행한다. RViz 2D Pose Estimate로 초기 위치를 지정한 뒤 Nav2 Goal로 목표를 지정한다.
- NavFn 경로 계획, 메카넘 DWB 제어, 라이다 기반 Collision Monitor, 자동 모터 제어를 연결했다. RF2O의 차량 기준 횡이동 속도를 발행하도록 수정했다.
- 복도 실차에서 약 0.59 m 떨어진 지도 목표까지 주행하여 Nav2 성공 결과와 사용자의 실제 도착 확인을 얻었다. 장거리·장애물 회피 및 정량 오차 검증은 남아 있다.
