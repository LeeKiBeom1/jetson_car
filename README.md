# jetson_car

Jetson Orin Nano와 STM32F411로 네 개의 메카넘 휠을 제어하는 ROS 2 차량이다. Mac에서 키보드로 직접 운전하거나, 복도 지도에서 RViz로 목표점을 지정할 수 있다.

```text
Mac ── SSH ──► Jetson Orin Nano ── USB 시리얼 ──► STM32F411 ──► 모터 4개
                   ▲                                 ▲
           LiDAR ──┤ 지도·위치 추정·Nav2               └── 엔코더 4개
           D435 ───┘ YOLO11n 객체 인식 (별도 실행)
```

## 무엇을 하려는가?

| 작업 | 먼저 볼 문서 |
|---|---|
| 펌웨어 빌드, 업로드, 키보드 조작 | [STM32와 Mac 도구](firmware/README.md) |
| ROS 2 빌드, 수동 운전, 매핑, 지도 저장, 위치 추정, 목표점 주행 | [Jetson 실행 안내](jetson/README.md) |
| D435 영상으로 객체 검출 및 거리 계산 | [YOLO 패키지](jetson/src/yolo_perception/README.md) |
| 제어권, 통신 규격, 제한값, 정지 조건 확인 | [현재 시스템 설계](docs/architecture.md) |
| 설계 이유와 원본 실측표 확인 | [개발 이력](docs/history/) |
| AI와 코드 변경 준비 | [공통 규칙](AGENTS.md) · [펌웨어 규칙](firmware/AGENTS.md) · [Jetson 규칙](jetson/AGENTS.md) |

## 구현 및 검증 범위

아래 결과는 기존 시험 당시의 기록이다. 다른 차량이나 환경에서의 성능을 보장하지 않는다.

- **수동 주행** — 직접 PWM과 바퀴별 PI 속도 제어를 지원한다. [바닥 시험](docs/history/08-pi-speed-control.md)에서 전진·후진 35 RPM을 확인했다.
- **지도 작성과 위치 추정** — LiDAR로 만든 [복도 지도](jetson/maps/hallway.yaml)를 저장소에 포함한다. [AMCL 주행 시험](docs/history/07-map-save-localization.md)에서 위치 추적을 확인했다. 절대 위치 오차는 미측정이다.
- **자율주행** — [복도 실차 시험](docs/history/10-nav2-navigation.md)에서 약 0.59 m 떨어진 목표까지 도착했다. 장거리 반복 주행, 장애물 회피, 통신 단절과 실제 도착 오차는 추가 검증이 필요하다.
- **객체 인식** — D435와 YOLO11n으로 검출 결과와 카메라 기준 위치를 발행한다. 현재 통합 주행 경로는 LiDAR를 사용하며 YOLO 결과를 주행 판단에 연결하지 않는다.

## 저장소 구성

- [firmware/f411](firmware/f411/) — STM32 프로젝트와 Mac용 Python·Swift 도구
- [jetson/src](jetson/src/) — 주행 브리지, 인식, LiDAR, 레이저 오도메트리 패키지
- [jetson/launch](jetson/launch/) · [config](jetson/config/) · [maps](jetson/maps/) — 통합 실행, 차량 모델과 설정, 저장 지도
- [docs](docs/) — 현재 설계와 과거 개발 기록

실차를 움직이기 전에 실행 안내에서 해당 모드의 입력 경로와 종료 방법을 확인한다. 단독 속도 변환 시험에는 Nav2의 충돌 감시 노드가 포함되지 않는다.
