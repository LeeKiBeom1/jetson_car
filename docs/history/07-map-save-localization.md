# 작업 7번. 지도 저장 및 불러오기와 위치 추정

> 과거 개발 기록입니다. 당시의 설정값과 실행 절차가 포함되어 있습니다. 현재 동작은 [시스템 설계](../architecture.md), 실행 방법은 [펌웨어](../../firmware/README.md)와 [Jetson](../../jetson/README.md)을 참고하세요.

- 작성일 2026-12-18
- 목적: 복도에서 생성한 지도를 저장하고 재사용하며 기존 차량 모델로 위치를 확인한다.

## 협의 내용

- 저장 위치는 젯슨의 `~/jetson_car/jetson/maps/`이며 첫 지도 이름은 `hallway`이다. Map Saver로 `hallway.pgm`과 `hallway.yaml`을 저장한다. 실제 지도 파일은 젯슨에서 관리한다.
- 기존 통합 매핑 명령은 유지한다. 매핑이 진행 중인 상태에서 별도의 일회성 명령으로 원하는 시점의 `/map`을 저장한다. 이미 존재하는 지도 이름은 덮어쓰지 않는다.
- `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --save-map hallway` 로 저장한다.
- `python3 keyboard_drive.py --ssh jetson@10.10.16.180 --localization hallway` 로 저장된 지도를 불러온다. 기존 RF2O, LiDAR, 차량 시각화, STM32 Bridge를 유지하고 SLAM 대신 Nav2 Map Server와 AMCL을 실행한다.
- AMCL의 차량 기준 프레임은 `base_link`, 오도메트리는 `odom`, 지도는 `map`을 사용한다. 횡이동이 가능한 차량이므로 OmniMotionModel을 사용한다. 초기 위치는 RViz의 2D Pose Estimate로 지정한다.
- 지도와 센서 데이터, STM32 정지 응답, 지도 기준 차량 TF를 확인한 뒤 키보드 주행 창을 연다. 초기 위치 입력을 기다릴 수 있도록 위치 추정 모드의 시작 대기 시간을 확장한다.
- 이미 실행 중인 사용자 매핑 세션은 유지한다. 사용자가 완료를 알리면 복도 지도를 저장하고 매핑 세션을 종료한 뒤 위치 추정 모드를 검증한다.

## 검증 기준

- 실제 `/map`으로 PGM 및 YAML 생성, 해상도와 이미지 참조 확인.
- Map Server가 저장된 지도를 발행하고 AMCL이 초기 위치를 받아 map → odom → base_link TF를 내보내는지 확인.
- RViz 차량 표시와 주행 창, 종료 시 차량 정지 및 노드 해제를 확인한다.

## 실기 검증 결과 (2026-12-18)

- 사용자가 매핑을 완료한 후 실행 중인 `/map`으로 `hallway.pgm`, `hallway.yaml`을 저장했다. 지도 크기는 404×293 격자, 해상도는 0.05 m/격자, 원점은 [-16.396, -4.237, 0]이다. 저장 후 두 파일의 SHA-256 값이 동일하게 유지됨을 확인했다.
- 새 `--save-map` 코드의 정상 저장 및 동일 이름 덮어쓰기 거부는 젯슨의 별도 ROS Domain에서 모의 지도로 검증했다. 실제 `hallway`에 대한 동일 이름 저장 요청도 거부됨을 확인했다.
- 실제 맥의 `--localization hallway` 명령으로 Map Server 및 AMCL이 활성화되고 지정한 지도를 읽었다. RViz 2D Pose Estimate를 사용자에게 입력받았고 `map → base_link` TF 및 OmniMotionModel 파라미터를 확인했다.
- 키보드 주행 창이 정상적으로 실행되었으며 직진·회전 주행에서 사용자가 위치 추적 정상임을 확인했다. 정량적 위치 정확도는 측정하지 않았다.
- 종료 후 PWM 및 RPM 모두 0, 종료 코드 0, ROS 프로세스 9개 정상 종료, 라이다 모터 정지를 확인했다. 기존 매핑 모드도 정지 상태로 실행해 준비 및 정상 종료를 다시 검증했다.
- 실기 주행 중 일부 키보드 입력 타임아웃 및 새 SSH 접속 지연이 발생했으나 이후 정상 접속을 확인했다. 초기 TF 지연 및 RViz OpenGL 경고도 관측되었다.

## 지도 파일 Git 관리 협의 (2026-12-18)

- 사용자의 요청에 따라 완성된 지도 파일도 팀 저장소에서 관리한다. 젯슨에서 실제 매핑한 `maps/hallway.pgm`과 `maps/hallway.yaml`을 맥으로 복사하고 원본과 SHA-256 해시를 비교한다.
- `jetson/.gitignore`의 지도 폴더 제외를 해제한다. 지도 저장 중 생성되는 임시 폴더만 제외한다.
- 차량 모델과 지도 저장·위치 추정 기능 및 지도 파일을 포함한 `feature/map-localization` 브랜치를 GitHub에 푸시하고 맥과 젯슨에서 동일한 커밋을 사용한다.
- 맥으로 복사한 두 지도 파일의 SHA-256 해시가 젯슨 원본과 일치했다. PGM은 404×293이며 YAML은 상대 경로 `hallway.pgm`을 참조한다.
- 맥의 키보드 프로그램 실행으로 생성되는 Python 캐시도 Git에서 제외한다.


---

> 아래는 기존 Jetson 프로젝트 기록에서 이관한 당시 요약이다.

## 주행 및 지도 작업 (2026-12-18)

- 맥의 `firmware/f411/keyboard_drive.py`와 젯슨의 `launch/jetson_car.launch.py`로 STM32 브리지, LiDAR, RF2O, RViz, SLAM 또는 AMCL을 통합 실행한다.
- RViz는 `config/jetson_car.urdf`로 차체 및 네 바퀴를 표시한다. 차량의 위치와 방향은 기존 TF를 사용한다.
- 복도 지도는 젯슨의 `maps/hallway.pgm`, `maps/hallway.yaml`에 저장했다. Map Server 및 AMCL 위치 추정 모드의 실차 주행을 확인했다. 실행 중인 매핑의 저장은 `--save-map hallway`, 기존 지도 위치 추정은 `--localization hallway`로 실행한다.
- 관련 작업 기록은 [매핑 통합 실행](./05-mapping-drive-launch.md), 이 문서의 지도 저장 및 위치 추정 본문에 있다. Nav2 자율주행 모드는 아래 작업 기록을 참고한다.
