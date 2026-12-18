# 작업 7번. 지도 저장 및 불러오기와 위치 추정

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
