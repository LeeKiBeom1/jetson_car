# YOLO 인식 프로젝트 기록

`jetson/`의 `yolo_perception`은 RealSense D435의 RGB 영상에서 YOLO11n으로 물체를 검출하고 정렬 깊이 영상으로 카메라 기준 거리를 계산한다. 환경 구성과 실행 방법은 [README.md](README.md)에 있다.

## 개발 및 배포 환경

- WSL2 Ubuntu 24.04와 ROS 2 Jazzy에서 Git 저장소의 `jetson/src/yolo_perception`을 개발한다. 센서 없이 확인할 때는 CPU와 rosbag을 사용한다.
- Jetson Orin Nano에서는 기존 `~/ros2_ws`에서 D435 연동, 빌드, 성능 검증을 수행한다. LiDAR, RealSense, navigation과 팀원 패키지는 기존 작업 공간에서 관리한다.
- WSL에서 검증한 커밋을 개인 Fork에 Push하고 Jetson의 Git 클론에서 Pull한다. 기존 패키지 경로와 로컬 변경을 확인한 뒤 `yolo_perception` 소스만 `~/ros2_ws/src`에 연결해 선택 빌드한다. 소스 수정은 Git에서 관리한다.
- 환경별 Python, 모델 경로, 추론 장치는 실행 시 지정한다. 검증 결과를 기록할 때는 소스 커밋, 가중치 체크섬, 실행 환경과 사용한 rosbag을 함께 남긴다.

Jetson의 현재 소스 배치, 빌드 옵션, CUDA Python과 가중치 경로는 첫 배포 전에 확인한다. 팀 원본 저장소 URL 확인 후 개인 Fork의 `origin`과 별도로 `upstream`을 설정한다.

## Jetson 작업공간과 향후 통합

- `~/ros2_ws`는 기존 Jetson 센서·navigation 환경을 재사용해 D435와 YOLO를 실기 검증하는 작업공간이다. ROS 2 Jazzy를 불러온 뒤 `source ~/ros2_ws/install/setup.bash`를 실행한다.
- `~/jetson_car/jetson`은 팀 저장소의 ROS 2 작업공간이다. STM32 브리지와 SSH 키보드 릴레이는 이 위치에서 빌드하며, ROS 2 Jazzy를 불러온 뒤 `source ~/jetson_car/jetson/install/setup.bash`를 실행한다. 공용 브랜치의 YOLO 직접 빌드와 LiDAR·레이저 오도메트리 의존성 가져오기도 이 위치를 기준으로 한다. 실행 절차는 [작업공간 README](README.md)에 있다.
- 향후 통합 단계에서는 패키지별 소스 및 설치 위치, 중복 패키지, 환경을 불러오는 순서와 SSH 릴레이의 고정 경로를 점검해 작업공간을 정리해야 한다.

## WSL2 개발 환경 및 CPU 검증

WSL2에서 Jetson과 D435 없이 객체 검출과 거리 계산 알고리즘을 개발하고, rosbag 재생으로 ROS 2 입출력까지 확인할 수 있는 환경을 구축했다.

- Ubuntu 24.04, ROS 2 Jazzy, Python 3.12, colcon을 재사용했다. 프로젝트 전용 `jetson/.venv`에 PyTorch `2.14.0+cpu`, TorchVision `0.29.0+cpu`, Ultralytics `8.3.203`을 설치하고 `vision_msgs` `4.1.1`을 로컬로 구성했다. 같은 인터프리터에서 ROS 2와 YOLO 라이브러리를 불러오고, 시스템 NumPy `1.26.4`와 OpenCV `4.6.0`을 사용해 `cv_bridge`의 `16UC1` 변환을 확인했다.
- `yolo_perception` 빌드와 기존 깊이 샘플링 단위 테스트 4개를 통과했다. 검증에 사용한 YOLO11n 가중치는 `jetson/.venv/models/yolo11n.pt`에 있으며 SHA-256은 `0ebbc80d4a7680d14987a577cd21342b65ecfd94632bd9a8da63ae6417644ee1`이다.
- 공식 샘플 RGB 이미지, 픽셀마다 `2.0 m`인 합성 깊이 영상, 카메라 내부 파라미터를 담은 임시 MCAP을 재생했다. CPU에서 버스와 사람을 검출하고 `/perception/detections`와 `/perception/annotated_image`를 수신했다. 출력 XYZ는 검출 상자 중심과 입력 깊이로 계산한 기대값과 일치했다.

이 검증으로 합성 입력에 대한 거리 계산을 확인했다. 실제 D435의 거리 측정 정확도는 실측 기준값이 포함된 녹화 또는 실기 시험으로 검증한다. 현재 WSL2에서 GPU 접근은 확인되지 않았으며, 본격적인 모델 학습 전에 확인한다.

WSL2에서 이어갈 작업은 모델별 Precision·Recall·F1-score 비교, 사람·방지턱·신호등 데이터셋 구축, 사용자 환경 특화 모델 학습, 객체 추적·지도 라벨링·정지 판단 알고리즘 개발이다.

## 객체 검출 모델 평가 및 선정

YOLO11n을 기준 모델로 두고 YOLOv8n, YOLO11s, YOLO26n을 같은 입력·후처리 조건에서 비교한다. COCO128은 평가 도구 검증과 예비 비교에 사용한다. 숫자 데이터셋을 사용할 경우 평가 도구의 입출력 확인으로 한정한다.

- [평가 스크립트](tools/evaluate_detection.py)는 WSL2 CPU에서 실행하며, 전체 클래스와 `person`의 TP·FP·FN, Precision·Recall·F1과 pycocotools 기반 mAP50·mAP50–95를 저장한다. 정답 개수가 0인 범위의 Recall은 CSV에서 빈 값으로 표시한다.
- 평가 IoU와 NMS IoU를 별도로 설정한다. 공통 confidence와 모델별 운영점은 CSV의 별도 행에 기록한다. 모델별 운영점은 별도 검증 세트에서 정한 값을 전달하며, 스크립트는 평가 세트에서 운영점을 자동으로 고르지 않는다. mAP는 confidence 하한에서 수집한 예측을 사용한다.
- 실행마다 고유 ID를 만들고 `benchmarks/yolo/results/<실행 ID>/`에 지표, confidence 곡선, 혼동 행렬, 가중치 체크섬, 실제 후처리 모드를 저장한다. 데이터와 가중치는 평가 가상환경 밖에 보관하며 로컬 실험 디렉터리는 Git에서 제외한다.

WSL2의 `jetson/`에서 실행한다. 아래 경로는 현재 로컬 구성을 사용하는 예다.

```bash
benchmarks/yolo/.venv/bin/python tools/evaluate_detection.py \
  --data benchmarks/yolo/data/coco128.yaml --split val \
  --model yolov8n=benchmarks/yolo/weights/yolov8n.pt \
  --model yolo11n=benchmarks/yolo/weights/yolo11n.pt \
  --model yolo11s=benchmarks/yolo/weights/yolo11s.pt \
  --model yolo26n=benchmarks/yolo/weights/yolo26n.pt \
  --eval-iou 0.50 --nms-iou 0.70 --confidence 0.25 \
  --output benchmarks/yolo/results
```

최종 선정 시에는 실제 주행 데이터의 사람·장애물 거리별 Recall을 우선 확인하고, 정지 누락·오정지·STOP 지연과 Jetson의 추론 지연·자원 사용량을 함께 평가한다. 현재 실제 주행 데이터 평가, 정지 판단 노드와 사용자 데이터 추가 학습, Jetson 성능 측정은 남아 있다.

### COCO128 예비 평가 및 교차 검증

WSL2 CPU에서 COCO128 이미지 128장과 정답 객체 929개를 동일 조건으로 평가했다. 자체 평가의 공통 confidence `0.25`, 평가 IoU `0.50`에서 YOLO11s의 전체 Recall은 63.2%, `person` Recall은 72.8%였다. 기준 모델 YOLO11n은 각각 52.2%, 66.9%였다. 동일한 `person` Recall 66.9%에서 가장 높은 Precision은 YOLO11s 88.5%, YOLO11n 79.8%였다.

| 모델 | 전체 mAP50–95 자체 평가 | 전체 mAP50–95 `model.val()` |
| --- | ---: | ---: |
| YOLOv8n | 44.39% | 44.54% |
| YOLO11n | 50.05% | 50.63% |
| YOLO11s | 56.53% | 57.37% |
| YOLO26n | 46.73% | 48.43% |

두 평가에서 전체 mAP50–95 순위가 같았다. YOLO11s는 정확도 측면의 유력 후보이며, YOLO11n은 기준 모델로 유지한다. 공식 검증은 Ultralytics의 전처리·후처리와 자체 AP 집계를 사용한다. 공식 출력의 Precision과 Recall은 F1을 기준으로 선택한 운영점의 값이며, 기존 CSV의 confidence `0.25` 결과와 직접 비교하지 않는다.

로컬 증빙은 `benchmarks/yolo/results/20261209T102844Z-bdab1be4/`, `benchmarks/yolo/analysis/20261209T103611Z-cf915abb/`, `benchmarks/yolo/cross_validation/20261209T104228Z-01f21cab/`에 있다.

다음 공개 데이터 평가는 COCO `val2017` 이미지와 `instances_val2017.json`을 사용한다. Jetson에서는 동일 가중치·입력·배치 크기·백엔드·정밀도·전력 모드로 평균 및 P95 지연, FPS, CPU·GPU·RAM을 측정한다. 모델 순수 추론과 전체 처리 지연을 별도로 기록한다. COCO128 결과는 후보 비교에 사용하며, 최종 모델과 주행 confidence는 실제 주행 정확도와 Jetson 측정 결과를 확보한 뒤 결정한다.

### 8개 모델로 후보군 확대

이전 평가에는 YOLOv5u가 없었고 s 모델은 YOLO11s만 포함됐다. 세대 차이와 n/s 크기 차이를 비교할 수 있도록 YOLOv5nu·YOLOv5su·YOLOv8s·YOLO26s를 추가했다. 기존 네 모델의 지표와 예측을 재사용하고, 추가 네 모델에만 같은 COCO128 분할, CPU FP32, 이미지 크기 640, 평가 IoU 0.50, NMS IoU 0.70을 적용했다. 공통 confidence는 0.25이고 AP 계산용 예측 하한은 0.001이다.

| 모델 | 전체 Recall | `person` Recall | 전체 mAP50–95 |
| --- | ---: | ---: | ---: |
| YOLOv5nu | 46.61% | 64.96% | 40.97% |
| YOLOv5su | 60.39% | 71.65% | 56.17% |
| YOLOv8n | 49.84% | 66.93% | 44.39% |
| YOLOv8s | 65.12% | 72.44% | 58.95% |
| YOLO11n (기준) | 52.21% | 66.93% | 50.05% |
| YOLO11s | 63.19% | 72.83% | 56.53% |
| YOLO26n | 50.38% | 66.54% | 46.73% |
| YOLO26s | 63.51% | 75.59% | 56.17% |

이번 후보군에서는 YOLOv8s의 전체 mAP50–95와 YOLO26s의 `person` Recall이 가장 높았다. 이전 공식 `model.val()` 교차 검증은 초기 네 모델을 대상으로 수행했다. 확장 결과와 모델 파일 크기·파라미터 수·640×640 순전파 FLOPs는 `benchmarks/yolo/comparison/20261209T104621Z-1df55cf1/`에 있다. 최종 선정에서는 세대와 무관하게 실제 주행 성능과 Jetson 성능을 함께 비교한다.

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
