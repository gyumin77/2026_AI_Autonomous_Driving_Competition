<div align="center">

# 2026 전국 대학생 AI 자율주행 경진대회

### ROS2 & YOLOv8 기반 자율주행 차량 인지·판단·제어 시스템

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E)
![Python](https://img.shields.io/badge/Python-3-3776AB)
![YOLOv8](https://img.shields.io/badge/YOLOv8-Segmentation-0066CC)
![Arduino](https://img.shields.io/badge/Arduino-MCU-00979D)

</div>

## 1. 프로젝트 소개

2026 전국 대학생 AI 자율주행 경진대회에 참가하기 위해 개발한 팀 프로젝트입니다. 전방 카메라와 YOLOv8 기반 차선 인식 결과를 이용하여 주행 경로를 생성하고, ROS2 노드 간 통신을 통해 조향 및 구동 명령을 Arduino MCU로 전달하는 자율주행 소프트웨어를 구성했습니다.

이 저장소는 대회용 실차 시스템을 정리한 포트폴리오입니다. 이후 수행한 SOTIF 기반 개선 및 시뮬레이션 검증은 별도 프로젝트로 구분합니다.

## 2. 대회 개요

| 항목 | 내용 |
|---|---|
| 대회명 | 제4회 전국 대학생 AI 자율주행 경진대회 (2026) |
| 경기 방식 | 지정 전동차를 이용한 실제 트랙 자율주행 |
| 시간측정 경기 | 4분 이내 2차선을 따라 반시계 방향으로 2바퀴 주행 |
| 미션 경기 진출 | 시간측정 경기 완주팀 중 상위 7팀 |

### 대회에서 요구한 미션

| 미션 | 평가 요구사항 |
|---|---|
| 시간측정 | 차선 추종 주행, 주행시간 및 페널티 평가 |
| 장애물 회피 | 장애물 차량 3대 회피 (200점) |
| 신호등 | 적색 신호 정차, 녹색 신호 전환 후 5초 이내 출발 (100점) |
| 수직 주차 | 후진 주차 후 3~5초 정차 및 출차 (200점) |

출처: 성균관대학교 미래차부트캠프사업단, 제4회 전국 대학생 AI 자율주행 경진대회 규정 ver. 2.4 (2026.05.13).

위 표는 대회 요구사항이며 팀의 실제 미션 성공 여부나 획득 점수를 나타내지 않습니다.

## 3. ROS2 시스템 아키텍처

![ROS2 시스템 아키텍처](assets/architecture/ros2_architecture.png)

전방 카메라 입력부터 인지(Perception), 판단 및 계획(Decision & Planning), 제어(Control)까지 ROS2 기반으로 분리했습니다. 노드들은 Topic과 사용자 정의 Message를 통해 데이터를 전달합니다.

| 패키지 | 주요 역할 |
|---|---|
| [`camera_perception_pkg`](src/camera_perception_pkg/) | 영상 입력, YOLO 추론, 차선 정보 추출 |
| [`decision_making_pkg`](src/decision_making_pkg/) | 경로 생성, 조향·속도 결정, 미션 판단 관련 코드 |
| [`serial_communication_pkg`](src/serial_communication_pkg/) | 차량 제어 명령의 Serial 전송 |
| [`interfaces_pkg`](src/interfaces_pkg/) | 노드 간 사용자 정의 Message |
| [`driving`](driving/) | Arduino 차량 제어 펌웨어 |

```mermaid
flowchart TD
    CAM["전방 카메라"] --> IMG["image_publisher_node"]
    IMG -->|"/image_raw"| YOLO["yolov8_node"]
    YOLO -->|"/detections"| LANE["lane_info_extractor_node"]
    LANE -->|"/yolov8_lane_info"| PATH["path_planner_node"]
    PATH -->|"/path_planning_result"| MOTION["motion_planner_node"]
    MOTION -->|"/topic_control_signal"| SERIAL["serial_sender_node"]
    SERIAL -->|"Serial"| MCU["Arduino MCU"]
    MCU --> STEER["조향모터"]
    MCU --> DRIVE["구동모터"]
```

## 4. 노드별 구현 알고리즘

아래 설명은 대회 당시 ROS2 소프트웨어에 대한 PBL1 발표자료(5~11페이지)의 노드별 설명을 기준으로 정리했습니다.

### 4.1 Image Publisher — 카메라 영상 수집

[`image_publisher_node.py`](src/camera_perception_pkg/camera_perception_pkg/image_publisher_node.py)

| 구분 | 내용 |
|---|---|
| 입력 | 전방 카메라, 640 × 480 px |
| 처리 | 카메라 프레임 획득 및 ROS2 Image Message 변환 |
| 발행 주기 | 약 0.03초 (약 33 Hz, 발표자료 기준) |
| 출력 | `/image_raw` |

<p align="center"><img src="assets/perception/camera_input.png" alt="카메라 입력 화면" width="470"></p>

### 4.2 YOLOv8 — 차선 검출

[`yolov8_node.py`](src/camera_perception_pkg/camera_perception_pkg/yolov8_node.py)

입력 영상을 YOLOv8 모델에 전달하고 차선 Class를 검출합니다. 단순 Bounding Box가 아니라 Segmentation Mask를 이용하여 차선 영역을 추출한 뒤 Detection 정보를 발행합니다.

| 입력 Topic | 출력 Topic |
|---|---|
| `/image_raw` | `/detections` |

<p align="center"><img src="assets/perception/yolo_detection.png" alt="YOLOv8 차선 검출 화면" width="650"></p>

### 4.3 Lane Info Extractor — 차선 중심점 및 기울기 계산

[`lane_info_extractor_node.py`](src/camera_perception_pkg/camera_perception_pkg/lane_info_extractor_node.py) · [인지 함수 라이브러리](src/camera_perception_pkg/camera_perception_pkg/lib/camera_perception_func_lib.py)

검출된 Segmentation Mask에서 Edge를 추출하고 Perspective Transform을 적용하여 Bird's Eye View(BEV)로 변환합니다. ROI를 기준으로 차선 중심점 3개를 계산하고 Hough Line으로 차선 방향을 추정합니다.

```mermaid
flowchart LR
    A["Segmentation Mask"] --> B["Edge 추출"]
    B --> C["BEV 변환"]
    C --> D["ROI / 중심점"]
    D --> E["Hough Line / 기울기"]
```

| Edge 추출 | BEV 변환 | ROI 추출 |
|---|---|---|
| ![Edge](assets/perception/lane_edge.png) | ![BEV](assets/perception/bev_transform.png) | ![ROI](assets/perception/roi_points.png) |

| 입력 Topic | 출력 Topic | 출력 정보 |
|---|---|---|
| `/detections` | `/yolov8_lane_info` | 차선 중심점 3개, 차선 기울기 |

### 4.4 Path Planner — Cubic Spline 기반 경로 생성

[`path_planner_node.py`](src/decision_making_pkg/decision_making_pkg/path_planner_node.py) · [판단 함수 라이브러리](src/decision_making_pkg/decision_making_pkg/lib/decision_making_function_lib.py)

차선 중심점 3개에 차량 기준점 `(320, 360)`을 추가하고 Cubic Spline 보간으로 100개의 주행 경로 Point를 생성합니다. 위 좌표와 점 개수는 PBL1에서 설명한 대회 당시 알고리즘 기준입니다.

<p align="center"><img src="assets/planning/path_planning.gif" alt="경로 생성 시연" width="600"></p>

| 입력 Topic | 출력 Topic |
|---|---|
| `/yolov8_lane_info` | `/path_planning_result` |

### 4.5 Motion Planner — 조향 및 속도 결정

[`motion_planner_node.py`](src/decision_making_pkg/decision_making_pkg/motion_planner_node.py)

생성된 경로 후반부 두 점의 기울기를 계산하여 구간별 조향 명령을 결정합니다. 발표자료에서 설명한 기본 주행 로직은 조향 명령 `-7 ~ +7` 및 좌우 모터 명령 `225`를 사용합니다. 해당 값은 제어 명령 단위이며 물리적인 조향각(°)이나 실제 속도(km/h)가 아닙니다.

<p align="center"><img src="assets/control/motion_planning.gif" alt="조향 및 좌우 모터 제어 로그" width="480"></p>

| 입력 Topic | 출력 Topic |
|---|---|
| `/path_planning_result` | `/topic_control_signal` |

### 4.6 Serial Sender — Arduino 연동

[`serial_sender_node.py`](src/serial_communication_pkg/serial_communication_pkg/serial_sender_node.py) · [프로토콜 변환](src/serial_communication_pkg/serial_communication_pkg/lib/protocol_convert_func_lib.py) · [Arduino 펌웨어](driving/driving.ino)

`MotionCommand`에서 조향 및 좌우 모터 명령을 추출하고 Serial 전송 형식으로 변환하여 Arduino MCU에 전달합니다. MCU에서 조향모터와 구동모터를 제어하는 구조입니다.

## 5. ROS2 인터페이스

| Message | 역할 |
|---|---|
| [`DetectionArray.msg`](src/interfaces_pkg/msg/DetectionArray.msg) | 객체 및 차선 검출 결과 |
| [`LaneInfo.msg`](src/interfaces_pkg/msg/LaneInfo.msg) | 차선 중심점과 기울기 |
| [`TargetPoint.msg`](src/interfaces_pkg/msg/TargetPoint.msg) | 목표점 정보 |
| [`PathPlanningResult.msg`](src/interfaces_pkg/msg/PathPlanningResult.msg) | 생성된 경로 정보 |
| [`MotionCommand.msg`](src/interfaces_pkg/msg/MotionCommand.msg) | 조향 및 모터 제어 명령 |

## 6. 주행 모드 및 추가 미션 코드

### 시간측정 경기와 장애물 회피·신호등 모드

| 항목 | 차선 추종 모드 | 장애물 회피·신호등 모드 |
|---|---|---|
| 실행 스크립트 | [`run_driving.sh`](run_driving.sh) | [`run_obstacle.sh`](run_obstacle.sh) |
| YOLO 모델 | `best2.pt` | `0208best.pt` |
| 추론 장치 | `cuda:0` | `cuda:0` |
| 검출 임계값 | `0.08` | `0.08` |
| 실행 노드 수 | 6 | 8 |

장애물 회피·신호등 모드에는 차량 검출 및 신호등 검출 노드가 추가되고, 기본 Motion Planner 대신 장애물 대응 Motion Planner가 실행됩니다.

| 관련 소스코드 | 용도 |
|---|---|
| [`car_detector_node.py`](src/camera_perception_pkg/camera_perception_pkg/car_detector_node.py) | 차량 검출 관련 |
| [`traffic_light_detector_node.py`](src/camera_perception_pkg/camera_perception_pkg/traffic_light_detector_node.py) | 신호등 검출 관련 |
| [`obstacle_motion_planner_node.py`](src/decision_making_pkg/decision_making_pkg/obstacle_motion_planner_node.py) | 장애물 대응 주행 계획 관련 |

### 주차 관련 코드

- [주차 차량 검출](src/camera_perception_pkg/camera_perception_pkg/parking_car_detector_node.py)
- [주차 Motion Planner](src/decision_making_pkg/decision_making_pkg/parking_motion_planner_node.py)
- [LiDAR 기반 주차 Motion Planner](src/decision_making_pkg/decision_making_pkg/lidar_parking_motion_planner_node.py)
- [주차 Serial Sender](src/serial_communication_pkg/serial_communication_pkg/parking_serial_sender_node.py)

추가 미션의 세부 알고리즘과 실제 성공 여부는 소스코드 및 대회 기록 확인 후 별도로 정리할 예정입니다.

## 7. 개발 환경 및 실행 안내

| 영역 | 기술 |
|---|---|
| Middleware | ROS2 Humble |
| 인지 및 영상 처리 | YOLOv8, OpenCV |
| 경로 생성 | Cubic Spline |
| MCU | Arduino |
| 통신 | ROS2 Topic / Message, Serial |
| 실행 | Linux Bash, tmux |
| 추론 | CUDA (실행 스크립트 기준) |

원본 실행 스크립트는 당시 개발 PC의 절대 경로와 카메라 번호, CUDA 장치에 맞춰져 있습니다. 다른 PC에서 실행하려면 워크스페이스 경로, 모델 경로, 사용자 환경, 카메라 번호 및 시리얼 장치 설정을 먼저 확인해야 합니다.

ROS2 Humble 및 필요한 Python/ROS2 의존성을 설치한 Linux 환경에서 워크스페이스를 빌드합니다.

```bash
source /opt/ros/humble/setup.bash
colcon build
source install/local_setup.bash
```

실행 환경 설정을 조정한 뒤 해당 모드의 Bash 스크립트를 사용합니다. 주차 기능에 필요한 외부 `sllidar_ros2` 드라이버는 저장소에 포함하지 않았으므로 별도로 설치해야 합니다. 위 실행 절차의 재현성은 아직 별도 환경에서 검증되지 않았습니다.

## 8. 저장소 구조

```text
.
├── src/
│   ├── camera_perception_pkg/
│   ├── decision_making_pkg/
│   ├── interfaces_pkg/
│   └── serial_communication_pkg/
├── driving/driving.ino
├── data/
├── best2.pt
├── 0208best.pt
├── run_driving.sh
├── run_obstacle.sh
└── assets/
```

빌드 결과물, IDE 캐시, 전체 촬영 데이터 및 사용하지 않는 모델 체크포인트는 제외했습니다.

## 9. 개발 경험 및 후속 연구

대회용 자율주행 시스템은 카메라 기반 차선 인식과 경로 추종을 중심으로 구성했습니다. 이후 별도 SOTIF 프로젝트에서는 환경 변화에 따른 인식·제어 취약성을 분석하고 개선 알고리즘을 검증했습니다.

## 10. 자료 출처

- 대회 소개: 제4회 전국 대학생 AI 자율주행 경진대회 규정 ver. 2.4 (2026.05.13)
- 시스템 구조 및 노드 설명·실행 화면: 모빌리티제작실습1 PBL1 발표자료, 5~11페이지
- 모델 및 모드 구성: 대회용 `run_driving.sh`, `run_obstacle.sh`

본 프로젝트는 팀 공동 개발 결과를 기반으로 정리한 포트폴리오입니다.

<!-- 개인 담당 역할, 대회 성적 및 실제 주행 영상은 확인된 자료로 추가할 것. -->
