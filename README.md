<div align="center">

# 2026 AI Autonomous Driving Competition
### ROS2 및 YOLOv8 기반 실차 자율주행 시스템

**제4회 전국 대학생 AI 자율주행 경진대회 참가 프로젝트**

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E) ![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420) ![YOLOv8](https://img.shields.io/badge/YOLO-v8-111827) ![Python](https://img.shields.io/badge/Python-3-3776AB) ![Arduino](https://img.shields.io/badge/Arduino-MCU-00979D)

<img src="assets/vehicle/vehicle_side.jpg" width="600" alt="대회 차량">

[대회 영상 보기 (YouTube)](https://www.youtube.com/watch?v=5do46bXIABA)

</div>

---

## 1. 프로젝트 개요

본 프로젝트는 2026 전국 대학생 AI 자율주행 경진대회에 참가하기 위해 개발한 팀 프로젝트이다. 규정 트랙에서 실제 차량을 자율주행시키기 위해 카메라 기반 인지, 주행 경로 생성, 조향·구동 명령 계산 및 Arduino MCU 제어를 ROS2 노드로 구성하였다. 차선 추종 주행을 기본으로, 장애물 차량과 신호등에 대응하는 주행 모드 및 주차 관련 기능을 개발하였다.

| 개발 영역 | 주요 기술 |
|---|---|
| 인지 (Perception) | YOLOv8 Segmentation, OpenCV, BEV, ROI, Hough Transform |
| 판단 및 계획 (Decision & Planning) | 차선 중심점 추출, Natural Cubic Spline, 규칙 기반 조향, 미션 상태 머신 |
| 제어 (Control) | ROS2 MotionCommand, Serial, Arduino, PWM, 조향 위치 피드백 |
| 시스템 통합 | ROS2 Topic, Custom Message, QoS, CUDA, tmux 실행 스크립트 |

이 저장소는 대회용 소프트웨어와 관련 개발 자료를 보존한다. 이후 진행한 SOTIF 기반 안전성 개선 실험과 결과는 별도 프로젝트로 구분한다.

## 2. 대회 개요

<p align="center">
  <img src="assets/competition/competition_poster.png" width="520" alt="대회 포스터">
</p>

| 항목 | 내용 |
|---|---|
| 대회명 | 제4회 전국 대학생 AI 자율주행 경진대회 |
| 개최 연도 | 2026년 |
| 관련 사업단 | 성균관대학교 미래차부트캠프사업단 |
| 주행 플랫폼 | 대회 규격 전동차 |
| 시간 측정 경기 | 2차선을 따라 반시계 방향으로 2바퀴 주행, 제한 시간 4분 |
| 미션 수행 경기 | 장애물 회피, 신호등, 수직 주차 |

대회 규정(ver. 2.4, 2026.05.13)에 따르면 시간 측정 경기 완주 팀 중 상위 7개 팀이 미션 수행 경기에 진출한다.

| 미션 | 주요 요구사항 | 배점 |
|---|---|---:|
| 시간 측정 | 차선 이탈을 최소화하며 두 바퀴 완주 | 주행시간 및 페널티 |
| 장애물 회피 | 배치된 장애물 차량 3대를 피해 주행 | 200 |
| 신호등 | 적색 신호 정차, 녹색 전환 후 5초 이내 출발 | 100 |
| 수직 주차 | 후진 주차 후 3~5초 정차하고 출차 | 200 |

위 항목은 **대회 규정상 요구사항**이다. 모든 미션의 실제 완수나 수상을 의미하지 않는다.

## 3. 실차 하드웨어

<table>
<tr>
<td align="center"><img src="assets/vehicle/vehicle_side.jpg" width="440" alt="차량 측면"><br>실제 차량 외관</td>
<td align="center"><img src="assets/vehicle/vehicle_top.jpg" width="340" alt="차량 상단"><br>차량 내부 및 센서 구성</td>
</tr>
</table>

| 구성 | 역할 |
|---|---|
| 전방 카메라 | 차선, 장애물 차량, 신호등 인식용 영상 취득 |
| 연산장치 | ROS2 노드 실행, CUDA 기반 YOLO 추론, 경로·제어 명령 계산 |
| LiDAR | 주차 관련 거리 정보 수집 및 주변 환경 인지 |
| Arduino MCU | Serial 명령 해석 및 조향·좌우 구동모터 제어 |
| 조향 가변저항 | 조향 위치 측정 및 목표 위치 추종 |
| 모터 드라이버 | PWM 및 방향 신호에 따른 모터 구동 |

## 4. ROS2 시스템 아키텍처

<p align="center">
  <img src="assets/architecture/ros2_architecture.png" width="900" alt="ROS2 자율주행 시스템 아키텍처">
</p>

인지 단계에서 카메라 영상과 검출 결과를 생성하고, 판단 단계에서 차선 중심점과 목표 경로를 이용해 제어 명령을 계산한다. 마지막으로 통신 노드가 MCU에 명령을 전달한다.

```mermaid
flowchart TD
    CAM["Front Camera"] --> IMG["image_publisher_node"]
    IMG -->|/image_raw| YOLO["yolov8_node"]
    YOLO -->|/detections| LANE["lane_info_extractor_node"]
    LANE -->|/yolov8_lane_info| PATH["path_planner_node"]
    PATH -->|/path_planning_result| MOTION["motion_planner_node"]
    MOTION -->|/topic_control_signal| SERIAL["serial_sender_node"]
    SERIAL -->|USB Serial| MCU["Arduino MCU"]
    MCU --> STEER["Steering Motor"]
    MCU --> MOTOR["Left / Right Drive Motor"]
```

| 패키지 | 담당 기능 |
|---|---|
| [`camera_perception_pkg`](src/camera_perception_pkg) | 영상 입력, YOLO 추론, 차선·차량·신호등·주차 관련 인지 |
| [`decision_making_pkg`](src/decision_making_pkg) | 스플라인 경로 생성, 일반 주행·장애물 회피·주차 제어 |
| [`interfaces_pkg`](src/interfaces_pkg) | 노드 간 사용자 정의 Message |
| [`serial_communication_pkg`](src/serial_communication_pkg) | 일반 및 주차용 차량 제어 명령 송신 |
| [`sllidar_ros2`](src/sllidar_ros2) | 외부 LiDAR ROS2 드라이버 |

## 5. 노드별 핵심 알고리즘

### 5.1 Image Publisher — 카메라 영상 입력

<p align="center">
  <img src="assets/perception/camera_input.png" width="650" alt="카메라 입력 화면">
</p>

- 입력: 카메라, 저장 이미지 또는 영상 파일
- 처리: OpenCV로 프레임을 획득하고 640 × 480 해상도로 변환한 뒤 CvBridge를 통해 ROS2 Image 메시지로 변환
- 발행: `/image_raw` (`sensor_msgs/Image`)
- 타이머: 0.03초, 약 33.3 Hz의 설정상 발행 주기
- QoS: RELIABLE, KEEP_LAST, VOLATILE, depth 1

실차 주행과 저장된 이미지·영상 기반의 인지 알고리즘 시험에서 동일한 후단 노드를 사용할 수 있도록 입력 모드를 구분하였다. 실제 발행률은 카메라 및 처리 환경에 따라 달라질 수 있다.

[image_publisher_node.py](src/camera_perception_pkg/camera_perception_pkg/image_publisher_node.py)

### 5.2 YOLOv8 — 차선 및 객체 인식

<p align="center">
  <img src="assets/perception/yolo_detection.png" width="650" alt="YOLOv8 차선 검출">
</p>

`/image_raw`를 구독하고 Ultralytics YOLO 모델로 추론한다. 검출 결과를 사용자 정의 `DetectionArray`로 변환하여 `/detections`에 발행한다. 차선은 Bounding Box뿐 아니라 **Segmentation Mask**로 처리함으로써 차선 영역의 윤곽과 형상을 후단에서 활용할 수 있다.

| 파라미터 | 일반 주행 | 장애물·신호등 주행 |
|---|---|---|
| 모델 | `best2.pt` | `0208best.pt` |
| Device | `cuda:0` | `cuda:0` |
| Confidence threshold | 0.08 | 0.08 |

위 설정은 저장소의 두 실행 스크립트 기준이다. 노드 자체의 기본 threshold와는 구분된다. YOLO 노드는 ROS2 LifecycleNode 구조로 모델 초기화와 추론 활성화 단계를 관리한다.

[yolov8_node.py](src/camera_perception_pkg/camera_perception_pkg/yolov8_node.py) · [DetectionArray.msg](src/interfaces_pkg/msg/DetectionArray.msg)

### 5.3 Lane Info Extractor — BEV 및 차선 중심점 추출

YOLO가 인식한 차선 마스크를 실제 경로 계획에 사용할 좌표 정보로 변환한다. 기본 목표 차선은 `lane2`이며, `/target_lane`을 통해 `lane1` 또는 `lane2`로 변경할 수 있다.

<table>
<tr>
<td align="center"><img src="assets/perception/lane_edge.png" width="300" alt="차선 Edge"><br>① Segmentation Mask 윤곽 추출</td>
<td align="center"><img src="assets/perception/bev_transform.png" width="300" alt="BEV"><br>② Perspective Transform</td>
<td align="center"><img src="assets/perception/roi_points.png" width="300" alt="ROI"><br>③ ROI 및 중심점 계산</td>
</tr>
</table>

**처리 흐름**

1. 검출 결과 중 현재 목표 차선 클래스에 해당하는 Mask의 윤곽을 추출한다.
2. Perspective Transform으로 차선 영상을 Bird's Eye View (BEV)로 변환한다.
3. BEV 영상의 y=300 이후 하단 ROI를 사용한다.
4. Hough Line 기반으로 차선의 대표 기울기를 계산한다.
5. ROI 내부 y=20, 80, 140 위치에서 차선 중심점 3개를 계산한다.
6. 중심 좌표와 기울기를 `LaneInfo` 메시지로 발행한다.

| 주요 코드 설정 | 값 |
|---|---|
| BEV 입력 기준점 | (238,260), (415,260), (575,475), (92,475) |
| BEV 출력 좌우 경계 | 영상 폭의 30%, 70% |
| ROI 시작 위치 | y=300 px |
| 중심점 계산 위치 | ROI y=20, 80, 140 (BEV 기준 y=320, 380, 440) |
| 중심점 탐색 두께 설정 | 10 px |
| 차선 폭 추정 파라미터 | 300 px |
| Hough 각도 제한 파라미터 | 70 |
| 발행 Topic | `/yolov8_lane_info`, `/roi_image` |

검출 결과가 없거나 목표 차선 클래스가 존재하지 않으면 차선 정보 발행을 생략한다. 이 동작은 이후 인식 공백과 오래된 경로 사용 가능성을 검토하는 계기가 되었다.

[lane_info_extractor_node.py](src/camera_perception_pkg/camera_perception_pkg/lane_info_extractor_node.py) · [영상처리 함수 라이브러리](src/camera_perception_pkg/camera_perception_pkg/lib/camera_perception_func_lib.py)

### 5.4 Path Planner — Cubic Spline 기반 경로 생성

<p align="center">
  <img src="assets/planning/path_planning.gif" width="650" alt="스플라인 경로 생성 GIF">
</p>

입력된 `LaneInfo`에 차선 목표점이 3개 이상 있을 때 경로를 계산한다. 차선 중심점에 코드상의 차량 기준점 `(320, 360)`을 추가하고 y 좌표 순으로 정렬한 후, SciPy의 `CubicSpline`을 적용한다.

각 구간의 x 좌표를 y에 대한 3차 다항식으로 표현한다.

```text
x(y) = aᵢ(y − yᵢ)³ + bᵢ(y − yᵢ)² + cᵢ(y − yᵢ) + dᵢ
```

- Natural Cubic Spline (`bc_type='natural'`)을 사용한다.
- 경로의 y 범위를 100개 점으로 균등 분할하여 x 좌표를 보간한다.
- 보간된 `x_points`, `y_points` 배열을 `/path_planning_result`로 발행한다.
- 입력 좌표와 차량 기준점은 코드상의 픽셀 좌표이며 물리적인 거리 단위가 아니다.

[path_planner_node.py](src/decision_making_pkg/decision_making_pkg/path_planner_node.py) · [PathPlanningResult.msg](src/interfaces_pkg/msg/PathPlanningResult.msg)

### 5.5 Motion Planner — 규칙 기반 조향 및 속도 결정

<p align="center">
  <img src="assets/control/motion_planning.gif" width="650" alt="주행 제어 GIF">
</p>

생성된 100개 경로점 중 뒤에서 10번째 점과 마지막 점을 사용해 목표 기울기를 계산한다. 두 점을 P1=(x1,y1), P2=(x2,y2)라 할 때, 코드에서 사용하는 각도 계산식은 다음과 같다.

```text
θ = atan((x2 − x1) / (y1 − y2)) × 180 / π
```

계산한 기울기는 구간별 조향 명령으로 변환한다.

| 기울기 절댓값 (deg) | 조향 명령 크기 |
|---:|---:|
| 0~10 | 0 |
| 10 초과~15 | 3 |
| 15 초과~20 | 4 |
| 20 초과~35 | 5 |
| 35 초과~80 | 6 |
| 80 초과 | 7 |

음수 기울기는 좌회전, 양수 기울기는 우회전 명령으로 매핑한다. 조향 명령 ±7은 **단계형 제어값**이며 실제 바퀴 각도(deg)를 직접 의미하지 않는다.

- 정상 주행 시 좌우 구동 명령: 225 (최대 255 기준)
- 제어 타이머: 0.02초 (설정상 50 Hz)
- 입력 경로가 없는 초기 상태에서는 정지 명령 생성
- `/topic_control_signal`로 `MotionCommand` 발행
- `/target_slope`로 기울기 값 발행

[motion_planner_node.py](src/decision_making_pkg/decision_making_pkg/motion_planner_node.py) · [기울기 계산 함수](src/decision_making_pkg/decision_making_pkg/lib/decision_making_function_lib.py)

### 5.6 Serial Sender — 상위 제어기와 MCU 연동

`MotionCommand`의 조향 및 좌우 구동 명령을 문자열로 변환하여 Arduino로 전송한다.

```text
s{steering}l{left_speed}r{right_speed}\n
```

예시: `s-3l225r225` (뒤에 개행 문자 포함)

| 항목 | 설정 |
|---|---|
| 기본 포트 | `/dev/ttyACM0` |
| Baud rate | 115200 bps |
| 시작 동작 | 정지 상태 대기 |
| `g` + Enter | 주행 허용 |
| `s` + Enter | 정지 명령 전송 |
| 노드 종료 | 정지 명령 전송 및 포트 닫기 |

모션 명령이 수신되더라도 시작 입력 전에는 실제 주행 명령을 송신하지 않도록 구성하였다. 이 기능은 대회 출발 신호에 맞춰 출발하기 위한 실행 구조이다.

[serial_sender_node.py](src/serial_communication_pkg/serial_communication_pkg/serial_sender_node.py) · [시리얼 프로토콜 변환 함수](src/serial_communication_pkg/serial_communication_pkg/lib/protocol_convert_func_lib.py)

## 6. 추가 미션 알고리즘

### 6.1 장애물 회피 및 신호등 대응

일반 주행과 동일한 차선 인식 및 경로 생성 구조에 차량 인지, 신호등 인지, 장애물 전용 Motion Planner를 추가하였다. 장애물 회피 모드는 `/target_lane`을 발행하여 Lane Info Extractor의 추종 차선을 변경할 수 있다.

```mermaid
flowchart LR
    DET["/detections"] --> CAR["car_detector_node"]
    DET --> LIGHT["traffic_light_detector_node"]
    PATH["/path_planning_result"] --> OBS["obstacle_motion_planner_node"]
    CAR --> OBS
    LIGHT --> OBS
    OBS -->|/target_lane| LANE["lane_info_extractor_node"]
    OBS -->|/topic_control_signal| SERIAL["serial_sender_node"]
```

장애물 제어 코드에는 `NORMAL`, `FIRST_TURN`, `SECOND_TURN`, `LANE1_SETTLE` 상태가 정의되어 있다. 두 단계의 조향 구간 및 차선 안정화 구간을 이용해 목표 차선 변경 후 차선 추종으로 복귀하는 구조이다.

| 항목 | 코드상 설정 |
|---|---:|
| 정상 주행 구동 명령 | 225 |
| 차선 변경 구동 명령 | 180 |
| 최대 조향 명령 크기 | 7 |
| 제어 타이머 | 0.02 s |

신호등 인지 결과도 전용 판단 노드에서 처리한다. 장애물 상태 머신과 별도로 적색 신호 정차 조건을 검사하는 함수가 구현되어 있다.

관련 코드: [차량 인지](src/camera_perception_pkg/camera_perception_pkg/car_detector_node.py) · [신호등 인지](src/camera_perception_pkg/camera_perception_pkg/traffic_light_detector_node.py) · [장애물 Motion Planner](src/decision_making_pkg/decision_making_pkg/obstacle_motion_planner_node.py)

### 6.2 LiDAR 기반 수직 주차

LiDAR 주차 코드에서는 `/scan` 거리 정보를 이용하고 `/parking_enable` 입력으로 동작을 활성화한다. 전진 진입, 후진 및 중앙 정렬, 정차, 출차를 상태 머신으로 분리한다.

```mermaid
flowchart TD
    A["IDLE"] --> B["SEARCH_TRIGGER"]
    B --> C["FORWARD_LEFT"]
    C --> D["STOP_BEFORE_REVERSE"]
    D --> E["REVERSE_RIGHT_ENTRY"]
    E --> F["REVERSE_CENTERING"]
    F --> G["PARKED"]
    G --> H["EXIT_STRAIGHT"]
    H --> I["EXIT_RIGHT"]
    I --> J["EXIT_FINAL_STRAIGHT"]
    J --> K["DONE"]
```

| 파라미터 | 코드상 설정 |
|---|---:|
| 제어 타이머 | 0.05 s |
| Scan timeout | 0.50 s |
| 후진 중 후방 안전 거리 기준 | 0.22 m |
| 중앙 정렬 허용 오차 설정 | 0.08 m |
| 주차 완료 정차 시간 | 4.00 s |

위 그림은 상태 정의에 따른 기본 동작 개념이며, 모든 예외 전이를 나타내지는 않는다. 수치와 상태는 저장소 코드의 설정값으로, 대회에서 해당 미션을 실제로 완수했다는 결과와는 구분한다.

관련 코드: [LiDAR 주차 Motion Planner](src/decision_making_pkg/decision_making_pkg/lidar_parking_motion_planner_node.py) · [카메라 주차 인지](src/camera_perception_pkg/camera_perception_pkg/parking_car_detector_node.py) · [주차 Motion Planner](src/decision_making_pkg/decision_making_pkg/parking_motion_planner_node.py) · [주차용 Serial Sender](src/serial_communication_pkg/serial_communication_pkg/parking_serial_sender_node.py)

## 7. Arduino 차량 제어 펌웨어

[driving.ino](driving/driving.ino)는 Serial로 수신한 명령을 해석하여 조향모터와 좌우 구동모터를 제어한다. 조향부는 가변저항 위치 정보를 사용하여 명령에 대응하는 목표 위치를 추종한다.

| 조향 관련 파라미터 | 값 |
|---|---:|
| 가변저항 입력 | A0 |
| 좌측 최대 ADC 기준 | 648 |
| 중앙 ADC 기준 | 453 |
| 우측 최대 ADC 기준 | 265 |
| 최대 조향 단계 | 7 |
| 조향 도달 허용 오차 설정 | 10 |
| 조향 재동작 허용 오차 설정 | 16 |
| 빠른/느린 조향 PWM 설정 | 80 / 45 |

좌우 구동모터는 명령의 부호에 따라 전진·후진 방향을 선택하고 PWM으로 구동한다. 조향 위치와 속도 명령은 서로 다른 물리량이므로 단위를 혼동하지 않는다.

## 8. ROS2 Topic 및 Message

| Topic | Message Type | 역할 |
|---|---|---|
| `/image_raw` | `sensor_msgs/Image` | 카메라 영상 |
| `/detections` | `interfaces_pkg/DetectionArray` | YOLO 검출 데이터 |
| `/yolov8_lane_info` | `interfaces_pkg/LaneInfo` | 차선 기울기 및 목표점 |
| `/roi_image` | `sensor_msgs/Image` | ROI 확인용 영상 |
| `/path_planning_result` | `interfaces_pkg/PathPlanningResult` | 보간된 경로점 |
| `/topic_control_signal` | `interfaces_pkg/MotionCommand` | 조향 및 구동 명령 |
| `/target_slope` | `std_msgs/Float32` | 계산된 경로 기울기 |
| `/target_lane` | `std_msgs/String` | 추종할 차선 변경 |
| `/yolov8_car_info` | `std_msgs/String` | 장애물 인지 정보 |
| `/yolov8_traffic_light_info` | `std_msgs/String` | 신호등 인지 정보 |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR 거리 데이터 |

사용자 정의 메시지 원본은 [`src/interfaces_pkg/msg`](src/interfaces_pkg/msg)에 포함되어 있다.

## 9. 개발 및 실행 환경

| 구분 | 환경 |
|---|---|
| OS / Middleware | Ubuntu 22.04 / ROS2 Humble |
| Language | Python, Arduino C++ |
| AI / Vision | Ultralytics YOLOv8, PyTorch/CUDA, OpenCV |
| Numerical Computing | NumPy, SciPy |
| ROS Interface | rclpy, CvBridge, Custom Message |
| Communication | PySerial, Arduino Serial |
| Execution | Bash, tmux |

### 주행 모드

| 모드 | 실행 스크립트 | 특징 |
|---|---|---|
| 일반 차선 추종 | [`run_driving.sh`](run_driving.sh) | 6개 노드, `best2.pt` |
| 장애물·신호등 대응 | [`run_obstacle.sh`](run_obstacle.sh) | 8개 노드, `0208best.pt` |

기존 스크립트는 대회 당시 Linux 사용자 경로 및 ROS2 설치 경로를 사용한다. 다른 환경에서 실행하려면 workspace 경로, HOME/USER, XAUTHORITY, 카메라 번호, 모델 경로와 시리얼 포트 등을 해당 장비에 맞게 수정해야 한다. 이 문서는 코드와 설정을 정리한 것으로, 현재 장비에서 빌드 및 실차 재현 시험을 완료했다는 의미는 아니다.

## 10. 저장소 구조

```text
2026_AI_Autonomous_Driving_Competition/
├── assets/                      # 대회 및 차량 사진, 알고리즘 실행 화면
├── data/                        # 영상 수집 코드와 이미지
├── driving/
│   └── driving.ino              # Arduino 차량 제어
├── src/
│   ├── camera_perception_pkg/   # 영상 및 객체 인지
│   ├── decision_making_pkg/     # 경로 생성 및 미션 제어
│   ├── interfaces_pkg/          # 사용자 정의 메시지
│   ├── serial_communication_pkg/
│   └── sllidar_ros2/            # 외부 LiDAR 드라이버
├── *.pt                         # YOLO 모델 및 체크포인트
├── run_driving.sh
├── run_obstacle.sh
└── README.md
```

## 11. 대회 영상 및 후속 개발

<div align="center">
<a href="https://www.youtube.com/watch?v=5do46bXIABA">
  <img src="https://i.ytimg.com/vi/5do46bXIABA/hqdefault.jpg" width="640" alt="대회 영상 (YouTube)">
</a>

**[대회 영상 보기](https://www.youtube.com/watch?v=5do46bXIABA)**

</div>

대회 이후 기존 카메라 기반 자율주행 시스템의 환경 변화 대응 및 차선 인식 실패에 대한 취약성을 SOTIF 관점에서 분석하는 후속 프로젝트를 진행하였다. 대회용 코드와 후속 개선 코드의 검증 결과는 서로 구분한다.

## 12. 출처 및 개발 범위

- 대회 정보: 제4회 전국 대학생 AI 자율주행 경진대회 규정 ver. 2.4 (2026.05.13)
- 시스템 및 노드별 시각 자료: 팀 프로젝트의 PBL1 발표자료
- 알고리즘 설명과 설정값: 본 저장소의 ROS2 코드, Arduino 코드 및 실행 스크립트
- 팀 공동 개발 프로젝트이며, 외부 라이브러리 및 기반 코드의 기존 저작권 고지와 라이선스를 유지한다. YOLO ROS2 코드에 명시된 GPL 고지, 성균관대학교 Automation Lab 기반 코드의 작성자 표시 및 `sllidar_ros2`의 라이선스를 존중한다.
- 개인 담당 범위 및 실제 대회 순위·미션 성공 기록은 확인된 자료를 바탕으로 별도 기재할 예정이다.
