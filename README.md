# 2026 AI Autonomous Driving Competition

> 2026 전국 대학생 AI 자율주행 경진대회 참가를 위해  
> ROS2 및 YOLOv8 기반 자율주행 차량의 인지·판단·제어 시스템을 개발한 프로젝트입니다.

---

## 1. 프로젝트 소개

본 프로젝트는 **2026 전국 대학생 AI 자율주행 경진대회** 참가를 목표로 개발한  
실차 기반 자율주행 시스템입니다.

카메라 기반 차선 인식과 경로 생성, 차량 제어를 중심으로  
ROS2 노드 구조를 설계하였으며, 추가적으로 장애물 차량 인식, 신호등 인식, 주차 관련 기능까지 구현했습니다.

---

## 2. 대회 개요

<p align="center">
  <img src="assets/competition/competition_poster.png" width="800">
</p>

- **대회명**: 2026 전국 대학생 AI 자율주행 경진대회  
- **일자**: 2026.08.10  
- **장소**: 성균관대학교 자연과학캠퍼스 반도체관 라운지  
- **주요 미션**: 차선 추종 주행, 장애물 회피, 신호등 인식, 수직 주차

---

## 3. 실차 플랫폼

### 3-1. 차량 외관

<p align="center">
  <img src="assets/vehicle/vehicle_side.jpg" width="430">
  <img src="assets/vehicle/vehicle_top.jpg" width="300">
</p>

위 차량은 실제 대회에서 사용한 자율주행 실차 플랫폼입니다.  
차량 내부에는 연산장치, 제어보드, 전원부, 센서 인터페이스가 탑재되어 있으며,  
차체 외부에는 주행을 위한 카메라 및 추가 센서가 장착되어 있습니다.

### 3-2. 하드웨어 구성

- **전방 카메라**: 차선 및 객체 인식을 위한 영상 입력
- **연산장치**: ROS2 기반 자율주행 알고리즘 실행
- **MCU**: 조향 및 구동 제어
- **센서부**: 주행 및 미션 수행 보조
- **LiDAR**: 주차 및 주변 환경 인지 보조

---

## 4. ROS2 시스템 아키텍처

본 시스템은 **인지(Perception) - 판단(Decision Making) - 제어(Control)** 구조로 구성하였습니다.

### 주요 패키지 구성

- `camera_perception_pkg`
  - 카메라 영상 수집
  - YOLOv8 기반 객체/차선 인식
  - 차선 정보 추출
- `decision_making_pkg`
  - 주행 경로 생성
  - 조향 및 속도 제어
  - 장애물 회피 / 주차 판단
- `serial_communication_pkg`
  - 상위 제어 명령을 MCU 제어 명령으로 변환
- `interfaces_pkg`
  - ROS2 Topic 통신을 위한 사용자 정의 메시지 정의

---

## 5. 노드별 자율주행 알고리즘

### 5-1. Image Publisher Node
- 카메라에서 영상을 입력받아 ROS2 토픽으로 발행
- 입력 영상 크기: 640×480
- 후속 인지 노드의 입력 데이터 역할 수행

**관련 코드**
- `src/camera_perception_pkg/camera_perception_pkg/image_publisher_node.py`

---

### 5-2. YOLOv8 Node
- 입력 영상에서 차선 및 객체를 검출
- YOLOv8 모델을 기반으로 실시간 추론 수행
- 주행 상황에 따라 서로 다른 모델 사용

**관련 코드**
- `src/camera_perception_pkg/camera_perception_pkg/yolov8_node.py`

**사용 모델**
- 일반 주행: `best2.pt`
- 장애물 미션: `0208best.pt`

---

### 5-3. Lane Info Extractor Node
- YOLO 검출 결과를 기반으로 차선 정보를 추출
- Edge 검출, BEV(Bird's Eye View) 변환, ROI 설정 등을 통해 주행 가능한 차선 중심 정보를 생성

**관련 코드**
- `src/camera_perception_pkg/camera_perception_pkg/lane_info_extractor_node.py`

---

### 5-4. Path Planner Node
- 추출된 차선 중심 정보를 기반으로 주행 경로 생성
- 차량이 따라갈 목표 경로를 생성하고 후속 제어 노드로 전달

**관련 코드**
- `src/decision_making_pkg/decision_making_pkg/path_planner_node.py`

---

### 5-5. Motion Planner Node
- 생성된 경로를 기반으로 조향각 및 속도 명령 생성
- 차선 추종 주행을 위한 핵심 제어 노드

**관련 코드**
- `src/decision_making_pkg/decision_making_pkg/motion_planner_node.py`

---

### 5-6. Obstacle Motion Planner Node
- 장애물 차량 및 신호등 인식 결과를 반영하여 장애물 회피 및 상황 대응 주행 수행

**관련 코드**
- `src/decision_making_pkg/decision_making_pkg/obstacle_motion_planner_node.py`

---

### 5-7. Serial Sender Node
- 상위 자율주행 알고리즘의 명령을 실제 차량 제어 신호로 변환
- MCU와 통신하여 조향 및 구동 명령 전달

**관련 코드**
- `src/serial_communication_pkg/serial_communication_pkg/serial_sender_node.py`

---

## 6. 실행 구조

### 일반 차선 추종 주행
- `run_driving.sh`

실행 노드:
1. image_publisher_node
2. yolov8_node
3. lane_info_extractor_node
4. path_planner_node
5. motion_planner_node
6. serial_sender_node

### 장애물 및 신호등 주행
- `run_obstacle.sh`

실행 노드:
1. image_publisher_node
2. yolov8_node
3. lane_info_extractor_node
4. path_planner_node
5. car_detector_node
6. traffic_light_detector_node
7. obstacle_motion_planner_node
8. serial_sender_node

---

## 7. 차량 제어 펌웨어

실차 제어를 위한 MCU 코드는 Arduino 기반으로 작성하였습니다.

**관련 코드**
- `driving/driving.ino`

---

## 8. 대회 영상

<p align="center">
  <a href="https://www.youtube.com/watch?v=5do46bXIABA">
    <img src="assets/competition/competition_poster.png" width="700">
  </a>
</p>

- **대회 영상 보기**: [YouTube 링크](https://www.youtube.com/watch?v=5do46bXIABA)

---

## 9. 저장소 구조

```text
2026_AI_Autonomous_Driving_Competition/
├── assets/
├── data/
├── docs/
├── driving/
├── src/
├── 0208best.pt
├── best2.pt
├── run_driving.sh
├── run_obstacle.sh
└── README.md
```

---

## 10. 개발 환경

- **OS**: Ubuntu 22.04
- **Middleware**: ROS2 Humble
- **Language**: Python, Arduino C++
- **Vision Model**: YOLOv8
- **Communication**: Serial
- **Additional Sensor**: LiDAR

---

## 11. 개인 기여

- ROS2 기반 자율주행 소프트웨어 구조 설계
- 차선 인식 및 경로 생성 알고리즘 개발
- 차량 제어 로직 및 노드 연동
- 실행 스크립트 구성 및 시스템 통합
- 대회 주행 테스트 및 성능 검증

---

## 12. 후속 확장

본 프로젝트에서 개발한 자율주행 알고리즘은 이후  
환경 변화에 따른 성능 저하와 차선 검출 실패 문제를 분석하는  
**SOTIF 기반 자율주행 안정성 개선 프로젝트**로 확장되었습니다.
