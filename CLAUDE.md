<!-- v1.1 | 2026.05.06 16:57 | /vision/detected_objects coordinates 단위 표기 m → mm 통일 -->
# DooB-E 프로젝트 컨텍스트 (Claude Code용)

## 코드 수정 규칙

파일을 수정할 때마다 해당 파일 **상단에 아래 형식의 주석을 추가하거나 업데이트**한다.

```python
# v1.2 | 2026.05.03 | gripper IP 설정 추가
```

- 버전은 기능 단위로 증가 (v1.0 → v1.1 → v1.2 ...)
- 날짜는 수정 날짜 (YYYY.MM.DD)
- 수정 사항은 한 줄 요약
- 기존 버전 주석이 있으면 해당 줄만 업데이트 (누적하지 않음)
- shebang(`#!/usr/bin/env python3`) 또는 인코딩 선언이 있으면 그 다음 줄에 추가

---

## 프로젝트 개요

**프로젝트명**: Industrial Cleanup Robot "DooB-E" (두비)  
**로봇**: Doosan Robotics M0609 (6-DOF) + OnRobot RG2 그리퍼  
**목적**: 음성 명령으로 산업 현장 정리정돈, 불량품 분류, FOD 제거, 재고 관리를 수행하는 자율 로봇 시스템  
**웨이크워드**: "두비", "두비야"

---

## 기술 스택

| 분류 | 기술 |
|------|------|
| 로봇 미들웨어 | ROS2 Humble (rclpy) |
| 로봇 제어 | DRL (Doosan Robot Language, Python) |
| 음성 인식 | OpenAI `gpt-4o-transcribe` API |
| 자연어 처리 | OpenAI GPT-4o API |
| 웨이크워드 | openWakeWord + GradientBoostingClassifier (커스텀 학습) |
| 객체 감지 | YOLO (yoloe-26l-seg) |
| 3D 위치 추정 | Intel RealSense (depth + camera_info) |
| 통신 포맷 | JSON (std_msgs/String 래핑) |
| 그리퍼 제어 | Modbus TCP (pymodbus) |
| 대시보드 | Python HTTP Server + Three.js + MediaPipe |

---

## 전체 플로우

```
[robot_web/server.py]
  웨이크워드 감지 ("두비야")
  → STT (gpt-4o-transcribe)
  → 명령 파싱 (GPT-4o)
  → /system/command 발행
  → 웹 대시보드 표시 (ROS2 토픽 구독)

[integration/task_executor.py]
  /system/command 수신
  → /vision/detected_objects에서 대상 물체 선택
  → 좌표 변환 (camera_link → robot base, coord_transform.py)
  → pick/place 실행 (motion.py + gripper.py)
  → /robot/status 발행

[robot_web/server.py ROS2 bridge]
  /vision/detected_objects 구독 → YOLO + RealSense로 실시간 생성
  /robot/status 구독 → 대시보드에 표시
```

---

## 패키지 구조

ROS2 워크스페이스 루트는 `~/doobE/`이며, 소스 코드는 `src/` 아래에 있습니다.

```
~/doobE/                             ← ROS2 워크스페이스 루트 (colcon 빌드 위치)
├── src/                             ← git 저장소 루트 (브랜치: yun)
│   ├── CLAUDE.md                    ← 이 파일
│   ├── robot_web/                   ← 웹 대시보드 + 메인 실행 서버
│   │   ├── server.py                (웨이크워드·STT·명령파싱·ROS2 bridge·HTTP 서버 통합)
│   │   ├── best.pt                  (YOLO 모델 — gitignore, 직접 배치)
│   │   ├── index.html               (Three.js + MediaPipe 손 추적 대시보드)
│   │   ├── app.js
│   │   └── style.css
│   ├── doobe_gazebo/                ← ROS2 패키지: Gazebo 시뮬레이션 연동
│   │   ├── doobe_gazebo/
│   │   │   ├── gz_camera_relay.py   (Gazebo 카메라 토픽 → robot_web 기대 토픽 + depth 변환)
│   │   │   ├── gz_task_executor.py  (Gazebo용 task executor — DRL SDK 없이 동작)
│   │   │   └── gz_motion.py         (dsr_position_controller joint 명령 발행)
│   │   └── launch/
│   │       └── doobe_gazebo.launch.py  (전체 시뮬레이션 파이프라인 launch)
│   ├── integration/                 ← ROS2 패키지: 실물 로봇 실행 제어
│   │   └── integration/
│   │       ├── task_executor.py     (명령 수신 → pick/place 실행 → 상태 발행)
│   │       ├── coord_transform.py   (camera_link → robot base 좌표 변환)
│   │       ├── motion.py            (DRL SDK pick/place/go_home)
│   │       └── gripper.py           (Modbus TCP로 OnRobot RG2 제어)
│   ├── stt/                         ← ROS2 패키지: 음성 인식 + 명령 파싱
│   │   └── stt/
│   │       ├── stt_runner.py        (음성 녹음 → gpt-4o-transcribe 전사)
│   │       ├── command_parser.py    (GPT-4o로 텍스트 → /system/command JSON)
│   │       └── .env                 (OPENAI_API_KEY — gitignore)
│   └── wake_word_training/          ← 웨이크워드 학습 스크립트 (ROS2 패키지 아님)
│       ├── wakeup_word.py           (WakeupWord 클래스 — server.py에서 import)
│       ├── train_wakeword.py
│       ├── collect_samples.py
│       └── models/doobE.pkl         (학습된 분류기 — gitignore)
├── build/
└── install/
```

두산 로봇 관련 코드는 `~/cobot_ws/src/doosan-robot2/` 에 존재 (브랜치: gazebo).  
주요 수정 파일: `dsr_description2/xacro/d435i.xacro`, `dsr_gazebo2/launch/dsr_gazebo.launch.py`
---

## ROS2 토픽 인터페이스 (실제 사용)

| 토픽 | 타입 | 발행자 | 구독자 | 설명 |
|------|------|--------|--------|------|
| `/system/command` | `std_msgs/String` | `server.py` (command_parser) | `task_executor.py` | 파싱된 작업 명령 JSON |
| `/vision/detected_objects` | `std_msgs/String` | `server.py` (YOLO bridge) | `task_executor.py` | YOLO 감지 결과 + 3D 좌표 JSON |
| `/robot/status` | `std_msgs/String` | `task_executor.py` | `server.py` (웹 표시용) | 작업 진행 상태 JSON |
| `/voice/wake_word` | `std_msgs/String` | `server.py` 또는 `publish_wake_word.py` | `server.py` (bridge 모드) | 웨이크워드 감지 이벤트 |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | RealSense 드라이버 | `server.py` | RGB 이미지 (MJPEG 스트리밍) |
| `/camera/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | RealSense 드라이버 | `server.py` | Depth 이미지 |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | RealSense 드라이버 | `server.py` | 카메라 내부 파라미터 (3D 변환용) |

---

## JSON 포맷 명세

### /system/command
```json
{
  "topic": "/system/command",
  "command_id": "cmd_a1b2",
  "raw_text": "모양에 따라 볼트와 너트를 정리해줘",
  "action": "sort",
  "primary_criteria": "shape",
  "targets": ["bolt", "nut"],
  "destinations": {
    "square":   "box_A",
    "triangle": "box_B",
    "hexagon":  "box_C",
    "cross":    "box_D",
    "tool":     "toolbox_main"
  }
}
```

- `action`: `"sort"` (분류/정리) | `"clear"` (특정 물건 치우기) | `"stop"` (작업 중지)
- `primary_criteria`: `"shape"` | `"color"` | `null`
- `destinations` color 기준일 때: `{"red": "box_A", "blue": "box_B", "green": "box_C", "yellow": "box_D", "tool": "toolbox_main"}`

### /vision/detected_objects
```json
{
  "topic": "/vision/detected_objects",
  "timestamp": "2026-05-02T10:00:00Z",
  "frame_id": "camera_depth_optical_frame",
  "total_count": 2,
  "objects": [
    {
      "id": "bolt_001",
      "category": "bolt",
      "color": "red",
      "shape": "hexagon",
      "confidence": 0.92,
      "bbox": {"x_min": 100, "y_min": 200, "x_max": 150, "y_max": 250, "cx": 125, "cy": 225},
      "depth_mm": 580.0,
      "coordinates": {"x": 35.0, "y": -12.0, "z": 580.0}
    }
  ]
}
```

- `coordinates`: 카메라 optical frame 기준, **mm 단위** (server.py `VISION_COORDINATE_UNIT="mm"` 기본값과 일치)
- `frame_id`: 실물=`camera_color_optical_frame`, 시뮬=`d435i_color_optical_frame`
- 단위가 다른 경우 `coordinate_unit` 필드로 표기 (`"m"`, `"cm"`, `"mm"`)

### /robot/status
```json
{
  "topic": "/robot/status",
  "timestamp": "2026-05-02T10:00:05Z",
  "state": "moving",
  "current_target_id": "bolt_001",
  "task_progress": {"current": 1, "total": 3},
  "message": "빨간색 육각 볼트 → box_C 이동 중",
  "raw_text": "모양에 따라 볼트 정리해줘"
}
```

- `state`: `"executing"` | `"moving"` | `"done"` | `"stopped"` | `"error"`

---

## task_executor — 실행 흐름

```
/system/command 수신
  │
  ├─ action == "stop" → go_home() → 종료
  │
  └─ action == "sort" / "clear"
       │
       ├─ /vision/detected_objects 대기 (최대 5초)
       │
       ├─ targets 필터링 (command.targets ∩ vision.objects)
       │
       └─ 물체별 반복:
            1. _get_destination() → shape/color 기준으로 목적지 결정
            2. cam_to_base_mm(coordinates) → robot base 좌표 변환
            3. pick(x_mm, y_mm, z_mm)
            4. place(dest_key)
            5. /robot/status 발행
       │
       └─ go_home() → "done" 발행
```

**목적지 결정 규칙:**
- `tool` 카테고리 → 항상 `destinations["tool"]` (toolbox_main)
- `primary_criteria == "shape"` → `destinations[object.shape]`
- `primary_criteria == "color"` → `destinations[object.color]`

---

## 구현 현황

| 모듈 | 상태 | 비고 |
|------|------|------|
| `robot_web/server.py` | 구현 완료 | 웨이크워드·STT·YOLO·ROS2 bridge·HTTP 서버 통합 |
| `stt/stt_runner.py` | 구현 완료 | gpt-4o-transcribe |
| `stt/command_parser.py` | 구현 완료 | GPT-4o → /system/command JSON |
| `wake_word_training/wakeup_word.py` | 구현 완료 | openWakeWord + GBClassifier |
| `integration/task_executor.py` | 구현 완료 | /system/command → pick/place → /robot/status |
| `integration/coord_transform.py` | 구현 완료 | `T_CAM_TO_BASE` 행렬 교체 필요 |
| `integration/motion.py` | 구현 완료 | DRL SDK, DESTINATIONS 좌표 티칭 필요 |
| `integration/gripper.py` | 구현 완료 | Modbus TCP, `GRIPPER_IP` 및 레지스터 확인 필요 |
| `doobe_gazebo/gz_camera_relay.py` | 구현 완료 | Gazebo 카메라 토픽 relay + depth float32→uint16 |
| `doobe_gazebo/gz_task_executor.py` | 구현 완료 | Gazebo용 task executor (DRL SDK 없이 동작) |
| `doobe_gazebo/gz_motion.py` | 구현 완료 | dsr_position_controller joint 명령 (IK 미구현) |
| `doobe_gazebo/doobe_gazebo.launch.py` | 구현 완료 | 전체 시뮬레이션 파이프라인 단일 launch |

---

## 실행 방법

### Gazebo 시뮬레이션 (bashrc alias 기준)

```bash
# 터미널 1 — Gazebo 전체 (로봇 + 오브젝트 + relay + task executor)
gazebo

# 터미널 2 — 웹 서버 + YOLO + 웨이크워드
server
# → http://localhost:8000
```

### 실물 로봇

```bash
# 터미널 1
roboton       # M0609 real bringup

# 터미널 2
realsense     # RealSense D435i

# 터미널 3
server        # 웹 서버
```

### 주요 bashrc alias

```bash
gazebo   # ros2 launch doobe_gazebo doobe_gazebo.launch.py (doobE overlay 자동 소싱)
server   # python3 ~/doobE/src/robot_web/server.py (doobE overlay 자동 소싱)
build    # colcon build --symlink-install + source
doobe    # doobE overlay source
reset    # ROS 환경 초기화
status   # 현재 PYTHONPATH / ROS_DOMAIN_ID 확인
```

### 환경 변수

```bash
OPENAI_API_KEY=sk-...              # stt/stt/.env 에 저장
ROBOT_WAKE_WORD_DEVICE=6           # C270 웹캠 마이크
ROBOT_WAKE_WORD_THRESHOLD=0.5      # 웨이크워드 감지 민감도
ROBOT_STT_RECORD_SECONDS=5         # 명령 녹음 시간(초)
ROS_DOMAIN_ID=77                   # bashrc 고정값
```

---

## TODO (실행 전 필수)

| 항목 | 파일 | 내용 |
|------|------|------|
| 캘리브레이션 행렬 입력 | `integration/coord_transform.py:5` | `T_CAM_TO_BASE = np.eye(4)` → 실제 행렬로 교체 |
| 그리퍼 IP 설정 | `integration/gripper.py:13` | `GRIPPER_IP = "192.168.1.1"` → 실제 IP로 교체 |
| 그리퍼 레지스터 확인 | `integration/gripper.py:18-20` | OnRobot RG2 매뉴얼 기준, 펌웨어에 따라 다를 수 있음 |
| 목적지 좌표 티칭 | `integration/motion.py:5-11` | `DESTINATIONS` 딕셔너리의 posx() 값을 실제 티칭 좌표로 교체 |
