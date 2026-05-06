# DooB-E — Industrial Cleanup Robot

두산로보틱스 M0609 + OnRobot RG2 그리퍼 + RealSense D435i 기반 산업 현장 정리정돈 자율 로봇.  
음성 명령("두비야")으로 볼트·너트 분류, FOD 제거, 공구 정리를 수행합니다.

---

## 브랜치 구조

| 브랜치 | 내용 |
|--------|------|
| `yun` | 메인 통합 브랜치 (robot_web + doobe_gazebo) |
| `gazebo` (cobot_ws) | Gazebo 시뮬레이션용 두산 로봇 패키지 수정본 |

---

## 환경 설정

### 워크스페이스 구조

```
~/cobot_ws/   ← 두산 로봇 ROS2 패키지 (dsr_gazebo2, dsr_description2 등)
~/doobE/      ← DooB-E 워크스페이스 (colcon 빌드 위치)
  src/        ← git 저장소 루트
    robot_web/
    doobe_gazebo/
    integration/
    stt/
    wake_word_training/
```

### .bashrc alias (설정 완료 기준)

```bash
# 워크스페이스
doobe       # doobE overlay source
reset       # ROS 환경 초기화
build       # doobE 빌드 + source
status      # 현재 ROS 환경 확인
sb          # cobot_ws 재소싱

# DooB-E 실행
gazebo      # Gazebo 시뮬레이션 전체 실행
server      # robot_web 웹 서버 실행
spawn       # 볼트/너트 오브젝트 단독 스폰

# 실물 로봇
roboton     # M0609 real mode bringup
realsense   # RealSense 드라이버 실행
```

---

## 실행 방법

### Gazebo 시뮬레이션 모드

```bash
# 터미널 1 — Gazebo 전체 (로봇 + 오브젝트 + camera relay + task executor)
gazebo

# 터미널 2 — 웹 서버 + YOLO + 웨이크워드 (Gazebo 완전히 뜬 후)
server

# 브라우저
http://127.0.0.1:8000
```

`gazebo` 명령 하나로 아래가 모두 실행됩니다:
- Ignition Gazebo + M0609(RG2) + doobe.sdf world
- 볼트/너트 오브젝트 스폰 (3초 후 자동)
- Gazebo 카메라 토픽 → robot_web 기대 토픽 변환 (gz_camera_relay)
- task executor — `/system/command` 수신 → pick/place → `/robot/status` 발행

### 실물 로봇 모드

```bash
# 터미널 1 — 로봇 bringup
roboton

# 터미널 2 — RealSense
realsense

# 터미널 3 — 웹 서버
server
```

---

## YOLO 모델 파일

`robot_web/best.pt` 가 있으면 자동으로 우선 사용합니다.

```bash
cp /경로/best.pt ~/doobE/src/robot_web/best.pt
```

없으면 `~/.config/Ultralytics/yoloe-26l-seg.pt` 로 폴백합니다.  
모델 파일은 `.gitignore` 에 포함되어 있어 GitHub에 올라가지 않습니다.

라벨 스키마 (`best.pt` 기준 `sungyu_nut`):

```
R_T_N  →  red triangle nut
B_H_N  →  blue hexagon nut
Y_R_N  →  yellow square nut
HAND   →  무시
```

---

## 환경 변수

### robot_web/server.py

| 변수 | 기본값 | 설명 |
|------|--------|------|
| `OPENAI_API_KEY` | — | STT + GPT-4o 공용 (필수) |
| `ROBOT_WAKE_WORD_DEVICE` | `6` | 마이크 device index (C270 웹캠) |
| `ROBOT_WAKE_WORD_THRESHOLD` | `0.5` | 웨이크워드 감지 민감도 |
| `ROBOT_STT_RECORD_SECONDS` | `5` | 명령 녹음 시간(초) |
| `ROBOT_YOLO_MODEL` | `robot_web/best.pt` | YOLO 모델 경로 |
| `ROBOT_YOLO_ENABLED` | `1` | YOLO 활성화 여부 |
| `ROBOT_COLOR_TOPIC` | `/camera/camera/color/image_raw` | 컬러 이미지 토픽 |
| `ROBOT_DEPTH_TOPIC` | `/camera/camera/aligned_depth_to_color/image_raw` | depth 토픽 |

API 키는 `stt/stt/.env` 에 저장합니다:

```bash
echo "OPENAI_API_KEY=sk-..." > ~/doobE/src/stt/stt/.env
```

---

## ROS2 토픽 인터페이스

| 토픽 | 타입 | 발행 | 구독 |
|------|------|------|------|
| `/system/command` | `std_msgs/String` | server.py | task_executor |
| `/vision/detected_objects` | `std_msgs/String` | server.py (YOLO) | task_executor |
| `/robot/status` | `std_msgs/String` | task_executor | server.py |
| `/voice/wake_word` | `std_msgs/String` | server.py | — |
| `/robot/target_candidate` | `std_msgs/String` | server.py | — |

Gazebo 시뮬레이션에서 카메라 토픽 흐름:

```
/d435i/color/image_raw       (Gazebo)
/d435i/depth/image_raw       (Gazebo, float32 m)
/d435i/color/camera_info     (Gazebo)
        ↓ gz_camera_relay
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw  (uint16 mm 변환)
/camera/camera/color/camera_info
        ↓ server.py (YOLO + depth)
/vision/detected_objects
```

---

## 음성 명령 예시

```
두비야 → 볼트 색깔별로 정리해줘
두비야 → 모양에 따라 너트 분류해줘
두비야 → 공구 공구통에 넣어줘
두비야 → 멈춰
```

---

## 주의사항

- `.env`, `*.pt`, `*.pkl` 파일은 GitHub에 올라가지 않습니다.
- `T_CAM_TO_BASE` 캘리브레이션 행렬은 실물 테스트 전 반드시 교체해야 합니다 (`integration/coord_transform.py`).
- Gazebo 시뮬레이션의 로봇 동작은 사전 정의 joint 배열 기반으로 정확한 Cartesian 이동이 아닙니다.
- `ROS_DOMAIN_ID=77` 이 `.bashrc`에 고정되어 있습니다. 팀 환경에 맞게 조정하세요.
