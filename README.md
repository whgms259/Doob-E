# Doob-E
Doosan Robotics Clean up Robot Doobby aka Doob-E lol

# stt(Package)
이 부분만 보시면 됩니다.

---

# 통합 모듈 사용법 (Vision + Pick & Place)

> 작성: sungyu — Vision/CV와 Manage2 모션을 잇는 두 개 모듈을 추가했습니다.

작업대 위 너트를 카메라로 인식하고 → 종류별(색×모양) 정해진 슬롯으로 분류·정리하는 파이프라인입니다.

## 1. 모듈 구성

| 위치 | 파일 | 역할 |
|---|---|---|
| `vision_duck/vision_duck/vision_module.py` | **Module 1 (Vision)** | YOLO로 카메라 프레임에서 너트 감지 → Interface 1 형식 JSON dict 출력 (모터 동작 없음) |
| `manage2/manage2/pick_place_module.py` | **Module 2 (Pick & Place)** | Module 1 출력 + LLM 명령 dict를 받아 너트를 Firebase prosess1에 티칭된 정확한 슬롯으로 분류 |

데이터 흐름:
```
카메라 → Module 1 (vision_module) → vision_data JSON ─┐
                                                       ├─→ Module 2 (pick_place_module) → 로봇 동작
LLM/STT  → command_parser           → command JSON   ──┘
```

## 2. 사전 조건 (둘 다 공통)

```bash
# ROS2 humble + Doosan 워크스페이스 소싱 (보통 ~/.bashrc에 등록되어 있음)
source /opt/ros/humble/setup.bash
source ~/cobot_ws/install/setup.bash

# 로봇 bringup (실기 또는 가상)
roboton    # 실기 192.168.1.100:12345
# virtualon  # 가상 127.0.0.1:12345
```

| 모듈 | 추가 필요 사항 |
|---|---|
| Module 1 | RealSense 카메라 노드 실행 (`/camera/camera/color/image_raw` 등 토픽 publish), `vision_duck/Calibration_Tutorial/T_gripper2camera.npy`, `dobby5/train_*/weights/best.pt` |
| Module 2 | RG2 그리퍼(`192.168.1.1:502`) 도달 가능, `manage2/manage2/config/serviceAccountKey.json` (Firebase 키 — `.gitignore`로 제외, 로컬 직접 배치) |

## 3. Module 1 — Vision

### 모드 A. 단발 감지 + JSON 출력
```bash
python3 src/vision_duck/vision_duck/vision_module.py
```
1회 캡처·추론 후 Interface 1 형식 JSON을 stdout에 출력하고 종료. Module 2에 넘길 때 사용.

출력 예시:
```json
{
  "topic": "/vision/detected_objects",
  "timestamp": "2026-05-04T05:15:27Z",
  "total_count": 6,
  "objects": [
    {"id": "obj_001", "category": "nut", "color": "blue", "shape": "square",
     "coordinates": {"x": 359.62, "y": 99.31, "z": 256.56}},
    ...
  ]
}
```

### 모드 B. 라이브 모니터링 (디버깅·시야 확인용)
```bash
python3 src/vision_duck/vision_duck/vision_module.py monitor
```
OpenCV 창에 카메라 프레임 + YOLO 박스 실시간 표시. **'q'** 키로 종료.
- 🟢 초록 박스: 출력 대상 너트
- ⚪ 회색 박스: 비대상(HAND 등)

## 4. Module 2 — Pick & Place

```bash
python3 src/manage2/manage2/pick_place_module.py
```
파일 안 `if __name__ == "__main__":` 의 `dummy_vision`/`dummy_command`를 사용해 실 로봇 동작.

**매핑 규칙**:
- 너트/볼트: `(color, shape, category)` → `"빨강_사각_너트"` 같은 한국어 라벨 → Firebase `prosess1`의 정확 슬롯 좌표 직접 조회
- 도구: LLM command의 `destinations["tool"]` 라벨 사용
- LLM의 `primary_criteria` / `destinations.square/triangle/hexagon/cross`는 **너트·볼트엔 사용 안 함** (16종 개별 슬롯 매칭이라 4박스 추상화로 표현 불가)

**Firebase 키 매칭** (han이 prosess1에 32 step 티칭):
- step0~15: 16종 너트 (4색 × 4모양)
- step16~31: 16종 볼트

Firebase 조회 실패 대비 [pick_place_module.py:74-107](manage2/manage2/pick_place_module.py#L74-L107)에 32 step 좌표 스냅샷이 주석으로 박혀있음. 활성화하려면 주석 해제 후 `load_bin_positions_from_firebase`의 except 블록에서 리턴.

## 5. ⚠ 현재 한계 (수동 작업 필요)

> 두 모듈은 **자동 연결되어 있지 않음**. 통합팀이 ROS2 publisher/subscriber 또는 다른 IPC로 연결 예정.

**현재는 다음과 같이 수동 운용**:

1. Module 1 실행 → JSON 출력
2. 출력된 JSON을 **복사**
3. [pick_place_module.py:249](manage2/manage2/pick_place_module.py#L249) `dummy_vision = {...}` 자리에 **붙여넣기**
   - JSON에 `null`이 있을 수 있으니 안전한 방법: `dummy_vision = json.loads("""<JSON>""")`
4. 필요시 [pick_place_module.py:260](manage2/manage2/pick_place_module.py#L260) `dummy_command`도 수정
5. Module 2 실행

**다른 미해결 항목**:
- LLM `command_parser` 출력을 `dummy_command`로 자동 주입 — 미구현 (현재 dummy 하드코딩)
- ROS2 노드화 (vision은 publisher, pick_place는 subscriber) — 통합팀 작업
- 도구(tool) 카테고리 — YOLO 모델이 너트만 학습됨, 볼트·도구는 모델 확장 필요

## 6. 안전 권장사항

첫 실행 시:
- [pick_place_module.py:44](manage2/manage2/pick_place_module.py#L44) `VELOCITY = 80, ACC = 120` → **`30, 30`으로 낮춰** 모션 보면서 시작
- `dummy_vision.objects`에 객체 1~2개만 남겨 픽업 흐름 먼저 확인
- 그리퍼 도달 확인: `nc -zv 192.168.1.1 502` (실패 시 `gripper_modbus`가 no-op 모드로 떨어져 빈 손으로 픽 시도)
- 픽 z 하강 (-20mm) 시 작업대 충돌 가능 — 비상정지 준비
- 픽업 좌표 영역(작업대)과 드롭 좌표 영역(분류 슬롯) 사이 경로에 사람·장애물 없는지 확인

## 7. 빠른 트러블슈팅

| 증상 | 원인/해결 |
|---|---|
| `ModuleNotFoundError: rclpy` | ROS2 미소싱 → `source /opt/ros/humble/setup.bash` |
| `ModuleNotFoundError: DR_init` / `DSR_ROBOT2` | Doosan 워크스페이스 미소싱 → `source ~/cobot_ws/install/setup.bash` |
| Vision: `카메라 intrinsics 수신 대기...` 에서 멈춤 | RealSense 카메라 노드 미실행 → `realsense2_camera` 런치 필요 |
| Pick & Place: `Firebase 로드 실패` | `manage2/manage2/config/serviceAccountKey.json` 미배치 → 로컬에 직접 두거나 주석 fallback 활성화 |
| 노란줄 `from realsense import / from onrobot import` (IDE 경고) | Pylance가 런타임 sys.path를 못 따라가서. 동작엔 영향 없음 |
| `from realsense import ImgNode` 실행 실패 | 다른 워크스페이스 import 충돌 가능 — 셸 새로 띄워서 doobE만 소싱 |
