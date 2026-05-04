# Doob-E
Doosan Robotics Clean up Robot Doobby aka Doob-E lol

---

# 📡 시스템 인터페이스 규약 (Single Source of Truth)

파트 간 데이터 교환은 아래 3개 JSON 인터페이스로만 이뤄집니다. **신규 코드를 작성하거나 통합할 땐 반드시 이 형식을 준수해주세요.**

## 1. 👁️ 비전 데이터 (Vision Data)

**발신:** Vision 파트 (YOLO) → **수신:** LLM, Web 파트
카메라가 실시간으로 인식한 물체의 속성과 3D 좌표를 전달합니다.

```json
{
  "topic": "/vision/detected_objects",
  "timestamp": "2026-04-30T15:00:00Z",
  "total_count": 2,
  "objects": [
    {
      "id": "obj_001",
      "category": "bolt",       // 분류: bolt, nut, tool
      "color": "red",           // 색상: red, yellow, green, blue
      "shape": "hexagon",       // 모양: square, triangle, hexagon, cross
      "coordinates": {
        "x": 125.5,
        "y": 340.2,
        "z": 15.0
      }
    },
    {
      "id": "obj_002",
      "category": "tool",
      "name": "wrench",         // 도구 이름 (도구일 경우에만 사용)
      "color": null,            // 도구는 색상/모양 기준 분류가 아니므로 null
      "shape": null,
      "coordinates": {
        "x": 400.1,
        "y": 120.5,
        "z": 20.0
      }
    }
  ]
}
```

## 2. 🧠 명령 데이터 (LLM Command Data)

**발신:** LLM 파트 (선규 PM) → **수신:** Robot 파트, Web 파트
사용자의 자연어 명령을 로봇이 이해할 수 있는 행동 지침으로 파싱하여 전달합니다.

```json
{
  "topic": "/system/command",
  "command_id": "cmd_1001",
  "raw_text": "노랑 사각 너트와 공구 빼고 모양에 따라 정리해줘.",
  "action": "sort",                 // 동작: sort(정리 통합), stop(즉시 중단)
  "primary_criteria": "shape",      // 정렬 기준: shape, color (없으면 null)
  "targets": ["bolt", "nut"],       // 처리 대상 카테고리
  "exclude": [                      // sort 대상에서 제외할 라벨. 색·모양·카테고리 키워드를
                                    // "_"로 자유 조합. 명시한 차원만 제약(나머지 any).
    "yellow_square_nut",            //   풀 조합: 노랑 사각 너트만
    "red"                           //   단일 키워드: 빨강 모두 (모양·종류 무관)
                                    //   2차원 조합: "red_nut", "yellow_square" 등
                                    //   카테고리: "nut", "bolt", "tool"
                                    //   특정 도구: "tool_wrench"
  ],
  "destinations": {                 // 로봇 파트에서 미리 티칭해둔 목적지 Zone 맵핑
    "square": "box_A",
    "triangle": "box_B",
    "hexagon": "box_C",
    "cross": "box_D",
    "tool": "toolbox_main"
  }
}
```

> **action 통합 노트**: 초안의 `clear`(특정 물건 치우기)는 `sort` + `exclude`로 통합되었습니다.
> "노랑 사각 너트 빼고 정리해줘" = `action: "sort"` + `exclude: ["yellow_square_nut"]`.
> `stop`은 즉시 중단 인터럽트로 별도 유지.

## 3. 🤖 로봇 상태 데이터 (Robot Status Data)

**발신:** Robot 파트 (ROS2) → **수신:** Web 파트
로봇팔의 현재 동작 상태와 진행률을 웹 UI(대시보드)에 실시간으로 렌더링하기 위해 전달합니다.

```json
{
  "topic": "/robot/status",
  "timestamp": "2026-04-30T15:00:05Z",
  "state": "moving",              // 상태: idle, moving, picking, placing, error
  "current_target_id": "obj_001", // 현재 제어 중인 물체의 ID (Vision Data와 매칭)
  "task_progress": {
    "current": 1,                 // 현재 처리 중인 물체 순번
    "total": 8                    // 총 처리해야 할 물체 수
  },
  "message": "빨간색 육각 볼트를 box_C로 이동 중입니다.", // 프론트엔드 출력용 텍스트
  "raw_text": "빨간색 육각 볼트 잡아서 C 상자에 넣어줘"   // 사용자가 입력한 음성/텍스트 원문 (예시)
}
```

---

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
| `manage2/manage2/pick_place_module.py` | **Module 2 (Pick & Place)** | Module 1 출력 + LLM 명령 dict를 받아 너트/볼트/도구를 Firebase prosess1의 영문 코드 슬롯(`R_R_N`/`R_Z_B`/`H` 등)으로 분류 |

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

**매핑 규칙** — Vision의 영문 풀네임 → Firebase 영문 코드:
- **너트**: `(color, shape, 'nut')` → `<C>_<S>_N` (예: `red+square+nut → R_R_N`, `blue+hexagon+nut → B_H_N`)
- **볼트**: `(color, _, 'bolt')` → `<C>_Z_B` (모양 무관, Z 고정. 예: `red+bolt → R_Z_B`)
- **도구**: `obj.name` → 단일 문자 (`hammer→H`, `box_end→B`, `monkey→M`, `plier→P`, `driver→D`)
  - LLM `destinations["tool"]`은 거치지 않음 — 도구마다 자기 슬롯이 정해져 있음
- LLM의 `primary_criteria` / `destinations.square/triangle/hexagon/cross/red/blue/...`는 사용 안 함 (개별 슬롯 매핑이라 4박스 추상화로 표현 불가)

**Firebase 키 매칭** (현재 활성 17 슬롯):

| 영역 | 슬롯 | 의미 |
|---|---|---|
| **정리통** (3색 × 4) | `R_Z_B` `R_R_N` `R_H_N` `R_C_N` `B_Z_B` `B_R_N` `B_H_N` `B_C_N` `G_Z_B` `G_R_N` `G_H_N` `G_C_N` | 색별로 1열 볼트 + 2~4열 사각/육각/십자 너트 |
| **도구** | `H` `B` `M` `P` `D` | Hammer / Box-end wrench / Monkey wrench / Plier / Driver |

> ⚠ **데이터 한계**: 노랑(Y) 너트·볼트, 삼각(T) 너트는 Firebase 슬롯 부재. 만약 Vision이 감지하면 `매칭 슬롯 없음` 스킵됨. step12~31 (1-indexed 13~32)은 공석(`item="_"`)으로 유지 — 좌표는 남아있지만 라벨이 비어 매핑 안 됨.

Firebase 조회 실패 대비 [pick_place_module.py:128-148](manage2/manage2/pick_place_module.py#L128-L148)에 17 슬롯 스냅샷이 주석으로 박혀있음. 활성화하려면 주석 해제 후 `load_bin_positions_from_firebase`의 except 블록에서 리턴.

### Interface 3 (Robot Status) emit

작업 진행 중 매 단계 전이 시점에 [Interface 3 spec](#3--로봇-상태-데이터-robot-status-data) 형식 dict를 발행합니다. **`StatusEmitter` 클래스**가 담당.

**emit 시점** (객체 1개당 5회 + idle/error 단발):

| 시점 | state | 예시 message |
|---|---|---|
| sort 시작 (원점 이동 전) | `moving` | "원점으로 이동 (작업 시작)" |
| 객체 픽업 위치 도착 전 | `moving` | "blue_square_nut 픽업 위치로 이동" |
| 그리퍼 닫기 직전 | `picking` | "blue_square_nut 집는 중" |
| 들고 드롭 위치 이동 직전 | `moving` | "blue_square_nut 드롭 위치로 이동" |
| 그리퍼 열기 직전 | `placing` | "blue_square_nut 슬롯에 놓는 중" |
| 원점 복귀 직전 | `moving` | "원점으로 복귀" |
| 모든 객체 처리 완료 | `idle` | "모든 작업 완료" |
| 매칭 슬롯 없는 객체 | `error` | "X 매칭 슬롯 없음 — 스킵" |
| stop 명령 | `idle` | "stop — 즉시 중단 신호" |
| 미지원 action | `error` | "미지원 action='...'" |

**채널** — `StatusEmitter(channel=...)`:
- `"stdout"` (기본): 한 줄 JSON으로 print. 현재 테스트용. UI 통합팀이 `python3 ... | tee status.log`로 line-by-line 파싱 시뮬 가능
- `callable(dict)`: 통합팀이 ROS2 publisher 등 임의 채널 주입. dict 그대로 전달됨

**ROS2 통합 시점에 통합팀이 할 일** (Module 2 본체 변경 0):
```python
pub = node.create_publisher(String, "/robot/status", 10)
emitter = StatusEmitter(channel=lambda d: pub.publish(
    String(data=json.dumps(d, ensure_ascii=False))
))
executor = PickPlaceExecutor(status_emitter=emitter)
```

UI 측 매핑 가이드:

| UI 컴포넌트 | dict 필드 | 갱신 방식 |
|---|---|---|
| 상태 인디케이터 | `state` | idle=회색, moving=파랑, picking=주황, placing=초록, error=빨강 |
| 현재 작업 텍스트 | `message` | 그대로 표시 |
| 진행률 바 | `task_progress.current` / `.total` | percent = current/total × 100 |
| 현재 처리 객체 | `current_target_id` | Vision Data의 같은 id 매칭해 강조 |
| 사용자 발화 표시 | `raw_text` | 작업 시작 시 한 번 표시 |
| 마지막 갱신 시각 | `timestamp` | UTC ISO 8601 |

## 5. ⚠ 현재 한계 (수동 작업 필요)

> 두 모듈은 **자동 연결되어 있지 않음**. 통합팀이 ROS2 publisher/subscriber 또는 다른 IPC로 연결 예정.
> **인터페이스 1·2 규약만 유지된다면**, 통합팀이 STT/LLM 구현체를 어떤 파일로 바꿔도 pick_place_module은 그대로 동작합니다 (입력 dict의 schema에만 의존).

### 5-1. 수동 운용 절차

1. Module 1 실행 → JSON 출력
2. 출력 JSON을 **복사**
3. [pick_place_module.py:437](manage2/manage2/pick_place_module.py#L437) `dummy_vision = json.loads(r"""...""")` 의 삼중따옴표 사이에 **JSON 통째로 붙여넣기**
   - 이미 `json.loads(r"""...""")` 패턴이라 `null`/`true`/`false` 자동 변환됨
4. [pick_place_module.py:524](manage2/manage2/pick_place_module.py#L524) `dummy_command = json.loads(r"""...""")` 도 동일하게 교체
5. Module 2 실행

### 5-2. `dummy_command` 채우는 두 방법

**(A) 직접 편집** — 가장 빠름
- `dummy_command`의 필드를 원하는 값으로 직접 수정

**(B) command_parser로 자동 생성** — 실제 STT/LLM 흐름 테스트
1. [command_parser.py:65](stt/stt/command_parser.py#L65)의 `dummy_stt`에 사용자 발화 입력
   ```python
   dummy_stt = "노란 사각 너트는 빼고 너트랑 볼트 정리해줘"
   ```
2. `python3 src/stt/stt/command_parser.py` 실행 → JSON 출력
3. 출력 JSON을 `dummy_command` 자리에 복붙

### 5-3. 빠른 테스트 시나리오

| 테스트하고 싶은 것 | dummy_command 핵심 필드 |
|---|---|
| 모든 너트 정리 | `action="sort"`, `targets=["nut"]`, `exclude=[]` |
| 빨강 사각 너트만 빼고 정리 | `action="sort"`, `targets=["nut"]`, `exclude=["red_square_nut"]` |
| 너트 + 볼트, 도구는 빼고 | `action="sort"`, `targets=["nut","bolt","tool"]`, `exclude=["tool"]` |
| 빨강 모두 빼고 정리 (색 단위 일괄 제외) | `targets=["nut"]`, `exclude=["red"]` ← 단일 키워드로 충분 |
| 빨강 너트만 빼고 (볼트는 정리) | `targets=["nut","bolt"]`, `exclude=["red_nut"]` |
| 사각 모두 빼고 (너트·볼트 무관) | `exclude=["square"]` |
| 즉시 중단 | `action="stop"` (다른 필드 무관) |
| 미지원 액션 경고 확인 | `action="prepare"` |

> ⚠ 현재 Firebase 슬롯 기준 **노랑(Y)·삼각(T)** 너트는 자리가 없어 감지되더라도 매칭 실패 → 스킵. 정상 분류 가능한 조합: 빨강/파랑/초록 × 사각/육각/십자(너트) + 색별 볼트 1슬롯.

> 참고: `exclude` entry는 색·모양·카테고리 키워드의 자유 조합이라 와일드카드 없이도 1줄로 표현 가능 (예: `["red"]`로 빨강 전부). 자세한 규칙은 위 Interface 2 spec 또는 [stt/README.md](stt/README.md) 참조.

### 5-4. 다른 미해결 항목

- LLM `command_parser` 출력을 `dummy_command`로 자동 주입 — 미구현 (현재 dummy 하드코딩)
- ROS2 노드화 (vision은 publisher, pick_place는 subscriber) — 통합팀 작업
- 도구·볼트 감지 — YOLO 모델(dobby5)이 너트 16종 + HAND만 학습됨. 볼트·도구는 모델 확장 필요. Module 2 매핑(`R_Z_B`/`H`/`B`/`M`/`P`/`D`)은 이미 준비돼있어 모델만 확장하면 즉시 동작
- 노랑(Y)·삼각(T) 슬롯 — 정리통이 12개로 축소되어 자리가 없음. han에게 추가 티칭 요청하거나 vision 출력에서 해당 조합이 안 나오게 모델 라벨 정리 필요
- 모션 중간 stop / 인터럽트 — Interface 3 emit은 도입됐으나, emit 사이에 들어온 stop을 가로채는 인터럽트 채널 별도 필요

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

---

# 🗺️ 향후 예정사항 (Roadmap)

| # | 항목 | 단계 | 비고 |
|---|---|---|---|
| 1 | ~~**Robot Status (Interface 3) emit**~~ ✅ **완료** — Module 2가 5단계 state 전이마다 `/robot/status` 형식 dict 발행. `StatusEmitter`로 채널 추상화 (현재 stdout, ROS2 publisher 주입 가능) | 완료 | 자세한 내용: 위 "Module 2 — Pick & Place" §Interface 3 emit |
| 1-1 | **에러 처리** — try/except 래핑으로 예외 시 ORIGIN 안전 복귀 + state="error" emit | 추후 작업 | 현재는 raw exception 그대로 전파 (디버깅 우선) |
| 1-2 | **모션 중간 stop 인터럽트** — emit 사이에 들어온 stop 신호를 가로채는 별도 채널 필요 | 추후 작업 | Interface 3 spec 확장 또는 별도 토픽 |
| 2 | **Stage 3: 작업 레시피 기반 세팅** (`action: "prepare"` 신규) — "내일 A 작업 있어, 미리 세팅해줘" 같은 명령 처리 | Stage 3 | `recipe_id` 또는 `required_items` 필드 도입. 작업별 도구·자재 DB 또는 LLM 추론 필요. 사용자에게 "X가 N개 더 필요해요" 누락 보고 포함 |
| 3 | **YOLO 모델 확장** — 현재 dobby5는 너트 16종 + HAND. 볼트 16종, 공구(wrench 등) 학습 데이터 추가 후 재학습 필요 | duck팀 영역 | Vision Module 자체는 스키마(`category`/`name`/null) 이미 지원 |
| 4 | **ROS2 노드화 + 자동 연결** — vision_module은 publisher, pick_place_module은 subscriber로 변환. dummy 복붙 워크플로우 종결 | 통합팀 영역 | 토픽 이름은 인터페이스 규약대로 고정 |
| 5 | **`primary_criteria` 활용** — 현재는 16슬롯 매핑이라 무시. 추후 박스 4개 추상 layout 도입 시 활성화 | 박스 레이아웃 변경 시 |
