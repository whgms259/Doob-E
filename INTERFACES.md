# DooB-E 시스템 인터페이스 규약 (Single Source of Truth)

이 문서는 DooB-E 노드 간 통신 규약입니다. **신규 코드 작성·통합 시 반드시 이 형식을 준수해주세요.**

- 범위: ROS2 토픽 3종(`/vision/detected_objects`, `/system/command`, `/robot/status`) + UI 측 HTTP 내부 계약 1종(`dialog`)
- 출처: `origin/sungyu:README.md` 기준 + 통합팀 `sh_integration_catch` 푸시 반영
- 예외처리(긴급정지 / safety / collision recovery)는 본 문서 범위 밖. 별도 작업으로 추가 예정.

---

## 1. 👁️ `/vision/detected_objects` — Vision Data

**발신:** Vision 노드 → **수신:** Target Selector, Web Bridge

```json
{
  "topic": "/vision/detected_objects",
  "timestamp": "2026-05-07T15:00:00Z",
  "total_count": 2,
  "objects": [
    {
      "id": "obj_001",
      "category": "bolt",
      "color": "red",
      "shape": "hexagon",
      "name": null,
      "coordinates": { "x": 125.5, "y": 340.2, "z": 15.0 }
    },
    {
      "id": "obj_002",
      "category": "tool",
      "name": "monkey",
      "color": null,
      "shape": null,
      "coordinates": { "x": 400.1, "y": 120.5, "z": 20.0 }
    }
  ]
}
```

**필드:**
- `category`: `"bolt"` | `"nut"` | `"tool"`
- `color`: `"red"` | `"yellow"` | `"green"` | `"blue"` | `null` (도구는 null)
- `shape`: `"square"` | `"triangle"` | `"hexagon"` | `"cross"` | `null` (도구는 null)
- `name`: 도구 이름 (`"hammer"` | `"driver"` | `"plier"` | `"box_end"` | `"monkey"`). 도구가 아니면 null 또는 omit
- `coordinates`: 카메라 optical frame 기준, 단위 mm
- `grasp_yaw_offset_deg` (선택, OBB만): 객체의 회전 각도. pick 시 그리퍼 yaw 보정에 사용
- `confidence`, `bbox`, `pixel`, `depth_mm` (선택): YOLO/OBB 추론 메타데이터

### 도구(tool) 전용 추가 필드 — 키포인트 모델 결과

OBB 분류가 `tool`일 때만 vision_node가 keypoint 모델(Pose) 결과를 추가:

```json
{
  "category": "tool",
  "name": "hammer",
  "coordinates": { "x": 175.2, "y": -82.7, "z": 240.1 },
  "grasp_yaw_offset_deg": 81.3,

  "keypoints": [
    { "index": 0, "pixel": {"x": 312, "y": 220}, "v": 0.95,
      "coordinates": {"x": 168.0, "y": -90.4, "z": 240.0}, "depth_mm": 240.0 },
    { "index": 1, "pixel": {"x": 358, "y": 280}, "v": 0.91, "coordinates": {...} },
    { "index": 2, "pixel": {"x": 365, "y": 295}, "v": 0.88, "coordinates": {...} },
    { "index": 3, "pixel": {"x": 372, "y": 308}, "v": 0.86, "coordinates": {...} }
  ],
  "grasp_coordinates": { "x": 178.5, "y": -85.0, "z": 240.0 },
  "grasp_pixel": { "x": 340.0, "y": 256.0 },
  "grasp_depth_mm": 240.0,

  "keypoint_direction": {
    "start_pixel": { "x": 312.0, "y": 220.0 },
    "end_pixel":   { "x": 368.0, "y": 301.0 },
    "image_orientation_deg": 84.8,
    "start_camera": { "x": 168.0, "y": -90.4, "z": 240.0 },
    "end_camera":   { "x": 188.0, "y": -75.2, "z": 240.0 }
  }
}
```

**필드 의미:**
- `keypoints[]`: Pose 모델 4점 출력. 도구별 의미는 [keypoint_utils.py docstring](vision_node/vision_node/keypoint_utils.py) 참고. `v`는 visibility/confidence (≥0.5만 유효).
- `grasp_coordinates`: keypoint 기반 grasp 지점 3D 좌표 (도구별 grip ratio 적용 — hammer 0.7, driver 0.7, monkey 0.4, box_end 0.5)
- `keypoint_direction`: handle→tip(working end) 방향 벡터.
  - `image_orientation_deg`: 이미지 평면 atan2(end-start) 각도
  - `start_camera`/`end_camera`: 카메라 frame 3D 위치
- 키포인트 매칭 실패 시 (visibility 부족·OBB↔Pose IoU 미달) 위 4개 필드(`keypoints`, `grasp_coordinates`, `grasp_pixel`, `keypoint_direction`)는 omit. 소비자는 graceful fallback (grasp 좌표 없으면 `coordinates` 사용, 방향 없으면 OBB rotation만 사용).

**소비자 사용 패턴:**
- `target_selector_node`: pass-through만. 위 필드를 `/robot/sort_task` 객체에 보존.
- `robot_motion_node`: `keypoint_direction.image_orientation_deg`을 OBB의 `grasp_yaw_offset_deg`과 비교해서 drop 시 yaw 180° flip 여부 결정 (도구 머리·꼬리 정렬). 자세한 로직은 [robot_motion_node._execute_sort_item](robot_motion_node/robot_motion_node/robot_motion_node.py).

---

## 2. 🧠 `/system/command` — LLM Command Data

**발신:** STT 노드 → **수신:** Target Selector, Web Bridge

```json
{
  "topic": "/system/command",
  "command_id": "cmd_a1b2",
  "raw_text": "노랑 사각 너트 빼고 모양에 따라 정리해줘.",
  "action": "sort",
  "primary_criteria": "shape",
  "targets": ["bolt", "nut"],
  "exclude": ["yellow_square_nut"],
  "keep": [],
  "destinations": {
    "square": "box_A",
    "triangle": "box_B",
    "hexagon": "box_C",
    "cross": "box_D",
    "tool": "toolbox_main"
  }
}
```

**필드:**
- `action`: `"sort"` (정리/통합) | `"deliver"` (도구 비치) | `"stop"` (즉시 중단). `clear`는 `sort` + `exclude`로 통합되어 폐기.
- `primary_criteria`: `"shape"` | `"color"` | `null`
- `targets`: 처리 대상 카테고리 배열. 기본 `["bolt", "nut", "tool"]`. 카테고리 통째 제외는 여기서 빼고, 색·모양 부분 제외는 `exclude`에 적음.
- `exclude`: 세밀한 제외 셀렉터 배열. 색·모양·카테고리·도구이름 키워드를 `_`로 자유 조합. 명시한 차원만 제약(나머지 any).
  - 예: `"red"` (빨강 모두) / `"red_nut"` (빨강 너트만) / `"yellow_square_nut"` (노랑 사각 너트만) / `"tool_hammer"` (망치만)
- `keep`: N개 보존 의도가 있을 때만 채움. 형식: `[{"selector": "green_bolt", "count": 2}, ...]`. 없으면 `[]`.
  - 예: "초록 볼트 2개 남기고 정리" → `keep: [{"selector": "green_bolt", "count": 2}]`
  - **`sh_integration_catch`에서 도입된 확장 필드.** 통합팀의 가장 최근 푸시 기준 정식 채택.
- `destinations`: shape/color 기준 박스 매핑. 단일 목적지나 해당 없을 때 `null`.
- `tool_names`: `action="deliver"`일 때만 채움. LLM이 사용자 작업 의도에서 추론한 도구 이름 배열 (예: `["hammer"]`, `["driver","plier"]`). 빈 배열은 deliver 의도 아님.

### Deliver action — 작업 의도 → 도구 추론

LLM(gpt-4o)이 사용자 발화에서 작업 내용을 파악, 필요한 공구를 추론. 예시:
- "내일 못질해야해" → `tool_names: ["hammer"]`
- "나사 풀 일 있어" → `tool_names: ["driver"]`
- "작업 준비해줘" → 5종 모두

비치 위치는 motion_node가 `home_posx`(기준좌표) 기반으로 동적 산출 — `(home.x + offset + i*spacing, home.y, 0)` 패턴으로 X축 일렬 정렬. 환경변수 `ROBOT_DELIVER_X_START_OFFSET_MM` / `ROBOT_DELIVER_X_SPACING_MM` / `ROBOT_DELIVER_Z_MM`로 튜닝.

---

## 3. 🤖 `/robot/status` — Robot Status Data

**발신:** Robot Action / Robot Sort 노드 → **수신:** Web Bridge

```json
{
  "topic": "/robot/status",
  "timestamp": "2026-05-07T15:00:05Z",
  "state": "moving",
  "phase": "approach_reached",
  "current_target_id": "obj_001",
  "task_progress": { "current": 1, "total": 8 },
  "message": "빨간색 육각 볼트를 box_C로 이동 중입니다.",
  "raw_text": "빨간색 육각 볼트 잡아서 C 상자에 넣어줘",
  "error": null
}
```

**필드:**

### `state` — strict 5-enum (필수)

로봇이 *물리적으로* 무엇을 하는가만 표현. 진행 단계나 에러 종류는 보조 필드 사용.

| 값 | 의미 |
|---|---|
| `idle` | 정지/대기 |
| `moving` | 이동 중 (approach·return·between objects 모두 포함) |
| `picking` | 그리퍼 닫는 중 |
| `placing` | 그리퍼 여는 중 |
| `error` | 실패 상태 (`error` 필드에 종류 명시) |

### `phase` — 자유 문자열 (선택)

`state` 안의 세부 진행. UI는 이 값을 분기 로직에 쓰지 않고 표시 용도로만 사용. 없으면 omit 또는 null.

권장 어휘 (기존 통합팀 vocabulary 흡수):
- `state=moving`일 때: `approach_planned` / `approach_path` / `approach_reached` / `picked` / `returning`
- `state=picking`일 때: `gripper_closing` / `gripper_verified`
- `state=placing`일 때: `gripper_opening`

### `task_progress` — 배치 진행 (선택)

- `current`: 현재까지 처리한 객체 수 (단일 pick은 `0` → `1`로 갱신)
- `total`: 총 처리할 객체 수
- 배치 1개 처리 완료(`sort_item_done`)는 별도 state 없이 `current` 증가로 표현

### `error` — state="error"일 때만 (선택)

```json
"error": {
  "type": "target_pose",
  "recoverable": false,
  "retry": 0
}
```

권장 `type` 값: `target_pose` / `gripper_failed` / `unreachable` / `internal`. 예외처리 작업에서 확장 예정.

### 그 외 필드

- `current_target_id`: 현재 다루는 객체 id (Vision Data와 매칭)
- `message`: UI 표시용 한 줄 텍스트
- `raw_text`: 원 사용자 발화

---

## 4. 💬 `dialog` — UI 내부 계약 (HTTP, ROS 아님)

**범위:** Web Bridge 노드 내부 APP_STATE → HTTP `GET /api/status` 응답의 `dialog` 섹션. **ROS 토픽 아님.** 다른 노드는 이 값을 알 필요 없음.

대화/플로우 상태(사용자에게 무엇을 말할지 결정하는 정보)는 로봇 동작과 분리되어 web_bridge 내부에서만 관리합니다.

```json
// GET /api/status 응답 예시
{
  "robot": { /* /robot/status 캐시 */ },
  "vision": { /* /vision/detected_objects 캐시 */ },
  "voice": { /* 음성 파이프라인 진행 */ },
  "command": { /* /system/command 캐시 */ },
  "dialog": {
    "state": "target_preview",
    "candidate": { "id": "obj_001", "category": "bolt", "color": "red", "shape": "hexagon" },
    "shortages": [],
    "message": "빨간 육각 볼트를 어떻게 해드릴까요?"
  }
}
```

### `dialog.state` — 자유 문자열, UI가 분기 로직에 사용

| 값 | UI 동작 |
|---|---|
| `idle` | 기본 상태 |
| `target_preview` | 사용자에게 의도 확인 ("어떻게 해드릴까요?") |
| `target_locked` | 대상 확정, 실행 직전 ("대상을 잡겠습니다") |
| `waiting_target` | 조건 맞는 객체 탐색 중 |
| `sort_pending_items` | 정리 명령 받았으나 슬롯 부족 → `shortages` 표시 |

### `voice` 섹션 (별개 영역)

음성 파이프라인 진행 표시. 로봇 상태와 무관.
값: `idle` / `recording` / `transcribing` / `parsing` / `command_ready` / `heard` / `error`

---

## 5. 노드 내부 계약 — `/voice/wake_word`

**범위:** 시스템 전역 SSOT 인터페이스(1·2·3)는 아니지만, `wake_word_node` ↔ `stt_node` 간 계약. 마이크 단일 인스턴스 결정에 따라 정식화.

**발신:** `wake_word_node` → **수신:** `stt_node`

```json
{
  "topic": "/voice/wake_word",
  "timestamp": "2026-05-07T15:00:00Z",
  "wake_word": "두비야",
  "audio_path": "/tmp/doobe_wake_a1b2c3.wav",
  "audio_format": {
    "sample_rate": 16000,
    "channels": 1,
    "encoding": "pcm_s16le"
  },
  "duration_sec": 5.0
}
```

**필드:**
- `wake_word`: 매칭된 wake word (`"두비"` | `"두비야"`)
- `stage`: 처리 단계 — `"listening"`(감지 직후, 녹음 시작) | `"recorded"`(녹음 완료, audio_path 포함). UI 즉시 갱신용
- `audio_path`: 5초 녹음 wav 파일 절대 경로. `stage="listening"`이면 null. **파일 소유권은 stt_node로 이양** — stt_node가 처리 후 삭제
- `audio_format`: 녹음 포맷 (현재 16kHz mono PCM 16-bit LE 고정)
- `duration_sec`: 녹음 길이 (현재 5초 고정, 추후 VAD 도입 시 가변)

**Two-stage publish (UI 직관성):**
- 감지 직후 → `stage="listening", audio_path=null` publish → web_bridge가 즉시 받아 voice pill 갱신
- 5초 녹음 후 → `stage="recorded", audio_path=...` publish → stt_node가 STT 처리

**규칙:**
- `wake_word_node`는 마이크를 **단독 점유**. 다른 노드는 마이크에 접근하지 않음.
- 녹음 실패 시 `audio_path: null` (stage="recorded"여도), stt_node는 받아도 무시.
- `stt_node`는 `audio_path is None`이면 자동 skip — listening 메시지 무해.
- `wake_word_node`는 best-effort로 1시간 이상 된 `/tmp/doobe_wake_*.wav` 파일을 정리 (cleanup hook).

---

## 5-2. 노드 내부 계약 — `/system/mic_locked` (예외처리 #10)

**범위:** wake_word 마이크 잠금 상태 전파 — 로봇 동작 중 모터 소음·외부 발화로 인한 wake word 오감지 차단.

**발신:** `web_bridge_node` → **수신:** `wake_word_node`

```json
{
  "topic": "/system/mic_locked",
  "locked": true,
  "manual": false,
  "auto": true
}
```

**필드:**
- `locked`: 합산 잠금 상태 (`manual || auto`). `wake_word_node`는 이 값만 보면 됨
- `manual`: 사용자가 UI Voice pill 클릭으로 수동 토글한 상태
- `auto`: `/robot/status.state ∈ {moving, picking, placing, error}` 진입 시 자동 잠금 — `web_bridge_node`가 `_on_robot` 콜백에서 갱신

**규칙:**
- `wake_word_node`는 wake word 감지돼도 `locked=true`면 publish skip (녹음·STT 호출 0).
- 사용자 수동 unlock 시도해도 자동 락 활성 중이면 `locked` 유지 (안전 우선).
- 새 sort/deliver 명령 진입 시 `cleared_command_id` 등 web_bridge dialog state와 별개 — 마이크 락은 robot.state 의존.

**HTTP 인터페이스:**
- `POST /api/mic` body `{"toggle": true}` 또는 `{"muted": bool}` → `manual` 토글, 응답 `{"ok": true, "mic_muted": <합산>}`.

---

## 5-3. 노드 내부 계약 — `/robot/safety` (예외처리 #A)

**범위:** vision_node가 HAND 클래스 감지 시 motion에 알림. 추후 #C(이동 중 놓침)·#E(외력감지)도 같은 토픽 위에서 확장.

**발신:** `vision_node` (#A) → **수신:** `robot_motion_node`, `web_bridge_node`

```json
{
  "topic": "/robot/safety",
  "timestamp": "2026-05-10T08:00:00Z",
  "hand_detected": true,
  "alerts": ["사람 손 감지 — 작업 일시정지"],
  "source": "vision"
}
```

**필드:**
- `hand_detected`: HAND 클래스 감지 여부. **state 전환 시점에만 publish** (매 frame X) — motion·UI 부담 ↓
- `alerts`: UI 표시용 자유 문자열 배열
- `source`: 발행 노드 식별 (`"vision"` / `"safety_monitor"` 등)

**규칙:**
- vision_node는 매 frame `hand_detected` 결과를 마지막 publish값과 비교, 변경된 경우에만 publish
- motion은 `hand_detected=true` 받으면 다음 motion step (movel) 직전에 wait flag set. **DSR API 동기 blocking이라 진정한 mid-flight cancel은 P3 (#9 가제보 후)** — 현재는 step 사이에서만 effect
- web_bridge가 구독해 UI Safety 모달 표시

---

## 5-4. 노드 내부 계약 — `/system/safety_resume`

**범위:** 사용자 UI "재개" 버튼 또는 자동 판단으로 paused 상태에서 빠져나올 때.

**발신:** `web_bridge_node` (UI 버튼) → **수신:** `robot_motion_node`

```json
{
  "topic": "/system/safety_resume",
  "timestamp": "2026-05-10T08:00:30Z",
  "source": "user"
}
```

**규칙:**
- motion이 `_wait_if_paused()` 폴링 루프에서 이 토픽 수신 시 `safety_paused=False`로 즉시 해제
- 사용자가 "손을 치웠습니다. 재개" 버튼 누르면 web_bridge가 publish
- vision의 HAND 사라짐(`hand_detected=false` /robot/safety) 자동으로는 resume **안 함** — 사용자 명시적 확인 후 재개가 안전 (HAND 사라진 게 잠깐 가려진 것일 수 있음)

---

## 6. 토픽 책임 매트릭스

노드 분리 + 통합 검증은 PM(성선규)이 일괄 진행. 인계 시점의 권장 담당은 [NODIFICATION_PLAN.md §3.1](NODIFICATION_PLAN.md)에 별도 기록.

| 노드 | 발행 | 구독 |
|---|---|---|
| `wake_word_node` | `/voice/wake_word` | `/system/mic_locked` |
| `stt_node` | `/system/command` | `/voice/wake_word` |
| `vision_node` | `/vision/detected_objects`, `/robot/safety` (HAND) | `/camera/*` (외부) |
| `target_selector_node` | `/robot/target_candidate`, `/robot/sort_task` | `/system/command`, `/vision/detected_objects`, `/robot/status` |
| `robot_motion_node` | `/robot/status` | `/robot/target_candidate`, `/robot/sort_task`, `/vision/detected_objects` (grip retry용), `/robot/safety`, `/system/safety_resume` |
| `web_bridge_node` | `/system/command` (manual injection), `/system/mic_locked`, `/system/safety_resume` | 위 모든 토픽 + `/camera/*` + HTTP `:8000` |

> `robot_motion_node`는 단일 motion 노드 — pick(들어줘) + sort(정리해줘)를 mutual-exclusion으로 처리. 한 로봇 = 한 motion 노드 원칙. 단발 pick은 `_execute_pick`(approach→close→transit lift)에서 종료, sort는 `_execute_pick`+`_deliver_to`(drop_high→drop→open) 루프로 N개 처리.

---

## 부록 A — 통합팀 기존 vocabulary 마이그레이션 매핑

`sh_integration_catch`까지 사용된 12+종 state는 본 규약의 5+phase+error+dialog로 무손실 변환됩니다.

### action_node (단일 pick)

| 기존 state | 신규 매핑 |
|---|---|
| `approach_pose_ready` | `state=moving, phase=approach_planned` |
| `moving_approach` | `state=moving, phase=approach_path` |
| `approach_reached` | `state=moving, phase=approach_reached` |
| `picking` | `state=picking` |
| `picked` | `state=idle, phase=picked` (또는 `task_progress.current=total`) |
| `target_pose_error` | `state=error, error.type=target_pose` |

### sort_node (배치 정리)

| 기존 state | 신규 매핑 |
|---|---|
| `idle` | `state=idle` |
| `moving` | `state=moving` |
| `picking` | `state=picking` |
| `placing` | `state=placing` |
| `sorting` | `state=moving, phase=sorting_loop` |
| `sort_item_ready` | `state=moving, phase=item_ready` |
| `sort_item_done` | `task_progress.current` 증가 (별도 state 없음) |
| `error` | `state=error` (필요 시 `error.type` 명시) |

### server.py 자체 STATE_DICT.robot → dialog 섹션으로 이동

| 기존 위치 | 신규 위치 |
|---|---|
| `STATE_DICT.robot.state="target_preview"` | `dialog.state="target_preview"` |
| `STATE_DICT.robot.state="target_locked"` | `dialog.state="target_locked"` |
| `STATE_DICT.robot.state="waiting_target"` | `dialog.state="waiting_target"` |
| `STATE_DICT.robot.state="sort_pending_items"` | `dialog.state="sort_pending_items"` |
| `STATE_DICT.robot.state="sort_requested"` | `dialog.state="sort_requested"` (또는 task_progress 시작 시점 표시로 충분) |
| `STATE_DICT.robot.state="detected"` | dialog 또는 voice 섹션으로 흡수 |

---

## 부록 B — 변경 이력

- **2026-05-07** — sh_integration_node 분할 작업 진입. INTERFACES.md를 별도 파일로 분리.
  - Interface 1: 변경 없음 (sungyu README 기준 그대로).
  - Interface 2: `keep` 필드 정식 추가 (`sh_integration_catch` `command_parser.py` 반영).
  - Interface 3: strict 5-enum + `phase`(자유) + `error`(구조체) + `dialog` 분리. 12+종 vocabulary는 부록 A 매핑으로 보존.
