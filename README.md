# DooB-E — 정비소 도우미 로봇 시스템

Doob-E는 두산로보틱스 M0609 + RealSense + YOLO + wake word + STT/LLM + TTS + ROS2를 연결한 정비소 도우미 로봇 시스템입니다.

핵심 기능:

- 웹 UI (포트 8000): RealSense 실시간 화면, YOLO 감지 결과, 명령·로봇 상태 모니터
- "두비야" wake word → 5초 녹음 → STT → LLM command JSON
- YOLO 감지 결과와 command 매칭 → 단일 pick("들어줘"/"잡아줘") 또는 배치 정리("정리해줘") 분기
- Doosan M0609 모터 제어 (Firebase 정리통 좌표 사용)
- TTS 응답 + 화면 자막

---

## 1. 시스템 구조 — 6개 ROS2 노드 + 1개 통합 launch

```
wake_word_node      마이크 단독 점유, 5초 녹음 → /voice/wake_word
stt_node            /voice/wake_word → STT(gpt-4o-transcribe) → LLM(gpt-4o) → /system/command
vision_node         RealSense + YOLO → /vision/detected_objects
target_selector_node  /system/command + /vision/* 매칭 → /robot/target_candidate or /robot/sort_task
web_bridge_node     모든 토픽 sub + HTTP UI :8000
robot_motion_node   /robot/target_candidate + /robot/sort_task → DSR M0609 모션 → /robot/status
```

자세한 노드 책임 / 토픽 스키마 / 상태 어휘는 [INTERFACES.md](INTERFACES.md) (Single Source of Truth) 참고. 노드화 작업 계획은 [NODIFICATION_PLAN.md](NODIFICATION_PLAN.md), Stage별 검증 절차는 [doobe_bringup/RUNBOOK.md](doobe_bringup/RUNBOOK.md).

---

## 2. 클론 후 셋업 (gitignored 파일 직접 배치)

보안·용량 사유로 git에 안 올라가는 파일 4개를 본인 머신에 직접 배치해야 합니다. 절차는 워크스페이스 루트의 [`클론_후_배치파일.md`](../클론_후_배치파일.md) 참고:

| # | 파일 | 위치 | 출처 |
|---|---|---|---|
| 1 | OpenAI API 키 (`.env`) | `src/stt_node/stt_node/.env` | 팀 슬랙·노션 |
| 2 | YOLO **OBB** 모델 (`obb_best.pt`, ~53MB) | `src/vision_node/vision_node/models/obb_best.pt` | 팀 드라이브 (vision팀, 18-class — HAND 포함) |
| 3 | YOLO **Pose** 모델 (`pose_best.pt`, ~53MB) | `src/vision_node/vision_node/models/pose_best.pt` | 팀 드라이브 (vision팀, 도구 5종 keypoint) |
| 4 | wake word 분류기 (`doobE.pkl`) | `src/wake_word_node/wake_word_node/models/doobE.pkl` | 팀 드라이브 |
| 5 | Firebase 서비스 키 | `src/robot_motion_node/robot_motion_node/serviceAccountKey.json` | 팀 슬랙·노션 (`bingsu-robot-8ee64`) |

> vision_node는 **두 모델을 동시에 로드**합니다 — OBB는 객체 분류·bbox·orientation, Pose는 도구 keypoint(머리·꼬리). 자세한 절차는 [클론_후_배치파일.md](../클론_후_배치파일.md).

---

## 3. 빌드 + 환경 셋업

```bash
cd ~/doobE
colcon build --symlink-install
source install/setup.bash      # bashrc에 자동소싱 등록돼 있으면 새 셸 열기
```

bashrc에 다음이 있으면 새 셸 자동 활성:
```bash
source /opt/ros/humble/setup.bash
source ~/cobot_ws/install/setup.bash      # roboton bringup
source ~/doobE/install/setup.bash         # 본 워크스페이스
```

---

## 4. 실행 — 3개 터미널

### 터미널 1 — Doosan M0609 bringup
```bash
roboton           # 실기 (192.168.1.100:12345)
# 또는: virtualon  # 가상 (127.0.0.1:12345)
```

### 터미널 2 — RealSense
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

### 터미널 3 — DooB-E 6 노드 통합 launch

기본 (DRY_RUN, 모터 안 움직임 — 첫 셋업·골든패스 검증용):
```bash
ros2 launch doobe_bringup all.launch.py
```

실모션 (pick + sort 모두 실행):
```bash
ros2 launch doobe_bringup all.launch.py \
  dry_run:=false execute_pick:=true execute_sort:=true
```

브라우저 접속: `http://localhost:8000` (다른 PC: `http://서버_IP:8000`)

머신마다 마이크 인덱스가 다른 경우:
```bash
export ROBOT_WAKE_WORD_DEVICE=10   # python3 -m sounddevice로 인덱스 확인 후
```

---

## 5. 음성 명령 시나리오

```text
두비야
작업대 정리해줘                    → 모든 객체를 카테고리별 정리통으로
빨간 볼트 정리해줘                 → targets=["red_bolt"] (selector-based)
초록 너트 정리해줘                 → targets=["green_nut"]
빨간 볼트 빼고 정리해줘            → exclude=["red_bolt"]
초록 볼트 2개 남기고 정리해줘      → keep=[{selector:"green_bolt",count:2}]
망치만 정리해줘                    → targets=["tool_hammer"]
빨간 볼트 잡아줘                   → 단발 pick: 1개 들고 home 복귀

# deliver (공구 비치) — 작업 의도에서 도구 추론
내일 못질해야해                    → action=deliver, tool_names=["hammer"]
나사 풀어야 해서 드라이버 비치해줘  → action=deliver, tool_names=["driver"]
작업할 거 준비해줘                 → action=deliver, tool_names=[5종 모두]

정지 / 스톱                        → 즉시 중단 (idle/pending 상태에서 home 복귀)
```

UI 컨트롤:
- 헤더 ⏹ STOP 버튼: 음성 "두비야 멈춰"와 동등
- 헤더 Voice pill 클릭: 마이크 락 수동 토글 (로봇 동작 중에는 자동 락)
- 좌상단 ☰ 햄버거: 컨트롤 패널 펼침/닫음

---

## 6. 동작 튜닝 — 환경변수

env로 prefix해서 launch 시 동적 조정 가능. 적정값 발견 시 [`robot_motion_node/robot_motion_node.py`](robot_motion_node/robot_motion_node/robot_motion_node.py)의 default 직접 수정.

### 모션 속도 (현재 default: 90/40 — 시연 임팩트 우선)
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_SORT_VEL` / `ROBOT_SORT_ACC` | 90 | sort transit 속도/가속도 |
| `ROBOT_SORT_PICK_VEL` / `ROBOT_SORT_PICK_ACC` | 40 | sort pick descend/lift 속도 |
| `ROBOT_APPROACH_VEL` / `ROBOT_APPROACH_ACC` | 20 | 단발 pick approach 속도 |
| `ROBOT_PICK_VEL` / `ROBOT_PICK_ACC` | 10 | 단발 pick descend 속도 |

### Pick descend 깊이 (selector 기반 매칭 — 더 구체적인 selector 우선)
하드코딩 default ([robot_motion_node.py](robot_motion_node/robot_motion_node/robot_motion_node.py)의 `DEFAULT_DESCEND_OVERRIDES`):
```
red_bolt:     -18 mm    # 빨간 볼트만 (depth camera 빨간색 인식 편차 실측 캘리브)
bolt:         -30 mm    # 빨강 외 모든 볼트
nut:          -17 mm    # 모든 너트
tool_box_end: -15 mm    # 박스엔드만 더 얕게 (그립 깊이 깊음)
tool:         -30 mm    # 박스엔드 외 모든 도구
```
env 패턴: `ROBOT_SORT_PICK_DESCEND_MM_<selector>` 형식 (selector는 `parse_selector` 문법 — `red_bolt`, `yellow_square_nut`, `tool_hammer` 등):
```bash
ROBOT_SORT_PICK_DESCEND_MM_RED_BOLT=-25 \
ROBOT_SORT_PICK_DESCEND_MM_BLUE_BOLT=-32 \
ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true execute_sort:=true
```

### YOLO 인식 임계값
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_YOLO_CONF` | 0.25 | 인식률 낮을 때 0.20 또는 0.15 시도 |
| `ROBOT_YOLO_IOU` | 0.7 | NMS IoU. 인접 객체 흡수 줄이려면 0.5 |

### 그리퍼 파지 검증 + 재시도 (예외처리 #B)
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_GRIP_VERIFY_ENABLED` | 1 | close 후 width 측정해 미파지 검증 (0=비활성화) |
| `ROBOT_GRIP_MIN_WIDTH_MM` | 10.0 | 임계값 미만이면 미파지로 판정 |
| `ROBOT_GRIP_USE_STATUS_FLAG` | 1 | RG `get_status()` bit 1(grip detected) 하드웨어 신호도 함께 검사. width·flag 모두 OK여야 verified (0=width 단독, 이전 동작) |
| `ROBOT_GRIP_CLOSE_TIMEOUT_SEC` | 2.0 | close/open 명령 후 busy 플래그(bit 0)=0까지 polling timeout. RG2 110mm 닫는 데 ~1초 |
| `ROBOT_GRIP_CLOSE_POLL_SEC` | 0.05 | busy polling 간격 |
| `ROBOT_GRIP_RETRY_MAX` | 2 | 미파지 시 vision 재선택 후 재시도 횟수 (0=즉시 skip) |
| `ROBOT_GRIP_RETRY_MATCH_RADIUS_MM` | 100 | 같은 객체 재선택 위한 위치 매칭 반경 (mm) |
| `ROBOT_GRIP_RETRY_VISION_WAIT_SEC` | 0.8 | retry 진입 시 새 vision frame 수신 대기 (vision fps=5 → ~4프레임) |
| `ROBOT_GRIP_RETRY_HOME_RECOVERY` | 1 | retry 시 home_posx로 복귀 후 vision 재확보 (그리퍼·팔이 객체 시야 가림 회피). 0=이전 동작(현재 xy에서 transit_z만 lift, motion 짧지만 시야 가림 가능) |

### Pick Z 안전 하한 (depth 오인식 방어망, 발전시킬사항 #16)
depth 카메라 색상별 인식 편차로 base.z가 낮게 측정될 때 그리퍼가 작업대 표면을 짚어 외력감지(SAFE_STOP, 노란불) 발동 케이스 방어. 최종 pick z(robot base 좌표계)가 FLOOR_MM 미만으로 못 내려감.

| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_PICK_Z_FLOOR_ENABLED` | 0 | 클램프 활성화 (0=비활성, 회귀 안전망) |
| `ROBOT_PICK_Z_FLOOR_MM` | 241.63 | 절대 z 하한 (robot base 좌표계 mm). 2026-05-12 실측: 빈 그리퍼 jaw 작업대 접지 z + 1mm 마진 |

발동 시 로그 예: `pick z clamp (abs): sort id=red_bolt_3 orig_z=237.50 < floor=241.63 → using floor`. selector별 발동 빈도 통계 → 향후 descend 캘리브 피드백.

### HAND 감지 안전 정지 (예외처리 #A)
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_HAND_SAFETY_ENABLED` | 1 | vision_node가 HAND 감지 시 `/robot/safety` publish (0=비활성, motion 평소대로 진행) |

launch arg로도 동일 토글 가능 — false positive 다발 시 임시 회피용:
```bash
ros2 launch doobe_bringup all.launch.py hand_safety:=false   # HAND 감지 끔
ros2 launch doobe_bringup all.launch.py hand_safety:=true    # 기본 (감지 켬)
```

bashrc alias:
- `letsgo` — 실전 (hand_safety:=false 기본)
- `letsgowithhand` — HAND 감지 포함

### 마이크 락 (예외처리 #10)
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_MIC_MUTED_ON_START` | 0 | startup 시 마이크 잠긴 상태로 시작 |

자동 락: `/robot/status.state ∈ {moving, picking, placing, error}` 진입 시 자동 잠금. UI Voice pill 클릭으로 수동 토글 가능 (`/api/mic` POST).

### 기타
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_MOTION_RETURN_HOME` | 1 | 작업 종료 후 기준좌표 자동 복귀 (0=비활성화) |
| `ROBOT_MOTION_TRANSIT_Z_MM` | 425.07 | pick 후 lift 절대 Z (Firebase 복귀좌표 fallback) |
| `ROBOT_BIN_POSITIONS_JSON` | (없음) | Firebase 대신 로컬 JSON에서 정리통 좌표 사용 |
| `ROBOT_DELIVER_X_START_OFFSET_MM` | 100 | deliver(도구 비치) 첫 도구 X 오프셋 (home.x 기준) |
| `ROBOT_DELIVER_X_SPACING_MM` | 100 | deliver 도구 간격 |
| `ROBOT_DELIVER_Z_MM` | 0 | deliver 드롭 Z (책상 위) |

---

## 7. 운영 유틸 — 강제종료 후 홈 복귀

작업 도중 강제종료(Ctrl+C)했거나 임의 자세에서 시작할 때 안전하게 홈 자세로 복귀:

```bash
ros2 run doobe_bringup robot_home
```

bashrc alias 권장: `alias dhome='ros2 run doobe_bringup robot_home'`

내부 동작: Firebase `process2['기준좌표']`의 j1~j6로 movej (없으면 하드코딩 fallback) → 도달 후 그리퍼 자동 open. 자세한 옵션은 [robot_home.py docstring](doobe_bringup/doobe_bringup/robot_home.py).

> ⚠ launch가 떠 있는 상태에서 `dhome` 호출하면 DSR API 단일 lock 충돌로 hang 가능. launch 종료 후 호출 권장 (사전 감지 WARN 메시지 표시됨).

---

## 8. 주요 토픽 — 책임 매트릭스

| 노드 | 발행 | 구독 |
|---|---|---|
| `wake_word_node` | `/voice/wake_word` | `/system/mic_locked` |
| `stt_node` | `/system/command` | `/voice/wake_word` |
| `vision_node` | `/vision/detected_objects` | `/camera/*` |
| `target_selector_node` | `/robot/target_candidate`, `/robot/sort_task` | `/system/command`, `/vision/detected_objects`, `/robot/status` |
| `robot_motion_node` | `/robot/status` | `/robot/target_candidate`, `/robot/sort_task`, `/vision/detected_objects` (grip retry용) |
| `web_bridge_node` | `/system/command` (manual injection), `/system/mic_locked` | 위 모든 토픽 + `/camera/*` + HTTP `:8000` |

JSON 페이로드 스키마는 [INTERFACES.md](INTERFACES.md) 참고.

---

## 9. 데이터 흐름

```text
"두비야 빨간 볼트 잡아줘"
 → wake_word_node: 5초 녹음 → /voice/wake_word
 → stt_node: STT → command JSON → /system/command (action=sort, raw_text 포함)
 → target_selector_node: raw_text의 "잡" 키워드 감지 → pick 분기
 → /robot/target_candidate publish
 → robot_motion_node: approach → pick_pose → close gripper → transit Z lift
 → 기준좌표 자동 복귀
 → /robot/status publish (state=idle, phase=picked)
 → web_bridge_node: UI 갱신 + TTS "집기 완료했습니다"
```

```text
"두비야 작업대 정리해줘"
 → ... → /system/command (action=sort)
 → target_selector_node: "정리" 키워드 → sort 분기, vision N프레임 안정화
 → /robot/sort_task publish (객체 리스트)
 → robot_motion_node: 객체별 pick → drop_pose (Firebase) 루프
 → 마지막 객체 후 기준좌표 자동 복귀
 → /robot/status publish (state=idle, task_progress=N/N)
```

---

## 10. 주의사항

- `.env`, `*.pt`, `serviceAccountKey.json` 등 gitignored 파일은 본인 머신에 직접 배치 ([클론_후_배치파일.md](../클론_후_배치파일.md))
- 처음 실제 로봇 테스트는 반드시 `dry_run:=true` (default)로 좌표/시퀀스 검증
- 그 다음 `dry_run:=false execute_pick:=true execute_sort:=false`로 단일 pick 검증
- 마지막 `execute_sort:=true`까지 모두 켜고 정리 시나리오 실행
- 실모션 시 주변을 비우고 첫 사이클은 *대기 상태*에서 관찰 권장
- `ROS_DOMAIN_ID`는 팀원마다 다를 수 있음 — 본인 환경에 맞게 설정

---

## 11. 협동 2 과정 시연 명령 (참고)

```bash
# 터미널 1
roboton

# 터미널 2
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true

# 터미널 3 — 시연 캘리브 검증된 default 그대로 사용
ros2 launch doobe_bringup all.launch.py \
  dry_run:=false execute_pick:=true execute_sort:=true
```

env override가 필요한 캘리브레이션 미세조정 시:
```bash
ROBOT_SORT_PICK_DESCEND_MM_RED_BOLT=-22 \
ROBOT_YOLO_CONF=0.18 \
ros2 launch doobe_bringup all.launch.py \
  dry_run:=false execute_pick:=true execute_sort:=true
```
