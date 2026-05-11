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
| 2 | YOLO 가중치 (`best.pt`, ~53MB) | `src/vision_node/vision_node/models/best.pt` | 팀 드라이브 (vision팀) |
| 3 | wake word 분류기 (`doobE.pkl`) | `src/wake_word_node/wake_word_node/models/doobE.pkl` | 팀 드라이브 |
| 4 | Firebase 서비스 키 | `src/robot_motion_node/robot_motion_node/serviceAccountKey.json` | 팀 슬랙·노션 (`bingsu-robot-8ee64`) |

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

## 4. 실행 — 두 가지 모드

### 4-A. 실기 모드 — 3개 터미널 (6-node 통합)

#### 터미널 1 — Doosan M0609 bringup
```bash
roboton           # 실기 (192.168.1.100:12345)
# 또는: virtualon  # 가상 (127.0.0.1:12345)
```

#### 터미널 2 — RealSense
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

#### 터미널 3 — DooB-E 6 노드 통합 launch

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

### 4-B. 시뮬레이션 모드 (Gazebo) — 2개 터미널

실기 없이 Gazebo로 검증. SIM 캘리브레이션값은 `doobe_gazebo/launch/doobe_gazebo.launch.py`에 env override로 주입됨 (PICK_Z_OFFSET=25, descend=-15, ORIGIN_POS, transit_z 등).

#### 터미널 1 — Gazebo + robot_motion_node + 카메라 bridge (alias: `gazebo`)
```bash
ros2 launch doobe_gazebo doobe_gazebo.launch.py
```
포함: dsr_gazebo2 SIM 로봇, spawn_objects, gz_camera_relay, robot_motion_node (sim_dsr_shim/sim_gripper 사용), TF/attach 브리지.

#### 터미널 2 — server.py 모놀리식 HTTP/UI (alias: `server`)
```bash
python3 ~/doobE/src/robot_web/server.py
```
포함: wake_word listener, STT, YOLO, web UI :8000, /robot/sort_task publisher.

> SIM 모드는 `robot_motion_node`가 `ROBOT_SIM_MODE=gazebo` env로 자동 분기 — `sim_dsr_shim` (KDL IK + smooth joint trajectory) + `sim_gripper` (Gazebo DetachableJoint) 사용. TF 기반 gripper→camera 변환 + Firebase home/transit z bypass(SIM env 직접 사용)도 자동.

#### 4-B-1. 팀원 머신에서 Gazebo 모드 셋업 절차

처음부터 SIM 흐름을 띄우려면 **이 다섯 가지**를 순서대로 준비:

**(1) 두 워크스페이스 디렉토리**
```bash
~/cobot_ws/        # Doosan ROS2 stack (dsr_gazebo2, dsr_bringup2 등)
~/doobE/           # 본 저장소 (DooB-E 노드들)
```

**(2) 시스템 패키지 (Ubuntu 22.04 + ROS2 Humble)**
```bash
# Gazebo Harmonic + ROS↔GZ 브리지
sudo apt install ros-humble-ros-gz-bridge ros-humble-ros-gz-image \
                 ros-humble-ros-gz-sim ros-humble-tf2-ros

# Gazebo SIM IK (sim_dsr_shim의 KDL 의존)
sudo apt install python3-pykdl
pip install scipy numpy
```

**(3) Doosan 워크스페이스 (`~/cobot_ws`)**
```bash
mkdir -p ~/cobot_ws/src && cd ~/cobot_ws/src
git clone https://github.com/DoosanRobotics/doosan-robot2.git
git clone https://github.com/DoosanRobotics/onrobot-ros2.git
cd ~/cobot_ws
colcon build --symlink-install
```
주의: `dsr_gazebo2`가 `doosan-robot2` 안에 포함됨.

**(4) DooB-E 워크스페이스 (`~/doobE`)**
```bash
mkdir -p ~/doobE/src && cd ~/doobE/src
git clone git@github.com:yevettee/Doob-E.git .   # 본 저장소를 src 디렉토리로
git checkout yun                                  # SIM 검증 브랜치
```

git에 안 올라가는 4개 파일 직접 배치 ([§2](#2-클론-후-셋업-gitignored-파일-직접-배치) 표 참고):
- OpenAI `.env` → `src/stt_node/stt_node/.env`
- YOLO 가중치 → `src/vision_node/vision_node/models/best.pt` **및** `src/robot_web/medium_best.pt` (server.py가 후자 우선 lookup)
- Firebase 키 → `~/doobE/serviceAccountKey.json` (워크스페이스 루트, src 밖)

빌드:
```bash
cd ~/doobE
colcon build --symlink-install
```
> `--symlink-install`이 핵심. launch 파일 수정 시 rebuild 없이 자동 반영. 안 하면 src/launch 변경이 install/launch에 안 도달해 "env가 안 먹는 것처럼 보이는" 회귀 발생.

**(5) bashrc 활성화 셸 함수 + alias**

`~/.bashrc`에 추가:
```bash
# ROS 기본
source /opt/ros/humble/setup.bash

# 워크스페이스 활성화 함수
use_doobe() {
    source ~/cobot_ws/install/setup.bash
    source ~/doobE/install/setup.bash
    export PYTHONPATH=~/cobot_ws/install/dsr_common2/lib/dsr_common2/imp:$PYTHONPATH
    echo "[ROS] doobE overlay active"
}

# DooB-E 시뮬 alias
alias gazebo='use_doobe && ros2 launch doobe_gazebo doobe_gazebo.launch.py'
alias server='use_doobe && cd ~/doobE/src/robot_web && python3 server.py'
alias spawn='ros2 launch dsr_gazebo2 spawn_objects.launch.py'  # 기동 후 추가 객체 생성용
```

새 셸 열고 `gazebo` + 다른 셸에서 `server` 실행. 브라우저 `http://localhost:8000`.

#### 4-B-2. 자주 겪는 문제 / 해결

| 증상 | 원인 / 해결 |
|---|---|
| 첫 동작에 Z=425로 점프 후 IK 실패 | launch 환경변수 미반영. `colcon build --symlink-install --packages-select doobe_gazebo` 다시 실행 |
| Robot pill `Disconnected` (Gazebo 켰는데도) | `/gz/joint_states` 미수신. `ros2 topic hz /gz/joint_states` 확인 — 0Hz면 dsr_gazebo2 model spawn 실패 |
| bbox 안 보임 | `medium_best.pt` 또는 `best.pt`가 `~/doobE/src/robot_web/`에 없음. server.py YOLO 모델 lookup 실패 → 비활성. 터미널 로그에 `YOLO model load failed` 확인 |
| `serviceAccountKey.json not found` | Firebase bin_positions 로드 실패. 키 파일 위치 `~/doobE/serviceAccountKey.json` (workspace root, src 밖) 확인 |
| 마이크 인덱스 오류 | `python3 -m sounddevice`로 인덱스 확인 후 `export ROBOT_WAKE_WORD_DEVICE=N` |
| `KDL` import 실패 | `sudo apt install python3-pykdl` |
| sim 객체 잡고 안 떨어짐 | `gz_gripper` DetachableJoint 등록 실패. `ros2 topic info /gz/attach/nut_0` publisher 1 확인 |
| `dsr_gazebo2` 패키지 못 찾음 | `~/cobot_ws/install/setup.bash` 미소스. `use_doobe` alias 호출 확인 |

---

## 5. 음성 명령 시나리오

```text
두비야
작업대 정리해줘                    → 모든 객체를 카테고리별 정리통으로
빨간 너트 정리해줘                 → 빨간 너트만 (다른 색 너트는 제외)
초록 볼트 2개 남기고 정리해줘      → 초록 볼트 2개 보존, 나머지 정리
망치만 정리해줘                    → 망치만 (다른 도구는 제외)
빨간 볼트 잡아줘                   → 단발 pick: 빨간 볼트 1개 들고 home 복귀
정지                              → 즉시 중단
```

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
red_bolt: -20 mm    # 빨간 볼트만
bolt:     -30 mm    # 빨강 외 모든 볼트
nut:      -17 mm    # 모든 너트
tool:     -15 mm    # 모든 도구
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

### 기타
| 변수 | default | 의미 |
|---|---|---|
| `ROBOT_MOTION_RETURN_HOME` | 1 | 작업 종료 후 기준좌표 자동 복귀 (0=비활성화) |
| `ROBOT_MOTION_TRANSIT_Z_MM` | 425.07 | pick 후 lift 절대 Z (Firebase 복귀좌표 fallback) |
| `ROBOT_BIN_POSITIONS_JSON` | (없음) | Firebase 대신 로컬 JSON에서 정리통 좌표 사용 |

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
| `wake_word_node` | `/voice/wake_word` | — |
| `stt_node` | `/system/command` | `/voice/wake_word` |
| `vision_node` | `/vision/detected_objects` | `/camera/*` |
| `target_selector_node` | `/robot/target_candidate`, `/robot/sort_task` | `/system/command`, `/vision/detected_objects`, `/robot/status` |
| `robot_motion_node` | `/robot/status` | `/robot/target_candidate`, `/robot/sort_task` |
| `web_bridge_node` | `/system/command` (manual injection) | 위 모든 토픽 + `/camera/*` + HTTP `:8000` |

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

---

## 12. 최근 동작 개선사항 (integration_yun 누적)

### 정확도 — sort 중 객체 좌표 자동 갱신
배치 sort 진행 중 그리퍼가 다른 객체 부딪치거나 미세 시프트 발생 시 다음 item 좌표가 어긋남. `robot_motion_node`가 매 item 사이 ORIGIN_POS 복귀 → fresh YOLO detection 요청 (`/robot/refresh_vision_request`) → server 응답 (`/vision/refresh_response`) → 잔여 plan items 좌표를 fresh frame 기준으로 재해석. UI는 `phase=observing` 단계 동안 fresh bbox 표시.

### 안전 — 모션 중 마이크 자동 잠금
로봇 모터 소음이 wake word를 오감지해 같은 명령이 자동 재실행되던 회귀 차단. `robot.state ∈ {moving, picking, placing}` (단 `phase=observing` 제외) 진입 시 `MIC_MUTED=True` 자동 설정, idle 복귀 시 자동 해제. 사용자 매뉴얼 토글(Voice pill 클릭)과 호환.

### STOP 즉시 처리
`robot_motion_node`가 `MultiThreadedExecutor` + `ReentrantCallbackGroup`으로 `/system/command action=stop`을 모션 진행 중에도 즉시 받아 `sim_dsr_shim.cancel_motion()` 호출. 그 후 `_abort_cleanup`이 그리퍼 open + ORIGIN_POS 복귀 + 큐 비우기 + idle publish.

### Remaining count 실시간 갱신
`publish_status`마다 `target_pose_preview.remaining_summary` 동봉 — UI가 transient `phase=item_done` state 놓쳐도 카운트 정확히 유지. 마지막 idle 발행 시 `{bolt:0, nut:0, tool:0, total:0}` 명시.

### UI 개선
- **Active Hand / Depth Camera pill 제거** — 운영 흐름과 무관한 진단 정보 정리
- **Voice pill = mic 잠금 토글** — 별도 mic 버튼 없이 voice pill 클릭으로 lock/unlock (🔇 prefix + 빨간 강조)
- **햄버거 토글** — admin mode 전용 좌측 controls 패널 슬라이드 (☰ 클릭). 일반 사용자 화면은 원본 그대로
- **드래그 리사이즈 divider** — admin HUD에서 camera/queue 패널 비율 + Robot Message/Operator Command footer 비율을 직접 드래그로 조정. localStorage 영구 저장
- **bbox grace period** — 모션 시작 후 5초 동안 bbox 유지 후 자동 fade-out
- **Robot pill `Gazebo` 자동 표시** — `/gz/joint_states` 토픽 수신 감지로 SIM 활성 상태 표시

---

## 13. 2026-05-09 개선사항 (yun 브랜치)

### Admin UI — Operator Command 텍스트 입력
admin mode footer의 `Operator Command` 영역에 **input + Send 버튼** 추가. wake word/STT 거치지 않고 텍스트로 직접 명령 가능. 서버는 GPT-4o `parse_command`로 파싱 후 일반 음성 명령과 동일하게 처리.
- 사용 예: `빨간색 너트 정리해줘` 입력 → Enter 또는 Send 클릭
- 디버깅·시연용 (마이크 환경 안 좋을 때) 또는 명령 정확도 검증용

### IK 안정성 — sim_dsr_shim SO(3) 합성 + drop transit 분할
**문제**: M0609 SIM의 ZYZ Euler가 ry≈180° 짐벌락 영역에서 운영 → relative movel의 ZYZ 각도 단순 덧셈이 FK readback singularity와 합쳐져 IK seed 오염 → drop bin 도달 시 `IK failed (rc=-101)` 빈발.

**수정**:
- `sim_dsr_shim.movel(mod=DR_MV_MOD_REL)`이 회전을 **SO(3) 행렬곱**으로 합성. ZYZ readback은 로그 표시용에만 사용.
- `_execute_sort_item` lift 단계에서 `_get_current_pose()` FK readback 회피 — `pick_pose[3:6]` orientation 그대로 사용.
- drop transit 흐름에 두 개 via-point 추가: ① ORIGIN_POS xy 경유 (IK seed 리셋) ② ORIGIN xy + bin orientation (회전과 translation 분리). 멀고 회전 큰 bin도 LMA 풀이 성공.

### Sort 정확도 — 매 item 전 fresh detection
이전엔 첫 item만 명령 시점 snapshot 사용, 2번째부터 refresh. 이제 **모든 item 전에 refresh** — STT/parse/네트워크 지연으로 snapshot이 stale해도 fresh frame으로 보정. `_match_object`도 거리 제한 제거 + 1:1 candidate 매칭 (같은 detection이 여러 item에 중복 매칭 방지).

### SIM grasp 안전 — depth detection 견고화
**문제**: 너트 중앙 hole이 카메라에 보이면 `get_depth_at` median이 hole-너머 테이블 depth로 편향 → obj.z를 너트 top보다 낮게 추정 → 그리퍼 끝단이 테이블 침범.

**수정**:
- `get_depth_at`: median → **5th percentile + range filter (150~1000mm)**. closer-cluster (너트 top) 우선 + 노이즈 outlier 차단 (1mm 같은 spurious pixel로 인한 로봇 솟구침 회귀 방어).
- `SORT_PICK_Z_OFFSET_MM`: 25 → **40mm**. 그리퍼 fingertip이 너트 top 위 +10mm 안전 마진. SIM에서만 적용 (real-robot은 다른 캘리브).

### Wake word 자동 재트리거 차단 (cooldown)
**문제**: sort 완료 → idle 즉시 mic auto-unlock → 모터 잔여 소음 또는 사용자 짧은 발화로 wake word 재발화 → 같은 명령 자동 재실행.

**수정**: `sync_yolo_pause_from_robot`이 idle 전환 시 즉시 unlock하지 않고 `threading.Timer`로 **N초 cooldown 후 unlock**. 그 사이 새 모션 시작되면 timer cancel.
- env: `ROBOT_MIC_COOLDOWN_SEC` 기본 3.0
- 진단 로그: `[robot_web] /command received src=...` + `[robot_web] Published sort task: ... caller=...` — 자동 재실행 의심 시 source 추적용

### Sort 시작 시 그리퍼 강제 open
SIM `gz_gripper` plugin이 시작 시 가까운 객체에 auto-attach하는 케이스 → 이전 세션 잔재 (`already holding nut_X`)가 다음 sort의 첫 close를 ignore. `_dispatch_sort` 진입부에서 `self._open_gripper()` 호출로 clean state 보장.

---

## 14. 2026-05-11 개선사항 (yun 브랜치 v2)

### STT 정확도 — domain prompt biasing + 후처리 정규화
**문제**: 노이즈 환경에서 "두비야"가 "투기야/두피야"로, "너트"가 "노트"로, "몽키"가 "몸키"로 빈번히 오인식.

**수정**:
- STT prompt 파라미터로 **도메인 어휘 bias**: `두비야, 정리해줘, 잡아줘, 너트, 볼트, 망치, 드라이버, 플라이어, 렌치, 몽키` 등 전달 — gpt-4o-transcribe가 해당 어휘로 편향.
- `normalize_transcript()`: 자주 보이는 오인식 패턴 사전 (`두피야→두비야`, `노트→너트`, `보트→볼트`, `공부해→공구`, `스패너→몽키`, `펜치→플라이어`) 적용.
- 적용 위치: `server.py`(모놀리식) + `stt_node.py`(7-node) + `/api/command` POST(admin UI 텍스트 입력) 모두 `parse_command()` 통과.

### STT 노이즈 필터 (cherry-pick from integration_node)
LLM 호출 전 휴리스틱 검증 — 빈 transcript / 길이<3 / 한글·영문 0개 → `action="reject"` `reason="noise"` (LLM API 호출 0건). env: `ROBOT_STT_NOISE_FILTER_ENABLED`, `ROBOT_STT_MIN_TRANSCRIPT_LEN`.

### 녹음 품질 — VAD 동적 종료 + RMS 필터 + 무음 trim
**환경**: 주변 사람 말소리 다발하는 노이즈 환경.

**수정**:
- `webrtcvad` (mode 3) + frame RMS amplitude (>800) AND 결합 — 사용자(mic 가까이, 큰 amplitude)만 인정, 원거리 발화자 거름.
- 발화 종료 1초 무음 감지 → 즉시 녹음 중단 (이전 고정 5초 → 발화 길이 적응).
- 사후 RMS 기반 silence trim (앞뒤 무음 제거).
- env: `ROBOT_STT_VOICE_RMS`(800), `ROBOT_STT_VAD_SILENCE_MS`(1000), `ROBOT_STT_RECORD_SECONDS_MAX`(8).
- 필요 패키지: `pip install webrtcvad` (미설치 시 고정 시간 녹음 fallback).

### Out-of-scope reject 핸들링 (cherry-pick + monolithic 적용)
"거울 어디있어?", "지금 기분 어때?" 같은 도메인 외 발화 → `action="reject"` `reason="out_of_scope"`. server.py monolithic 모드도 reject 분기 추가 (UI 안내 메시지: "처리할 수 없는 명령입니다").

### info action — 날씨/시간/인사/자기소개 응답
**새 기능**: "오늘 날씨 어때?", "지금 몇 시야?", "안녕 두비야", "너 뭐 할 수 있어?" 등 정보 질의 응답.

**구현**:
- LLM이 `action="info"` + `info_type` ("weather"|"time"|"greeting"|"identity") 분류.
- 백엔드 handler가 응답 생성 → `phase="info_response"` + `message` 설정 → 브라우저 `maybeSpeakState`가 TTS 자동 재생.
- 날씨: **공공데이터포털 (data.go.kr) 단기예보(getVilageFcst) API** 사용. 한국 15개 주요 도시 격자 좌표 매핑 (서울/부산/대구/인천/광주/대전/울산/세종/수원/제주/춘천/강릉/전주/포항/창원).
- env: `KMA_API_KEY`, `ROBOT_WEATHER_DEFAULT_CITY`(서울).
- 키 발급: https://www.data.go.kr/data/15084084/openapi.do → "활용신청".

### Refresh 정밀도 — 명시 settle polling + z clamp
**문제**: 매 item 전 refresh 시 robot이 ORIGIN_POS에 완전히 settle되기 전 fresh frame 캡처 → camera-pose vs robot-pose 불일치 → transform bias xy 30~100mm + z 18~25mm.

**수정**:
- `refresh_remaining_plan`이 movel(ORIGIN) 후 `_get_current_pose()` xy 오차 < 5mm 될 때까지 polling (최대 3s) → robot이 ORIGIN 도달한 후에만 fresh detection 요청.
- SIM 한정 obj.z clamp 0~20mm — depth 5%ile이 노이즈 픽셀 잡아 obj.z가 50mm+로 튀는 경우 차단.
- env: `ROBOT_SORT_REFRESH_Z_MAX_MM`(20), `ROBOT_SORT_REFRESH_Z_MIN_MM`(0).

### Drop transit pre-rotate via-point
**문제**: drop bin (특히 reach 600mm+ + 손목 회전 큰 위치)에서 ORIGIN seed로도 LMA가 한 번에 못 풀어 `IK failed (rc=-101)`.

**수정**: ORIGIN xy 경유 후 **ORIGIN xy + bin orientation으로 손목만 먼저 회전** (xy 유지). 회전과 translation 분리 → LMA가 각 step 단순 풀이.

### SIM 모션 속도 ↑ 시연 임팩트
`ROBOT_SORT_VEL` 80→100, `ROBOT_SORT_ACC` 80→100, `ROBOT_SORT_PICK_VEL` 40→50, `ROBOT_SORT_PICK_ACC` 40→50. 전체 sort 사이클 ~20% 단축.

### Web 카메라 스트림 최적화
**문제**: `/api/camera/color.mjpeg`, `/api/camera/depth.mjpeg` 화면 뚝뚝 끊김.

**수정**:
- JPEG 인코딩을 `STREAM_FPS`(15Hz)로 throttle (이전 카메라 30Hz마다 매번 인코딩 → 50% 부하 절감).
- JPEG 품질 82→70 (데이터 ~30% 감소).
- 해상도 1280×720 → 800px 다운샘플 (CPU 부하 60%↓).
- env: `ROBOT_STREAM_FPS`, `ROBOT_JPEG_QUALITY`, `ROBOT_STREAM_MAX_WIDTH`.

### Pick verb "잡아줘/집어줘/들어줘" sort 분류 (cherry-pick)
단발 pick 의도는 LLM이 `action="sort"` + 단일 target으로 출력, target_selector가 raw_text 키워드("잡/집/들/가져")로 단발 pick 분기.

### "남기고" exclude 룰 명확화 (cherry-pick)
- "X 남기고" (count 없음) → `exclude=[X]` (X 모두 보존)
- "X N개 남기고" → `keep=[{selector:X, count:N}]` (X N개만 보존)

---

**현재 버전**: 2026-05-11 12:55 KST — `yun` 브랜치
**baseline**: 9fcdebcf (2026-05-08 README 팀 셋업 가이드)
**누적 commits since baseline**: ~50건 (motion 안정성 + STT 정확도 + info action + Gazebo 시연 튜닝)
