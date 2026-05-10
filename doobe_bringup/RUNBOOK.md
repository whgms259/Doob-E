# DooB-E Stage 2B/2C 통합 검증 Runbook

노드 분리 + 토픽 wire가 검증된 상태에서, 실물 하드웨어와 함께 동작 동등성을 확인하는 절차.

- **이전 단계**: Phase 1 (6 노드 분리 완료) + Stage 2A (소프트웨어 토픽 wire 검증)
- **이 단계 목표**: server.py 모놀리스와 *동일한 사용자 경험*을 새 6노드 시스템이 재현하는지 확인
- **하드웨어 의존**: RealSense D435i, USB 마이크(C270), Doosan M0609 (Stage 2C부터)

---

## 사전 준비 (1회)

### 1. 워크스페이스 빌드

```bash
cd ~/doobE
colcon build --symlink-install --packages-select \
  common wake_word_node stt_node vision_node \
  target_selector_node web_bridge_node doobe_bringup
source install/setup.bash
```

### 2. 환경변수 / 시크릿

```bash
# === 필수 시크릿/모델 (gitignored, 직접 배치) ===

# 1. OpenAI API 키 — stt_node/stt_node/.env 파일에 OPENAI_API_KEY=sk-... 형태
#    이미 sungyu 머신엔 들어있음. 다른 팀원: stt_node/stt_node/.env 새로 만들어 키 입력

# 2. YOLO OBB 모델 — vision_node/vision_node/models/obb_best.pt (53MB, gitignored)
#    팀 공유 obb_best.pt를 본인 머신에서 그 위치에 배치 (18-class, HAND 포함)

# 2-2. YOLO Pose 모델 — vision_node/vision_node/models/pose_best.pt (53MB, gitignored)
#      팀 공유 pose_best.pt를 본인 머신에서 그 위치에 배치 (도구 5종 keypoint)

# 3. wake word 모델 — wake_word_node/wake_word_node/models/doobE.pkl (230KB, gitignored)
#    팀 공유 doobE.pkl을 본인 머신에서 그 위치에 배치

# 4. Firebase 키 — robot_motion_node/robot_motion_node/serviceAccountKey.json (gitignored, 직접 배치)
#    bingsu-robot-8ee64 service account key

# === 자동 처리되는 항목 (env 설정 불필요) ===
#
# ✓ 캘리브레이션: src/calibration/T_gripper2camera.npy (git tracked, 256B)
# ✓ 마이크 디바이스: 미설정 시 시스템 default 사용 (특정 디바이스 강제할 때만 ROBOT_WAKE_WORD_DEVICE)
# ✓ action/sort 패키지: ros2 run으로 자동 실행 (별도 디렉토리 지정 불필요)

# === 선택 override (필요할 때만) ===
# export ROBOT_WAKE_WORD_DEVICE=9       # default가 안 맞을 때 python3 -m sounddevice로 인덱스 확인 후
# export ROBOT_GRIPPER_TO_CAMERA=...    # 다른 캘리브 파일 쓸 때
# export ROBOT_BIN_POSITIONS_JSON=...   # Firebase 안 쓰고 로컬 JSON 쓸 때
```

### 3. ROS_DOMAIN_ID 합의

```bash
export ROS_DOMAIN_ID=77   # 본인 환경 값으로
```

---

## Stage 2B: 전체 하드웨어 연결 (모터는 DRY_RUN — 실제 안 움직임)

> Stage 2B와 2C 차이는 **DRY_RUN 여부**. 두 단계 모두 RealSense·마이크·Doosan
> bringup이 모두 떠 있어야 함. action/sort 노드가 좌표 변환을 위해 DSR API 호출하므로
> robot bringup 없으면 매 명령마다 dsr_error 로그가 쌓이고 robot_base_coordinates가 null.

### 2B.1 — Doosan M0609 bringup (별도 터미널)

bashrc alias 사용:
```bash
roboton           # 실기 (192.168.1.100:12345)
# 또는
virtualon         # 가상 (127.0.0.1:12345)
```

확인:
```bash
ros2 topic list | grep dsr01
ros2 topic echo /joint_states --once   # bringup 정상이면 6관절 데이터 출력
```

### 2B.2 — RealSense launch (별도 터미널)

```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

확인:
```bash
ros2 topic list | grep camera
# /camera/camera/color/image_raw
# /camera/camera/aligned_depth_to_color/image_raw
# /camera/camera/color/camera_info
```

### 2B.3 — DooB-E 6 노드 launch (DRY_RUN)

```bash
cd ~/doobE
source install/setup.bash
ros2 launch doobe_bringup all.launch.py
# 기본값: dry_run:=true, execute_pick:=false, execute_sort:=false, headless:=false
```

기대 startup 로그:
```
[wake_word_node] cleaned up X stale wav files (있으면)
[wake_word_node] wake_word_node ready — model=.../doobE.pkl threshold=0.5 device=10 record=5.0s @ 16000Hz
[stt_node] stt_node ready — model=gpt-4o-transcribe language=ko
[vision_node] vision_node ready — yolo=on model=.../obb_best.pt fps=5 schema=sungyu_nut frame=camera_depth_optical_frame pose=on pose_model=.../pose_best.pt
[target_selector_node] target_selector_node ready — subs/pubs ...
[web_bridge_node] HTTP server live — http://127.0.0.1:8000/
[robot_motion_node] robot_motion_node ready. DRY_RUN=True ENABLE_PICK=False EXECUTE_SORT=False
[robot_motion_node] Transit Z: 445.0mm  (firebase:process2['복귀좌표'].z)
[robot_motion_node] Bin positions (firebase:...): ['R_B', 'B_B', 'G_B', 'R_R_N', ...]
```

### 2B.4 — 검증 항목

#### A. HTTP 대시보드
```
브라우저: http://localhost:8000
```
- [ ] `/api/status` JSON 응답 — vision/command/robot/voice 4섹션 + connection
- [ ] color MJPEG 스트림: `<img src="/api/camera/color.mjpg">`
- [ ] depth MJPEG 스트림 + YOLO 박스 오버레이

#### B. YOLO 추론
```bash
ros2 topic echo /vision/detected_objects --once
```
- [ ] 약 5Hz (ROBOT_YOLO_FPS) 주기로 publish
- [ ] objects[] 안에 `id / category / color / shape / coordinates` 등 포함
- [ ] 작업대 위 너트/볼트 갖다놓고 라벨 정확히 인식되나

#### C. Wake word + STT
- [ ] "두비야" 발화 → `ros2 topic echo /voice/wake_word` 에 이벤트 + audio_path
- [ ] 5초 내 명령 발화 → `/system/command` 에 parse된 JSON
- [ ] /tmp/doobe_wake_*.wav 가 stt_node 처리 후 삭제됨

#### D. 명령 → action 분기
- [ ] "빨간 볼트 잡아줘" → /robot/target_candidate publish (action_node가 받음)
- [ ] "정리해줘" → /robot/sort_task publish (sort_node가 받음)
- [ ] 둘 다 DRY_RUN=True이므로 실제 모터 안 움직임. log만 확인

#### E. server.py 비교 (선택)
별도 터미널에서 server.py 단독으로도 띄워서 같은 명령에 대한 응답 비교:
```bash
# Terminal X (도커/별도 호스트 권장 — 토픽 충돌 방지)
ROS_DOMAIN_ID=99 python3 src/robot_web/server.py
```
- [ ] /api/status 응답 형식 비교 (4섹션 동일한가)
- [ ] 같은 발화에 대해 vision/command JSON 동등한가

---

## Stage 2C: 좌표 변환 + 통합 동작 정밀 검증 (여전히 DRY_RUN)

Stage 2B와 환경 동일. 차이는 **검증 깊이**: action/sort 노드가 실제 좌표 변환 수행하고 모션 *명령 직전*까지 진행하되, 마지막에 movel/그리퍼 호출만 skip(DRY_RUN).

### 2C.1 — 좌표 변환 검증

```bash
ros2 topic echo /robot/target_candidate
# 또는
curl -s http://localhost:8000/api/status | python3 -m json.tool | grep -A 5 robot_base_coordinates
```

- [ ] `target_pose_preview.robot_base_coordinates` 가 null 아님 (DSR pose + 캘리브레이션 OK)
- [ ] `target_pose_error` state 안 나옴
- [ ] action_node 로그에 `Robot Base XYZ(mm): {...}` `Approach pose(mm,deg): [...]` 출력
- [ ] sort_node도 마찬가지: `target_pose_preview` 객체별로 채워짐

### 2C.2 — 단계별 명령 검증 (DRY_RUN 상태)

각 시나리오별 토픽 흐름 + 로그 확인:
- [ ] "두비야 → 빨간 볼트 잡아줘" → `/voice/wake_word` → `/system/command` → `/robot/target_candidate` → action_node "Approach pose 준비 완료" 로그 (실제 모터 안 움직임)
- [ ] "두비야 → 정리해줘" → `/robot/sort_task` → sort_node "Listening" + 객체별 좌표 변환 로그
- [ ] keep 룰: "초록 볼트 2개 남기고 정리해줘" → sort_node가 `kept_objects` 분리해 sort

---

## Stage 2D: 실모션 (production)

⚠ **기존 server.py 환경에서 정상 동작 확인 후에만 진입**.

### 2D.1 — DRY_RUN 끄기 (단계적)

먼저 pick 만:
```bash
ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true execute_sort:=false
```

다음 sort 추가:
```bash
ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true execute_sort:=true
```

### 2D.2 — 안전 체크리스트
- [ ] 작업 영역 안에 사람/도구 없는지 육안 확인
- [ ] E-stop 버튼 손이 닿는 위치
- [ ] 첫 시도는 단일 pick부터, 정리 명령은 후순위
- [ ] /robot/status 의 state 가 예상대로 진행: idle → moving → picking → moving → placing → idle

---

## 알려진 주의 사항

### 마이크 단독 점유
`wake_word_node` 만 sounddevice를 사용. 다른 노드/스크립트가 동시에 마이크 잡으면 안 됨. 특히 server.py를 같이 띄우지 말 것 (server.py도 마이크 점유 시도).

### Port 8000 충돌
`web_bridge_node` 가 HTTP 서버 띄움. server.py가 같이 살아있으면 둘 중 하나가 OSError. 한 번에 하나만.

### state vocabulary 미정합 (잠재적 UI 이슈)
~~`robot_action_node` / `robot_sort_node` 가 발행하는 state 값 14종 중 일부는 INTERFACES.md spec(5-enum)을 위반.~~ → **2026-05-08 해결**. action·sort 노드가 `robot_motion_node`로 통합되면서 5-enum + phase + error 어휘로 일괄 마이그레이션. app.js도 동기 갱신.

### 학습 도구는 별도
재학습이 필요하면 `wake_word_training/` (ROS2 패키지 아님). `wakeup_word.py`는 wake_word_node 안에 복제본이 아닌 *원본*이 있으므로, 학습 후 모델 파일 갱신:
```bash
cp wake_word_training/models/doobE.pkl wake_word_node/wake_word_node/models/doobE.pkl
```
(만약 학습 시 wake_word_node 안의 wakeup_word.py를 import해서 평가하려면 PYTHONPATH 추가 필요)

---

## 트러블슈팅

| 증상 | 점검 |
|---|---|
| HTTP 8000 안 뜸 | port 충돌 (`fuser 8000/tcp`), web_bridge_node 로그 확인 |
| YOLO OBB 모델 못 찾음 | `vision_node/vision_node/models/obb_best.pt` 존재 확인. ROBOT_YOLO_MODEL env로 override 가능 |
| Pose 모델 못 찾음 (`pose=off`) | `vision_node/vision_node/models/pose_best.pt` 존재 확인. 도구 keypoint 사용 안 됨 (bbox 중심 fallback) |
| wake word 안 뜸 | `ROBOT_WAKE_WORD_DEVICE` 정확한 마이크 인덱스인지. `python3 -m sounddevice` 로 디바이스 목록 확인 |
| OPENAI_API_KEY 에러 | `stt_node/stt_node/.env` 파일에 `OPENAI_API_KEY=sk-...` 포함되어 있는지 |
| sort 시 슬롯 미매칭 | `ROBOT_BIN_POSITIONS_JSON` 환경변수 또는 Firebase 키 확인 |
| action_node DSR 미가용 | `roboton` 띄워져 있는지, `cobot_ws/install/setup.bash` 소싱했는지 |

---

## 단계별 진입 기준 요약

```
✅ Stage 2A (완료)  소프트웨어 토픽 wire (smoke test 4/4)
⏳ Stage 2B        ↑ + roboton + RealSense + 마이크. DRY_RUN. UI 동작·골든패스 확인
⏳ Stage 2C        ↑ 동일 환경. 좌표 변환 정밀 검증. 여전히 DRY_RUN
⏳ Stage 2D        ↑ - DRY_RUN. 단계적 pick → sort. 실모션
⏳ Phase 3        server.py 폐기. INTEGRATION_FLOW.md 갱신. 핸드오버
```

각 단계 클리어 후 다음 진입 권장. 문제 생기면 발전시킬사항.md에 기록.
