# DooB-E 팀원용 초간단 실행 설명서

이 문서는 팀원이 GitHub에서 프로젝트를 받은 뒤, 실물 로봇 시연까지 따라 할 수 있게 만든 순서표입니다.

핵심 생각:

```text
GitHub 코드 = 조립 설명서
따로 받는 파일 = 무거운 부품 / 비밀 열쇠
Docker = DB와 대시보드 상자
ROS2 launch = 로봇 앱 실행 버튼
```

---

## 0. 준비물

아래 프로그램과 작업공간이 먼저 있어야 합니다.

| 준비물 | 용도 |
|---|---|
| Ubuntu + ROS2 Humble | ROS2 노드 실행 |
| `~/cobot_ws` | Doosan M0609 bringup 실행 |
| RealSense ROS2 패키지 | 카메라 실행 |
| Docker / Docker Compose | PostgreSQL, Adminer, Metabase 실행 |
| GitHub 접근 권한 | 코드 다운로드 |

확인 명령어:

```bash
ros2 --version
docker --version
docker compose version
```

---

## 1. 프로젝트 다운로드

처음 받는 경우:

```bash
mkdir -p ~/doobE
cd ~/doobE
git clone -b merge-control-latest https://github.com/yevettee/Doob-E.git src
```

이미 받은 경우:

```bash
cd ~/doobE/src
git switch merge-control-latest
git pull origin merge-control-latest
```

---

## 2. GitHub에 없는 파일 배치

아래 파일은 용량이 크거나 비밀키라서 GitHub에 없습니다. 직접 받아서 정확한 위치에 넣어야 합니다.

| 파일 | 넣을 위치 | 꼭 필요한 이유 |
|---|---|---|
| `obb_best.pt` | `~/doobE/src/vision_node/vision_node/models/obb_best.pt` | YOLO OBB 물체 인식 |
| `pose_best.pt` | `~/doobE/src/vision_node/vision_node/models/pose_best.pt` | 도구 keypoint 인식 |
| `best.pt` | `~/doobE/src/vision_node/vision_node/models/best.pt` | legacy YOLO fallback |
| `doobE.pkl` | `~/doobE/src/wake_word_node/wake_word_node/models/doobE.pkl` | “두비야” 호출어 인식 |
| `.env` | `~/doobE/src/stt_node/stt_node/.env` | OpenAI STT/LLM/TTS 키 |
| `serviceAccountKey.json` | `~/doobE/src/robot_motion_node/robot_motion_node/serviceAccountKey.json` | Firebase 좌표 fallback |

참고: `calibration/T_gripper2camera.npy`는 GitHub 코드에 포함되어 있으므로 따로 받지 않습니다.

폴더가 없으면 먼저 만듭니다.

```bash
mkdir -p ~/doobE/src/vision_node/vision_node/models
mkdir -p ~/doobE/src/wake_word_node/wake_word_node/models
```

파일 확인:

```bash
ls -lh ~/doobE/src/vision_node/vision_node/models/
ls -lh ~/doobE/src/wake_word_node/wake_word_node/models/
ls -lh ~/doobE/src/stt_node/stt_node/.env
ls -lh ~/doobE/src/robot_motion_node/robot_motion_node/serviceAccountKey.json
```

정상 예시:

```text
best.pt
obb_best.pt
pose_best.pt
doobE.pkl
.env
serviceAccountKey.json
```

`stt_node/stt_node/.env` 예시:

```bash
OPENAI_API_KEY=sk-...
```

주의:

```text
비밀키 파일은 GitHub에 올리지 않습니다.
```

---

## 3. Docker DB 설정

루트 DB 설정 파일을 만듭니다.

```bash
cd ~/doobE/src
cp .env.example .env
```

Docker 실행:

```bash
cd ~/doobE/src
docker compose up -d
```

확인:

```bash
docker compose ps
```

접속 주소:

| 도구 | 주소 | 용도 |
|---|---|---|
| Metabase | `http://127.0.0.1:3001` | 대시보드 |
| Adminer | `http://127.0.0.1:8081` | DB 직접 확인 |
| PostgreSQL | `127.0.0.1:5432` | telemetry 저장 |

PostgreSQL 기본값:

```text
DB: doobe
User: doobe
Password: doobe_dev
```

Metabase 화면까지 똑같이 받고 싶은 경우:

```text
GitHub 코드만 받으면 Metabase 대시보드 모양은 자동 복사되지 않습니다.
대시보드까지 똑같이 보려면 snapshot 폴더를 따로 받아야 합니다.
```

snapshot을 받은 뒤 복원:

```bash
cd ~/doobE/src
./scripts/import_demo_snapshot.sh backups/<snapshot-folder-name>
```

snapshot이 없으면 Metabase에서 새로 대시보드를 만들면 됩니다.

---

## 4. ROS2 빌드

항상 `~/doobE`에서 빌드합니다. `~/doobE/src`에서 빌드하지 않습니다.

```bash
cd ~/doobE
source /opt/ros/humble/setup.bash
source ~/cobot_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 5. 실행 순서

터미널을 4개 엽니다.

### 터미널 1 — 로봇 브링업

```bash
export ROS_DOMAIN_ID=74
roboton
```

### 터미널 2 — RealSense

alias가 있으면:

```bash
export ROS_DOMAIN_ID=74
realsense
```

alias가 없으면:

```bash
export ROS_DOMAIN_ID=74
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
```

### 터미널 3 — Docker

```bash
cd ~/doobE/src
docker compose up -d
```

### 터미널 4 — DooB-E 실행

안정 시연용 실행:

```bash
cd ~/doobE
source /opt/ros/humble/setup.bash
source ~/cobot_ws/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=74

ROBOT_PICK_Z_FLOOR_ENABLED=1 \
ros2 launch doobe_bringup all.launch.py \
  dry_run:=false \
  execute_pick:=true \
  execute_sort:=true \
  hand_safety:=false \
  motion_safety:=false
```

웹 접속:

```text
http://localhost:8000
```

---

## 6. 추천 alias

`~/.bashrc`에 아래 줄을 추가합니다.

```bash
alias dooberun='cd ~/doobE && source /opt/ros/humble/setup.bash && source ~/cobot_ws/install/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=74 && ROBOT_PICK_Z_FLOOR_ENABLED=1 ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true execute_sort:=true hand_safety:=false motion_safety:=false'
```

적용:

```bash
source ~/.bashrc
```

다음부터 실행:

```bash
dooberun
```

---

## 7. 전체 실행 한 줄 요약

```text
roboton → realsense → docker compose up -d → dooberun → http://localhost:8000
```

---

## 8. DB와 telemetry 설명

실행하면 `telemetry_node`가 ROS2 토픽을 옆에서 듣고 PostgreSQL에 저장합니다.

```text
ROS2 토픽
  ↓
telemetry_node
  ↓
PostgreSQL
  ↓
Metabase
```

저장되는 대표 데이터:

| 테이블 | 내용 |
|---|---|
| `interaction_events` | 사용자 명령 |
| `wake_word_events` | “두비야” 호출 기록 |
| `vision_events` | YOLO 감지 결과 |
| `sort_task_events` | 정리 작업 묶음 |
| `robot_status_events` | 로봇 진행 상태 |
| `robot_telemetry` | 관절 위치, 속도, TCP 상태 |
| `robot_error_events` | Doosan 에러 |
| `robot_rt_telemetry_events` | 온도/토크 RT 값 |
| `bin_positions` | 물건을 놓을 좌표 |

Metabase에서는 `metabase_*` view를 먼저 봅니다.

| View | 용도 |
|---|---|
| `metabase_event_volume_by_minute` | 분당 데이터 수신량 |
| `metabase_vision_objects` | 감지 물체 목록 |
| `metabase_sort_tasks` | 정리 명령별 대상 수 |
| `metabase_sort_task_objects` | 정리 작업 안의 물체 목록 |
| `metabase_robot_status_timeline` | 로봇 상태 타임라인 |
| `metabase_robot_joint_usage_summary` | 관절별 사용량 |

---

## 9. 자주 쓰는 확인 명령어

ROS 토픽 확인:

```bash
export ROS_DOMAIN_ID=74
ros2 topic list
```

카메라 확인:

```bash
ros2 topic list | grep camera
```

로봇 상태 확인:

```bash
ros2 topic echo /robot/status
```

DB 컨테이너 확인:

```bash
cd ~/doobE/src
docker compose ps
```

DB 로그 확인:

```bash
docker logs doobe_postgres --tail 50
docker logs doobe_metabase --tail 50
```

---

## 10. 문제 해결

### Metabase가 안 열림

```bash
cd ~/doobE/src
docker compose up -d
docker compose ps
```

### YOLO 모델이 없다고 나옴

```bash
ls -lh ~/doobE/src/vision_node/vision_node/models/
```

`obb_best.pt`, `pose_best.pt`, `best.pt` 위치를 다시 확인합니다.

### OpenAI 키 에러

```bash
cat ~/doobE/src/stt_node/stt_node/.env
```

`OPENAI_API_KEY=...` 형식인지 확인합니다.

### Firebase 키 에러

```bash
ls -lh ~/doobE/src/robot_motion_node/robot_motion_node/serviceAccountKey.json
```

### 로봇이 너무 깊게 내려감

실행 명령에 아래가 들어갔는지 확인합니다.

```bash
ROBOT_PICK_Z_FLOOR_ENABLED=1
```

기본 하한값은 코드에 들어 있습니다.

```text
241.63 mm
```

### 손 감지 안전정지가 방해됨

안정 시연에서는 꺼둡니다.

```bash
hand_safety:=false motion_safety:=false
```

---

## 11. 종료

DooB-E 종료:

```text
Ctrl + C
```

Docker 종료:

```bash
cd ~/doobE/src
docker compose down
```

데이터까지 완전히 삭제할 때만 사용:

```bash
docker compose down -v
```

주의:

```text
down -v는 PostgreSQL 데이터와 Metabase 대시보드를 지웁니다.
```
