# Doob-E Web + Robot Pick 실행 방법

> ## ⚠️ 시작 전 필수: YOLO 모델 가중치 다운로드
>
> 이 저장소에는 모델 파일(`*.pt`)이 포함되어 있지 않습니다 (`.gitignore` 정책).
> 클론 후 아래 두 파일을 직접 받아 [`vision_node/vision_node/models/`](vision_node/vision_node/models/) 폴더에 넣어주세요.
>
> | 파일 | 용도 | 위치 |
> |---|---|---|
> | `obb_best.pt` | 객체 탐지 (Doob-E6-Object, OBB) | `vision_node/vision_node/models/obb_best.pt` |
> | `pose_best.pt` | 도구 keypoint 탐지 (Doob-E6-Keypoint, Pose) | `vision_node/vision_node/models/pose_best.pt` |
>
> **다운로드 링크 (Notion):**
> https://www.notion.so/A-3-2-35013951b0bf80498f3bfb62b5bfab12?p=35013951b0bf815d82c1d9fe0d9bbe76&pm=c
>
> 두 파일이 모두 위 경로에 있어야 `vision_node`가 정상 기동됩니다. 위치가 다르면 환경변수로 override:
> ```bash
> export ROBOT_YOLO_MODEL=/path/to/obb_best.pt
> export ROBOT_POSE_MODEL=/path/to/pose_best.pt
> ```

---

Doob-E는 두산로보틱스 M0609, RealSense depth camera, YOLO, wake word, STT/LLM, TTS, ROS2를 연결한 정비소 도우미 로봇 웹 시스템입니다.

현재 구현 범위는 다음과 같습니다.

- 웹 UI에서 RealSense 화면, YOLO 감지 결과, 현재 타겟, 로봇 상태 확인
- "두비야" wake word 이후 음성 명령 녹음
- STT/LLM으로 command JSON 생성
- YOLO 결과와 command를 매칭해서 target 선택
- "잡아줘/집어줘" 의도가 있을 때만 로봇 액션 노드로 target publish
- 로봇이 대상 위로 이동하고, 설정에 따라 pick 동작 수행
- "정리해줘" 명령은 sort task로 분리하여 정리 노드에서 dry-run/실행 가능
- TTS 응답과 메인 화면 자막 표시

place/sort는 별도 `robot_sort_node.py`로 분리되어 있으며, 기본은 dry-run입니다.

## 1. 브랜치 준비

```bash
cd ~/doobE/src
git fetch origin
git switch sh_integration_catch
```

빌드가 필요한 경우:

```bash
cd ~/doobE
colcon build --symlink-install
```

## 2. 공통 환경 설정

새 터미널을 열 때마다 먼저 실행합니다.

```bash
source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
```

팀원마다 `ROS_DOMAIN_ID`가 다를 수 있으므로 본인 환경에 맞게 설정합니다.

```bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID
```

예시:

```bash
export ROS_DOMAIN_ID=74
```

## 3. YOLO 모델 파일

YOLO 추론은 `robot_web/server.py`가 아니라 **`vision_node`** 가 담당합니다. 가중치는 두 개를 사용합니다.

| 파일 | 모델 종류 | 기본 경로 | env 오버라이드 |
|---|---|---|---|
| `obb_best.pt` | 객체 탐지 (OBB, 너트/볼트 등) | `vision_node/vision_node/models/obb_best.pt` | `ROBOT_YOLO_MODEL` |
| `pose_best.pt` | 도구 keypoint (Pose) | `vision_node/vision_node/models/pose_best.pt` | `ROBOT_POSE_MODEL` |

가중치 파일(`*.pt`)은 GitHub에 올리지 않습니다 (`.gitignore`). 최초 클론 후 위 표의 두 파일을 받아 `vision_node/vision_node/models/` 폴더에 넣어야 합니다 — 다운로드 링크는 README 최상단 안내 블록의 Notion 링크를 참고하세요.

기본 경로가 비어 있을 때의 fallback 순서(`vision_node.py` 기준):

```text
ROBOT_YOLO_MODEL (env) -> obb_best.pt -> best.pt (legacy) -> ~/.config/Ultralytics/yoloe-26l-seg.pt
ROBOT_POSE_MODEL (env) -> pose_best.pt
```

다른 위치의 모델을 직접 지정해서 vision_node를 실행하려면:

```bash
ROBOT_YOLO_MODEL=/path/to/obb_best.pt \
ROBOT_POSE_MODEL=/path/to/pose_best.pt \
ros2 run vision_node vision_node
```

`obb_best.pt` / `best.pt`를 쓰면 라벨 스키마는 자동으로 `sungyu_nut`이 됩니다. 다른 모델을 쓰면서 동일 스키마로 강제하고 싶을 때만 명시:

```bash
ROBOT_YOLO_LABEL_SCHEMA=sungyu_nut ros2 run vision_node vision_node
```

`sungyu_nut` 라벨 예시:

```text
R_T_N -> red triangle nut
B_H_N -> blue hexagon nut
Y_R_N -> yellow square nut
HAND  -> ignored
```

> 참고: `robot_web/server.py`에도 과거 호환용 `ROBOT_YOLO_MODEL` 경로 변수가 남아 있지만, 현재 detection 결과는 `vision_node`가 발행하는 `/vision/detected_objects`를 통해 들어옵니다. 모델 교체는 `vision_node` 쪽에서 합니다.

## 4. 실행 순서

### 터미널 1: 로봇 bringup

팀에서 사용하는 M0609 bringup을 실행합니다.

```bash
# 팀 bringup 명령 사용
```

### 터미널 2: RealSense 노드

팀에서 사용하는 RealSense 실행 명령을 사용합니다.

```bash
realsense
```

웹 서버는 기본적으로 아래 토픽을 구독합니다.

```text
/camera/camera/color/image_raw
/camera/camera/aligned_depth_to_color/image_raw
/camera/camera/color/camera_info
```

토픽명이 다르면 실행할 때 환경변수로 바꿀 수 있습니다.

```bash
ROBOT_COLOR_TOPIC=/actual/color/topic \
ROBOT_DEPTH_TOPIC=/actual/depth/topic \
ROBOT_CAMERA_INFO_TOPIC=/actual/camera_info/topic \
python3 server.py
```

### 터미널 3: 웹 서버

```bash
source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID

cd ~/doobE/src/robot_web
python3 server.py
```

브라우저 접속:

```text
http://127.0.0.1:8000
```

다른 노트북에서 접속하려면 같은 네트워크에서 서버 PC IP를 사용합니다.

```text
http://서버_PC_IP:8000
```

### 터미널 4: 로봇 액션 노드

단일 물체를 "잡아줘"로 집는 노드입니다.

안전 확인용 dry-run:

```bash
source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID

cd ~/doobE/src/robot_web
python3 robot_action_node.py
```

이 모드는 `DRY_RUN=True`라서 로봇이 움직이지 않고 좌표/pose 계산 로그만 확인합니다.

대상 위 approach 위치까지만 이동:

```bash
cd ~/doobE/src/robot_web
ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=0 python3 robot_action_node.py
```

실제 pick 실행:

```bash
cd ~/doobE/src/robot_web
ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 python3 robot_action_node.py
```

### 터미널 5: 정리/상자 이동 노드

여러 물체를 "정리해줘"로 상자/슬롯에 옮기는 노드입니다.

기본 dry-run:

```bash
source /opt/ros/humble/setup.bash
cd ~/doobE
source install/setup.bash
export ROS_DOMAIN_ID=본인_DOMAIN_ID

cd ~/doobE/src/robot_web
python3 robot_sort_node.py
```

Firebase 대신 팀원이 준 슬롯 좌표 JSON을 직접 쓰려면:

```bash
cd ~/doobE/src/robot_web
ROBOT_BIN_POSITIONS_JSON=/path/to/bin_positions.json python3 robot_sort_node.py
```

실제 sort/place 실행:

```bash
cd ~/doobE/src/robot_web
ROBOT_SORT_DRY_RUN=0 ROBOT_EXECUTE_SORT=1 ROBOT_BIN_POSITIONS_JSON=/path/to/bin_positions.json python3 robot_sort_node.py
```

속도를 낮춰 테스트하려면:

```bash
ROBOT_SORT_DRY_RUN=0 ROBOT_EXECUTE_SORT=1 \
ROBOT_SORT_VEL=10 ROBOT_SORT_ACC=10 \
ROBOT_BIN_POSITIONS_JSON=/path/to/bin_positions.json \
python3 robot_sort_node.py
```

## 5. 음성 명령 예시

웹 서버가 켜진 상태에서 말합니다.

```text
두비야
빨간 너트 잡아줘
```

모양까지 지정할 수 있습니다.

```text
두비야
빨간 삼각 너트 잡아줘
```

정리 명령:

```text
두비야
작업대 위 너트 전부 정리해줘
```

제외 조건도 command JSON에 들어오면 반영됩니다.

```text
두비야
빨간 사각 너트 빼고 정리해줘
```

대상만 말하면 로봇은 움직이지 않고 웹/TTS가 되묻습니다.

```text
두비야
빨간 너트
```

응답:

```text
어떻게 해드릴까요?
```

## 6. Pick 높이 보정

물체마다 잡기 좋은 높이가 다릅니다. 현재 기본 pick z offset은 `-30mm`입니다.

너트가 너무 깊게 잡히면 덜 내려가게 설정합니다.

```bash
cd ~/doobE/src/robot_web
ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 ROBOT_PICK_Z_OFFSET_MM=-10 python3 robot_action_node.py
```

추천 시작값:

```text
너트: -10mm ~ -15mm
볼트: -30mm 근처
```

값의 의미:

```text
-5   -> 덜 내려감
-10  -> 너트 추천 시작값
-30  -> 기존 기본값
-40  -> 더 깊게 내려감
```

## 7. 주요 ROS2 토픽

Vision 감지 결과:

```text
/vision/detected_objects
```

웹 서버가 내부 상태로 정규화해서 화면에 표시합니다.

로봇 타겟 후보:

```text
/robot/target_candidate
```

웹 서버가 음성 명령과 YOLO 결과를 매칭한 뒤 `robot_action_node.py`로 보내는 토픽입니다.

정리 작업:

```text
/robot/sort_task
```

웹 서버가 `sort` 명령과 현재 vision 데이터를 묶어서 `robot_sort_node.py`로 보내는 토픽입니다.

로봇 상태:

```text
/robot/status
```

로봇 액션 노드가 현재 상태를 웹 화면으로 보내는 토픽입니다.

## 8. 데이터 흐름

```text
Wake word
-> 5초 음성 녹음
-> STT
-> LLM command JSON
-> YOLO 감지 결과와 조건 매칭
-> "잡아/집어/가져" 의도 확인
-> /robot/target_candidate publish
-> robot_action_node.py
-> camera 좌표 또는 robot base 좌표 해석
-> approach / pick
-> /robot/status publish
-> 웹 UI + TTS + 자막 출력
```

정리 명령일 때:

```text
Wake word
-> STT
-> LLM command JSON(action=sort)
-> 현재 YOLO 감지 결과와 command를 /robot/sort_task로 publish
-> robot_sort_node.py
-> Firebase 또는 JSON에서 목적지 슬롯 좌표 조회
-> pick
-> place
-> /robot/status publish
-> 웹 UI + TTS + 자막 출력
```

자세한 통합 구조는 아래 문서를 참고합니다.

```text
robot_web/INTEGRATION_FLOW.md
```

## 9. 주의사항

- `.env` 파일은 GitHub에 올리지 않습니다.
- OpenAI API Key는 브라우저 `app.js`에 넣지 않습니다.
- `best.pt` 같은 모델 파일은 GitHub에 올리지 않습니다.
- 처음 실제 로봇 테스트는 반드시 `DRY_RUN=True`로 좌표를 먼저 확인합니다.
- 그 다음 `ROBOT_ENABLE_PICK=0`으로 approach 위치만 확인합니다.
- 마지막에 `ROBOT_ENABLE_PICK=1`로 실제 pick을 실행합니다.
- 정리 노드는 `ROBOT_SORT_DRY_RUN=0 ROBOT_EXECUTE_SORT=1`을 둘 다 켜야 실제로 움직입니다.
- 실제 로봇을 움직일 때는 주변을 비우고 낮은 속도로 먼저 테스트합니다.
- `ROS_DOMAIN_ID`는 팀원마다 다를 수 있으므로 본인 환경값을 사용합니다.

## 10. 실행 방법(협동 2 과정 기준) 

-roboton (alias)
-realsense (alias)
-python3 server.py
-ROBOT_SORT_DRY_RUN=0 ROBOT_EXECUTE_SORT=1 ROBOT_SORT_VEL=50 ROBOT_SORT_ACC=50 ROBOT_SORT_PICK_VEL=20 ROBOT_SORT_PICK_ACC=20 ROBOT_SORT_PICK_DESCEND_MM_NUT=-17  ROBOT_SORT_PICK_DESCEND_MM_BOLT=-30 ROBOT_SORT_PICK_DESCEND_MM_TOOL=-15 python3 robot_sort_node.py 
# 내부 값들은 보정을 위한 값들로 확정지은 후, 코드에 반영



