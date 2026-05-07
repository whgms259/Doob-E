# Doob-E 실행 가이드 (팀 시연용)

이 문서는 팀원이 처음 받았을 때 가장 빠르게 실행할 수 있도록 정리한 체크리스트입니다.

## 1. 받아야 하는 비공개 파일

레포에 안 올라가는 파일들. 작성자(@blackCat9646)에게 받아서 아래 위치에 두세요.

| 파일 | 위치 | 용도 |
|---|---|---|
| `.env` (`OPENAI_API_KEY=...`) | `Doob-E-sungyu/stt/stt/.env` | STT/LLM/TTS 호출 |
| `.env` (`OPENAI_API_KEY=...`) | `robot_web/.env` 또는 `~/.bashrc` | 서버 측 STT/TTS |
| `serviceAccountKey.json` | `robot_web/` 또는 환경변수 `FIREBASE_CREDENTIAL`로 지정 | Firebase 슬롯 좌표 조회 |
| `T_gripper2camera.npy` | `~/corecode/Calibration_Tutorial/` (또는 env로 지정) | 카메라→로봇 base 좌표 변환 |
| `best.pt` (YOLOv8 OBB) | `robot_web/best.pt` | 객체/공구 감지 모델 |
| `models/doobE.pkl` | `Doob-E-yun/wake_word_training/models/doobE.pkl` | 웨이크워드 분류기 (server.py가 자동 로드) |

> `.gitignore`에 다 들어있으니 실수로 커밋될 일은 없습니다.

## 2. 시스템 의존성

Ubuntu 22.04 + ROS2 Humble 가정.

```bash
# Python 패키지 (한 번만)
pip install ultralytics opencv-python numpy scipy openai openwakeword \
            sounddevice pyaudio firebase-admin python-dotenv joblib

# Doosan SDK (DSR_ROBOT2, DR_common2)는 두산 공식 패키지를 별도로 설치
# OnRobot RG2 그리퍼 모듈도 별도 설치
```

## 3. 하드웨어 연결 체크

- 로봇 이더넷 케이블 → 로봇 컨트롤러 → 노트북
- RealSense USB → 노트북
- USB 마이크 → 노트북

마이크 디바이스 인덱스 확인:
```bash
python3 -c "import sounddevice as sd; print(sd.query_devices())"
```
원하는 마이크 인덱스를 환경변수로:
```bash
export ROBOT_WAKE_WORD_DEVICE=10  # 자기 환경의 인덱스
export ROBOT_STT_DEVICE=10
```

## 4. 실행 (4 터미널)

### 터미널 1 — 로봇 브링업
```bash
# 평소 쓰는 두산 브링업 (예시)
ros2 launch dsr_bringup2 dsr_bringup2.launch.py mode:=real model:=m0609 host:=192.168.137.100
```

### 터미널 2 — RealSense
```bash
ros2 launch realsense2_camera rs_launch.py \
    enable_color:=true enable_depth:=true align_depth.enable:=true
```

### 터미널 3 — 웹 서버 (마이크/STT/LLM/YOLO 통합)
```bash
cd ~/doobE/src/robot_web && python3 server.py
```

부팅 로그에서 다음 확인:
- `Wake word listening: '두비야' device=N threshold=0.5` ← 마이크 정상
- `YOLO: enabled (./best.pt)` ← 모델 로드 정상
- `STT: enabled` ← OpenAI 키 정상

### 터미널 4 — 정리 노드 (dry-run으로 시작)
```bash
cd ~/doobE/src/robot_web && \
ROBOT_SORT_DRY_RUN=1 ROBOT_EXECUTE_SORT=0 \
python3 robot_sort_node.py
```

부팅 로그에서:
- `Loaded bin positions from firebase: [R_Z_B, R_R_N, ...]` ← Firebase 정상
- `Calibration: /home/.../T_gripper2camera.npy` ← 캘리브 파일 잡힘

> 브라우저: `http://127.0.0.1:8000`

## 5. dry-run으로 시나리오 검증

음성으로 다음 4가지 시도. 콘솔 로그에 `Plan 1/N: ...`, `OBB yaw applied: ...` 떠야 정상.

| 발화 | 기대 동작 |
|---|---|
| "**두비야 → 작업대 전부 정리해줘**" | 너트·볼트·공구 전부 plan에 포함 |
| "**두비야 → 볼트 빼고 정리해줘**" | 너트·공구만 plan |
| "**두비야 → 빨간 너트 빼고 정리해줘**" | 빨간 너트 제외, 나머지 plan |
| "**두비야 → 빨간 볼트 2개 남기고 정리해줘**" | 빨간 볼트 1개만 있으면 모달 팝업 → 1개 추가하면 자동 시작 |

## 6. 실로봇 모드로 전환

dry-run에서 의도한 plan이 나오면, 터미널 4를 다음으로 재시작:

```bash
cd ~/doobE/src/robot_web && \
ROBOT_SORT_DRY_RUN=0 \
ROBOT_EXECUTE_SORT=1 \
ROBOT_SORT_VEL=10 ROBOT_SORT_ACC=10 \
ROBOT_SORT_PICK_VEL=8 ROBOT_SORT_PICK_ACC=8 \
ROBOT_SORT_PICK_DESCEND_MM_NUT=-18 \
ROBOT_SORT_PICK_DESCEND_MM_BOLT=-18 \
ROBOT_SORT_PICK_DESCEND_MM_TOOL=-28 \
python3 robot_sort_node.py
```

> **비상정지 손에 두기**. 첫 시도는 단일 객체로 시작하고 점진적으로 늘리세요.

## 7. 자주 마주치는 트러블

| 증상 | 원인 / 해결 |
|---|---|
| "두비야"에 반응 안 함 | 마이크 device 인덱스 틀림. `python3 -c "import sounddevice as sd; print(sd.query_devices())"` 로 확인 후 `ROBOT_WAKE_WORD_DEVICE` 재설정 |
| sort_node가 `Received sort task` 후 침묵 | 로봇 브링업이 안 떠있거나 응답 없음. `ros2 node list \| grep dsr` 확인 |
| sort 명령했는데 모달이 자꾸 뜸 | LLM이 `keep` 필드를 잘못 채우는 경우. 서버 콘솔의 LLM JSON 확인 |
| 그리퍼가 허공에서 닫힘 | 깊이 측정 실패. 객체를 카메라 시야 중앙으로 이동, 그림자/반사 줄이기 |
| 망치가 슬롯에 180° 어긋나게 놓임 | OBB 모호성. `ROBOT_OBB_TOOL_FLIP_180=hammer python3 server.py` 로 보정 |
| `Robot: Offline` / `Depth Camera: Offline` HUD | 해당 노드 종료됐거나 토픽 안 들어옴. `ros2 topic hz /joint_states`, `ros2 topic hz /camera/camera/depth/image_rect_raw` 확인 |

## 8. 주요 환경변수 빠른 참조

```bash
# 비전 안정화 (게이트가 너무 빡세서 객체 누락되면 완화)
ROBOT_VISION_STABLE_RATIO=0.3      # 기본 0.5
ROBOT_VISION_HISTORY_SECONDS=2.0   # 기본 2.5

# OBB 그리퍼 회전 (마운팅 보정)
ROBOT_OBB_YAW_OFFSET_DEG=0         # 시각적으로 손목이 90° 어긋나면 90 또는 -90
ROBOT_OBB_TOOL_FLIP_180=hammer     # 항상 180° 어긋나는 도구를 콤마로

# 픽업 깊이 (카테고리별)
ROBOT_SORT_PICK_DESCEND_MM_NUT=-18
ROBOT_SORT_PICK_DESCEND_MM_BOLT=-18
ROBOT_SORT_PICK_DESCEND_MM_TOOL=-28

# 디버그 스냅샷 위치 (sort 트리거 시 jpg 저장)
ROBOT_SORT_SNAPSHOT_DIR=~/doobE/src/robot_web/snapshots
```

전체 환경변수는 `server.py`, `robot_sort_node.py` 상단의 `os.environ.get` 부분 참고.

## 9. 알려진 한계

- 음성 "정지"가 진행 중인 sort plan을 즉시 중단시키지 못함 (pending 상태만 해소)
  → 즉시 멈춤이 필요하면 **물리 비상정지 버튼** 사용
- 모델 학습 범위 밖 색상/모양은 무해한 no-op (`yellow_*`, `triangle_*`)
- OBB 180° 모호성: 망치/드라이버 등 비대칭 도구는 슬롯 방향이 가끔 뒤집힘
