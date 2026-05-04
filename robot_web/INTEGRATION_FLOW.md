# Doob-E Robot Web 통합 흐름

이 문서는 `robot_web`이 sungyu 브랜치의 STT/LLM/Vision 구조와 어떻게 연결되는지 정리한 통합 메모입니다.

## 1. 전체 구조

```text
사용자 음성
  -> Wake Word(server.py)
  -> 5초 녹음(server.py)
  -> OpenAI STT(server.py)
  -> sungyu command_parser.py
  -> /system/command JSON
  -> server.py 내부 app state

RealSense + YOLO
  -> server.py 내부 YOLO 또는 외부 /vision/detected_objects
  -> Vision adapter(server.py)
  -> /vision/detected_objects 형식으로 정규화
  -> Web UI overlay + target selector

명령 + 비전 매칭
  -> 색상/모양/종류/exclude 조건으로 target 선택
  -> "잡아/집어/가져" 같은 pick 의도가 있을 때만 /robot/target_candidate publish
  -> robot_action_node.py
  -> 카메라 좌표 또는 로봇 base 좌표를 해석
  -> approach / pick 동작
```

## 2. 현재 통합된 부분

### STT/LLM

- `server.py`가 wake word 감지 후 음성을 녹음합니다.
- 녹음된 음성은 OpenAI STT로 transcript가 됩니다.
- transcript는 `Doob-E-sungyu/stt/stt/command_parser.py`의 `parse_command()`를 통해 command JSON으로 변환됩니다.
- command JSON은 `/system/command`와 같은 내부 상태로 들어갑니다.
- sungyu parser의 `exclude` 필드를 웹/서버 target 선택 로직이 이해합니다.

### Vision

`server.py`는 두 가지 비전 입력을 모두 받을 수 있습니다.

1. 서버 내부 YOLO
   - RealSense color/depth frame을 직접 받아 YOLO 추론
   - bbox, confidence, pixel, depth, camera XYZ를 생성
   - 좌표 단위는 기본 `mm`

2. 외부 ROS2 `/vision/detected_objects`
   - 팀원이 별도 vision node에서 publish하는 JSON
   - 누락된 `coordinate_frame`, `coordinate_unit`을 서버 adapter가 보완
   - sungyu식 라벨과 기존 텍스트 라벨을 모두 해석

지원 라벨 예시:

```text
red bolt          -> color=red, category=bolt
yellow square nut -> color=yellow, shape=square, category=nut
R_T_N             -> color=red, shape=triangle, category=nut
B_H_N             -> color=blue, shape=hexagon, category=nut
HAND              -> 무시
```

### Robot

- 웹 서버는 조건에 맞는 target을 찾더라도 바로 로봇을 움직이지 않습니다.
- 사용자가 “빨간 볼트”처럼 대상만 말하면 `target_preview` 상태가 되고 “어떻게 해드릴까요?”로 응답합니다.
- “빨간 볼트 잡아줘”, “집어줘”, “가져와”처럼 pick 의도가 있을 때만 `/robot/target_candidate`를 publish합니다.
- `robot_action_node.py`는 아래 두 좌표 입력을 모두 처리합니다.

```json
{
  "camera_coordinates": {"x": 101.1, "y": -4.8, "z": 198.0},
  "camera_unit": "mm"
}
```

```json
{
  "robot_base_coordinates": {"x": 438.781, "y": 82.934, "z": 342.477},
  "robot_base_unit": "mm"
}
```

## 3. 모델이 오면 바꿀 곳

### sungyu YOLOv8/OBB best.pt를 서버 내부 YOLO로 쓸 때

`robot_web/best.pt`로 파일을 넣어두면 기본 실행만 해도 이 모델을 우선 사용합니다.

```bash
cd /home/rokey/doobE/src/robot_web
python3 server.py
```

다른 위치의 모델을 직접 지정하고 싶을 때는 아래처럼 실행합니다.

```bash
cd /home/rokey/doobE/src/robot_web
ROBOT_YOLO_MODEL=/path/to/best.pt \
ROBOT_YOLO_SET_CLASSES=0 \
ROBOT_YOLO_LABEL_SCHEMA=sungyu_nut \
python3 server.py
```

- `ROBOT_YOLO_SET_CLASSES=0`: YOLOE 텍스트 클래스 지정 기능을 끕니다.
- `ROBOT_YOLO_LABEL_SCHEMA=sungyu_nut`: `R_T_N`, `B_H_N` 같은 sungyu 라벨을 사용한다는 표시입니다.
- OBB 모델도 bbox 외곽 사각형으로 웹 overlay가 표시됩니다.

### sungyu vision_module.py를 별도 노드로 쓰고 `/vision/detected_objects`를 publish할 때

sungyu `vision_module.py`는 좌표를 이미 로봇 base 좌표로 변환하는 구조입니다. 이 경우 서버를 아래처럼 켭니다.

```bash
cd /home/rokey/doobE/src/robot_web
ROBOT_EXTERNAL_VISION_COORDINATE_FRAME=robot_base \
ROBOT_EXTERNAL_VISION_COORDINATE_UNIT=mm \
python3 server.py
```

이 설정을 넣으면 웹 서버가 외부 vision 좌표를 다시 카메라 좌표로 오해해서 이중 변환하지 않습니다.

## 4. 기본 실행 순서

터미널 1: 웹 서버

```bash
cd /home/rokey/doobE/src/robot_web
python3 server.py
```

터미널 2: 로봇 액션 노드 dry-run

```bash
cd /home/rokey/doobE/src/robot_web
python3 robot_action_node.py
```

터미널 2: 실제 approach/pick

```bash
cd /home/rokey/doobE/src/robot_web
ROBOT_ACTION_DRY_RUN=0 ROBOT_ENABLE_PICK=1 python3 robot_action_node.py
```

브라우저:

```text
http://127.0.0.1:8000
```

## 5. 현재 의도적으로 남겨둔 부분

- 박스에 놓는 place 동작은 아직 `robot_action_node.py` 기본 경로에 넣지 않았습니다.
- sungyu `manage2/pick_place_module.py`는 sort/place 전체 시퀀스 구조가 있으므로, 실제 박스 좌표와 최종 제어팀 JSON이 확정되면 별도 sort executor로 붙이는 것이 좋습니다.
- 현재는 안전을 위해 “대상 선택 -> pick 의도 확인 -> 집기”까지만 직접 연결했습니다.
