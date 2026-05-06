# stt

사용자 음성을 받아 **로봇 제어용 JSON 명령**으로 변환하는 패키지.

음성 → (OpenAI `gpt-4o-transcribe`) → 한국어 텍스트 → (OpenAI `gpt-4o`) → 구조화된 명령 dict

## 의존성

Python 3.10+ 기준.

```bash
pip install openai python-dotenv sounddevice soundfile numpy
```

시스템 패키지: `portaudio` (Ubuntu: `sudo apt install libportaudio2`) — `sounddevice`가 마이크 접근에 사용.

## API 키 설정

`stt/stt/.env` 파일에 OpenAI 키를 넣어야 합니다 (이 파일은 `.gitignore`에 의해 커밋되지 않음).

```
OPENAI_API_KEY=sk-...
```

## 단독 실행 (테스트)

마이크에서 음성 받아 → STT → 명령 파싱까지 end-to-end 확인:

```bash
python3 stt/stt_runner.py
```

흐름:
1. Enter → 녹음 시작
2. Enter → 녹음 종료
3. STT 결과 출력
4. 파싱된 최종 JSON 페이로드 출력

명령 파싱만 단독 테스트 (마이크 없이):

```bash
python3 stt/command_parser.py
```

내부에 더미 STT 텍스트가 들어있어 LLM 파싱 동작만 검증.

## 출력 계약 (JSON 스키마)

`command_parser.parse_command(raw_text: str) -> dict`가 반환하는 dict 구조:

```json
{
  "topic": "/system/command",
  "command_id": "cmd_1a2b",
  "raw_text": "사용자가 말한 원문",
  "action": "sort | clear | stop",
  "primary_criteria": "shape | color | null",
  "targets": ["bolt", "nut", "tool"],
  "destinations": {
    "square": "box_A",
    "...": "..."
  }
}
```

필드 의미:

| 필드 | 설명 |
|---|---|
| `topic` | **(미정 — 통합팀 결정 필요)** ROS2 토픽 이름. 현재 `/system/command` placeholder. |
| `command_id` | 명령 단위 고유 ID. `cmd_<uuid4 4hex>` 포맷. |
| `raw_text` | STT가 인식한 원문. 디버깅/로깅용. |
| `action` | `sort`(분류 정리), `clear`(특정 물건 치우기), `stop`(중지) 중 하나. |
| `primary_criteria` | 분류 기준. `shape` 또는 `color`. 없으면 `null`. |
| `targets` | 작업 대상. 카테고리(`bolt`/`nut`/`tool`) 또는 구체 라벨. |
| `destinations` | 분류 기준→박스 매핑. 단일 목적지나 해당없으면 `null`. |

라벨 규칙:
- 부품: `<색상>_<모양>_<종류>` (예: `red_hexagon_bolt`)
- 공구: `tool_<이름>` (예: `tool_wrench`)

박스 매핑:
- `primary_criteria == "shape"`: `{square: box_A, triangle: box_B, hexagon: box_C, cross: box_D, tool: toolbox_main}`
- `primary_criteria == "color"`: `{red: box_A, blue: box_B, green: box_C, yellow: box_D, tool: toolbox_main}`

## 통합 시 참고사항 (통합팀)

이 패키지는 현재 **순수 Python 스크립트** 형태로, ROS2 노드/publisher는 아직 포함되어 있지 않습니다. 통합 시점에 결정·구현해 주셔야 할 항목:

### 1. 토픽 이름 (미정)

현재 `payload["topic"]`은 `/system/command` placeholder. 시스템 토픽 트리 확정 후 [stt/command_parser.py](stt/command_parser.py)의 해당 문자열 한 줄을 수정하면 됩니다.

후보:
- `/stt/command` — 출처 기준 (다른 입력원과 namespace 분리)
- `/system/command` — 모든 명령 입력을 합치는 통합 토픽
- `/robot/command` — consumer 관점

### 2. 메시지 타입

두 가지 방식:

**(A) `std_msgs/String` + JSON 직렬화 (빠른 통합용)**
```python
from std_msgs.msg import String
msg = String()
msg.data = json.dumps(payload, ensure_ascii=False)
publisher.publish(msg)
```
Subscriber 쪽에서 `json.loads(msg.data)`로 풀어 사용.

**(B) Custom `.msg` 타입 (타입 안전, 정식)**
`integration` 패키지 등에 `Command.msg` 정의 후 빌드. 필드는 위 스키마와 1:1 매핑. 권장하지만 msg 빌드 사이클이 추가로 듭니다.

### 3. ROS2 노드 래핑 예시

`parse_command()`의 출력 계약은 그대로 두고, 얇은 publisher 노드만 새로 작성하면 됩니다:

```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import json
from stt.command_parser import parse_command
from stt.stt_runner import record_until_enter, transcribe

class SttNode(Node):
    def __init__(self):
        super().__init__("stt_node")
        self.pub = self.create_publisher(String, "/stt/command", 10)  # 토픽 확정 후 교체

    def run_once(self):
        audio, sr = record_until_enter()
        text = transcribe(audio, sr)
        payload = parse_command(text)
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.pub.publish(msg)
```

### 4. 트리거 방식 (미정)

현재 `stt_runner.py`는 **콘솔 Enter 입력**으로 녹음 시작/종료를 받습니다. 실제 운용 시에는:
- Wake word (`yun`팀 [wake_word_training/](../wake_word_training/) 패키지) 감지 시 자동 녹음 시작
- 일정 시간 무음 감지로 자동 종료 (VAD)

같은 식의 트리거로 교체 필요. `record_until_enter()` 함수만 갈아끼우면 됩니다.

### 5. 에러/예외 처리 (미정)

- LLM 응답이 스키마를 벗어나는 경우 (현재 검증 없음)
- 마이크 디바이스 미인식
- OpenAI API 실패/타임아웃

운용 환경 정책에 맞춰 통합 시점에 추가 필요.

## 파일 구조

```
stt/
├── README.md              # 이 문서
├── package.xml            # ROS2 패키지 메타데이터
├── setup.py
├── setup.cfg
├── resource/stt
├── stt/
│   ├── __init__.py
│   ├── command_parser.py  # LLM으로 텍스트→명령 dict 변환
│   ├── stt_runner.py      # 마이크→STT→파싱 end-to-end 실행
│   └── .env               # OpenAI 키 (gitignored)
└── test/
```

## 담당

sungyu (`sunq0726@gmail.com`)
