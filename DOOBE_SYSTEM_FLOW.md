# DooB-E 전체 구조 흐름 설명

이 문서는 현재 `doobe_bringup/launch/all.launch.py`가 띄우는 ROS2 노드와,
각 노드가 어떤 토픽을 주고받는지, 그리고 SQL/PostgreSQL/Docker가 코드와
어떻게 붙어 있는지를 쉽게 이해하기 위한 지도입니다.

그림 파일: [doobe_system_flow.svg](doobe_system_flow.svg)

## 한 줄 요약

DooB-E는 "귀로 명령을 듣고, 눈으로 물체를 보고, 두뇌가 대상을 고른 뒤,
팔이 움직이고, 모든 과정을 웹 화면과 PostgreSQL 일기장에 기록하는" 로봇
시스템입니다.

## 초등학생 버전

로봇을 학교 청소 당번이라고 생각하면 쉽습니다.

- `wake_word_node`는 문지기입니다. "두비야"라는 말을 들으면 문을 엽니다.
- `stt_node`는 받아쓰기 선생님입니다. 사람 말을 글자로 바꾸고, "정리해줘",
  "빨간 볼트 잡아줘" 같은 주문표(`/system/command`)로 만듭니다.
- `vision_node`는 눈입니다. 카메라 사진을 보고 "빨간 볼트가 여기 있어요"라고
  물체 목록(`/vision/detected_objects`)을 말합니다.
- `target_selector_node`는 반장입니다. 주문표와 물체 목록을 비교해서 "이 물건을
  집어"(`/robot/target_candidate`) 또는 "이 물건들을 순서대로 정리해"
  (`/robot/sort_task`)라고 결정합니다.
- `robot_motion_node`는 팔입니다. 실제 Doosan M0609와 RG2 그리퍼를 움직이고,
  "움직이는 중", "집는 중", "완료" 같은 상태(`/robot/status`)를 알려줍니다.
- `web_bridge_node`는 칠판입니다. 현재 카메라, 명령, 로봇 상태를 웹 화면
  `http://localhost:8000`에 보여줍니다.
- `telemetry_node`는 일기 쓰는 친구입니다. 로봇이 말하고 움직인 기록을 PostgreSQL
  데이터베이스에 조용히 적습니다.
- Docker는 PostgreSQL/Adminer/Metabase를 담는 상자입니다. 로봇 제어 코드는
  호스트에서 돌고, 데이터베이스만 Docker 안에서 돕습니다.

## `all.launch.py`가 띄우는 것

`doobe_bringup/launch/all.launch.py`는 전체 시스템을 한 번에 켜는 스위치입니다.

| 순서 | 노드 | 기본 실행 여부 | 역할 |
|---|---|---|---|
| 1 | `wake_word_node` | `headless=false`일 때 | 마이크를 잡고 "두비야" 감지 후 5초 녹음 |
| 2 | `stt_node` | `headless=false`일 때 | 녹음 wav를 OpenAI STT/LLM에 보내 명령 JSON 생성 |
| 3 | `vision_node` | `headless=false`일 때 | RealSense + YOLO로 물체 감지 |
| 4 | `target_selector_node` | 항상 | 명령과 비전을 매칭해서 pick/sort 작업 생성 |
| 5 | `web_bridge_node` | 항상 | 웹 UI, MJPEG 카메라 스트림, 상태 API 제공 |
| 6 | `telemetry_node` | 항상 | ROS 토픽을 PostgreSQL에 기록 |
| 7 | `robot_motion_node` | 항상 | pick/sort 모션 실행, 상태 발행 |

중요 실행 옵션:

| launch 인자 | 기본값 | 뜻 |
|---|---:|---|
| `dry_run` | `true` | 실제 모터를 움직이지 않고 계획/상태만 확인 |
| `execute_pick` | `false` | 단발 pick에서 실제 집기까지 진행할지 |
| `execute_sort` | `false` | 정리 작업에서 실제 pick/place까지 진행할지 |
| `headless` | `false` | `true`면 마이크/STT/YOLO를 끄고 소프트웨어 흐름만 검증 |

## 전체 토픽 지도

| 토픽 | 발행하는 노드 | 받는 노드 | 쉽게 말하면 |
|---|---|---|---|
| `/voice/wake_word` | `wake_word_node` | `stt_node`, `web_bridge_node`, `telemetry_node` | "두비야 들었고, 녹음 파일은 여기야" |
| `/system/command` | `stt_node`, `web_bridge_node` | `target_selector_node`, `web_bridge_node`, `telemetry_node` | "사용자 명령을 JSON 주문표로 바꾼 것" |
| `/vision/detected_objects` | `vision_node` | `target_selector_node`, `web_bridge_node`, `telemetry_node` | "카메라가 본 물체 목록" |
| `/robot/target_candidate` | `target_selector_node` | `robot_motion_node`, `telemetry_node` | "단발로 이 물체 하나 집어" |
| `/robot/sort_task` | `target_selector_node` | `robot_motion_node`, `telemetry_node` | "여러 물체를 이 순서/조건으로 정리해" |
| `/robot/status` | `robot_motion_node` | `target_selector_node`, `web_bridge_node`, `telemetry_node` | "로봇이 지금 무엇을 하는 중인지" |
| `/camera/camera/color/image_raw` | RealSense 외부 노드 | `vision_node`, `web_bridge_node` | 컬러 카메라 사진 |
| `/camera/camera/aligned_depth_to_color/image_raw` | RealSense 외부 노드 | `vision_node`, `web_bridge_node` | 깊이 카메라 사진 |
| `/camera/camera/color/camera_info` | RealSense 외부 노드 | `vision_node`, `web_bridge_node` | 카메라 내부 파라미터 |
| `/dsr01/joint_states` | Doosan bringup | `web_bridge_node`, `telemetry_node` | 관절 상태/로봇 연결 확인 |
| `/dsr01/msg/robot_state` | Doosan bringup | `telemetry_node` | 로봇 블랙박스 상태 |
| `/dsr01/msg/robot_error` | Doosan bringup | `telemetry_node` | 로봇 에러 이벤트 |

## 대표 메시지 예시

`/voice/wake_word`:

```json
{
  "topic": "/voice/wake_word",
  "wake_word": "두비야",
  "audio_path": "/tmp/doobe_wake_abcd.wav",
  "duration_sec": 5.0
}
```

`/system/command`:

```json
{
  "topic": "/system/command",
  "command_id": "cmd_a1b2",
  "raw_text": "빨간 볼트 잡아줘",
  "action": "sort",
  "targets": ["bolt"],
  "exclude": [],
  "keep": []
}
```

주의: parser는 `action`을 `sort`로 줄 수 있어도, `target_selector_node`가
`raw_text` 안의 "잡", "집", "들어", "가져" 같은 단어를 보고 단발 pick으로
분기합니다.

`/vision/detected_objects`:

```json
{
  "topic": "/vision/detected_objects",
  "total_count": 1,
  "objects": [
    {
      "id": "red_bolt_001",
      "category": "bolt",
      "color": "red",
      "shape": null,
      "coordinates": {"x": 100.0, "y": -20.0, "z": 500.0}
    }
  ]
}
```

`/robot/status`:

```json
{
  "topic": "/robot/status",
  "state": "moving",
  "phase": "approach_path",
  "current_target_id": "red_bolt_001",
  "message": "빨간볼트 픽업 위치로 이동 중입니다.",
  "task_progress": {"current": 0, "total": 1}
}
```

## 실제 흐름 예시 1: "두비야, 빨간 볼트 잡아줘"

1. 사용자가 "두비야"라고 말합니다.
2. `wake_word_node`가 깨어나서 5초 동안 명령을 녹음합니다.
3. `/voice/wake_word`에 wav 파일 경로를 보냅니다.
4. `stt_node`가 wav를 읽고 OpenAI STT로 글자를 만듭니다.
5. `stt_node`가 GPT-4o command parser로 명령 JSON을 만들고 `/system/command`에 보냅니다.
6. `vision_node`는 계속 `/vision/detected_objects`에 물체 목록을 보내고 있습니다.
7. `target_selector_node`가 "빨간 볼트" 조건에 맞는 물체를 고릅니다.
8. `/robot/target_candidate`에 "이 빨간 볼트를 집어"라고 보냅니다.
9. `robot_motion_node`가 좌표를 로봇 base 좌표로 바꾸고 approach/pick 계획을 세웁니다.
10. `dry_run=true`면 움직이지 않고 상태만 냅니다. `dry_run=false`와 `execute_pick=true`면 실제로 움직입니다.
11. `robot_motion_node`가 `/robot/status`를 계속 발행합니다.
12. `web_bridge_node`는 화면에 보여주고, `telemetry_node`는 PostgreSQL에 기록합니다.

## 실제 흐름 예시 2: "두비야, 작업대 정리해줘"

1. 음성은 같은 방식으로 `/system/command`가 됩니다.
2. `target_selector_node`가 "정리" 명령이라고 판단합니다.
3. 최근 비전 프레임을 몇 장 모아서 흔들리는 YOLO 결과를 안정화합니다.
4. `keep` 규칙이 있으면, 예를 들어 "초록 볼트 2개 남기고" 같은 조건을 먼저 적용합니다.
5. 정리 대상 목록을 `/robot/sort_task`로 보냅니다.
6. `robot_motion_node`가 각 물체마다 `item_label`을 만듭니다.
7. `item_label`로 PostgreSQL `bin_positions` 테이블에서 놓을 위치를 찾습니다.
8. 물체를 하나씩 집고, 정해진 슬롯에 놓고, `/robot/status`로 진행률을 보냅니다.

## SQL과 Docker가 코드와 붙는 방식

SQL/Docker는 로봇을 직접 움직이는 주인공이 아니라, "기록장 + 목적지 좌표표"입니다.

### Docker가 켜는 서비스

`docker-compose.yml`은 아래 3개를 켭니다.

| 서비스 | 주소 | 역할 |
|---|---|---|
| `postgres` | `127.0.0.1:5432` | 실제 데이터베이스 |
| `adminer` | `http://127.0.0.1:8081` | DB 표를 직접 보는 관리 화면 |
| `metabase` | `http://127.0.0.1:3001` | 기록을 차트/대시보드로 보는 도구 |

PostgreSQL 컨테이너는 처음 켜질 때 `db/init/*.sql` 파일을 읽어서 표를 만듭니다.
`db/init/003_bin_positions.sql`은 정리 목적지 좌표도 미리 넣습니다.

기본 DB 주소:

```text
postgresql://doobe:doobe_dev@127.0.0.1:5432/doobe
```

코드는 이 주소를 `DOOBE_DB_URL` 환경변수로 바꿀 수 있습니다.

### SQL이 쓰이는 두 가지 핵심 경로

#### 1. 기록용: `telemetry_node` -> `DBWriter` -> PostgreSQL

`telemetry_node`는 아래 토픽들을 구독합니다.

- `/voice/wake_word`
- `/system/command`
- `/vision/detected_objects`
- `/robot/target_candidate`
- `/robot/sort_task`
- `/robot/status`
- `/dsr01/msg/robot_state`
- `/dsr01/msg/robot_error`
- `/dsr01/joint_states`

콜백에서 바로 SQL을 실행하지 않습니다. 대신 `DBWriter.put()`으로 큐에 넣습니다.
그 다음 별도 background thread가 50개씩 모아서 PostgreSQL에 넣습니다.

이 구조가 중요한 이유:

- ROS 콜백은 빨리 끝나야 로봇 흐름이 끊기지 않습니다.
- DB가 잠깐 느려져도 로봇 제어 토픽은 멈추면 안 됩니다.
- 큐가 꽉 차면 새 기록을 버리고 경고만 남깁니다. 로봇 동작은 계속 갑니다.

토픽과 SQL 테이블 매핑:

| ROS 입력 | SQL 테이블 | 담는 내용 |
|---|---|---|
| `/voice/wake_word` | `wake_word_events` | 깨운 말, 녹음 파일 경로, 녹음 길이 |
| `/system/command` | `interaction_events` | 원문 명령, 의도, 첫 target, raw JSON |
| `/vision/detected_objects` | `vision_events` | 감지 개수, 카테고리 배열, 전체 objects JSON |
| `/robot/target_candidate` | `target_candidate_events` | 단발 pick 대상 |
| `/robot/sort_task` | `sort_task_events` | 배치 정리 작업 전체 |
| `/robot/status` | `robot_status_events` | 로봇 상태/phase/진행률 |
| `/dsr01/msg/robot_state`, `/dsr01/joint_states` | `robot_telemetry` | 관절, TCP, 안전 정지 여부 |
| `/dsr01/msg/robot_error` | `robot_error_events` | Doosan 에러 코드와 메시지 |

#### 2. 목적지 좌표용: `robot_motion_node` -> PostgreSQL `bin_positions`

정리 작업에서 로봇은 "빨간 볼트는 어디에 놓지?"를 알아야 합니다.

이때 `robot_motion_node`는 물체 정보를 `item_label`로 바꿉니다.

| 물체 | `item_label` 예시 |
|---|---|
| 빨간 볼트 | `R_Z_B` |
| 파란 사각 너트 | `B_R_N` |
| 초록 육각 너트 | `G_H_N` |
| 망치 | `H` |
| 드라이버 | `D` |

그 다음 SQL에서 이렇게 읽습니다.

```sql
SELECT item_label, x, y, z, a, b, c
FROM bin_positions
ORDER BY item_label;
```

각 row는 `[x, y, z, a, b, c]` 6개 값의 로봇 drop pose가 됩니다.

`robot_motion_node`의 좌표 로딩 우선순위:

1. `ROBOT_BIN_POSITIONS_JSON`이 있으면 로컬 JSON 사용
2. PostgreSQL `bin_positions` 사용
3. 실패하면 Firebase fallback 사용

즉 PostgreSQL이 이상적 기본 경로이고, 로봇을 멈추지 않기 위한 예비 경로로
Firebase가 아직 남아 있습니다.

## 파일별 역할 요약

| 경로 | 역할 |
|---|---|
| `doobe_bringup/launch/all.launch.py` | 전체 노드 launch |
| `doobe_bringup/launch/software_only.launch.py` | 하드웨어 없이 target/web/telemetry만 검증 |
| `doobe_bringup/doobe_bringup/smoke_test.py` | `/system/command`와 `/vision`을 가짜로 넣어 토픽 wire 검사 |
| `doobe_bringup/doobe_bringup/robot_home.py` | 강제 종료 후 안전 home 복귀 유틸 |
| `common/common/doobe_node.py` | JSON pub/sub 공통 베이스 |
| `common/common/interfaces.py` | `/vision`, `/system`, `/robot`, `/voice` JSON dataclass |
| `common/common/object_selector.py` | `red_bolt`, `tool_hammer` 같은 selector 매칭 |
| `common/common/coord_transform.py` | 카메라 좌표 -> 로봇 base 좌표 변환 |
| `wake_word_node/wake_word_node/wake_word_node.py` | wake word 감지, wav 저장, `/voice/wake_word` 발행 |
| `stt_node/stt_node/stt_node.py` | wav -> OpenAI STT -> command parser -> `/system/command` |
| `stt_node/stt_node/command_parser.py` | 한국어 명령을 GPT-4o로 구조화 JSON 변환 |
| `vision_node/vision_node/vision_node.py` | RealSense + YOLO/pose/keypoint -> `/vision/detected_objects` |
| `vision_node/vision_node/label_parser.py` | YOLO class label을 color/shape/category/name으로 해석 |
| `vision_node/vision_node/keypoint_utils.py` | 도구 keypoint로 잡을 지점과 방향 계산 |
| `target_selector_node/target_selector_node/target_selector_node.py` | 명령과 비전 매칭, pick/sort 분기 |
| `target_selector_node/target_selector_node/vision_history.py` | 최근 비전 프레임 안정화 |
| `target_selector_node/target_selector_node/keep_selection.py` | "N개 남기고" 규칙 처리 |
| `target_selector_node/target_selector_node/target_payload.py` | `/robot/target_candidate` payload 생성 |
| `target_selector_node/target_selector_node/sort_payload.py` | `/robot/sort_task` payload 생성 |
| `robot_motion_node/robot_motion_node/robot_motion_node.py` | Doosan/RG2 실제 모션 owner, SQL 목적지 좌표 조회 |
| `web_bridge_node/web_bridge_node/web_bridge_node.py` | 웹 UI 상태, 카메라 MJPEG, 수동 명령 주입 |
| `web_bridge_node/web_bridge_node/http_handler.py` | `/api/status`, `/api/command`, `/api/tts`, MJPEG HTTP 처리 |
| `web_bridge_node/web_bridge_node/static/*` | 브라우저 UI |
| `telemetry_node/telemetry_node/telemetry_node.py` | ROS 토픽을 SQL row로 변환 |
| `telemetry_node/telemetry_node/db_writer.py` | 큐/배치/재시도 방식 PostgreSQL writer |
| `db/init/*.sql` | PostgreSQL 테이블 생성과 초기 `bin_positions` seed |
| `docker-compose.yml` | PostgreSQL/Adminer/Metabase 컨테이너 실행 |
| `robot_web/server.py` | 예전 monolith reference. 현재 `all.launch.py` 런타임 주 경로는 아님 |
| `wake_word_training/` | wake word 모델 학습/샘플 데이터 |
| `calibration/T_gripper2camera.npy` | 카메라 좌표를 로봇 좌표로 바꾸는 캘리브레이션 행렬 |

## 외워야 할 핵심

1. 로봇의 실시간 흐름은 ROS2 토픽이 담당합니다.
2. PostgreSQL은 기록과 목적지 좌표표를 담당합니다.
3. Docker는 PostgreSQL/Adminer/Metabase만 담고, 하드웨어 ROS2 노드는 호스트에서 돕니다.
4. `telemetry_node`는 구독만 하는 사이드카입니다. DB가 느려도 로봇 제어를 막지 않게 설계되어 있습니다.
5. `robot_motion_node`는 정리 목적지 좌표를 SQL `bin_positions`에서 읽습니다.
