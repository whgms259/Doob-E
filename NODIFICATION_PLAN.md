# DooB-E 노드화 작업 계획

`robot_web/server.py` 모놀리스(1977줄)를 ROS2 노드 6개로 분할. **팀 병렬화 + OOP 골격 정비 + 인터페이스 규약 준수**가 목적.

- 작업 브랜치: `sh_integration_node` (origin/sh_integration_catch에서 분기)
- 인터페이스 규약: [INTERFACES.md](INTERFACES.md) (Single Source of Truth)
- 참조 도표: `~/doobE/system_architecture_v4.svg` (현재 상태) / `v5_target.svg` (예외처리 반영 목표)
- 예외처리(긴급정지·safety·collision recovery)는 본 계획 범위 밖 — 별도 작업

---

## 1. 설계 원칙

지도교수 OOP 조언 반영:

**A. 클래스 분리** — `server.py`의 1977줄짜리 함수 더미 → 한 노드 = 한 클래스.

**B. 상속** — 모든 ROS2 노드가 공통으로 갖는 기능(JSON 토픽 publish/subscribe, 로깅, status emit)을 베이스 클래스 `DoobENode`로 추출. 각 노드는 이걸 상속해서 자기 행동만 구현.

**C. `StatusEmitter` 패턴 재사용** — 성선규가 README 4절에서 이미 설계한 `StatusEmitter(channel=...)` 클래스를 베이스에 흡수. action/sort 노드의 `publish_status()` 중복도 이걸로 통일.

**D. 인터페이스 강제** — Interface 1·2·3 JSON 형식을 `common/interfaces.py`에 dataclass로 박아두고, publish 시 검증을 거치게 함. 팀이 형식 깨뜨릴 길 자체를 막음.

---

## 2. 목표 구조

```
src/
├── common/                                     ← 신규. 공용 토대 (Phase 0)
│   ├── doobe_node.py        DoobENode(rclpy.Node) 베이스
│   ├── interfaces.py        VisionData / Command / RobotStatus dataclass
│   ├── status_emitter.py    StatusEmitter (sungyu 패턴 흡수, action/sort 공용)
│   ├── object_selector.py   parse_object_selector, object_is_excluded (3중 중복 제거)
│   └── coord_transform.py   cam_to_base, coordinates_to_mm (action/sort 중복 제거)
│
├── wake_word_node/          ← 노드 1 — 옥윤정 (통합, wake_word_training 원작자)
│   └── wake_word_node.py    WakeWordNode(DoobENode)  publish: /voice/wake_word
│
├── stt_node/                ← 노드 2 — 성선규 (PM, Doob-E-sungyu/stt 원작자)
│   └── stt_node.py          STTNode(DoobENode)  sub: /voice/wake_word, pub: /system/command
│
├── vision_node/             ← 노드 3 — 황인규·김덕영 (비전)
│   └── vision_node.py       VisionNode(DoobENode)  sub: /camera/*, pub: /vision/detected_objects
│
├── target_selector_node/    ← 노드 4 — 성선규 (PM, 매칭 로직 중앙)
│   └── target_selector_node.py  TargetSelectorNode(DoobENode)
│                            sub: /system/command + /vision/detected_objects
│                            pub: /robot/target_candidate or /robot/sort_task
│
├── web_bridge/              ← 노드 5 — 박성현 (UI/통합)
│   ├── web_bridge_node.py   WebBridgeNode(DoobENode) — APP_STATE + HTTPServer
│   ├── index.html / app.js / style.css   (그대로 이동)
│
├── robot_web/               ← 단계적 폐기. server.py 비워가면서 마지막에 삭제
│
└── (그대로 유지) ← 한인희 (모션·티칭) — 동작 로직 변경 없이 베이스 클래스만 전환
    ├── robot_action_node.py   class RobotActionNode(DoobENode)
    └── robot_sort_node.py     class RobotSortNode(DoobENode)
```

**핵심**: 6개 노드가 인터페이스 1·2·3·dialog로만 통신. **한 사람이 한 노드만 들고 작업 가능** = 진짜 병렬화.

---

## 3. 팀 담당자 매핑

| 영역 | 담당 | 비고 |
|---|---|---|
| Phase 0 — `common/` 베이스 + 유틸 추출 | **성선규** (PM) | 직렬. 다른 작업의 차단점 |
| 노드 1.1 `wake_word_node` | **옥윤정** (통합) | `Doob-E-yun/wake_word_training/wakeup_word.py` 원작자 |
| 노드 1.2 `stt_node` | **성선규** (PM) | `Doob-E-sungyu/stt/` 원작자 |
| 노드 1.3 `vision_node` | **황인규·김덕영** (비전) | server.py의 YOLO + RealSense + label parser 추출. 둘이 협업 또는 분담 |
| 노드 1.4 `target_selector_node` | **성선규** (PM) | command×vision 매칭 로직 중앙 |
| 노드 1.5 `web_bridge_node` | **박성현** (UI/통합) | server.py HTTP + APP_STATE 부분 + 기존 UI 자산 이전 |
| 노드 1.6 action/sort 노드 상속 전환 | **한인희** (모션·티칭) | 동작 변경 없음. 베이스 클래스만 `Node` → `DoobENode`로 |
| Phase 2 — 통합 검증 (launch + dry-run) | **옥윤정·박성현** (통합) | rqt_graph 검증 + 골든패스 |
| Phase 3 — 문서·정리 | **성선규** (PM) | INTERFACES / README / 도표 갱신, server.py 폐기 |

> 비전 분담 제안 (황인규·김덕영 합의):
> - 황인규: YOLO 추론 + label parser + OBB 처리
> - 김덕영: RealSense bridge + vision adapter (외부 vision 호환)
> - 또는 한 명 메인 + 한 명 리뷰. 두 분 합의로 결정.

---

## 4. Phase별 계획 + 소요시간

> 1인 평균 시간 기준. 병렬 가능 항목은 wall-clock 단축됨.

### Phase 0 — 공용 토대 (성선규 단독, 직렬) · **3~5h**

`common/` 패키지를 만들고 베이스 클래스 + 공용 유틸을 분리. 이 phase가 끝나야 다른 사람들이 1.x 작업 시작 가능 (의존성 차단점).

| 작업 | 추출 출처 | 시간 |
|---|---|---|
| `DoobENode` 베이스 클래스 (publish_json, subscribe_json, emit_status) | 신규 작성 + sungyu StatusEmitter 흡수 | 1.5h |
| `interfaces.py` dataclass + Interface 1·2·3 검증 함수 | INTERFACES.md 규약 그대로 | 1h |
| `object_selector.py` 추출 | server.py·sort_node 중복 → 1곳 | 1h |
| `coord_transform.py` 추출 | action_node·sort_node 중복 → 1곳 | 0.5h |
| 단위 테스트 (`exclude` 파싱 / 좌표 변환) | 신규 | 1h |

### Phase 1 — 노드 분리 (Phase 0 후 5인 병렬 가능) · **wall-clock 5~8h, 직렬이면 19~29h**

| # | 노드 | 작업 내용 | 추출 줄수 | 시간 | 담당 |
|---|---|---|---|---|---|
| 1.1 | wake_word_node | `Doob-E-yun/wake_word_training/wakeup_word.py`를 import하는 ROS2 노드로 승격 | ~150줄 | 2~3h | 옥윤정 |
| 1.2 | stt_node | `Doob-E-sungyu/stt/stt/{stt_runner,command_parser}.py`에 노드 진입점 추가 | ~250줄 | 3~4h | 성선규 |
| 1.3 | vision_node | server.py의 YOLO + `parse_detection_label` + RealSense bridge + 외부 vision adapter 흡수 | ~600줄 (가장 큼) | 5~8h | 황인규·김덕영 |
| 1.4 | target_selector_node | server.py의 매칭 로직 전부 (`select_command_target`, `make_target_candidate`, `make_sort_task`, `make_stable_sort_vision`) | ~500줄 (로직 빡셈) | 5~8h | 성선규 |
| 1.5 | web_bridge_node | server.py의 HTTPServer + APP_STATE + 콜백. 토픽 5개 sub만 하고 HTTP로 노출 | ~350줄 | 3~4h | 박성현 |
| 1.6 | action·sort 상속 전환 | `class ...(Node)` → `class ...(DoobENode)`. 좌표/유틸 import 교체. 실제 동작 로직은 손대지 않음 | 변경 ~30줄 | 1~2h | 한인희 |

### Phase 2 — 통합 검증 (옥윤정·박성현) · **4~6h**

- `bringup.launch.py` 작성 — 6개 노드 동시 실행
- `rqt_graph`로 토픽 연결 시각 확인
- 골든 패스 dry-run: 마이크 발화 → wake → STT → command → vision 매칭 → action/sort_task publish → status가 web UI까지 도달
- INTERFACES.md 인터페이스 규약 cross-check

### Phase 3 — 문서·정리 (성선규) · **2~3h**

- `robot_web/server.py` 제거 (또는 deprecated 디렉토리로 이동)
- `INTEGRATION_FLOW.md` 새 구조로 갱신
- README에 "노드 6개 + 인터페이스 4개" 도표 추가
- system_architecture v6 도표 갱신 (노드화 반영)

---

## 5. 총 소요시간

| 시나리오 | 시간 |
|---|---|
| **혼자 직렬** (성선규 1인) | 28~43h ≈ 4~6일 |
| **6인 병렬** (Phase 0만 직렬, 1.x 동시) | 14~22h ≈ 2~3일 |
| **현실적** (성선규 주도 + 다른 사람들 자기 영역 작업) | **3~4일** |

---

## 6. 작업 진입 순서

1. **Phase 0 먼저** — 무조건 직렬. 이게 안 되면 다른 사람들이 시작할 수 없음. (성선규)
2. Phase 1에서 가장 작은 1.6(한인희, 상속 전환)을 가장 먼저 완료해서 **공용 토대 동작 검증**.
3. 이후 1.1·1.2·1.3·1.4·1.5를 병렬 분배. 가장 무거운 1.3·1.4가 먼저 시작.
4. 모두 모이면 Phase 2 통합.

---

## 7. 합의 결정사항

### ✅ 닫힌 결정

| 항목 | 결정 | 근거 |
|---|---|---|
| Interface 2 `keep` 필드 | 정식 채택 | 통합팀 sh_integration_catch 푸시 반영 |
| Interface 3 state enum | strict 5종 (idle/moving/picking/placing/error) + `phase`(자유) + `error`(구조체) + dialog 분리 | INTERFACES.md 부록 A의 매핑으로 통합팀 의도 무손실 보존 |

### 🟡 남은 결정 (Phase 0 시작 전)

| 항목 | 옵션 | 추천 |
|---|---|---|
| 공용 패키지 위치 | `src/common/` 신규 vs `src/Doob-E-sungyu/common/` 산하 | `src/common/` — 한 사람 소유가 아닌 공용 자산 |
| 마이크 단일 인스턴스 | wake_word_node가 점유 + STT 시 양보 / wake가 raw audio도 publish하고 stt가 받기 | **후자**: `/voice/audio_chunk` 또는 wake 메시지에 audio path 첨부. wake_word_node가 마이크 단독 점유. 1.1·1.2 인터페이스 합의 1회 필요 |
| APP_STATE 위치 | web_bridge_node 안 / 별도 state aggregator 노드 | **전자**: 노드 수 최소화. UI에 상태 노출하는 게 STATE의 유일한 용도이니 web_bridge 안에 두면 깔끔 |
| `server.py` 처리 | Phase 1 끝나면 즉시 삭제 / Phase 2 통합 검증 후 삭제 | **후자**: 검증 끝까지 reference로 유지 |

---

## 8. 위험 요소

- **남은 합의 결정 4건이 작업 시작 전에 닫혀야 함** — 특히 마이크 점유 방식. 안 닫히면 1.1·1.2에서 재작업 발생.
- **vision_node(1.3)와 target_selector_node(1.4)는 추출 줄수가 크고 server.py 내부 의존이 얽혀 있음** — Phase 0의 `object_selector.py`를 충분히 갖추지 않으면 이 단계에서 시간이 1.5배 늘어남.
- **외부 ROS2 노드(`/camera/*`, `/dsr01/*`)에 대한 의존은 변하지 않음** — 노드화는 *내부 모놀리스 분해*이지 외부 의존성 정리는 아님.
- **action_node/sort_node는 실로봇 테스트와 묶여 있음** — 한인희의 1.6 전환에서 동작 로직을 절대 손대지 말 것. 베이스 클래스 + import만 교체.

---

## 9. 참조 문서

- [INTERFACES.md](INTERFACES.md) — Interface 1·2·3 + dialog 정식 규약 (SSOT)
- `~/doobE/system_architecture_v4.svg` — 현재 모놀리스 상태 도표
- `~/doobE/system_architecture_v5_target.svg` — 예외처리 반영 후 목표 도표 (본 계획 범위 밖)
- [robot_web/INTEGRATION_FLOW.md](robot_web/INTEGRATION_FLOW.md) — 현재 통합 흐름 (Phase 3에서 갱신 예정)

---

## 부록 — 변경 이력

- **2026-05-07** — 초안 작성. 계획 + 팀 담당자 매핑 + Phase별 소요시간 + 합의 결정사항 정리.
