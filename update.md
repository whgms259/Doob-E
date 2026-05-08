# DooB-E 업데이트 내역 — Keypoint 기반 도구 인식·정렬

원본 `Doob-E-main`(노드화 직후 상태) ↔ 현재 상태 비교. 작업 범위: **사용자 학습 모델(Doob-E6-Object, Doob-E6-Keypoint) 통합 + 도구 그립 위치·방향 keypoint화 + 보관함에서도 도구 자세 유지**.

---

## 1. 큰 변화 (요약)

| # | 변화 | Before | After |
|---|---|---|---|
| 1 | **비전 파이프라인 이중화** | OBB 모델 단일 추론 (18 클래스 전부) | OBB(전체 18 클래스) + Pose(도구 5종 + 4 keypoint) **동시 추론**, 도구는 IoU 매칭으로 두 결과 병합 (OBB 회전 bbox + Pose keypoint 모두 보유) |
| 2 | **도구 그립 위치** | bbox 중심 (도구 한가운데) | **도구별 keypoint 기반 지점** (Hammer 손잡이 70%, Pliers 피벗 등) |
| 3 | **도구 잡을 때 wrist 방향** | 현재 자세 유지 (회전 안 함) | **작업 끝(tip)이 로봇 base +Y를 향하도록 wrist 자동 회전** |
| 4 | **정리 명령 시 도구 자세** | 박스가 정의한 rz로 wrist 회전 → 도구 방향 무시 | **도구는 박스 rz 무시**, pick 시 정렬한 +Y 자세를 박스 안까지 유지 |

**결과**: "두비야 망치 잡아줘" → 망치 손잡이 70% 지점을 잡고 작업끝이 +Y로 정렬된 채 들림. "정리해줘" → 도구는 +Y 자세 유지한 채 보관함에 들어감. 너트·볼트 동작은 **변화 없음**.

---

## 2. 자잘한 변화

### 2.1 신규 환경변수 (총 11개, 모두 선택)
```bash
# Pose 모델 제어
ROBOT_POSE_ENABLED=1
ROBOT_POSE_MODEL=<path>                          # 기본: vision_node/models/pose_best.pt
ROBOT_POSE_KPT_VISIBILITY_THRESHOLD=0.5

# 도구별 grip 비율 (kpt0↔kpt1/jaw 사이)
ROBOT_HAMMER_GRIP_RATIO=0.7    # 헤드 쪽 70%
ROBOT_DRIVER_GRIP_RATIO=0.7    # silver tip 쪽 70%
ROBOT_MONKEY_GRIP_RATIO=0.4    # 손잡이 중간
ROBOT_BOX_END_GRIP_RATIO=0.5   # 양 ring 정중앙

# Keypoint 기반 wrist yaw
ROBOT_KEYPOINT_YAW_ENABLED=1
ROBOT_KEYPOINT_FINGER_OFFSET_DEG=0.0   # 그리퍼 마운팅 캘리브
ROBOT_KEYPOINT_MAX_DELTA_DEG=180.0

# OBB ↔ Pose 도구 매칭 (vision_node 내부)
ROBOT_POSE_OBB_IOU_THRESHOLD=0.3       # 같은 도구로 간주하는 IoU 임계
```

### 2.2 신규 JSON 필드

**`/vision/detected_objects` 의 도구 객체 (OBB+Pose 병합 후):**
```json
{
  "category": "tool",
  "name": "hammer",
  "bbox": {                                  // ← OBB 제공 (회전 bbox 그대로)
    "mode": "obb",
    "angle_deg": 23.4,
    "points": [...],
    "obb_w": 180.5, "obb_h": 45.2
  },
  "coordinates": {...},                       // OBB bbox 중심 (UI/일반용)
  "grasp_yaw_offset_deg": 113.4,             // OBB 기반 그리퍼 yaw (fallback용)
  "keypoints": [                              // ← Pose 제공 (매칭됐을 때만)
    {"index":0, "pixel":{...}, "v":0.92, "coordinates":{...}, "depth_mm":...},
    ...
  ],
  "pose_iou": 0.86,                          // ← OBB↔Pose 매칭 품질
  "pose_confidence": 0.85,                   // ← Pose 모델 confidence
  "grasp_pixel": {...},                      // ← Pose 기반
  "grasp_coordinates": {...},                // ← Pose 기반: 손잡이 70% 지점
  "grasp_depth_mm": ...,
  "keypoint_direction": {                    // ← Pose 기반: 방향성
    "start_pixel":{...}, "end_pixel":{...},
    "start_camera":{...}, "end_camera":{...},
    "image_orientation_deg": ...
  }
}
```

너트·볼트는 변화 없음 (OBB 결과 그대로). Pose가 못 잡았거나 IoU<0.3이면 도구 record에서 keypoint 관련 필드들이 빠지고 OBB 정보만 유지됨 (안전 fallback).

**`/robot/target_candidate` (단일 pick):**
```json
{
  ...
  "grasp_source": "keypoint" | "bbox_center",
  "keypoints": [...],
  "keypoint_direction": {... , "target_rz_deg": 47.5},
  "target_rz_deg": 47.5
}
```

**`/robot/sort_task` 의 도구 객체:**
```json
{
  ...
  "pick_rz_override": 47.5,
  "drop_rz_override": 47.5,
  "rz_override_source": "keypoint"
}
```

### 2.3 동작 fallback 체인
- pose 모델 인식 실패 → bbox 중심 + 현재 자세 유지 (기존 동작)
- pose 인식 OK + keypoint visibility < 0.5 → bbox 중심 + 현재 자세 유지
- 캘리브 파일 없음 / DSR 포즈 미가용 → `target_rz_deg` 미산출 → 현재 자세 유지
- Hammer/Monkey 4개 keypoint 중 일부 누락 → bbox 중심 fallback (Driver/Box-end는 2개만 필요)

### 2.4 OBB ↔ Pose 매칭 (vision_node 내부)
- OBB 결과의 도구 5종을 **suppress하지 않음** — 분류·위치·회전 bbox는 OBB가 권위
- 같은 프레임의 Pose 결과를 **IoU 기반으로 OBB 도구 record에 부착**
- 매칭 정책: 같은 정규화된 도구명 + IoU ≥ `ROBOT_POSE_OBB_IOU_THRESHOLD` (기본 0.3)
- 한 Pose 검출은 한 OBB에만 사용 (greedy best-IoU)
- Pose가 잡았으나 OBB가 놓친 도구는 unmatched로 그대로 publish (도구 사라짐 방지)
- `ROBOT_POSE_ENABLED=0`으로 끄면 OBB-only 동작 복귀 (keypoint 기능만 비활성화)

### 2.5 새 로그 라인
- `vision_node`: `pose=on pose_model=...`
- `robot_action_node`: `Grasp source: keypoint|bbox_center`, `Wrist yaw override (keypoint): rz=N°`
- `robot_sort_node`: `Keypoint rz applied: ... pick_rz=N° (source=keypoint, OBB yaw_offset ignored for tool)`, `Drop rz overridden: ... bin_rz=A → B°`

---

## 3. 성능 변화

| 항목 | Before | After | 비고 |
|---|---|---|---|
| 프레임당 모델 추론 | 1회 (OBB) | **2회** (OBB + Pose) | 5Hz × 2 모델 = GPU 사용량 약 2배 |
| 모델 가중치 총량 | 53MB (`best.pt`) | **106MB** (53MB OBB + 53MB Pose) | 디스크/메모리 |
| 프레임당 depth 조회 | 객체당 1회 (bbox 중심) | 도구당 최대 **6회** (bbox 중심 + grasp + 4 keypoint) | 패치 반경 fallback 포함 |
| 프레임당 픽셀→3D unproject | 객체당 1회 | 도구당 최대 6회 | CPU 미미함 |
| 토픽 publish 페이로드 크기 | 도구당 ~400 bytes | 도구당 ~1.5KB | keypoints 4개 + direction 추가 |
| 단일 pick 응답 지연 | ~동일 (계산 경로 짧음) | ~동일 + camera→base 변환 1회 추가 (도구만) | 무시할 수준 |
| GPU FPS 영향 (RTX 3060급) | 5Hz 안정 | 5Hz 안정 (2회 추론 합쳐도 200ms 이내) | 환경 의존 |

권장: GPU가 약하면 `ROBOT_YOLO_FPS=3`으로 낮추거나 `ROBOT_POSE_ENABLED=0`으로 비활성화 가능.

---

## 4. 상세 변경 내용

### 4.1 신규 파일 (3개)

#### `vision_node/vision_node/keypoint_utils.py` (124줄)
도구별 grip point + 방향 벡터 산출 로직. 핵심 함수 `derive_tool_grasp(tool_name, keypoints)`:

```
Box-end:  k0/k1 사이 50% 지점,  방향 k0→k1
Driver:   k0/k1 사이 70% 지점,  방향 k0→k1 (silver tip 쪽 잡음)
Hammer:   k0/k1 사이 70% 지점,  방향 k0→centroid(k2,k3)
Monkey:   k0/centroid(k1,k2,k3) 사이 40% 지점, 방향 k0→centroid(k1,k2,k3)
Pliers:   k2(피벗) 직접,         방향 k2→k3(jaw tip)
```

비율은 모두 env 오버라이드 가능. 필수 keypoint가 없으면 `None` 반환 → 호출자가 bbox 중심으로 fallback.

#### `vision_node/vision_node/models/obb_best.pt` (53MB)
`Doob-E6-Object/od_obb_train_20260507_161532/weights/best.pt` 복사. 18 클래스 (너트 9 + 볼트 3 + HAND + 도구 5).

#### `vision_node/vision_node/models/pose_best.pt` (53MB)
**v8 데이터셋 학습** `Doob-E6-Keypoint/kd_pose_train_20260508_120814/weights/best.pt` 복사. 5 클래스 (Box-end, Driver, Hammer, Monkey, Pliers) + 도구당 4 keypoint.

**버전별 진행 (롤백 시 백업 파일로 복원 가능)**:

| 버전 | 데이터 규모 | 학습 시각 | 백업 파일 | 주요 변화 |
|---|---|---|---|---|
| v1 | 50장 (40/8/2) | 20260508_103107 | `pose_best_v1_50img.pt.bak` | Box-end/Driver는 kpt0/kpt1만, kpt2/kpt3는 v=0 (미사용) |
| v7 | 110장 (88/11/11) | 20260508_114759 | `pose_best_v7_110img.pt.bak` | **모든 도구가 4 keypoint 통일**. Box-end는 ring 안쪽 가장자리, Driver는 손잡이↔샤프트 경계가 추가 |
| **v8 (현재)** | 110×3 = 330장 (264/11/11) | 20260508_120814 | — | v7 기반 + **블러 1px + 노이즈 1.95% + 3배 증강**. 일반화·강건성 향상 |

**의미론은 v7과 동일하게 유지** — kpt0/kpt1이 여전히 도구의 장축 extremes(Box-end ring 양 끝, Driver 손잡이 butt와 silver tip)이라 [keypoint_utils.py](vision_node/vision_node/keypoint_utils.py)의 `lerp(k0, k1, ratio)` 공식 그대로 사용해도 **물리적 grip 위치 동일**:
- Box-end: midpoint(k0, k1) → 샤프트 중앙 (모든 버전 동일)
- Driver: lerp(k0, k1, 0.7) → silver 영역 (모든 버전 동일)
- Hammer/Monkey/Pliers: 변화 없음

**v8 검증 결과** (177장 도구 포함 이미지 = test+valid 통합):
- OBB 검출 도구: 842개 / Pose 매칭 성공 679건 (**80.6%**) / OBB-only 163 / Pose-only 29
- 도구별 매칭률: box_end 87.0%, plier 86.8%, hammer 78.6%, driver 78.4%, monkey 72.7%
- 완벽 매칭 89장 / 부분 매칭 85장 / 매칭 0건 3장

### 4.2 수정 파일 (5개)

#### `vision_node/vision_node/yolo_detector.py`
- `extract_pose_detections(result)` 신규 함수 추가 (~40줄). YOLO Result에서 `boxes.xyxy` + `keypoints.xy` + `keypoints.conf` 추출해 detection dict 리스트로 반환. 각 detection에 `keypoints: [{x, y, v}, ...]` 부착, `bbox_mode: "xyxy_pose"`로 마킹.
- `bbox_iou(d1, d2)` 신규 헬퍼 (~15줄). 두 detection의 axis-aligned IoU 계산. OBB↔Pose 매칭에 사용.

#### `vision_node/vision_node/vision_node.py`
- 모델 경로 상수 재구성: `LOCAL_OBB_MODEL_PATH`, `LOCAL_POSE_MODEL_PATH`, 레거시 `best.pt` fallback 경로 유지
- `POSE_OBB_IOU_THRESHOLD` 상수 추가 (기본 0.3)
- `__init__`: `pose_enabled`, `pose_model_path`, `pose_model` 초기 상태 추가
- `_setup_pose()` 메서드 신규 — pose 모델 로드, ImportError/FileNotFound 등 로그 후 graceful 비활성화
- `_run_yolo_detection()` 수정 — OBB·Pose 동시 추론 후 `_merge_pose_into_obb()`로 매칭, 두 결과 병합
- `_is_tool_class(cls_name)` 정적 메서드 신규 — `parse_detection_label`로 카테고리 판정
- `_normalize_tool_name(cls_name)` 정적 메서드 신규 — 두 모델 간 클래스명 일관 비교용
- `_merge_pose_into_obb(obb, pose)` 신규 (~50줄) — confidence 내림차순으로 OBB 도구 순회 → 같은 이름 + IoU≥임계 인 Pose 중 best 선택 → keypoints/pose_iou/pose_confidence 부착. 매칭 안 된 Pose는 unmatched로 반환
- `_unproject_keypoints(raw_kpts, fallback_z)` 신규 — keypoint 픽셀별 depth 조회 + 3D unproject. 실패 시 bbox z로 fallback
- `_attach_keypoint_grasp(record, name, raw_kpts, fallback_z)` 신규 — visibility 마스킹 후 `derive_tool_grasp` 호출, 결과를 record에 `grasp_coordinates`/`grasp_pixel`/`keypoint_direction` 으로 부착
- `_build_object_record()` 끝부분에 위 헬퍼 호출 추가

#### `target_selector_node/target_selector_node/target_payload.py`
- `KEYPOINT_YAW_ENABLED`, `KEYPOINT_FINGER_OFFSET_DEG`, `KEYPOINT_MAX_DELTA_DEG` env 상수 추가
- `make_target_pose_preview()`:
  - 우선순위 변경: `target.get("grasp_coordinates")` 있으면 그것을 잡기 좌표로 사용, 없으면 `coordinates`(bbox 중심) 사용
  - `pixel`/`depth_mm`도 grasp 우선
  - `grasp_source` 필드 신규 (preview에 `keypoint` 또는 `bbox_center`)
  - `keypoint_direction.start_camera/end_camera`가 있으면 둘 다 robot base로 변환 → `_compute_target_rz_deg` 호출 → `preview["keypoint_base_direction"]`에 결과 저장
- `_compute_target_rz_deg(start_base, end_base)` 신규 함수 — `90 - atan2(dy, dx) + KEYPOINT_FINGER_OFFSET_DEG`, [-180, 180) 정규화, ±MAX_DELTA 클램프
- `make_target_candidate()`: 신규 필드 패스스루 (`grasp_source`, `keypoints`, `keypoint_direction`, `target_rz_deg`)

#### `target_selector_node/target_selector_node/sort_payload.py`
- `_tool_rz_overrides(obj, preview)` 헬퍼 신규 — 도구이고 `keypoint_base_direction.target_rz_deg`가 있을 때만 `{pick_rz_override, drop_rz_override, rz_override_source}` 반환. 그 외(너트/볼트/keypoint 실패)는 빈 dict
- `make_sort_task()` 의 객체 dict spread에 `**_tool_rz_overrides(obj, preview)` 추가

#### `robot_web/robot_action_node.py`
- `make_approach_pose(base_coords, robot_pose, target_rz_deg=None)` 시그니처 변경 — `target_rz_deg`가 None이 아니면 `robot_pose[5]` 대신 그것 사용
- `make_pick_pose()` 동일하게 변경
- `process_next_candidate()`: `candidate.get("target_rz_deg")` 읽어 위 함수에 전달, 로그 라인 추가 (`Grasp source`, `Wrist yaw override`)

#### `robot_web/robot_sort_node.py`
- `resolve_plan()`의 yaw 결정 분기 (line 286~336):
  - `pick_rz_override` 있으면 → `pick_rz = float(pick_rz_override)` (절대값. OBB delta 무시)
  - 없으면 → 기존 `pick_rz = ORIGIN_POS[5] + yaw_offset_val` 그대로
  - `drop_rz_override` 있으면 → `drop_pose_final[5] = drop_rz_override` 로 박스 정의 rz 덮어씀
  - 없으면 → 박스 rz 그대로
- plan dict에 `pick_rz_override`, `drop_rz_override` 추가 (디버깅용)
- 로그 라인 추가 (`Keypoint rz applied`, `Drop rz overridden`)

### 4.3 변경 안 한 것

- 너트·볼트 검출/매칭/잡기 로직 전체 (OBB의 `grasp_yaw_offset_deg` 경로 그대로)
- HAND 필터링 로직
- `/system/command`, `/voice/wake_word` 인터페이스
- web_bridge_node, wake_word_node, stt_node, common 패키지 (호출만 받고 처리는 변동 없음)
- 캘리브레이션 파일 위치 (`src/calibration/T_gripper2camera.npy`)

---

## 5. 예상 문제점

심각도 표기: 🔴 위험(실로봇 충돌·낙하 가능) / 🟡 동작 불안정 / 🟢 개선 여지

### 5.1 🔴 wrist mechanical limit 초과
도구가 base -Y 방향(예: 사용자 쪽)을 가리키면 `target_rz_deg ≈ ±180°`. Doosan M0609의 J6 한계(보통 ±360°지만 절대 자세에서 -180/180 경계는 movel 보간 시 unwrap 이슈) 근처에서 motion error 가능.
- **임시 대응**: `ROBOT_KEYPOINT_MAX_DELTA_DEG=170`으로 제한
- **근본 해결**: motion planner에서 ±180° 경계 시 짧은 쪽으로 회전하도록 쪼개기 (현재 미구현)

### 5.2 🔴 박스 안에서 도구가 박스 벽과 충돌
사용자 의도("도구는 박스 rz 무시")로 drop_pose의 rz를 강제 덮어씀. 박스가 길쭉한 모양이고 박스 rz가 그 방향과 맞춰져 있다면, 강제로 +Y 정렬 시 도구가 박스 폭 방향으로 들어가 **물리적으로 안 들어가거나 옆벽 충돌** 가능.
- **임시 대응**: 도구 보관함은 모든 방향 여유 있는 정사각/원형 박스로 사용
- **근본 해결**: 박스 형상 인지 — 박스별 "방향 정책"(force_y / box_native / aligned_to_box) 설정 필요. 현재는 모든 도구·박스에 force_y 강제

### 5.3 🟢 ~~Pose 모델 누락 시 도구 사라짐~~ ✅ 해소
원래 OBB의 도구 검출을 suppress했었으나, 이제 OBB+Pose 병합 방식으로 변경되어 OBB가 잡았으면 도구는 publish됨 (keypoint만 빠짐). Pose가 잡았으나 OBB가 놓친 경우도 unmatched로 살아남.
- **잔여 위험**: OBB도 Pose도 둘 다 놓친 케이스. 이건 학습 데이터 보강으로만 해결 가능

### 5.4 🟡 KEYPOINT_FINGER_OFFSET_DEG 미캘리브
기본값 `0.0`. 실제 그리퍼 finger 축이 wrist `rz=0` 기준으로 어떻게 회전되어 있는지에 따라 30~90°까지 비뚤어질 수 있음. 첫 실모션 시 도구가 +Y가 아닌 다른 방향으로 정렬됨.
- **검증 절차**: 도구를 +X로 놓고 picking → 실제 들린 도구 방향이 +Y와 얼마나 차이 나는지 측정 → env에 그 차이값 반영

### 5.5 🟡 Box-end 방향성 불일치
Box-end의 kpt0 / kpt1은 두 ring으로 **상호 교환 가능**. 학습 데이터에서 일관성 있게 라벨링되지 않았으면 같은 도구가 매 프레임마다 방향이 뒤집힐 수 있음 (`+Y` ↔ `-Y` 토글).
- **검증 필요**: Box-end만 여러 각도로 두고 검출 결과 추적
- **회피책**: Box-end는 양쪽 동등하므로 `ROBOT_BOX_END_GRIP_RATIO=0.5`(현재 기본)면 grip 위치는 일정. wrist만 ±180° 토글

### 5.6 🟡 Keypoint visibility 임계값 고정 (0.5)
너무 높으면 도구가 자주 fallback(bbox)으로 빠지고, 너무 낮으면 노이즈 keypoint 채택 가능.
- **현 동작**: visibility < 0.5인 keypoint 자체를 무시 (마스킹)
- **개선안**: 도구별 임계값 분리, 또는 ema smoothing으로 프레임간 안정화

### 5.7 🟡 Hammer/Monkey 부분 가려짐
4개 keypoint 모두 visible해야 grasp 산출. 헤드가 일부 가려지면 bbox 중심으로 fallback됨 — 손잡이가 아니라 도구 한가운데를 잡아 떨어지거나 미끄러짐 위험.
- **검증 필요**: 작업대 가장자리, 다른 도구와 겹침 시 거동 확인

### 5.8 🟡 Depth 결측 (얇은 부분의 keypoint)
Driver의 silver tip, Pliers 조 끝 등은 depth 카메라가 픽셀을 못 채울 수 있음. 현재는 bbox 중심 z로 fallback이지만, 도구 손잡이 z와 tip z가 달라(도구가 기울어져 있을 때) 잘못된 잡기 깊이가 됨.
- **현 동작**: 패치 반경 2→5→10→20으로 점진 확대
- **개선안**: keypoint 주변 N픽셀 동안 valid depth가 안 나오면 그 검출 자체를 drop

### 5.9 🟢 Pose 학습 데이터 부족 (50장)
원본 Roboflow 데이터셋 — train 40 / valid 8 / test 2. 새 조명·도구 회전·다른 배경에서 일반화 미흡 가능.
- **개선안**: 실제 작업대에서 추가 샘플 수집 후 재학습

### 5.10 🟢 OBB 모델의 도구 추론 낭비
Pose 활성 시 OBB의 도구 결과는 버려지지만 추론은 계속됨. 18 클래스 → 13 클래스(너트·볼트·HAND)로 축소 학습된 모델 따로 두면 GPU 절약.
- **개선안**: OBB 모델을 도구 제외 13클래스로 재학습 → 메모리·속도 개선
- **현 동작**: 그대로 사용, 도구 결과만 코드에서 필터

### 5.11 🟢 `target_rz_deg` 절대값 vs delta 컨벤션 혼재
- action_node: `target_rz_deg`를 절대값으로 사용 (`robot_pose[5]` 대체)
- sort_node: `pick_rz_override`를 절대값 (`ORIGIN_POS[5]` 대체)
- 너트·볼트 OBB 경로: `grasp_yaw_offset_deg`는 delta (현재 자세에 더함)
- 두 컨벤션 혼재 → 디버깅 시 혼란. 새 코드 추가 시 실수 가능
- **개선안**: 인터페이스 문서(`INTERFACES.md`)에 두 의미를 명시 분리

### 5.12 🟢 정식 단위 테스트 부재
신규 코드(`keypoint_utils`, `_compute_target_rz_deg`, `_tool_rz_overrides`, robot_sort_node 분기)에 대한 pytest 테스트 없음. 스모크 테스트만 작성됨.
- **개선안**: `vision_node/test/test_keypoint_utils.py`, `target_selector_node/test/test_keypoint_yaw.py` 추가

### 5.13 🟢 캘리브 + DSR 의존성
keypoint 기반 wrist yaw는 `T_gripper2camera.npy` + 라이브 DSR 포즈가 필수. 둘 중 하나라도 없으면 `target_rz_deg` 미산출 → 안전 fallback이지만 **keypoint 기능 자체가 비활성화**됨.
- **현 동작**: `robot_base_error` 필드에 사유 기록 후 기존 OBB 동작
- **개선안**: 헤드리스 모드(`software_only.launch.py`)에서도 mock pose로 keypoint 시각화는 가능하도록 — 동작 검증용

---

## 6. 적용 후 권장 검증 순서

```bash
# Stage 1 — 빌드
cd ~/doobE
colcon build --symlink-install --packages-select \
  common vision_node target_selector_node doobe_bringup
source install/setup.bash

# Stage 2 — DRY_RUN으로 토픽 검증
ros2 launch doobe_bringup all.launch.py dry_run:=true
# 도구 작업대 위에 +X 방향으로 놓고 "두비야 망치 잡아줘"
# 로그 확인:
#   [vision_node] pose=on
#   [robot_action_node] Grasp source: keypoint
#   [robot_action_node] Wrist yaw override (keypoint): rz=90.00deg
ros2 topic echo /robot/target_candidate --once | grep -E "target_rz_deg|grasp_source"

# Stage 3 — 캘리브 측정 (실모션, 한 번)
ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true
# 도구를 +X로 정확히 놓고 잡아줘 → 들어올린 도구 끝점이 실제로 +Y인지 측정
# 차이가 N도라면:
export ROBOT_KEYPOINT_FINGER_OFFSET_DEG=±N
# 기록 후 영구 적용은 ~/.bashrc 또는 launch arg로

# Stage 4 — sort 검증
ros2 launch doobe_bringup all.launch.py dry_run:=false execute_pick:=true execute_sort:=true
# "정리해줘" → 각 도구가 박스로 들어가는 동안 wrist 회전 안 하는지 확인
# 로그: "Drop rz overridden: ... bin_rz=A → B°"

# Stage 5 — 회귀 확인
# 같은 명령 시퀀스를 너트·볼트로 시도 → 기존 동작과 동일한지 비교
```

---

*마지막 갱신: 2026-05-08. 작업자: 황인규(키포인트 통합·검증). 원본 노드화 PM: 성선규.*
