# Metabase 데이터 확인 가이드

## 1. 현재 핵심 문제

Metabase 시각화가 어색한 주요 이유:

| 문제 | 쉬운 설명 | 해결 |
|---|---|---|
| JSONB 중심 저장 | 물체 정보가 `objects` JSON 배열 안에 숨어 있음 | `metabase_*` view 사용 |
| `sort_task_events.object_count` 오류 | 실제 물체는 `payload.vision.objects` 안에 있으나 기존 기록 로직은 다른 위치를 봄 | `telemetry_node` 수정, 기존 DB 보정 |
| 최근 비전 row의 0개 감지 | 최신 `vision_events` 3개가 `total_count=0` | 시간 범위 조정, `metabase_vision_objects` 사용 |
| UTC 시간 표시 | DB/Metabase 시간대 설정 문제 | `Asia/Seoul` 시간대 설정 사용 |

## 2. Metabase에서 먼저 볼 view

| view | 용도 |
|---|---|
| `metabase_command_events` | 사용자 명령 목록 |
| `metabase_vision_objects` | YOLO가 감지한 물체 1개당 1줄 |
| `metabase_sort_tasks` | 정리 명령 1개당 1줄 |
| `metabase_sort_task_objects` | 정리 작업 안의 물체 1개당 1줄 |
| `metabase_robot_status_timeline` | 로봇 상태 변화 시간표 |
| `metabase_event_volume_by_minute` | 분당 데이터 수신량 |
| `metabase_robot_joint_samples` | 관절별 원본 샘플 |
| `metabase_robot_joint_deltas` | 관절별 직전 샘플 대비 이동량 |
| `metabase_robot_joint_usage_by_minute` | 분 단위 관절 사용량 |
| `metabase_robot_joint_usage_summary` | 전체 관절 사용량 요약 |
| `metabase_robot_rt_samples` | 온도/토크 RT 값, 관절 1개당 1줄 |
| `metabase_robot_rt_latest` | 온도/토크 최신값 |
| `metabase_robot_rt_summary_by_minute` | 분 단위 온도/토크 요약 |

## 3. 바로 확인할 SQL

### 최근 수신량

```sql
SELECT *
FROM metabase_event_volume_by_minute
ORDER BY minute DESC, source;
```

### 감지된 물체 종류

```sql
SELECT category, color, shape, object_name, count(*) AS detections
FROM metabase_vision_objects
GROUP BY category, color, shape, object_name
ORDER BY detections DESC;
```

### 정리 작업별 실제 물체 수

```sql
SELECT event_time, trace_id, raw_text, stored_object_count, actual_object_count
FROM metabase_sort_tasks
ORDER BY event_time DESC;
```

### 정리 작업 안의 물체 목록

```sql
SELECT event_time, trace_id, raw_text, object_id, category, color, shape, object_name
FROM metabase_sort_task_objects
ORDER BY event_time DESC, object_id;
```

### 로봇 상태 흐름

```sql
SELECT event_time, status, phase, current_target_id, progress_current, progress_total, message
FROM metabase_robot_status_timeline
ORDER BY event_time DESC;
```

### 관절별 전체 사용량

```sql
SELECT joint_name, moved_deg_total, position_range_deg, max_abs_velocity, sample_count
FROM metabase_robot_joint_usage_summary
ORDER BY moved_deg_total DESC;
```

### 분 단위 관절 사용량

```sql
SELECT minute, joint_name, moved_deg_total, max_abs_velocity
FROM metabase_robot_joint_usage_by_minute
ORDER BY minute DESC, joint_name;
```

### 관절 위치 변화 원본

```sql
SELECT event_time, joint_name, position_deg, moved_deg, velocity
FROM metabase_robot_joint_deltas
ORDER BY event_time DESC, joint_name;
```

### 관절 온도 최신값

```sql
SELECT joint_name, value AS temperature_celsius, event_time
FROM metabase_robot_rt_latest
WHERE metric_name = 'joint_temperature'
ORDER BY joint_index;
```

### 관절 토크 분 단위 요약

```sql
SELECT minute, joint_name, avg_value, max_value
FROM metabase_robot_rt_summary_by_minute
WHERE metric_name = 'actual_joint_torque'
ORDER BY minute DESC, joint_index;
```

## 4. 추천 차트

| 목적 | Metabase 질문 | 차트 |
|---|---|---|
| 데이터가 들어오는지 확인 | `metabase_event_volume_by_minute` | 선 그래프 |
| 어떤 물체가 많이 보이는지 확인 | `metabase_vision_objects` category/color/name count | 막대 그래프 |
| 정리 명령이 제대로 잡히는지 확인 | `metabase_sort_tasks` actual_object_count | 표 |
| 로봇 단계 확인 | `metabase_robot_status_timeline` | 표 또는 타임라인 |
| 좌표 이상값 확인 | `metabase_vision_objects` camera_x/y/z | 산점도 |
| 관절별 총 사용량 확인 | `metabase_robot_joint_usage_summary` | 막대 그래프 |
| 시간별 관절 사용량 확인 | `metabase_robot_joint_usage_by_minute` | 선 그래프 |
| 관절 위치 변화 확인 | `metabase_robot_joint_deltas` | 선 그래프 |
| 관절 온도 확인 | `metabase_robot_rt_latest` | 표 또는 막대 그래프 |
| 시간별 토크 확인 | `metabase_robot_rt_summary_by_minute` | 선 그래프 |

## 5. 현재 DB에서 확인된 사실

| 항목 | 값 |
|---|---|
| 명령 기록 | 7개 |
| wake word 기록 | 7개 |
| 정리 작업 기록 | 7개 |
| 로봇 상태 기록 | 56개 |
| 로봇 telemetry 기록 | 355개 |
| 6관절 telemetry 기록 | 355개 |
| 비전 frame 기록 | 1761개 |
| 단일 pick 후보 기록 | 0개 |
| 로봇 에러 기록 | 0개 |

감지 물체 상위 예시:

| 물체 | 감지 수 |
|---|---:|
| hammer | 630 |
| driver | 523 |
| red bolt | 467 |
| blue bolt | 448 |
| monkey | 411 |

## 6. 핵심 해석

`vision_events`는 카메라가 계속 보는 원본 기록.

`sort_task_events`는 명령이 들어온 순간의 정리 대상 묶음.

`robot_status_events`는 로봇이 실제로 움직이며 남긴 진행 기록.

`robot_telemetry`는 로봇 관절 위치, 속도, 토크 같은 상태 기록.

`robot_rt_telemetry_events`는 Doosan RT 토픽의 온도/토크 기록.

`moved_deg_total`은 관절 각도가 얼마나 많이 변했는지 더한 값. 값이 클수록 많이 움직인 관절.

`joint_temperature` 기록 조건:

```yaml
use_rt_topic_pub: true
rt_topic_keys:
  - actual_joint_position
  - joint_temperature
  - actual_joint_torque
  - actual_motor_torque
```

Metabase 대시보드의 기본 순서:

```text
명령 확인 → 정리 대상 확인 → 로봇 상태 확인 → 비전 원본 확인
```
