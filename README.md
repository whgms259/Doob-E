# manage2 — 빙수 로봇 통합 매니저 패키지

두산 M0609 협동로봇 + RG2 그리퍼 기반 빙수 제조 셀의 **티칭 / 좌표 저장 / 자동 공정 / 정리통 실행 / 조이스틱 / 3D 뷰어**를 하나의 ROS 2 패키지로 묶은 통합 매니저 UI 모음입니다.

---

## 1. 실행 환경

| 항목 | 값 |
|---|---|
| OS | Ubuntu 22.04 |
| ROS 2 배포 | Humble |
| 로봇 | Doosan M0609 (`dsr01`) |
| 그리퍼 | OnRobot RG2 (Modbus TCP) |
| Python | 3.10 |
| GUI | PySide6 |
| DB | Firebase Realtime DB (`bingsu-robot-8ee64`) |

### 의존 패키지
```bash
pip install PySide6 firebase-admin pymodbus==2.5.3
sudo apt install ros-humble-dsr-bringup2 ros-humble-dsr-msgs2
```

### 환경 소싱
```bash
source /opt/ros/humble/setup.bash
source ~/cobot2_ws/install/setup.bash    # 두산 패키지 (DR_init, DSR_ROBOT2)
source ~/doobE/install/setup.bash        # 본 패키지
```
`~/.bashrc`에 등록되어 있으므로 새 터미널에선 자동 로드됩니다.

### Firebase 키
`manage2/manage2/config/serviceAccountKey.json` 위치에 서비스 계정 키 파일이 있어야 합니다.
**해당 파일은 `.gitignore`로 차단되어 git에 올라가지 않습니다.** 로컬에 직접 배치하세요.

---

## 2. 실행 방법

### 빌드
```bash
cd ~/doobE
colcon build --symlink-install --packages-select manage2
source install/setup.bash
```

### 로봇 띄우기 (실기 / 가상 — `.bashrc` 별칭 등록됨)
```bash
roboton    # 실기 (192.168.1.100:12345)
virtualon  # 가상 (127.0.0.1:12345)
```

### 통합 UI 실행 (가장 많이 쓰는 진입점)
```bash
ros2 run manage2 manage_view
# 또는
python3 ~/doobE/src/manage2/manage2/Manage_view.py
```

### 정리통(코디) 실행 리스트 런처
```bash
ros2 run manage2 codi_launcher
# 또는
python3 ~/doobE/src/manage2/manage2/codi_code1.py
```

### 그 외 진입점 (`setup.py` 등록)
| 명령 | 설명 |
|---|---|
| `ros2 run manage2 manage_view` | 통합 탭 UI |
| `ros2 run manage2 manage_view2` | 파일 단위 직접 실행 UI |
| `ros2 run manage2 manage_controll` | 자동 공정 제어 단독창 |
| `ros2 run manage2 manage_jog` | 조이스틱 컨트롤 단독창 |
| `ros2 run manage2 manage_act` | 공정 통합 관제/실행 단독창 |
| `ros2 run manage2 manage_save` | 좌표 티칭/저장 단독창 |
| `ros2 run manage2 manage_3dview` | RViz 3D 뷰어 |
| `ros2 run manage2 manage_order` | 주문 UI |
| `ros2 run manage2 codi123` | 공정 1/2/3 좌표 뷰어 |
| `ros2 run manage2 codi_launcher` | codi_code 정리통 런처 |
| `ros2 run manage2 gripper_open` | 그리퍼만 열기 |
| `ros2 run manage2 gripper_test` | 그리퍼 테스트 |

---

## 3. 디렉토리 구조

```
manage2/
├── package.xml              ROS 2 패키지 메타
├── setup.py / setup.cfg     Python 빌드/엔트리포인트
├── resource/manage2         ament resource 마커
├── test/                    pep257/flake8/copyright 테스트
└── manage2/                 ★ 핵심 소스 ★
    ├── Manage_view.py            통합 탭 UI (메인)
    ├── Manage_save.py            좌표 티칭/저장 (탭)
    ├── Manage_controll.py        자동 공정 제어 (탭)
    ├── Manage_jog.py             조이스틱 컨트롤 (탭)
    ├── Manage_act.py             공정 통합 관제/실행 (탭)
    ├── Manage2_codi123.py        공정 1/2/3 좌표 뷰어 (탭)
    ├── Manage_view2.py           파일 단위 직접 실행 UI
    ├── Manage_3dview.py          RViz 3D 뷰어 런처
    ├── Manage_order.py           주문 UI (Firebase orders/)
    ├── codi_code1.py             정리통 실행 리스트 UI (codi_code/ 런처)
    ├── codi_code/                정리통별 실행 스크립트 모음
    │   ├── codi_code_process1.py     prosess3 시퀀스
    │   ├── codi_code_process2.py     prosess4 시퀀스
    │   │  ⋮
    │   └── codi_code_process23.py    prosess25 시퀀스
    ├── gripper_modbus.py         RG2 Modbus TCP 헬퍼 (라이브러리)
    ├── gripper_open.py           그리퍼만 여는 단독 스크립트
    ├── onrobot.py                OnRobot RG2 저수준 Modbus 드라이버
    ├── modbus_griper_test.py     그리퍼 단독 테스트
    ├── _entrypoints.py           ros2 run 진입점 wrapper (runpy)
    ├── config/
    │   └── serviceAccountKey.json    Firebase 서비스 키 (git 제외)
    ├── src/
    │   ├── process1~25_move_db.py    DB 좌표 → 로봇 이동 (공정별)
    │   ├── process/                  공정별 단위 동작
    │   │   ├── process1_cup_base_task.py     컵 베이스
    │   │   ├── process2_icemaker_place_prepare_task.py 제빙기 준비
    │   │   ├── process3_blending_motion10.py 블렌딩 모션
    │   │   ├── process4_icemaker_pickup_task.py 제빙기 픽업
    │   │   ├── process5_cup_topping_task.py  토핑
    │   │   ├── process6/7/9 ─ 얼음 스쿱 H/R
    │   │   ├── process8_cup_pour.py          컵 따르기
    │   │   ├── process10/11/13 ─ 단팥 스쿱
    │   │   ├── process14/15/17 ─ 과일 스쿱
    │   │   ├── process18/19/20 ─ 집게(tong) 동작
    │   │   ├── tongs_grip_only.py            집게 단독
    │   │   └── _tcp_setup.py                 TCP 좌표계 셋업
    │   └── sample1/                  레퍼런스 샘플
    └── 설명/                  사용 설명/인수인계 문서
        ├── work1 ~ work9         작업 단계별 진행 노트
        ├── 좌표정의1.pptx        좌표계 정의
        ├── movej오류1/2.pptx     트러블슈팅
        └── ui설명1.pptx          UI 모듈 설명 (본 README와 함께 생성)
```

---

## 4. 주요 파일 순차 설명

### 4-1. 통합 UI — `Manage_view.py`
**좌표를 저장·수정하고 자동 공정을 띄우는 탭 기반 메인 윈도우.** 실행 시 상단에 5개 탭이 나타나고, 각 탭은 아래 모듈의 단독 UI를 임베드합니다.

| 탭 | 모듈 | 역할 |
|---|---|---|
| 🎛 자동 공정 제어 | Manage_controll | 빙수 메뉴 선택 → 공정 시퀀스 실행 |
| 🎮 조이스틱 | Manage_jog | XYZ/ABC 수동 조그, 실시간 좌표 모니터 |
| ⚙ 통합 액션 | Manage_act | 공정 단위 액션 실행/제어 |
| 💾 좌표 저장 | Manage_save | 현재 로봇 자세 → DB 저장 / 수정 |
| 📋 공정 좌표 보기 | Manage2_codi123 | DB에 저장된 공정 1/2/3 좌표 뷰어 |

기본 표시 탭은 **자동 공정 제어**입니다. 탭 전환만으로 별도 창 띄울 필요 없이 모든 작업 가능.

### 4-2. 정리통 실행 런처 — `codi_code1.py` + `codi_code/`
`codi_code/` 폴더 안의 모든 `.py` 파일을 자동 스캔해서 **표 형태의 실행 리스트 UI**로 보여주는 런처입니다.

- 각 행: `[▶ 실행] [⏹ 중지] [📂 열기]` 버튼 + 상태 표시
- 실행 중인 프로세스의 stdout/stderr가 우측 로그창에 실시간 표시
- 5초마다 폴더 재스캔 → 새 스크립트 추가 시 자동 발견

#### `codi_code/codi_code_processN.py` (N = 1 ~ 23)
정리통(=각 공정의 좌표 모음) 별로 다음 시퀀스를 실행:
```
반복 (prosess(N+2) 의 step_max 만큼):
  ① movel  → prosess2 step1
  ② movel  → prosess(N+2) step1 ~ step_max (전부 순회)
  ③ gripper_close
  ④ movel  → prosess2 step6
  ⑤ movel  → prosess1 step1
  ⑥ gripper_open
반복 끝
⑦ movel  → prosess2 step1 (마지막 복귀)
```
| 파일 | 사용 공정 |
|---|---|
| codi_code_process1.py | prosess3 |
| codi_code_process2.py | prosess4 |
| ⋮ | ⋮ |
| codi_code_process23.py | prosess25 |

### 4-3. 좌표 티칭 — `Manage_save.py`
현재 로봇 자세(x,y,z,a,b,c)를 읽어 Firebase `factory_operations/{prosess1..25}/{step_idx}` 경로에 저장. 각 공정의 max_step은 `teaching_config/{prosess_key}/max_step`에 별도 저장. 통합 UI의 "💾 좌표 저장" 탭으로 임베드됨.

### 4-4. 자동 공정 제어 — `Manage_controll.py`
빙수 메뉴(예: 단팥/과일 빙수)를 선택하면 해당 공정 시퀀스를 자동으로 풀어서 실행. 통합 UI의 "🎛 자동 공정 제어" 탭.

### 4-5. 조이스틱 — `Manage_jog.py`
QtGamepad 또는 키보드/버튼 입력으로 로봇을 직접 움직이는 단독 UI. 실시간 TCP 좌표 표시.

### 4-6. 통합 액션 — `Manage_act.py`
공정 단위 액션 박스(개별 실행/일시정지/순차 호출)를 모은 관제 창. 디버깅·유지보수용.

### 4-7. 공정 좌표 뷰어 — `Manage2_codi123.py`
공정 1/2/3에 저장된 모든 스텝의 (x,y,z,a,b,c)를 표로 출력하고, 각 행에서 `MOVEJ` / `MOVEL` 버튼으로 직접 이동 가능.

### 4-8. 단독 보조 UI
| 파일 | 설명 |
|---|---|
| `Manage_view2.py` | manage2/ 내 모든 .py를 자동 스캔해 버튼으로 띄우는 디버깅 UI |
| `Manage_3dview.py` | `dsr_bringup2_rviz.launch.py` 를 QProcess로 실행해 파라미터 GUI 제공 |
| `Manage_order.py` | 사용자 주문 → Firebase `orders/` 저장 UI |

### 4-9. 그리퍼 (RG2)
| 파일 | 설명 |
|---|---|
| `gripper_modbus.py` | RG2 Modbus TCP 제어 헬퍼 라이브러리. `gripper_open()` / `gripper_close()` API 제공. 다른 모듈이 import해서 사용 |
| `gripper_open.py` | 그리퍼만 여는 단독 실행 스크립트 |
| `onrobot.py` | OnRobot SDK 저수준 Modbus 드라이버 |
| `modbus_griper_test.py` | 그리퍼 통신 테스트 |

### 4-10. DB 좌표 이동 유틸 — `src/processN_move_db.py` (N = 1~25)
공정 N의 모든 스텝을 순서대로 movel/movej로 실행하는 단순 스크립트. `codi_code_processN.py`보다 더 단순한 형태(반복 없이 한 번 실행). 디버깅·검증용.

### 4-11. 공정별 단위 동작 — `src/process/process*.py`
실제 빙수 제조 단위 동작들. 컵 베이스 셋업, 제빙기 픽업, 토핑, 블렌딩, 스쿱, 집게(tong) 등.

| 파일 | 동작 |
|---|---|
| `process1_cup_base_task.py` | 컵 베이스 |
| `process2_icemaker_place_prepare_task.py` | 제빙기 위치 준비 |
| `process3_blending_motion10.py` | 블렌딩 모션 |
| `process4_icemaker_pickup_task.py` | 제빙기 컵 픽업 |
| `process5_cup_topping_task.py` | 컵 토핑 |
| `process6_scoop_H_ice.py` / `process7_ice_scoop.py` / `process9_scoop_R_ice.py` | 얼음 스쿱 (H/R) |
| `process8_cup_pour.py` | 컵 따르기 |
| `process10/11/13` | 단팥 스쿱 H/R |
| `process14/15/17` | 과일 스쿱 H/R |
| `process18_tong_H.py` / `process19_tong_work.py` / `process20_tong_R.py` | 집게 동작 |
| `tongs_grip_only.py` | 집게 단독 그립 |
| `_tcp_setup.py` | TCP 좌표계 셋업 (모든 동작이 import) |

---

## 5. Firebase 데이터 스키마

```
bingsu-robot-8ee64-default-rtdb
├── factory_operations/
│   ├── prosess1/{0..N}/  { x, y, z, a, b, c, vel }
│   ├── prosess2/{0..N}/  ...
│   │ ⋮
│   └── prosess25/{0..N}/ ...
├── teaching_config/
│   ├── prosess1/  { max_step }
│   │ ⋮
│   └── prosess25/ { max_step }
└── orders/
    └── {order_id}/  { menu, status, ... }
```
> **주의**: 키가 `process` 아닌 `prosess`로 저장되어 있음(과거 호환). 코드도 `prosess`로 통일.

---

## 6. 자주 발생하는 문제

| 증상 | 원인 / 해결 |
|---|---|
| `ModuleNotFoundError: rclpy` | ROS2 미소싱 → `source /opt/ros/humble/setup.bash` |
| `ModuleNotFoundError: DR_init` | 두산 워크스페이스 미소싱 → `source ~/cobot2_ws/install/setup.bash` |
| `ros2cli` 메타데이터 없음 | 위와 동일 |
| `Firebase 키 없음` | `manage2/manage2/config/serviceAccountKey.json` 배치 |
| `prosessN.max_step 이 0` | Manage_save에서 해당 공정의 step을 저장한 뒤 max_step 갱신 필요 |
| 그리퍼 응답 없음 | RG2 IP/포트 확인 + Modbus TCP 통신 점검 (`modbus_griper_test.py`) |

---

## 7. 개발자

- **Maintainer**: han3 (`hansemun1@gmail.com`)
- **Repository**: [yevettee/Doob-E](https://github.com/yevettee/Doob-E) — 본인 작업 브랜치 `han`
