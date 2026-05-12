# DooB-E 유틸리티 CLI

ROS2 launch 외적으로 자주 쓰는 단발 CLI 명령어 모음. 캘리브레이션·디버깅·시연 보조용.

마지막 갱신: 2026-05-12. PM: 성선규.

---

## 사전 준비

OnRobot RG2 그리퍼는 toolcharger Modbus TCP(192.168.1.1:502)로 제어됩니다. cobot_ws의 `robot_control.onrobot` 모듈 import가 필요하므로 워크스페이스 setup을 먼저 sourcing합니다.

```bash
source /home/sungyu/cobot_ws/install/setup.bash
```

`.bashrc`에 이미 들어있다면 생략 가능합니다.

> **⚠ 주의**: `robot_motion_node`가 실행 중이면 Modbus TCP 연결을 잡고 있어 충돌할 수 있습니다. 그리퍼 CLI 실행 전 motion launch는 종료(Ctrl+C)해주세요.

---

## 1. 그리퍼 제어

### Close

```bash
python3 -c "from robot_control.onrobot import RG; RG('rg2', '192.168.1.1', '502').close_gripper()"
```

- 명령 즉시 return되지만 jaw가 완전히 닫히는 데 약 **1초** 소요 (RG2 closing speed 110mm/s)
- 기본 force_val=400 (default). 더 약하게 잡으려면 `.close_gripper(force_val=200)`

### Open

```bash
python3 -c "from robot_control.onrobot import RG; RG('rg2', '192.168.1.1', '502').open_gripper()"
```

- 마찬가지로 약 1초 소요

### 사용 예시

- **캘리브레이션**: close 상태로 jaw 끝 작업대 접지 z 측정 (발전시킬사항 #16 Pick Z 안전 하한)
- **시연 전 reset**: 객체가 그리퍼에 끼인 채로 끝났을 때 open으로 풀어주기
- **수동 점검**: 그리퍼 동작 여부 확인 (Modbus 연결·toolcharger 전원)

---

## 2. (선택) bashrc alias 등록

자주 쓰실 거면 `~/.bashrc` 끝에 추가:

```bash
alias gclose='source /home/sungyu/cobot_ws/install/setup.bash >/dev/null 2>&1 && python3 -c "from robot_control.onrobot import RG; RG(\"rg2\", \"192.168.1.1\", \"502\").close_gripper()"'
alias gopen='source /home/sungyu/cobot_ws/install/setup.bash >/dev/null 2>&1 && python3 -c "from robot_control.onrobot import RG; RG(\"rg2\", \"192.168.1.1\", \"502\").open_gripper()"'
```

source 후 `gclose` / `gopen` 단축 명령으로 호출 가능.

---

## 3. 환경값 변경 시

그리퍼 모델·IP·포트가 다른 환경에서는 RG() 인자만 바꿉니다:
- 인자 1: 그리퍼 모델 (`rg2` / `rg6` 등 — `ROBOT_GRIPPER_NAME` env 참고)
- 인자 2: toolcharger IP (`ROBOT_TOOLCHARGER_IP`)
- 인자 3: Modbus TCP 포트 (`ROBOT_TOOLCHARGER_PORT`, 보통 502)

motion node와 동일 env 사용 가능하면 더 깔끔. 추후 필요 시 alias에 env 반영.

---

## 향후 추가 예정 항목

아직 구현되지 않은 항목은 [발전시킬사항.md](발전시킬사항.md) 참조:

- **노란불(SAFE_STOP) 코드 리셋** — 발전시킬사항 #17. 현재는 티치팬던트로 제어권 이전 → reset 버튼 수동. 향후 `safety_monitor_node` 패키지로 정식 구현 예정. 그 전 임시 CLI 스크립트도 후순위.
- DSR 현재 pose 조회 — 캘리브 측정 자동화용
- 정리통 좌표 dump — Firebase bin_positions 확인용

추가 명령어 정착하면 본 문서에 등록.
