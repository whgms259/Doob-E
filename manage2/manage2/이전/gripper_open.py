"""gripper_open.py — 단독 실행으로 그리퍼만 여는 최소 스크립트

OnRobot RG2 Modbus TCP 제어 (gripper_modbus.py 사용).
디지털 I/O 가 연결되지 않은 환경 — modbus_griper_test.py 의 RG 패턴.

사용법:
    python3 gripper_open.py            # 그리퍼 열기 (기본)
    python3 gripper_open.py open       # 명시적 열기
    python3 gripper_open.py close      # 닫기
    python3 gripper_open.py stop       # 현재 위치 유지
"""

import sys
import gripper_modbus as gm


def do_gripper(action: str):
    """action: 'open' | 'close' | 'stop'"""
    if action == "open":
        ok = gm.gripper_open()
    elif action == "close":
        ok = gm.gripper_close()
    elif action == "stop":
        ok = gm.gripper_stop()
    else:
        print(f"❌ 알 수 없는 동작: {action}  (open / close / stop 중 하나)")
        return False

    if ok:
        print(f"✅ 그리퍼 {action} 완료")
    else:
        print(f"⚠ 그리퍼 {action} 실패 — Modbus 연결/전원 확인")
    return ok


def main():
    action = sys.argv[1].lower() if len(sys.argv) > 1 else "open"
    try:
        do_gripper(action)
    except KeyboardInterrupt:
        print("\n중단됨")
    except Exception as e:
        print(f"❌ 오류: {e}")


if __name__ == "__main__":
    main()
