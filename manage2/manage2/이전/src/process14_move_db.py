import os
import rclpy
import DR_init
import time
import threading
import firebase_admin
from firebase_admin import credentials, db

# --- 1. Firebase 설정 ---
JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'serviceAccountKey.json')
DB_URL = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

if not firebase_admin._apps:
    cred = credentials.Certificate(JSON_KEY)
    firebase_admin.initialize_app(cred, {'databaseURL': DB_URL})

# --- 2. 로봇 설정 ---
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# --- 3. 공정 설정 ---
PROCESS_KEY = "prosess14"   # 이 파일이 담당할 공정 (prosess7~20 중 하나)


def initialize_robot():
    from DSR_ROBOT2 import set_robot_mode, ROBOT_MODE_AUTONOMOUS
    print("🔍 로봇 초기화 중...")
    set_robot_mode(ROBOT_MODE_AUTONOMOUS)


def start_emg_monitor(present_ref):
    """0.3초마다 process_emg_on 감시. 1이면 move_stop 후 즉시 종료 (process1_move 패턴)."""
    def _monitor():
        while True:
            try:
                if present_ref.child('process_emg_on').get() == 1:
                    print("🛑 EMG 감지: 로봇 즉시 정지")
                    try:
                        from dsr_msgs2.srv import MoveStop
                        stop_node = rclpy.create_node('emg_stopper_14', namespace=ROBOT_ID)
                        client = stop_node.create_client(MoveStop, 'motion/move_stop')
                        if client.wait_for_service(timeout_sec=1.0):
                            req = MoveStop.Request()
                            req.stop_mode = 0
                            future = client.call_async(req)
                            rclpy.spin_until_future_complete(stop_node, future, timeout_sec=2.0)
                        stop_node.destroy_node()
                    except Exception as e:
                        print(f"stop 서비스 오류: {e}")
                    # _present 리셋은 main() finally 에서 보장 — 여기서도 안전하게 한 번 더
                    try:
                        present_ref.update({f'{PROCESS_KEY}_present': 0})
                    except Exception:
                        pass
                    os._exit(1)
            except Exception:
                pass
            time.sleep(0.3)
    threading.Thread(target=_monitor, daemon=True).start()


def get_max_step():
    """teaching_config/{PROCESS_KEY}/max_step — 미설정 시 None (= 전체 스텝 실행)."""
    try:
        val = db.reference(f'teaching_config/{PROCESS_KEY}/max_step').get()
        if val is None:
            print(f"⚠️ teaching_config/{PROCESS_KEY}/max_step 미설정 — 전체 스텝 실행")
            return None
        return int(val)
    except Exception as e:
        print(f"❌ max_step 로드 실패: {e}")
        return None


def get_process_steps():
    """factory_operations/{PROCESS_KEY} 좌표 스텝 추출 (dict/list 모두 지원)."""
    try:
        data = db.reference(f'factory_operations/{PROCESS_KEY}').get()
        if not data:
            print(f"❌ {PROCESS_KEY} DB 데이터가 비어있습니다.")
            return []

        if isinstance(data, dict):
            items = sorted(
                ((int(k), v) for k, v in data.items() if str(k).isdigit()),
                key=lambda x: x[0])
        else:
            items = [(i, s) for i, s in enumerate(data) if s is not None]

        processed_list = []
        for idx, s in items:
            if isinstance(s, dict):
                low_s = {k.lower(): v for k, v in s.items()}
                joints = [float(low_s.get(f'j{k}', 0.0)) for k in range(1, 7)]
                processed_list.append((idx, joints))

        print(f"\n✅ [확인] {PROCESS_KEY} 불러온 좌표 리스트:")
        for idx, pos in processed_list:
            print(f"  Step {idx:02d}: {pos}")
        return processed_list
    except Exception as e:
        print(f"❌ 데이터 로드 실패: {e}")
        return []


def _report_step(i, total):
    """현재 스텝을 current_status/step_progress 에 기록 — 모니터 UI 에서 읽음."""
    try:
        db.reference('current_status/step_progress').set({
            'key':   PROCESS_KEY,
            'idx':   int(i),
            'total': int(total),
            'time':  time.strftime("%H:%M:%S"),
        })
    except Exception:
        pass


def _clear_step():
    try:
        db.reference('current_status/step_progress').delete()
    except Exception:
        pass


def run_sequence():
    from DSR_ROBOT2 import movej
    max_step = get_max_step()
    steps = get_process_steps()

    if not steps:
        print("❌ 실행할 스텝이 없습니다. (데이터 파싱 실패)")
        return

    # max_step 이 설정되어 있으면 해당 인덱스 미만까지만 실행 (codi_save.py 규칙과 동일)
    if max_step is not None:
        steps = [(i, p) for i, p in steps if i < max_step]
        print(f"ℹ️ max_step={max_step} 적용 → 실행 대상 {len(steps)}개")

    total = len(steps)
    print(f"🚀 {PROCESS_KEY} 총 {total}개 동작 시작")
    try:
        for n, (num, pos) in enumerate(steps, start=1):
            print(f"▶️ Moving to Step {num}  ({n}/{total})")
            _report_step(n, total)
            movej(pos, vel=60, acc=60)
        print(f"🏁 {PROCESS_KEY} 모든 동작 완료")
    finally:
        _clear_step()


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node(f"{PROCESS_KEY}_move_node", namespace=ROBOT_ID)
    DR_init.__dsr__node = node
    present_ref = db.reference('current_status')
    start_emg_monitor(present_ref)
    try:
        # ROS 예열 — DSR 서비스가 응답하도록 spin_once 여러 번 (process1_move 패턴)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(1.0)
        initialize_robot()
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(1.0)
        run_sequence()
    except KeyboardInterrupt:
        print("\nKeyboardInterrupt")
    except Exception as e:
        print(f"❌ {PROCESS_KEY} 실행 오류: {e}")
    finally:
        # 완료 신호 — Manager_controll 의 _status_monitor_loop 이 0 이 되길 폴링
        try:
            present_ref.update({f'{PROCESS_KEY}_present': 0})
            print(f"✅ {PROCESS_KEY}_present → 0 (다음 공정으로 진행 신호)")
        except Exception as e:
            print(f"present 리셋 오류: {e}")
        _clear_step()
        try: node.destroy_node()
        except Exception: pass
        try: rclpy.shutdown()
        except Exception: pass


if __name__ == "__main__":
    main()
