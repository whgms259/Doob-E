"""Manage_jog.py — 조이스틱 컨트롤 단독 창

ManagerUi_process11.py 의 RobotJoystickMonitorUI 를 그대로 분리한 독립 실행 파일.
 - 조이스틱 연결 상태 표시 / 재스캔
 - 서·동·남·북 버튼으로 스틱 모드(XYZ · ABC · J123 · J456) 전환
 - L-스틱 X/Y, R-스틱 Y 실시간 수치값 표시
 - TCP 조그 / 관절 조그 / MoveL 설정 위치 이동 포함
"""

import os
import sys
import math
import threading
import time
import queue
from datetime import datetime

import rclpy
import DR_init
import firebase_admin
from firebase_admin import credentials, db
from sensor_msgs.msg import JointState
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QGroupBox, QGridLayout, QScrollArea, QLineEdit,
)
from PySide6.QtCore import Qt, Signal, Slot, QTimer

try:
    from inputs import get_gamepad
    JOYSTICK_AVAILABLE = True
except ImportError:
    JOYSTICK_AVAILABLE = False

# ── 공통 상수 ─────────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
JSON_KEY    = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
DB_URL      = ('https://bingsu-robot-8ee64-default-rtdb'
               '.asia-southeast1.firebasedatabase.app')

JOY_THRESHOLD     = 15000
# 안전 재송신 주기 (같은 상태 유지 시) — Doosan jog watchdog 보다 짧게
# 0.3 → 1.0 으로 늘림. 상태 변화 시엔 dispatcher 가 즉시 발사하므로 반응성과 무관.
JOY_STEP_INTERVAL = 1.0
JOINT_STEPS       = [90.0, 90.0, 90.0, 90.0, 90.0, 90.0]
TCP_JOG_VELS      = [50.0, 50.0, 50.0, 50.0, 50.0, 50.0]


# ─── 전역 DSR2 직렬화 락 ─────────────────────────────────────────────────────
# DSR_ROBOT2 의 service-client 는 내부적으로 rclpy.spin_until_future_complete 를
# 호출하는데, 같은 노드 위에서 여러 스레드가 동시에 spin 하면
# "generator already executing" 으로 실패한다 (rclpy 의 generator 가 재진입 불가).
#
# 증상: TCP/관절 sync loop, jog dispatcher, 그리퍼 DO/DI, Manage_act 의 poll loop 등
#       여러 스레드가 set_digital_output / get_digital_input / get_current_posx
#       등을 동시에 호출 → set_digital_output 이 실재 로봇에 안 가거나 (silent fail),
#       get_digital_input 이 0/None 으로 떨어져서 그리퍼 DI 검증이 항상 실패.
#
# 해결: DR_init 에 단일 lock 을 attach 해 모든 컴포넌트(Manage_jog, Manage_act,
#       Manage_3dview …) 가 동일 인스턴스를 공유하도록 한다. 첫 import 시 1회만 생성.
def _get_shared_dsr_lock():
    lk = getattr(DR_init, '_dsr_call_lock', None)
    if lk is None:
        lk = threading.Lock()
        setattr(DR_init, '_dsr_call_lock', lk)
    return lk


# ─── Jog Dispatcher — latest-wins 워커 스레드 ────────────────────────────────
# 문제: 기존 코드는 (a) 0.3초 주기 재송신, (b) non-blocking lock 으로 명령 drop,
#       (c) 이벤트마다 from DSR_ROBOT2 import jog 반복 → 조이스틱 반응 ~300~600ms 지연.
# 해결: 단일 워커 스레드가 "현재 원하는 jog 상태" 1개만 유지.
#       UI/조이스틱은 set() 으로 상태만 바꾸고 즉시 리턴 → 워커가 깨어나 DSR 호출.
#       동일 상태면 재전송 안 함 (CPU/IPC 낭비 X). 변화 시 즉시 반응.
class _JogDispatcher:
    def __init__(self, dsr_lock):
        self._target = None        # (axis, ref, vel) or None=stop
        self._target_lock = threading.Lock()
        self._dsr_lock = dsr_lock  # 다른 DSR2 호출과 직렬화
        self._event = threading.Event()
        self._last_sent = None
        # jog 함수 1회 lazy import 후 보관
        self._jog_fn = None
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _ensure_jog_fn(self):
        if self._jog_fn is None:
            try:
                from DSR_ROBOT2 import jog as _jog
                self._jog_fn = _jog
            except Exception as e:
                print(f"⚠ DSR jog import 실패: {e}")
        return self._jog_fn

    def set(self, axis, ref, vel):
        """원하는 jog 상태 설정 — 즉시 리턴 (워커가 비동기 처리)."""
        target = None if abs(float(vel)) < 1e-6 else (int(axis), int(ref), float(vel))
        with self._target_lock:
            if target == self._target:
                return
            self._target = target
        self._event.set()

    def stop(self):
        self.set(0, 0, 0)

    def _send(self, target):
        fn = self._ensure_jog_fn()
        if fn is None:
            return
        # blocking acquire — 명령을 절대 잃지 않음 (dispatcher 가 단일 워커이므로
        # 다른 DSR2 호출과만 경쟁, 이내 풀림)
        with self._dsr_lock:
            if target is None:
                fn(0, 0, 0)
            else:
                fn(target[0], target[1], target[2])

    def _loop(self):
        SAFETY_REFIRE = 1.0   # 같은 상태 유지 시 안전 재송신 주기
        while True:
            triggered = self._event.wait(timeout=SAFETY_REFIRE)
            self._event.clear()
            with self._target_lock:
                t = self._target
            try:
                if triggered and t != self._last_sent:
                    # 상태 변화 — 즉시 발사 (반응성 핵심)
                    self._send(t)
                    self._last_sent = t
                elif not triggered and t is not None:
                    # 같은 상태 안전 재송신 (Doosan watchdog 대비)
                    self._send(t)
            except Exception as e:
                print(f"Jog dispatcher 오류: {e}")


# ── ROS2 조인트 상태 수신 노드 — robot_live_data 로 전송 ──────────────────────
class RobotLiveSubscriber(Node):
    def __init__(self, firebase_live_ref):
        super().__init__('manage_jog_node', namespace=ROBOT_ID)
        self.firebase_live_ref = firebase_live_ref
        self.create_subscription(
            JointState, f'/{ROBOT_ID}/joint_states',
            self.joint_callback, 10)

    def joint_callback(self, msg):
        try:
            if len(msg.position) >= 6:
                self.firebase_live_ref.update({
                    "j1": round(math.degrees(msg.position[0]), 2),
                    "j2": round(math.degrees(msg.position[1]), 2),
                    "j3": round(math.degrees(msg.position[2]), 2),
                    "j4": round(math.degrees(msg.position[3]), 2),
                    "j5": round(math.degrees(msg.position[4]), 2),
                    "j6": round(math.degrees(msg.position[5]), 2),
                    "timestamp": datetime.now().strftime("%H:%M:%S"),
                })
        except Exception:
            pass


# ══════════════════════════════════════════════════════════════════════════════
# 조이스틱 컨트롤러 UI (기존 RobotJoystickMonitorUI)
# ══════════════════════════════════════════════════════════════════════════════
class RobotJoystickMonitorUI(QWidget):
    joy_raw_signal        = Signal(str, str)
    joy_axis_signal       = Signal(str)
    modifier_signal       = Signal(bool)
    pos_sync_signal       = Signal(list)
    joint_pos_signal      = Signal(list)
    status_signal         = Signal(str)
    joy_connection_signal = Signal(bool)
    joy_mode_request      = Signal(str)
    grip_state_signal     = Signal(int, int)  # do_close, do_open — 워커→UI

    def __init__(self, node):
        super().__init__()
        self.node              = node
        self.is_robot_moving   = False
        self.is_joint_moving   = False
        self.cmd_queue         = queue.Queue()
        self.modifier_held     = False
        self.current_pos       = None
        self.current_joint_pos = None
        # ★ 모든 DSR_ROBOT2 호출 경로(이 파일 내 + Manage_act 등 다른 컴포넌트)
        #   가 단일 lock 인스턴스를 공유한다. DR_init 에 attach 해 둠.
        self._jog_dispatcher = None   # 락 정의 후 생성
        self.present_ref       = db.reference('current_status')
        # Manager_3dview 와 동일 채널 — Manage_act/3dview 가 폴링해서 UI 동기
        try:
            self._grip_cmd_ref = db.reference('manager_3dview/gripper_cmd')
        except Exception:
            self._grip_cmd_ref = None
        self._jog_lock         = _get_shared_dsr_lock()
        # 즉각 반응형 jog dispatcher — UI/조이스틱은 set() 만 호출, 워커가 비동기 송신
        self._jog_dispatcher   = _JogDispatcher(self._jog_lock)

        # 조이스틱 제어 모드 (게임패드 버튼 또는 UI 버튼으로 전환)
        # "XYZ"  : L-X→X,  L-Y→Y,  R-Y→Z   (서버튼, BTN_NORTH 코드)
        # "ABC"  : L-X→A,  L-Y→B,  R-Y→C   (동버튼, BTN_EAST)
        # "J123" : L-X→J1, L-Y→J2, R-Y→J3  (남버튼, BTN_SOUTH)
        # "J456" : L-X→J4, L-Y→J5, R-Y→J6  (북버튼, BTN_WEST 코드)
        self.stick_mode = "XYZ"

        try:
            import DSR_ROBOT2
            self.dr2 = DSR_ROBOT2
            self.dr2.g_node = self.node
            print("✅ DSR_ROBOT2 임포트 완료")
        except Exception as e:
            print(f"❌ DSR_ROBOT2 임포트 실패: {e}")
            self.dr2 = None

        self._init_ui()

        threading.Thread(target=self.robot_worker, daemon=True).start()
        threading.Thread(target=self._tcp_sync_loop,   daemon=True).start()
        threading.Thread(target=self._joint_sync_loop, daemon=True).start()

        if JOYSTICK_AVAILABLE:
            threading.Thread(target=self.joystick_loop, daemon=True).start()
        else:
            print("⚠️ 조이스틱 없음 (pip install inputs)")

        self.joy_raw_signal.connect(self.update_joy_display)
        self.joy_axis_signal.connect(self.update_axis_display)
        self.modifier_signal.connect(self.update_modifier_display)
        self.pos_sync_signal.connect(self.apply_pos_sync)
        self.joint_pos_signal.connect(self.apply_joint_pos_sync)
        self.status_signal.connect(self.robot_status.setText)
        self.joy_connection_signal.connect(self._on_joy_connection)
        self.joy_mode_request.connect(self._set_stick_mode)
        # 조이스틱 D-pad → 그리퍼 (워커 스레드가 emit, 메인이 처리)
        self.grip_state_signal.connect(self._on_grip_state)
        QTimer.singleShot(100, self._check_joystick_connection)

        # Manage_save 의 조이스틱 선택 상태 폴링 (Firebase manage_save/joystick_state)
        try:
            self._joy_state_ref = db.reference('manage_save/joystick_state')
        except Exception:
            self._joy_state_ref = None
        self._joy_state_timer = QTimer()
        self._joy_state_timer.timeout.connect(self._poll_joy_state)
        self._joy_state_timer.start(500)

    def _init_ui(self):
        self.setStyleSheet("background-color: #F4F7F9; font-family: 'Malgun Gothic';")
        main_layout = QVBoxLayout(self)
        scroll      = QScrollArea()
        scroll.setWidgetResizable(True)
        content     = QWidget()
        sl          = QVBoxLayout(content)

        # 1. 조이스틱 모니터 — 연결 상태 + 4개 축 실시간 값
        joy_group  = QGroupBox("🎮 조이스틱 실시간 모니터")
        joy_layout = QGridLayout(joy_group)

        joy_layout.addWidget(QLabel("연결 상태:"), 0, 0)
        self.joy_conn_label = QLabel("확인 중...")
        self.joy_conn_label.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #888;")
        joy_layout.addWidget(self.joy_conn_label, 0, 1, 1, 2)
        self.btn_joy_scan = QPushButton("🔄 재스캔 / 연결")
        self.btn_joy_scan.setFixedHeight(28)
        self.btn_joy_scan.setStyleSheet(
            "background-color: #D6EAF8; color: #1B4F72; font-weight: bold;")
        self.btn_joy_scan.clicked.connect(self._check_joystick_connection)
        joy_layout.addWidget(self.btn_joy_scan, 0, 3)

        self.joy_code_label  = QLabel("대기 중...")
        self.joy_value_label = QLabel("0")
        self.joy_axis_label  = QLabel("—")
        self.modifier_label  = QLabel("해제 ⬜")
        for lbl in (self.joy_code_label, self.joy_value_label):
            lbl.setStyleSheet("font-size: 13px; font-weight: bold; color: #0056b3;")
        self.joy_axis_label.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: #27ae60;")
        self.modifier_label.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: #888;")
        joy_layout.addWidget(QLabel("이벤트 코드:"), 1, 0)
        joy_layout.addWidget(self.joy_code_label,   1, 1)
        joy_layout.addWidget(QLabel("값:"),          1, 2)
        joy_layout.addWidget(self.joy_value_label,  1, 3)
        joy_layout.addWidget(QLabel("제어 축:"),     2, 0)
        joy_layout.addWidget(self.joy_axis_label,   2, 1)
        joy_layout.addWidget(QLabel("A버튼(modifier):"), 2, 2)
        joy_layout.addWidget(self.modifier_label,   2, 3)

        self.lx_val = QLabel("0")
        self.ly_val = QLabel("0")
        self.rx_val = QLabel("0")
        self.ry_val = QLabel("0")
        for v in (self.lx_val, self.ly_val, self.rx_val, self.ry_val):
            v.setAlignment(Qt.AlignCenter)
            v.setStyleSheet(
                "font-family: monospace; font-size: 14px; font-weight: bold;"
                " color: #1B4F72; background: #EBF5FB; border: 1px solid #AED6F1;"
                " padding: 3px;")
        joy_layout.addWidget(QLabel("<b>L-스틱 X</b>"), 3, 0, Qt.AlignCenter)
        joy_layout.addWidget(self.lx_val, 3, 1)
        joy_layout.addWidget(QLabel("<b>L-스틱 Y</b>"), 3, 2, Qt.AlignCenter)
        joy_layout.addWidget(self.ly_val, 3, 3)
        joy_layout.addWidget(QLabel("<b>R-스틱 X</b>"), 4, 0, Qt.AlignCenter)
        joy_layout.addWidget(self.rx_val, 4, 1)
        joy_layout.addWidget(QLabel("<b>R-스틱 Y</b>"), 4, 2, Qt.AlignCenter)
        joy_layout.addWidget(self.ry_val, 4, 3)
        sl.addWidget(joy_group)

        # 1b. 조이스틱 제어 모드 — 게임패드 또는 UI 버튼으로 선택
        mode_group  = QGroupBox("🎯 조이스틱 제어 모드 (게임패드 버튼 또는 아래 버튼으로 선택)")
        mode_layout = QGridLayout(mode_group)

        self.btn_mode_xyz  = QPushButton("🧭 서 버튼  ·  X  ·  Y  ·  Z")
        self.btn_mode_abc  = QPushButton("🧭 동 버튼  ·  A  ·  B  ·  C")
        self.btn_mode_j123 = QPushButton("🧭 남 버튼  ·  J1 ·  J2 ·  J3")
        self.btn_mode_j456 = QPushButton("🧭 북 버튼  ·  J4 ·  J5 ·  J6")
        for b in (self.btn_mode_xyz, self.btn_mode_abc,
                  self.btn_mode_j123, self.btn_mode_j456):
            b.setCheckable(True)
            b.setFixedHeight(38)
            b.setStyleSheet(
                "QPushButton { background-color: #EAEDED; font-weight: bold; font-size: 13px; }"
                " QPushButton:checked { background-color: #2874A6; color: white; }")
        self.btn_mode_xyz.setChecked(True)
        self.btn_mode_xyz.clicked.connect(lambda:  self._set_stick_mode("XYZ"))
        self.btn_mode_abc.clicked.connect(lambda:  self._set_stick_mode("ABC"))
        self.btn_mode_j123.clicked.connect(lambda: self._set_stick_mode("J123"))
        self.btn_mode_j456.clicked.connect(lambda: self._set_stick_mode("J456"))
        mode_layout.addWidget(self.btn_mode_xyz,  0, 0)
        mode_layout.addWidget(self.btn_mode_abc,  0, 1)
        mode_layout.addWidget(self.btn_mode_j123, 1, 0)
        mode_layout.addWidget(self.btn_mode_j456, 1, 1)

        self.current_mode_label = QLabel(
            "현재 모드: XYZ   ·   L-X→X,  L-Y→Y,  R-Y→Z")
        self.current_mode_label.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #2874A6;"
            " background: #EBF5FB; padding: 6px; border: 1px solid #AED6F1;")
        mode_layout.addWidget(self.current_mode_label, 2, 0, 1, 2)
        sl.addWidget(mode_group)

        # 2. 매핑 안내
        map_group  = QGroupBox("📋 조이스틱 매핑 안내")
        map_layout = QVBoxLayout(map_group)
        for text in [
            "게임패드 버튼으로 모드 전환 (inputs 라이브러리의 북·서 코드 뒤바뀜을 반영)",
            "    🔵 서(W)  → X / Y / Z",
            "    🟢 동(E)  → A / B / C",
            "    🟡 남(S)  → J1 / J2 / J3",
            "    🔴 북(N)  → J4 / J5 / J6",
            "각 모드에서 L-스틱 X → 첫축, L-스틱 Y → 둘째축, R-스틱 Y → 셋째축",
            "R-스틱 X 는 모든 모드에서 미사용 · 스틱 놓으면 즉시 정지",
            "🤏 BTN_SELECT 누를 때마다 그리퍼 닫기 ↔ 열기 토글",
            "📍 D-pad ←/→ (HAT0X) = 공정 선택 변경  (Manage_save 와 연동)",
            "📍 D-pad ↑/↓ (HAT0Y) = 현재 공정의 스텝 변경  (Manage_save 와 연동)",
        ]:
            l = QLabel(f"• {text}")
            l.setStyleSheet("font-size: 12px;")
            map_layout.addWidget(l)
        sl.addWidget(map_group)

        # 2a. Manage_save 와 동기되는 조이스틱 선택 banner
        self.selection_banner = QLabel("🎮 조이스틱 선택 (Manage_save 동기): —")
        self.selection_banner.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: white;"
            " background: #2874A6; padding: 8px; border: 2px solid #1F4E79;")
        self.selection_banner.setAlignment(Qt.AlignCenter)
        sl.addWidget(self.selection_banner)

        # 2b. 그리퍼 수동 제어 (Manager_3dview 와 동일 인터페이스)
        grip_group = QGroupBox("🤏 그리퍼 수동 제어 (RG2)")
        grip_layout = QGridLayout(grip_group)

        self.btn_grip_open = QPushButton("🟢 열기 (DO2)")
        self.btn_grip_open.setFixedHeight(36)
        self.btn_grip_open.setStyleSheet(
            "background-color: #27AE60; color: white; font-weight: bold;")
        self.btn_grip_open.clicked.connect(self._gripper_open)

        self.btn_grip_close = QPushButton("🔴 닫기 (DO1)")
        self.btn_grip_close.setFixedHeight(36)
        self.btn_grip_close.setStyleSheet(
            "background-color: #C0392B; color: white; font-weight: bold;")
        self.btn_grip_close.clicked.connect(self._gripper_close)

        self.btn_grip_stop = QPushButton("⚪ 정지 (DO1·DO2 OFF)")
        self.btn_grip_stop.setFixedHeight(36)
        self.btn_grip_stop.setStyleSheet(
            "background-color: #7F8C8D; color: white; font-weight: bold;")
        self.btn_grip_stop.clicked.connect(self._gripper_stop)

        self.grip_state_label = QLabel("상태: ⚪ OFF")
        self.grip_state_label.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #555;"
            " background: #EBF5FB; padding: 4px 8px; border: 1px solid #AED6F1;")

        grip_layout.addWidget(self.btn_grip_open,  0, 0)
        grip_layout.addWidget(self.btn_grip_close, 0, 1)
        grip_layout.addWidget(self.btn_grip_stop,  0, 2)
        grip_layout.addWidget(self.grip_state_label, 0, 3, 1, 2)
        sl.addWidget(grip_group)

        # 3. 관절 조그
        joint_group  = QGroupBox("🦾 관절(Joint) 조그 제어")
        joint_layout = QGridLayout(joint_group)
        for col, (header, stretch) in enumerate(
                zip(["축", "−", "+", "스텝(°)", "현재 위치(°)"], [2, 1, 1, 2, 2])):
            lbl = QLabel(f"<b>{header}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            joint_layout.addWidget(lbl, 0, col)
            joint_layout.setColumnStretch(col, stretch)

        self.j_step_inputs  = []
        self.j_pos_displays = []
        for i, (name, step) in enumerate(
                zip(["J1", "J2", "J3", "J4", "J5", "J6"], JOINT_STEPS)):
            joint_layout.addWidget(QLabel(f"<b>{name}</b>"), i + 1, 0)
            step_inp = QLineEdit(str(step))
            step_inp.setFixedWidth(70)
            self.j_step_inputs.append(step_inp)
            btn_m = QPushButton("−")
            btn_m.setStyleSheet(
                "background-color: #E74C3C; color: white; font-weight: bold; height: 28px;")
            btn_m.clicked.connect(lambda _, a=i: self.movej_step(a, -1))
            btn_p = QPushButton("+")
            btn_p.setStyleSheet(
                "background-color: #3498DB; color: white; font-weight: bold; height: 28px;")
            btn_p.clicked.connect(lambda _, a=i: self.movej_step(a, 1))
            pos_disp = QLineEdit("—")
            pos_disp.setReadOnly(True)
            pos_disp.setFixedWidth(70)
            pos_disp.setStyleSheet(
                "color: #1A5276; font-weight: bold;"
                " background: #D5E8D4; border: 1px solid #82B366;")
            self.j_pos_displays.append(pos_disp)
            joint_layout.addWidget(btn_m,    i + 1, 1)
            joint_layout.addWidget(btn_p,    i + 1, 2)
            joint_layout.addWidget(step_inp, i + 1, 3)
            joint_layout.addWidget(pos_disp, i + 1, 4)

        sep = QLabel("── MoveJ 절대 이동 목표 (°) ──")
        sep.setStyleSheet("color: #8E44AD; font-weight: bold; margin-top: 4px;")
        joint_layout.addWidget(sep, 7, 0, 1, 5)

        self.j_target_inputs = []
        target_row = QHBoxLayout()
        _j_defaults = ["0.0", "0.0", "90.0", "0.0", "90.0", "0.0"]
        for i in range(6):
            lbl = QLabel(f"J{i+1}")
            lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            inp = QLineEdit(_j_defaults[i])
            inp.setFixedWidth(58)
            inp.setStyleSheet("font-weight: bold;")
            self.j_target_inputs.append(inp)
            target_row.addWidget(lbl)
            target_row.addWidget(inp)
        tw = QWidget(); tw.setLayout(target_row)
        joint_layout.addWidget(tw, 8, 0, 1, 5)

        movej_row = QHBoxLayout()
        copy_j_btn = QPushButton("현재 위치 → 목표 복사")
        copy_j_btn.setStyleSheet(
            "background-color: #8E44AD; color: white; height: 32px; font-weight: bold;")
        copy_j_btn.clicked.connect(self.copy_joint_pos_to_target)
        movej_abs_btn = QPushButton("🚀  MoveJ 절대 이동")
        movej_abs_btn.setStyleSheet(
            "background-color: #6C3483; color: white; height: 35px; font-weight: bold;")
        movej_abs_btn.clicked.connect(self.execute_movej)
        movej_row.addWidget(copy_j_btn)
        movej_row.addWidget(movej_abs_btn)
        joint_layout.addLayout(movej_row, 9, 0, 1, 5)
        sl.addWidget(joint_group)

        # 4. TCP 조그
        ctrl_group  = QGroupBox("🕹️ TCP 조그 제어  (누르는 동안 이동 / 떼면 정지)")
        ctrl_layout = QGridLayout(ctrl_group)
        for col, (header, stretch) in enumerate(
                zip(["축", "−", "+", "속도(mm·s / °·s)", "현재 위치"], [2, 1, 1, 2, 2])):
            lbl = QLabel(f"<b>{header}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            ctrl_layout.addWidget(lbl, 0, col)
            ctrl_layout.setColumnStretch(col, stretch)

        t_names = ["X  (mm)", "Y  (mm)", "Z  (mm)", "A  (°)", "B  (°)", "C  (°)"]
        self.t_speed_inputs = []
        self.pos_edits      = []
        for i, (name, vel) in enumerate(zip(t_names, TCP_JOG_VELS)):
            ctrl_layout.addWidget(QLabel(f"<b>{name}</b>"), i + 1, 0)
            speed_inp = QLineEdit(str(vel))
            speed_inp.setFixedWidth(70)
            self.t_speed_inputs.append(speed_inp)
            # jog_axis: 6~11 = TASK X,Y,Z,rx,ry,rz (6-indexed), ref=0 BASE frame
            btn_m = QPushButton("−")
            btn_m.setStyleSheet(
                "background-color: #E74C3C; color: white; font-weight: bold; height: 28px;")
            btn_m.pressed.connect(
                lambda a=i: self.run_jog(a + 6, 0,
                                         -abs(float(self.t_speed_inputs[a].text() or 0))))
            btn_m.released.connect(lambda a=i: self.run_jog(a + 6, 0, 0))
            btn_p = QPushButton("+")
            btn_p.setStyleSheet(
                "background-color: #3498DB; color: white; font-weight: bold; height: 28px;")
            btn_p.pressed.connect(
                lambda a=i: self.run_jog(a + 6, 0,
                                          abs(float(self.t_speed_inputs[a].text() or 0))))
            btn_p.released.connect(lambda a=i: self.run_jog(a + 6, 0, 0))
            pos_disp = QLineEdit("—")
            pos_disp.setReadOnly(True)
            pos_disp.setStyleSheet(
                "color: #1A5276; font-weight: bold;"
                " background: #D5E8D4; border: 1px solid #82B366;")
            self.pos_edits.append(pos_disp)
            ctrl_layout.addWidget(btn_m,     i + 1, 1)
            ctrl_layout.addWidget(btn_p,     i + 1, 2)
            ctrl_layout.addWidget(speed_inp, i + 1, 3)
            ctrl_layout.addWidget(pos_disp,  i + 1, 4)
        sl.addWidget(ctrl_group)

        # 5. 설정 위치 이동 (MoveL)
        target_group  = QGroupBox("📍 설정 위치 이동 (TCP MoveL)")
        target_layout = QGridLayout(target_group)
        for col, (header, stretch) in enumerate(
                zip(["축", "설정 위치 입력"], [1, 3])):
            lbl = QLabel(f"<b>{header}</b>")
            lbl.setAlignment(Qt.AlignCenter)
            target_layout.addWidget(lbl, 0, col)
            target_layout.setColumnStretch(col, stretch)
        target_names   = ["X  (mm)", "Y  (mm)", "Z  (mm)", "A  (°)", "B  (°)", "C  (°)"]
        target_default = [400.0, 0.0, 400.0, 100.0, -180.0, 80.0]
        self.target_edits = []
        for i, (name, default) in enumerate(zip(target_names, target_default)):
            target_layout.addWidget(QLabel(f"<b>{name}</b>"), i + 1, 0)
            t_inp = QLineEdit(str(default))
            t_inp.setStyleSheet("font-weight: bold;")
            self.target_edits.append(t_inp)
            target_layout.addWidget(t_inp, i + 1, 1)
        btn_row = QHBoxLayout()
        copy_btn = QPushButton("현재 위치 복사 →")
        copy_btn.setStyleSheet(
            "background-color: #8E44AD; color: white; height: 35px; font-weight: bold;")
        copy_btn.clicked.connect(self.copy_current_to_target)
        go_btn = QPushButton("🚀  설정 위치로 이동  (MoveL)")
        go_btn.setStyleSheet(
            "background-color: #27AE60; color: white; height: 35px; font-weight: bold;")
        go_btn.clicked.connect(self.execute_movel_target)
        btn_row.addWidget(copy_btn)
        btn_row.addWidget(go_btn)
        target_layout.addLayout(btn_row, len(target_names) + 1, 0, 1, 2)
        sl.addWidget(target_group)

        # 6. 상태 & 비상 정지
        status_row = QHBoxLayout()
        self.robot_status = QLabel("🤖 로봇: 연결 확인 중")
        status_row.addWidget(self.robot_status)
        status_row.addStretch()
        reset_btn = QPushButton("리셋")
        reset_btn.clicked.connect(self.reset_flag)
        status_row.addWidget(reset_btn)
        sl.addLayout(status_row)

        stop_btn = QPushButton("🛑 EMERGENCY STOP")
        stop_btn.setStyleSheet(
            "background-color: #C0392B; color: white;"
            " height: 55px; font-weight: bold; font-size: 16px;")
        stop_btn.clicked.connect(self.emergency_stop)
        sl.addWidget(stop_btn)

        scroll.setWidget(content)
        main_layout.addWidget(scroll)

    # ── 조이스틱 연결 / 모드 ──────────────────────────────────────────────────
    @staticmethod
    def _refresh_inputs_devices():
        """`inputs` 라이브러리의 device list 강제 재스캔.

        inputs 는 모듈 로드 시 1회만 /dev/input/event* 를 스캔하고 캐시함.
        USB 조이스틱을 빼고 다시 꽂으면 device 경로가 바뀔 수 있는데
        (예: /dev/input/event10 → event11) 캐시는 옛 경로를 들고 있어서
        get_gamepad() 가 계속 실패 → '재연결시 연결 안 됨' 의 원인.

        DeviceManager 를 새로 만들어 inputs.devices 에 덮어씌우면 다시 스캔.
        단, 일부 시스템에서 _find_leds 가 KeyError('LED') 로 죽으므로
        해당 단계만 no-op 로 우회하는 서브클래스 사용."""
        try:
            import inputs
            from inputs import DeviceManager

            class _SafeDM(DeviceManager):
                def _find_leds(self):
                    # 시스템에 따라 LED 타입 코드가 없어 KeyError 발생 → 회피
                    self.leds = []

            inputs.devices = _SafeDM()
            return True
        except Exception as e:
            print(f"⚠ inputs 재스캔 실패: {e}")
            return False

    def _check_joystick_connection(self):
        """🔄 재스캔/연결 버튼 — device list 강제 갱신 후 확인."""
        self._refresh_inputs_devices()
        try:
            from inputs import devices
            pads = list(getattr(devices, 'gamepads', []))
            if pads:
                name = str(pads[0])
                self._on_joy_connection(True, name)
                return
        except Exception as e:
            print(f"조이스틱 검사 오류: {e}")
        self._on_joy_connection(False)

    @Slot(bool)
    def _on_joy_connection(self, ok, name=""):
        if ok:
            txt = f"✅ 연결됨{(' — ' + name) if name else ''}"
            self.joy_conn_label.setText(txt)
            self.joy_conn_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #27AE60;")
        else:
            self.joy_conn_label.setText("❌ 미연결 — USB 확인 후 재스캔")
            self.joy_conn_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #C0392B;")

    @Slot(str)
    def _set_stick_mode(self, mode):
        if mode not in ("XYZ", "ABC", "J123", "J456"):
            return
        self.stick_mode = mode
        self.btn_mode_xyz.setChecked(mode == "XYZ")
        self.btn_mode_abc.setChecked(mode == "ABC")
        self.btn_mode_j123.setChecked(mode == "J123")
        self.btn_mode_j456.setChecked(mode == "J456")
        mode_desc = {
            "XYZ":  "L-X→X,  L-Y→Y,  R-Y→Z",
            "ABC":  "L-X→A,  L-Y→B,  R-Y→C",
            "J123": "L-X→J1, L-Y→J2, R-Y→J3",
            "J456": "L-X→J4, L-Y→J5, R-Y→J6",
        }[mode]
        self.current_mode_label.setText(f"현재 모드: {mode}   ·   {mode_desc}")
        self.stop_jog()

    def _axis_name(self, axis):
        names = ["J1", "J2", "J3", "J4", "J5", "J6", "X", "Y", "Z", "A", "B", "C"]
        return names[axis] if 0 <= axis < len(names) else f"AX{axis}"

    # ── 슬롯 ──────────────────────────────────────────────────────────────────
    @Slot(str, str)
    def update_joy_display(self, code, value):
        self.joy_code_label.setText(code)
        self.joy_value_label.setText(value)
        if   code == 'ABS_X':  self.lx_val.setText(value)
        elif code == 'ABS_Y':  self.ly_val.setText(value)
        elif code == 'ABS_RX': self.rx_val.setText(value)
        elif code == 'ABS_RY': self.ry_val.setText(value)

    @Slot(str)
    def update_axis_display(self, axis_name):
        self.joy_axis_label.setText(axis_name)

    @Slot(bool)
    def update_modifier_display(self, held):
        if held:
            self.modifier_label.setText("누름 ✅")
            self.modifier_label.setStyleSheet(
                "font-size: 14px; font-weight: bold; color: #e74c3c;")
        else:
            self.modifier_label.setText("해제 ⬜")
            self.modifier_label.setStyleSheet(
                "font-size: 14px; font-weight: bold; color: #888;")

    @Slot(list)
    def apply_pos_sync(self, pos):
        for i in range(6):
            self.pos_edits[i].setText(f"{pos[i]:.2f}")
        self.robot_status.setText("🤖 로봇: 정상 연결됨")

    @Slot(list)
    def apply_joint_pos_sync(self, pos):
        for i, w in enumerate(self.j_pos_displays):
            w.setText(f"{pos[i]:.2f}")

    def reset_flag(self):
        self.is_robot_moving = False
        self.is_joint_moving = False
        while not self.cmd_queue.empty():
            try: self.cmd_queue.get_nowait()
            except: break
        self.robot_status.setText("🤖 리셋 완료")

    def copy_current_to_target(self):
        if self.current_pos:
            for i in range(6):
                self.target_edits[i].setText(f"{self.current_pos[i]:.2f}")

    def copy_joint_pos_to_target(self):
        if self.current_joint_pos:
            for i, w in enumerate(self.j_target_inputs):
                w.setText(f"{self.current_joint_pos[i]:.2f}")

    def _tcp_sync_loop(self):
        # 가상 모드 보정 헬퍼 — emulator 가 set_tcp 무시하고 flange 좌표를
        # 반환하므로 RG2 길이만큼 더해 TCP(그리퍼 끝) 좌표로 변환해 표시.
        try:
            import sys, os as _os
            _sys_path_added = _os.path.join(
                _os.path.dirname(_os.path.abspath(__file__)), 'src', 'process')
            if _sys_path_added not in sys.path:
                sys.path.insert(0, _sys_path_added)
            from _tcp_setup import flange_pose_to_tcp_pose as _f2t
        except Exception:
            _f2t = lambda p: p   # 헬퍼 못 찾으면 보정 없이 raw 표시

        while True:
            time.sleep(0.2)
            if self.is_robot_moving or not self.cmd_queue.empty():
                continue
            try:
                from DSR_ROBOT2 import get_current_posx
                # 공유 락으로 직렬화 — 다른 스레드의 DSR2 호출과 generator 재진입 방지
                with self._jog_lock:
                    pos, _ = get_current_posx()
                if pos:
                    pos_tcp = _f2t(list(pos))
                    self.current_pos = list(pos_tcp)
                    self.pos_sync_signal.emit(list(pos_tcp))
            except:
                pass

    def _joint_sync_loop(self):
        while True:
            time.sleep(0.2)
            if self.is_joint_moving:
                continue
            try:
                from DSR_ROBOT2 import get_current_posj
                with self._jog_lock:
                    pos = get_current_posj()
                if pos:
                    self.current_joint_pos = list(pos)
                    self.joint_pos_signal.emit(list(pos))
            except:
                pass

    # ── TCP 조그 — dispatcher 위임 (즉시 리턴, 워커가 비동기 송신) ────────────
    def run_jog(self, axis, ref, speed):
        # UI 버튼 pressed → 원하는 jog 상태 설정. 동일 상태면 dispatcher 자동 무시.
        # 누름/뗌 폭주에도 latest-wins 로 안정.
        try:
            self._jog_dispatcher.set(axis, ref, speed)
        except Exception as e:
            print(f"Jog 오류: {e}")

    def stop_jog(self):
        # released → 정지 요청. dispatcher 가 즉시 jog(0,0,0) 발사.
        try:
            self._jog_dispatcher.stop()
        except Exception as e:
            print(f"Jog 정지 오류: {e}")

    # ── 그리퍼 수동 제어 (OnRobot RG2 Modbus TCP) ────────────────────────────
    def _gripper_set(self, do_close, do_open):
        """do_close / do_open 인자 의미는 그대로 유지 (UI 시그널 호환):
            do_close=1, do_open=0  →  완전 닫힘
            do_close=0, do_open=1  →  완전 열림
            do_close=0, do_open=0  →  현재 위치 유지

        디지털 I/O 가 연결되지 않은 환경 — modbus_griper_test.py 의 RG 클래스
        패턴을 사용해 Modbus TCP 로 직접 그리퍼 제어 (gripper_modbus 모듈)."""
        try:
            import gripper_modbus as gm
        except Exception as e:
            print(f"❌ gripper_modbus import 실패 — 그리퍼 명령 불가: {e}")
            return

        with self._jog_lock:
            try:
                if do_close:
                    print("🤏 그리퍼 닫기 (Modbus)")
                    gm.gripper_close()
                elif do_open:
                    print("🤏 그리퍼 열기 (Modbus)")
                    gm.gripper_open()
                else:
                    print("🤏 그리퍼 정지 (현재 위치 유지)")
                    gm.gripper_stop()
            except Exception as e:
                print(f"❌ 그리퍼 명령 실패: {e}")
                return

            # UI 표시 즉시 갱신
            self.grip_state_signal.emit(do_close, do_open)

            # Firebase 동기화 — 다른 UI (Manage_act, Manager_3dview) 가 폴링
            try:
                if self._grip_cmd_ref is not None:
                    if do_close:   st = 'close'
                    elif do_open:  st = 'open'
                    else:          st = 'stop'
                    self._grip_cmd_ref.set({
                        'state': st,
                        'ts': datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f'),
                        'src': 'manage_jog',
                    })
            except Exception:
                pass

    def _gripper_close(self):
        self._gripper_set(do_close=1, do_open=0)

    def _gripper_open(self):
        self._gripper_set(do_close=0, do_open=1)

    def _gripper_stop(self):
        self._gripper_set(do_close=0, do_open=0)

    def _poll_joy_state(self):
        """Manage_save 가 publish 한 조이스틱 선택 상태를 banner 에 표시."""
        if self._joy_state_ref is None:
            return
        try:
            d = self._joy_state_ref.get() or {}
        except Exception:
            return
        if not isinstance(d, dict):
            return
        try:
            pidx = int(d.get('process_idx', 0))
            name = str(d.get('name', ''))
            step = int(d.get('step_idx', 0))
            self.selection_banner.setText(
                f"🎮 조이스틱 선택 (Manage_save 동기): [{pidx:2d}] {name}  ·  Step {step}")
        except Exception:
            pass

    @Slot(int, int)
    def _on_grip_state(self, do_close, do_open):
        """그리퍼 상태 라벨 갱신 (메인 스레드) + 토글용 상태 트래킹."""
        if do_close:
            self._last_grip_state = 'close'
            self.grip_state_label.setText("상태: 🔴 닫힘 명령 (DO1 ON)")
            self.grip_state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: white;"
                " background: #C0392B; padding: 4px 8px; border: 1px solid #C0392B;")
        elif do_open:
            self._last_grip_state = 'open'
            self.grip_state_label.setText("상태: 🟢 열림 명령 (DO2 ON)")
            self.grip_state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: white;"
                " background: #27AE60; padding: 4px 8px; border: 1px solid #27AE60;")
        else:
            self._last_grip_state = 'stop'
            self.grip_state_label.setText("상태: ⚪ OFF")
            self.grip_state_label.setStyleSheet(
                "font-size: 13px; font-weight: bold; color: #555;"
                " background: #EBF5FB; padding: 4px 8px; border: 1px solid #AED6F1;")

    def joystick_loop(self):
        """stick_mode 기준: L-X→첫축, L-Y→둘째축, R-Y→셋째축. R-X 미사용."""
        def get_dir(state):
            if state >  JOY_THRESHOLD: return  1
            if state < -JOY_THRESHOLD: return -1
            return 0

        axis_held = {'left_x': 0, 'left_y': 0, 'right_y': 0}

        STICK_MODES = {
            "XYZ":  (6, 7, 8),
            "ABC":  (9, 10, 11),
            "J123": (0, 1, 2),
            "J456": (3, 4, 5),
        }

        # 게임패드 버튼 → 모드 매핑 (북/서 이벤트 코드가 뒤바뀌어 있으므로 보정)
        BUTTON_MODE = {
            'BTN_NORTH': "XYZ",
            'BTN_EAST':  "ABC",
            'BTN_SOUTH': "J123",
            'BTN_WEST':  "J456",
        }

        def _jog_axis(jog_axis, direction):
            if 0 <= jog_axis <= 5:
                try:
                    vel = float(self.j_step_inputs[jog_axis].text())
                except Exception:
                    vel = JOINT_STEPS[jog_axis]
            elif 6 <= jog_axis <= 11:
                try:
                    vel = float(self.t_speed_inputs[jog_axis - 6].text())
                except Exception:
                    vel = TCP_JOG_VELS[jog_axis - 6]
            else:
                return
            # dispatcher 위임 — 동일 상태 자동 무시, 변화 시 즉시 발사
            # 비-blocking lock 으로 명령 drop 하던 문제 제거 → 즉각 반응
            self._jog_dispatcher.set(jog_axis, 0, float(direction * vel))
            sign_str = '+' if direction > 0 else '−'
            self.joy_axis_signal.emit(f"{self._axis_name(jog_axis)}  ({sign_str})")

        def _do_jog():
            ax_lx, ax_ly, ax_ry = STICK_MODES.get(self.stick_mode, (6, 7, 8))
            for joy_key, direction in axis_held.items():
                if direction == 0:
                    continue
                if joy_key == 'left_x':
                    _jog_axis(ax_lx, direction)
                elif joy_key == 'left_y':
                    _jog_axis(ax_ly, direction)
                elif joy_key == 'right_y':
                    _jog_axis(ax_ry, direction)

        def _read():
            connected_prev = False
            while True:
                try:
                    for ev in get_gamepad():
                        if not connected_prev:
                            connected_prev = True
                            self.joy_connection_signal.emit(True)
                        if ev.ev_type == 'Sync':
                            continue
                        self.joy_raw_signal.emit(ev.code, str(ev.state))

                        if ev.code in BUTTON_MODE and ev.state == 1:
                            self.joy_mode_request.emit(BUTTON_MODE[ev.code])
                            continue

                        # 🤏 BTN_SELECT 누름 → 그리퍼 닫기/열기 토글
                        # 마지막 상태 추적해서 닫힘이면 → 열기, 그 외엔 → 닫기
                        # 안정성:
                        #   • st > 0 (truthy) — 컨트롤러마다 state 가 1/65535 등 다양
                        #   • debounce 200ms — 1회 누름이 여러 이벤트로 들어와도 1번만
                        if ev.code == 'BTN_SELECT':
                            try:
                                _v = int(ev.state)
                            except Exception:
                                _v = 0
                            if _v > 0:
                                _now = time.time()
                                _last = getattr(self, '_last_select_fire', 0.0)
                                if _now - _last > 0.2:
                                    self._last_select_fire = _now
                                    if getattr(self, '_last_grip_state', 'stop') == 'close':
                                        self._gripper_open()
                                        self._last_grip_state = 'open'
                                    else:
                                        self._gripper_close()
                                        self._last_grip_state = 'close'
                            continue

                        if ev.code == 'ABS_X':
                            axis_held['left_x']  = get_dir(ev.state)
                        elif ev.code == 'ABS_Y':
                            axis_held['left_y']  = -get_dir(ev.state)
                        elif ev.code == 'ABS_RY':
                            axis_held['right_y'] = -get_dir(ev.state)
                        else:
                            continue
                        if any(d != 0 for d in axis_held.values()):
                            _do_jog()
                        else:
                            self.stop_jog()
                            self.joy_axis_signal.emit("—")
                except Exception:
                    if connected_prev:
                        connected_prev = False
                        self.joy_connection_signal.emit(False)
                    # 재연결 자동 인식 — device list 강제 갱신 후 다음 try 에서 재시도.
                    # USB 핫플러그 시 device 경로가 바뀌어도 다시 잡힘.
                    self._refresh_inputs_devices()
                    time.sleep(1.0)   # 너무 자주 재스캔하지 않게 1초 간격

        threading.Thread(target=_read, daemon=True).start()

        # ※ 옛 코드는 0.3초마다 _do_jog() 재호출 → 멈칫멈칫.
        #   dispatcher 가 동일 상태는 무시하고 SAFETY_REFIRE(=1.0s) 로 watchdog 재발사하므로
        #   여기 별도 재송신 루프는 더 이상 필요 없음.
        #   상태가 바뀌면 _read() 의 _do_jog() 가 dispatcher 를 즉시 트리거.
        while True:
            time.sleep(JOY_STEP_INTERVAL)
            # 안전 재송신 (이벤트 누락 대비) — dispatcher 가 동일 상태 자동 coalesce
            if any(d != 0 for d in axis_held.values()):
                _do_jog()

    def robot_worker(self):
        while True:
            try:
                target = self.cmd_queue.get(timeout=0.1)
                self.is_robot_moving = True
                try:
                    from DSR_ROBOT2 import movel
                    with self._jog_lock:
                        movel(target, vel=60.0, acc=60.0)
                    time.sleep(0.1)
                except Exception as e:
                    self.status_signal.emit(f"❌ MoveL 오류: {e}")
                finally:
                    self.is_robot_moving = False
                    self.cmd_queue.task_done()
            except queue.Empty:
                continue

    def execute_movel_target(self):
        try:
            target = [float(e.text()) for e in self.target_edits]
            self.cmd_queue.put(target)
        except Exception as e:
            print(f"설정 위치 이동 오류: {e}")

    def movej_step(self, axis, sign):
        if self.is_joint_moving:
            return
        try:
            step = float(self.j_step_inputs[axis].text())
        except:
            step = JOINT_STEPS[axis]
        try:
            from DSR_ROBOT2 import get_current_posj
            with self._jog_lock:
                pos = get_current_posj()
            if pos:
                self.current_joint_pos = list(pos)
        except:
            pass
        if self.current_joint_pos is None:
            self.robot_status.setText("❌ 관절 위치 미확인 — 잠시 후 재시도")
            return
        target = list(self.current_joint_pos)
        target[axis] += sign * step
        self.current_joint_pos[axis] = target[axis]
        self.j_pos_displays[axis].setText(f"{target[axis]:.2f}")

        def _run():
            self.is_joint_moving = True
            try:
                from DSR_ROBOT2 import movej
                with self._jog_lock:
                    movej(target, vel=60, acc=100)
            except Exception as e:
                self.status_signal.emit(f"❌ MoveJ 오류: {e}")
                self.current_joint_pos = None
            finally:
                self.is_joint_moving = False
        threading.Thread(target=_run, daemon=True).start()

    def execute_movej(self):
        try:
            target = [float(w.text()) for w in self.j_target_inputs]
        except:
            self.robot_status.setText("❌ MoveJ 입력 오류")
            return

        def _run():
            self.is_joint_moving = True
            try:
                from DSR_ROBOT2 import movej
                with self._jog_lock:
                    movej(target, vel=60, acc=100)
            except Exception as e:
                self.status_signal.emit(f"❌ MoveJ 오류: {e}")
            finally:
                self.is_joint_moving = False
        threading.Thread(target=_run, daemon=True).start()

    def emergency_stop(self):
        while not self.cmd_queue.empty():
            try: self.cmd_queue.get_nowait()
            except: break
        try:
            from DSR_ROBOT2 import jog
            with self._jog_lock:
                jog(0, 0, 0)
        except: pass
        self.is_robot_moving = False
        self.is_joint_moving = False
        self.robot_status.setText("🛑 비상 정지")


# ══════════════════════════════════════════════════════════════════════════════
# 단독 창 (QMainWindow)
# ══════════════════════════════════════════════════════════════════════════════
class ManageJogWindow(QMainWindow):
    def __init__(self, node):
        super().__init__()
        self.setWindowTitle("🕹️ 조그 컨트롤")
        self.resize(1000, 1200)
        self.ui = RobotJoystickMonitorUI(node)
        self.setCentralWidget(self.ui)


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    rclpy.init()

    # Firebase 초기화
    if not firebase_admin._apps:
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY),
            {'databaseURL': DB_URL})

    # ROS 노드: joint_states 구독 → Firebase robot_live_data
    robot_live_ref = db.reference('robot_live_data')
    ros_node = RobotLiveSubscriber(robot_live_ref)

    # DSR_ROBOT2 명령 전용 노드 (jog / movel / movej)
    dsr_node = rclpy.create_node("manage_jog_dsr_node", namespace=ROBOT_ID)
    DR_init.__dsr__id    = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    DR_init.__dsr__node  = dsr_node

    # ros_node 만 executor 로 spin (joint state 콜백 처리)
    executor = MultiThreadedExecutor()
    executor.add_node(ros_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    app    = QApplication(sys.argv)
    window = ManageJogWindow(dsr_node)
    window.show()

    try:
        sys.exit(app.exec())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
