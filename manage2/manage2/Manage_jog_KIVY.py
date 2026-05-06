"""Manage_jog_KIVY.py — 모바일 Kivy 앱 ↔ Firebase ↔ 두산 M0609 로봇 bridge.

폰(Kivy 앱) 이 Firebase /mobile_jog/command 에 명령 PUT.
이 PC 모듈이 0.2초 주기로 polling 해 timestamp 가 바뀐 새 명령만 실행.

명령 형식:
    {
      "ts": 1.7e9,
      "action": "jog" | "gripper" | "stop" | "preset",
      ...
    }

지원 동작:
    jog (TCP)    : 현재 pos 에서 ±velocity 만큼 해당 축 이동 (movel)
    jog (joint)  : 현재 posj 에서 ±velocity 만큼 해당 관절 이동 (movej)
    gripper      : open / close (gripper_modbus)
    stop         : motion/move_stop ROS 서비스 호출
    preset       : factory_operations/prosess{N}/{M-1} → movel

진행 중에 라이브 좌표는 Manage_jog 가 robot_live_data 로 발행 중이므로
폰 앱은 별도로 GET /robot_live_data 로 표시.
"""
import os
import sys
import threading
import time
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db, _apps

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QPlainTextEdit, QGroupBox, QGridLayout,
    QTableWidget, QTableWidgetItem, QHeaderView,
)
from PySide6.QtCore import Qt, Signal, Slot, QTimer

# ─── 환경 설정 ───────────────────────────────────────────────────────────────
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
JSON_KEY  = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')
DB_URL    = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

# 폰 앱이 명령 PUT 하는 경로 (REST API)
CMD_PATH  = 'mobile_jog/command'
STAT_PATH = 'mobile_jog/status'

# 조그 1회 클릭당 기본 step (mm / deg). 폰에서 velocity 로 받아 사용.
TCP_AXES   = ('x', 'y', 'z', 'a', 'b', 'c')   # 0~5 인덱스 매핑
JOINT_AXES = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')


def init_firebase():
    if not _apps:
        if not os.path.exists(JSON_KEY):
            raise FileNotFoundError(f"Firebase 키 없음: {JSON_KEY}")
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY), {'databaseURL': DB_URL})
    return {
        'cmd':  db.reference(CMD_PATH),
        'stat': db.reference(STAT_PATH),
        'fac':  db.reference('factory_operations'),
    }


# ─── 로봇 명령 헬퍼 ──────────────────────────────────────────────────────────
def _do_tcp_jog(axis, velocity, direction):
    """TCP 1축을 ±velocity 만큼 한 번 이동 (movel relative)."""
    from DSR_ROBOT2 import movel, posx, get_current_posx, set_ref_coord, DR_BASE
    try: set_ref_coord(DR_BASE)
    except Exception: pass
    pos, _ = get_current_posx()
    pos = list(pos)
    idx = TCP_AXES.index(axis.lower())
    pos[idx] += direction * float(velocity)
    movel(posx(pos), vel=60.0, acc=60.0)


def _do_joint_jog(axis, velocity, direction):
    """관절 1축을 ±velocity 만큼 한 번 이동 (movej relative)."""
    from DSR_ROBOT2 import movej, posj, get_current_posj
    pos = get_current_posj()
    pos = list(pos[:6]) if isinstance(pos, (list, tuple)) else list(pos)
    idx = JOINT_AXES.index(axis.lower())
    pos[idx] += direction * float(velocity)
    movej(posj(pos), vel=30.0, acc=30.0)


def _do_preset(fac_ref, proc_n, step_m):
    """factory_operations/prosess{N}/{M-1} → movel."""
    from DSR_ROBOT2 import movel, posx, set_ref_coord, DR_BASE
    db_idx = step_m - 1
    data = fac_ref.child(f'prosess{proc_n}').child(str(db_idx)).get()
    if not isinstance(data, dict):
        raise ValueError(f"prosess{proc_n}/step{step_m} 데이터 없음")
    pose = [float(data.get(c, 0.0)) for c in ('x', 'y', 'z', 'a', 'b', 'c')]
    vel  = float(data.get('vel', 60.0))
    if vel <= 0: vel = 60.0
    try: set_ref_coord(DR_BASE)
    except Exception: pass
    movel(posx(pose), vel=vel, acc=vel)


def _do_move_xy(x, y, z, c=None, vel=60.0):
    """절대 (x, y, z) 로 movel. c 가 주어지면 말단 회전(C)도 절대값 적용,
    아니면 현재 자세 유지. a/b 는 항상 현재 자세 유지. 터치판용."""
    from DSR_ROBOT2 import movel, posx, get_current_posx, set_ref_coord, DR_BASE
    pos, _ = get_current_posx()
    pos = list(pos)
    pos[0] = float(x)
    pos[1] = float(y)
    pos[2] = float(z)
    if c is not None:
        pos[5] = float(c)
    try: set_ref_coord(DR_BASE)
    except Exception: pass
    movel(posx(pos), vel=float(vel), acc=float(vel))


def _do_save_step(fac_ref, proc_n, step_m):
    """현재 로봇 자세를 factory_operations/prosess{N}/{M-1} 에 저장.

    저장 필드: x, y, z, a, b, c, j1~j6, vel, item, grip, wait — Manage_save 와 동일 스키마.
    update() 사용 → 기존 다른 필드는 보존.
    """
    from DSR_ROBOT2 import get_current_posx, get_current_posj
    pos, _ = get_current_posx()
    pos = list(pos)
    joints = get_current_posj()
    if isinstance(joints, (list, tuple)) and len(joints) >= 1 and isinstance(joints[0], (list, tuple)):
        joints = list(joints[0][:6])
    else:
        joints = list(joints[:6])
    payload = {
        'x':  round(float(pos[0]), 2),
        'y':  round(float(pos[1]), 2),
        'z':  round(float(pos[2]), 2),
        'a':  round(float(pos[3]), 2),
        'b':  round(float(pos[4]), 2),
        'c':  round(float(pos[5]), 2),
        'j1': round(float(joints[0]), 2),
        'j2': round(float(joints[1]), 2),
        'j3': round(float(joints[2]), 2),
        'j4': round(float(joints[3]), 2),
        'j5': round(float(joints[4]), 2),
        'j6': round(float(joints[5]), 2),
    }
    db_idx = step_m - 1
    fac_ref.child(f'prosess{proc_n}').child(str(db_idx)).update(payload)
    return payload


def _do_gripper(action):
    if _THIS_DIR not in sys.path:
        sys.path.insert(0, _THIS_DIR)
    import gripper_modbus as gm
    if action == 'open':
        gm.gripper_open()
    elif action == 'close':
        gm.gripper_close()


def _do_stop():
    """motion/move_stop ROS 서비스 호출 (Manage_jog_stt 의 _send_stop_command 와 동일 패턴)."""
    import rclpy
    from dsr_msgs2.srv import MoveStop
    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node('mobile_jog_stopper', namespace='dsr01')
    try:
        client = node.create_client(MoveStop, 'motion/move_stop')
        if client.wait_for_service(timeout_sec=1.0):
            req = MoveStop.Request()
            req.stop_mode = 0
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    finally:
        try: node.destroy_node()
        except Exception: pass


# ─── UI ─────────────────────────────────────────────────────────────────────
class MobileJogBridgeUI(QWidget):
    """Manage_view 탭에 임베드 가능. 폰 명령을 polling 해서 로봇으로 전달.

    모니터링 패널:
      • 연결 상태 (Firebase / 폰 / 로봇)
      • 로봇 라이브 좌표 (X/Y/Z/A/B/C + J1~J6)
      • 통계 (총 / 성공 / 실패 / 마지막 명령 / 평균 처리시간)
      • 최근 명령 히스토리 (테이블, 마지막 20개)
    """

    log_sig         = Signal(str)
    status_sig      = Signal(str)
    history_sig     = Signal(dict)        # {ts, action, detail, result, elapsed_ms}
    live_data_sig   = Signal(dict)        # robot_live_data dict
    phone_seen_sig  = Signal(float)       # 마지막 폰 명령 ts (시간 갱신)
    stats_sig       = Signal(dict)        # {total, ok, fail, avg_ms}
    indicator_sig   = Signal(str, str, str)  # (which, text, kind) — 백그라운드 → 메인 indicator 갱신

    POLL_INTERVAL    = 0.2     # bridge polling 간격 (초)
    LIVE_POLL_MS     = 500     # 로봇 라이브 좌표 갱신 주기 (ms)
    PHONE_TIMEOUT    = 5.0     # 마지막 폰 명령 N초 이내면 'online'
    HISTORY_MAX      = 20

    def __init__(self, parent=None):
        super().__init__(parent)
        self.refs = init_firebase()
        self._stop_event = threading.Event()
        self._thread = None
        self._last_ts = 0.0

        # 통계
        self._stat_total = 0
        self._stat_ok    = 0
        self._stat_fail  = 0
        self._stat_total_ms = 0.0
        self._last_cmd_ts = 0.0

        self._build_ui()
        self.log_sig.connect(self._log)
        self.status_sig.connect(self._set_status)
        self.history_sig.connect(self._on_history)
        self.live_data_sig.connect(self._on_live_data)
        self.phone_seen_sig.connect(self._on_phone_seen)
        self.stats_sig.connect(self._on_stats)
        self.indicator_sig.connect(self._on_indicator_sig)

        # 라이브 좌표 + 폰 heartbeat 모니터링 타이머 (메인 스레드)
        self._live_timer = QTimer(self)
        self._live_timer.timeout.connect(self._poll_live_data_once)
        self._live_timer.start(self.LIVE_POLL_MS)

        self._heartbeat_timer = QTimer(self)
        self._heartbeat_timer.timeout.connect(self._refresh_phone_indicator)
        self._heartbeat_timer.start(1000)

    def _build_ui(self):
        outer = QVBoxLayout(self)

        header = QLabel("📱 모바일 조그 (Kivy 앱) ↔ Firebase ↔ M0609 bridge")
        header.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: white;"
            " background: #1F4E79; padding: 10px;")
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        # Bridge OFF 경고 — 폰이 명령 보내는데 Bridge OFF 일 때만 표시 (그 외 숨김)
        self.lbl_bridge_warn = QLabel("")
        self.lbl_bridge_warn.setVisible(False)
        self.lbl_bridge_warn.setWordWrap(True)
        outer.addWidget(self.lbl_bridge_warn)

        # 컨트롤 바 — Bridge 토글 + 큐 초기화
        bar = QHBoxLayout()
        self.btn_toggle = QPushButton("▶ Bridge 시작")
        self.btn_toggle.setCheckable(True)
        self.btn_toggle.setFixedHeight(36)
        self.btn_toggle.setStyleSheet(
            "QPushButton { background: #95A5A6; color: white; font-size: 14px; font-weight: bold; padding: 4px 12px; }"
            " QPushButton:checked { background: #27AE60; }")
        self.btn_toggle.clicked.connect(self._on_toggle)
        bar.addWidget(self.btn_toggle)

        self.btn_clear_cmd = QPushButton("🗑 명령 큐 초기화")
        self.btn_clear_cmd.setFixedHeight(36)
        self.btn_clear_cmd.clicked.connect(self._clear_command)
        bar.addWidget(self.btn_clear_cmd)

        self.btn_reset_stats = QPushButton("🔄 통계 리셋")
        self.btn_reset_stats.setFixedHeight(36)
        self.btn_reset_stats.clicked.connect(self._reset_stats)
        bar.addWidget(self.btn_reset_stats)

        bar.addStretch(1)
        outer.addLayout(bar)

        # ── 상단 모니터링 패널 (좌: 연결상태+통계 / 우: 라이브 좌표) ──
        monitor_row = QHBoxLayout()

        # 좌: 연결 상태 + 통계
        left_box = QGroupBox("🔌 연결 상태 / 통계")
        left_lay = QGridLayout(left_box)
        left_lay.setVerticalSpacing(4)

        # 연결 상태 indicators (3개)
        self.lbl_fb_status    = self._make_indicator("Firebase",     "❓ 확인 중")
        self.lbl_phone_status = self._make_indicator("폰 (Phone)",    "❓ 명령 대기")
        self.lbl_robot_status = self._make_indicator("로봇 (DSR2)",   "❓ 미확인")
        for i, (lbl, status) in enumerate([
            ("Firebase",    self.lbl_fb_status),
            ("폰",          self.lbl_phone_status),
            ("로봇 DSR2",   self.lbl_robot_status),
        ]):
            left_lay.addWidget(QLabel(lbl), i, 0)
            left_lay.addWidget(status, i, 1)

        # 통계
        left_lay.addWidget(QLabel(""), 3, 0)   # spacer
        self.lbl_stat_total = QLabel("0")
        self.lbl_stat_ok    = QLabel("0")
        self.lbl_stat_fail  = QLabel("0")
        self.lbl_stat_avg   = QLabel("- ms")
        for i, (k, v) in enumerate([
            ("총 명령",         self.lbl_stat_total),
            ("성공",            self.lbl_stat_ok),
            ("실패",            self.lbl_stat_fail),
            ("평균 처리시간",    self.lbl_stat_avg),
        ], start=4):
            label = QLabel(k)
            label.setStyleSheet("color: #555; font-size: 11px;")
            v.setStyleSheet("font-weight: bold; font-family: Consolas; font-size: 13px;")
            left_lay.addWidget(label, i, 0)
            left_lay.addWidget(v, i, 1)
        left_lay.setColumnStretch(1, 1)
        monitor_row.addWidget(left_box, stretch=1)

        # 우: 로봇 라이브 좌표
        right_box = QGroupBox("📍 로봇 라이브 좌표 (robot_live_data)")
        right_lay = QGridLayout(right_box)
        right_lay.setVerticalSpacing(2)

        right_lay.addWidget(QLabel("<b>TCP</b>"), 0, 0, 1, 4)
        self.lbl_live = {}
        tcp_keys = ['x', 'y', 'z', 'a', 'b', 'c']
        for i, k in enumerate(tcp_keys):
            r = 1 + i // 3
            c = (i % 3) * 2
            lbl_name = QLabel(k.upper())
            lbl_name.setStyleSheet("color: #555; font-size: 11px;")
            lbl_val = QLabel("-")
            lbl_val.setStyleSheet(
                "font-family: Consolas; font-size: 13px; font-weight: bold; color: #1B4F72;")
            right_lay.addWidget(lbl_name, r, c)
            right_lay.addWidget(lbl_val, r, c + 1)
            self.lbl_live[k] = lbl_val

        right_lay.addWidget(QLabel("<b>관절</b>"), 3, 0, 1, 4)
        joint_keys = ['j1', 'j2', 'j3', 'j4', 'j5', 'j6']
        for i, k in enumerate(joint_keys):
            r = 4 + i // 3
            c = (i % 3) * 2
            lbl_name = QLabel(k.upper())
            lbl_name.setStyleSheet("color: #555; font-size: 11px;")
            lbl_val = QLabel("-")
            lbl_val.setStyleSheet(
                "font-family: Consolas; font-size: 13px; font-weight: bold; color: #1E8449;")
            right_lay.addWidget(lbl_name, r, c)
            right_lay.addWidget(lbl_val, r, c + 1)
            self.lbl_live[k] = lbl_val

        self.lbl_live_ts = QLabel("(라이브 데이터 없음)")
        self.lbl_live_ts.setStyleSheet(
            "color: #555; font-size: 10px; font-family: Consolas;")
        right_lay.addWidget(self.lbl_live_ts, 6, 0, 1, 6)

        for c in range(6):
            right_lay.setColumnStretch(c, 1)
        monitor_row.addWidget(right_box, stretch=2)

        outer.addLayout(monitor_row)

        # ── 명령 히스토리 테이블 ──
        history_box = QGroupBox("📋 최근 명령 히스토리 (마지막 20개)")
        hist_lay = QVBoxLayout(history_box)
        self.tbl_history = QTableWidget(0, 5)
        self.tbl_history.setHorizontalHeaderLabels(
            ["시간", "동작", "상세", "결과", "처리(ms)"])
        self.tbl_history.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeToContents)
        self.tbl_history.horizontalHeader().setSectionResizeMode(
            2, QHeaderView.Stretch)
        self.tbl_history.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_history.setSelectionBehavior(QTableWidget.SelectRows)
        self.tbl_history.setMaximumHeight(220)
        self.tbl_history.setStyleSheet("font-family: Consolas; font-size: 11px;")
        hist_lay.addWidget(self.tbl_history)
        outer.addWidget(history_box)

        # ── 처리 로그 ──
        log_box = QGroupBox("📋 명령 처리 로그")
        log_lay = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setStyleSheet(
            "background: #263238; color: #80CBC4;"
            " font-family: Consolas; font-size: 11px;")
        self.log.setMaximumHeight(180)
        log_lay.addWidget(self.log)
        outer.addWidget(log_box)

        self.status_lbl = QLabel("대기 중 — Bridge 정지됨")
        self.status_lbl.setStyleSheet(
            "background: #ECF0F1; color: #2C3E50; padding: 6px;"
            " font-family: Consolas; font-size: 11px;")
        outer.addWidget(self.status_lbl)

    def _make_indicator(self, name, default_text):
        """연결 상태 라벨 위젯 — 색상 변경 가능."""
        lbl = QLabel(default_text)
        lbl.setStyleSheet(
            "padding: 4px 8px; font-size: 12px; font-weight: bold;"
            " background: #ECF0F1; color: #555; border-radius: 4px;")
        return lbl

    def _set_indicator(self, lbl, text, kind='ok'):
        """kind: ok / warn / fail / unknown"""
        color_map = {
            'ok':      ('#D5F5E3', '#1E8449'),
            'warn':    ('#FCF3CF', '#B7950B'),
            'fail':    ('#FADBD8', '#922B21'),
            'unknown': ('#ECF0F1', '#555555'),
        }
        bg, fg = color_map.get(kind, color_map['unknown'])
        lbl.setText(text)
        lbl.setStyleSheet(
            f"padding: 4px 8px; font-size: 12px; font-weight: bold;"
            f" background: {bg}; color: {fg}; border-radius: 4px;")

    # ── 토글 ─────────────────────────────────────────────────────────────
    @Slot()
    def _on_toggle(self):
        if self.btn_toggle.isChecked():
            self.btn_toggle.setText("⏹ Bridge 정지")
            self._stop_event.clear()
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()
            self._log("▶ Bridge 시작 — 폰 명령 대기 중")
            self._set_status(f"▶ Bridge 활성 — polling {self.POLL_INTERVAL}s")
        else:
            self.btn_toggle.setText("▶ Bridge 시작")
            self._stop_event.set()
            self._log("⏹ Bridge 정지 요청 — 폰 명령은 Firebase 에 쌓임 (실행 안 됨)")
            self._set_status("⏹ Bridge 정지됨")
        # 토글 즉시 경고 라벨 갱신
        self._refresh_phone_indicator()

    def _clear_command(self):
        try:
            self.refs['cmd'].set(None)
            self._log("🗑 mobile_jog/command 노드 삭제")
        except Exception as e:
            self._log(f"❌ 명령 큐 초기화 실패: {e}")

    # ── 메인 polling 루프 ─────────────────────────────────────────────────
    def _loop(self):
        while not self._stop_event.is_set():
            try:
                cmd = self.refs['cmd'].get()
                if isinstance(cmd, dict):
                    ts = float(cmd.get('ts', 0))
                    if ts > self._last_ts:
                        self._last_ts = ts
                        self._handle_command(cmd)
            except Exception as e:
                self.log_sig.emit(f"⚠ poll 오류: {e!r}")
            self._stop_event.wait(self.POLL_INTERVAL)

    def _handle_command(self, cmd):
        action = cmd.get('action', '')
        ts = cmd.get('ts', 0)
        ts_str = datetime.fromtimestamp(ts).strftime('%H:%M:%S')

        # 폰 heartbeat 갱신
        self.phone_seen_sig.emit(ts)

        # 처리 시간 측정 시작
        start = time.time()
        result = 'ok'
        detail = ''

        try:
            if action == 'jog':
                kind  = cmd.get('kind')
                axis  = cmd.get('axis', '')
                direc = int(cmd.get('direction', 1))
                vel   = float(cmd.get('velocity', 20.0))
                detail = f"{kind} {axis} dir={direc} vel={vel}"
                self.log_sig.emit(f"🎯 [{ts_str}] JOG {detail}")
                if kind == 'tcp':
                    _do_tcp_jog(axis, vel, direc)
                elif kind == 'joint':
                    _do_joint_jog(axis, vel, direc)
                else:
                    self.log_sig.emit(f"⚠ 알 수 없는 jog kind: {kind}")
                    result = 'fail'
                    detail = f"unknown kind: {kind}"
                    self._record_history(ts, 'jog', detail, result, 0); return
                self._ack('ok', f"jog {kind}/{axis} 완료")

            elif action == 'gripper':
                ga = cmd.get('gripper_action', '')
                detail = ga
                self.log_sig.emit(f"🤏 [{ts_str}] GRIPPER {ga}")
                _do_gripper(ga)
                self._ack('ok', f"gripper {ga} 완료")

            elif action == 'stop':
                detail = '-'
                self.log_sig.emit(f"🛑 [{ts_str}] STOP")
                _do_stop()
                self._ack('ok', "stop 완료")

            elif action == 'preset':
                p = int(cmd.get('proc_n', 1))
                m = int(cmd.get('step_m', 1))
                detail = f"prosess{p}.step{m}"
                self.log_sig.emit(f"🎯 [{ts_str}] PRESET {detail}")
                _do_preset(self.refs['fac'], p, m)
                self._ack('ok', f"preset {detail} 완료")

            elif action == 'move_xy':
                x = float(cmd.get('x', 0.0))
                y = float(cmd.get('y', 0.0))
                z = float(cmd.get('z', 100.0))
                c_raw = cmd.get('c', None)
                c = float(c_raw) if c_raw is not None else None
                vel = float(cmd.get('velocity', 60.0))
                detail = f"x={x:.1f} y={y:.1f} z={z:.1f}"
                if c is not None:
                    detail += f" c={c:.1f}"
                self.log_sig.emit(f"📍 [{ts_str}] MOVE_XY {detail}  vel={vel}")
                _do_move_xy(x, y, z, c=c, vel=vel)
                self._ack('ok', f"move_xy {detail} 완료")

            elif action == 'save_step':
                p = int(cmd.get('proc_n', 1))
                m = int(cmd.get('step_m', 1))
                detail = f"prosess{p}.step{m}"
                self.log_sig.emit(f"💾 [{ts_str}] SAVE_STEP {detail}")
                payload = _do_save_step(self.refs['fac'], p, m)
                self.log_sig.emit(
                    f"   저장된 좌표: x={payload['x']} y={payload['y']} z={payload['z']}")
                self._ack('ok', f"save_step {detail} 완료")

            else:
                detail = f"unknown: {action!r}"
                self.log_sig.emit(f"⚠ 알 수 없는 action: {action!r}")
                result = 'fail'

        except Exception as e:
            self.log_sig.emit(f"❌ {action} 실행 실패: {e!r}")
            self._ack('error', repr(e))
            result = 'fail'
            detail = f"{detail}  ⚠ {e}"

        # 통계 + 히스토리 갱신 (메인 스레드 디스패치)
        elapsed_ms = (time.time() - start) * 1000.0
        self._stat_total += 1
        if result == 'ok':
            self._stat_ok += 1
        else:
            self._stat_fail += 1
        self._stat_total_ms += elapsed_ms
        avg_ms = (self._stat_total_ms / self._stat_total) if self._stat_total else 0
        self.stats_sig.emit({
            'total': self._stat_total,
            'ok':    self._stat_ok,
            'fail':  self._stat_fail,
            'avg':   avg_ms,
        })
        self._record_history(ts, action, detail, result, elapsed_ms)

    def _record_history(self, ts, action, detail, result, elapsed_ms):
        self.history_sig.emit({
            'ts':         ts,
            'action':     action,
            'detail':     detail,
            'result':     result,
            'elapsed_ms': elapsed_ms,
        })

    def _ack(self, result, msg):
        try:
            self.refs['stat'].set({
                'ts':     time.time(),
                'result': result,
                'msg':    msg,
            })
        except Exception:
            pass

    # ── 추가 슬롯 / 모니터링 헬퍼 ────────────────────────────────────────
    @Slot(dict)
    def _on_history(self, item):
        """명령 히스토리 테이블 갱신 (최근이 위로)."""
        from PySide6.QtGui import QColor
        row = 0
        self.tbl_history.insertRow(row)
        ts_str = datetime.fromtimestamp(item['ts']).strftime('%H:%M:%S')
        cells = [
            ts_str,
            item['action'],
            item.get('detail', ''),
            item['result'],
            f"{item.get('elapsed_ms', 0):.0f}",
        ]
        result_color = (
            QColor(213, 245, 227) if item['result'] == 'ok' else QColor(250, 219, 216))
        for c, val in enumerate(cells):
            it = QTableWidgetItem(str(val))
            it.setTextAlignment(Qt.AlignCenter if c != 2 else Qt.AlignLeft | Qt.AlignVCenter)
            it.setBackground(result_color)
            self.tbl_history.setItem(row, c, it)
        # 행 수 제한 — 오래된 행 제거
        while self.tbl_history.rowCount() > self.HISTORY_MAX:
            self.tbl_history.removeRow(self.tbl_history.rowCount() - 1)

    @Slot(dict)
    def _on_live_data(self, data):
        """robot_live_data → 라이브 좌표 라벨 갱신."""
        for k, lbl in self.lbl_live.items():
            v = data.get(k)
            if v is None:
                continue
            try:
                lbl.setText(f"{float(v):.2f}")
            except (ValueError, TypeError):
                lbl.setText(str(v))
        ts_str = data.get('timestamp', '-')
        self.lbl_live_ts.setText(f"📡 마지막 갱신: {ts_str}")
        # Firebase 응답 받았으니 연결 OK
        self._set_indicator(self.lbl_fb_status, "✅ 연결됨", 'ok')
        # 로봇은 robot_live_data 가 갱신되고 있으면 살아있다고 판단
        self._set_indicator(self.lbl_robot_status,
                            "✅ 라이브 데이터 수신 중", 'ok')

    @Slot(float)
    def _on_phone_seen(self, ts):
        """폰 명령이 도착할 때 호출 — 마지막 본 시간 기록."""
        self._last_cmd_ts = ts

    @Slot(dict)
    def _on_stats(self, st):
        self.lbl_stat_total.setText(str(st['total']))
        self.lbl_stat_ok.setText(str(st['ok']))
        self.lbl_stat_fail.setText(str(st['fail']))
        self.lbl_stat_avg.setText(f"{st['avg']:.0f} ms")

    def _refresh_phone_indicator(self):
        """1초 주기 — 마지막 폰 명령이 PHONE_TIMEOUT 초 이내면 online.
        + Bridge OFF 인데 폰이 명령 보내면 명시적 경고."""
        if self._last_cmd_ts <= 0:
            self._set_indicator(self.lbl_phone_status, "❓ 명령 대기", 'unknown')
            self._refresh_bridge_warn(False)
            return

        elapsed = time.time() - self._last_cmd_ts
        bridge_on = self.btn_toggle.isChecked()
        phone_active = (elapsed < self.PHONE_TIMEOUT)

        if not phone_active:
            self._set_indicator(self.lbl_phone_status,
                                f"⚠ {int(elapsed)}s 전 마지막 명령", 'warn')
            self._refresh_bridge_warn(False)
            return

        # 폰 활성 — Bridge 상태에 따라 다른 라벨
        if bridge_on:
            self._set_indicator(self.lbl_phone_status,
                                f"✅ 활성 ({elapsed:.1f}s 전)", 'ok')
            self._refresh_bridge_warn(False)
        else:
            self._set_indicator(self.lbl_phone_status,
                                f"⚠ 활성 ({elapsed:.1f}s 전) — Bridge OFF",
                                'warn')
            # 큰 경고 띄움
            self._refresh_bridge_warn(True)

    def _refresh_bridge_warn(self, show):
        """Bridge OFF + 폰 활성일 때 상단에 굵은 경고 라벨 표시."""
        if not hasattr(self, 'lbl_bridge_warn'):
            return
        if show:
            self.lbl_bridge_warn.setText(
                "⚠ Bridge ▶ OFF 상태 — 폰이 명령을 보내고 있지만 로봇은 움직이지 않음. "
                "위 [▶ Bridge 시작] 버튼을 눌러 활성화하세요!")
            self.lbl_bridge_warn.setStyleSheet(
                "padding: 10px; font-size: 13px; font-weight: bold;"
                " color: white; background: #C0392B; border-radius: 4px;")
            self.lbl_bridge_warn.setVisible(True)
        else:
            self.lbl_bridge_warn.setVisible(False)

    def _poll_live_data_once(self):
        """타이머가 호출 — 백그라운드 스레드에서 robot_live_data + mobile_jog/command 읽고 시그널 emit.
        phone heartbeat 도 함께 갱신 — Bridge 시작 안 했어도 폰이 명령 보내면 indicator 업데이트.
        ★ 백그라운드 스레드에서 QLabel 직접 조작 금지 → 모든 위젯 갱신은 시그널 emit 으로."""
        def _run():
            # 1) robot_live_data
            try:
                data = db.reference('robot_live_data').get()
                if isinstance(data, dict):
                    self.live_data_sig.emit(data)
            except Exception as e:
                # 위젯은 메인 스레드에서 갱신 — indicator_sig 로 emit
                self.indicator_sig.emit('fb', f"❌ 오류: {e!s:.30s}", 'fail')
                # robot_live_data 실패해도 mobile_jog/command 는 시도

            # 2) mobile_jog/command — Bridge 가 안 돌아도 phone heartbeat 만 갱신
            try:
                cmd = db.reference(CMD_PATH).get()
                if isinstance(cmd, dict):
                    cmd_ts = float(cmd.get('ts', 0))
                    if cmd_ts > 0:
                        self.phone_seen_sig.emit(cmd_ts)
            except Exception as e:
                # 진단용 로그만 (silent pass 대신)
                self.log_sig.emit(f"⚠ mobile_jog/command 폴링 오류: {e!s:.50s}")

        threading.Thread(target=_run, daemon=True).start()

    @Slot(str, str, str)
    def _on_indicator_sig(self, which, text, kind):
        """백그라운드 스레드 → 메인 스레드 indicator 갱신 (thread-safe).
        which: 'fb' | 'phone' | 'robot'"""
        target = {
            'fb':    self.lbl_fb_status,
            'phone': self.lbl_phone_status,
            'robot': self.lbl_robot_status,
        }.get(which)
        if target is not None:
            self._set_indicator(target, text, kind)

    def _reset_stats(self):
        self._stat_total = self._stat_ok = self._stat_fail = 0
        self._stat_total_ms = 0.0
        self._on_stats({'total': 0, 'ok': 0, 'fail': 0, 'avg': 0.0})
        self.tbl_history.setRowCount(0)
        self._log("🔄 통계 + 히스토리 초기화")

    # ── 슬롯 ─────────────────────────────────────────────────────────────
    @Slot(str)
    def _log(self, text):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log.appendPlainText(f"[{ts}] {text}")

    @Slot(str)
    def _set_status(self, msg):
        self.status_lbl.setText(msg)


# ─── 진입점 ──────────────────────────────────────────────────────────────────
def main():
    """단독 실행 — Manage_view 외부에서 띄울 때 rclpy + DR_init 자동 셋업.
    Manage_view 통해 띄우면 이미 초기화된 상태라 이 main() 거치지 않음."""
    # 1) rclpy 초기화 — DSR_ROBOT2 가 동작하려면 필수
    try:
        import rclpy
        if not rclpy.ok():
            rclpy.init()
        # 2) DR_init 글로벌 — Manage_view 와 동일 패턴
        import DR_init
        DR_init.__dsr__id    = 'dsr01'
        DR_init.__dsr__model = 'm0609'
        node = rclpy.create_node('manage_jog_kivy_node', namespace='dsr01')
        DR_init.__dsr__node = node
        # 3) ROS spin 백그라운드 — service client 응답 받으려면 필요
        threading.Thread(
            target=lambda: rclpy.spin(node), daemon=True).start()
        print("✅ rclpy + DR_init 초기화 완료 — DSR2 호출 가능")
    except Exception as e:
        print(f"⚠ rclpy/DR_init 초기화 실패 (DSR2 명령 안 될 수 있음): {e}")

    app = QApplication(sys.argv)
    win = QMainWindow()
    win.setWindowTitle("📱 모바일 조그 Bridge — Firebase ↔ M0609")
    win.resize(1100, 760)
    win.setCentralWidget(MobileJogBridgeUI())
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
