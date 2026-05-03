"""Manage_rename.py — 공정 이름 수정 / 자동 공정 제어 단독 창
(이전 파일명: Manage_controll.py — 2026-05-03 이름 변경)

ManagerUi_process11.py 의 DessertRobotUI 를 그대로 분리한 독립 실행 파일.
 - 40공정 순서/횟수/시작위치 설정, 공정 이름 편집, 수동/자동 모드 전환
 - 비상정지·에러리셋은 motion/move_stop / system/set_robot_mode ROS 서비스 사용
"""

import os
import sys
import math
import threading
import time
from datetime import datetime

import rclpy
import DR_init
import firebase_admin
from firebase_admin import credentials, db
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget,
    QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QGroupBox, QGridLayout, QScrollArea, QLineEdit, QMessageBox,
    QSpinBox, QListWidget,
)
from PySide6.QtCore import Qt, Signal, Slot, QTimer

# ── 공통 상수 ─────────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
JSON_KEY    = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
DB_URL      = ('https://bingsu-robot-8ee64-default-rtdb'
               '.asia-southeast1.firebasedatabase.app')


# ── ROS2 joint_states → Firebase robot_live_data ─────────────────────────────
class _JointStateSubscriber(Node):
    """standalone 실행 시에도 로봇 관절 좌표를 Firebase robot_live_data 로 실시간 업로드.
    다른 manage UI (Manage_act 팝업 등) 가 이 값을 읽어 표시함."""
    def __init__(self, firebase_live_ref):
        super().__init__('manage_controll_joint_sub', namespace=ROBOT_ID)
        self.firebase_live_ref = firebase_live_ref
        self.create_subscription(
            JointState, f'/{ROBOT_ID}/joint_states',
            self._cb, 10)

    def _cb(self, msg):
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
# 자동 공정 제어 UI (기존 DessertRobotUI)
# ══════════════════════════════════════════════════════════════════════════════
class DessertRobotUI(QWidget):
    auto_step_signal      = Signal(str)
    config_loaded_signal  = Signal(dict)   # 백그라운드 로드 결과 → 메인스레드 적용용
    order_received_signal = Signal(str)    # manage_order.py 에서 새 주문 감지 → 메인스레드

    _STYLE_IDLE    = ""
    _STYLE_RUNNING = "background-color: #2196F3; color: white; font-weight: bold;"
    _STYLE_DONE    = "background-color: #4CAF50; color: white; font-weight: bold;"
    _STYLE_EMG     = ("background-color: #FF5722; color: white; font-weight: bold;"
                      " border: 2px solid #B71C1C;")

    # 40개 공정 정의 (name, key, pres_key) — STEPS[n-1] 로 1-based 접근
    STEPS = [
        ("얼음 퍼기",   "prosess1",  "prosess1_present"),
        ("컵에 붓기 1", "prosess2",  "prosess2_present"),
        ("팥 퍼기",     "prosess3",  "prosess3_present"),
        ("컵에 붓기 2", "prosess4",  "prosess4_present"),
        ("과일 퍼기",   "prosess5",  "prosess5_present"),
        ("컵에 붓기 3", "prosess6",  "prosess6_present"),
        ("공정 7",      "prosess7",  "prosess7_present"),
        ("공정 8",      "prosess8",  "prosess8_present"),
        ("공정 9",      "prosess9",  "prosess9_present"),
        ("공정 10",     "prosess10", "prosess10_present"),
        ("공정 11",     "prosess11", "prosess11_present"),
        ("공정 12",     "prosess12", "prosess12_present"),
        ("공정 13",     "prosess13", "prosess13_present"),
        ("공정 14",     "prosess14", "prosess14_present"),
        ("공정 15",     "prosess15", "prosess15_present"),
        ("공정 16",     "prosess16", "prosess16_present"),
        ("공정 17",     "prosess17", "prosess17_present"),
        ("공정 18",     "prosess18", "prosess18_present"),
        ("공정 19",     "prosess19", "prosess19_present"),
        ("공정 20",     "prosess20", "prosess20_present"),
        ("공정 21",     "prosess21", "prosess21_present"),
        ("공정 22",     "prosess22", "prosess22_present"),
        ("공정 23",     "prosess23", "prosess23_present"),
        ("공정 24",     "prosess24", "prosess24_present"),
        ("공정 25",     "prosess25", "prosess25_present"),
        ("공정 26",     "prosess26", "prosess26_present"),
        ("공정 27",     "prosess27", "prosess27_present"),
        ("공정 28",     "prosess28", "prosess28_present"),
        ("공정 29",     "prosess29", "prosess29_present"),
        ("공정 30",     "prosess30", "prosess30_present"),
        ("공정 31",     "prosess31", "prosess31_present"),
        ("공정 32",     "prosess32", "prosess32_present"),
        ("공정 33",     "prosess33", "prosess33_present"),
        ("공정 34",     "prosess34", "prosess34_present"),
        ("공정 35",     "prosess35", "prosess35_present"),
        ("공정 36",     "prosess36", "prosess36_present"),
        ("공정 37",     "prosess37", "prosess37_present"),
        ("공정 38",     "prosess38", "prosess38_present"),
        ("공정 39",     "prosess39", "prosess39_present"),
        ("공정 40",     "prosess40", "prosess40_present"),
    ]

    def __init__(self):
        super().__init__()
        self.order_id            = ""
        self.is_auto_mode        = False
        self.manual_mode         = False
        self.virtual_mode        = False   # True 면 그리퍼 DI 신호 확인 스킵
        self.plan_index          = -1
        self.emg_plan_index      = -1
        self.exec_plan           = []
        self._stop_client        = None
        self._error_reset_client = None

        self.steps = list(self.STEPS)

        self.root_ref         = db.reference('factory_operations')
        self.present_ref      = db.reference('current_status')
        self.robot_live_ref   = db.reference('robot_live_data')
        self.order_config_ref = db.reference('order_config')
        self.orders_ref       = db.reference('orders')   # 사용자 주문 트리거
        self._last_triggered  = None                     # 마지막으로 자동 트리거한 주문 ID

        self._init_ui()
        self.auto_step_signal.connect(self.handle_auto_step)
        self.config_loaded_signal.connect(self._apply_order_config)
        self.order_received_signal.connect(self._on_order_received)
        threading.Thread(target=self._status_monitor_loop, daemon=True).start()
        threading.Thread(target=self._order_watch_loop, daemon=True).start()
        QTimer.singleShot(100, self._kick_async_load)

    # ── 헬퍼 ──────────────────────────────────────────────────────────────────
    def _reset_pres_update(self):
        return {f"prosess{i}_present": 0 for i in range(1, 41)}

    def _async_update(self, ref, data):
        def _run():
            try:
                ref.update(data)
            except Exception as e:
                print(f"DB update 오류: {e}")
        threading.Thread(target=_run, daemon=True).start()

    # ── UI ────────────────────────────────────────────────────────────────────
    def _init_ui(self):
        main_layout = QVBoxLayout(self)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        layout  = QVBoxLayout(content)
        main_layout.addWidget(scroll)

        # 1. 제어 센터
        ctrl_group  = QGroupBox("1. 제어 센터")
        ctrl_layout = QGridLayout()

        self.btn_new_order = QPushButton("1. 새 주문 생성")
        self.btn_new_order.setFixedHeight(50)
        self.btn_new_order.clicked.connect(self.create_new_order)

        self.btn_mode_toggle = QPushButton("🔁 모드: 자동  →  수동으로 전환")
        self.btn_mode_toggle.setFixedHeight(45)
        self.btn_mode_toggle.setStyleSheet(
            "font-weight: bold; background-color: #D6EAF8; color: #1B4F72;")
        self.btn_mode_toggle.clicked.connect(self._toggle_mode)

        # 가상모드 토글 — 그리퍼 DI 신호 확인을 스킵 (로봇 하드웨어 없이 테스트할 때)
        self.btn_virtual_toggle = QPushButton("🧪 가상모드: OFF")
        self.btn_virtual_toggle.setCheckable(True)
        self.btn_virtual_toggle.setFixedHeight(45)
        self.btn_virtual_toggle.setStyleSheet(
            "QPushButton { font-weight: bold; background-color: #FDF2E9; color: #7E5109; }"
            " QPushButton:checked { background-color: #F39C12; color: white; }")
        self.btn_virtual_toggle.clicked.connect(self._toggle_virtual_mode)

        self.btn_auto_start = QPushButton("2. 자동 공정 시작 (START_ON)")
        self.btn_auto_start.setFixedHeight(55)
        self.btn_auto_start.setStyleSheet(
            "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")
        self.btn_auto_start.setEnabled(False)
        self.btn_auto_start.clicked.connect(self.start_auto_process)

        self.btn_auto_stop = QPushButton("3. 전체 공정 강제 중단 (START_OFF)")
        self.btn_auto_stop.setFixedHeight(55)
        self.btn_auto_stop.setStyleSheet(
            "font-weight: bold; background-color: #FFF3E0; color: #E65100;")
        self.btn_auto_stop.clicked.connect(self.stop_and_reset_process)

        self.btn_emg = QPushButton("🚨 비상 정지 (EMG_ON)")
        self.btn_emg.setFixedHeight(70)
        self.btn_emg.setStyleSheet(
            "font-weight: bold; font-size: 16px;"
            " background-color: #B71C1C; color: white;")
        self.btn_emg.clicked.connect(self.trigger_emergency_stop)

        self.btn_error_reset = QPushButton("⚠️ 로봇 에러 리셋 (Error Reset)")
        self.btn_error_reset.setFixedHeight(55)
        self.btn_error_reset.setStyleSheet(
            "font-weight: bold; font-size: 14px;"
            " background-color: #F57F17; color: white;")
        self.btn_error_reset.clicked.connect(self.reset_robot_error)

        self.btn_reset = QPushButton("🔄 리셋 및 현재 공정 재시작")
        self.btn_reset.setFixedHeight(60)
        self.btn_reset.setStyleSheet(
            "font-weight: bold; font-size: 14px;"
            " background-color: #1565C0; color: white;")
        self.btn_reset.setEnabled(False)
        self.btn_reset.clicked.connect(self.reset_and_restart)

        self.label_order_id = QLabel("대기 중...")
        self.label_order_id.setAlignment(Qt.AlignCenter)

        ctrl_layout.addWidget(self.btn_new_order,      0, 0)
        ctrl_layout.addWidget(self.btn_mode_toggle,    0, 1)
        ctrl_layout.addWidget(self.btn_virtual_toggle, 1, 0, 1, 2)
        ctrl_layout.addWidget(self.btn_auto_start,     2, 0)
        ctrl_layout.addWidget(self.btn_auto_stop,      2, 1)
        ctrl_layout.addWidget(self.btn_emg,            3, 0)
        ctrl_layout.addWidget(self.btn_error_reset,    3, 1)
        ctrl_layout.addWidget(self.btn_reset,          4, 0, 1, 2)
        ctrl_layout.addWidget(self.label_order_id,     5, 0, 1, 2)
        ctrl_layout.setColumnStretch(0, 1)
        ctrl_layout.setColumnStretch(1, 1)
        ctrl_group.setLayout(ctrl_layout)
        layout.addWidget(ctrl_group)

        # 2. 공정 횟수 / 공정 순서 설정
        config_group  = QGroupBox("2. 공정 횟수 · 공정 순서 설정 (DB 저장)")
        config_layout = QVBoxLayout()

        count_row = QHBoxLayout()
        count_row.addWidget(QLabel("공정 횟수 (전체 순서 반복):"))
        self.spin_process_count = QSpinBox()
        self.spin_process_count.setRange(1, 100)
        self.spin_process_count.setValue(1)
        self.spin_process_count.setFixedHeight(32)
        count_row.addWidget(self.spin_process_count)
        count_row.addStretch()
        save_btn = QPushButton("💾 횟수 / 순서 / 시작위치 DB 저장")
        save_btn.setFixedHeight(32)
        save_btn.setStyleSheet(
            "background-color: #2E86C1; color: white; font-weight: bold;")
        save_btn.clicked.connect(self._save_order_config)
        count_row.addWidget(save_btn)
        config_layout.addLayout(count_row)

        start_row = QHBoxLayout()
        start_row.addWidget(QLabel("자동 시작 위치:"))
        self.spin_start_pos = QSpinBox()
        self.spin_start_pos.setRange(1, 9999)
        self.spin_start_pos.setValue(1)
        self.spin_start_pos.setFixedHeight(32)
        self.spin_start_pos.valueChanged.connect(self._refresh_start_pos_info)
        start_row.addWidget(self.spin_start_pos)
        start_row.addSpacing(20)
        start_row.addWidget(QLabel("자동 끝 위치 (0 = plan 마지막까지):"))
        self.spin_end_pos = QSpinBox()
        self.spin_end_pos.setRange(0, 9999)   # 0 = 끝까지 (기본)
        self.spin_end_pos.setValue(0)
        self.spin_end_pos.setFixedHeight(32)
        self.spin_end_pos.valueChanged.connect(self._refresh_start_pos_info)
        start_row.addWidget(self.spin_end_pos)
        start_row.addStretch()
        self.start_pos_info = QLabel("")
        self.start_pos_info.setStyleSheet("color: #555; font-size: 11px;")
        start_row.addWidget(self.start_pos_info)
        config_layout.addLayout(start_row)

        self.spin_process_count.valueChanged.connect(self._refresh_start_pos_info)

        seq_row = QHBoxLayout()
        self.seq_list = QListWidget()
        self.seq_list.setFixedHeight(170)
        self.seq_list.setStyleSheet("font-size: 13px;")
        # 리스트 항목 선택 시 해당 공정번호를 spin 에 반영 → 수정 편의성
        self.seq_list.currentRowChanged.connect(self._on_seq_selection_changed)
        seq_row.addWidget(self.seq_list, stretch=3)

        edit_col = QVBoxLayout()
        num_row = QHBoxLayout()
        num_row.addWidget(QLabel("공정 번호:"))
        self.spin_seq_num = QSpinBox()
        self.spin_seq_num.setRange(1, 25)
        self.spin_seq_num.setFixedHeight(30)
        num_row.addWidget(self.spin_seq_num)
        edit_col.addLayout(num_row)

        btn_add = QPushButton("➕ 추가")
        btn_add.setStyleSheet(
            "background-color: #27AE60; color: white; font-weight: bold;")
        btn_add.clicked.connect(self._seq_add)
        edit_col.addWidget(btn_add)

        btn_edit = QPushButton("✏️ 선택 공정번호 수정")
        btn_edit.setStyleSheet(
            "background-color: #2E86C1; color: white; font-weight: bold;")
        btn_edit.clicked.connect(self._seq_edit_selected)
        edit_col.addWidget(btn_edit)

        btn_up = QPushButton("⬆ 위로")
        btn_up.clicked.connect(lambda: self._seq_move(-1))
        edit_col.addWidget(btn_up)

        btn_down = QPushButton("⬇ 아래로")
        btn_down.clicked.connect(lambda: self._seq_move(+1))
        edit_col.addWidget(btn_down)

        btn_del = QPushButton("🗑 선택 삭제")
        btn_del.setStyleSheet("background-color: #E67E22; color: white;")
        btn_del.clicked.connect(self._seq_del_selected)
        edit_col.addWidget(btn_del)

        btn_clear = QPushButton("전체 삭제")
        btn_clear.setStyleSheet("background-color: #C0392B; color: white;")
        btn_clear.clicked.connect(self._seq_clear)
        edit_col.addWidget(btn_clear)
        edit_col.addStretch()
        seq_row.addLayout(edit_col, stretch=1)
        config_layout.addLayout(seq_row)

        config_group.setLayout(config_layout)
        layout.addWidget(config_group)

        # 3. 개별 공정 상태
        process_group  = QGroupBox(
            "3. 개별 공정 상태 (prosess1 ~ prosess40) — 수동 모드에서 클릭으로 실행")
        process_layout = QGridLayout()
        self.buttons = {}
        for i, (name, key, _) in enumerate(self.steps):
            btn = QPushButton(f"[{i+1}] {name}")
            btn.setFixedHeight(45)
            btn.setEnabled(False)
            btn.clicked.connect(lambda _, num=i + 1: self._process_button_clicked(num))
            process_layout.addWidget(btn, i // 3, i % 3)
            self.buttons[key] = btn
        process_group.setLayout(process_layout)
        layout.addWidget(process_group)

        # 4. 공정 이름 설정
        names_group  = QGroupBox("4. 공정 이름 설정 (DB 저장)")
        names_layout = QGridLayout()
        self.name_inputs = []
        for i, (name, key, _) in enumerate(self.steps):
            lbl = QLabel(f"<b>[{i+1:02d}]</b>")
            lbl.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            inp = QLineEdit(name)
            inp.setFixedHeight(28)
            inp.setStyleSheet("font-weight: bold; padding: 2px;")
            self.name_inputs.append(inp)
            col2 = (i % 3) * 2
            names_layout.addWidget(lbl, i // 3, col2)
            names_layout.addWidget(inp, i // 3, col2 + 1)
        # 엔트리 마지막 행 다음 줄에 저장 버튼 배치 (공정 개수가 늘어도 겹치지 않게)
        last_row = (len(self.steps) - 1) // 3
        save_names_btn = QPushButton("💾 공정 이름 DB 저장 (즉시 반영)")
        save_names_btn.setFixedHeight(32)
        save_names_btn.setStyleSheet(
            "background-color: #2E86C1; color: white; font-weight: bold;")
        save_names_btn.clicked.connect(self._save_names)
        names_layout.addWidget(save_names_btn, last_row + 1, 0, 1, 6)
        names_group.setLayout(names_layout)
        layout.addWidget(names_group)

        scroll.setWidget(content)

    # ── 공정 순서 리스트 편집 ─────────────────────────────────────
    def _fmt_seq_item(self, idx, n):
        step_name = self.steps[n - 1][0]
        return f"{idx:02d}. [{n:02d}] {step_name}"

    def _seq_add(self):
        n = int(self.spin_seq_num.value())
        self.seq_list.addItem(self._fmt_seq_item(self.seq_list.count() + 1, n))
        self._refresh_start_pos_info()

    def _seq_del_selected(self):
        row = self.seq_list.currentRow()
        if row >= 0:
            self.seq_list.takeItem(row)
            self._reindex_seq()
            self._refresh_start_pos_info()

    def _seq_edit_selected(self):
        """선택된 row 의 공정번호를 spin_seq_num 값으로 교체 (순서 유지)."""
        row = self.seq_list.currentRow()
        if row < 0:
            return
        new_n = int(self.spin_seq_num.value())
        if not (1 <= new_n <= 25):
            return
        # 같은 row 를 새 공정번호로 덮어쓰기 — 순서(번호 앞부분) 는 row+1 그대로
        self.seq_list.item(row).setText(self._fmt_seq_item(row + 1, new_n))
        self._refresh_start_pos_info()

    def _on_seq_selection_changed(self, row):
        """리스트에서 row 를 선택하면 해당 공정번호를 spin_seq_num 에 반영 → 수정 편의."""
        if row < 0:
            return
        try:
            txt = self.seq_list.item(row).text()
            n = int(txt.split('[')[1].split(']')[0])
            if 1 <= n <= 25:
                # valueChanged 로 _refresh_start_pos_info 가 중복 호출되지만 가벼우므로 OK
                self.spin_seq_num.setValue(n)
        except Exception:
            pass

    def _seq_clear(self):
        self.seq_list.clear()
        self._refresh_start_pos_info()

    def _refresh_start_pos_info(self):
        seq_len = self.seq_list.count() if hasattr(self, 'seq_list') else 0
        try:
            count = int(self.spin_process_count.value())
        except Exception:
            count = 1
        base_plan_len = seq_len * count
        try:
            sp = int(self.spin_start_pos.value())
        except Exception:
            sp = 1
        try:
            ep = int(self.spin_end_pos.value())
        except Exception:
            ep = 0
        # 끝 위치가 기본 plan 을 넘으면 seq 반복으로 자동 확장 (실행 시와 동일 규칙)
        extended = False
        if ep > 0 and ep > base_plan_len and seq_len > 0:
            plan_len = ep
            extended = True
        else:
            plan_len = base_plan_len
        effective_end = plan_len if ep == 0 else min(ep, plan_len)
        remain = max(0, effective_end - (sp - 1))
        if plan_len == 0:
            self.start_pos_info.setText("(공정 순서 비어있음)")
        else:
            end_label = "끝까지" if ep == 0 else str(effective_end)
            ext_note = "  [자동 확장]" if extended else ""
            self.start_pos_info.setText(
                f"(전체 {plan_len}{ext_note} · 시작 {sp} → 끝 {end_label} · 실행 {remain} 스텝)")

    def _seq_move(self, delta):
        row = self.seq_list.currentRow()
        if row < 0:
            return
        new_row = row + delta
        if new_row < 0 or new_row >= self.seq_list.count():
            return
        item = self.seq_list.takeItem(row)
        self.seq_list.insertItem(new_row, item)
        self.seq_list.setCurrentRow(new_row)
        self._reindex_seq()

    def _reindex_seq(self):
        seq = self._parse_sequence()
        self.seq_list.clear()
        for i, n in enumerate(seq):
            self.seq_list.addItem(self._fmt_seq_item(i + 1, n))

    def _parse_sequence(self):
        out = []
        for i in range(self.seq_list.count()):
            txt = self.seq_list.item(i).text()
            try:
                n = int(txt.split('[')[1].split(']')[0])
                if 1 <= n <= 25:
                    out.append(n)
            except Exception:
                pass
        return out

    # ── DB 저장 / 로드 ────────────────────────────────────────────
    def _save_order_config(self):
        seq = self._parse_sequence()
        count = int(self.spin_process_count.value())
        start_pos = int(self.spin_start_pos.value())
        end_pos   = int(self.spin_end_pos.value())
        self.label_order_id.setText(
            f"💾 저장 중 — 순서 {seq} · 반복 {count} · 시작 {start_pos} · 끝 {end_pos}")
        self._async_update(self.order_config_ref, {
            "process_count":    count,
            "process_sequence": seq,
            "start_position":   start_pos,
            "end_position":     end_pos,
        })

    def _kick_async_load(self):
        def _run():
            try:
                cfg = self.order_config_ref.get() or {}
            except Exception as e:
                print(f"order_config 로드 실패: {e}")
                cfg = {}
            if not isinstance(cfg, dict):
                cfg = {}
            self.config_loaded_signal.emit(cfg)
        threading.Thread(target=_run, daemon=True).start()

    @Slot(dict)
    def _apply_order_config(self, cfg):
        names = cfg.get("process_names")
        if isinstance(names, list) and names:
            self._apply_names(names)

        count = cfg.get("process_count")
        if isinstance(count, int):
            self.spin_process_count.setValue(int(count))
        seq = cfg.get("process_sequence")
        if isinstance(seq, list):
            self.seq_list.clear()
            for i, v in enumerate(seq):
                try:
                    n = int(v)
                except Exception:
                    continue
                if 1 <= n <= 25:
                    self.seq_list.addItem(self._fmt_seq_item(i + 1, n))

        sp = cfg.get("start_position")
        if isinstance(sp, int) and sp >= 1:
            self.spin_start_pos.setValue(int(sp))
        ep = cfg.get("end_position")
        if isinstance(ep, int) and ep >= 0:
            self.spin_end_pos.setValue(int(ep))
        self._refresh_start_pos_info()

        mm = cfg.get("manual_mode")
        if isinstance(mm, bool):
            self.manual_mode = mm
            self._apply_mode_ui()

        # 가상모드 복구
        vm = cfg.get("virtual_mode")
        if isinstance(vm, bool):
            self.virtual_mode = vm
            self._apply_virtual_ui()

    # ── 수동 / 자동 모드 토글 ────────────────────────────────────
    def _toggle_mode(self):
        if self.is_auto_mode:
            QMessageBox.information(
                self, "모드 전환 불가",
                "자동 공정이 진행 중입니다. 먼저 중단 후 모드 전환하세요.")
            return
        self.manual_mode = not self.manual_mode
        self._apply_mode_ui()
        self._async_update(self.order_config_ref, {"manual_mode": self.manual_mode})
        self._async_update(self.present_ref, {"manual_mode": self.manual_mode})

    def _toggle_virtual_mode(self):
        """가상모드 토글 — 그리퍼 DI 신호 확인 스킵 여부.
        DB order_config/virtual_mode 와 current_status/virtual_mode 양쪽에 기록."""
        self.virtual_mode = not self.virtual_mode
        self._apply_virtual_ui()
        self._async_update(self.order_config_ref, {"virtual_mode": self.virtual_mode})
        self._async_update(self.present_ref,      {"virtual_mode": self.virtual_mode})

    def _apply_virtual_ui(self):
        self.btn_virtual_toggle.setChecked(self.virtual_mode)
        self.btn_virtual_toggle.setText(
            "🧪 가상모드: ON  (그리퍼 DI 스킵)" if self.virtual_mode
            else "🧪 가상모드: OFF")

    def _apply_mode_ui(self):
        if self.manual_mode:
            self.btn_mode_toggle.setText("🔁 모드: 수동  →  자동으로 전환")
            self.btn_mode_toggle.setStyleSheet(
                "font-weight: bold; background-color: #F9E79F; color: #7D6608;")
            for btn in self.buttons.values():
                btn.setEnabled(True)
                btn.setStyleSheet(self._STYLE_IDLE)
            self.btn_auto_start.setEnabled(False)
            self.btn_auto_start.setStyleSheet(
                "background-color: #BDC3C7; color: #7B7D7D; font-weight: bold;")
            self.label_order_id.setText(
                "🖐 수동 모드 — 아래 4번 개별 공정 버튼을 눌러 실행")
        else:
            self.btn_mode_toggle.setText("🔁 모드: 자동  →  수동으로 전환")
            self.btn_mode_toggle.setStyleSheet(
                "font-weight: bold; background-color: #D6EAF8; color: #1B4F72;")
            for btn in self.buttons.values():
                btn.setEnabled(bool(self.order_id))
            if self.order_id and not self.is_auto_mode:
                self.btn_auto_start.setEnabled(True)
                self.btn_auto_start.setStyleSheet(
                    "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")

    def _process_button_clicked(self, n):
        if not self.manual_mode:
            return
        if self.is_auto_mode:
            return
        if not (1 <= n <= len(self.steps)):
            return
        name, key, pres_key = self.steps[n - 1]
        update = {
            "last_step": f"MANUAL: {name}",
            **self._reset_pres_update(),
        }
        update[pres_key] = 1
        self._async_update(self.present_ref, update)
        for b in self.buttons.values():
            b.setStyleSheet(self._STYLE_IDLE)
        self.buttons[key].setStyleSheet(self._STYLE_RUNNING)
        self.label_order_id.setText(f"🖐 수동 실행 — [{n:02d}] {name}")

    # ── 공정 이름 저장/적용 ──────────────────────────────────────
    def _save_names(self):
        names = [
            (inp.text().strip() or f"공정 {i+1}")
            for i, inp in enumerate(self.name_inputs)
        ]
        self._apply_names(names, update_inputs=False)
        self._async_update(self.order_config_ref, {"process_names": names})
        self.label_order_id.setText("💾 공정 이름 저장됨 (DB 반영)")

    def _apply_names(self, names, update_inputs=True):
        for i in range(min(len(names), len(self.steps))):
            new_name = str(names[i]).strip() or self.steps[i][0]
            _, key, pres_key = self.steps[i]
            self.steps[i] = (new_name, key, pres_key)
            if update_inputs and i < len(self.name_inputs):
                self.name_inputs[i].setText(new_name)
            if hasattr(self, 'buttons') and key in self.buttons:
                self.buttons[key].setText(f"[{i+1}] {new_name}")
        if hasattr(self, 'seq_list'):
            self._reindex_seq()

    # ── 주문 / 공정 흐름 ──────────────────────────────────────────
    def create_new_order(self):
        today = datetime.now().strftime("%Y%m%d%H%M")
        self.order_id = f"ORDER_{today}"
        self.label_order_id.setText(f"주문 ID: {self.order_id}")
        self.is_auto_mode   = False
        self.plan_index     = -1
        self.emg_plan_index = -1
        self.exec_plan      = []
        for btn in self.buttons.values():
            btn.setStyleSheet(self._STYLE_IDLE)
            btn.setEnabled(True)
        self.btn_auto_start.setEnabled(True)
        self.btn_auto_start.setStyleSheet(
            "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")
        self.btn_reset.setEnabled(False)
        self._async_update(self.present_ref, {
            "current_order":    self.order_id,
            "process_start_on": 0,
            "process_emg_on":   0,
            **self._reset_pres_update(),
        })
        self._apply_mode_ui()

    def start_auto_process(self):
        if not self.order_id:
            return
        if self.manual_mode:
            QMessageBox.information(
                self, "수동 모드",
                "현재 수동 모드입니다. 자동 시작하려면 상단에서 자동 모드로 전환하세요.")
            return
        seq = self._parse_sequence()
        count = int(self.spin_process_count.value())
        if not seq:
            QMessageBox.warning(
                self, "공정 순서 없음",
                "공정 순서 리스트에 공정 번호를 1개 이상 추가하세요.")
            return

        start_pos = int(self.spin_start_pos.value())
        end_pos   = int(self.spin_end_pos.value())

        # 사용자 입력값 먼저 저장 (start_pos / end_pos 원본 보존) — 실행 시 clamp 는 내부 계산만
        self._save_order_config()

        # 기본 plan — 공정순서 × 반복횟수
        full_plan = seq * count

        # 🔑 끝 위치가 기본 plan 길이를 초과하면 seq 를 자동 반복해 plan 을 연장
        #    (예: seq 길이 5, count 2 → 10 스텝이지만 end_pos=15 이면 seq 를 3번 더 반복해 15 스텝 확보)
        if end_pos > 0 and end_pos > len(full_plan) and len(seq) > 0:
            repeats_needed = (end_pos + len(seq) - 1) // len(seq)   # ceil
            full_plan = seq * repeats_needed

        # 시작 인덱스 (0-based, 포함) — UI 스핀은 덮어쓰지 않고 내부 값만 clamp
        start_idx = max(0, min(start_pos - 1, len(full_plan) - 1))

        # 끝 인덱스 (exclusive) — 0 → 끝까지 / 그 외 → end_pos 까지 (이미 plan 을 확장했으므로 항상 보장)
        if end_pos == 0:
            end_idx = len(full_plan)
        else:
            end_idx = max(start_idx + 1, min(end_pos, len(full_plan)))

        # exec_plan 을 [start_idx:end_idx] 로 잘라서 사용 → plan_index 는 0 부터 시작
        self.exec_plan      = full_plan[start_idx:end_idx]
        self.plan_index     = 0
        self.is_auto_mode   = True
        self.emg_plan_index = -1

        # current_status 에는 '실제 실행' 값 기록 (UI 스핀/order_config 는 사용자 입력값 유지)
        self._async_update(self.present_ref, {
            "process_start_on": 1,
            "process_emg_on":   0,
            "exec_plan":        self.exec_plan,
            "process_count":    count,
            "process_sequence": seq,
            "start_position":   start_idx + 1,
            "end_position":     end_idx,
        })

        self.btn_auto_start.setEnabled(False)
        self.btn_auto_start.setStyleSheet("background-color: #4CAF50; color: white;")
        self.btn_reset.setEnabled(False)
        self.label_order_id.setText(
            f"주문 ID: {self.order_id}  ·  순서 {seq} × {count}"
            f"  ·  시작 {start_idx + 1} · 끝 {end_idx}  ({len(self.exec_plan)} 스텝)")
        self.trigger_next_step()

    def stop_and_reset_process(self):
        self.is_auto_mode   = False
        self.plan_index     = -1
        self.emg_plan_index = -1
        self.exec_plan      = []
        self._async_update(self.present_ref, {
            "process_start_on": 0,
            **self._reset_pres_update(),
        })
        self.btn_auto_start.setEnabled(True)
        self.btn_auto_start.setStyleSheet(
            "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")
        self.btn_reset.setEnabled(False)
        for btn in self.buttons.values():
            btn.setStyleSheet(self._STYLE_IDLE)
            btn.setEnabled(False)
        self.label_order_id.setText("공정이 중단 및 리셋되었습니다.")
        self._apply_mode_ui()

    def trigger_emergency_stop(self):
        self.is_auto_mode   = False
        self.emg_plan_index = self.plan_index
        self.plan_index     = -1
        try:
            from dsr_msgs2.srv import MoveStop
            node = getattr(DR_init, '__dsr__node')
            if self._stop_client is None:
                self._stop_client = node.create_client(
                    MoveStop, 'motion/move_stop')
            req = MoveStop.Request()
            req.stop_mode = 0
            self._stop_client.call_async(req)
        except Exception as e:
            print(f"MoveStop 서비스 오류: {e}")
        emg_update = {
            "process_emg_on":   1,
            "process_start_on": 0,
            "last_step":        "EMERGENCY STOP",
        }
        step_name = "없음"
        if 0 <= self.emg_plan_index < len(self.exec_plan):
            n = self.exec_plan[self.emg_plan_index]
            step_name, curr_key, pres_key = self.steps[n - 1]
            emg_update[pres_key] = 0
            self.buttons[curr_key].setStyleSheet(self._STYLE_EMG)
        self._async_update(self.present_ref, emg_update)
        self.btn_auto_start.setEnabled(False)
        self.btn_reset.setEnabled(True)
        self.label_order_id.setText(
            f"🚨 비상 정지 — [{step_name}] 중단 · 리셋 버튼으로 재시작")
        QMessageBox.critical(
            self, "비상 정지",
            f"비상 정지!\n\n중단된 공정: [{step_name}]\n\n"
            "리셋 버튼을 눌러 해당 공정을 재시작하세요.")

    def reset_robot_error(self):
        self.btn_error_reset.setEnabled(False)
        self.btn_error_reset.setText("⏳ 전송 중...")
        try:
            from dsr_msgs2.srv import SetRobotMode
            node = getattr(DR_init, '__dsr__node')
            if self._error_reset_client is None:
                self._error_reset_client = node.create_client(
                    SetRobotMode, 'system/set_robot_mode')
            req = SetRobotMode.Request()
            req.robot_mode = 1
            self._error_reset_client.call_async(req)
            self.label_order_id.setText("✅ 에러 리셋 신호 전송 완료")
        except Exception as e:
            self.label_order_id.setText(f"❌ 에러 리셋 실패: {e}")
        QTimer.singleShot(2000, self._restore_error_reset_btn)

    def _restore_error_reset_btn(self):
        self.btn_error_reset.setEnabled(True)
        self.btn_error_reset.setText("⚠️ 로봇 에러 리셋 (Error Reset)")

    def reset_and_restart(self):
        if self.emg_plan_index < 0 or not self.order_id:
            return
        if not (0 <= self.emg_plan_index < len(self.exec_plan)):
            return
        n = self.exec_plan[self.emg_plan_index]
        name, key, pres_key = self.steps[n - 1]
        reset_time = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
        self._async_update(self.present_ref, {
            "process_emg_on":   0,
            "process_start_on": 1,
            "last_reset_time":  reset_time,
            "last_reset_step":  name,
            "last_step":        f"RESET → {name}",
        })
        self.is_auto_mode   = True
        self.plan_index     = self.emg_plan_index
        self.emg_plan_index = -1
        self.btn_reset.setEnabled(False)
        self.btn_auto_start.setEnabled(False)
        self.label_order_id.setText(f"주문 ID: {self.order_id}  [공정 재시작 중]")
        self.trigger_process(key, pres_key, name)

    def trigger_next_step(self):
        if not self.is_auto_mode:
            return
        if self.plan_index < 0 or self.plan_index >= len(self.exec_plan):
            self.finish_all()
            return
        n = self.exec_plan[self.plan_index]
        name, key, pres_key = self.steps[n - 1]
        self.trigger_process(key, pres_key, name)

    def trigger_process(self, step_key, present_key, step_name):
        update = {
            "last_step": step_name,
            **self._reset_pres_update(),
        }
        update[present_key] = 1
        self._async_update(self.present_ref, update)
        try:
            self.buttons[step_key].setStyleSheet(self._STYLE_RUNNING)
        except Exception:
            pass

    def _status_monitor_loop(self):
        while True:
            if self.is_auto_mode and 0 <= self.plan_index < len(self.exec_plan):
                try:
                    n = self.exec_plan[self.plan_index]
                    _, key, pres_key = self.steps[n - 1]
                    if self.present_ref.child(pres_key).get() == 0:
                        self.auto_step_signal.emit(key)
                        time.sleep(1.5)
                except Exception:
                    pass
            time.sleep(0.5)

    # ── 주문 감시 (manage_order.py 와 연동) ───────────────────────────
    def _order_watch_loop(self):
        """orders/ 에 대기중(waiting) 주문이 생기면 자동모드일 때 시작 트리거."""
        while True:
            time.sleep(1.5)
            try:
                # 수동 모드이거나 이미 자동 실행 중이면 건너뜀
                if self.manual_mode or self.is_auto_mode:
                    continue
                orders = self.orders_ref.get() or {}
                if not isinstance(orders, dict):
                    continue
                waiting = sorted(
                    [(k, v) for k, v in orders.items()
                     if isinstance(v, dict) and v.get('status') == 'waiting'],
                    key=lambda x: x[1].get('created_at', ''))
                if waiting:
                    oid, _ = waiting[0]
                    if oid != self._last_triggered:
                        self._last_triggered = oid
                        self.order_received_signal.emit(oid)
            except Exception as e:
                print(f"주문 감시 오류: {e}")

    @Slot(str)
    def _on_order_received(self, order_id):
        """대기중 주문이 감지되어 자동 실행 시작 (자동모드 + idle 일 때만)."""
        if self.manual_mode or self.is_auto_mode:
            return
        # create_new_order 상응 초기화 (시그널로 들어온 order_id 사용)
        self.order_id = order_id
        self.plan_index = -1
        self.emg_plan_index = -1
        self.exec_plan = []
        for btn in self.buttons.values():
            btn.setStyleSheet(self._STYLE_IDLE)
            btn.setEnabled(True)
        self.btn_auto_start.setEnabled(True)
        self.btn_auto_start.setStyleSheet(
            "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")
        self.btn_reset.setEnabled(False)
        self._async_update(self.present_ref, {
            "current_order":    order_id,
            "process_start_on": 0,
            "process_emg_on":   0,
            **self._reset_pres_update(),
        })
        # 주문 상태: waiting → processing
        self._async_update(self.orders_ref.child(order_id), {
            "status":     "processing",
            "updated_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        })
        self._apply_mode_ui()
        # 자동 공정 시작 — 내부에서 exec_plan 구성 · DB 업데이트 · trigger_next_step 호출
        self.start_auto_process()

    @Slot(str)
    def handle_auto_step(self, finished_key):
        if not self.is_auto_mode:
            return
        self.buttons[finished_key].setStyleSheet(self._STYLE_DONE)
        self.plan_index += 1
        self.trigger_next_step()

    def finish_all(self):
        self.is_auto_mode = False
        self._async_update(self.present_ref, {
            "process_start_on": 0,
            "last_step":        "All Processes Completed",
        })
        # 주문 상태: processing → done (manage_order.py 의 이력 리스트로 이동)
        if self.order_id:
            self._async_update(self.orders_ref.child(self.order_id), {
                "status":     "done",
                "updated_at": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            })
        self.btn_auto_start.setEnabled(True)
        self.btn_auto_start.setStyleSheet(
            "font-weight: bold; background-color: #E8F5E9; color: #2E7D32;")
        QMessageBox.information(self, "완료", "모든 공정이 완료되었습니다.")


# ══════════════════════════════════════════════════════════════════════════════
# 단독 창 (QMainWindow)
# ══════════════════════════════════════════════════════════════════════════════
class ManageControllWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("🍧 자동 공정 제어")
        self.resize(1100, 1320)
        self.setStyleSheet(
            "QMainWindow { background-color: #F4F7F9; }"
            " * { font-family: 'Malgun Gothic'; }")
        self.ui = DessertRobotUI()
        self.setCentralWidget(self.ui)


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    rclpy.init()

    # Firebase 초기화
    if not firebase_admin._apps:
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY),
            {'databaseURL': DB_URL})

    # ROS 서비스 호출용 DSR 노드 (비상정지 / 에러 리셋 서비스 호출에 필요)
    dsr_node = rclpy.create_node("manage_controll_node", namespace=ROBOT_ID)
    DR_init.__dsr__id    = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL
    DR_init.__dsr__node  = dsr_node

    # joint_states → Firebase robot_live_data 송신 (Manage_act 등 다른 UI 에서 활용)
    live_ref = db.reference('robot_live_data')
    joint_node = _JointStateSubscriber(live_ref)
    executor = MultiThreadedExecutor()
    executor.add_node(joint_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    app    = QApplication(sys.argv)
    window = ManageControllWindow()
    window.show()

    try:
        sys.exit(app.exec())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
