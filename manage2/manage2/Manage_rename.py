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
    QSpinBox, QListWidget, QFileDialog,
)
from PySide6.QtCore import Qt, Signal, Slot, QTimer

# ── 제거된 버튼용 더미 — 다른 메서드들이 setEnabled/setStyleSheet 등을 계속 호출해도
#    AttributeError 안 나도록 모든 메서드 호출을 흡수.
class _NoOpBtn:
    def __getattr__(self, name):
        return lambda *a, **kw: None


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

        # 사용자 요청으로 1. 주문 정보 그룹 + 8개 버튼 UI 모두 제거됨.
        # 다른 메서드가 self.btn_*, self.label_order_id 를 계속 호출하므로 _NoOpBtn 더미로 유지
        # (setText/setEnabled/setStyleSheet 등 모든 호출을 무시 → AttributeError 방지)
        self.btn_new_order      = _NoOpBtn()
        self.btn_mode_toggle    = _NoOpBtn()
        self.btn_virtual_toggle = _NoOpBtn()
        self.btn_auto_start     = _NoOpBtn()
        self.btn_auto_stop      = _NoOpBtn()
        self.btn_emg            = _NoOpBtn()
        self.btn_error_reset    = _NoOpBtn()
        self.btn_reset          = _NoOpBtn()
        self.label_order_id     = _NoOpBtn()

        # 1-B. DB 좌표 백업 / 복원 (Excel)
        backup_group  = QGroupBox("1-B. DB 좌표 백업 · 복원 (Excel)")
        backup_group.setStyleSheet(
            "QGroupBox { font-weight: bold; font-size: 13px; margin-top: 10px;"
            " border: 2px solid #7D3C98; border-radius: 6px; }"
            " QGroupBox::title { color: #7D3C98; padding: 0 6px; }")
        backup_lay = QHBoxLayout()

        self.btn_db_backup = QPushButton("📦 DB → Excel 백업")
        self.btn_db_backup.setFixedHeight(36)
        self.btn_db_backup.setToolTip(
            "factory_operations/prosess1~40 의 모든 step 좌표를\n"
            "manage2/backup_codi/backup_codi{N}.xlsx 로 저장 (자동 번호).")
        self.btn_db_backup.setStyleSheet(
            "QPushButton { background: #7D3C98; color: white; font-weight: bold;"
            " padding: 4px 12px; font-size: 12px; }"
            " QPushButton:hover { background: #5B2C6F; }")
        self.btn_db_backup.clicked.connect(self._db_backup_to_excel)
        backup_lay.addWidget(self.btn_db_backup)

        self.btn_db_restore = QPushButton("📥 Excel → DB 복원")
        self.btn_db_restore.setFixedHeight(36)
        self.btn_db_restore.setToolTip(
            "backup_codi/ 폴더의 backup_codi*.xlsx 를 선택해서\n"
            "공정별로 DB(factory_operations) 에 update.\n"
            "헤더 행 형식이 백업 파일과 동일해야 함.")
        self.btn_db_restore.setStyleSheet(
            "QPushButton { background: #2874A6; color: white; font-weight: bold;"
            " padding: 4px 12px; font-size: 12px; }"
            " QPushButton:hover { background: #1B4F72; }")
        self.btn_db_restore.clicked.connect(self._db_restore_from_excel)
        backup_lay.addWidget(self.btn_db_restore)

        self.lbl_backup_status = QLabel("대기 중")
        self.lbl_backup_status.setStyleSheet(
            "color: #555; font-size: 11px; padding: 4px 8px;")
        backup_lay.addWidget(self.lbl_backup_status, stretch=1)

        backup_group.setLayout(backup_lay)
        layout.addWidget(backup_group)

        # 2. 공정 횟수·순서 설정 그룹 — 사용자 요청으로 UI 제거됨.
        # 다른 메서드(_save_order_config, _refresh_start_pos_info, _seq_*, load_all_configs)가
        # spin/list 위젯의 value()/count()/clear() 등을 호출하므로 부모 없는 인스턴스로 유지.
        # 화면에 추가하지 않으면 표시되지 않음.
        self.spin_process_count = QSpinBox()
        self.spin_process_count.setRange(1, 100)
        self.spin_process_count.setValue(1)
        self.spin_start_pos = QSpinBox()
        self.spin_start_pos.setRange(1, 9999)
        self.spin_start_pos.setValue(1)
        self.spin_end_pos = QSpinBox()
        self.spin_end_pos.setRange(0, 9999)
        self.spin_end_pos.setValue(0)
        self.spin_seq_num = QSpinBox()
        self.spin_seq_num.setRange(1, 25)
        self.seq_list = QListWidget()
        self.start_pos_info = QLabel()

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

    # ── DB 좌표 백업 / 복원 (Excel) ──────────────────────────────────────
    def _db_backup_to_excel(self):
        """factory_operations/prosess1~40 → backup_codi/backup_codi{N}.xlsx 자동 번호."""
        import os, threading
        from datetime import datetime
        _THIS_DIR = os.path.dirname(os.path.abspath(__file__))
        backup_dir = os.path.join(_THIS_DIR, 'backup_codi')
        os.makedirs(backup_dir, exist_ok=True)

        existing_nums = []
        for fn in os.listdir(backup_dir):
            if fn.startswith('backup_codi') and fn.endswith('.xlsx'):
                base = fn[len('backup_codi'):-len('.xlsx')]
                try: existing_nums.append(int(base))
                except ValueError: pass
        next_n = (max(existing_nums) + 1) if existing_nums else 1
        out_path = os.path.join(backup_dir, f'backup_codi{next_n}.xlsx')

        self.lbl_backup_status.setText(f"📦 백업 중… backup_codi{next_n}.xlsx")
        self.btn_db_backup.setEnabled(False)
        self.btn_db_restore.setEnabled(False)

        def _run():
            try:
                from openpyxl import Workbook
                from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
                from openpyxl.utils import get_column_letter

                FIELD_HEADERS = ['step', 'item(이름)',
                                 'j1', 'j2', 'j3', 'j4', 'j5', 'j6',
                                 'x', 'y', 'z', 'a', 'b', 'c',
                                 'vel', 'grip', 'wait']
                FIELD_KEYS = ['', 'item',
                              'j1','j2','j3','j4','j5','j6',
                              'x','y','z','a','b','c',
                              'vel','grip','wait']
                NUMERIC = {'j1','j2','j3','j4','j5','j6',
                           'x','y','z','a','b','c','vel'}
                NAVY  = "1F4E79"
                LIGHT = "DDEBF7"
                hdr_font = Font(bold=True, color="FFFFFF", size=11)
                hdr_fill = PatternFill("solid", fgColor=NAVY)
                center   = Alignment(horizontal="center", vertical="center")
                thin     = Side(border_style="thin", color="BBBBBB")
                border   = Border(left=thin, right=thin, top=thin, bottom=thin)

                wb = Workbook(); wb.remove(wb.active)
                ops_ref = self.root_ref            # factory_operations 참조

                # ── META 시트 — 공정별 이름 + max_step 기록 ────────────────────
                # 공정 이름: order_config/process_names (list, 0-indexed)
                # max_step:  teaching_config/{prosess_key}/max_step
                try:
                    cfg_raw = db.reference('order_config').get() or {}
                    names_list = cfg_raw.get('process_names') if isinstance(cfg_raw, dict) else None
                    if not isinstance(names_list, list):
                        names_list = []
                except Exception:
                    names_list = []
                try:
                    tc_raw = db.reference('teaching_config').get() or {}
                    if not isinstance(tc_raw, dict):
                        tc_raw = {}
                except Exception:
                    tc_raw = {}

                meta_ws = wb.create_sheet(title='META')
                meta_headers = ['prosess_key', 'name (공정 이름)', 'max_step']
                for c_off, h in enumerate(meta_headers, 1):
                    cell = meta_ws.cell(row=1, column=c_off, value=h)
                    cell.font = hdr_font; cell.fill = hdr_fill
                    cell.alignment = center; cell.border = border
                for n in range(1, 41):
                    p_key_meta = f'prosess{n}'
                    name_val = ''
                    if 0 <= n - 1 < len(names_list):
                        v = names_list[n - 1]
                        if v is not None:
                            name_val = str(v)
                    max_step_val = ''
                    info = tc_raw.get(p_key_meta) if isinstance(tc_raw, dict) else None
                    if isinstance(info, dict) and 'max_step' in info:
                        try:
                            max_step_val = int(info['max_step'])
                        except Exception:
                            max_step_val = str(info['max_step'])
                    meta_ws.cell(row=n + 1, column=1, value=p_key_meta).border = border
                    meta_ws.cell(row=n + 1, column=2, value=name_val).border = border
                    meta_ws.cell(row=n + 1, column=3, value=max_step_val).border = border
                    if n % 2 == 0:
                        for c_off in range(1, 4):
                            meta_ws.cell(row=n + 1, column=c_off).fill = PatternFill(
                                "solid", fgColor=LIGHT)
                meta_ws.column_dimensions['A'].width = 15
                meta_ws.column_dimensions['B'].width = 30
                meta_ws.column_dimensions['C'].width = 12
                meta_ws.freeze_panes = 'A2'

                total_steps = 0
                non_empty = 0
                for n in range(1, 41):
                    p_key = f'prosess{n}'
                    raw = ops_ref.child(p_key).get()
                    if isinstance(raw, list):
                        steps = {str(i): v for i, v in enumerate(raw) if v is not None}
                    elif isinstance(raw, dict):
                        steps = {str(k): v for k, v in raw.items()}
                    else:
                        steps = {}
                    ws = wb.create_sheet(title=p_key)
                    for c_off, h in enumerate(FIELD_HEADERS, 1):
                        cell = ws.cell(row=1, column=c_off, value=h)
                        cell.font = hdr_font; cell.fill = hdr_fill
                        cell.alignment = center; cell.border = border
                    indices = sorted(int(k) for k in steps.keys() if str(k).isdigit())
                    for r_off, idx in enumerate(indices, 2):
                        data = steps.get(str(idx))
                        if not isinstance(data, dict): continue
                        c1 = ws.cell(row=r_off, column=1, value=idx + 1)
                        c1.alignment = center; c1.border = border
                        for c_off, key in enumerate(FIELD_KEYS[1:], 2):
                            v = data.get(key, data.get(key.upper(), ""))
                            if v is None: v = ""
                            if key in NUMERIC:
                                try:
                                    cell = ws.cell(row=r_off, column=c_off,
                                        value=(float(v) if v != "" else None))
                                    cell.number_format = "0.00"
                                except (ValueError, TypeError):
                                    cell = ws.cell(row=r_off, column=c_off, value=str(v))
                            else:
                                cell = ws.cell(row=r_off, column=c_off, value=str(v))
                            cell.alignment = center; cell.border = border
                        if r_off % 2 == 0:
                            for c_off in range(1, len(FIELD_HEADERS) + 1):
                                ws.cell(row=r_off, column=c_off).fill = PatternFill(
                                    "solid", fgColor=LIGHT)
                    widths = [7,18, 9,9,9,9,9,9, 10,10,10,9,9,9, 8,7,7]
                    for i, w in enumerate(widths, 1):
                        ws.column_dimensions[get_column_letter(i)].width = w
                    ws.freeze_panes = "B2"
                    if indices:
                        non_empty += 1; total_steps += len(indices)

                wb.save(out_path)
                ts = datetime.now().strftime("%H:%M:%S")
                msg = (f"✅ {ts} 백업 완료 → backup_codi{next_n}.xlsx  "
                       f"({non_empty}/40공정, {total_steps} step)")
                # 메인 스레드 업데이트는 setText (PySide signal-free 안전 패턴 — 단일 라벨)
                from PySide6.QtCore import QMetaObject, Q_ARG, Qt as _Qt
                QMetaObject.invokeMethod(self.lbl_backup_status, "setText",
                    _Qt.QueuedConnection, Q_ARG(str, msg))
                QMetaObject.invokeMethod(self.btn_db_backup, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
                QMetaObject.invokeMethod(self.btn_db_restore, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
                print(msg, "→", out_path)
            except Exception as e:
                from PySide6.QtCore import QMetaObject, Q_ARG, Qt as _Qt
                err = f"❌ 백업 실패: {e!r}"
                QMetaObject.invokeMethod(self.lbl_backup_status, "setText",
                    _Qt.QueuedConnection, Q_ARG(str, err))
                QMetaObject.invokeMethod(self.btn_db_backup, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
                QMetaObject.invokeMethod(self.btn_db_restore, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
                print(err)
        threading.Thread(target=_run, daemon=True).start()

    def _db_restore_from_excel(self):
        """backup_codi/backup_codi*.xlsx 선택 → 시트별로 prosess DB 에 update.
        각 시트는 'prosessN' 이름 + 백업 헤더 형식이어야 함."""
        import os, threading
        from datetime import datetime
        _THIS_DIR = os.path.dirname(os.path.abspath(__file__))
        backup_dir = os.path.join(_THIS_DIR, 'backup_codi')
        os.makedirs(backup_dir, exist_ok=True)

        path, _ = QFileDialog.getOpenFileName(
            self, "복원할 Excel 파일 선택", backup_dir,
            "Excel Files (*.xlsx);;All Files (*)")
        if not path:
            self.lbl_backup_status.setText("복원 취소")
            return

        # 사용자 확인
        if QMessageBox.question(
                self, "DB 복원 확인",
                f"선택 파일: {os.path.basename(path)}\n\n"
                f"각 시트 (prosess1~40) 의 데이터를 DB 에 update 합니다.\n"
                f"기존 DB 의 step 데이터를 덮어씁니다 (시트에 있는 step만).\n\n"
                f"진행하시겠습니까?",
                QMessageBox.Yes | QMessageBox.No) != QMessageBox.Yes:
            self.lbl_backup_status.setText("복원 취소")
            return

        self.lbl_backup_status.setText(f"📥 복원 중… {os.path.basename(path)}")
        self.btn_db_backup.setEnabled(False)
        self.btn_db_restore.setEnabled(False)

        def _run():
            from PySide6.QtCore import QMetaObject, Q_ARG, Qt as _Qt
            try:
                from openpyxl import load_workbook
                wb = load_workbook(path, data_only=True)
                ops_ref = self.root_ref            # factory_operations 참조

                NUMERIC = {'j1','j2','j3','j4','j5','j6',
                           'x','y','z','a','b','c','vel'}
                STR_FIELDS = {'item', 'grip', 'wait'}
                # 백업 헤더 표준 — 'item(이름)' 같은 친근형도 'item' 으로 매핑
                HEADER_TO_KEY = {
                    'item(이름)': 'item', '이름': 'item', 'item': 'item',
                    'step': '_step', 'STEP': '_step',
                }

                # ── META 시트 복원 — order_config/process_names + teaching_config/{p}/max_step ──
                meta_names_updated = 0
                meta_max_updated = 0
                if 'META' in wb.sheetnames:
                    meta_ws = wb['META']
                    # 헤더: prosess_key | name | max_step
                    names_arr = [None] * 40
                    max_step_map = {}
                    for r in range(2, meta_ws.max_row + 1):
                        p_key_v = meta_ws.cell(row=r, column=1).value
                        name_v   = meta_ws.cell(row=r, column=2).value
                        max_v    = meta_ws.cell(row=r, column=3).value
                        if not p_key_v or not str(p_key_v).startswith('prosess'):
                            continue
                        try:
                            n_idx = int(str(p_key_v).replace('prosess', '')) - 1
                        except ValueError:
                            continue
                        if not (0 <= n_idx < 40):
                            continue
                        if name_v is not None and str(name_v).strip() != '':
                            names_arr[n_idx] = str(name_v).strip()
                            meta_names_updated += 1
                        if max_v is not None and str(max_v).strip() != '':
                            try:
                                max_step_map[f'prosess{n_idx + 1}'] = int(max_v)
                                meta_max_updated += 1
                            except (ValueError, TypeError):
                                pass
                    # process_names 는 list 로 한꺼번에 set (None 자리 빈 문자열로)
                    if any(n is not None for n in names_arr):
                        names_to_write = [n if n is not None else '' for n in names_arr]
                        try:
                            db.reference('order_config').update({'process_names': names_to_write})
                        except Exception as e:
                            print(f"❌ process_names 복원 실패: {e}")
                    # max_step 은 공정별로 update
                    for p_key_m, max_v in max_step_map.items():
                        try:
                            db.reference(f'teaching_config/{p_key_m}').update({'max_step': max_v})
                        except Exception as e:
                            print(f"❌ {p_key_m}/max_step 복원 실패: {e}")

                ok_sheets = 0
                fail_sheets = 0
                total_rows = 0
                for sheet_name in wb.sheetnames:
                    if not sheet_name.startswith('prosess'):
                        continue
                    try:
                        n = int(sheet_name[len('prosess'):])
                    except ValueError:
                        continue
                    if not (1 <= n <= 40):
                        continue
                    ws = wb[sheet_name]
                    if ws.max_row < 2:
                        continue
                    # 헤더 행 읽기
                    headers = []
                    for c in range(1, ws.max_column + 1):
                        h = ws.cell(row=1, column=c).value
                        h_str = str(h).strip() if h is not None else ""
                        headers.append(HEADER_TO_KEY.get(h_str, h_str.lower()))

                    rows_payload = {}
                    for r in range(2, ws.max_row + 1):
                        row_data = {}
                        step_idx = None
                        for c, key in enumerate(headers, 1):
                            v = ws.cell(row=r, column=c).value
                            if key == '_step':
                                if v is not None:
                                    try: step_idx = int(v) - 1   # 1-based → 0-based
                                    except (ValueError, TypeError): pass
                                continue
                            if not key or v is None:
                                continue
                            if key in NUMERIC:
                                try: row_data[key] = float(v)
                                except (ValueError, TypeError): row_data[key] = str(v)
                            elif key in STR_FIELDS:
                                row_data[key] = str(v)
                            else:
                                row_data[key] = v
                        if step_idx is not None and row_data:
                            rows_payload[str(step_idx)] = row_data

                    if not rows_payload:
                        continue
                    try:
                        for idx_str, payload in rows_payload.items():
                            ops_ref.child(sheet_name).child(idx_str).update(payload)
                        ok_sheets += 1
                        total_rows += len(rows_payload)
                    except Exception as e:
                        fail_sheets += 1
                        print(f"❌ {sheet_name} 복원 실패: {e}")

                ts = datetime.now().strftime("%H:%M:%S")
                meta_part = ""
                if meta_names_updated or meta_max_updated:
                    meta_part = f"  ·  META: 이름 {meta_names_updated}/40, max_step {meta_max_updated}/40"
                msg = (f"✅ {ts} 복원 완료 ← {os.path.basename(path)}  "
                       f"({ok_sheets}공정, {total_rows}행){meta_part}")
                if fail_sheets:
                    msg += f"  ⚠ 실패 시트 {fail_sheets}개"
                QMetaObject.invokeMethod(self.lbl_backup_status, "setText",
                    _Qt.QueuedConnection, Q_ARG(str, msg))
                print(msg)
            except Exception as e:
                err = f"❌ 복원 실패: {e!r}"
                QMetaObject.invokeMethod(self.lbl_backup_status, "setText",
                    _Qt.QueuedConnection, Q_ARG(str, err))
                print(err)
            finally:
                QMetaObject.invokeMethod(self.btn_db_backup, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
                QMetaObject.invokeMethod(self.btn_db_restore, "setEnabled",
                    _Qt.QueuedConnection, Q_ARG(bool, True))
        threading.Thread(target=_run, daemon=True).start()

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
