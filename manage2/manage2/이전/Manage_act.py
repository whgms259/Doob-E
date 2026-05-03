"""Manager_act.py — 로봇 공정 통합 관제/실행 단독 창

process_robot_command_process11.py 를 manage/ 폴더용으로 이식한 파일.
 - 내부 src/ 폴더 (manage/src/) 안의 process{N}_move(_db).py 스크립트를 서브프로세스로 실행
 - 40공정 상태 모니터링 · Max Step 표시 · 팝업으로 진행 스텝/좌표/상태 확인
 - 비상정지는 motion/move_stop ROS 서비스 + jog(0,0,0) 보조
"""

import sys
import os
import glob
import math
import time
import signal
import threading
import subprocess
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db
import rclpy
import DR_init
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from PySide6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout,
                               QLabel, QListWidget, QProgressBar, QGroupBox,
                               QTableWidget, QTableWidgetItem, QHeaderView,
                               QLineEdit, QGridLayout, QScrollArea, QPushButton,
                               QDialog, QCheckBox)
from PySide6.QtCore import Qt, Signal, Slot, QTimer

# --- 로봇 기본 설정 ---
ROBOT_ID = "dsr01"
ROBOT_MODEL = "m0609"

# 공정 개수 (prosess1 ~ prosess40)
NUM_PROCESSES = 40


# ── ROS2 joint_states → Firebase robot_live_data ────────────────────────────
class _JointStateSubscriber(Node):
    """standalone 실행 시에도 Firebase robot_live_data 가 갱신되도록
    joint_states 를 구독해 Firebase 에 write. (Manage_jog 의 RobotLiveSubscriber 와 동일 패턴)"""
    def __init__(self, firebase_live_ref):
        super().__init__('manage_act_joint_sub', namespace=ROBOT_ID)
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

# 내부 src 폴더 — 이 파일과 같은 폴더의 src 디렉터리 (manage/src/)
_THIS_DIR         = os.path.dirname(os.path.abspath(__file__))
INTERNAL_SRC      = os.path.join(_THIS_DIR, "src")          # fallback *_move_db.py
INTERNAL_SRC_PROC = os.path.join(INTERNAL_SRC, "process")   # 우선 탐색 — 커스텀 파일


class ProcessRunPopup(QDialog):
    """공정 실행 중 현재 좌표/실행상태/max_step 을 실시간으로 보여주는 팝업."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("🚀 공정 실행 모니터")
        self.setWindowFlag(Qt.WindowStaysOnTopHint, True)
        self.setModal(False)
        self.resize(520, 360)
        self.setStyleSheet("background-color: #FBFCFC; font-family: 'Malgun Gothic';")

        lay = QVBoxLayout(self)

        self.title_lbl = QLabel("대기 중")
        self.title_lbl.setStyleSheet(
            "font-size: 18px; font-weight: bold; color: #2E86C1; padding: 6px;")
        self.title_lbl.setAlignment(Qt.AlignCenter)
        lay.addWidget(self.title_lbl)

        self.status_lbl = QLabel("⏳ 상태: 대기")
        self.status_lbl.setStyleSheet("font-size: 13px; color: #555; padding: 4px;")
        lay.addWidget(self.status_lbl)

        self.max_lbl = QLabel("Max Step: -")
        self.max_lbl.setStyleSheet(
            "font-size: 13px; color: #8E44AD; font-weight: bold; padding: 4px;")
        lay.addWidget(self.max_lbl)

        # 진행중 스텝 표시 (스크립트가 current_status/step_progress 로 보고한 값)
        step_grp = QGroupBox("📍 진행중 스텝")
        step_lay = QVBoxLayout(step_grp)
        self.step_lbl = QLabel("- / -")
        self.step_lbl.setAlignment(Qt.AlignCenter)
        self.step_lbl.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: #B03A2E; padding: 4px;")
        step_lay.addWidget(self.step_lbl)
        self.step_bar = QProgressBar()
        self.step_bar.setRange(0, 100)
        self.step_bar.setValue(0)
        self.step_bar.setStyleSheet(
            "QProgressBar { border: 1px solid #B03A2E; border-radius: 4px; text-align: center; }"
            " QProgressBar::chunk { background-color: #E74C3C; }")
        step_lay.addWidget(self.step_bar)
        lay.addWidget(step_grp)

        # 관절 좌표
        joint_grp = QGroupBox("현재 관절 좌표 (°)")
        joint_lay = QGridLayout(joint_grp)
        self.joint_lbls = []
        for i in range(6):
            joint_lay.addWidget(QLabel(f"<b>J{i+1}</b>"), 0, i, Qt.AlignCenter)
            lbl = QLabel("0.00")
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet(
                "background: #EBF5FB; color: #1A5276; font-weight: bold;"
                " padding: 4px; border: 1px solid #AED6F1;")
            joint_lay.addWidget(lbl, 1, i)
            self.joint_lbls.append(lbl)
        lay.addWidget(joint_grp)

        # TCP 좌표
        tcp_grp = QGroupBox("현재 TCP 좌표 (mm / °)")
        tcp_lay = QGridLayout(tcp_grp)
        self.tcp_lbls = []
        for i, n in enumerate(["X", "Y", "Z", "A", "B", "C"]):
            tcp_lay.addWidget(QLabel(f"<b>{n}</b>"), 0, i, Qt.AlignCenter)
            lbl = QLabel("0.00")
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet(
                "background: #E8F8F5; color: #117A65; font-weight: bold;"
                " padding: 4px; border: 1px solid #A3E4D7;")
            tcp_lay.addWidget(lbl, 1, i)
            self.tcp_lbls.append(lbl)
        lay.addWidget(tcp_grp)

        # 🤏 그리퍼 상태 — DO (출력 명령) + DI (확인 신호)
        grip_grp = QGroupBox("🤏 그리퍼 상태  (DO=명령  ·  DI=확인)")
        grip_lay = QGridLayout(grip_grp)
        hdr_left  = QLabel("[출력 DO]")
        hdr_right = QLabel("[확인 DI]")
        for h in (hdr_left, hdr_right):
            h.setAlignment(Qt.AlignCenter)
            h.setStyleSheet("font-size: 11px; color: #5D6D7E; font-weight: bold;")
        grip_lay.addWidget(hdr_left,  0, 0, 1, 2)
        grip_lay.addWidget(hdr_right, 0, 2, 1, 2)

        self.grip_do_close_lbl = QLabel("⚪ 닫힘  OFF (DO1)")
        self.grip_do_open_lbl  = QLabel("⚪ 열림  OFF (DO2)")
        self.grip_di_close_lbl = QLabel("⚪ 닫힘  OFF (DI1)")
        self.grip_di_open_lbl  = QLabel("⚪ 열림  OFF (DI2)")
        for lbl in (self.grip_do_close_lbl, self.grip_do_open_lbl,
                    self.grip_di_close_lbl, self.grip_di_open_lbl):
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFixedHeight(38)
            lbl.setStyleSheet(
                "font-size: 13px; font-weight: bold; padding: 4px;"
                " background: #F8F9F9; color: #566573; border: 1px solid #D5D8DC;")
        grip_lay.addWidget(self.grip_do_close_lbl, 1, 0)
        grip_lay.addWidget(self.grip_do_open_lbl,  1, 1)
        grip_lay.addWidget(self.grip_di_close_lbl, 1, 2)
        grip_lay.addWidget(self.grip_di_open_lbl,  1, 3)
        lay.addWidget(grip_grp)

        close_btn = QPushButton("닫기")
        close_btn.setStyleSheet("height: 30px;")
        close_btn.clicked.connect(self.hide)
        lay.addWidget(close_btn)

    def set_process(self, name, max_step):
        self.title_lbl.setText(f"🚀 {name} 실행 중")
        self.status_lbl.setText("✅ 상태: 진행중")
        self.max_lbl.setText(
            f"Max Step: {max_step}" if max_step is not None
            else "Max Step: 미설정 (전체 실행)")
        self.clear_step()

    def set_idle(self):
        self.title_lbl.setText("대기 중")
        self.status_lbl.setText("⏳ 상태: 대기")
        self.clear_step()

    def set_step(self, idx, total):
        """스크립트가 보고한 현재 스텝을 표시 (idx 1-based)."""
        if idx is None or total is None or total <= 0:
            self.clear_step()
            return
        self.step_lbl.setText(f"스텝  {idx}  /  {total}")
        try:
            pct = int(min(100, max(0, (idx / total) * 100)))
        except Exception:
            pct = 0
        self.step_bar.setValue(pct)

    def clear_step(self):
        self.step_lbl.setText("- / -")
        self.step_bar.setValue(0)

    def update_joint(self, pos):
        for i, v in enumerate(pos[:6]):
            self.joint_lbls[i].setText(f"{v:.2f}")

    def update_tcp(self, pos):
        for i, v in enumerate(pos[:6]):
            self.tcp_lbls[i].setText(f"{v:.2f}")

    def update_gripper(self, di_close, di_open, do_close=None, do_open=None):
        """DO (명령) 과 DI (확인) 를 색상 + 텍스트로 반영."""
        BASE_OFF = ("font-size: 13px; font-weight: bold; padding: 4px;"
                    " background: #F8F9F9; color: #566573; border: 1px solid #D5D8DC;")
        STY_OPEN_ON = ("font-size: 13px; font-weight: bold; padding: 4px;"
                       " background: #D5F5E3; color: #145A32; border: 2px solid #27AE60;")
        STY_CLOSE_ON = ("font-size: 13px; font-weight: bold; padding: 4px;"
                        " background: #FADBD8; color: #78281F; border: 2px solid #C0392B;")

        def _apply(lbl, on, label_on, label_off, sty_on):
            if on:
                lbl.setText(label_on)
                lbl.setStyleSheet(sty_on)
            else:
                lbl.setText(label_off)
                lbl.setStyleSheet(BASE_OFF)

        # DO — 명령 신호 (None 이면 '—' 표시)
        if do_close is None:
            self.grip_do_close_lbl.setText("—  (DO1)")
            self.grip_do_close_lbl.setStyleSheet(BASE_OFF)
        else:
            _apply(self.grip_do_close_lbl, bool(do_close),
                   "🔴 닫힘 명령 (DO1 ON)", "⚪ 닫힘  OFF (DO1)", STY_CLOSE_ON)
        if do_open is None:
            self.grip_do_open_lbl.setText("—  (DO2)")
            self.grip_do_open_lbl.setStyleSheet(BASE_OFF)
        else:
            _apply(self.grip_do_open_lbl, bool(do_open),
                   "🟢 열림 명령 (DO2 ON)", "⚪ 열림  OFF (DO2)", STY_OPEN_ON)
        # DI — 확인 신호
        _apply(self.grip_di_close_lbl, bool(di_close),
               "🔴 닫힘 확인 (DI1 ON)", "⚪ 닫힘  OFF (DI1)", STY_CLOSE_ON)
        _apply(self.grip_di_open_lbl, bool(di_open),
               "🟢 열림 확인 (DI2 ON)", "⚪ 열림  OFF (DI2)", STY_OPEN_ON)


class IntegratedRobotUI(QWidget):
    data_updated    = Signal(dict)
    present_updated = Signal(dict)
    config_updated  = Signal(dict)
    order_config_updated = Signal(dict)   # order_config 변경 → 공정 이름 등
    joint_coord_sig = Signal(list)
    tcp_coord_sig   = Signal(list)
    gripper_sig     = Signal(int, int, int, int)    # (di_close, di_open, do_close, do_open)

    def __init__(self, node):
        super().__init__()
        self.node = node
        self.executed_processes = set()
        self.running_process    = None
        self.running_idx        = -1
        self._stop_client       = None
        self.max_steps          = {}

        # [환경 설정]
        self.JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
        self.DB_URL = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'
        # 공정 스크립트는 이 파일과 같은 폴더의 src/ 안에서 실행 (manage/src/)
        self.ROBOT_SCRIPT_DIR = INTERNAL_SRC

        # [조그 값 설정]
        self.JOINT_SPEEDS = {1: 20.0, 2: 15.0, 3: 15.0, 4: 30.0, 5: 30.0, 6: 50.0}
        self.TASK_SPEEDS  = {1: 50.0, 2: 50.0, 3: 50.0, 4: 10.0, 5: 10.0, 6: 10.0}

        self.init_firebase()
        self.init_ui()
        self.start_monitoring()
        self.load_max_steps()
        self.load_order_config()

        # 팝업 좌표 갱신 — 백그라운드 스레드에서 ROS 호출, 시그널로 UI 갱신
        self.popup = ProcessRunPopup(self)
        self.joint_coord_sig.connect(self.popup.update_joint)
        self.tcp_coord_sig.connect(self.popup.update_tcp)
        self.gripper_sig.connect(self.popup.update_gripper)
        self._coord_stop = False
        threading.Thread(target=self._coord_poll_loop, daemon=True).start()

    # ── Firebase ──────────────────────────────────────────────────────────────
    def init_firebase(self):
        try:
            if not firebase_admin._apps:
                cred = credentials.Certificate(self.JSON_KEY)
                firebase_admin.initialize_app(cred, {'databaseURL': self.DB_URL})
            self.root_ref         = db.reference('factory_operations')
            self.present_ref      = db.reference('current_status')
            self.config_ref       = db.reference('teaching_config')
            self.order_config_ref = db.reference('order_config')   # 공정 이름 · 가상모드 등
            print("✅ Firebase 연결 성공!")
        except Exception as e:
            print(f"❌ Firebase 연결 실패: {e}")

    def load_max_steps(self):
        """teaching_config .get() 을 백그라운드 스레드에서 수행 후 시그널로 UI 갱신."""
        def _run():
            try:
                cfg = self.config_ref.get() or {}
            except Exception as e:
                print(f"max_step 로드 실패: {e}")
                cfg = {}
            if not isinstance(cfg, dict):
                cfg = {}
            self.config_updated.emit(cfg)
        threading.Thread(target=_run, daemon=True).start()

    def load_order_config(self):
        """order_config (공정 이름 등) 을 백그라운드에서 로드 후 시그널로 반영."""
        def _run():
            try:
                cfg = self.order_config_ref.get() or {}
            except Exception as e:
                print(f"order_config 로드 실패: {e}")
                cfg = {}
            if not isinstance(cfg, dict):
                cfg = {}
            self.order_config_updated.emit(cfg)
        threading.Thread(target=_run, daemon=True).start()

    # ── 수동 실행 ▶ 버튼 핸들러 ──────────────────────────────────────
    def _on_manual_run_clicked(self, idx):
        """수동 실행 — atomic Firebase update + 직접 subprocess 실행.

        🛡 Race-safe 설계:
          • EMG 해제 + _present=1 을 단일 update() 로 atomic 보장
            → listener 가 stale emg=1 로 subprocess 죽이는 것 방지
          • _emg_handled 플래그 메모리에서도 즉시 False 로 (listener 보다 먼저)
          • executed_processes 에 미리 추가 → listener 중복 실행 차단

        DB좌표구동 체크 상태에 따라:
          ☑ 체크: src/process{N}_move_db.py (DB 좌표 기반)
          ☐ 해제: src/process/process{N}_*.py (커스텀 파일, 기본)
        """
        try:
            name, db_key = self.unit_names[idx]
        except Exception:
            print(f"⚠ 잘못된 idx={idx}")
            return

        # 1) EMG 상태 검사 — Firebase + 메모리 양쪽
        # ⚠ EMG 는 current_status 에 기록 (Manage_controll 의 _emergency_handler 참조)
        emg_in_db = False
        try:
            emg_val = self.present_ref.child('process_emg_on').get()
            emg_in_db = str(emg_val) == "1"
        except Exception:
            pass
        emg_active = getattr(self, "_emg_handled", False) or emg_in_db

        if emg_active:
            from PySide6.QtWidgets import QMessageBox
            ans = QMessageBox.question(
                self, "비상정지 활성",
                "비상정지(EMG) 가 활성 상태입니다.\n"
                "해제하고 수동 실행을 진행하시겠습니까?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ans != QMessageBox.Yes:
                self.status_lbl.setText("⚠ 비상정지 활성 — 수동 실행 취소")
                return

        # 2) 스크립트 경로 결정
        path = self._script_path_for(idx)
        if not path:
            from PySide6.QtWidgets import QMessageBox
            QMessageBox.warning(
                self, "스크립트 없음",
                f"공정 {idx+1} ({name}) 의 실행 파일을 찾지 못했습니다.\n\n"
                f"DB 좌표 구동 체크 상태와 파일 경로를 확인하세요.")
            return

        mode = "DB좌표" if self.use_db_mode[idx] else "커스텀"
        fname = os.path.basename(path)

        # 3) 중복 실행 차단
        if path in self.executed_processes:
            self.status_lbl.setText(f"⚠ 공정 {idx+1} 이미 실행 중 — {fname}")
            return

        # 4) 🔥 atomic Firebase update — EMG 해제 + _present=1 동시 적용
        # 다른 _present 도 0 으로 일괄 리셋 (Manage_controll 의 manual button 과 동일 패턴)
        # → 이전 stale 값 정리 + 깨끗한 시작 상태
        update_payload = {f"prosess{i}_present": 0 for i in range(1, 41)}
        update_payload[db_key] = 1
        if emg_active:
            update_payload['process_emg_on'] = 0
            self._emg_handled = False   # 메모리 플래그 즉시 클리어
        update_payload['last_step'] = f"MANUAL: {name}"

        try:
            self.present_ref.update(update_payload)
            print(f"✅ Firebase atomic update 완료 → {db_key}=1, emg=0")
        except Exception as e:
            from PySide6.QtWidgets import QMessageBox
            QMessageBox.critical(self, "Firebase 오류", f"신호 쓰기 실패: {e}")
            return

        # order_config 의 EMG 도 클리어 (양쪽 노드 일관성)
        if emg_active:
            try:
                self.order_config_ref.update({'process_emg_on': 0})
            except Exception:
                pass

        # 5) 🚀 subprocess 직접 실행 — listener race 회피
        self.executed_processes.add(path)
        self.run_process_script(path, pres_key=db_key)

        # 6) UI 즉시 갱신
        self.status_lbl.setText(
            f"▶ 수동 실행: 공정 {idx+1} ({mode}) → {fname}")
        try:
            self.status_table.setItem(idx, 1, QTableWidgetItem("✅ 진행중"))
            self.status_table.setItem(idx, 2, QTableWidgetItem("1"))
            # 다른 row 의 신호값 셀도 0 으로 표시 (atomic update 와 동기)
            for j, (_, other_key) in enumerate(self.unit_names):
                if j != idx:
                    self.status_table.setItem(j, 2, QTableWidgetItem("0"))
        except Exception:
            pass
        max_v = self.max_steps.get(f"prosess{idx + 1}")
        self.running_idx = idx
        try:
            self.popup.set_process(name, max_v)
            self._set_live_task(name, max_v)
        except Exception:
            pass
        print(f"▶ 수동 실행 완료 호출: 공정 {idx+1} ({mode}) → {fname}")

    # ── 메인 윈도우 라이브 진행상황 패널 업데이트 ─────────────────────
    @Slot(list)
    def _update_live_joint(self, pos):
        if not pos:
            return
        for i, val in enumerate(pos[:6]):
            try:
                self.live_joint_lbls[i].setText(f"{float(val):+7.2f}")
            except Exception:
                pass

    @Slot(list)
    def _update_live_tcp(self, pos):
        if not pos:
            return
        for i, val in enumerate(pos[:6]):
            try:
                self.live_tcp_lbls[i].setText(f"{float(val):+7.2f}")
            except Exception:
                pass

    @Slot(int, int, int, int)
    def _update_live_gripper(self, di_close, di_open, do_close, do_open):
        di_str = (
            f"닫힘 {'🟢ON' if di_close else '⚪OFF'}  ·  "
            f"열림 {'🟢ON' if di_open else '⚪OFF'}")
        do_str = (
            f"닫힘 {'🔴ON' if do_close else '⚪OFF'}  ·  "
            f"열림 {'🟢ON' if do_open else '⚪OFF'}")
        self.live_gripper_lbl.setText(
            f"🤏 그리퍼:  DI=[{di_str}]   DO=[{do_str}]")

    def _set_live_task(self, name, max_step):
        """현재 실행 공정 + max_step 표시. 진행률 0%."""
        try:
            self.live_task_lbl.setText(f"공정: ▶ {name}")
            self.live_step_lbl.setText(f"Step: 0/{max_step}")
            self.live_progress.setValue(0)
        except Exception:
            pass

    def _set_live_step(self, idx, total):
        try:
            self.live_step_lbl.setText(f"Step: {idx}/{total}")
            pct = int((idx / total) * 100) if total > 0 else 0
            self.live_progress.setValue(min(100, max(0, pct)))
        except Exception:
            pass

    def _set_live_idle(self):
        try:
            self.live_task_lbl.setText("공정: ⏳ 대기")
            self.live_step_lbl.setText("Step: -/-")
            self.live_progress.setValue(0)
            for lbl in self.live_joint_lbls + self.live_tcp_lbls:
                lbl.setText("—")
            self.live_gripper_lbl.setText("🤏 그리퍼:  DI=[—]   DO=[—]")
            self.live_coords_view.clear()
        except Exception:
            pass

    def _update_live_coords_for_active(self, active_idx_list):
        """신호값=1 인 공정들의 factory_operations 좌표 스텝 리스트를 표시."""
        if not active_idx_list:
            try:
                self.live_coords_view.clear()
            except Exception:
                pass
            return
        try:
            lines = []
            for idx in active_idx_list:
                p_key = f"prosess{idx + 1}"
                name = self.unit_names[idx][0]
                mode = "DB좌표" if (0 <= idx < len(self.use_db_mode)
                                  and self.use_db_mode[idx]) else "커스텀"
                # max_step 표시
                max_step = self.max_steps.get(p_key, "?")
                lines.append(f"━━━━ [{idx+1:02d}] {name}  ({mode}, max_step={max_step}) ━━━━")
                # 좌표 데이터 로드
                try:
                    data = self.root_ref.child(p_key).get() or {}
                except Exception as e:
                    lines.append(f"  ❌ DB 로드 실패: {e}")
                    continue
                if not isinstance(data, dict) or not data:
                    lines.append(f"  ⚠ {p_key} 좌표 없음 (DB 비어있음)")
                    continue
                # 정수 키만 정렬 (0, 1, 2, ...)
                sorted_items = sorted(
                    ((int(k), v) for k, v in data.items() if str(k).isdigit()),
                    key=lambda x: x[0])
                if not sorted_items:
                    lines.append(f"  ⚠ {p_key} 에 step 좌표 없음")
                    continue
                for step_idx, step in sorted_items:
                    if not isinstance(step, dict):
                        continue
                    # j1~j6 추출 (대소문자 허용)
                    low = {k.lower(): v for k, v in step.items()}
                    joints = [low.get(f'j{i}') for i in range(1, 7)]
                    grip = low.get('grip', '-')
                    wait = low.get('wait', '-')
                    j_str = "  ".join(
                        f"{j:>+7.2f}" if isinstance(j, (int, float)) else "  —  "
                        for j in joints)
                    marker = "▶" if step_idx < int(max_step) else "·" if max_step != "?" else "?"
                    lines.append(
                        f"  {marker} Step {step_idx:02d}  J:[{j_str}]  GRIP={grip}  WAIT={wait}")
            self.live_coords_view.setPlainText("\n".join(lines))
            # 스크롤 맨 위로
            self.live_coords_view.verticalScrollBar().setValue(0)
        except Exception as e:
            try:
                self.live_coords_view.setPlainText(f"❌ 좌표 표시 오류: {e}")
            except Exception:
                pass

    def _apply_max_step_cell(self, i):
        v = self.max_steps.get(f"prosess{i+1}")
        txt = str(v) if v is not None else "-"
        self.status_table.setItem(i, 3, QTableWidgetItem(txt))

    # ── UI ────────────────────────────────────────────────────────────────────
    def init_ui(self):
        self.setWindowTitle("Rokey 로봇 공정 통합 관제 및 제어 (40공정)")
        self.resize(1280, 1020)
        self.setStyleSheet("background-color: #F4F7F9; font-family: 'Malgun Gothic';")

        main_layout = QVBoxLayout(self)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content_widget = QWidget()
        scroll_layout = QVBoxLayout(content_widget)

        # 1. 실시간 모니터링 섹션
        monitor_group = QGroupBox("📊 실시간 공정 모니터링 (1~40공정)")
        monitor_layout = QVBoxLayout(monitor_group)
        self.total_progress = QProgressBar()
        self.total_progress.setRange(0, NUM_PROCESSES)
        self.total_progress.setStyleSheet("QProgressBar::chunk { background-color: #3498DB; }")
        monitor_layout.addWidget(self.total_progress)

        # 5번째 컬럼 — DB 좌표 구동 토글, 6번째 — 수동 실행 ▶ 버튼
        self.status_table = QTableWidget(NUM_PROCESSES, 6)
        self.status_table.setHorizontalHeaderLabels(
            ["공정 명칭", "상태", "신호값", "Max Step", "DB 좌표 구동", "수동 실행"])
        self.status_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        # 좁은 컬럼 (체크박스/버튼)
        self.status_table.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeToContents)
        self.status_table.horizontalHeader().setSectionResizeMode(5, QHeaderView.ResizeToContents)
        # 공정별 DB 모드 ON/OFF 상태
        self.use_db_mode = [False] * NUM_PROCESSES
        # Firebase 에 영구 저장 — 재시작 시에도 보존
        try:
            self._db_mode_ref = db.reference('manage_act/use_db_mode')
        except Exception:
            self._db_mode_ref = None
        # 체크박스 핸들 보관
        self._db_mode_checks = []
        self.unit_names = [
            ("Process 1: 얼음 퍼기",    "prosess1_present"),
            ("Process 2: 컵에 붓기 1",  "prosess2_present"),
            ("Process 3: 팥 퍼기",      "prosess3_present"),
            ("Process 4: 컵에 붓기 2",  "prosess4_present"),
            ("Process 5: 과일 퍼기",    "prosess5_present"),
            ("Process 6: 컵에 붓기 3",  "prosess6_present"),
            ("Process 7",  "prosess7_present"),
            ("Process 8",  "prosess8_present"),
            ("Process 9",  "prosess9_present"),
            ("Process 10", "prosess10_present"),
            ("Process 11", "prosess11_present"),
            ("Process 12", "prosess12_present"),
            ("Process 13", "prosess13_present"),
            ("Process 14", "prosess14_present"),
            ("Process 15", "prosess15_present"),
            ("Process 16", "prosess16_present"),
            ("Process 17", "prosess17_present"),
            ("Process 18", "prosess18_present"),
            ("Process 19", "prosess19_present"),
            ("Process 20", "prosess20_present"),
            ("Process 21", "prosess21_present"),
            ("Process 22", "prosess22_present"),
            ("Process 23", "prosess23_present"),
            ("Process 24", "prosess24_present"),
            ("Process 25", "prosess25_present"),
            ("Process 26", "prosess26_present"),
            ("Process 27", "prosess27_present"),
            ("Process 28", "prosess28_present"),
            ("Process 29", "prosess29_present"),
            ("Process 30", "prosess30_present"),
            ("Process 31", "prosess31_present"),
            ("Process 32", "prosess32_present"),
            ("Process 33", "prosess33_present"),
            ("Process 34", "prosess34_present"),
            ("Process 35", "prosess35_present"),
            ("Process 36", "prosess36_present"),
            ("Process 37", "prosess37_present"),
            ("Process 38", "prosess38_present"),
            ("Process 39", "prosess39_present"),
            ("Process 40", "prosess40_present"),
        ]
        for i, (name, _) in enumerate(self.unit_names):
            self.status_table.setItem(i, 0, QTableWidgetItem(name))
            self.status_table.setItem(i, 1, QTableWidgetItem("⏳ 대기"))
            self.status_table.setItem(i, 2, QTableWidgetItem("0"))
            self.status_table.setItem(i, 3, QTableWidgetItem("-"))
            # DB 좌표 구동 체크박스
            cb = QCheckBox()
            cb.setToolTip(
                "체크 시: src/process{N}_move_db.py 실행 (DB 좌표 기반)\n"
                "해제 시: src/process/process{N}_*.py 실행 (커스텀 파일)")
            cb.stateChanged.connect(
                lambda state, idx=i: self._on_db_mode_toggled(idx, state))
            # 셀 가운데 정렬용 wrapper
            wrap = QWidget()
            hl = QHBoxLayout(wrap)
            hl.setContentsMargins(0, 0, 0, 0); hl.addStretch()
            hl.addWidget(cb); hl.addStretch()
            self.status_table.setCellWidget(i, 4, wrap)
            self._db_mode_checks.append(cb)
            # 수동 실행 ▶ 버튼
            run_btn = QPushButton("▶ 실행")
            run_btn.setFixedHeight(26)
            run_btn.setStyleSheet(
                "background-color: #2ECC71; color: white; font-weight: bold;"
                " padding: 2px 8px;")
            run_btn.setToolTip(
                "수동 실행 — DB좌표구동 체크 상태에 따라\n"
                "  ☑ 체크: src/process{N}_move_db.py 실행\n"
                "  ☐ 해제: src/process/process{N}_*.py 실행")
            run_btn.clicked.connect(
                lambda _, idx=i: self._on_manual_run_clicked(idx))
            self.status_table.setCellWidget(i, 5, run_btn)
        # Firebase 에서 이전 설정 로드
        self._load_db_mode_from_firebase()
        monitor_layout.addWidget(self.status_table)
        scroll_layout.addWidget(monitor_group)

        # 스크립트 폴더 경로 안내 (디버깅 편의)
        src_lbl = QLabel(f"📂 공정 스크립트 경로: <code>{self.ROBOT_SCRIPT_DIR}</code>")
        src_lbl.setStyleSheet("color: #555; font-size: 11px; padding: 2px 6px;")
        monitor_layout.addWidget(src_lbl)

        # 2. 현재 실행 좌표 진행상황 (옛 수동 제어 섹션 대체)
        live_group = QGroupBox("📍 현재 실행 좌표 진행상황 (실시간)")
        live_layout = QGridLayout(live_group)

        # 상단 — 현재 공정 + step/max + 진행률 바
        self.live_task_lbl = QLabel("공정: ⏳ 대기")
        self.live_task_lbl.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: #1F4E79;"
            " background: #EBF5FB; padding: 6px; border: 1px solid #AED6F1;")
        live_layout.addWidget(self.live_task_lbl, 0, 0, 1, 6)

        self.live_step_lbl = QLabel("Step: -/-")
        self.live_step_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #2874A6; padding: 4px;")
        self.live_step_lbl.setAlignment(Qt.AlignCenter)
        live_layout.addWidget(self.live_step_lbl, 0, 6, 1, 6)

        self.live_progress = QProgressBar()
        self.live_progress.setRange(0, 100)
        self.live_progress.setValue(0)
        self.live_progress.setStyleSheet(
            "QProgressBar { height: 18px; }"
            " QProgressBar::chunk { background-color: #27AE60; }")
        live_layout.addWidget(self.live_progress, 1, 0, 1, 12)

        # 중간 — Joint 6축 (live)
        live_layout.addWidget(QLabel("<b>[Joint °]</b>"), 2, 0)
        self.live_joint_lbls = []
        for i, name in enumerate(["J1", "J2", "J3", "J4", "J5", "J6"]):
            cell = QWidget()
            hl = QHBoxLayout(cell)
            hl.setContentsMargins(2, 2, 2, 2)
            tag = QLabel(f"<b>{name}</b>")
            tag.setStyleSheet("color: #5B2C6F; min-width: 24px;")
            val = QLabel("—")
            val.setAlignment(Qt.AlignCenter)
            val.setStyleSheet(
                "font-family: monospace; font-size: 13px; font-weight: bold;"
                " color: #1A5276; background: #FBFCFC; padding: 4px;"
                " border: 1px solid #AED6F1;")
            hl.addWidget(tag); hl.addWidget(val, stretch=1)
            self.live_joint_lbls.append(val)
            live_layout.addWidget(cell, 2, 1 + i*2, 1, 2)

        # 하단 — TCP 6축 (live)
        live_layout.addWidget(QLabel("<b>[TCP mm/°]</b>"), 3, 0)
        self.live_tcp_lbls = []
        for i, name in enumerate(["X", "Y", "Z", "A", "B", "C"]):
            cell = QWidget()
            hl = QHBoxLayout(cell)
            hl.setContentsMargins(2, 2, 2, 2)
            tag = QLabel(f"<b>{name}</b>")
            tag.setStyleSheet("color: #1B4F72; min-width: 14px;")
            val = QLabel("—")
            val.setAlignment(Qt.AlignCenter)
            val.setStyleSheet(
                "font-family: monospace; font-size: 13px; font-weight: bold;"
                " color: #186A3B; background: #FBFCFC; padding: 4px;"
                " border: 1px solid #ABEBC6;")
            hl.addWidget(tag); hl.addWidget(val, stretch=1)
            self.live_tcp_lbls.append(val)
            live_layout.addWidget(cell, 3, 1 + i*2, 1, 2)

        # 그리퍼 상태 — DI / DO
        self.live_gripper_lbl = QLabel("🤏 그리퍼:  DI=[—]  DO=[—]")
        self.live_gripper_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #555; padding: 4px;"
            " background: #F4F7F9; border: 1px solid #D5DBDB;")
        live_layout.addWidget(self.live_gripper_lbl, 4, 0, 1, 12)

        # 시그널 연결 — 기존 popup 과 동일한 시그널 재사용
        self.joint_coord_sig.connect(self._update_live_joint)
        self.tcp_coord_sig.connect(self._update_live_tcp)
        self.gripper_sig.connect(self._update_live_gripper)

        scroll_layout.addWidget(live_group)

        # 2b. 신호값=1 공정의 좌표 스텝 리스트 (실시간) — DB 좌표 구동 모드 검증용
        coords_group = QGroupBox("📜 신호값=1 공정의 좌표 스텝 리스트 (factory_operations)")
        coords_layout = QVBoxLayout(coords_group)
        from PySide6.QtWidgets import QPlainTextEdit
        self.live_coords_view = QPlainTextEdit()
        self.live_coords_view.setReadOnly(True)
        self.live_coords_view.setStyleSheet(
            "font-family: monospace; font-size: 11px;"
            " background: #1B2631; color: #ABEBC6; padding: 6px;"
            " border: 1px solid #16A085;")
        self.live_coords_view.setMinimumHeight(150)
        self.live_coords_view.setPlaceholderText(
            "신호값=1 인 공정이 있으면 여기에 좌표 스텝 리스트가 표시됩니다.\n"
            "(DB 좌표 구동 모드 ☑ 시 실제 movej 가 호출하는 좌표)")
        coords_layout.addWidget(self.live_coords_view)
        scroll_layout.addWidget(coords_group)

        # 주문 이력 — 헤더 + 전체 삭제 버튼
        hist_header = QHBoxLayout()
        hist_header.addWidget(QLabel("📦 주문 이력"))
        hist_header.addStretch()
        self.btn_clear_orders = QPushButton("🗑  주문 이력 전체 삭제")
        self.btn_clear_orders.setStyleSheet(
            "background-color: #C0392B; color: white; font-weight: bold;"
            " padding: 6px 14px;")
        self.btn_clear_orders.clicked.connect(self._clear_all_orders)
        hist_header.addWidget(self.btn_clear_orders)
        scroll_layout.addLayout(hist_header)

        self.list_widget = QListWidget()
        scroll_layout.addWidget(self.list_widget)

        stop_btn = QPushButton("🔴 EMERGENCY STOP")
        stop_btn.setStyleSheet("background-color: #C0392B; color: white; height: 50px; font-weight: bold;")
        stop_btn.clicked.connect(self.emergency_stop)
        scroll_layout.addWidget(stop_btn)

        scroll.setWidget(content_widget)
        main_layout.addWidget(scroll)

        self.data_updated.connect(self.refresh_order_list)
        self.present_updated.connect(self.update_unit_status)
        self.config_updated.connect(self._on_config_change)
        self.order_config_updated.connect(self._on_order_config_change)

    # ── 조그 / 수동 이동 ──────────────────────────────────────────────────────
    def create_jog_btn(self, text, axis, ref, speed_widget):
        sign = 1 if text == '+' else -1
        btn = QPushButton(text)
        btn.setStyleSheet(
            f"background-color: {'#3498DB' if text=='+' else '#E74C3C'};"
            " color: white; font-weight: bold;")
        btn.pressed.connect(
            lambda: self.run_jog(axis, ref, sign * abs(float(speed_widget.text() or 0))))
        btn.released.connect(lambda: self.run_jog(axis, ref, 0))
        return btn

    def run_jog(self, axis, ref, speed):
        try:
            from DSR_ROBOT2 import jog
            jog(axis, ref, float(speed))
        except Exception:
            pass

    def execute_movej(self):
        try:
            from DSR_ROBOT2 import movej
            pos = [float(i.text()) for i in self.j_inputs]
            movej(pos, vel=60, acc=100)
        except Exception as e:
            print(f"MoveJ Error: {e}")

    def execute_movel(self):
        try:
            from DSR_ROBOT2 import movel
            pos = [float(i.text()) for i in self.t_inputs]
            movel(pos, vel=100, acc=200)
        except Exception as e:
            print(f"MoveL Error: {e}")

    # ── 비상 정지 (DSR_ROBOT2.move_stop 없음 → ROS 서비스 사용) ───────────────
    def _send_move_stop(self):
        try:
            from dsr_msgs2.srv import MoveStop
            if self._stop_client is None:
                self._stop_client = self.node.create_client(MoveStop, 'motion/move_stop')
            req = MoveStop.Request()
            req.stop_mode = 0
            self._stop_client.call_async(req)
        except Exception as e:
            print(f"MoveStop 서비스 오류: {e}")
        try:
            from DSR_ROBOT2 import jog
            jog(0, 0, 0)
        except Exception:
            pass

    def emergency_stop(self):
        self._send_move_stop()

    # ── DB 모니터링 (listen 등록을 백그라운드에서 — 메인스레드 freeze 방지) ─
    def start_monitoring(self):
        def history_listener(event):
            try:
                data = self.root_ref.get()
                if data:
                    self.data_updated.emit(data if isinstance(data, dict) else {})
            except Exception:
                pass

        def present_listener(event):
            try:
                data = self.present_ref.get()
                if data:
                    self.present_updated.emit(data)
            except Exception:
                pass

        def config_listener(event):
            try:
                data = self.config_ref.get() or {}
                self.config_updated.emit(data if isinstance(data, dict) else {})
            except Exception:
                pass

        def order_config_listener(event):
            try:
                data = self.order_config_ref.get() or {}
                self.order_config_updated.emit(data if isinstance(data, dict) else {})
            except Exception:
                pass

        def _register():
            try:
                self.root_ref.listen(history_listener)
                self.present_ref.listen(present_listener)
                self.config_ref.listen(config_listener)
                self.order_config_ref.listen(order_config_listener)
            except Exception as e:
                print(f"Firebase listen 등록 실패: {e}")
        threading.Thread(target=_register, daemon=True).start()

    @Slot(dict)
    def _on_config_change(self, cfg):
        for i in range(NUM_PROCESSES):
            key = f"prosess{i+1}"
            v = None
            if isinstance(cfg.get(key), dict):
                v = cfg[key].get("max_step")
            self.max_steps[key] = int(v) if v is not None else None
            self._apply_max_step_cell(i)

    @Slot(dict)
    def _on_order_config_change(self, cfg):
        """order_config/process_names 리스트를 받아 unit_names 와 상태 테이블 공정명을 갱신."""
        names = cfg.get("process_names")
        if not isinstance(names, list):
            return
        for i in range(min(len(names), len(self.unit_names))):
            new_name = str(names[i]).strip()
            if not new_name:
                continue
            _, pres_key = self.unit_names[i]
            self.unit_names[i] = (new_name, pres_key)
            # 상태 테이블의 "공정 명칭" 셀 업데이트
            self.status_table.setItem(i, 0, QTableWidgetItem(new_name))
        # 현재 팝업이 떠있다면 제목도 즉시 반영 + 메인 라이브 패널도 동기
        if self.running_idx >= 0:
            name, _ = self.unit_names[self.running_idx]
            max_v = self.max_steps.get(f"prosess{self.running_idx+1}")
            if self.popup.isVisible():
                self.popup.set_process(name, max_v)
            self._set_live_task(name, max_v)

    # ── 공정 실행 상태 반영 + 팝업 트리거 ─────────────────────────────────────
    @Slot(dict)
    def update_unit_status(self, data):
        # 비상 정지 우선 처리 — 같은 EMG 이벤트가 여러 번 수신돼도 한 번만 처리
        emg_on = str(data.get("process_emg_on", 0)) == "1"
        if emg_on:
            if not getattr(self, "_emg_handled", False):
                self._emg_handled = True
                self.kill_running_process()
                for i in range(len(self.unit_names)):
                    self.status_table.setItem(i, 1, QTableWidgetItem("🛑 비상 정지"))
                    # 비상정지 시 신호값 셀도 0 으로 표시
                    self.status_table.setItem(i, 2, QTableWidgetItem("0"))
                # 🛑 비상정지 — Firebase 의 모든 prosess{N}_present 를 0 으로 리셋
                # (사용자 요구: "비상정지시 신호값은 전부 0으로 리셋")
                try:
                    reset_dict = {db_key: 0 for _, db_key in self.unit_names}
                    self.present_ref.update(reset_dict)
                except Exception as e:
                    print(f"⚠ EMG 신호 리셋 실패: {e}")
                self.executed_processes.clear()
                self.total_progress.setValue(0)
                self.running_idx = -1
                self._set_live_idle()
                self._hide_popup()
                self.status_lbl.setText("🛑 비상정지 — 모든 신호값 0 리셋")
            return
        else:
            # EMG 해제된 상태 — 다음 EMG 이벤트를 다시 처리할 수 있게 플래그 리셋
            self._emg_handled = False

        active_count = 0
        any_running_idx = -1
        active_idx_list = []   # 신호값=1 인 모든 공정 인덱스 — 좌표 패널에 표시
        for i, (name, db_key) in enumerate(self.unit_names):
            # 안전 — 정수로 강제 변환 후 1 인 경우만 활성
            raw = data.get(db_key, 0)
            try:
                val_int = int(raw)
            except Exception:
                val_int = 0
            val = str(val_int)
            self.status_table.setItem(i, 2, QTableWidgetItem(val))
            script_path = self._script_path_for(i)
            if val_int == 1:
                active_count += 1
                any_running_idx = i
                active_idx_list.append(i)
                self.status_table.setItem(i, 1, QTableWidgetItem("✅ 진행중"))
                if script_path and script_path not in self.executed_processes:
                    self.run_process_script(script_path, pres_key=db_key)
                    self.executed_processes.add(script_path)
            else:
                self.status_table.setItem(i, 1, QTableWidgetItem("⏳ 대기"))
                if script_path and script_path in self.executed_processes:
                    self.executed_processes.remove(script_path)
        self.total_progress.setValue(active_count)

        # 신호값=1 공정의 좌표 스텝 리스트 표시 — DB 좌표 구동 모드 검증용
        self._update_live_coords_for_active(active_idx_list)

        # 팝업 상태 전이
        if any_running_idx >= 0:
            if any_running_idx != self.running_idx:
                self.running_idx = any_running_idx
                name, _ = self.unit_names[any_running_idx]
                max_v = self.max_steps.get(f"prosess{any_running_idx+1}")
                self.popup.set_process(name, max_v)
                self._set_live_task(name, max_v)
                self._show_popup()
            # 스크립트가 보고한 현재 스텝 반영
            sp = data.get('step_progress')
            if isinstance(sp, dict):
                sp_key = sp.get('key')
                if sp_key == f"prosess{any_running_idx+1}":
                    idx   = sp.get('idx')
                    total = sp.get('total')
                    if isinstance(idx, int) and isinstance(total, int):
                        self.popup.set_step(idx, total)
                        self._set_live_step(idx, total)
        else:
            # 모든 _present 가 0 — 공정 간 전환 순간이거나 전체 완료
            # 자동 진행 중(process_start_on==1)이면 팝업을 숨기지 않고 유지 → 좌표 폴링 계속 동작
            auto_running = str(data.get("process_start_on", 0)) == "1"
            if self.running_idx != -1 and not auto_running:
                self.running_idx = -1
                self.popup.set_idle()
                self._set_live_idle()
                self._hide_popup()
            # auto_running 이면: 팝업 계속 보이고, 다음 _present=1 이벤트에서 타이틀만 바뀜

    def _script_path_for(self, i):
        """공정 i (0~24) 에 대해 실행할 스크립트의 전체 경로를 반환.

        모드 분기:
         • use_db_mode[i] == True  → src/process{N}_move_db.py (DB 좌표 구동)
         • use_db_mode[i] == False → src/process/process{N}_*.py (커스텀 파일, 기본)

        해당 모드 파일이 없으면 다른 모드 fallback. 둘 다 없으면 None.
        """
        n = i + 1
        custom_pattern = os.path.join(INTERNAL_SRC_PROC, f"process{n}_*.py")
        db_path = os.path.join(INTERNAL_SRC, f"process{n}_move_db.py")

        if 0 <= i < len(self.use_db_mode) and self.use_db_mode[i]:
            # DB 모드 우선
            if os.path.exists(db_path):
                return db_path
            # fallback — 커스텀
            matches = sorted(glob.glob(custom_pattern))
            if matches:
                return matches[0]
        else:
            # 기본 — 커스텀 우선
            matches = sorted(glob.glob(custom_pattern))
            if matches:
                return matches[0]
            # fallback — DB 템플릿
            if os.path.exists(db_path):
                return db_path
        return None

    # ── DB 모드 토글 핸들러 + Firebase 저장 ─────────────────────────────
    def _on_db_mode_toggled(self, idx, state):
        """체크박스 변경 → 로컬 상태 + Firebase 저장."""
        try:
            self.use_db_mode[idx] = bool(state)
        except Exception:
            return
        if self._db_mode_ref is not None:
            try:
                p_key = f"prosess{idx + 1}"
                self._db_mode_ref.child(p_key).set(bool(state))
            except Exception as e:
                print(f"⚠ DB 모드 저장 실패 (#{idx+1}): {e}")
        # 사용자 피드백 — 어느 스크립트가 사용될지 표시
        path = self._script_path_for(idx)
        path_str = os.path.basename(path) if path else "<없음>"
        try:
            self.status_lbl.setText(
                f"⚙ 공정 {idx+1} {'DB좌표' if state else '커스텀'} 모드 → {path_str}")
        except Exception:
            pass

    def _load_db_mode_from_firebase(self):
        """Firebase 의 use_db_mode 를 읽어 체크박스에 반영."""
        if self._db_mode_ref is None:
            return
        try:
            data = self._db_mode_ref.get() or {}
        except Exception:
            return
        if not isinstance(data, dict):
            return
        for i in range(len(self.use_db_mode)):
            p_key = f"prosess{i + 1}"
            v = bool(data.get(p_key, False))
            self.use_db_mode[i] = v
            try:
                # signal 차단 — load 시 _on_db_mode_toggled 가 다시 호출되지 않게
                self._db_mode_checks[i].blockSignals(True)
                self._db_mode_checks[i].setChecked(v)
                self._db_mode_checks[i].blockSignals(False)
            except Exception:
                pass

    def run_process_script(self, script_path, pres_key=None):
        """공정 스크립트를 별도 프로세스 그룹으로 실행 — script_path 는 전체 경로.
        pres_key 가 주어지면 스크립트 종료 시 해당 _present 를 0 으로 자동 리셋한다
        (커스텀 process/*.py 파일이 자체적으로 _present 리셋을 안 하는 경우 대비)."""
        if script_path and os.path.exists(script_path):
            print(f"▶️ 실행: {script_path}  (pres_key={pres_key})")
            full_command = (
                f"source /opt/ros/humble/setup.bash && "
                f"source ~/cobot_ws/install/setup.bash && "
                f"python3 '{script_path}'"
            )
            proc = subprocess.Popen(
                ["bash", "-c", full_command],
                preexec_fn=os.setsid,
            )
            self.running_process = proc

            # 종료 감지 스레드 — subprocess 종료 후 _present 가 아직 1 이면 0 으로 리셋
            def _watch_completion(p, pk):
                p.wait()   # 블로킹 — 프로세스 종료까지 대기
                if not pk:
                    return
                # 종료 후에도 DB 의 _present 가 여전히 1 이면 Manage_controll 이 다음 공정으로
                # 못 넘어가므로 여기서 안전하게 리셋 (이미 0 이면 중복 쓰기뿐 무해)
                try:
                    current = self.present_ref.child(pk).get()
                    if current is None or int(current) != 0:
                        self.present_ref.update({pk: 0})
                        print(f"✅ 스크립트 종료 감지 → {pk}=0 리셋")
                except Exception as e:
                    print(f"present 리셋 오류: {e}")
            threading.Thread(
                target=_watch_completion,
                args=(proc, pres_key),
                daemon=True,
            ).start()
        else:
            print(f"⚠️ 스크립트 없음: {script_path}")
            # 스크립트가 없으면 Manage_controll 이 멈추지 않도록 즉시 리셋
            if pres_key:
                self.present_ref.update({pres_key: 0})

    def kill_running_process(self):
        if self.running_process and self.running_process.poll() is None:
            try:
                os.killpg(os.getpgid(self.running_process.pid), signal.SIGTERM)
                print("🛑 실행 중인 공정 프로세스 강제 종료")
            except Exception as e:
                print(f"프로세스 종료 오류: {e}")
        self.running_process = None
        self._send_move_stop()
        print("🛑 로봇 동작 정지 명령 전송")

    # ── 팝업 표시/갱신 ────────────────────────────────────────────────────────
    def _show_popup(self):
        if not self.popup.isVisible():
            self.popup.show()
        self.popup.raise_()

    def _hide_popup(self):
        if self.popup.isVisible():
            self.popup.hide()

    def _coord_poll_loop(self):
        """팝업이 떠있는 동안 주기적으로 좌표/그리퍼를 갱신.
        관절 → Firebase robot_live_data .listen() 푸시 수신
        TCP / 그리퍼 DI → DSR_ROBOT2 폴링
        DO → Firebase manager_3dview/gripper_cmd (process 스크립트/Manager_3dview 가 기록)
              우선, 없으면 DSR_ROBOT2 폴링."""
        live_ref = db.reference('robot_live_data')
        try:
            grip_cmd_ref = db.reference('manager_3dview/gripper_cmd')
        except Exception:
            grip_cmd_ref = None

        # 관절 좌표 — Firebase listener (푸시) — isVisible 무관, 매 변경마다 신호 발사
        def _joint_cb(event):
            try:
                data = live_ref.get() or {}
                if isinstance(data, dict) and 'j1' in data:
                    j = [float(data.get(f'j{i+1}', 0) or 0) for i in range(6)]
                    self.joint_coord_sig.emit(j)
            except Exception:
                pass
        # 등록 자체도 첫 연결 시 블로킹 가능 → 별도 스레드에서 수행
        def _register_joint_listener():
            try:
                live_ref.listen(_joint_cb)
            except Exception as e:
                print(f"robot_live_data listen 등록 실패: {e}")
        threading.Thread(target=_register_joint_listener, daemon=True).start()

        # DSR2 오류 추적 — 최초 1회만 출력 (스팸 방지)
        err_tcp_shown = False
        err_di_shown  = False
        err_do_shown  = False

        # ★ DSR_ROBOT2 호출 직렬화 락 — Manage_jog 가 DR_init 에 attach 한 동일 인스턴스.
        #   여러 스레드(Manage_jog 의 sync loop, jog dispatcher, 그리퍼 DI 검증, 여기 poll loop)
        #   가 동시에 spin_until_future_complete 를 돌리면 "generator already executing"
        #   으로 service call 이 실패한다. 같은 락을 공유해서 직렬화한다.
        _dsr_lock = getattr(DR_init, '_dsr_call_lock', None)
        if _dsr_lock is None:
            _dsr_lock = threading.Lock()
            setattr(DR_init, '_dsr_call_lock', _dsr_lock)

        while not self._coord_stop:
            time.sleep(0.3)
            # ↓ popup.isVisible() 체크 제거 — 숨김 타이밍에 freeze 되는 이슈 방지

            # 1) TCP — DSR2 직접 호출 (공유 락으로 직렬화)
            #    가상 모드에선 emulator 가 flange 좌표를 반환하므로
            #    RG2 길이를 더해 TCP(그리퍼 끝) 좌표로 변환해 표시.
            try:
                from DSR_ROBOT2 import get_current_posx
                with _dsr_lock:
                    res = get_current_posx()
                if res:
                    x = res[0] if isinstance(res, tuple) else res
                    if x:
                        try:
                            import sys, os as _os
                            _p = '/home/han3/cobot_ws/src/cobot1/cobot1/manage/src/process'
                            if _p not in sys.path:
                                sys.path.insert(0, _p)
                            from _tcp_setup import flange_pose_to_tcp_pose as _f2t
                            x = _f2t(list(x))
                        except Exception:
                            pass
                        self.tcp_coord_sig.emit(list(x))
            except Exception as e:
                if not err_tcp_shown:
                    print(f"⚠️ TCP 좌표 읽기 오류 (최초 1회): {e}")
                    err_tcp_shown = True

            # 2) 그리퍼 상태 — OnRobot RG2 Modbus 로 직접 너비 조회 후 close/open 추정
            #    (디지털 I/O 비연결 환경 — modbus_griper_test.py 의 RG 패턴 사용)
            di_close = di_open = 0
            try:
                import gripper_modbus as gm
                w = gm.get_width_mm()
                if w is not None:
                    if w < 5.0:        # 거의 닫힘
                        di_close, di_open = 1, 0
                    elif w >= 55.0:    # 절반 이상 → open 으로 간주
                        di_close, di_open = 0, 1
            except Exception as e:
                if not err_di_shown:
                    print(f"⚠️ 그리퍼 너비 조회 오류 (최초 1회): {e}")
                    err_di_shown = True

            # 3) 그리퍼 DO (명령값)
            #    1순위: Firebase manager_3dview/gripper_cmd
            #      - process 스크립트의 gripper_open/close 가 매번 기록
            #      - Manager_3dview 의 수동 버튼도 기록
            #      가상 모드에선 DSR2 의 get_digital_output 이 0 만 돌려주므로
            #      이 채널이 사실상 유일한 신뢰 가능 출처임.
            #    2순위: DSR2 get_digital_output (실재 모드 fallback) — 공유 락
            do_close = do_open = 0
            fb_state = None
            try:
                if grip_cmd_ref is not None:
                    d = grip_cmd_ref.get() or {}
                    if isinstance(d, dict):
                        fb_state = str(d.get('state', '')).lower() or None
            except Exception:
                pass

            if fb_state == 'close':
                do_close, do_open = 1, 0
            elif fb_state == 'open':
                do_close, do_open = 0, 1
            elif fb_state == 'stop':
                do_close, do_open = 0, 0
            # else: Firebase 채널이 비어있으면 do_close/do_open 0/0 그대로 둠
            #        (디지털 I/O 비연결 — DSR2 get_digital_output fallback 제거)

            try:
                self.gripper_sig.emit(di_close, di_open, do_close, do_open)
            except Exception:
                pass

    # ── 주문 이력 ─────────────────────────────────────────────────────────────
    @Slot(dict)
    def refresh_order_list(self, orders):
        self.list_widget.clear()
        for oid in sorted(orders.keys(), reverse=True):
            self.list_widget.addItem(f"Order ID: {oid}")

    def _clear_all_orders(self):
        """주문 이력 전체 삭제 — factory_operations 의 ORDER_* 키와 orders/ 경로 모두 제거.
        공정 좌표(prosessN)는 보존."""
        from PySide6.QtWidgets import QMessageBox
        ans = QMessageBox.question(
            self, "주문 이력 전체 삭제",
            "주문 이력을 모두 삭제할까요?\n\n"
            "• factory_operations 의 ORDER_* 키 (공정 좌표는 보존)\n"
            "• orders/ 경로 전체 (Manage_order 주문 기록)",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return

        def _run():
            deleted = 0
            # 1) factory_operations 에서 ORDER_* 키만 삭제 (prosessN 는 건드리지 않음)
            try:
                data = self.root_ref.get() or {}
                if isinstance(data, dict):
                    for key in list(data.keys()):
                        if str(key).startswith("ORDER_"):
                            try:
                                self.root_ref.child(key).delete()
                                deleted += 1
                            except Exception as e:
                                print(f"삭제 오류 ({key}): {e}")
            except Exception as e:
                print(f"factory_operations 조회 오류: {e}")
            # 2) orders/ 경로 전체 삭제 (Manage_order 주문 레코드)
            try:
                db.reference('orders').delete()
            except Exception as e:
                print(f"orders/ 삭제 오류: {e}")
            print(f"✅ 주문 이력 삭제 완료 — factory_operations 에서 {deleted}건 + orders/ 전체")
        threading.Thread(target=_run, daemon=True).start()

        # 즉시 UI 도 비움 (listener 이 곧 갱신하지만 체감 반응 빠르게)
        self.list_widget.clear()


if __name__ == "__main__":
    rclpy.init()

    # Firebase 초기화 — 관절 Subscriber 가 쓸 수 있게 먼저 준비
    JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
    DB_URL   = ('https://bingsu-robot-8ee64-default-rtdb'
                '.asia-southeast1.firebasedatabase.app')
    if not firebase_admin._apps:
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY),
            {'databaseURL': DB_URL})

    # DSR 명령 전용 노드
    node = rclpy.create_node("manager_act_node", namespace=ROBOT_ID)
    DR_init.__dsr__node  = node
    DR_init.__dsr__id    = ROBOT_ID
    DR_init.__dsr__model = ROBOT_MODEL

    # joint_states → Firebase robot_live_data 송신 (팝업의 관절 좌표 표시용)
    live_ref = db.reference('robot_live_data')
    joint_node = _JointStateSubscriber(live_ref)
    executor = MultiThreadedExecutor()
    executor.add_node(joint_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    app    = QApplication(sys.argv)
    window = IntegratedRobotUI(node)
    window.show()
    try:
        sys.exit(app.exec())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
