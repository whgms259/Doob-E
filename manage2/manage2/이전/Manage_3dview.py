"""Manager_3dview.py — 두산 M0609 RViz 3D 뷰어 런처 UI

두산 `dsr_bringup2_rviz.launch.py` 를 QProcess 로 실행하고 파라미터를 UI 로 제어한다.
실제 3D 렌더링은 RViz 창에서 이루어지며, 이 UI 는:
 - 런치 파라미터 설정 (mode, host, port, model, color, gripper, namespace)
 - 시작/중지 버튼
 - 실시간 로그 출력
 - 현재 관절 상태 표시 (Firebase robot_live_data)
를 제공한다.

ℹ️ 사용 명령어 예시:
   ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py \\
       mode:=virtual host:=127.0.0.1 port:=12345 model:=m0609

🤏 그리퍼(OnRobot RG2) 부착:
 - m0609 모델은 이미 패치 완료 — UI 에서 gripper=rg2 선택 시 RG2 본체(박스)+
   손가락 2개가 tool flange 에 부착된 상태로 RViz 에 표시됩니다.
 - 수정된 파일:
     • dsr_bringup2/launch/dsr_bringup2_rviz.launch.py (gripper arg 전달)
     • dsr_description2/xacro/m0609.urdf.xacro (RG2 링크 추가, `gr == 'rg2'` 블록)
 - 다른 모델(m1013, a0509 등)에서 RG2 를 쓰려면 해당 *.urdf.xacro 에도
   동일한 RG2 블록을 복붙해야 함.
 - 정식 OnRobot RG2 메시(STL/DAE)를 확보하면 m0609.urdf.xacro 의
   <box> 지오메트리를 <mesh> 로 교체만 하면 됨.
"""

import os
import re
import sys
import math
import signal
import shutil
import subprocess
import threading
import time
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QLabel, QPushButton, QLineEdit, QComboBox, QGroupBox, QPlainTextEdit,
    QMessageBox, QSplitter, QCheckBox, QColorDialog, QDoubleSpinBox,
)
from PySide6.QtGui  import QColor
from PySide6.QtCore import Qt, QProcess, Signal, Slot, QTimer

# ROS2 (그리퍼 DO 제어 + 마커 퍼블리시)
try:
    import rclpy
    from rclpy.node import Node as _RclpyNode
    from visualization_msgs.msg import Marker
    from sensor_msgs.msg import JointState
    import DR_init
    _ROS_AVAILABLE = True
except Exception as _e:
    _ROS_AVAILABLE = False
    print(f"⚠️ rclpy/DR_init 로드 실패 (그리퍼 제어 비활성): {_e}")

# ── 공통 상수 (관절 좌표 표시용 Firebase) ─────────────────────────────────────
JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
DB_URL   = ('https://bingsu-robot-8ee64-default-rtdb'
            '.asia-southeast1.firebasedatabase.app')

# 그리퍼 TCP/Tool 등록 모듈 경로 — UI 에서 값 수정 시 이 파일도 함께 갱신
TCP_SETUP_PATH = os.path.expanduser(
    '~/cobot_ws/src/cobot1/cobot1/manage/src/process/_tcp_setup.py')


def _load_tcp_defaults():
    """_tcp_setup.py 의 RG2_* 상수를 동적 로드. 실패 시 하드코딩 fallback."""
    try:
        import importlib.util
        spec = importlib.util.spec_from_file_location('_tcp_setup_loader', TCP_SETUP_PATH)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return {
            'tool_name': mod.RG2_TOOL_NAME,
            'tcp_name':  mod.RG2_TCP_NAME,
            'weight':    float(mod.RG2_WEIGHT),
            'cog':       [float(x) for x in mod.RG2_COG],
            'inertia':   [float(x) for x in mod.RG2_INERTIA],
            'tcp_pos':   [float(x) for x in mod.RG2_TCP_POS],
        }
    except Exception:
        return {
            'tool_name': 'rg2_tool', 'tcp_name': 'rg2_tcp',
            'weight':    0.78,
            'cog':       [0.0, 0.0, 68.0],
            'inertia':   [0.0009, 0.0009, 0.0006, 0.0, 0.0, 0.0],
            'tcp_pos':   [0.0, 0.0, 216.0, 0.0, 0.0, 0.0],
        }


# 사용 가능한 두산 모델 (dsr_description2/xacro/*.urdf.xacro 에 있음)
MODELS = [
    "m0609", "m0617", "m1013", "m1509",
    "a0509", "a0912",
    "h2017", "h2515",
    "e0509",
    "p3020",
]
COLORS   = ["white", "blue"]
MODES    = ["virtual", "real"]
# 그리퍼 — 현재 dsr_description2 엔 'robotiq' 만 자산 포함.
# 'rg2' 는 사용자가 URDF/메시 추가해야 동작.
GRIPPERS = ["none", "robotiq", "rg2"]


class Manager3DViewWindow(QMainWindow):
    joint_sig           = Signal(list)   # Firebase → 메인스레드 관절 표시
    log_sig             = Signal(str)    # 워커 스레드 → 메인스레드 로그 (thread-safe)
    launch_requested    = Signal()       # 정리 완료 → _do_launch 실행 트리거
    grip_state_signal   = Signal(int, int)  # 워커 → 메인 (do_close, do_open)

    def __init__(self):
        super().__init__()
        self.setWindowTitle("🎬 두산 M0609 · RViz 3D 뷰어 런처")
        self.resize(1060, 900)
        self.setStyleSheet(
            "QMainWindow { background-color: #F4F7F9; }"
            " * { font-family: 'Malgun Gothic'; }")

        self._proc = None           # 메인 launch QProcess
        self._rviz_proc = None      # 별도 rviz2 프로세스 (커스텀 config 적용)
        # 기본 배경 — 하늘색 (Sky Blue)
        self._bg_color = "135;206;235"
        self._custom_rviz_cfg = None
        # DSR_ROBOT2 호출 직렬화 락
        #   rclpy.spin_until_future_complete 는 같은 노드에서 동시에 돌리면
        #   "generator already executing" 으로 실패하므로 모든 DSR 호출을 직렬화.
        self._dsr_lock = threading.Lock()
        self._init_ui()

        # Firebase 초기화 (관절 표시용 — 선택적)
        try:
            if not firebase_admin._apps:
                firebase_admin.initialize_app(
                    credentials.Certificate(JSON_KEY),
                    {'databaseURL': DB_URL})
            self._live_ref = db.reference('robot_live_data')
            # 프로세스 스크립트가 gripper_open/close 시 기록하는 동기 채널
            self._grip_cmd_ref = db.reference('manager_3dview/gripper_cmd')
            self._last_grip_cmd_ts = ''
        except Exception as e:
            self._live_ref = None
            self._grip_cmd_ref = None
            self._append_log(f"⚠️ Firebase 초기화 실패 — 관절 표시 비활성: {e}")

        # 관절 상태 주기 폴링 (Firebase robot_live_data)
        self.joint_sig.connect(self._apply_joint)
        self.log_sig.connect(self._append_log)            # 쓰레드→메인 로그
        self.launch_requested.connect(self._do_launch)    # 정리 완료 → launch
        self.grip_state_signal.connect(self._on_grip_state)
        threading.Thread(target=self._poll_joint_loop, daemon=True).start()
        # 프로세스 스크립트의 gripper_open/close 호출을 폴링해서 RViz 애니메이션
        threading.Thread(target=self._poll_grip_cmd_loop, daemon=True).start()

        # 기본 배경(하늘색) 을 default.rviz 에 자동 적용 — 이미 적용돼 있으면 no-op
        try:
            r0, g0, b0 = [int(x) for x in self._bg_color.split(";")]
            self._apply_bg_to_default_rviz(r0, g0, b0)
        except Exception:
            pass

        # ROS2 노드 — 그리퍼 DO 제어 + 마커 퍼블리시 (rclpy 가용 시만)
        self._ros_node = None
        self._marker_pub = None
        self._joint_state_pub = None
        self._dsr2 = None              # DSR_ROBOT2 모듈 핸들 (eager import)
        self._last_grip_state = None   # (do_close, do_open) 이전 상태
        self._grip_finger_pos = 0.0    # 0=열림, 0.022=닫힘 (양쪽 동일 스칼라)
        if _ROS_AVAILABLE:
            try:
                if not rclpy.ok():
                    rclpy.init()
                self._ros_node = _RclpyNode(
                    'manage_3dview_node', namespace='dsr01')
                # ⚠️ 이름 맹글링 주의: 클래스 메소드 안에서
                #    `DR_init.__dsr__node = ...` 라고 쓰면 Python 이
                #    `_Manager3DViewWindow__dsr__node` 로 이름을 바꿔 저장한다.
                #    DSR_ROBOT2 는 맹글링 안 된 `DR_init.__dsr__node` 를 읽으므로
                #    None 이 되어 `create_client` 시 NoneType 오류 발생.
                #    → setattr() 로 문자열 전달해 맹글링 우회.
                setattr(DR_init, '__dsr__node',  self._ros_node)
                setattr(DR_init, '__dsr__id',    'dsr01')
                setattr(DR_init, '__dsr__model', 'm0609')
                self._marker_pub = self._ros_node.create_publisher(
                    Marker, '/visualization_marker', 1)
                # RG2 finger prismatic joint 위치 퍼블리시용 (URDF 애니메이션)
                #   robot_state_publisher 가 'dsr01/joint_states' 를 구독하므로
                #   같은 namespace 의 상대 토픽 'joint_states' 로 퍼블리시.
                self._joint_state_pub = self._ros_node.create_publisher(
                    JointState, 'joint_states', 10)
                # 10Hz 로 finger joint state 재게시 — joint_state_broadcaster 가
                # 주기 publish 해도 finger 위치가 유지되도록.
                self._grip_finger_pos = 0.0   # 0 = 열림, 0.022 = 닫힘 (양쪽 동일 스칼라)
                threading.Thread(
                    target=self._finger_state_loop, daemon=True).start()
                # DSR_ROBOT2 를 즉시 import 하고 g_node 를 명시적으로 지정
                # (DR_init 이 먼저 셋업된 상태에서 import 되어야 내부 create_client
                #  들이 유효한 노드로 생성됨)
                try:
                    import DSR_ROBOT2 as _dsr2
                    _dsr2.g_node = self._ros_node
                    self._dsr2 = _dsr2
                except Exception as e2:
                    self._append_log(f"⚠️ DSR_ROBOT2 로드 실패: {e2}")
                # 주의: executor.spin 을 돌리지 '않는다'.
                #   DSR_ROBOT2 함수들이 내부적으로 `spin_until_future_complete(g_node)`
                #   를 호출하므로, 같은 노드를 외부 executor 로도 돌리면 deadlock 발생.
                self._append_log("✅ ROS 노드 준비됨 — 그리퍼 제어 & 마커 표시 가능")
                # ※ 그리퍼 상태 폴링 스레드는 비활성화.
                #   - virtual 모드에서 get_digital_output 서비스가 무기한 hang 되어
                #     DSR 락을 점유 → 버튼 클릭이 전부 튕기는 문제 발생.
                #   - 대신 버튼 클릭 시 _update_grip_state_label / _publish_gripper_marker
                #     를 즉시 호출하는 방식으로 상태 표시 유지.
            except Exception as e:
                self._append_log(f"⚠️ ROS 노드 초기화 실패: {e}")

    # ── UI ────────────────────────────────────────────────────────────────────
    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)

        # 1. 파라미터 그룹
        param_grp = QGroupBox("📋 Launch 파라미터")
        pg = QGridLayout(param_grp)
        pg.addWidget(QLabel("<b>mode</b>"), 0, 0)
        self.cb_mode = QComboBox(); self.cb_mode.addItems(MODES)
        pg.addWidget(self.cb_mode, 0, 1)

        pg.addWidget(QLabel("<b>host</b>"), 0, 2)
        self.le_host = QLineEdit("127.0.0.1"); self.le_host.setFixedWidth(140)
        pg.addWidget(self.le_host, 0, 3)

        pg.addWidget(QLabel("<b>port</b>"), 0, 4)
        self.le_port = QLineEdit("12345"); self.le_port.setFixedWidth(80)
        pg.addWidget(self.le_port, 0, 5)

        pg.addWidget(QLabel("<b>model</b>"), 1, 0)
        self.cb_model = QComboBox(); self.cb_model.addItems(MODELS)
        self.cb_model.setCurrentText("m0609")
        pg.addWidget(self.cb_model, 1, 1)

        pg.addWidget(QLabel("<b>color</b>"), 1, 2)
        self.cb_color = QComboBox(); self.cb_color.addItems(COLORS)
        pg.addWidget(self.cb_color, 1, 3)

        pg.addWidget(QLabel("<b>gripper</b>"), 1, 4)
        self.cb_gripper = QComboBox(); self.cb_gripper.addItems(GRIPPERS)
        self.cb_gripper.setCurrentText("rg2")   # 기본값
        self.cb_gripper.setToolTip(
            "• none    — 그리퍼 없음\n"
            "• rg2     — OnRobot RG2 (m0609.urdf.xacro 에 패치 완료)\n"
            "• robotiq — Mujoco 전용 2f85 (RViz 에선 미표시)\n"
            "다른 모델(m1013 등)에서 rg2 선택 시 해당 모델 xacro 에도\n"
            "RG2 블록을 동일하게 추가해야 함.")
        pg.addWidget(self.cb_gripper, 1, 5)

        pg.addWidget(QLabel("<b>namespace</b>"), 2, 0)
        self.le_ns = QLineEdit("dsr01"); self.le_ns.setFixedWidth(140)
        pg.addWidget(self.le_ns, 2, 1)

        self.chk_gui_label = QLabel("<i>gui=false 로 실행 (RViz 별도 창)</i>")
        self.chk_gui_label.setStyleSheet("color: #666; font-size: 11px;")
        pg.addWidget(self.chk_gui_label, 2, 2, 1, 4)

        root.addWidget(param_grp)

        # 2. 조립된 명령어 미리보기 + 실행 제어
        cmd_grp = QGroupBox("🖥 실행 명령 / 제어")
        cg = QVBoxLayout(cmd_grp)

        self.cmd_preview = QLineEdit()
        self.cmd_preview.setReadOnly(True)
        self.cmd_preview.setStyleSheet(
            "font-family: monospace; font-size: 12px;"
            " background: #FBFCFC; color: #1B4F72; padding: 6px;"
            " border: 1px solid #AED6F1;")
        cg.addWidget(self.cmd_preview)

        btn_row = QHBoxLayout()
        self.btn_start = QPushButton("▶ 시작 (RViz 실행)")
        self.btn_start.setFixedHeight(42)
        self.btn_start.setStyleSheet(
            "background-color: #27AE60; color: white; font-weight: bold;"
            " font-size: 14px; padding: 6px 16px;")
        self.btn_start.clicked.connect(self._start_launch)

        self.btn_stop = QPushButton("⏹ 중지")
        self.btn_stop.setFixedHeight(42)
        self.btn_stop.setStyleSheet(
            "background-color: #C0392B; color: white; font-weight: bold;"
            " font-size: 14px; padding: 6px 16px;")
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self._stop_launch)

        # 이전 세션 잔존 프로세스/컨테이너 정리
        self.btn_cleanup = QPushButton("🧹 이전 프로세스 정리")
        self.btn_cleanup.setFixedHeight(42)
        self.btn_cleanup.setStyleSheet(
            "background-color: #7D6608; color: white; font-weight: bold;"
            " font-size: 13px; padding: 6px 16px;")
        self.btn_cleanup.setToolTip(
            "dsr01_emulator Docker 컨테이너, ros2_control_node, rviz2 등을 강제 정리\n"
            "(\"INITIAL STATE CALL FAILURE\" / \"missing state interfaces\" 오류 해결)")
        self.btn_cleanup.clicked.connect(self._cleanup_previous)

        self.btn_rviz_only = QPushButton("👁 RViz2 만 띄우기")
        self.btn_rviz_only.setFixedHeight(42)
        self.btn_rviz_only.setStyleSheet(
            "background-color: #2874A6; color: white; font-weight: bold;"
            " font-size: 13px; padding: 6px 16px;")
        self.btn_rviz_only.setToolTip(
            "이미 다른 터미널에서 dsr_bringup2 가 실행 중일 때, "
            "RViz2 창만 추가로 띄우고 싶을 때 사용")
        self.btn_rviz_only.clicked.connect(self._launch_rviz_only)

        btn_row.addWidget(self.btn_start)
        btn_row.addWidget(self.btn_stop)
        btn_row.addWidget(self.btn_cleanup)
        btn_row.addStretch()
        btn_row.addWidget(self.btn_rviz_only)
        cg.addLayout(btn_row)

        # 자동 정리 옵션 — 기본 ON
        self.chk_auto_cleanup = QCheckBox(
            "▶ 시작 전에 자동으로 이전 프로세스 정리 (권장)")
        self.chk_auto_cleanup.setChecked(True)
        self.chk_auto_cleanup.setStyleSheet("color: #555; font-size: 12px;")
        cg.addWidget(self.chk_auto_cleanup)

        self.status_lbl = QLabel("⏳ 상태: 대기")
        self.status_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #666; padding: 4px;")
        cg.addWidget(self.status_lbl)

        root.addWidget(cmd_grp)

        # 2b. 배경색 + 그리퍼 수동 제어
        extra_grp = QGroupBox("🎨 표시 / 🤏 그리퍼 수동 제어")
        eg = QGridLayout(extra_grp)

        # 배경색 선택
        eg.addWidget(QLabel("RViz 배경색:"), 0, 0)
        self.btn_bg = QPushButton("🎨 색 선택")
        self.btn_bg.setFixedHeight(32)
        self.btn_bg.clicked.connect(self._pick_bg_color)
        eg.addWidget(self.btn_bg, 0, 1)
        self.bg_preview = QLabel("  ")
        self.bg_preview.setFixedSize(28, 28)
        self._update_bg_preview()
        eg.addWidget(self.bg_preview, 0, 2)
        r0, g0, b0 = [int(x) for x in self._bg_color.split(";")]
        self.bg_value_lbl = QLabel(f"{self._bg_color}  (RGB {r0},{g0},{b0} · 하늘색 기본)")
        self.bg_value_lbl.setStyleSheet("color: #555; font-size: 11px;")
        eg.addWidget(self.bg_value_lbl, 0, 3, 1, 3)

        # 그리퍼 수동 버튼 — 실행 중일 때만 활성
        eg.addWidget(QLabel("그리퍼:"), 1, 0)
        self.btn_grip_open = QPushButton("🟢 열기 (DO2)")
        self.btn_grip_open.setFixedHeight(36)
        self.btn_grip_open.setStyleSheet(
            "background-color: #27AE60; color: white; font-weight: bold;")
        self.btn_grip_open.clicked.connect(self._gripper_open)
        eg.addWidget(self.btn_grip_open, 1, 1)

        self.btn_grip_close = QPushButton("🔴 닫기 (DO1)")
        self.btn_grip_close.setFixedHeight(36)
        self.btn_grip_close.setStyleSheet(
            "background-color: #C0392B; color: white; font-weight: bold;")
        self.btn_grip_close.clicked.connect(self._gripper_close)
        eg.addWidget(self.btn_grip_close, 1, 2)

        self.btn_grip_stop = QPushButton("⚪ 정지 (DO1·DO2 OFF)")
        self.btn_grip_stop.setFixedHeight(36)
        self.btn_grip_stop.setStyleSheet(
            "background-color: #7F8C8D; color: white; font-weight: bold;")
        self.btn_grip_stop.clicked.connect(self._gripper_stop)
        eg.addWidget(self.btn_grip_stop, 1, 3)

        self.grip_state_lbl = QLabel("상태: ⚪ OFF")
        self.grip_state_lbl.setStyleSheet(
            "font-size: 12px; font-weight: bold; color: #555;")
        eg.addWidget(self.grip_state_lbl, 1, 4, 1, 2)

        root.addWidget(extra_grp)

        # 2c. TCP / Tool 설정 (RG2)
        tcp_grp = QGroupBox("🛠 TCP / Tool 설정 (RG2) — 가상/실재 좌표 일치용")
        tg = QGridLayout(tcp_grp)
        defaults = _load_tcp_defaults()

        def _spin(val, lo=-9999.0, hi=9999.0, step=0.1, dec=4, w=88):
            sb = QDoubleSpinBox()
            sb.setRange(lo, hi); sb.setSingleStep(step); sb.setDecimals(dec)
            sb.setValue(float(val)); sb.setFixedWidth(w)
            return sb

        # 이름
        tg.addWidget(QLabel("<b>Tool 이름</b>"), 0, 0)
        self.le_tool_name = QLineEdit(defaults['tool_name']); self.le_tool_name.setFixedWidth(110)
        tg.addWidget(self.le_tool_name, 0, 1)
        tg.addWidget(QLabel("<b>TCP 이름</b>"), 0, 2)
        self.le_tcp_name = QLineEdit(defaults['tcp_name']); self.le_tcp_name.setFixedWidth(110)
        tg.addWidget(self.le_tcp_name, 0, 3)

        # 무게
        tg.addWidget(QLabel("<b>무게</b> (kg)"), 0, 4)
        self.sb_weight = _spin(defaults['weight'], 0.0, 50.0, 0.01, 3)
        tg.addWidget(self.sb_weight, 0, 5)

        # CoG
        tg.addWidget(QLabel("<b>CoG</b> (mm)"), 1, 0)
        self.sb_cog = []
        for i, axis in enumerate(['X','Y','Z']):
            tg.addWidget(QLabel(axis), 1, 1 + i*2)
            sb = _spin(defaults['cog'][i], -500.0, 500.0, 1.0, 2)
            self.sb_cog.append(sb)
            tg.addWidget(sb, 1, 2 + i*2)

        # 관성 — 6값을 두 줄에 (Ixx,Iyy,Izz / Ixy,Ixz,Iyz)
        tg.addWidget(QLabel("<b>관성</b> (kg·m²)"), 2, 0)
        self.sb_inertia = []
        labels1 = ['Ixx', 'Iyy', 'Izz']
        for i, lab in enumerate(labels1):
            tg.addWidget(QLabel(lab), 2, 1 + i*2)
            sb = _spin(defaults['inertia'][i], 0.0, 10.0, 0.0001, 6, 96)
            self.sb_inertia.append(sb)
            tg.addWidget(sb, 2, 2 + i*2)
        tg.addWidget(QLabel(""), 3, 0)
        labels2 = ['Ixy', 'Ixz', 'Iyz']
        for i, lab in enumerate(labels2):
            tg.addWidget(QLabel(lab), 3, 1 + i*2)
            sb = _spin(defaults['inertia'][3+i], -10.0, 10.0, 0.0001, 6, 96)
            self.sb_inertia.append(sb)
            tg.addWidget(sb, 3, 2 + i*2)

        # TCP 위치 — [X,Y,Z,A,B,C] 두 줄로 (XYZ / ABC)
        tg.addWidget(QLabel("<b>TCP</b> (mm,°)"), 4, 0)
        self.sb_tcp_pos = []
        labels3 = ['X', 'Y', 'Z', 'A', 'B', 'C']
        for i, lab in enumerate(labels3):
            row = 4 if i < 3 else 5
            col_lab = 1 + (i if i < 3 else i-3) * 2
            tg.addWidget(QLabel(lab), row, col_lab)
            sb = _spin(defaults['tcp_pos'][i], -500.0, 500.0, 0.1, 3)
            self.sb_tcp_pos.append(sb)
            tg.addWidget(sb, row, col_lab + 1)

        # 버튼 — 적용 / 읽기 / 기본값
        btn_lay = QHBoxLayout()
        self.btn_tcp_read = QPushButton("🔄 현재값 읽기")
        self.btn_tcp_read.setToolTip("DSR2 get_tcp/get_tool 호출 — launch 실행 중일 때만")
        self.btn_tcp_read.clicked.connect(self._tcp_read_current)
        self.btn_tcp_reset = QPushButton("↺ 기본값 (RG2 표준)")
        self.btn_tcp_reset.setToolTip("OnRobot RG2 datasheet 표준값으로 복원")
        self.btn_tcp_reset.clicked.connect(self._tcp_reset_defaults)
        self.btn_tcp_apply = QPushButton("✅ 적용 + 저장")
        self.btn_tcp_apply.setStyleSheet(
            "background-color: #16A085; color: white; font-weight: bold; padding: 6px 14px;")
        self.btn_tcp_apply.setToolTip(
            "1) DSR2 add_tool/add_tcp/set_tool/set_tcp 호출 (즉시 반영)\n"
            "2) _tcp_setup.py 의 RG2_* 상수도 동기화 (다음 process 실행 시도 동일)")
        self.btn_tcp_apply.clicked.connect(self._tcp_apply)
        btn_lay.addWidget(self.btn_tcp_read)
        btn_lay.addWidget(self.btn_tcp_reset)
        btn_lay.addStretch()
        btn_lay.addWidget(self.btn_tcp_apply)
        tg.addLayout(btn_lay, 6, 0, 1, 7)

        root.addWidget(tcp_grp)

        # 3. 분할 — 왼쪽: 관절 상태 / 오른쪽: 로그
        splitter = QSplitter(Qt.Horizontal)

        # 3a. 관절 상태 (robot_live_data)
        joint_grp = QGroupBox("📍 현재 관절 좌표 (Firebase robot_live_data)")
        jl = QGridLayout(joint_grp)
        self.joint_lbls = []
        for i in range(6):
            jl.addWidget(QLabel(f"<b>J{i+1}</b>"), i, 0, Qt.AlignRight)
            lbl = QLabel("—")
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setFixedWidth(110)
            lbl.setStyleSheet(
                "font-family: monospace; font-size: 14px; font-weight: bold;"
                " background: #EBF5FB; color: #1A5276; padding: 6px;"
                " border: 1px solid #AED6F1;")
            jl.addWidget(lbl, i, 1)
            self.joint_lbls.append(lbl)
        self.joint_ts_lbl = QLabel("업데이트: —")
        self.joint_ts_lbl.setStyleSheet("color: #666; font-size: 11px;")
        jl.addWidget(self.joint_ts_lbl, 6, 0, 1, 2, Qt.AlignCenter)
        splitter.addWidget(joint_grp)

        # 3b. 로그 패널
        log_grp = QGroupBox("📜 Launch 로그")
        ll = QVBoxLayout(log_grp)
        self.log_view = QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setStyleSheet(
            "background: #1E1E1E; color: #DCDCDC;"
            " font-family: monospace; font-size: 11px;")
        ll.addWidget(self.log_view)
        log_btns = QHBoxLayout()
        btn_clear = QPushButton("🧹 로그 지우기")
        btn_clear.clicked.connect(lambda: self.log_view.clear())
        log_btns.addStretch()
        log_btns.addWidget(btn_clear)
        ll.addLayout(log_btns)
        splitter.addWidget(log_grp)
        splitter.setSizes([350, 650])
        root.addWidget(splitter, stretch=1)

        # 파라미터 변경 시 명령 미리보기 갱신
        for w in (self.cb_mode, self.cb_model, self.cb_color, self.cb_gripper):
            w.currentTextChanged.connect(self._refresh_cmd_preview)
        for w in (self.le_host, self.le_port, self.le_ns):
            w.textChanged.connect(self._refresh_cmd_preview)
        self._refresh_cmd_preview()

    # ── 명령어 빌드 ───────────────────────────────────────────────────────────
    def _build_launch_args(self):
        gui_flag = "gui:=true"
        args = [
            f"mode:={self.cb_mode.currentText()}",
            f"host:={self.le_host.text().strip()}",
            f"port:={self.le_port.text().strip()}",
            f"model:={self.cb_model.currentText()}",
            f"color:={self.cb_color.currentText()}",
            f"name:={self.le_ns.text().strip() or 'dsr01'}",
            gui_flag,
        ]
        gr = self.cb_gripper.currentText()
        if gr and gr != "none":
            args.append(f"gripper:={gr}")
        return args

    def _refresh_cmd_preview(self):
        args = self._build_launch_args()
        cmd = "ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py " + " ".join(args)
        self.cmd_preview.setText(cmd)

    # ── QProcess 실행/중지 ────────────────────────────────────────────────────
    def _cleanup_previous(self, on_done=None):
        """이전 세션 dsr01_emulator / ros2_control_node / rviz2 등 정리.
        항상 백그라운드 스레드에서 실행. on_done 콜백은 완료 후 메인스레드에서 호출."""
        self._append_log("🧹 이전 프로세스 정리 시작...")
        print("[manage_3dview] cleanup start")   # 터미널 fallback
        cmds = [
            "docker kill dsr01_emulator",
            "docker rm -f dsr01_emulator",
            "pkill -f 'ros2_control_node'",
            "pkill -f 'robot_state_publisher'",
            "pkill -f 'run_drcf.sh'",
            "pkill -f 'dsr_bringup2'",
            "pkill -f 'dsr01_emulator'",
            "pkill -f 'rviz2'",
        ]

        def _run_cleanup():
            total = len(cmds)
            for i, c in enumerate(cmds, 1):
                msg_in = f"   ▶ ({i}/{total}) {c}"
                print(msg_in)   # 터미널
                self.log_sig.emit(msg_in)   # thread-safe Signal
                try:
                    p = subprocess.Popen(
                        ["bash", "-c", c], start_new_session=True,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL)
                    try:
                        rc = p.wait(timeout=3)
                        msg_out = (f"      → rc={rc} " +
                                   ("✓ OK" if rc == 0 else "(대상 없음/실패)"))
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                        except Exception:
                            pass
                        msg_out = "      → ⏱ timeout 3s"
                except Exception as e:
                    msg_out = f"      → ❌ {e}"
                print(msg_out)
                self.log_sig.emit(msg_out)
            time.sleep(0.3)
            self.log_sig.emit("✅ 정리 완료 — 이제 시작해도 안전")
            print("[manage_3dview] cleanup done")
            if on_done is not None:
                # 메인스레드에서 실행 — Signal 통해 디스패치
                self.launch_requested.emit()

        threading.Thread(target=_run_cleanup, daemon=True).start()

    def _start_launch(self):
        if self._proc is not None and self._proc.state() != QProcess.NotRunning:
            self._append_log("⚠️ 이미 실행 중입니다.")
            return

        # RG2 는 현재 m0609.urdf.xacro 에만 패치됨 — 다른 모델은 경고
        if self.cb_gripper.currentText() == "rg2" \
                and self.cb_model.currentText() != "m0609":
            ans = QMessageBox.question(
                self, "RG2 모델 확인",
                f"현재 RG2 URDF 블록은 m0609.urdf.xacro 에만 패치돼 있습니다.\n"
                f"선택된 모델 '{self.cb_model.currentText()}' 에는 RG2 분기가 없어\n"
                "RViz 에 그리퍼가 표시되지 않을 수 있습니다.\n\n"
                "그래도 실행할까요?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            if ans != QMessageBox.Yes:
                return

        # 시작 버튼 즉시 비활성화 (중복 클릭 방지)
        self.btn_start.setEnabled(False)
        self.status_lbl.setText("🧹 정리 중... (완료 후 자동 실행)")
        self.status_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #7D6608; padding: 4px;")

        # 자동 정리 ON → cleanup 스레드 → launch_requested signal → _do_launch
        if self.chk_auto_cleanup.isChecked():
            self._cleanup_previous(on_done=True)   # on_done=True 면 완료 후 launch_requested emit
        else:
            self._do_launch()

    def _do_launch(self):
        """정리 완료 후 실제 launch 실행 (메인 스레드에서 호출됨)."""
        if self._proc is not None and self._proc.state() != QProcess.NotRunning:
            return

        launch_args = self._build_launch_args()
        bash_cmd = (
            "source /opt/ros/humble/setup.bash && "
            "source ~/cobot_ws/install/setup.bash && "
            "ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py "
            + " ".join(launch_args)
        )
        self._proc = QProcess(self)
        self._proc.setProcessChannelMode(QProcess.MergedChannels)
        self._proc.readyReadStandardOutput.connect(self._on_stdout)
        self._proc.finished.connect(self._on_finished)
        self._proc.errorOccurred.connect(self._on_error)
        self._proc.start("bash", ["-c", bash_cmd])

        self._append_log(f"▶ 실행: {bash_cmd}")
        self.status_lbl.setText("🚀 상태: 실행 중")
        self.status_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #27AE60; padding: 4px;")
        self.btn_start.setEnabled(False)
        self.btn_stop.setEnabled(True)

    def _launch_rviz_only(self):
        """RViz2 만 별도 프로세스로 띄우기 (dsr_bringup2 는 이미 실행 중인 경우)."""
        extra = ""
        bash_cmd = (
            "source /opt/ros/humble/setup.bash && "
            "source ~/cobot_ws/install/setup.bash && "
            f"rviz2{extra}"
        )
        try:
            # fire-and-forget — 이 UI 가 관리하지 않음
            import subprocess
            subprocess.Popen(["bash", "-c", bash_cmd], start_new_session=True)
            self._append_log("👁 RViz2 를 별도 창으로 실행했습니다.")
        except Exception as e:
            self._append_log(f"❌ RViz2 실행 실패: {e}")

    def _stop_launch(self):
        if self._proc is None:
            return
        if self._proc.state() == QProcess.NotRunning:
            return
        # terminate → 2초 후 kill
        self._append_log("⏹ 종료 신호 전송 (SIGTERM)...")
        self._proc.terminate()
        QTimer.singleShot(2000, self._force_kill_if_alive)

    def _force_kill_if_alive(self):
        if self._proc and self._proc.state() != QProcess.NotRunning:
            self._append_log("⚠️ 2초 내 종료 안됨 → SIGKILL")
            self._proc.kill()

    def _on_finished(self, code, status):
        self._append_log(f"✅ 프로세스 종료 (rc={code})")
        self.status_lbl.setText("⏳ 상태: 대기")
        self.status_lbl.setStyleSheet(
            "font-size: 13px; font-weight: bold; color: #666; padding: 4px;")
        self.btn_start.setEnabled(True)
        self.btn_stop.setEnabled(False)

    def _on_error(self, err):
        self._append_log(f"❌ 프로세스 오류: {err}")

    def _on_stdout(self):
        if self._proc is None:
            return
        data = bytes(self._proc.readAllStandardOutput()).decode(
            "utf-8", errors="replace")
        for line in data.rstrip("\n").split("\n"):
            if line:
                self._append_log(line)

    def _append_log(self, text):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log_view.appendPlainText(f"[{ts}] {text}")

    # ── 관절 좌표 폴링 (Firebase) ─────────────────────────────────────────────
    def _poll_joint_loop(self):
        import time
        while True:
            time.sleep(0.5)
            if self._live_ref is None:
                continue
            try:
                d = self._live_ref.get() or {}
                if isinstance(d, dict) and 'j1' in d:
                    js = [float(d.get(f'j{i+1}', 0) or 0) for i in range(6)]
                    ts = str(d.get('timestamp', ''))
                    self.joint_sig.emit([*js, ts])
            except Exception:
                pass

    def _poll_grip_cmd_loop(self):
        """Firebase 'manager_3dview/gripper_cmd' 를 폴링해서
        프로세스 스크립트가 보낸 그리퍼 명령을 RViz 애니메이션으로 반영."""
        while True:
            time.sleep(0.3)
            ref = getattr(self, '_grip_cmd_ref', None)
            if ref is None:
                continue
            try:
                d = ref.get() or {}
                if not isinstance(d, dict):
                    continue
                ts = str(d.get('ts', ''))
                if not ts or ts == self._last_grip_cmd_ts:
                    continue
                self._last_grip_cmd_ts = ts
                state = str(d.get('state', '')).lower()
                # 메인스레드에서 처리 — grip_state_signal 재사용
                if state == 'close':
                    self._grip_finger_pos = 0.022
                    self.grip_state_signal.emit(1, 0)
                elif state == 'open':
                    self._grip_finger_pos = 0.0
                    self.grip_state_signal.emit(0, 1)
                else:  # 'stop' / unknown
                    self._grip_finger_pos = 0.0
                    self.grip_state_signal.emit(0, 0)
            except Exception:
                pass

    @Slot(list)
    def _apply_joint(self, payload):
        # payload = [j1..j6, timestamp]
        for i in range(6):
            try:
                self.joint_lbls[i].setText(f"{float(payload[i]):+7.2f}°")
            except Exception:
                pass
        ts = payload[6] if len(payload) > 6 else ""
        self.joint_ts_lbl.setText(f"업데이트: {ts}")

    # ── 배경색 — default.rviz 직접 수정 (launch 가 자체 RViz 띄우므로) ──────
    def _pick_bg_color(self):
        col = QColorDialog.getColor(
            QColor(48, 48, 48), self, "RViz 배경색 선택")
        if not col.isValid():
            return
        r, g, b = col.red(), col.green(), col.blue()
        self._bg_color = f"{r};{g};{b}"
        self.bg_value_lbl.setText(f"{self._bg_color}  (RGB {r},{g},{b})")
        self._update_bg_preview()
        self._apply_bg_to_default_rviz(r, g, b)

    def _update_bg_preview(self):
        r, g, b = [int(x) for x in self._bg_color.split(";")]
        self.bg_preview.setStyleSheet(
            f"background-color: rgb({r},{g},{b}); border: 1px solid #888;")

    def _apply_bg_to_default_rviz(self, r, g, b):
        """default.rviz 의 'Background Color' 라인을 직접 덮어쓴다.
        launch 파일이 항상 자체 RViz 를 default.rviz 로 띄우므로
        같은 파일을 수정해야 다음 시작부터 새 배경색이 적용됨."""
        candidates = [
            os.path.expanduser(
                "~/cobot_ws/install/dsr_description2/share/dsr_description2/rviz/default.rviz"),
            "/home/han3/cobot_ws/src/doosan-robot2/dsr_description2/rviz/default.rviz",
            "/opt/ros/humble/share/dsr_description2/rviz/default.rviz",
        ]
        target = None
        for c in candidates:
            if os.path.exists(c):
                target = c
                break
        if target is None:
            self._append_log("⚠️ default.rviz 를 찾지 못함 — 배경색 적용 실패")
            return
        try:
            # 심볼릭 링크면 실제 경로로
            real = os.path.realpath(target)
            with open(real, 'r') as f:
                content = f.read()
            # default.rviz 형식: "Background Color: 48; 48; 48" (공백 포함)
            new_content, n = re.subn(
                r'(Background Color:\s*)\d+\s*;\s*\d+\s*;\s*\d+',
                f'\\g<1>{r}; {g}; {b}', content)
            if n == 0:
                self._append_log("⚠️ Background Color 라인을 찾지 못함")
                return
            with open(real, 'w') as f:
                f.write(new_content)
            self._append_log(
                f"🎨 RViz 배경색 적용 → RGB({r},{g},{b}) "
                f"· 다음 ▶ 시작 부터 RViz 에 반영됨\n"
                f"   대상 파일: {real}")
        except Exception as e:
            self._append_log(f"❌ 배경색 적용 실패: {e}")

    # ── 그리퍼 수동 제어 (OnRobot RG2 Modbus TCP) ─────────────────────────────
    def _gripper_set(self, do_close, do_open):
        """do_close=1 → 닫힘, do_open=1 → 열림, 둘 다 0 → 현재 위치 유지.

        디지털 I/O 가 연결되지 않은 환경 — modbus_griper_test.py 의 RG 클래스
        패턴을 사용해 Modbus TCP 로 직접 그리퍼 제어 (gripper_modbus 모듈).
        DSR_ROBOT2 / launch 프로세스 의존 없이 직접 그리퍼와 통신한다."""
        try:
            import gripper_modbus as gm
        except Exception as e:
            self._append_log(f"❌ gripper_modbus import 실패: {e}")
            return

        try:
            if do_close:
                gm.gripper_close()
            elif do_open:
                gm.gripper_open()
            else:
                gm.gripper_stop()
            self._append_log(f"🤏 그리퍼 명령 송신 (Modbus): close={do_close} open={do_open}")
            # 상태 라벨 즉시 갱신
            self._update_grip_state_label(do_close, do_open)
            # RG2 finger 애니메이션 타겟 갱신 (10Hz 스레드가 반영)
            self._grip_finger_pos = 0.022 if do_close else 0.0
            self._publish_finger_joint_state()
            self._publish_gripper_marker(do_close, do_open)
            # Manage_act 의 DO 패널도 동기화 — 같은 Firebase 채널에 기록
            try:
                if self._grip_cmd_ref is not None:
                    if do_close:
                        st = 'close'
                    elif do_open:
                        st = 'open'
                    else:
                        st = 'stop'
                    self._grip_cmd_ref.set({
                        'state': st,
                        'ts': datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f'),
                        'src': 'manager_3dview_manual',
                    })
            except Exception:
                pass
        except Exception as e:
            self._append_log(f"❌ 그리퍼 명령 실패: {e}")

    def _gripper_close(self):
        self._gripper_set(do_close=1, do_open=0)

    def _gripper_open(self):
        self._gripper_set(do_close=0, do_open=1)

    def _gripper_stop(self):
        self._gripper_set(do_close=0, do_open=0)

    def _update_grip_state_label(self, do_close, do_open):
        if do_close:
            self.grip_state_lbl.setText("상태: 🔴 닫힘 명령 (DO1 ON)")
            self.grip_state_lbl.setStyleSheet(
                "font-size: 12px; font-weight: bold; color: #C0392B;")
        elif do_open:
            self.grip_state_lbl.setText("상태: 🟢 열림 명령 (DO2 ON)")
            self.grip_state_lbl.setStyleSheet(
                "font-size: 12px; font-weight: bold; color: #27AE60;")
        else:
            self.grip_state_lbl.setText("상태: ⚪ OFF")
            self.grip_state_lbl.setStyleSheet(
                "font-size: 12px; font-weight: bold; color: #555;")

    # ── RViz 마커 — 그리퍼 동작 중 색 변경 (빨강=닫힘, 녹색=열림) ─────────────
    def _publish_gripper_marker(self, do_close, do_open):
        if self._marker_pub is None:
            return
        try:
            now = self._ros_node.get_clock().now().to_msg()
            frame = 'dsr01/rg2_base_link'

            # 1) RG2 본체 오버레이 (기존)
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = now
            m.ns = 'gripper_state'
            m.id = 0
            m.type = Marker.CUBE
            if do_close or do_open:
                m.action = Marker.ADD
                if do_close:
                    m.color.r, m.color.g, m.color.b = 1.0, 0.15, 0.15
                else:
                    m.color.r, m.color.g, m.color.b = 0.15, 1.0, 0.15
                m.color.a = 0.55
            else:
                m.action = Marker.DELETE
            m.pose.position.x = 0.0
            m.pose.position.y = 0.0
            m.pose.position.z = 0.11
            m.pose.orientation.w = 1.0
            m.scale.x = 0.10
            m.scale.y = 0.08
            m.scale.z = 0.20
            m.lifetime.sec = 3
            self._marker_pub.publish(m)

            # 2) 양쪽 손가락 오버레이 — prismatic joint 위치에 맞춰 함께 이동
            #    URDF 와 동일한 박스(0.018×0.012×0.06), finger_origin_z=0.161
            #    visual offset z=0.018 → marker center z = 0.161 + 0.018 = 0.179
            fp = self._grip_finger_pos   # 0=열림, 0.022=닫힘
            # 왼쪽: URDF origin Y=+0.026, joint 방향 -Y → 현재 Y = 0.026 - fp
            # 오른쪽: URDF origin Y=-0.026, joint 방향 +Y → 현재 Y = -0.026 + fp
            finger_positions = [
                ( 1,  0.026 - fp),
                ( 2, -0.026 + fp),
            ]
            for mid, y in finger_positions:
                fm = Marker()
                fm.header.frame_id = frame
                fm.header.stamp = now
                fm.ns = 'gripper_state'
                fm.id = mid
                fm.type = Marker.CUBE
                if do_close or do_open:
                    fm.action = Marker.ADD
                    if do_close:
                        fm.color.r, fm.color.g, fm.color.b = 1.0, 0.15, 0.15
                    else:
                        fm.color.r, fm.color.g, fm.color.b = 0.15, 1.0, 0.15
                    fm.color.a = 0.9
                else:
                    fm.action = Marker.DELETE
                fm.pose.position.x = 0.0
                fm.pose.position.y = float(y)
                fm.pose.position.z = 0.179
                fm.pose.orientation.w = 1.0
                # URDF 손가락보다 살짝 큼직하게 — 기존 회색 박스를 덮음
                fm.scale.x = 0.020
                fm.scale.y = 0.014
                fm.scale.z = 0.062
                fm.lifetime.sec = 0   # persistent
                self._marker_pub.publish(fm)
        except Exception as e:
            print(f"마커 퍼블리시 오류: {e}")

    # ── TCP / Tool 설정 핸들러 ───────────────────────────────────────────────
    def _ui_collect_tcp(self):
        """UI 위젯값 → dict (검증 포함)."""
        return {
            'tool_name': self.le_tool_name.text().strip() or 'rg2_tool',
            'tcp_name':  self.le_tcp_name.text().strip()  or 'rg2_tcp',
            'weight':    float(self.sb_weight.value()),
            'cog':       [float(s.value()) for s in self.sb_cog],
            'inertia':   [float(s.value()) for s in self.sb_inertia],
            'tcp_pos':   [float(s.value()) for s in self.sb_tcp_pos],
        }

    def _tcp_apply_to_widgets(self, d):
        """dict → UI 위젯에 반영."""
        self.le_tool_name.setText(d['tool_name'])
        self.le_tcp_name.setText(d['tcp_name'])
        self.sb_weight.setValue(float(d['weight']))
        for i, s in enumerate(self.sb_cog):     s.setValue(float(d['cog'][i]))
        for i, s in enumerate(self.sb_inertia): s.setValue(float(d['inertia'][i]))
        for i, s in enumerate(self.sb_tcp_pos): s.setValue(float(d['tcp_pos'][i]))

    def _tcp_reset_defaults(self):
        """OnRobot RG2 표준값으로 복원 (파일 기본값 무시)."""
        std = {
            'tool_name': 'rg2_tool', 'tcp_name': 'rg2_tcp',
            'weight':    0.78,
            'cog':       [0.0, 0.0, 68.0],
            'inertia':   [0.0009, 0.0009, 0.0006, 0.0, 0.0, 0.0],
            'tcp_pos':   [0.0, 0.0, 216.0, 0.0, 0.0, 0.0],
        }
        self._tcp_apply_to_widgets(std)
        self._append_log("↺ TCP/Tool 위젯을 RG2 표준값으로 복원 (적용 안 됨 — 적용 버튼 눌러야 반영)")

    def _tcp_read_current(self):
        """DSR2 get_tcp/get_tool 호출해 현재 등록값을 위젯에 표시."""
        if self._dsr2 is None:
            self._append_log("❌ DSR_ROBOT2 미로드 — 현재값 읽기 불가")
            return
        if self._proc is None or self._proc.state() != QProcess.Running:
            QMessageBox.warning(self, "실행 전",
                "▶ 시작 으로 dsr_bringup2 를 먼저 실행해야 현재값을 읽을 수 있습니다.")
            return
        if not self._dsr_lock.acquire(blocking=False):
            self._append_log("⏳ DSR 호출 진행 중 — 잠시 후 다시 시도")
            return
        try:
            self._dsr2.g_node = self._ros_node
            tcp_res  = self._dsr2.get_tcp()
            tool_res = self._dsr2.get_tool()
            self._append_log(f"📥 현재 TCP={tcp_res}  TOOL={tool_res}")
            # API 반환 형식: (name, [x,y,z,a,b,c]) / (name, weight, [cog], [inertia])
            new = self._ui_collect_tcp()  # 시작값 — 못 읽은 항목은 그대로 유지
            try:
                if tcp_res and isinstance(tcp_res, (list, tuple)) and len(tcp_res) >= 2:
                    new['tcp_name'] = str(tcp_res[0])
                    new['tcp_pos']  = [float(x) for x in tcp_res[1]][:6]
            except Exception:
                pass
            try:
                if tool_res and isinstance(tool_res, (list, tuple)) and len(tool_res) >= 4:
                    new['tool_name'] = str(tool_res[0])
                    new['weight']    = float(tool_res[1])
                    new['cog']       = [float(x) for x in tool_res[2]][:3]
                    new['inertia']   = [float(x) for x in tool_res[3]][:6]
            except Exception:
                pass
            self._tcp_apply_to_widgets(new)
        except Exception as e:
            self._append_log(f"❌ 현재값 읽기 실패: {e}")
        finally:
            self._dsr_lock.release()

    def _tcp_apply(self):
        """1) DSR2 add_tool/add_tcp/set_tool/set_tcp 호출 (즉시 적용)
           2) _tcp_setup.py 의 RG2_* 상수도 갱신 (process 스크립트 동기화)"""
        d = self._ui_collect_tcp()
        # 1) DSR2 적용 — launch 가 떠 있어야 의미
        if self._dsr2 is None:
            self._append_log("⚠️ DSR_ROBOT2 미로드 — 파일 갱신만 수행")
        elif self._proc is None or self._proc.state() != QProcess.Running:
            self._append_log("⚠️ launch 미실행 — DSR2 적용 스킵, 파일 갱신만 수행")
        else:
            if not self._dsr_lock.acquire(blocking=False):
                self._append_log("⏳ DSR 호출 진행 중 — 잠시 후 다시 시도")
                return
            try:
                self._dsr2.g_node = self._ros_node
                try:
                    self._dsr2.add_tool(d['tool_name'], d['weight'], d['cog'], d['inertia'])
                except Exception as e:
                    self._append_log(f"   add_tool: {e} (이미 존재하면 무시 가능)")
                try:
                    self._dsr2.add_tcp(d['tcp_name'], d['tcp_pos'])
                except Exception as e:
                    self._append_log(f"   add_tcp:  {e} (이미 존재하면 무시 가능)")
                try:
                    self._dsr2.set_tool(d['tool_name'])
                    self._dsr2.set_tcp(d['tcp_name'])
                    self._append_log(
                        f"✅ DSR2 적용 — TOOL={d['tool_name']} (w={d['weight']}kg) "
                        f"TCP={d['tcp_name']} pos={d['tcp_pos']}")
                except Exception as e:
                    self._append_log(f"❌ set_tool/set_tcp 실패: {e}")
            finally:
                self._dsr_lock.release()
        # 2) _tcp_setup.py 갱신
        try:
            self._write_tcp_setup_file(d)
            self._append_log(f"💾 _tcp_setup.py 갱신 완료 — {TCP_SETUP_PATH}")
        except Exception as e:
            self._append_log(f"❌ _tcp_setup.py 갱신 실패: {e}")

    def _write_tcp_setup_file(self, d):
        """_tcp_setup.py 의 RG2_* 상수 5개를 정규식으로 덮어쓴다."""
        with open(TCP_SETUP_PATH, 'r') as f:
            src = f.read()
        # 헬퍼 — 각 상수 라인 치환
        def _sub_str(name, value, text):
            return re.sub(
                rf"^({name}\s*=\s*)['\"][^'\"]*['\"]",
                lambda m: f"{m.group(1)}'{value}'", text, count=1, flags=re.MULTILINE)
        def _sub_num(name, value, text):
            return re.sub(
                rf"^({name}\s*=\s*)[\d.eE+\-]+",
                lambda m: f"{m.group(1)}{value!r}", text, count=1, flags=re.MULTILINE)
        def _sub_list(name, value, text):
            arr = '[' + ', '.join(f'{v!r}' for v in value) + ']'
            return re.sub(
                rf"^({name}\s*=\s*)\[[^\]]*\]",
                lambda m: f"{m.group(1)}{arr}", text, count=1, flags=re.MULTILINE)
        src = _sub_str('RG2_TOOL_NAME', d['tool_name'], src)
        src = _sub_str('RG2_TCP_NAME',  d['tcp_name'],  src)
        src = _sub_num('RG2_WEIGHT',    d['weight'],    src)
        src = _sub_list('RG2_COG',      d['cog'],       src)
        src = _sub_list('RG2_INERTIA',  d['inertia'],   src)
        src = _sub_list('RG2_TCP_POS',  d['tcp_pos'],   src)
        with open(TCP_SETUP_PATH, 'w') as f:
            f.write(src)

    # ── RG2 finger prismatic joint 상태 퍼블리시 ────────────────────────────
    def _publish_finger_joint_state(self):
        """현재 self._grip_finger_pos 를 기반으로 finger joint_state 1회 퍼블리시."""
        if self._joint_state_pub is None:
            return
        try:
            js = JointState()
            js.header.stamp = self._ros_node.get_clock().now().to_msg()
            js.name = ['rg2_finger_left_joint', 'rg2_finger_right_joint']
            # 왼쪽 joint axis=+Y, limit [-0.022, 0] → 닫힘 = -0.022
            # 오른쪽 joint axis=+Y, limit [0, +0.022] → 닫힘 = +0.022
            left  = -self._grip_finger_pos
            right =  self._grip_finger_pos
            js.position = [float(left), float(right)]
            self._joint_state_pub.publish(js)
        except Exception as e:
            print(f"finger joint_state 퍼블리시 오류: {e}")

    def _finger_state_loop(self):
        """10Hz 로 finger joint_state 재게시 — arm joint_state_broadcaster 에
        밀리지 않고 URDF finger 위치가 유지되도록."""
        while True:
            time.sleep(0.1)
            if self._joint_state_pub is None:
                continue
            # launch 가 실행 중일 때만 퍼블리시 (robot_state_publisher 가 있어야 의미)
            if self._proc is None or self._proc.state() != QProcess.Running:
                continue
            self._publish_finger_joint_state()

    def _poll_gripper_loop(self):
        """주기적으로 DSR2 에서 DO 상태를 읽어 상태 라벨 + 마커 갱신.
        launch 실행 중일 때만 DSR 호출."""
        while True:
            time.sleep(0.5)
            if not (_ROS_AVAILABLE and self._ros_node is not None):
                continue
            if self._dsr2 is None:
                continue
            if self._proc is None or self._proc.state() != QProcess.Running:
                continue
            # 버튼 클릭(_gripper_set)과 충돌 방지 — 실패 시 다음 주기까지 대기
            if not self._dsr_lock.acquire(blocking=False):
                continue
            try:
                self._dsr2.g_node = self._ros_node
                do_close = int(self._dsr2.get_digital_output(1) or 0)
                do_open  = int(self._dsr2.get_digital_output(2) or 0)
                cur = (do_close, do_open)
                if cur != self._last_grip_state:
                    self._last_grip_state = cur
                    self.grip_state_signal.emit(do_close, do_open)
            except Exception:
                pass
            finally:
                self._dsr_lock.release()

    @Slot(int, int)
    def _on_grip_state(self, do_close, do_open):
        """워커 스레드 → 메인 UI 업데이트."""
        self._update_grip_state_label(do_close, do_open)
        self._publish_finger_joint_state()
        self._publish_gripper_marker(do_close, do_open)

    # ── 창 종료 시 subprocess 정리 ───────────────────────────────────────────
    def closeEvent(self, event):
        if self._proc and self._proc.state() != QProcess.NotRunning:
            self._append_log("🔚 UI 종료 — launch 프로세스도 함께 종료")
            self._proc.terminate()
            self._proc.waitForFinished(2000)
            if self._proc.state() != QProcess.NotRunning:
                self._proc.kill()
        # 커스텀 RViz2 도 정리
        if self._rviz_proc and self._rviz_proc.poll() is None:
            try:
                import signal
                os.killpg(os.getpgid(self._rviz_proc.pid), signal.SIGTERM)
            except Exception:
                pass
        # ROS 노드 종료
        if _ROS_AVAILABLE and self._ros_node is not None:
            try:
                self._ros_node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception:
                pass
        event.accept()


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    app = QApplication(sys.argv)
    w = Manager3DViewWindow()
    w.show()
    sys.exit(app.exec())
