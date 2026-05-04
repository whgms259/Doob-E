import os
import sys
import threading
import time
from firebase_admin import credentials, db, initialize_app, _apps
from datetime import datetime
from PySide6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QPushButton,
                             QLabel, QGroupBox, QGridLayout, QMessageBox, QHBoxLayout,
                             QLineEdit, QTextEdit, QSpinBox, QScrollArea)
from PySide6.QtCore import Qt, QTimer, Signal, Slot

# 조이스틱 — 선택적
try:
    from inputs import get_gamepad
    JOYSTICK_AVAILABLE = True
except Exception:
    JOYSTICK_AVAILABLE = False


class RobotTeachingUI(QWidget):
    # 조이스틱 워커 → 메인 UI
    proc_idx_signal  = Signal(int)   # 공정 인덱스 변경
    step_idx_signal  = Signal(int)   # 스텝 변경
    set_clicked_sig  = Signal()      # BTN_TL → btn_set 클릭
    save_clicked_sig = Signal()      # BTN_TR → 현재 공정 save
    grip_state_sig   = Signal(str)   # gripper_cmd 변화 (open/close/stop)
    joint_pos_signal = Signal(list)  # get_current_posj() 결과 → j1~j6 라이브 표시

    def __init__(self):
        super().__init__()
        self.is_auto_mode = False

        # [환경 설정]
        self.JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
        self.DB_URL = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

        # 조이스틱이 가리키는 "현재 공정" 인덱스 (0~24)
        self.current_proc_idx = 0
        self._last_grip_ts = ''     # gripper_cmd 변화 감지

        self.init_firebase()
        self.init_ui()

        # 시그널 연결
        self.proc_idx_signal.connect(self._apply_proc_idx)
        self.step_idx_signal.connect(self._apply_step_idx)
        self.set_clicked_sig.connect(self._on_btn_set_clicked)
        self.save_clicked_sig.connect(self._on_btn_save_clicked)
        self.grip_state_sig.connect(self._apply_grip_state)
        self.joint_pos_signal.connect(self._apply_joint_pos_sync)
        self.current_joint_pos = None
        self._jog_lock = threading.Lock()

        # 실시간 데이터 업데이트 (500ms)
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_robot_live_data)
        self.timer.start(500)

        # 그리퍼 상태 폴링 — Firebase manager_3dview/gripper_cmd 0.5초마다
        self.grip_timer = QTimer()
        self.grip_timer.timeout.connect(self._poll_grip_cmd)
        self.grip_timer.start(500)

        # 공정 이름 동기 — Manage_controll 의 \"공정 이름 저장\" 버튼이
        # order_config/process_names 를 갱신하면 저장 버튼 라벨도 따라가야 함.
        self.proc_name_timer = QTimer()
        self.proc_name_timer.timeout.connect(self.apply_process_names_from_db)
        self.proc_name_timer.start(3000)   # 3 초 주기

        # 프로그램 시작 시 기존 티칭 데이터 불러오기
        self.refresh_all_last_steps()
        self.load_all_configs()

        # 조이스틱 reader 스레드 시작
        if JOYSTICK_AVAILABLE:
            threading.Thread(target=self._joystick_loop, daemon=True).start()
        else:
            self.log_display.append("⚠ 조이스틱 라이브러리 없음 (pip install inputs)")

        # TCP 좌표 (X/Y/Z/A/B/C) 라이브 폴링 — DSR_ROBOT2 가 import 가능할 때만 동작
        # 1초 주기로 get_current_posx() 호출 → Firebase robot_live_data 에 기록
        # update_robot_live_data 가 같은 키를 읽어 화면에 표시
        threading.Thread(target=self._tcp_pose_loop, daemon=True).start()

        # 관절 좌표 (J1~J6) 라이브 — Manage_jog.py 와 동일하게 get_current_posj() 직접 호출
        # Firebase 경유 시 /joint_states 매핑 quirk 로 j 가 어긋나는 문제를 우회.
        threading.Thread(target=self._joint_sync_loop, daemon=True).start()

        # 초기 banner 갱신 + Firebase 공유
        self._publish_joystick_state()
        self._update_selection_banner()

    def init_firebase(self):
        try:
            if not _apps:
                cred = credentials.Certificate(self.JSON_KEY)
                initialize_app(cred, {'databaseURL': self.DB_URL})
            self.root_ref = db.reference('factory_operations')
            self.status_ref = db.reference('current_status')
            self.config_ref = db.reference('teaching_config') # 고정 설정 저장소 추가
            self.order_config_ref = db.reference('order_config')   # process_names (공정 이름) 동기
            self.robot_live_ref = db.reference('robot_live_data')
            # 그리퍼 명령 채널 (Manager_3dview 와 공유)
            self.grip_cmd_ref = db.reference('manager_3dview/gripper_cmd')
            # 조이스틱 선택 상태 — Manage_jog 와 공유
            self.joy_state_ref = db.reference('manage_save/joystick_state')
            print("✅ Firebase 연결 성공")
        except Exception as e:
            print(f"❌ Firebase 연결 오류: {e}")
            self.grip_cmd_ref = None
            self.joy_state_ref = None

    def init_ui(self):
        self.setWindowTitle("로봇 티칭 시스템 (설정 유지 버전)")
        self.resize(1200, 950)

        main_h_layout = QHBoxLayout(self)
        left_layout = QVBoxLayout()

        # 0. 조이스틱 선택 banner — 현재 공정 + 스텝 표시
        self.selection_banner = QLabel("🎮 조이스틱 선택: —")
        self.selection_banner.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: white;"
            " background: #2874A6; padding: 10px; border: 2px solid #1F4E79;")
        self.selection_banner.setAlignment(Qt.AlignCenter)
        left_layout.addWidget(self.selection_banner)

        # 1. 관절/좌표/옵션 값 설정 섹션 (확장: J1-J6, GRIP, WAIT, X-Y-Z-A-B-C, VEL, ITEM)
        val_group = QGroupBox("📊 좌표 값 설정 (Live → Target) — 관절·TCP·옵션")
        val_layout = QGridLayout()
        self.live_labels = {}
        self.target_inputs = {}
        # 표기 라벨이 다른 항목 (소문자 키 / 화면 라벨)
        STATE_DISPLAY = {
            "vel":  "속도",
            "item": "품명이름",
        }
        # 16개 항목을 2단 그리드로 배치 — 좌측: 관절+그리퍼+대기, 우측: TCP+속도+품명
        self.states = ["j1", "j2", "j3", "j4", "j5", "j6", "grip", "wait",
                       "x", "y", "z", "a", "b", "c", "vel", "item"]

        # 기본값
        _DEFAULT_VAL = {"wait": "10", "vel": "60", "item": ""}

        # 좌측 컬럼 (rows 1-8): j1-j6, grip, wait
        # 우측 컬럼 (rows 1-8): x, y, z, a, b, c, vel, item
        LEFT_KEYS  = ["j1", "j2", "j3", "j4", "j5", "j6", "grip", "wait"]
        RIGHT_KEYS = ["x",  "y",  "z",  "a",  "b",  "c",  "vel",  "item"]

        # 컬럼 헤더
        val_layout.addWidget(QLabel("<b>항목</b>"), 0, 0, alignment=Qt.AlignCenter)
        val_layout.addWidget(QLabel("<b>Live</b>"), 0, 1, alignment=Qt.AlignCenter)
        val_layout.addWidget(QLabel("<b>Target</b>"), 0, 2, alignment=Qt.AlignCenter)
        val_layout.addWidget(QLabel("<b>항목</b>"), 0, 3, alignment=Qt.AlignCenter)
        val_layout.addWidget(QLabel("<b>Live</b>"), 0, 4, alignment=Qt.AlignCenter)
        val_layout.addWidget(QLabel("<b>Target</b>"), 0, 5, alignment=Qt.AlignCenter)

        def _make_row(s_name, row, base_col):
            label_txt = STATE_DISPLAY.get(s_name, s_name.upper())
            val_layout.addWidget(QLabel(label_txt), row, base_col + 0)
            lbl = QLabel("0.0" if s_name != "item" else "—")
            lbl.setStyleSheet("background-color: #F0F0F0; padding: 5px;")
            lbl.setAlignment(Qt.AlignCenter)
            self.live_labels[s_name] = lbl
            val_layout.addWidget(lbl, row, base_col + 1)

            edit_default = _DEFAULT_VAL.get(s_name, "0.0")
            edit = QLineEdit(edit_default)
            edit.setStyleSheet(
                "background-color: #FFF9C4; font-weight: bold; padding: 5px;")
            self.target_inputs[s_name] = edit
            val_layout.addWidget(edit, row, base_col + 2)

        for i, s_name in enumerate(LEFT_KEYS):
            _make_row(s_name, i + 1, base_col=0)
        for i, s_name in enumerate(RIGHT_KEYS):
            _make_row(s_name, i + 1, base_col=3)

        btn_h_layout = QHBoxLayout()
        self.btn_set = QPushButton("현재 위치 가져오기 (SET)")
        self.btn_set.setFixedHeight(40); self.btn_set.setStyleSheet("background-color: #4CAF50; color: white; font-weight: bold;")
        self.btn_set.clicked.connect(self.set_live_to_target)

        self.btn_auto = QPushButton("자동 동기화 OFF")
        self.btn_auto.setCheckable(True)
        self.btn_auto.setFixedHeight(40); self.btn_auto.setStyleSheet("background-color: #757575; color: white; font-weight: bold;")
        self.btn_auto.toggled.connect(self.toggle_auto_mode)
        
        btn_h_layout.addWidget(self.btn_set)
        btn_h_layout.addWidget(self.btn_auto)

        val_group.setLayout(val_layout)
        left_layout.addWidget(val_group)
        left_layout.addLayout(btn_h_layout)

        # 2. 작업 로그 (이전 3번 위치에서 왼쪽으로 이동)
        self.log_display = QTextEdit(); self.log_display.setReadOnly(True)
        self.log_display.setStyleSheet(
            "background-color: #263238; color: #80CBC4;"
            " font-family: Consolas; font-size: 11px;")
        left_layout.addWidget(QLabel("📋 작업 및 데이터 로그"))
        left_layout.addWidget(self.log_display, stretch=1)
        main_h_layout.addLayout(left_layout, stretch=5)

        # 3. 공정별 영구 설정 (오른쪽으로 이동) — 20개 항목이 QScrollArea 안에서 스크롤
        self.proc_info = [
            ("컵 이동 시작", "prosess1"), ("컵 이동 완료", "prosess2"),
            ("팥 공급 시작", "prosess3"), ("팥 공급 완료", "prosess4"),
            ("완성제품 이동", "prosess5"), ("완성제품 완료", "prosess6"),
            ("공정 7",  "prosess7"),  ("공정 8",  "prosess8"),
            ("공정 9",  "prosess9"),  ("공정 10", "prosess10"),
            ("공정 11", "prosess11"), ("공정 12", "prosess12"),
            ("공정 13", "prosess13"), ("공정 14", "prosess14"),
            ("공정 15", "prosess15"), ("공정 16", "prosess16"),
            ("공정 17", "prosess17"), ("공정 18", "prosess18"),
            ("공정 19", "prosess19"), ("공정 20", "prosess20"),
            ("공정 21", "prosess21"), ("공정 22", "prosess22"),
            ("공정 23", "prosess23"), ("공정 24", "prosess24"),
            ("공정 25", "prosess25"), ("공정 26", "prosess26"),
            ("공정 27", "prosess27"), ("공정 28", "prosess28"),
            ("공정 29", "prosess29"), ("공정 30", "prosess30"),
            ("공정 31", "prosess31"), ("공정 32", "prosess32"),
            ("공정 33", "prosess33"), ("공정 34", "prosess34"),
            ("공정 35", "prosess35"), ("공정 36", "prosess36"),
            ("공정 37", "prosess37"), ("공정 38", "prosess38"),
            ("공정 39", "prosess39"), ("공정 40", "prosess40"),
        ]

        proc_group = QGroupBox("🛠 공정별 영구 설정 (Max Step 유지)")
        proc_outer = QVBoxLayout(proc_group)

        proc_scroll = QScrollArea()
        proc_scroll.setWidgetResizable(True)
        proc_inner = QWidget()
        proc_layout = QVBoxLayout(proc_inner)

        self.proc_widgets = {}
        for name, p_key in self.proc_info:
            v_box = QVBoxLayout()
            h_box = QHBoxLayout()
            spin = QSpinBox(); spin.setRange(0, 99); spin.setFixedHeight(35); spin.setFixedWidth(50)
            spin.valueChanged.connect(lambda val, k=p_key: self.load_step_data(k, val))
            # 수동 변경도 banner / Firebase 동기 — 활성 공정인 경우
            spin.valueChanged.connect(lambda val, k=p_key: self._on_spin_changed(k, val))

            max_spin = QSpinBox(); max_spin.setRange(1, 100); max_spin.setValue(10); max_spin.setFixedHeight(35); max_spin.setFixedWidth(50)
            max_spin.setStyleSheet("background-color: #E3F2FD;")

            last_lbl = QLabel("Last: -"); last_lbl.setStyleSheet("color: red; font-size: 10px; font-weight: bold;")

            btn_save = QPushButton(f"{name} 저장"); btn_save.setFixedHeight(35); btn_save.setStyleSheet("font-weight: bold;")
            btn_save.clicked.connect(lambda chk, k=p_key, n=name: self.save_step(k, n))

            btn_del = QPushButton("삭제"); btn_del.setFixedWidth(45); btn_del.setFixedHeight(35); btn_del.setStyleSheet("background-color: #FFCDD2; color: #B71C1C;")
            btn_del.clicked.connect(lambda chk, k=p_key: self.delete_step(k))

            h_box.addWidget(QLabel("Step:")); h_box.addWidget(spin); h_box.addWidget(QLabel("Max:")); h_box.addWidget(max_spin); h_box.addWidget(last_lbl); h_box.addWidget(btn_save, stretch=1); h_box.addWidget(btn_del)
            v_box.addLayout(h_box); proc_layout.addLayout(v_box)
            self.proc_widgets[p_key] = {
                "spin": spin, "max_spin": max_spin, "last_lbl": last_lbl,
                "btn_save": btn_save, "name": name, "p_key": p_key,
            }

        proc_scroll.setWidget(proc_inner)
        proc_outer.addWidget(proc_scroll)

        right_layout = QVBoxLayout()
        right_layout.addWidget(proc_group)
        main_h_layout.addLayout(right_layout, stretch=5)

    def load_all_configs(self):
        """프로그램 시작 시 teaching_config에서 max_step 값들을 복구 +
        order_config/process_names 에서 공정 이름을 복구해 저장 버튼 라벨에 반영."""
        try:
            configs = self.config_ref.get()
            if configs:
                for p_key, data in configs.items():
                    if p_key in self.proc_widgets and 'max_step' in data:
                        self.proc_widgets[p_key]["max_spin"].setValue(int(data['max_step']))
                self.log_display.append("📂 [시스템] 기존 공정 Max 설정값을 불러왔습니다.")
        except Exception as e:
            print(f"Config 로드 에러: {e}")

        # DB 의 공정 이름을 저장 버튼 라벨에 반영 — Manage_controll 에서 변경 시 자동 갱신
        self.apply_process_names_from_db(log=True)

    def apply_process_names_from_db(self, *, log=False):
        """order_config/process_names (list) 를 읽어 \"{name} 저장\" 버튼 라벨을 갱신한다.
        Manage_controll 의 \"공정 이름 저장\" 버튼이 같은 DB 키에 list 로 기록한다.
        prosess1 ↔ index 0, prosess2 ↔ index 1, … prosess40 ↔ index 39."""
        if not hasattr(self, 'order_config_ref') or self.order_config_ref is None:
            return
        try:
            cfg = self.order_config_ref.get() or {}
        except Exception as e:
            if log:
                print(f"order_config 로드 실패: {e}")
            return
        names = cfg.get('process_names') if isinstance(cfg, dict) else None
        if not isinstance(names, list) or not names:
            return

        changed = 0
        for idx, name in enumerate(names):
            p_key = f"prosess{idx + 1}"
            if p_key not in self.proc_widgets:
                continue
            new_name = (str(name).strip() or self.proc_widgets[p_key]["name"])
            w = self.proc_widgets[p_key]
            new_text = f"{new_name} 저장"
            if w["btn_save"].text() != new_text:
                w["btn_save"].setText(new_text)
                w["name"] = new_name   # save_step 의 로그 메시지에 쓰임
                changed += 1
        if log and changed:
            self.log_display.append(
                f"🏷  [시스템] 공정 이름 {changed}개를 DB(order_config/process_names)에서 적용")

    def update_robot_live_data(self):
        """Firebase robot_live_data → live_labels 갱신.
        단, j1~j6 은 _joint_sync_loop 가 get_current_posj() 직접 호출로 처리하므로
        여기서는 grip / wait / x / y / z / a / b / c 만 갱신."""
        try:
            data = self.robot_live_ref.get()
            if data:
                raw_values = {s_name: data.get(s_name) if data.get(s_name) is not None else data.get(s_name.upper()) for s_name in self.states}
                JOINT_KEYS = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')
                for s_name, lbl in self.live_labels.items():
                    if s_name in JOINT_KEYS:
                        continue   # _joint_sync_loop / _apply_joint_pos_sync 가 처리
                    val = raw_values.get(s_name)
                    if val is not None: lbl.setText(str(val))
                if self.is_auto_mode: self.set_live_to_target(log_quiet=True)
        except: pass

    def _joint_sync_loop(self):
        """0.2초 주기로 DSR_ROBOT2.get_current_posj() 를 호출해 j1~j6 를 직접 표시.
        Manage_jog 의 동일 패턴을 그대로 가져와 좌표값이 두 UI 에서 일치되게 함."""
        while True:
            time.sleep(0.2)
            try:
                from DSR_ROBOT2 import get_current_posj
                with self._jog_lock:
                    pos = get_current_posj()
                if pos is None:
                    continue
                # pos 는 list 또는 (list, sol_space) 튜플 형태
                joints = None
                if isinstance(pos, (list, tuple)):
                    if len(pos) >= 6 and isinstance(pos[0], (int, float)):
                        joints = list(pos[:6])
                    elif len(pos) >= 1 and isinstance(pos[0], (list, tuple)):
                        joints = list(pos[0][:6])
                if joints and len(joints) == 6:
                    self.current_joint_pos = joints
                    self.joint_pos_signal.emit(list(joints))
            except Exception:
                pass

    @Slot(list)
    def _apply_joint_pos_sync(self, pos):
        """joint_pos_signal 슬롯 — pos[0..5] 를 j1..j6 라이브 라벨에 그대로 표시.
        (Manage_jog.apply_joint_pos_sync 와 같은 매핑: pos[i] → J(i+1))"""
        keys = ('j1', 'j2', 'j3', 'j4', 'j5', 'j6')
        for i, k in enumerate(keys):
            lbl = self.live_labels.get(k) if hasattr(self, 'live_labels') else None
            if lbl is not None:
                try:
                    lbl.setText(f"{pos[i]:.2f}")
                except Exception:
                    pass

    def _tcp_pose_loop(self):
        """get_current_posx() → Firebase robot_live_data {x,y,z,a,b,c} 에 1초 주기 기록.
        DSR_ROBOT2 import / 호출 실패 시 조용히 종료 (좌표 표시는 0.0 으로 남음)."""
        try:
            from DSR_ROBOT2 import get_current_posx
        except Exception:
            return
        while True:
            try:
                res = get_current_posx()
                # 반환 형식: ([x,y,z,a,b,c], sol_space) 또는 [x,y,z,a,b,c]
                pose = None
                if isinstance(res, (list, tuple)):
                    if len(res) >= 6 and isinstance(res[0], (int, float)):
                        pose = list(res[:6])
                    elif len(res) >= 1 and isinstance(res[0], (list, tuple)):
                        pose = list(res[0][:6])
                if pose and self.robot_live_ref is not None:
                    self.robot_live_ref.update({
                        "x": round(float(pose[0]), 2),
                        "y": round(float(pose[1]), 2),
                        "z": round(float(pose[2]), 2),
                        "a": round(float(pose[3]), 2),
                        "b": round(float(pose[4]), 2),
                        "c": round(float(pose[5]), 2),
                    })
            except Exception:
                pass
            time.sleep(1.0)

    def toggle_auto_mode(self, checked):
        self.is_auto_mode = checked
        self.btn_auto.setText("자동 동기화 ON" if checked else "자동 동기화 OFF")
        self.btn_auto.setStyleSheet(f"background-color: {'#2E7D32' if checked else '#757575'}; color: white; font-weight: bold;")
        self.btn_set.setEnabled(not checked)

    # SET 버튼이 Live → Target 으로 복사할 때 제외할 항목
    # (사용자 입력 전용: 대기시간, 속도, 품명이름)
    _NON_LIVE_KEYS = {"wait", "vel", "item"}

    def set_live_to_target(self, log_quiet=False):
        for s_name, lbl in self.live_labels.items():
            if s_name in self._NON_LIVE_KEYS:
                continue
            self.target_inputs[s_name].setText(lbl.text())
        if not log_quiet: self.log_display.append("📥 현재 좌표를 타겟으로 복사했습니다.")

    def refresh_all_last_steps(self):
        try:
            all_data = self.root_ref.get()
            if not all_data: return
            for p_key in self.proc_widgets:
                if p_key in all_data and isinstance(all_data[p_key], dict):
                    indices = [int(k) for k in all_data[p_key].keys() if k.isdigit()]
                    if indices: self.proc_widgets[p_key]["last_lbl"].setText(f"Last: {max(indices)}")
        except: pass

    def load_step_data(self, p_key, step_idx):
        if self.is_auto_mode: return
        try:
            data = self.root_ref.child(p_key).child(str(step_idx)).get()
            if data:
                for s_name, edit in self.target_inputs.items():
                    val = data.get(s_name) if data.get(s_name) is not None else data.get(s_name.upper())
                    if val is not None: edit.setText(str(val))
        except: pass

    def save_step(self, p_key, p_name):
        widgets = self.proc_widgets[p_key]
        curr_idx = widgets["spin"].value()
        max_val = widgets["max_spin"].value()
        
        if curr_idx >= max_val:
            QMessageBox.warning(self, "저장 제한", f"설정된 Max Step({max_val})을 확인하세요.")
            return

        save_data = {s_name: edit.text() for s_name, edit in self.target_inputs.items()}
        
        try:
            # 1. 좌표 데이터 저장
            self.root_ref.child(p_key).child(str(curr_idx)).set(save_data)

            # 2. Max 자동 증분 — 현재 Step 이 Max-1 (마지막 허용 인덱스) 이면 Max 를 +1
            #    다음 스텝을 추가 저장하려 할 때 "저장 제한" 경고 없이 바로 이어 갈 수 있게 함
            auto_bumped = False
            if curr_idx == max_val - 1:
                max_val += 1
                widgets["max_spin"].setValue(max_val)
                auto_bumped = True

            # 3. [영구 저장] teaching_config 에 max_step 저장 (auto_bumped 일 때도 새 값으로 기록)
            self.config_ref.child(p_key).update({"max_step": max_val})

            # 4. [실시간 전송] 로봇이 즉시 알 수 있게 current_status 업데이트
            self.status_ref.child(f"{p_key}_info").update(
                {"max_step": max_val, "last_idx": curr_idx})

            if auto_bumped:
                self.log_display.append(
                    f"ℹ️ [{p_name}] Max 자동 증분 → {max_val} (Step={curr_idx} 가 이전 Max-1 에 도달)")
            self.log_display.append(
                f"✅ [{p_name}] Step {curr_idx} / Max {max_val} 저장 완료")
            self.refresh_all_last_steps()
            # 다음 인덱스로 이동 (Max 가 방금 증분됐으면 여전히 curr_idx + 1 < max_val)
            if curr_idx + 1 < max_val:
                widgets["spin"].setValue(curr_idx + 1)
        except Exception as e:
            QMessageBox.critical(self, "오류", f"저장 실패: {e}")

    def delete_step(self, p_key):
        curr_idx = self.proc_widgets[p_key]["spin"].value()
        if QMessageBox.question(self, '삭제', f'{curr_idx}번 스텝을 삭제할까요?') == QMessageBox.Yes:
            try:
                self.root_ref.child(p_key).child(str(curr_idx)).delete()
                self.refresh_all_last_steps()
            except: pass

    # ── 조이스틱 선택 banner ────────────────────────────────────────────
    def _current_proc_info(self):
        """(name, p_key, step) — 현재 활성 공정 정보."""
        idx = max(0, min(self.current_proc_idx, len(self.proc_info) - 1))
        name, p_key = self.proc_info[idx]
        step = self.proc_widgets[p_key]["spin"].value()
        return name, p_key, step

    def _update_selection_banner(self):
        name, p_key, step = self._current_proc_info()
        max_step = self.proc_widgets[p_key]["max_spin"].value()
        self.selection_banner.setText(
            f"🎮 조이스틱 선택: [{self.current_proc_idx+1:2d}] {name}  ·  Step {step} / {max_step}"
        )

    def _publish_joystick_state(self):
        """현재 선택을 Firebase 에 기록 → Manage_jog 등이 폴링."""
        if self.joy_state_ref is None:
            return
        try:
            name, p_key, step = self._current_proc_info()
            self.joy_state_ref.set({
                'process_idx': self.current_proc_idx + 1,    # 1-based 표시
                'p_key': p_key,
                'name': name,
                'step_idx': step,
                'ts': datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f'),
            })
        except Exception:
            pass

    @Slot(int)
    def _apply_proc_idx(self, delta):
        """공정 인덱스 ±delta — 0~24 범위 clamp."""
        new_idx = max(0, min(len(self.proc_info) - 1, self.current_proc_idx + delta))
        if new_idx == self.current_proc_idx:
            return
        self.current_proc_idx = new_idx
        # 해당 공정의 spin 위젯에 포커스 (시각적 강조)
        _, p_key = self.proc_info[new_idx]
        try:
            self.proc_widgets[p_key]["spin"].setFocus()
        except Exception:
            pass
        self._update_selection_banner()
        self._publish_joystick_state()
        self.log_display.append(
            f"🎮 공정 선택 변경 → [{new_idx+1}] {self.proc_info[new_idx][0]}")

    @Slot(int)
    def _apply_step_idx(self, delta):
        """현재 공정의 step ±delta — Max 범위 안에서."""
        idx = self.current_proc_idx
        _, p_key = self.proc_info[idx]
        spin = self.proc_widgets[p_key]["spin"]
        max_step = self.proc_widgets[p_key]["max_spin"].value()
        new_step = max(0, min(max_step - 1, spin.value() + delta))
        if new_step == spin.value():
            return
        spin.setValue(new_step)
        self._update_selection_banner()
        self._publish_joystick_state()

    def _on_spin_changed(self, p_key, _val):
        """spin 위젯 수동 변경 시 — 활성 공정이면 banner/Firebase 갱신."""
        try:
            idx = self.current_proc_idx
            cur_p_key = self.proc_info[idx][1]
            if p_key == cur_p_key:
                self._update_selection_banner()
                self._publish_joystick_state()
        except Exception:
            pass

    @Slot()
    def _on_btn_set_clicked(self):
        """BTN_TL → 현재 위치 가져오기 (set) 버튼 작동."""
        self.btn_set.click()

    @Slot()
    def _on_btn_save_clicked(self):
        """BTN_TR → 현재 선택된 공정의 저장 버튼 작동."""
        idx = self.current_proc_idx
        name, p_key = self.proc_info[idx]
        try:
            self.proc_widgets[p_key]["btn_save"].click()
        except Exception as e:
            self.log_display.append(f"❌ 저장 실패: {e}")

    # ── 그리퍼 상태 폴링 — GRIP 값 자동 동기 ───────────────────────────
    def _poll_grip_cmd(self):
        if self.grip_cmd_ref is None:
            return
        try:
            d = self.grip_cmd_ref.get() or {}
        except Exception:
            return
        if not isinstance(d, dict):
            return
        ts = str(d.get('ts', ''))
        if not ts or ts == self._last_grip_ts:
            return
        self._last_grip_ts = ts
        state = str(d.get('state', '')).lower()
        self.grip_state_sig.emit(state)

    @Slot(str)
    def _apply_grip_state(self, state):
        """그리퍼 상태 → GRIP target/live 자동 갱신.
        ⚠ 의미 반전: open=0 (열림 시 그립 풀림), close=1 (닫힘 시 그립 잡음).
        stop=현재 값 유지.
        live_label 도 같이 갱신해 auto_mode 에서도 정상 동작."""
        val = None
        if state == 'open':  val = '0'
        elif state == 'close': val = '1'
        if val is None:
            return
        if 'grip' in self.target_inputs:
            self.target_inputs['grip'].setText(val)
        if 'grip' in self.live_labels:
            self.live_labels['grip'].setText(val)

    # ── 조이스틱 reader ──────────────────────────────────────────────
    def _joystick_loop(self):
        """HAT0X/HAT0Y 로 공정/스텝 변경, BTN_TL/TR 로 set/save.
        버튼은 시간 기반 debounce — edge 감지 누락에도 안정적."""
        DEBOUNCE_S = 0.20   # 같은 버튼 200ms 안에 다시 들어와도 무시 (체감 즉시반응)
        last_fire = {'BTN_TL': 0.0, 'BTN_TR': 0.0,
                     'HAT0X': 0.0, 'HAT0Y': 0.0}
        while True:
            try:
                for ev in get_gamepad():
                    if ev.ev_type == 'Sync':
                        continue
                    code, st = ev.code, ev.state
                    now = time.time()
                    if code == 'ABS_HAT0X':
                        try:
                            v = int(st)
                        except Exception:
                            v = 0
                        if v == -1 and (now - last_fire['HAT0X']) > DEBOUNCE_S:
                            last_fire['HAT0X'] = now
                            self.proc_idx_signal.emit(-1)
                        elif v == 1 and (now - last_fire['HAT0X']) > DEBOUNCE_S:
                            last_fire['HAT0X'] = now
                            self.proc_idx_signal.emit(+1)
                    elif code == 'ABS_HAT0Y':
                        # ⚠ 사용자 보고: 기존 매핑이 반대로 동작 → 부호 반전
                        # HAT0Y == -1 (D-pad 위) → step +1
                        # HAT0Y == +1 (D-pad 아래) → step -1
                        try:
                            v = int(st)
                        except Exception:
                            v = 0
                        if v == -1 and (now - last_fire['HAT0Y']) > DEBOUNCE_S:
                            last_fire['HAT0Y'] = now
                            self.step_idx_signal.emit(+1)
                        elif v == 1 and (now - last_fire['HAT0Y']) > DEBOUNCE_S:
                            last_fire['HAT0Y'] = now
                            self.step_idx_signal.emit(-1)
                    elif code == 'BTN_TL':
                        # 컨트롤러마다 state 값 다양 (1/65535 등) — truthy 로 안전 체크
                        try:
                            _bv = int(st)
                        except Exception:
                            _bv = 0
                        if _bv > 0 and (now - last_fire['BTN_TL']) > DEBOUNCE_S:
                            last_fire['BTN_TL'] = now
                            self.set_clicked_sig.emit()
                    elif code == 'BTN_TR':
                        try:
                            _bv = int(st)
                        except Exception:
                            _bv = 0
                        if _bv > 0 and (now - last_fire['BTN_TR']) > DEBOUNCE_S:
                            last_fire['BTN_TR'] = now
                            self.save_clicked_sig.emit()
            except Exception:
                time.sleep(0.5)


if __name__ == "__main__":
    app = QApplication(sys.argv)
    window = RobotTeachingUI()
    window.show()
    sys.exit(app.exec())
    