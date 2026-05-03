"""Manage_codi_all.py — 전체 공정(1~40) 좌표 뷰어 + MOVEJ/MOVEL 이동 컨트롤

Manage_save.py 가 저장한 factory_operations/{prosess1..40} 의 모든 스텝을
한 화면에 표 형태로 보여주고, 각 스텝마다 [▶ MOVEJ] / [▶ MOVEL] 버튼으로
로봇을 그 좌표로 이동시킨다.

각 스텝의 필드 — Manage_save.py 와 동일:
    j1, j2, j3, j4, j5, j6, grip, wait, x, y, z, a, b, c, vel, item

이동 동작:
  • MOVEJ : posj([j1..j6]) — 관절 이동
  • MOVEL : posx([x,y,z,a,b,c]) — TCP 이동
  • 속도  : 저장된 vel 값을 사용 (비어있으면 기본값 60)
  • 가속도: 속도와 동일 값

사용법:
    python3 Manage_codi_all.py
"""
import sys
import os
import threading
import time
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db, _apps

import rclpy
import DR_init

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QLineEdit, QComboBox, QGroupBox, QGridLayout,
    QScrollArea,
)
from PySide6.QtCore import Qt, QTimer, Signal, Slot

# ─── 환경 설정 ───────────────────────────────────────────────────────────────
ROBOT_ID    = "dsr01"
ROBOT_MODEL = "m0609"
DR_init.__dsr__id    = ROBOT_ID
DR_init.__dsr__model = ROBOT_MODEL

# JSON 키 — 이 파일과 같은 폴더의 config/ 안에서 자동 탐색
# (Manage_view.py 와 동일 패턴 — 호스트/도커 어디서 실행하든 동작)
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
JSON_KEY  = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')
DB_URL    = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

# Manage_save 와 동일한 16개 필드
FIELDS = ["j1", "j2", "j3", "j4", "j5", "j6", "grip", "wait",
          "x",  "y",  "z",  "a",  "b",  "c",  "vel", "item"]

# 이동 시 기본 속도/가속도 (저장된 vel 가 없으면 이 값을 사용)
DEFAULT_VEL = 60.0
DEFAULT_ACC = 60.0

# 이 화면에서 보여줄 공정
PROC_KEYS = [f"prosess{i}" for i in range(1, 41)]


# ─── Firebase 초기화 ─────────────────────────────────────────────────────────
def init_firebase():
    if not _apps:
        if not os.path.exists(JSON_KEY):
            raise FileNotFoundError(
                f"Firebase 키 파일 없음: {JSON_KEY}\n"
                f"이 파일과 같은 폴더에 config/serviceAccountKey.json 이 있어야 합니다.")
        cred = credentials.Certificate(JSON_KEY)
        firebase_admin.initialize_app(cred, {'databaseURL': DB_URL})
        print(f"🔥 Firebase 연결 성공 (Manage_codi_all, key={JSON_KEY})")
    return {
        'root':            db.reference('factory_operations'),
        'order_config':    db.reference('order_config'),
        'teaching_config': db.reference('teaching_config'),   # max_step 위치
    }


# ─── 메인 UI ─────────────────────────────────────────────────────────────────
class CodiAllUI(QWidget):
    """공정1/2/3 좌표 뷰어 + 이동 컨트롤.

    QWidget 기반 — Manage_view.py 의 QTabWidget 안에 그대로 탭으로 넣을 수 있고,
    standalone 실행 시엔 main() 이 QMainWindow 로 감싼다."""

    refresh_sig = Signal()   # 비동기 DB → UI

    def __init__(self, parent=None):
        super().__init__(parent)

        self.refs = init_firebase()
        self.proc_names = {k: k for k in PROC_KEYS}      # DB process_names 로 갱신됨
        self.max_steps  = {k: 0 for k in PROC_KEYS}      # DB teaching_config/{k}/max_step
        self._cached_root = {}

        # 행별 편집 위젯 추적: (p_key, idx) → {field: QLineEdit}
        # _render 에서 채워지고, 💾 저장 / MOVEJ / MOVEL 가 현재 입력값을 읽는 출처
        self._row_widgets = {}
        # 행별 dirty 플래그: (p_key, idx) → True (사용자 편집 중 = DB 와 다름)
        # 자동갱신은 dirty 가 하나라도 있으면 일시 중지 → 사용자 편집 보존
        self._dirty = {}

        self._build_ui()
        self.refresh_sig.connect(self._render)

        # 시작 시 1회 + 3초 주기 자동 갱신 (dirty 행 있으면 자동 스킵)
        self._reload()
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._maybe_auto_reload)
        self.timer.start(3000)

    def _maybe_auto_reload(self):
        """dirty 행이 하나라도 있으면 자동 갱신 일시 중지 — 사용자 편집 보호."""
        n_dirty = sum(1 for v in self._dirty.values() if v)
        if n_dirty:
            self._set_status(
                f"⏸ 자동갱신 일시중지 — 편집 중인 행 {n_dirty}개  "
                f"(💾 저장 또는 🔄 새로고침 으로 해제)")
            return
        self._reload()

    # ── UI 골격 ──────────────────────────────────────────────────────────
    def _build_ui(self):
        outer = QVBoxLayout(self)

        # 상단 헤더
        header = QLabel("📐 전체 공정(1~40) 좌표 뷰어  —  각 스텝의 모든 값과 MOVEJ/MOVEL 이동")
        header.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: white; "
            "background: #1F4E79; padding: 10px;")
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        # 정보/버튼 바
        bar = QHBoxLayout()
        self.info_lbl = QLabel("기본 속도:60  ·  vel 우선  ·  MOVEJ 진단:")
        self.info_lbl.setStyleSheet("color: #555; font-size: 12px; padding: 4px;")
        bar.addWidget(self.info_lbl)

        # 🔍 MOVEJ 진단용 swap 모드 — j 값 변형 후 movej 호출
        self.swap_mode = QComboBox()
        self.swap_mode.addItems(["none", "j3↔j4", "j2↔j3", "all_neg", "j3_neg"])
        self.swap_mode.setToolTip(
            "MOVEJ 가 엉뚱한 위치로 갈 때 사용 — 어느 변환이 정확한지 확인.\n"
            "  none    : DB 값 그대로\n"
            "  j3↔j4   : 인덱스 2↔3 swap\n"
            "  j2↔j3   : 인덱스 1↔2 swap\n"
            "  all_neg : 모든 값 부호 반전\n"
            "  j3_neg  : J3 만 부호 반전")
        self.swap_mode.setStyleSheet(
            "QComboBox { background: #FCF3CF; padding: 3px 6px; font-weight: bold; }")
        bar.addWidget(self.swap_mode)

        # 📷 현재 자세 캡처 — get_current_posj() vs DB 비교
        self.btn_capture = QPushButton("📷 현재 posj 캡처")
        self.btn_capture.setFixedHeight(28)
        self.btn_capture.setToolTip(
            "DSR_ROBOT2.get_current_posj() 를 호출해 콘솔/상태바에 출력.\n"
            "DB 의 j1~j6 값과 비교하면 어느 관절이 어긋나는지 확인 가능.")
        self.btn_capture.setStyleSheet(
            "QPushButton { background: #D6EAF8; font-weight: bold; }")
        self.btn_capture.clicked.connect(self._capture_current_posj)
        bar.addWidget(self.btn_capture)

        bar.addStretch(1)

        # 💾 모두 저장 — 편집 중인 모든 행을 한꺼번에 DB 에 저장
        self.btn_save_all = QPushButton("💾 모두 저장 (0)")
        self.btn_save_all.setFixedHeight(28)
        self.btn_save_all.setToolTip(
            "편집 중인 모든 행 (✏️ 마크된 행) 을 DB 에 일괄 저장합니다.\n"
            "각 행마다 💾 버튼 누르는 대신 한 번에 처리.")
        self.btn_save_all.setStyleSheet(
            "QPushButton { background: #F39C12; color: white; font-weight: bold;"
            " padding: 4px 10px; }"
            " QPushButton:hover { background: #E67E22; }"
            " QPushButton:disabled { background: #BDC3C7; color: #ECF0F1; }")
        self.btn_save_all.setEnabled(False)
        self.btn_save_all.clicked.connect(self._save_all_dirty)
        bar.addWidget(self.btn_save_all)

        self.btn_reload = QPushButton("🔄 DB 새로고침 (편집 폐기)")
        self.btn_reload.setFixedHeight(28)
        self.btn_reload.setToolTip(
            "DB 에서 다시 읽어옵니다. 저장하지 않은 편집은 사라집니다.")
        self.btn_reload.clicked.connect(self._force_reload)
        bar.addWidget(self.btn_reload)
        outer.addLayout(bar)

        # ── 페이지 네비게이션 (3공정씩 표시) ──────────────────────────────
        # 40개 박스를 한 번에 그리면 무거우므로 3개씩 페이지로 나눔.
        self._page_size = 3
        self._current_page = 0
        self._n_pages = (len(PROC_KEYS) + self._page_size - 1) // self._page_size

        page_bar = QHBoxLayout()
        self.btn_prev_page = QPushButton("◀ 이전 3공정")
        self.btn_prev_page.setFixedHeight(32)
        self.btn_prev_page.setStyleSheet(
            "QPushButton { background: #2874A6; color: white; font-weight: bold;"
            " font-size: 13px; padding: 4px 16px; }"
            " QPushButton:hover { background: #1B4F72; }"
            " QPushButton:disabled { background: #BDC3C7; color: #ECF0F1; }")
        self.btn_prev_page.clicked.connect(lambda: self._change_page(-1))
        page_bar.addWidget(self.btn_prev_page)

        page_bar.addStretch(1)
        self.page_lbl = QLabel(self._page_label_text())
        self.page_lbl.setAlignment(Qt.AlignCenter)
        self.page_lbl.setStyleSheet(
            "font-size: 16px; font-weight: bold; color: #1F4E79;"
            " background: #FCF3CF; padding: 6px 20px; border-radius: 4px;")
        page_bar.addWidget(self.page_lbl)
        page_bar.addStretch(1)

        self.btn_next_page = QPushButton("다음 3공정 ▶")
        self.btn_next_page.setFixedHeight(32)
        self.btn_next_page.setStyleSheet(self.btn_prev_page.styleSheet())
        self.btn_next_page.clicked.connect(lambda: self._change_page(1))
        page_bar.addWidget(self.btn_next_page)
        outer.addLayout(page_bar)

        # 3개 공정을 가로로 펼침 — 외곽 스크롤
        # scroll 인스턴스를 self 에 보관: _render 에서 위치 저장/복원
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        # 자동 포커스 → ensureWidgetVisible 로 인한 자동 스크롤 차단
        self.scroll.setFocusPolicy(Qt.NoFocus)
        self._inner_widget = QWidget()
        self.proc_h_layout = QHBoxLayout(self._inner_widget)
        self.proc_groups = {}      # p_key → QGroupBox
        self.proc_grids  = {}      # p_key → QGridLayout (스텝 행 영역)
        self.proc_inner_scrolls = {}   # p_key → 각 공정 박스 안 QScrollArea

        # 현재 페이지의 3 박스 생성
        self._build_page_boxes()

        self.scroll.setWidget(self._inner_widget)
        outer.addWidget(self.scroll, stretch=1)

        # 상태 바
        self.status_lbl = QLabel("대기 중")
        self.status_lbl.setStyleSheet(
            "background: #ECF0F1; color: #2C3E50; padding: 6px;"
            " font-family: Consolas; font-size: 11px;")
        outer.addWidget(self.status_lbl)

    # ── 페이지 네비게이션 ────────────────────────────────────────────────
    def _page_keys(self):
        """현재 페이지에 표시할 prosess 키 (최대 3개)."""
        s = self._current_page * self._page_size
        return PROC_KEYS[s : s + self._page_size]

    def _page_label_text(self):
        s = self._current_page * self._page_size + 1
        e = min(s + self._page_size - 1, len(PROC_KEYS))
        return (f"📄 공정 {s} ~ {e}  ·  페이지 "
                f"{self._current_page + 1} / {self._n_pages}")

    def _build_page_boxes(self):
        """proc_h_layout 비우고 현재 페이지의 3 박스를 새로 생성."""
        # 기존 박스 제거
        while self.proc_h_layout.count():
            item = self.proc_h_layout.takeAt(0)
            w = item.widget()
            if w is not None:
                w.setParent(None)
                w.deleteLater()
        self.proc_groups.clear()
        self.proc_grids.clear()
        self.proc_inner_scrolls.clear()

        for p_key in self._page_keys():
            box = QGroupBox(p_key)
            box.setStyleSheet(
                "QGroupBox { font-weight: bold; font-size: 14px;"
                " border: 2px solid #2874A6; border-radius: 6px;"
                " margin-top: 10px; }"
                "QGroupBox::title { subcontrol-origin: margin; left: 10px;"
                " padding: 0 6px; color: #1F4E79; }")
            box_layout = QVBoxLayout(box)

            inner_scroll = QScrollArea()
            inner_scroll.setWidgetResizable(True)
            inner_scroll.setFocusPolicy(Qt.NoFocus)
            grid_widget = QWidget()
            grid = QGridLayout(grid_widget)
            grid.setHorizontalSpacing(6)
            grid.setVerticalSpacing(4)
            inner_scroll.setWidget(grid_widget)
            box_layout.addWidget(inner_scroll)

            self.proc_h_layout.addWidget(box, stretch=1)
            self.proc_groups[p_key] = box
            self.proc_grids[p_key]  = grid
            self.proc_inner_scrolls[p_key] = inner_scroll

        # 페이지 라벨 / 버튼 활성화 갱신
        if hasattr(self, 'page_lbl'):
            self.page_lbl.setText(self._page_label_text())
        if hasattr(self, 'btn_prev_page'):
            self.btn_prev_page.setEnabled(self._current_page > 0)
        if hasattr(self, 'btn_next_page'):
            self.btn_next_page.setEnabled(self._current_page < self._n_pages - 1)

    def _change_page(self, delta):
        """페이지 이동. dirty 가 있으면 경고 후 폐기 (사용자가 미리 저장해야 함)."""
        new_page = self._current_page + delta
        if not (0 <= new_page < self._n_pages):
            return
        # dirty 행 경고
        n_dirty = sum(1 for v in self._dirty.values() if v)
        if n_dirty > 0:
            self._set_status(
                f"⚠ 페이지 이동으로 편집 {n_dirty}개 폐기됨 — 다음엔 💾 모두 저장 후 이동")
            self._dirty.clear()
            if hasattr(self, 'btn_save_all'):
                self.btn_save_all.setText("💾 모두 저장 (0)")
                self.btn_save_all.setEnabled(False)
        self._current_page = new_page
        self._row_widgets.clear()   # 옛 위젯 참조 제거 (deleteLater 진행 중)
        self._build_page_boxes()
        self.refresh_sig.emit()     # 새 페이지 박스에 데이터 채우기

    # ── 데이터 로드 ──────────────────────────────────────────────────────
    def _force_reload(self):
        """🔄 버튼: dirty 무시하고 강제로 DB 다시 읽기."""
        self._dirty.clear()
        if hasattr(self, 'btn_save_all'):
            self.btn_save_all.setText("💾 모두 저장 (0)")
            self.btn_save_all.setEnabled(False)
        self._reload()

    def _capture_current_posj(self):
        """📷 버튼: DSR2 의 get_current_posj() 호출해서 콘솔/상태바에 출력.
        Manage_save 가 화면에 보여주는 j1~j6 (Firebase 경유) 와 비교하면
        어느 관절이 어긋나는지 객관적으로 확인 가능."""
        def _run():
            try:
                from DSR_ROBOT2 import get_current_posj
                pos = get_current_posj()
                # pos 는 (list, sol_space) 또는 list 형태일 수 있음
                joints = None
                if isinstance(pos, (list, tuple)):
                    if len(pos) >= 6 and isinstance(pos[0], (int, float)):
                        joints = list(pos[:6])
                    elif len(pos) >= 1 and isinstance(pos[0], (list, tuple)):
                        joints = list(pos[0][:6])
                if joints is None:
                    self._set_status(f"❌ posj 캡처 실패: 응답 형식 이상 ({pos!r})")
                    return
                joints = [round(float(v), 2) for v in joints]
                msg = (f"📷 현재 posj  =  J1={joints[0]}  J2={joints[1]}  "
                       f"J3={joints[2]}  J4={joints[3]}  J5={joints[4]}  J6={joints[5]}")
                print(msg)
                self._set_status(msg)
            except Exception as e:
                self._set_status(f"❌ posj 캡처 실패: {e}")
        threading.Thread(target=_run, daemon=True).start()

    @staticmethod
    def _normalize_steps(steps_raw):
        """Firebase 자동 변환 보정.
        Realtime DB 는 자식 키가 '0','1','2',… 처럼 0 부터 시작하는 연속 정수일 때
        dict 가 아닌 list 로 응답한다. 두 형태 모두 {idx_str: data} dict 로 통일."""
        if isinstance(steps_raw, list):
            return {str(i): v for i, v in enumerate(steps_raw) if v is not None}
        if isinstance(steps_raw, dict):
            return steps_raw
        return {}

    def _reload(self):
        """비동기로 DB 읽고 화면 갱신.
        세 군데 읽음:
          1) factory_operations/{prosess1,2,3} — 실제 좌표 데이터
          2) order_config/process_names — 박스 제목 (공정 이름)
          3) teaching_config/{p_key}/max_step — 표시할 행 수
        """
        def _run():
            # 1) 좌표 데이터 — 공정별로 직접 fetch (전체 tree fetch 시 0~N 인덱스가
            #    list 로 자동 변환되는 SDK 동작 회피 + 트래픽 최소화)
            root_data = {}
            try:
                root_ref = self.refs['root']
                for p_key in PROC_KEYS:
                    try:
                        raw = root_ref.child(p_key).get()
                    except Exception as e:
                        print(f"⚠ {p_key} 로드 실패: {e}")
                        raw = None
                    root_data[p_key] = self._normalize_steps(raw)
                    print(f"📥 {p_key}: {len(root_data[p_key])} steps")
            except Exception as e:
                self._set_status(f"❌ DB 로드 실패 (factory_operations): {e}")
                return

            # 2) 공정 이름 — order_config/process_names
            try:
                cfg = self.refs['order_config'].get() or {}
                names = cfg.get('process_names') if isinstance(cfg, dict) else None
                if isinstance(names, list):
                    for i, p_key in enumerate(PROC_KEYS):
                        idx = int(p_key.replace('prosess', '')) - 1
                        if 0 <= idx < len(names):
                            nm = str(names[idx]).strip()
                            if nm:
                                self.proc_names[p_key] = nm
            except Exception:
                pass

            # 3) Max Step — teaching_config/{p_key}/max_step
            #    Manage_save 의 \"공정별 영구 설정\" UI 에서 설정한 값.
            try:
                tc = self.refs['teaching_config'].get() or {}
                if isinstance(tc, dict):
                    for p_key in PROC_KEYS:
                        info = tc.get(p_key)
                        if isinstance(info, dict) and 'max_step' in info:
                            try:
                                self.max_steps[p_key] = max(0, int(info['max_step']))
                            except Exception:
                                pass
            except Exception:
                pass

            self._cached_root = root_data
            self.refresh_sig.emit()
        threading.Thread(target=_run, daemon=True).start()

    @Slot()
    def _render(self):
        """_cached_root 를 화면에 그림.
        - 16 필드 모두 QLineEdit (편집 가능)
        - 행마다 [💾 저장] [▶ MOVEJ] [▶ MOVEL] 3 버튼 (팝업 없이 즉시 실행)
        - 사용자가 셀 편집 시 self._dirty 에 표시 → 자동갱신 일시중지"""
        # ── 스크롤 위치 저장 — 자동 갱신 시 사용자가 보던 위치 유지 ──
        saved_outer_h = self.scroll.horizontalScrollBar().value() if hasattr(self, 'scroll') else 0
        saved_outer_v = self.scroll.verticalScrollBar().value()   if hasattr(self, 'scroll') else 0
        saved_inner = {}
        for k, sc in getattr(self, 'proc_inner_scrolls', {}).items():
            saved_inner[k] = (sc.horizontalScrollBar().value(),
                              sc.verticalScrollBar().value())

        # 매 렌더마다 위젯 추적 dict 리셋 (오래된 위젯은 _clear_grid 가 deleteLater)
        self._row_widgets.clear()

        # 현재 페이지의 3개 prosess 만 렌더링 (_build_page_boxes 가 만든 박스들)
        for p_key in self._page_keys():
            if p_key not in self.proc_grids:
                continue   # 페이지 전환 직후 등 예외 상황 안전장치
            grid = self.proc_grids[p_key]
            self._clear_grid(grid)

            # 박스 제목 — "prosess1 · 컵 이동 시작 · Max=5"
            disp = self.proc_names.get(p_key, p_key)
            max_step = int(self.max_steps.get(p_key, 0))
            self.proc_groups[p_key].setTitle(
                f"{p_key}   ·   {disp}   ·   Max = {max_step}")

            # _reload 에서 이미 정규화된 dict 가 들어옴.
            # 만약 다른 경로로 들어와 list 가 섞여있을 가능성도 안전 처리.
            steps = self._normalize_steps((self._cached_root or {}).get(p_key))

            # 헤더 행 — # · 16 필드 · 💾 저장 · MOVEJ · MOVEL
            headers = ["#"] + [f.upper() for f in FIELDS] + ["💾", "MOVEJ", "MOVEL"]
            for c, txt in enumerate(headers):
                lab = QLabel(f"<b>{txt}</b>")
                lab.setAlignment(Qt.AlignCenter)
                lab.setStyleSheet(
                    "background: #2874A6; color: white; padding: 3px;"
                    " font-size: 10px;")
                grid.addWidget(lab, 0, c)

            # 표시할 행 인덱스 — max_step 우선.
            # max_step 이 0(미설정) 이면 DB 에 실제 저장된 인덱스만 사용 (역호환).
            saved_indices = sorted([int(k) for k in steps.keys() if str(k).isdigit()])
            if max_step > 0:
                row_indices = list(range(max_step))
                # max_step 보다 큰 번호로 저장된 데이터가 있다면 같이 보여줌
                # (max 를 줄였을 때 데이터가 안 보이는 혼동 방지)
                for i in saved_indices:
                    if i >= max_step and i not in row_indices:
                        row_indices.append(i)
            else:
                row_indices = saved_indices

            if not row_indices:
                empty = QLabel(
                    "⚠ 저장된 스텝 없음 / Max Step 도 0\n"
                    "   → Manage_save 의 '공정별 영구 설정' 에서 Max 를 설정하세요")
                empty.setStyleSheet("color: #888; padding: 10px; font-size: 11px;")
                empty.setAlignment(Qt.AlignCenter)
                grid.addWidget(empty, 1, 0, 1, len(headers))
                continue

            for row_i, idx in enumerate(row_indices, start=1):
                step_data = steps.get(str(idx)) or {}
                if not isinstance(step_data, dict):
                    step_data = {}
                has_data = bool(step_data)
                # max_step 범위 밖 = "초과 데이터" — 약간 강조
                is_over = (max_step > 0) and (idx >= max_step)

                # 인덱스 셀 — 빈 슬롯/초과 슬롯은 색을 다르게
                idx_lab = QLabel(str(idx))
                idx_lab.setAlignment(Qt.AlignCenter)
                if is_over:
                    idx_lab.setStyleSheet(
                        "background: #FADBD8; color: #922B21; font-weight: bold;"
                        " padding: 3px;")
                elif has_data:
                    idx_lab.setStyleSheet(
                        "background: #D6EAF8; color: #1B4F72; font-weight: bold;"
                        " padding: 3px;")
                else:
                    idx_lab.setStyleSheet(
                        "background: #EAEDED; color: #707B7C; font-weight: bold;"
                        " padding: 3px;")
                grid.addWidget(idx_lab, row_i, 0)

                # 16개 필드 — 모두 편집 가능한 QLineEdit
                row_edits = {}
                for c, field in enumerate(FIELDS, start=1):
                    val = step_data.get(field, step_data.get(field.upper(), ""))
                    text = "" if val is None else str(val)

                    edit = QLineEdit(text)
                    edit.setAlignment(Qt.AlignCenter)
                    edit.setMinimumWidth(50)
                    if not has_data:
                        edit.setStyleSheet(
                            "QLineEdit { background: #F4F6F6; color: #707B7C;"
                            " padding: 2px; font-size: 10px; }"
                            " QLineEdit:focus { background: #FFFFFF; color: #000; }")
                    elif field == "vel":
                        edit.setStyleSheet(
                            "QLineEdit { background: #FCF3CF; padding: 2px; font-size: 10px; }")
                    elif field == "item":
                        edit.setStyleSheet(
                            "QLineEdit { background: #E8DAEF; padding: 2px; font-size: 10px; }")
                    elif field in ("grip", "wait"):
                        edit.setStyleSheet(
                            "QLineEdit { background: #D5F5E3; padding: 2px; font-size: 10px; }")
                    else:
                        edit.setStyleSheet(
                            "QLineEdit { background: #FBFCFC; padding: 2px; font-size: 10px; }")
                    # textEdited 는 사용자 입력만 트리거 (setText 는 안 트리거 → 자동갱신 안전)
                    edit.textEdited.connect(
                        lambda _t, k=p_key, i=idx: self._mark_dirty(k, i))
                    grid.addWidget(edit, row_i, c)
                    row_edits[field] = edit

                # 💾 저장 버튼 — 이 행의 현재 입력값을 DB 에 즉시 저장
                btn_save = QPushButton("💾")
                btn_save.setFixedHeight(26)
                btn_save.setFixedWidth(36)
                btn_save.setToolTip("이 행의 현재 입력값을 DB 에 저장")
                btn_save.setStyleSheet(
                    "QPushButton { background: #F39C12; color: white;"
                    " font-weight: bold; font-size: 11px; }"
                    " QPushButton:hover { background: #E67E22; }")
                btn_save.clicked.connect(
                    lambda chk=False, k=p_key, i=idx: self._on_save_row_clicked(k, i))
                grid.addWidget(btn_save, row_i, len(FIELDS) + 1)

                # _row_widgets 에 edits + idx_lab + btn_save 모두 저장
                # → _mark_dirty 가 시각 강조, _restore_row_style 이 복구할 수 있도록
                self._row_widgets[(p_key, idx)] = {
                    'edits':    row_edits,
                    'idx_lab':  idx_lab,
                    'btn_save': btn_save,
                }

                # MOVEJ 버튼 — 팝업 없이 즉시 실행, 현재 입력값 사용
                btn_j = QPushButton("▶ MOVEJ")
                btn_j.setFixedHeight(26)
                btn_j.setStyleSheet(
                    "QPushButton { background: #27AE60; color: white;"
                    " font-weight: bold; font-size: 10px; }"
                    " QPushButton:hover { background: #1E8449; }")
                btn_j.clicked.connect(
                    lambda chk=False, k=p_key, i=idx: self._on_movej_clicked(k, i))
                grid.addWidget(btn_j, row_i, len(FIELDS) + 2)

                # MOVEL 버튼 — 팝업 없이 즉시 실행, 현재 입력값 사용
                btn_l = QPushButton("▶ MOVEL")
                btn_l.setFixedHeight(26)
                btn_l.setStyleSheet(
                    "QPushButton { background: #2980B9; color: white;"
                    " font-weight: bold; font-size: 10px; }"
                    " QPushButton:hover { background: #1F618D; }")
                btn_l.clicked.connect(
                    lambda chk=False, k=p_key, i=idx: self._on_movel_clicked(k, i))
                grid.addWidget(btn_l, row_i, len(FIELDS) + 3)

        ts = datetime.now().strftime("%H:%M:%S")
        # 현재 페이지의 3 공정 max 만 요약 (전체 40 전부 표시는 너무 김)
        max_summary = "  ".join(
            f"{k}={self.max_steps.get(k, 0)}" for k in self._page_keys())
        self._set_status(
            f"✅ {ts} 갱신  ·  페이지 {self._current_page + 1}/{self._n_pages}  "
            f"·  Max:  {max_summary}")

        # ── 스크롤 위치 복원 — 레이아웃 계산 끝난 뒤 적용해야 하므로 이벤트 루프로 지연 ──
        # QTimer.singleShot(0, ...) 으로 현재 이벤트 처리가 끝난 다음 실행되도록 함
        def _restore():
            try:
                if hasattr(self, 'scroll'):
                    self.scroll.horizontalScrollBar().setValue(saved_outer_h)
                    self.scroll.verticalScrollBar().setValue(saved_outer_v)
                for k, (h, v) in saved_inner.items():
                    sc = self.proc_inner_scrolls.get(k)
                    if sc is not None:
                        sc.horizontalScrollBar().setValue(h)
                        sc.verticalScrollBar().setValue(v)
            except Exception:
                pass
        QTimer.singleShot(0, _restore)

    @staticmethod
    def _clear_grid(grid: QGridLayout):
        while grid.count():
            item = grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.setParent(None)
                w.deleteLater()

    def _set_status(self, msg):
        self.status_lbl.setText(msg)

    # ── 편집 / 저장 ──────────────────────────────────────────────────────
    # 숫자로 저장돼야 하는 필드 (DB 원본 타입과 일치시켜 데이터 무결성 유지).
    # item / grip / wait 는 문자열·정수 혼용 가능 → 자동 추론.
    _NUMERIC_FIELDS = ("j1", "j2", "j3", "j4", "j5", "j6",
                       "x", "y", "z", "a", "b", "c", "vel")

    def _mark_dirty(self, p_key, idx):
        """사용자가 셀을 직접 편집했을 때 호출 — 자동갱신 일시중지 트리거.
        + 행 표시(idx_lab) 와 그 행의 💾 버튼을 시각적으로 강조."""
        if not self._dirty.get((p_key, idx)):
            self._dirty[(p_key, idx)] = True
        # 시각 강조 (이미 표시되어 있어도 idempotent)
        w = self._row_widgets.get((p_key, idx))
        if isinstance(w, dict):
            il = w.get('idx_lab')
            if il is not None:
                il.setStyleSheet(
                    "background: #F5B041; color: #7E5109; font-weight: bold;"
                    " padding: 3px;")
                il.setText(f"✏️ {il.text().lstrip('✏️ ').strip()}")
            bs = w.get('btn_save')
            if bs is not None:
                bs.setStyleSheet(
                    "QPushButton { background: #C0392B; color: white;"
                    " font-weight: bold; font-size: 11px; }"
                    " QPushButton:hover { background: #922B21; }")
        self._update_dirty_counter()

    def _update_dirty_counter(self):
        """헤더의 '모두 저장 (N)' 카운터를 dirty 개수로 갱신."""
        n = sum(1 for v in self._dirty.values() if v)
        if hasattr(self, 'btn_save_all'):
            self.btn_save_all.setText(f"💾 모두 저장 ({n})")
            self.btn_save_all.setEnabled(n > 0)
        if n > 0:
            self._set_status(
                f"✏️  편집 중 {n}개 행  —  💾 모두 저장 또는 행별 💾 클릭")

    @classmethod
    def _coerce_value(cls, field, raw_text):
        """저장 시 문자열을 적절한 타입으로 변환.
        - 빈 문자열 → "" (그대로)
        - 숫자 필드 (j1~j6, x,y,z,a,b,c, vel) → float
        - 기타 (item, grip, wait) → 가능하면 int, 아니면 string"""
        s = (raw_text or "").strip()
        if s == "":
            return ""
        if field in cls._NUMERIC_FIELDS:
            try:
                return float(s)
            except Exception:
                return s   # 숫자 변환 실패 시 원문 유지 (사용자 의도 보존)
        # item/grip/wait — int 시도 후 실패하면 문자열
        try:
            return int(s)
        except Exception:
            try:
                return float(s)
            except Exception:
                return s

    def _read_row(self, p_key, idx, coerce=True):
        """현재 행의 QLineEdit 들에서 값을 읽어 dict 로 반환.
        coerce=True 면 _coerce_value 로 타입 변환 (저장용),
        False 면 그대로 문자열 (이동 명령용 — _to_float 가 어차피 처리)."""
        w = self._row_widgets.get((p_key, idx))
        edits = w.get('edits') if isinstance(w, dict) else w
        if not edits:
            return {}
        if coerce:
            return {f: self._coerce_value(f, e.text()) for f, e in edits.items()}
        return {f: e.text() for f, e in edits.items()}

    def _on_save_row_clicked(self, p_key, idx):
        """💾 클릭 — 이 행의 현재 입력값을 factory_operations/{p_key}/{idx} 에 저장.
        타입 변환 적용 (숫자 필드는 float 로) — DB 원본 타입과 일치."""
        data = self._read_row(p_key, idx, coerce=True)
        if not data:
            self._set_status(f"❌ 저장 실패: {p_key}/{idx} 위젯 없음")
            return

        def _run():
            try:
                self.refs['root'].child(p_key).child(str(idx)).set(data)
                self._dirty[(p_key, idx)] = False
                if p_key not in self._cached_root:
                    self._cached_root[p_key] = {}
                self._cached_root[p_key][str(idx)] = data
                ts = datetime.now().strftime("%H:%M:%S")
                self._set_status(f"✅ {ts} 저장 완료 — {p_key}/{idx}")
                # UI 시각 복원
                QTimer.singleShot(0, lambda: self._restore_row_style(p_key, idx))
                QTimer.singleShot(0, self._update_dirty_counter)
            except Exception as e:
                self._set_status(f"❌ 저장 실패 ({p_key}/{idx}): {e}")
        threading.Thread(target=_run, daemon=True).start()

    def _save_all_dirty(self):
        """💾 모두 저장 — 편집 중인 모든 행을 한꺼번에 DB 에 저장."""
        targets = [k for k, v in self._dirty.items() if v]
        if not targets:
            self._set_status("저장할 편집 사항 없음")
            return
        self._set_status(f"💾 일괄 저장 시작 — {len(targets)}개 행…")

        def _run():
            ok, fail = 0, 0
            errors = []
            for p_key, idx in targets:
                try:
                    data = self._read_row(p_key, idx, coerce=True)
                    if not data:
                        continue
                    self.refs['root'].child(p_key).child(str(idx)).set(data)
                    self._dirty[(p_key, idx)] = False
                    if p_key not in self._cached_root:
                        self._cached_root[p_key] = {}
                    self._cached_root[p_key][str(idx)] = data
                    ok += 1
                    QTimer.singleShot(0, lambda k=p_key, i=idx: self._restore_row_style(k, i))
                except Exception as e:
                    fail += 1
                    errors.append(f"{p_key}/{idx}: {e}")
            ts = datetime.now().strftime("%H:%M:%S")
            if fail:
                self._set_status(
                    f"⚠ {ts} 일괄 저장 — 성공 {ok}, 실패 {fail}  ({errors[0] if errors else ''})")
            else:
                self._set_status(f"✅ {ts} 일괄 저장 완료 — {ok}개 행")
            QTimer.singleShot(0, self._update_dirty_counter)
        threading.Thread(target=_run, daemon=True).start()

    def _restore_row_style(self, p_key, idx):
        """저장 후 idx_lab / btn_save 의 시각 강조를 원래대로 복구."""
        w = self._row_widgets.get((p_key, idx))
        if not isinstance(w, dict):
            return
        il = w.get('idx_lab')
        if il is not None:
            il.setText(il.text().replace("✏️ ", ""))
            # 기본 파란 배경 (데이터 있는 행)으로 복원
            il.setStyleSheet(
                "background: #D6EAF8; color: #1B4F72; font-weight: bold;"
                " padding: 3px;")
        bs = w.get('btn_save')
        if bs is not None:
            bs.setStyleSheet(
                "QPushButton { background: #F39C12; color: white;"
                " font-weight: bold; font-size: 11px; }"
                " QPushButton:hover { background: #E67E22; }")

    # ── MOVEJ / MOVEL 핸들러 (팝업 없이 즉시 실행) ──────────────────────────
    @staticmethod
    def _to_float(v, default=0.0):
        try:
            return float(v)
        except Exception:
            return default

    def _resolve_speed(self, step_data):
        v = self._to_float(step_data.get("vel"), DEFAULT_VEL)
        if v <= 0:
            v = DEFAULT_VEL
        return v, v   # vel, acc 동일

    def _on_movej_clicked(self, p_key, idx):
        """팝업 없이 즉시 실행. 현재 입력 박스의 값을 사용 (편집 중인 값도 그대로 반영).

        🔍 진단 모드 — UI 의 \"swap 모드\" 콤보박스 선택에 따라 j 값을 변형 후 movej:
            • none      — 그대로 사용 (DB 값 = posj 인자)
            • j3↔j4     — 인덱스 2↔3 swap
            • j2↔j3     — 인덱스 1↔2 swap
            • all_neg   — 모든 값에 -1 곱 (부호 반전 테스트)
            • j3_neg    — J3 만 부호 반전
        사용자가 어느 모드에서 정확히 동작하는지 확인 → 진짜 원인 파악.
        """
        step = self._read_row(p_key, idx)
        joints = [self._to_float(step.get(j)) for j in ("j1", "j2", "j3", "j4", "j5", "j6")]

        # ── 진단용 변형 적용 ──
        mode = self.swap_mode.currentText() if hasattr(self, 'swap_mode') else "none"
        joints_orig = list(joints)
        if mode == "j3↔j4":
            joints[2], joints[3] = joints[3], joints[2]
        elif mode == "j2↔j3":
            joints[1], joints[2] = joints[2], joints[1]
        elif mode == "all_neg":
            joints = [-v for v in joints]
        elif mode == "j3_neg":
            joints[2] = -joints[2]

        vel, acc = self._resolve_speed(step)

        # ── 콘솔 + 상태바 진단 로그 ──
        msg = (f"▶ MOVEJ {p_key}/{idx}  swap={mode}\n"
               f"  DB 원본       : {joints_orig}\n"
               f"  movej 에 전달  : {joints}\n"
               f"  vel={vel}  acc={acc}")
        print(msg)
        self._set_status(f"▶ MOVEJ {p_key}/{idx}  swap={mode}  → {joints}")

        threading.Thread(
            target=self._do_movej, args=(p_key, idx, joints, vel, acc), daemon=True
        ).start()

    def _on_movel_clicked(self, p_key, idx):
        """팝업 없이 즉시 실행. 현재 입력 박스의 값을 사용 (편집 중인 값도 그대로 반영)."""
        step = self._read_row(p_key, idx)
        pose = [self._to_float(step.get(c)) for c in ("x", "y", "z", "a", "b", "c")]
        vel, acc = self._resolve_speed(step)
        threading.Thread(
            target=self._do_movel, args=(p_key, idx, pose, vel, acc), daemon=True
        ).start()

    def _do_movej(self, p_key, idx, joints, vel, acc):
        try:
            from DSR_ROBOT2 import movej, posj
            self._set_status(f"▶ MOVEJ {p_key}/{idx}  vel={vel}  acc={acc}  joints={joints}")
            movej(posj(joints), vel=vel, acc=acc)
            self._set_status(f"✅ MOVEJ 완료 — {p_key}/{idx}")
        except Exception as e:
            self._set_status(f"❌ MOVEJ 실패: {e}")

    def _do_movel(self, p_key, idx, pose, vel, acc):
        try:
            from DSR_ROBOT2 import movel, posx, set_ref_coord, DR_BASE
            try:
                set_ref_coord(DR_BASE)
            except Exception:
                pass
            self._set_status(f"▶ MOVEL {p_key}/{idx}  vel={vel}  acc={acc}  pose={pose}")
            movel(posx(pose), vel=vel, acc=acc)
            self._set_status(f"✅ MOVEL 완료 — {p_key}/{idx}")
        except Exception as e:
            self._set_status(f"❌ MOVEL 실패: {e}")


# ─── main ────────────────────────────────────────────────────────────────────
def main():
    rclpy.init()
    node = rclpy.create_node('manage2_codi_all', namespace=ROBOT_ID)
    DR_init.__dsr__node = node

    # DSR2 service client 가 노드를 잡을 시간 확보
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    app = QApplication(sys.argv)

    # standalone 실행 — QMainWindow 로 감싸서 단독 창으로 띄움
    win = QMainWindow()
    win.setWindowTitle("📐 좌표 뷰어 — 전체 공정 1~40")
    win.resize(1750, 900)   # 전체 40 공정은 가로 스크롤로 확인
    win.setCentralWidget(CodiAllUI())
    win.show()

    try:
        sys.exit(app.exec())
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
