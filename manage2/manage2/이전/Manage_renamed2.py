"""Manage_renamed2.py — 엑셀 복사·붙여넣기로 공정 step 좌표/이름 일괄 입력 UI

각 공정(prosess1~40) 의 step 좌표·속도·이름(item) 을 표 형태로 편집.
엑셀에서 셀 범위를 복사 (Ctrl+C) 하면 클립보드에 TSV (탭 구분) 형식으로 들어가는데,
이 화면의 표에서 Ctrl+V 로 붙여넣으면 시작 셀부터 자동 분배.

저장 시:
  factory_operations/prosess{N}/{idx} 에 update() 사용 → j1~j6 / grip / wait 보존,
  x · y · z · a · b · c · vel · item(이름) 만 갱신.

사용법:
    python3 Manage_renamed2.py
    또는  ros2 run manage2 manage_renamed2
"""
import os
import sys
import threading
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db, _apps

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QComboBox, QGroupBox, QTableWidget,
    QTableWidgetItem, QSpinBox, QPlainTextEdit, QMessageBox,
)
from PySide6.QtCore import Qt, QTimer, Signal, Slot
from PySide6.QtGui import QKeySequence

# ─── 환경 설정 ───────────────────────────────────────────────────────────────
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
JSON_KEY  = os.path.join(_THIS_DIR, 'config', 'serviceAccountKey.json')
DB_URL    = 'https://bingsu-robot-8ee64-default-rtdb.asia-southeast1.firebasedatabase.app'

# 표시·저장할 컬럼 (j1~j6, grip, wait 는 이 화면에서 다루지 않음 — 다른 UI 가 관리)
COLS = [
    ("step",  60,  False),  # 인덱스 (사용자 1-based 표시) - 읽기전용
    ("이름",  220, True),   # item 필드 (= step 이름)
    ("x",     90,  True),
    ("y",     90,  True),
    ("z",     90,  True),
    ("a",     90,  True),
    ("b",     90,  True),
    ("c",     90,  True),
    ("vel",   70,  True),
]
# Firebase 필드명 매핑 (사용자 라벨 → DB 키)
FIELD_KEY = {"이름": "item"}

PROC_KEYS = [f"prosess{i}" for i in range(1, 41)]


# ─── Firebase ────────────────────────────────────────────────────────────────
def init_firebase():
    if not _apps:
        if not os.path.exists(JSON_KEY):
            raise FileNotFoundError(f"Firebase 키 없음: {JSON_KEY}")
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY), {'databaseURL': DB_URL})
        print(f"🔥 Firebase 연결 (Manage_renamed2)")
    return db.reference('factory_operations')


# ─── 엑셀 복붙 지원 테이블 ──────────────────────────────────────────────────
class PasteableTableWidget(QTableWidget):
    """Ctrl+V 로 클립보드 TSV 를 시작 셀부터 분배.
    Ctrl+C 로 선택 영역을 TSV 로 클립보드에 복사 (엑셀로 거꾸로 붙여넣기 가능)."""

    def keyPressEvent(self, event):
        if event.matches(QKeySequence.Paste):
            self._paste_from_clipboard()
            return
        if event.matches(QKeySequence.Copy):
            self._copy_to_clipboard()
            return
        super().keyPressEvent(event)

    def _paste_from_clipboard(self):
        text = QApplication.clipboard().text()
        if not text:
            return
        rows = text.rstrip('\r\n').replace('\r\n', '\n').replace('\r', '\n').split('\n')
        start_r = max(self.currentRow(), 0)
        start_c = max(self.currentColumn(), 1)   # step 컬럼(0) 은 읽기전용 → 최소 1
        # 필요 시 행 자동 확장 (단, 합리적 한도 1000)
        needed_rows = start_r + len(rows)
        if needed_rows > self.rowCount():
            self.setRowCount(min(needed_rows, 1000))
            self._refresh_step_index_column()
        for r_off, row_text in enumerate(rows):
            for c_off, val in enumerate(row_text.split('\t')):
                r, c = start_r + r_off, start_c + c_off
                if r >= self.rowCount() or c >= self.columnCount():
                    continue
                if c == 0:   # step 컬럼은 자동
                    continue
                item = self.item(r, c) or QTableWidgetItem()
                item.setText(val.strip())
                self.setItem(r, c, item)

    def _copy_to_clipboard(self):
        sel = self.selectedRanges()
        if not sel:
            return
        rng = sel[0]
        rows_out = []
        for r in range(rng.topRow(), rng.bottomRow() + 1):
            row_vals = []
            for c in range(rng.leftColumn(), rng.rightColumn() + 1):
                item = self.item(r, c)
                row_vals.append(item.text() if item else "")
            rows_out.append('\t'.join(row_vals))
        QApplication.clipboard().setText('\n'.join(rows_out))

    def _refresh_step_index_column(self):
        """0번 컬럼(step) 을 1-based 인덱스로 채움 + 읽기전용."""
        for r in range(self.rowCount()):
            it = QTableWidgetItem(str(r + 1))
            it.setFlags(it.flags() & ~Qt.ItemIsEditable)
            it.setTextAlignment(Qt.AlignCenter)
            self.setItem(r, 0, it)


# ─── 메인 UI ────────────────────────────────────────────────────────────────
class Renamed2UI(QWidget):
    """공정 step 좌표/이름 일괄 편집 — 엑셀 복사·붙여넣기 지원."""

    # 백그라운드 스레드 → 메인 스레드 시그널 (QTimer.singleShot 대신 사용)
    # PySide6 에서 백그라운드 스레드의 singleShot 은 event loop 없는 스레드에 큐잉되어
    # 실행 안 됨 → Signal/Slot 으로 교체.
    db_loaded_sig  = Signal(str, dict)   # (p_key, steps_dict)
    log_sig        = Signal(str)
    status_sig     = Signal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.root_ref = init_firebase()
        self._build_ui()
        # 시그널 연결 (메인 스레드에서 슬롯 실행 보장)
        self.db_loaded_sig.connect(self._apply_loaded_data)
        self.log_sig.connect(self._log)
        self.status_sig.connect(self._set_status)
        # 초기 공정 = prosess1
        self._on_proc_changed(0)

    def _build_ui(self):
        outer = QVBoxLayout(self)

        # 헤더
        header = QLabel(
            "📋 공정 step 좌표/이름 일괄 입력 — 엑셀에서 복사 후 표에 Ctrl+V 붙여넣기")
        header.setStyleSheet(
            "font-size: 15px; font-weight: bold; color: white;"
            " background: #1F4E79; padding: 10px;")
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        # 공정 선택 + 행 수 + 버튼
        bar = QHBoxLayout()
        bar.addWidget(QLabel("공정 선택:"))
        self.proc_combo = QComboBox()
        self.proc_combo.addItems(PROC_KEYS)
        self.proc_combo.setStyleSheet("font-weight: bold; padding: 4px 8px;")
        self.proc_combo.currentIndexChanged.connect(self._on_proc_changed)
        bar.addWidget(self.proc_combo)

        bar.addSpacing(20)
        bar.addWidget(QLabel("행 수:"))
        self.row_spin = QSpinBox()
        self.row_spin.setRange(1, 200)
        self.row_spin.setValue(20)
        self.row_spin.setFixedWidth(70)
        self.row_spin.valueChanged.connect(self._on_row_count_changed)
        bar.addWidget(self.row_spin)

        bar.addStretch(1)

        self.btn_clear = QPushButton("🗑 표 초기화")
        self.btn_clear.setFixedHeight(30)
        self.btn_clear.setStyleSheet(
            "QPushButton { background: #BDC3C7; color: #2C3E50; font-weight: bold;"
            " padding: 4px 12px; }"
            " QPushButton:hover { background: #95A5A6; }")
        self.btn_clear.clicked.connect(self._clear_table)
        bar.addWidget(self.btn_clear)

        self.btn_load = QPushButton("📥 DB → 표 불러오기")
        self.btn_load.setFixedHeight(30)
        self.btn_load.setStyleSheet(
            "QPushButton { background: #2874A6; color: white; font-weight: bold;"
            " padding: 4px 12px; }"
            " QPushButton:hover { background: #1B4F72; }")
        self.btn_load.clicked.connect(self._reload_from_db)
        bar.addWidget(self.btn_load)

        self.btn_save = QPushButton("💾 표 → DB 저장")
        self.btn_save.setFixedHeight(30)
        self.btn_save.setStyleSheet(
            "QPushButton { background: #C0392B; color: white; font-weight: bold;"
            " padding: 4px 12px; font-size: 13px; }"
            " QPushButton:hover { background: #922B21; }")
        self.btn_save.clicked.connect(self._save_to_db)
        bar.addWidget(self.btn_save)

        # 전체 DB 백업 (Excel) — 클릭 시 backup_codi/backup_codi{N}.xlsx 자동 생성
        self.btn_backup = QPushButton("📦 전체 DB → Excel 백업")
        self.btn_backup.setFixedHeight(30)
        self.btn_backup.setToolTip(
            "factory_operations/prosess1~40 의 모든 step 좌표를\n"
            "backup_codi/backup_codi{N}.xlsx 로 저장 (자동 번호).\n"
            "공정마다 별도 시트, 모든 필드(j1~j6, x,y,z,a,b,c, vel, grip, wait, item) 포함.")
        self.btn_backup.setStyleSheet(
            "QPushButton { background: #7D3C98; color: white; font-weight: bold;"
            " padding: 4px 12px; font-size: 12px; }"
            " QPushButton:hover { background: #5B2C6F; }")
        self.btn_backup.clicked.connect(self._backup_db_to_excel)
        bar.addWidget(self.btn_backup)
        outer.addLayout(bar)

        # 안내문
        hint = QLabel(
            "📖 엑셀에서 셀 범위 복사(Ctrl+C) → 표의 시작 셀 클릭 → Ctrl+V 붙여넣기.\n"
            "    엑셀 컬럼 순서는 [이름, x, y, z, a, b, c, vel] 권장. step 컬럼(맨 왼쪽)은 자동.\n"
            "    저장 시 j1~j6 / grip / wait 는 기존 DB 값을 보존하고 위 8개 필드만 갱신함.")
        hint.setStyleSheet(
            "color: #555; font-size: 11px; padding: 6px;"
            " background: #FCF3CF; border-left: 4px solid #F39C12;")
        outer.addWidget(hint)

        # 메인 테이블
        self.table = PasteableTableWidget(self.row_spin.value(), len(COLS))
        self.table.setHorizontalHeaderLabels([c[0] for c in COLS])
        for i, (_, w, editable) in enumerate(COLS):
            self.table.setColumnWidth(i, w)
        self.table.horizontalHeader().setStretchLastSection(False)
        self.table.verticalHeader().setVisible(False)
        self.table._refresh_step_index_column()
        outer.addWidget(self.table, stretch=1)

        # 로그
        log_box = QGroupBox("📋 작업 로그")
        log_lay = QVBoxLayout(log_box)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(120)
        self.log.setStyleSheet(
            "background: #263238; color: #80CBC4;"
            " font-family: Consolas; font-size: 11px;")
        log_lay.addWidget(self.log)
        outer.addWidget(log_box)

        # 상태바
        self.status_lbl = QLabel("대기 중")
        self.status_lbl.setStyleSheet(
            "background: #ECF0F1; color: #2C3E50; padding: 6px;"
            " font-family: Consolas; font-size: 11px;")
        outer.addWidget(self.status_lbl)

    # ── 이벤트 핸들러 ──────────────────────────────────────────────────────
    def _on_proc_changed(self, idx):
        p_key = PROC_KEYS[idx] if 0 <= idx < len(PROC_KEYS) else "prosess1"
        self._set_status(f"📁 공정 변경: {p_key} — '📥 DB → 표 불러오기' 로 기존 데이터 가져오기")

    def _on_row_count_changed(self, n):
        self.table.setRowCount(n)
        self.table._refresh_step_index_column()

    def _clear_table(self):
        n = self.table.rowCount()
        for r in range(n):
            for c in range(1, self.table.columnCount()):  # step 컬럼은 유지
                item = self.table.item(r, c)
                if item:
                    item.setText("")
        self._log("🗑 표 초기화 (DB 변경 없음)")

    # ── DB ↔ 표 ───────────────────────────────────────────────────────────
    def _current_p_key(self):
        return self.proc_combo.currentText()

    def _reload_from_db(self):
        """버튼 클릭 → 백그라운드에서 DB 읽기 → 메인 스레드에서 표 업데이트.
        Qt 위젯 조작은 반드시 메인 스레드에서 해야 함 (안 그러면 segfault)."""
        p_key = self._current_p_key()
        # 즉시 사용자 피드백 (스레드 시작했다는 것)
        self._log(f"📡 {p_key} DB fetch 시작…")
        self._set_status(f"📡 {p_key} 불러오는 중…")

        def _run():
            try:
                raw = self.root_ref.child(p_key).get()
                kind = type(raw).__name__
                count = len(raw) if hasattr(raw, '__len__') else 0
                self.log_sig.emit(f"📡 응답: type={kind}, len={count}")

                if isinstance(raw, list):
                    steps = {str(i): v for i, v in enumerate(raw) if v is not None}
                elif isinstance(raw, dict):
                    steps = {str(k): v for k, v in raw.items()}
                else:
                    steps = {}

                if not steps:
                    self.log_sig.emit(
                        f"⚠ {p_key} 에 저장된 step 이 없습니다 (또는 경로가 비어있음)")
                    self.status_sig.emit(f"⚠ {p_key} 비어있음")
                    return

                # 메인 스레드 슬롯 호출 — Signal 로 안전 디스패치
                self.db_loaded_sig.emit(p_key, steps)
            except Exception as e:
                err = repr(e)
                self.log_sig.emit(f"❌ DB 로드 예외: {err}")
                self.status_sig.emit(f"❌ DB 로드 실패")
        threading.Thread(target=_run, daemon=True).start()

    @Slot(str, dict)
    def _apply_loaded_data(self, p_key, steps):
        """메인 스레드 슬롯 — DB 에서 받은 step 들을 표에 반영.
        QTableWidget / QSpinBox 조작은 여기서만 수행해야 함."""
        try:
            indices = sorted(int(k) for k in steps.keys() if str(k).isdigit())
        except Exception as e:
            self._log(f"❌ 인덱스 정규화 실패: {e}")
            return
        max_idx = max(indices) if indices else -1
        need_rows = max(self.row_spin.value(), max_idx + 1)
        if need_rows != self.row_spin.value():
            self.row_spin.setValue(need_rows)
            QApplication.processEvents()   # setRowCount 가 즉시 반영되게

        n_filled = 0
        for r in range(self.table.rowCount()):
            data = steps.get(str(r))
            if not isinstance(data, dict):
                # 빈 행 — 1번 컬럼 이후 비우기
                for c_off in range(1, self.table.columnCount()):
                    it = self.table.item(r, c_off)
                    if it is not None:
                        it.setText("")
                continue
            n_filled += 1
            for c_off, (col_name, _, _) in enumerate(COLS):
                if c_off == 0:
                    continue
                db_key = FIELD_KEY.get(col_name, col_name)
                # 키 매칭 — 소문자/대문자/원문 순서로 시도
                v = data.get(db_key)
                if v is None:
                    v = data.get(db_key.upper())
                if v is None:
                    v = data.get(db_key.lower())
                text = "" if v is None else str(v)
                it = self.table.item(r, c_off)
                if it is None:
                    it = QTableWidgetItem(text)
                    self.table.setItem(r, c_off, it)
                else:
                    it.setText(text)
        self.table.viewport().update()   # 강제 repaint
        ts = datetime.now().strftime("%H:%M:%S")
        self._log(f"📥 {ts} {p_key} 표 로드 완료 — {n_filled} 행 채움 (전체 {self.table.rowCount()}행)")
        self._set_status(f"✅ {p_key} 로드 완료 ({n_filled} 행)")

    def _save_to_db(self):
        """버튼 클릭 (메인 스레드) → 표 읽기는 여기서, DB 쓰기는 백그라운드.
        표/스핀박스 접근은 모두 이 함수 안에서 끝나고, 스레드는 순수 I/O 만 함."""
        p_key = self._current_p_key()
        # ── 메인 스레드에서 표 → 페이로드 변환 (위젯 접근 안전) ──
        rows_payload = {}
        n_filled = 0
        skip_warnings = []
        for r in range(self.table.rowCount()):
            row_data = {}
            has_any = False
            for c_off, (col_name, _, editable) in enumerate(COLS):
                if not editable:
                    continue
                it = self.table.item(r, c_off)
                txt = it.text().strip() if it else ""
                if txt == "":
                    continue
                has_any = True
                db_key = FIELD_KEY.get(col_name, col_name)
                if db_key in ("x", "y", "z", "a", "b", "c", "vel"):
                    try:
                        row_data[db_key] = float(txt)
                    except ValueError:
                        skip_warnings.append(
                            f"⚠ 행 {r+1}, {col_name}: 숫자 아님 ({txt!r}) — 건너뜀")
                        continue
                else:
                    row_data[db_key] = txt
            if has_any:
                rows_payload[str(r)] = row_data
                n_filled += 1

        for w in skip_warnings:
            self._log(w)

        if not rows_payload:
            QMessageBox.information(self, "저장 안 됨", "입력된 행이 없습니다.")
            return

        msg = (f"공정 {p_key} 의 step {n_filled}개를 DB에 update 합니다.\n\n"
               f"• 갱신 필드: x, y, z, a, b, c, vel, item(이름)\n"
               f"• 보존 필드: j1~j6, grip, wait (기존 값 유지)\n\n"
               f"진행하시겠습니까?")
        if QMessageBox.question(self, "DB 저장 확인", msg,
                                QMessageBox.Yes | QMessageBox.No) != QMessageBox.Yes:
            return

        # ── 백그라운드 DB 쓰기 (위젯 접근 없음, UI 업데이트는 Signal 로) ──
        def _run():
            ok, fail = 0, 0
            errors = []
            for idx_str, payload in rows_payload.items():
                try:
                    self.root_ref.child(p_key).child(idx_str).update(payload)
                    ok += 1
                except Exception as e:
                    fail += 1
                    errors.append(f"{idx_str}: {e}")
            ts = datetime.now().strftime("%H:%M:%S")
            for err in errors:
                self.log_sig.emit(f"❌ {p_key}/{err}")
            self.log_sig.emit(f"💾 {ts} {p_key} 저장 완료 — 성공 {ok} / 실패 {fail}")
            self.status_sig.emit(
                f"✅ {ts} {p_key} 저장 — 성공 {ok}개" + (f" / 실패 {fail}" if fail else ""))
        threading.Thread(target=_run, daemon=True).start()

    # ── 전체 DB Excel 백업 ────────────────────────────────────────────────
    def _backup_db_to_excel(self):
        """factory_operations/prosess1~40 전부를 backup_codi/backup_codi{N}.xlsx 로 저장.
        공정마다 별도 시트 — step / item(이름) / j1~j6 / x,y,z,a,b,c / vel / grip / wait."""
        backup_dir = os.path.join(_THIS_DIR, 'backup_codi')
        os.makedirs(backup_dir, exist_ok=True)

        # 다음 번호 결정 (backup_codi1, 2, 3, ... 중 최대 + 1)
        existing_nums = []
        for fn in os.listdir(backup_dir):
            if fn.startswith('backup_codi') and fn.endswith('.xlsx'):
                base = fn[len('backup_codi'):-len('.xlsx')]
                try:
                    existing_nums.append(int(base))
                except ValueError:
                    pass
        next_n = (max(existing_nums) + 1) if existing_nums else 1
        out_path = os.path.join(backup_dir, f'backup_codi{next_n}.xlsx')

        self._log(f"📦 전체 백업 시작 → backup_codi{next_n}.xlsx (40공정 fetch)")
        self._set_status(f"📦 백업 중… backup_codi{next_n}.xlsx")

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
                              'j1', 'j2', 'j3', 'j4', 'j5', 'j6',
                              'x', 'y', 'z', 'a', 'b', 'c',
                              'vel', 'grip', 'wait']

                NAVY    = "1F4E79"
                LIGHT   = "DDEBF7"
                hdr_font = Font(bold=True, color="FFFFFF", size=11)
                hdr_fill = PatternFill("solid", fgColor=NAVY)
                center   = Alignment(horizontal="center", vertical="center")
                thin     = Side(border_style="thin", color="BBBBBB")
                border   = Border(left=thin, right=thin, top=thin, bottom=thin)

                wb = Workbook()
                wb.remove(wb.active)   # 기본 빈 시트 제거

                total_steps = 0
                non_empty_procs = 0
                for p_key in PROC_KEYS:
                    raw = self.root_ref.child(p_key).get()
                    if isinstance(raw, list):
                        steps = {str(i): v for i, v in enumerate(raw) if v is not None}
                    elif isinstance(raw, dict):
                        steps = {str(k): v for k, v in raw.items()}
                    else:
                        steps = {}

                    ws = wb.create_sheet(title=p_key)

                    # 헤더 행
                    for c_off, h in enumerate(FIELD_HEADERS, 1):
                        cell = ws.cell(row=1, column=c_off, value=h)
                        cell.font = hdr_font
                        cell.fill = hdr_fill
                        cell.alignment = center
                        cell.border = border

                    # 데이터 행
                    indices = sorted(int(k) for k in steps.keys() if str(k).isdigit())
                    for r_off, idx in enumerate(indices, 2):
                        data = steps.get(str(idx))
                        if not isinstance(data, dict):
                            continue
                        # step 컬럼 (1-indexed)
                        c_step = ws.cell(row=r_off, column=1, value=idx + 1)
                        c_step.alignment = center
                        c_step.border = border
                        # 나머지 필드
                        for c_off, key in enumerate(FIELD_KEYS[1:], 2):
                            v = data.get(key, data.get(key.upper(), ""))
                            if v is None:
                                v = ""
                            # 숫자 필드는 float 으로 (DB 가 string 으로 저장한 경우 보정)
                            if key in ('j1', 'j2', 'j3', 'j4', 'j5', 'j6',
                                       'x', 'y', 'z', 'a', 'b', 'c', 'vel'):
                                try:
                                    cell = ws.cell(row=r_off, column=c_off, value=float(v) if v != "" else None)
                                    cell.number_format = "0.00"
                                except (ValueError, TypeError):
                                    cell = ws.cell(row=r_off, column=c_off, value=str(v))
                            else:
                                cell = ws.cell(row=r_off, column=c_off, value=str(v))
                            cell.alignment = center
                            cell.border = border
                        # 짝수 행 줄무늬
                        if r_off % 2 == 0:
                            for c_off in range(1, len(FIELD_HEADERS) + 1):
                                ws.cell(row=r_off, column=c_off).fill = PatternFill(
                                    "solid", fgColor=LIGHT)

                    # 컬럼 너비
                    widths = [7, 18,  9, 9, 9, 9, 9, 9,  10, 10, 10, 9, 9, 9,  8, 7, 7]
                    for i, w in enumerate(widths, 1):
                        ws.column_dimensions[get_column_letter(i)].width = w
                    ws.freeze_panes = "B2"

                    if indices:
                        non_empty_procs += 1
                        total_steps += len(indices)

                # 모든 공정이 비어있으면 알림 시트
                if not wb.sheetnames:
                    ws = wb.create_sheet(title="empty")
                    ws.cell(row=1, column=1, value="저장된 step 이 하나도 없습니다")

                wb.save(out_path)
                self.log_sig.emit(
                    f"✅ 백업 완료: backup_codi/backup_codi{next_n}.xlsx  "
                    f"({non_empty_procs}/{len(PROC_KEYS)}공정, 총 {total_steps} step)")
                self.status_sig.emit(
                    f"✅ 백업 완료 → backup_codi{next_n}.xlsx ({non_empty_procs}공정)")
            except Exception as e:
                self.log_sig.emit(f"❌ 백업 실패: {e!r}")
                self.status_sig.emit("❌ 백업 실패")
        threading.Thread(target=_run, daemon=True).start()

    # ── 헬퍼 (Signal 로 호출됨 → 메인 스레드 보장) ────────────────────────
    @Slot(str)
    def _log(self, text):
        ts = datetime.now().strftime("%H:%M:%S")
        self.log.appendPlainText(f"[{ts}] {text}")

    @Slot(str)
    def _set_status(self, msg):
        self.status_lbl.setText(msg)


# ─── 진입점 ──────────────────────────────────────────────────────────────────
def main():
    app = QApplication(sys.argv)
    win = QMainWindow()
    win.setWindowTitle("📋 공정 step 일괄 입력 (엑셀 복붙)")
    win.resize(1280, 760)
    win.setCentralWidget(Renamed2UI())
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
