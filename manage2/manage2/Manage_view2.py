"""
Manage_view2.py — manage2/ 폴더의 Python 파일을 여는 버튼을 자동 생성하는 UI

- manage2/ 폴더 안의 .py 파일 목록을 스캔하여 각 파일마다 버튼을 자동 생성한다.
- 파일이 새로 생성/삭제되면 QFileSystemWatcher 가 감지하여 버튼 목록을 자동 갱신한다.
- 버튼 클릭 시 해당 파일을 실행(subprocess) 한다.
- 우클릭 메뉴로 "편집기로 열기 / 폴더 열기" 도 가능하다.
"""

import os
import sys
import subprocess

from PySide6.QtCore import Qt, QFileSystemWatcher, QTimer
from PySide6.QtGui import QFont, QAction
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QPushButton, QLabel,
    QVBoxLayout, QHBoxLayout, QGridLayout, QScrollArea, QFrame,
    QMessageBox, QMenu,
)

# ── 경로 설정 ──────────────────────────────────────────────────────────────────
_THIS_FILE = os.path.abspath(__file__)
TARGET_DIR = os.path.dirname(_THIS_FILE)  # manage2/ 폴더
BUTTONS_PER_ROW = 3


class ManageFileLauncherUI(QMainWindow):
    """manage2/ 폴더의 Python 파일을 실행하는 런처 UI."""

    def __init__(self):
        super().__init__()
        self.setWindowTitle("📂 manage2 파일 실행기 — Manage View 2")
        self.resize(960, 720)
        self.setFont(QFont("NanumGothic", 10))

        self._processes = []  # 실행 중인 프로세스 핸들 보관

        self._build_ui()
        self._setup_watcher()
        self.refresh_buttons()

    # ── UI 구성 ───────────────────────────────────────────────────────────────
    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(12)

        # 헤더
        header = QHBoxLayout()
        title = QLabel("📂 manage2 폴더 파일 실행")
        title.setStyleSheet("font-size: 18px; font-weight: bold;")
        header.addWidget(title)
        header.addStretch()

        refresh_btn = QPushButton("🔄 새로고침")
        refresh_btn.setFixedHeight(34)
        refresh_btn.clicked.connect(self.refresh_buttons)
        header.addWidget(refresh_btn)
        root.addLayout(header)

        # 경로 표시
        self.path_label = QLabel(f"경로: {TARGET_DIR}")
        self.path_label.setStyleSheet("color: #555; font-size: 11px;")
        root.addWidget(self.path_label)

        # 구분선
        line = QFrame()
        line.setFrameShape(QFrame.HLine)
        line.setFrameShadow(QFrame.Sunken)
        root.addWidget(line)

        # 버튼 스크롤 영역
        self.scroll = QScrollArea()
        self.scroll.setWidgetResizable(True)
        root.addWidget(self.scroll, 1)

        self.button_container = QWidget()
        self.button_grid = QGridLayout(self.button_container)
        self.button_grid.setSpacing(10)
        self.button_grid.setAlignment(Qt.AlignTop)
        self.scroll.setWidget(self.button_container)

        # 상태바
        self.status = QLabel("")
        self.status.setStyleSheet("color: #2874A6; font-size: 11px;")
        root.addWidget(self.status)

    # ── 파일 시스템 감시 ──────────────────────────────────────────────────────
    def _setup_watcher(self):
        self.watcher = QFileSystemWatcher(self)
        if os.path.isdir(TARGET_DIR):
            self.watcher.addPath(TARGET_DIR)

        # 파일 변경 이벤트가 짧은 시간에 여러 번 발생할 수 있어 디바운스 처리
        self._refresh_timer = QTimer(self)
        self._refresh_timer.setSingleShot(True)
        self._refresh_timer.setInterval(300)
        self._refresh_timer.timeout.connect(self.refresh_buttons)

        self.watcher.directoryChanged.connect(lambda _p: self._refresh_timer.start())

    # ── 버튼 갱신 ─────────────────────────────────────────────────────────────
    def refresh_buttons(self):
        # 기존 버튼 제거
        while self.button_grid.count():
            item = self.button_grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.deleteLater()

        if not os.path.isdir(TARGET_DIR):
            empty = QLabel(f"⚠️ 폴더를 찾을 수 없습니다:\n{TARGET_DIR}")
            empty.setAlignment(Qt.AlignCenter)
            empty.setStyleSheet("color: #C0392B; padding: 30px;")
            self.button_grid.addWidget(empty, 0, 0)
            self.status.setText("폴더 없음")
            return

        # .py 파일 목록 — 자기 자신과 __init__ 류는 제외
        self_name = os.path.basename(_THIS_FILE)
        files = sorted(
            [
                f for f in os.listdir(TARGET_DIR)
                if f.endswith(".py")
                and not f.startswith("__")
                and f != self_name
                and os.path.isfile(os.path.join(TARGET_DIR, f))
            ],
            key=self._natural_key,
        )

        if not files:
            empty = QLabel("📭 폴더에 .py 파일이 없습니다.")
            empty.setAlignment(Qt.AlignCenter)
            empty.setStyleSheet("color: #888; padding: 30px;")
            self.button_grid.addWidget(empty, 0, 0)
            self.status.setText("파일 없음")
            return

        for idx, fname in enumerate(files):
            btn = self._make_file_button(fname)
            r, c = divmod(idx, BUTTONS_PER_ROW)
            self.button_grid.addWidget(btn, r, c)

        self.status.setText(f"✅ {len(files)}개 파일 감지됨 — 새 파일 추가 시 자동 갱신")

    @staticmethod
    def _natural_key(name: str):
        """process2 < process10 처럼 숫자 순서대로 정렬되도록 한다."""
        import re
        return [int(t) if t.isdigit() else t.lower() for t in re.split(r"(\d+)", name)]

    def _make_file_button(self, fname: str) -> QPushButton:
        full_path = os.path.join(TARGET_DIR, fname)
        btn = QPushButton(f"▶  {fname}")
        btn.setMinimumHeight(56)
        btn.setStyleSheet(
            "QPushButton {"
            "  text-align: left; padding: 8px 14px;"
            "  font-size: 13px;"
            "  background: #ECF0F1; border: 1px solid #BDC3C7;"
            "  border-radius: 6px; }"
            "QPushButton:hover { background: #D6EAF8; border-color: #2874A6; }"
            "QPushButton:pressed { background: #AED6F1; }"
        )
        btn.setToolTip(full_path)
        btn.clicked.connect(lambda _=False, p=full_path: self._run_file(p))

        # 우클릭 메뉴 — 편집기/폴더 열기
        btn.setContextMenuPolicy(Qt.CustomContextMenu)
        btn.customContextMenuRequested.connect(
            lambda pos, p=full_path, b=btn: self._show_context_menu(b, pos, p)
        )
        return btn

    def _show_context_menu(self, btn: QPushButton, pos, path: str):
        menu = QMenu(self)
        run_act = QAction("▶ 실행", self)
        run_act.triggered.connect(lambda: self._run_file(path))
        menu.addAction(run_act)

        edit_act = QAction("📝 편집기로 열기", self)
        edit_act.triggered.connect(lambda: self._open_in_editor(path))
        menu.addAction(edit_act)

        folder_act = QAction("📁 폴더 열기", self)
        folder_act.triggered.connect(lambda: self._open_folder(path))
        menu.addAction(folder_act)

        menu.exec(btn.mapToGlobal(pos))

    # ── 동작 ──────────────────────────────────────────────────────────────────
    def _run_file(self, path: str):
        if not os.path.isfile(path):
            QMessageBox.warning(self, "오류", f"파일을 찾을 수 없습니다:\n{path}")
            return
        try:
            proc = subprocess.Popen(
                [sys.executable, path],
                cwd=os.path.dirname(path),
            )
            self._processes.append(proc)
            self.status.setText(f"🚀 실행 시작: {os.path.basename(path)}  (PID {proc.pid})")
        except Exception as e:
            QMessageBox.critical(self, "실행 실패", f"{os.path.basename(path)}\n\n{e}")

    def _open_in_editor(self, path: str):
        try:
            if sys.platform.startswith("linux"):
                subprocess.Popen(["xdg-open", path])
            elif sys.platform == "darwin":
                subprocess.Popen(["open", path])
            elif sys.platform.startswith("win"):
                os.startfile(path)  # type: ignore[attr-defined]
        except Exception as e:
            QMessageBox.critical(self, "열기 실패", str(e))

    def _open_folder(self, path: str):
        folder = os.path.dirname(path)
        try:
            if sys.platform.startswith("linux"):
                subprocess.Popen(["xdg-open", folder])
            elif sys.platform == "darwin":
                subprocess.Popen(["open", folder])
            elif sys.platform.startswith("win"):
                os.startfile(folder)  # type: ignore[attr-defined]
        except Exception as e:
            QMessageBox.critical(self, "열기 실패", str(e))


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    app = QApplication(sys.argv)
    win = ManageFileLauncherUI()
    win.show()
    sys.exit(app.exec())
