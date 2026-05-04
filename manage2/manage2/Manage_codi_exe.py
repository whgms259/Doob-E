"""codi_code1.py — codi_code/ 폴더 내 파이썬 스크립트 실행 런처 UI

manage2/codi_code/ 폴더 안의 모든 .py 파일을 자동 스캔해서 표 형태로 표시.
각 행마다 [▶ 실행] / [⏹ 중지] / [📂 열기] 버튼.
실행 중인 프로세스의 stdout/stderr 가 우측 로그 창에 실시간 표시됨.

사용법:
    python3 codi_code1.py
"""
import os
import sys
from datetime import datetime

from PySide6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QGroupBox, QGridLayout, QScrollArea,
    QTextEdit, QSplitter, QSlider,
)
from PySide6.QtCore import Qt, QProcess, QProcessEnvironment, QTimer

# ─── 경로 설정 ───────────────────────────────────────────────────────────────
_THIS_DIR     = os.path.dirname(os.path.abspath(__file__))
CODI_CODE_DIR = os.path.join(_THIS_DIR, 'codi_code')


class CodiCodeLauncher(QWidget):
    """codi_code/ 폴더 스크립트 런처.
    QWidget 기반 — Manage_view 탭에 그대로 임베드 가능 + 단독 실행도 지원."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("📂 codi_code 스크립트 런처")
        self.resize(1200, 720)

        # 실행 중인 프로세스 추적: file_path → QProcess
        self.processes = {}
        # 행 위젯 추적: file_path → {btn_run, btn_stop, status_lbl}
        self.row_widgets = {}

        self._build_ui()
        self._scan_files()

        # 5초 주기로 폴더 다시 스캔 (새 파일 자동 발견)
        self.scan_timer = QTimer(self)
        self.scan_timer.timeout.connect(self._scan_files)
        self.scan_timer.start(5000)

    # ── UI ───────────────────────────────────────────────────────────────
    def _build_ui(self):
        # QWidget 직접 레이아웃 — setCentralWidget 불필요
        outer = QVBoxLayout(self)

        # 상단 헤더
        header = QLabel(f"📂 codi_code 스크립트 런처   ·   {CODI_CODE_DIR}")
        header.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: white;"
            " background: #1F4E79; padding: 10px;")
        header.setAlignment(Qt.AlignCenter)
        outer.addWidget(header)

        # 정보 바
        bar = QHBoxLayout()
        self.info_lbl = QLabel("폴더 스캔 중...")
        self.info_lbl.setStyleSheet("color: #555; font-size: 12px; padding: 4px;")
        bar.addWidget(self.info_lbl, stretch=1)

        btn_rescan = QPushButton("🔄 새로고침")
        btn_rescan.setFixedHeight(28)
        btn_rescan.clicked.connect(self._scan_files)
        bar.addWidget(btn_rescan)

        btn_open_folder = QPushButton("📁 폴더 열기")
        btn_open_folder.setFixedHeight(28)
        btn_open_folder.setToolTip("파일 매니저로 codi_code 폴더 열기")
        btn_open_folder.clicked.connect(self._open_folder)
        bar.addWidget(btn_open_folder)

        outer.addLayout(bar)

        # 속도 배율 슬라이더 (100~400%)
        speed_box = QGroupBox("⚙ 속도 배율 (DB 저장 vel × 배율, 100~400%)")
        speed_box.setStyleSheet(
            "QGroupBox { font-weight: bold; font-size: 12px;"
            " border: 2px solid #C0504D; border-radius: 6px; margin-top: 8px; }"
            "QGroupBox::title { subcontrol-origin: margin; left: 10px;"
            " padding: 0 6px; color: #C0504D; }")
        speed_lay = QHBoxLayout(speed_box)

        # 현재값 라벨 (큰 글씨)
        self.speed_value_lbl = QLabel("100 %")
        self.speed_value_lbl.setStyleSheet(
            "font-size: 28px; font-weight: bold; color: #C0504D;"
            " padding: 4px 12px; min-width: 110px;")
        self.speed_value_lbl.setAlignment(Qt.AlignCenter)
        speed_lay.addWidget(self.speed_value_lbl)

        # 가로 슬라이더 (좌우 스크롤)
        self.speed_dial = QSlider(Qt.Horizontal)
        self.speed_dial.setMinimum(100)
        self.speed_dial.setMaximum(400)
        self.speed_dial.setValue(100)
        self.speed_dial.setSingleStep(5)
        self.speed_dial.setPageStep(25)
        self.speed_dial.setTickInterval(50)
        self.speed_dial.setTickPosition(QSlider.TicksBelow)
        self.speed_dial.setMinimumWidth(360)
        self.speed_dial.setToolTip(
            "DB 저장된 vel 값에 곱해지는 배율\n"
            "100% = 기본 속도, 400% = 4배 속도\n"
            "실행 시 자식 프로세스에 CODI_VEL_MULT 환경변수로 전달됨")
        self.speed_dial.setStyleSheet(
            "QSlider::groove:horizontal {"
            "  height: 10px; background: #E5E7E9; border-radius: 5px; }"
            "QSlider::sub-page:horizontal {"
            "  background: #C0504D; border-radius: 5px; }"
            "QSlider::handle:horizontal {"
            "  background: #1F4E79; width: 22px; margin: -7px 0;"
            "  border-radius: 11px; border: 2px solid white; }"
            "QSlider::handle:horizontal:hover { background: #2874A6; }")
        self.speed_dial.valueChanged.connect(self._on_speed_dial_changed)
        speed_lay.addWidget(self.speed_dial, stretch=1)

        # 100/200/400% 빠른 이동 버튼
        for preset in (100, 200, 300, 400):
            btn = QPushButton(f"{preset}%")
            btn.setFixedHeight(28)
            btn.setFixedWidth(56)
            btn.setStyleSheet(
                "QPushButton { background: #ECF0F1; color: #2C3E50;"
                " font-size: 11px; font-weight: bold; padding: 4px; }"
                " QPushButton:hover { background: #D6DBDF; }")
            btn.clicked.connect(
                lambda chk=False, v=preset: self.speed_dial.setValue(v))
            speed_lay.addWidget(btn)

        outer.addWidget(speed_box)

        # 좌(파일 목록) / 우(로그) 분할
        splitter = QSplitter(Qt.Horizontal)

        # 좌측 — 파일 그리드
        left_box = QGroupBox("📜 스크립트 목록")
        left_box.setStyleSheet(
            "QGroupBox { font-weight: bold; font-size: 13px;"
            " border: 2px solid #2874A6; border-radius: 6px; margin-top: 8px; }"
            "QGroupBox::title { subcontrol-origin: margin; left: 10px;"
            " padding: 0 6px; color: #1F4E79; }")
        left_lay = QVBoxLayout(left_box)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        grid_widget = QWidget()
        self.grid = QGridLayout(grid_widget)
        self.grid.setHorizontalSpacing(6)
        self.grid.setVerticalSpacing(4)
        scroll.setWidget(grid_widget)
        left_lay.addWidget(scroll)
        splitter.addWidget(left_box)

        # 우측 — 로그
        right_box = QGroupBox("📋 실행 로그 (stdout / stderr)")
        right_box.setStyleSheet(left_box.styleSheet())
        right_lay = QVBoxLayout(right_box)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setStyleSheet(
            "background-color: #263238; color: #80CBC4;"
            " font-family: Consolas; font-size: 11px;")
        right_lay.addWidget(self.log)

        log_bar = QHBoxLayout()
        btn_clear = QPushButton("🗑 로그 지우기")
        btn_clear.setFixedHeight(26)
        btn_clear.clicked.connect(lambda: self.log.clear())
        log_bar.addWidget(btn_clear)
        log_bar.addStretch(1)
        right_lay.addLayout(log_bar)

        splitter.addWidget(right_box)
        splitter.setSizes([700, 500])
        outer.addWidget(splitter, stretch=1)

        # 하단 상태바
        self.status_lbl = QLabel("대기 중")
        self.status_lbl.setStyleSheet(
            "background: #ECF0F1; color: #2C3E50; padding: 6px;"
            " font-family: Consolas; font-size: 11px;")
        outer.addWidget(self.status_lbl)

    # ── 폴더 스캔 ────────────────────────────────────────────────────────
    def _scan_files(self):
        """codi_code/ 폴더의 .py 파일 스캔 + 그리드 갱신."""
        if not os.path.isdir(CODI_CODE_DIR):
            self.info_lbl.setText(f"⚠ 폴더 없음: {CODI_CODE_DIR}")
            return

        files = sorted([
            f for f in os.listdir(CODI_CODE_DIR)
            if f.endswith('.py') and not f.startswith('__')
        ])

        # 변경 없으면 스킵 (자동 갱신 시 깜빡임 방지)
        current_set = set(self.row_widgets.keys())
        new_set = {os.path.join(CODI_CODE_DIR, f) for f in files}
        if current_set == new_set:
            self.info_lbl.setText(
                f"📂 {len(files)} 개 파일  ·  {CODI_CODE_DIR}  "
                f"·  실행중 {sum(1 for p in self.processes.values() if p.state() != QProcess.NotRunning)}")
            return

        # 그리드 재생성
        self._clear_grid()
        self.row_widgets.clear()

        # 헤더
        headers = ["#", "파일명", "크기", "수정 일시", "상태", "▶ 실행", "⏹ 중지", "📂"]
        for c, txt in enumerate(headers):
            lab = QLabel(f"<b>{txt}</b>")
            lab.setAlignment(Qt.AlignCenter)
            lab.setStyleSheet(
                "background: #2874A6; color: white; padding: 4px;"
                " font-size: 11px;")
            self.grid.addWidget(lab, 0, c)

        for r, fname in enumerate(files, start=1):
            fpath = os.path.join(CODI_CODE_DIR, fname)
            try:
                stat = os.stat(fpath)
                size = f"{stat.st_size:,} B"
                mtime = datetime.fromtimestamp(stat.st_mtime).strftime("%Y-%m-%d %H:%M")
            except Exception:
                size = "?"
                mtime = "?"

            # 인덱스
            idx_lab = QLabel(str(r))
            idx_lab.setAlignment(Qt.AlignCenter)
            idx_lab.setStyleSheet(
                "background: #D6EAF8; color: #1B4F72; font-weight: bold;"
                " padding: 3px;")
            self.grid.addWidget(idx_lab, r, 0)

            # 파일명
            name_lab = QLabel(fname)
            name_lab.setStyleSheet("padding: 3px; font-size: 12px;")
            name_lab.setToolTip(fpath)
            self.grid.addWidget(name_lab, r, 1)

            # 크기
            size_lab = QLabel(size)
            size_lab.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
            size_lab.setStyleSheet("padding: 3px; color: #555; font-size: 11px;")
            self.grid.addWidget(size_lab, r, 2)

            # 수정 시각
            mtime_lab = QLabel(mtime)
            mtime_lab.setAlignment(Qt.AlignCenter)
            mtime_lab.setStyleSheet("padding: 3px; color: #555; font-size: 11px;")
            self.grid.addWidget(mtime_lab, r, 3)

            # 상태
            status_lab = QLabel("🟢 대기")
            status_lab.setAlignment(Qt.AlignCenter)
            status_lab.setStyleSheet(
                "padding: 3px; color: #27AE60; font-weight: bold; font-size: 11px;")
            self.grid.addWidget(status_lab, r, 4)

            # ▶ 실행 버튼
            btn_run = QPushButton("▶ 실행")
            btn_run.setFixedHeight(28)
            btn_run.setStyleSheet(
                "QPushButton { background: #27AE60; color: white;"
                " font-weight: bold; font-size: 11px; }"
                " QPushButton:hover { background: #1E8449; }"
                " QPushButton:disabled { background: #BDC3C7; color: #F4F6F6; }")
            btn_run.clicked.connect(
                lambda chk=False, p=fpath: self._run_script(p))
            self.grid.addWidget(btn_run, r, 5)

            # ⏹ 중지 버튼
            btn_stop = QPushButton("⏹ 중지")
            btn_stop.setFixedHeight(28)
            btn_stop.setEnabled(False)
            btn_stop.setStyleSheet(
                "QPushButton { background: #C0392B; color: white;"
                " font-weight: bold; font-size: 11px; }"
                " QPushButton:hover { background: #922B21; }"
                " QPushButton:disabled { background: #BDC3C7; color: #F4F6F6; }")
            btn_stop.clicked.connect(
                lambda chk=False, p=fpath: self._stop_script(p))
            self.grid.addWidget(btn_stop, r, 6)

            # 📂 파일 위치 열기
            btn_open = QPushButton("📂")
            btn_open.setFixedHeight(28)
            btn_open.setFixedWidth(40)
            btn_open.setToolTip("파일 매니저로 위치 열기")
            btn_open.clicked.connect(
                lambda chk=False, p=fpath: self._open_file_location(p))
            self.grid.addWidget(btn_open, r, 7)

            self.row_widgets[fpath] = {
                'btn_run':  btn_run,
                'btn_stop': btn_stop,
                'status':   status_lab,
            }

        self.info_lbl.setText(
            f"📂 {len(files)} 개 파일  ·  {CODI_CODE_DIR}")

        # 실행 중인 프로세스가 있으면 버튼 상태 복원
        for fpath, proc in self.processes.items():
            if proc.state() != QProcess.NotRunning:
                self._set_running_ui(fpath, True)

    def _clear_grid(self):
        while self.grid.count():
            item = self.grid.takeAt(0)
            w = item.widget()
            if w is not None:
                w.setParent(None)
                w.deleteLater()

    # ── 속도 다이얼 ─────────────────────────────────────────────────────
    def _on_speed_dial_changed(self, value):
        """다이얼 값 표시 갱신 (100~200%)."""
        self.speed_value_lbl.setText(f"{value} %")

    # ── 스크립트 실행 ────────────────────────────────────────────────────
    def _run_script(self, fpath):
        # 이미 실행 중이면 무시
        proc = self.processes.get(fpath)
        if proc is not None and proc.state() != QProcess.NotRunning:
            self._append_log(f"⚠ 이미 실행 중: {os.path.basename(fpath)}")
            return

        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        proc.setWorkingDirectory(os.path.dirname(fpath))

        # 속도 배율을 환경변수로 자식에 전달 (codi_code_processN.py 가 읽음)
        env = QProcessEnvironment.systemEnvironment()
        mult = self.speed_dial.value() / 100.0   # 100~200 → 1.00~2.00
        env.insert('CODI_VEL_MULT', f"{mult:.3f}")
        proc.setProcessEnvironment(env)

        proc.readyReadStandardOutput.connect(
            lambda p=proc, fp=fpath: self._on_proc_output(p, fp))
        proc.finished.connect(
            lambda code, status, fp=fpath: self._on_proc_finished(fp, code, status))
        proc.errorOccurred.connect(
            lambda err, fp=fpath: self._append_log(
                f"❌ [{os.path.basename(fp)}] QProcess 오류: {err}"))

        self.processes[fpath] = proc
        self._set_running_ui(fpath, True)

        ts = datetime.now().strftime("%H:%M:%S")
        pct = self.speed_dial.value()
        self._append_log(
            f"\n━━━━━ {ts}  ▶ 실행: {os.path.basename(fpath)}  "
            f"(속도 {pct}% · CODI_VEL_MULT={mult:.2f}) ━━━━━")
        self._set_status(f"▶ 실행 중: {os.path.basename(fpath)}  ({pct}%)")

        # python3 -u (unbuffered) 로 실시간 출력
        proc.start(sys.executable, ['-u', fpath])

    def _stop_script(self, fpath):
        proc = self.processes.get(fpath)
        if proc is None or proc.state() == QProcess.NotRunning:
            return
        self._append_log(f"⏹ 중지 요청: {os.path.basename(fpath)}")
        proc.terminate()
        # 3초 후에도 살아있으면 강제 종료
        QTimer.singleShot(3000, lambda p=proc: (
            p.kill() if p.state() != QProcess.NotRunning else None))

    def _on_proc_output(self, proc, fpath):
        try:
            data = bytes(proc.readAllStandardOutput()).decode('utf-8', errors='replace')
        except Exception as e:
            data = f"<decode err: {e}>"
        for line in data.rstrip('\n').split('\n'):
            self._append_log(f"  [{os.path.basename(fpath)}]  {line}")

    def _on_proc_finished(self, fpath, code, status):
        ts = datetime.now().strftime("%H:%M:%S")
        if code == 0:
            mark, color = "✅ 종료", "#27AE60"
        else:
            mark, color = f"❌ 종료(code={code})", "#C0392B"
        self._append_log(
            f"━━━━━ {ts}  {mark}: {os.path.basename(fpath)} ━━━━━\n")
        self._set_status(f"{mark}: {os.path.basename(fpath)}")
        self._set_running_ui(fpath, False, finish_color=color)

    def _set_running_ui(self, fpath, is_running, finish_color=None):
        w = self.row_widgets.get(fpath)
        if not w:
            return
        w['btn_run'].setEnabled(not is_running)
        w['btn_stop'].setEnabled(is_running)
        if is_running:
            w['status'].setText("🔄 실행중")
            w['status'].setStyleSheet(
                "padding: 3px; color: #2980B9; font-weight: bold;"
                " font-size: 11px; background: #D6EAF8;")
        else:
            color = finish_color or "#27AE60"
            w['status'].setText("🟢 대기")
            w['status'].setStyleSheet(
                f"padding: 3px; color: {color}; font-weight: bold;"
                " font-size: 11px;")

    # ── 헬퍼 ─────────────────────────────────────────────────────────────
    def _append_log(self, text):
        self.log.append(text)
        # 자동 스크롤 — 마지막 라인으로
        sb = self.log.verticalScrollBar()
        sb.setValue(sb.maximum())

    def _set_status(self, msg):
        self.status_lbl.setText(msg)

    def _open_folder(self):
        self._open_with_xdg(CODI_CODE_DIR)

    def _open_file_location(self, fpath):
        self._open_with_xdg(os.path.dirname(fpath))

    @staticmethod
    def _open_with_xdg(path):
        try:
            import subprocess
            subprocess.Popen(['xdg-open', path])
        except Exception as e:
            print(f"⚠ 폴더 열기 실패: {e}")

    # ── 종료 처리 — 실행 중 프로세스 정리 ─────────────────────────────────
    def closeEvent(self, event):
        running = [p for p in self.processes.values() if p.state() != QProcess.NotRunning]
        for p in running:
            try:
                p.terminate()
            except Exception:
                pass
        # 1초 대기 후 남은 건 강제 종료
        for p in running:
            if not p.waitForFinished(1000):
                try:
                    p.kill()
                except Exception:
                    pass
        super().closeEvent(event)


def main():
    # codi_code 폴더가 없으면 만들어둠 (사용자가 새로 받은 환경)
    os.makedirs(CODI_CODE_DIR, exist_ok=True)

    app = QApplication(sys.argv)
    win = CodiCodeLauncher()
    win.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
