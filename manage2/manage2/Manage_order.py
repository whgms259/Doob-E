"""manage_order.py — 사용자 주문 UI

 - 🛒 주문하기 버튼: 새 주문 생성 (Firebase orders/ 에 저장)
 - 📋 진행중 주문: 대기중 / 제조중 상태를 실시간 표시
 - 📜 주문 이력: 완료된 주문을 표시 · 개별 삭제 · 전체 삭제
 - Manage_controll.py 가 '자동 모드' 일 때 이 UI 에서 생성된 'waiting' 주문을
   감지하여 자동으로 공정을 시작함 (Manage_controll 의 _order_watch_loop 참조)
"""

import os
import sys
import threading
from datetime import datetime

import firebase_admin
from firebase_admin import credentials, db

from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QLabel, QPushButton, QGroupBox, QTableWidget, QTableWidgetItem,
    QHeaderView, QMessageBox, QAbstractItemView,
)
from PySide6.QtGui  import QBrush, QColor
from PySide6.QtCore import Qt, Signal, Slot

# ── 공통 상수 ─────────────────────────────────────────────────────────────────
JSON_KEY = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config', 'serviceAccountKey.json')
DB_URL   = ('https://bingsu-robot-8ee64-default-rtdb'
            '.asia-southeast1.firebasedatabase.app')

STATUS_TEXT = {
    "waiting":    "🟡 대기중",
    "processing": "🔵 제조중",
    "done":       "🟢 완료",
}
STATUS_COLOR = {
    "waiting":    "#B7950B",
    "processing": "#2874A6",
    "done":       "#239B56",
}


class ManageOrderWindow(QMainWindow):
    orders_loaded = Signal(dict)   # Firebase listener → 메인스레드

    def __init__(self):
        super().__init__()
        self.setWindowTitle("🥤 Rokey 주문 관리")
        self.resize(900, 820)
        self.setStyleSheet(
            "QMainWindow { background-color: #F4F7F9; }"
            " * { font-family: 'Malgun Gothic'; }")
        self.orders_ref = db.reference('orders')
        self._current_orders = {}

        self._init_ui()
        self.orders_loaded.connect(self._apply_orders)
        # 백그라운드에서 Firebase listen 등록 + 초기 로드
        threading.Thread(target=self._register_listener, daemon=True).start()
        threading.Thread(target=self._initial_load,      daemon=True).start()

    # ── UI ────────────────────────────────────────────────────────────────────
    def _init_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        layout = QVBoxLayout(central)
        layout.setSpacing(10)

        # 타이틀
        title = QLabel("🥤 Rokey 주문")
        title.setAlignment(Qt.AlignCenter)
        title.setStyleSheet(
            "font-size: 24px; font-weight: bold; color: #1B4F72; padding: 8px;")
        layout.addWidget(title)

        # 주문하기 (대형 버튼)
        self.order_btn = QPushButton("🛒   주문 하기")
        self.order_btn.setFixedHeight(90)
        self.order_btn.setStyleSheet(
            "QPushButton { background-color: #27AE60; color: white;"
            " font-size: 24px; font-weight: bold; border-radius: 10px; }"
            " QPushButton:pressed { background-color: #1E8449; }")
        self.order_btn.clicked.connect(self._create_order)
        layout.addWidget(self.order_btn)

        # 요약 라벨
        self.summary_label = QLabel("🟡 대기 0   ·   🔵 제조중 0   ·   🟢 완료 0")
        self.summary_label.setAlignment(Qt.AlignCenter)
        self.summary_label.setStyleSheet(
            "font-size: 14px; font-weight: bold; color: #333; padding: 8px;"
            " background: #EBF5FB; border: 1px solid #AED6F1; border-radius: 4px;")
        layout.addWidget(self.summary_label)

        # 진행중 주문 (대기 + 제조)
        active_group = QGroupBox("📋 진행중 주문 (대기중 · 제조중)")
        active_lay   = QVBoxLayout(active_group)
        self.active_table = QTableWidget(0, 4)
        self.active_table.setHorizontalHeaderLabels(
            ["주문 ID", "주문 시간", "상태", "삭제"])
        self.active_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.active_table.horizontalHeader().setSectionResizeMode(
            3, QHeaderView.ResizeToContents)
        self.active_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.active_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.active_table.verticalHeader().setVisible(False)
        self.active_table.setFixedHeight(180)
        active_lay.addWidget(self.active_table)
        layout.addWidget(active_group)

        # 주문 이력 (완료)
        hist_group = QGroupBox("📜 주문 이력 (완료)")
        hist_lay   = QVBoxLayout(hist_group)
        ctrl_row   = QHBoxLayout()
        self.hist_info = QLabel("")
        self.hist_info.setStyleSheet("color: #555; font-size: 12px;")
        ctrl_row.addWidget(self.hist_info)
        ctrl_row.addStretch()
        btn_bulk_del = QPushButton("🗑  완료 주문 전체 삭제")
        btn_bulk_del.setStyleSheet(
            "background-color: #C0392B; color: white; font-weight: bold;"
            " padding: 6px 14px;")
        btn_bulk_del.clicked.connect(self._bulk_delete_done)
        ctrl_row.addWidget(btn_bulk_del)
        hist_lay.addLayout(ctrl_row)

        self.hist_table = QTableWidget(0, 4)
        self.hist_table.setHorizontalHeaderLabels(
            ["주문 ID", "주문 시간", "완료 시간", "삭제"])
        self.hist_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.hist_table.horizontalHeader().setSectionResizeMode(
            3, QHeaderView.ResizeToContents)
        self.hist_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.hist_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.hist_table.verticalHeader().setVisible(False)
        hist_lay.addWidget(self.hist_table)
        layout.addWidget(hist_group)

    # ── 주문 생성 ─────────────────────────────────────────────────────────────
    def _create_order(self):
        now = datetime.now()
        order_id = f"ORDER_{now:%Y%m%d_%H%M%S}"
        data = {
            "order_id":   order_id,
            "created_at": now.strftime("%Y-%m-%d %H:%M:%S"),
            "status":     "waiting",
            "updated_at": now.strftime("%Y-%m-%d %H:%M:%S"),
        }
        # 피드백 — 버튼 비활성화 짧은 순간
        self.order_btn.setEnabled(False)
        def _set():
            try:
                self.orders_ref.child(order_id).set(data)
            except Exception as e:
                print(f"주문 생성 오류: {e}")
            # 메인 스레드에서 버튼 재활성화는 listener 응답 후 자연스럽게 — 바로 해제
            self.order_btn.setEnabled(True)
        threading.Thread(target=_set, daemon=True).start()

    # ── Firebase listener ────────────────────────────────────────────────────
    def _initial_load(self):
        try:
            data = self.orders_ref.get() or {}
            if not isinstance(data, dict):
                data = {}
            self.orders_loaded.emit(data)
        except Exception as e:
            print(f"초기 주문 로드 오류: {e}")

    def _register_listener(self):
        def _cb(event):
            try:
                data = self.orders_ref.get() or {}
                if not isinstance(data, dict):
                    data = {}
                self.orders_loaded.emit(data)
            except Exception as e:
                print(f"주문 listener 오류: {e}")
        try:
            self.orders_ref.listen(_cb)
        except Exception as e:
            print(f"Firebase listen 등록 실패: {e}")

    # ── 테이블 갱신 ───────────────────────────────────────────────────────────
    @Slot(dict)
    def _apply_orders(self, data):
        self._current_orders = data

        # 최신 주문이 위로 오도록 정렬
        entries = sorted(
            ((k, v) for k, v in data.items() if isinstance(v, dict)),
            key=lambda x: x[1].get('created_at', ''),
            reverse=True,
        )
        active = [(k, v) for k, v in entries
                  if v.get('status') in ("waiting", "processing")]
        done   = [(k, v) for k, v in entries
                  if v.get('status') == "done"]

        # 요약
        n_wait = sum(1 for _, v in active if v.get('status') == "waiting")
        n_proc = sum(1 for _, v in active if v.get('status') == "processing")
        n_done = len(done)
        self.summary_label.setText(
            f"🟡 대기 {n_wait}   ·   🔵 제조중 {n_proc}   ·   🟢 완료 {n_done}")

        # 진행중 테이블 (삭제 버튼 포함)
        self.active_table.setRowCount(0)
        for oid, v in active:
            row = self.active_table.rowCount()
            self.active_table.insertRow(row)
            self.active_table.setItem(row, 0, QTableWidgetItem(oid))
            self.active_table.setItem(row, 1, QTableWidgetItem(v.get('created_at', '')))
            status = v.get('status', '?')
            it = QTableWidgetItem(STATUS_TEXT.get(status, status))
            it.setForeground(QBrush(QColor(STATUS_COLOR.get(status, "#000"))))
            f = it.font(); f.setBold(True); it.setFont(f)
            self.active_table.setItem(row, 2, it)
            # 진행중 주문 삭제 — 제조중은 경고 후 삭제 (취소 의미)
            btn = QPushButton("🗑 삭제")
            btn.setStyleSheet(
                "background-color: #E67E22; color: white; font-weight: bold;"
                " padding: 2px 10px;")
            btn.clicked.connect(lambda _, k=oid, s=status: self._delete_active_order(k, s))
            self.active_table.setCellWidget(row, 3, btn)

        # 이력 테이블 (완료 + 삭제 버튼)
        self.hist_table.setRowCount(0)
        for oid, v in done:
            row = self.hist_table.rowCount()
            self.hist_table.insertRow(row)
            self.hist_table.setItem(row, 0, QTableWidgetItem(oid))
            self.hist_table.setItem(row, 1, QTableWidgetItem(v.get('created_at', '')))
            self.hist_table.setItem(row, 2, QTableWidgetItem(v.get('updated_at', '')))
            btn = QPushButton("🗑 삭제")
            btn.setStyleSheet(
                "background-color: #E67E22; color: white; font-weight: bold;"
                " padding: 2px 10px;")
            btn.clicked.connect(lambda _, k=oid: self._delete_order(k))
            self.hist_table.setCellWidget(row, 3, btn)

        self.hist_info.setText(f"총 {n_done} 건의 완료 주문")

    # ── 주문 삭제 ─────────────────────────────────────────────────────────────
    def _delete_order(self, order_id):
        ans = QMessageBox.question(
            self, "주문 삭제",
            f"주문 {order_id} 을(를) 삭제할까요?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return
        def _del():
            try:
                self.orders_ref.child(order_id).delete()
            except Exception as e:
                print(f"주문 삭제 오류: {e}")
        threading.Thread(target=_del, daemon=True).start()

    def _delete_active_order(self, order_id, status):
        """진행중 주문 삭제 — 'processing' 인 경우 강한 경고 (실행 중 취소 의미)."""
        if status == "processing":
            ans = QMessageBox.warning(
                self, "⚠️ 제조중 주문 삭제",
                f"주문 {order_id} 은(는) 현재 제조중입니다.\n\n"
                "삭제하면 주문 기록만 제거되며, 이미 실행 중인 로봇 공정은\n"
                "Manage_controll 의 '🚨 비상정지' 로 별도로 중단해야 합니다.\n\n"
                "정말 삭제하시겠습니까?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        else:
            ans = QMessageBox.question(
                self, "대기중 주문 삭제",
                f"대기중 주문 {order_id} 을(를) 삭제할까요?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return
        def _del():
            try:
                self.orders_ref.child(order_id).delete()
            except Exception as e:
                print(f"주문 삭제 오류: {e}")
        threading.Thread(target=_del, daemon=True).start()

    def _bulk_delete_done(self):
        done_ids = [
            k for k, v in self._current_orders.items()
            if isinstance(v, dict) and v.get('status') == "done"
        ]
        if not done_ids:
            QMessageBox.information(self, "알림", "삭제할 완료 주문이 없습니다.")
            return
        ans = QMessageBox.question(
            self, "전체 삭제",
            f"완료 주문 {len(done_ids)} 건을 모두 삭제할까요?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if ans != QMessageBox.Yes:
            return
        def _del_all():
            for oid in done_ids:
                try:
                    self.orders_ref.child(oid).delete()
                except Exception as e:
                    print(f"주문 삭제 오류 ({oid}): {e}")
        threading.Thread(target=_del_all, daemon=True).start()


# ── 진입점 ────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    if not firebase_admin._apps:
        firebase_admin.initialize_app(
            credentials.Certificate(JSON_KEY),
            {'databaseURL': DB_URL})
    app = QApplication(sys.argv)
    window = ManageOrderWindow()
    window.show()
    sys.exit(app.exec())
